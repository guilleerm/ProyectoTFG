/* VEGA calibracion: las medidas que dejan un dato que usa el programa final (c, k, n, x, l, L, r, e). */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_simplefoc.h"

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_imu.h"
#include "vega_nvs.h"
#include "vega_lazo_interno.h"
#include "vega_calibracion.h"

/* Solo para las lineas de la tecla 7, que corre en la tarea de informe; lo del lazo va por la cola de avisos */
static const char *TAG = "robot";
static vega_estado_t *E = NULL;
static BLDCMotor *const MOT[2] = { vega_hw_motor(0), vega_hw_motor(1) };
static BLDCDriver3PWM *const DRV[2] = { vega_hw_driver(0), vega_hw_driver(1) };
static AS5600Seguro *const ENC[2] = { vega_hw_encoder(0), vega_hw_encoder(1) };

static void calibrar(int m);
static void linealidad(int m);
static void medir_tabla(int m);


/* Tecla e: acumula el pitch para medir theta0 */
void eq_e_muestrear(int64_t ahora)
{
    if (!E->cal.th0_med.activo) return;
    eq_imu_t f;
    eq_foto(&f);
    if (f.valida && f.t_rv_us != E->cal.th0_med.ult_t_rv) {
        E->cal.th0_med.ult_t_rv = f.t_rv_us;
        if (E->cal.th0_med.n == 0) E->cal.th0_med.ref = f.pitch_gr;
        const float d = f.pitch_gr - E->cal.th0_med.ref;
        E->cal.th0_med.s  += d;
        E->cal.th0_med.s2 += d * d;
        E->cal.th0_med.n++;
    }
    if (E->cal.th0_med.en_eq && f.valida) {
        E->cal.th0_med.th0_s  += E->eq.th0_gr;
        E->cal.th0_med.roll_s += f.roll_gr;
        E->cal.th0_med.n_lazo++;
    }
    if ((ahora - E->cal.th0_med.t0_us) < (int64_t)EQ_TH0_MS * 1000) return;
    E->cal.th0_med.activo = 0;
    E->cal.th0_med.ok = 0;
    if (E->cal.th0_med.n < 2) {
        E->cal.th0_med.media = 0.0f;
        E->cal.th0_med.desv = 0.0f;
        E->cal.th0_med.motivo = "la IMU no ha dado informes en 1 s";
    } else if (E->cal.th0_med.en_eq) {
        const float m = E->cal.th0_med.s / (float)E->cal.th0_med.n;
        float var = E->cal.th0_med.s2 / (float)E->cal.th0_med.n - m * m;
        if (var < 0.0f) var = 0.0f;
        E->cal.th0_med.media = E->cal.th0_med.ref + m;
        E->cal.th0_med.desv  = sqrtf(var);
        const float nl = E->cal.th0_med.n_lazo ? (float)E->cal.th0_med.n_lazo : 1.0f;
        E->cal.th0_med.th0_media  = E->cal.th0_med.th0_s / nl;
        E->cal.th0_med.roll_media = E->cal.th0_med.roll_s / nl;
        const int p = E->cal.th0_med.post;
        if (!(lazo_sesion_eq() && E->eq.on))                  E->cal.th0_med.motivo = "el equilibrio se ha cerrado durante la toma";
        else if (p < 0 || E->alt.post != p)           E->cal.th0_med.motivo = "las patas han cambiado de postura durante la toma";
        else if (fabsf(E->cal.th0_med.media) > EQ_TH0_MAX_GR)   E->cal.th0_med.motivo = "|pitch medio| mayor de 15 gr: no estaba equilibrando quieto";
        else if (E->cal.th0_med.desv > ALT_E_DESV_MAX_GR)       E->cal.th0_med.motivo = "desviacion mayor de 1 gr: el robot se movia; repite e con el robot quieto";
        else {
            const int n = E->alt.th0_n[p];
            E->alt.th0[p] = (E->alt.th0[p] * (float)n + E->cal.th0_med.media) / (float)(n + 1);
            E->alt.th0_n[p] = n + 1;
            E->cal.th0_med.ok = 1;
            E->cal.th0_med.motivo = "ACEPTADO";
        }
        E->cal.th0_med.tabla_media = E->alt.th0[p >= 0 ? p : 0];
        E->cal.th0_med.tabla_n = (p >= 0) ? E->alt.th0_n[p] : 0;
    } else {
        const float m = E->cal.th0_med.s / (float)E->cal.th0_med.n;
        float var = E->cal.th0_med.s2 / (float)E->cal.th0_med.n - m * m;
        if (var < 0.0f) var = 0.0f;
        E->cal.th0_med.media = E->cal.th0_med.ref + m;
        E->cal.th0_med.desv  = sqrtf(var);
        if (fabsf(E->cal.th0_med.media) > EQ_TH0_MAX_GR)        E->cal.th0_med.motivo = "|theta0| mayor de 15 gr: no estaba en el punto de equilibrio";
        else if (E->cal.th0_med.desv > EQ_TH0_DESV_MAX_GR)      E->cal.th0_med.motivo = "desviacion mayor de 0,5 gr: no estaba quieto";
        else {
            E->cal.th0_med.ok = 1;
            E->cal.th0_med.motivo = "ACEPTADO";
            E->eq.th0_gr = E->cal.th0_med.media;
            E->eq.th0_ref = E->cal.th0_med.media;
            E->eq.th0_ok = true;
        }
    }
    avisar(AV_EQ_E_FIN, -1, (uint8_t)E->cal.th0_med.ok, 0.0f);
}

/* Tecla r: mide el signo de cada rueda mientras se rueda el robot */
void eq_r_revisar(int64_t ahora)
{
    if (!E->cal.signos.activo || (ahora - E->cal.signos.t0_us) < (int64_t)EQ_RUEDAS_MS * 1000) return;
    E->cal.signos.activo = 0;
    for (int i = 0; i < 2; i++) {
        E->cal.signos.d_gr[i] = (float)E->cal.signos.dir[i] * (ENC[i]->getAngle() - E->cal.signos.a0[i]) * RAD_A_GRADOS;
    }
    const float a1 = fabsf(E->cal.signos.d_gr[0]), a2 = fabsf(E->cal.signos.d_gr[1]);
    E->cal.signos.cociente = (a2 > 0.0f) ? a1 / a2 : 0.0f;
    E->cal.signos.ok = 0;
    if (a1 < EQ_RUEDAS_MIN_GR || a2 < EQ_RUEDAS_MIN_GR) {
        E->cal.signos.motivo = "alguna rueda ha girado menos de 60 gr: rueda el robot unos 10 cm hacia delante dentro de los 3 s";
    } else if ((E->cal.signos.d_gr[0] > 0.0f) == (E->cal.signos.d_gr[1] > 0.0f)) {
        E->cal.signos.motivo = "mismo signo: contradice el espejo. PARA EL BANCO y trae el log";
    } else if (E->cal.signos.cociente < EQ_RUEDAS_COC_MIN || E->cal.signos.cociente > EQ_RUEDAS_COC_MAX) {
        E->cal.signos.motivo = "las dos ruedas no han girado lo mismo (|d1|/|d2| fuera de 0,8-1,25): ha patinado o girado; repite r en linea recta";
    } else {
        E->cal.signos.ok = 1;
        E->cal.signos.motivo = "ACEPTADO";
        for (int i = 0; i < 2; i++) {
            E->eq.signo[i] = (E->cal.signos.d_gr[i] > 0.0f) ? 1 : -1;
            E->cal.dir_r[i] = E->cal.signos.dir[i];
        }
    }
    avisar(AV_EQ_R_FIN, -1, (uint8_t)E->cal.signos.ok, 0.0f);
}

/* r: empieza la medida de los signos de las ruedas */
void orden_eq_signos(int est)
{
    if (est != EST_ARMADO) { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_ESTADO, 0); return; }
    if (E->cal.signos.activo)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_YA, 0); return; }
    if (!E->prod.ok)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_SIN_NVS, 0); return; }
    for (int i = 0; i < 2; i++) {
        ENC[i]->update();
        E->cal.signos.a0[i]  = ENC[i]->getAngle();
        E->cal.signos.dir[i] = (int)E->prod.nvs.sentido[i];
    }
    E->cal.signos.t0_us  = esp_timer_get_time();
    E->cal.signos.activo = 1;
    avisar(AV_EQ_R_INICIO, -1, 0, 0.0f);
}

/* e: empieza la medida de theta0 */
void orden_eq_th0(int est)
{
    if (lazo_sesion_eq()) {
        if (!E->eq.on)                                 { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); return; }
        if (E->cal.th0_med.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); return; }
        if (E->alt.rampa.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_RAMPA, 0); return; }
        if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2)    { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_SEG, 0); return; }
        if (E->alt.post < 0)                        { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_POSTURA, 0); return; }
        eq_imu_t f;
        eq_foto(&f);
        memset(&E->cal.th0_med, 0, sizeof(E->cal.th0_med));
        E->cal.th0_med.en_eq    = 1;
        E->cal.th0_med.post     = E->alt.post;
        E->cal.th0_med.ult_t_rv = f.t_rv_us;
        E->cal.th0_med.t0_us    = esp_timer_get_time();
        E->cal.th0_med.activo   = 1;
        E->alt.e_post = E->cal.th0_med.post;
        avisar(AV_EQ_E_INICIO, -1, 1, 0.0f);
        return;
    }
    if (est != EST_ARMADO && est != EST_LAZO) { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); return; }
    if (E->cal.th0_med.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); return; }
    eq_imu_t f;
    eq_foto(&f);
    E->eq.th0_ok = false;
    memset(&E->cal.th0_med, 0, sizeof(E->cal.th0_med));
    E->cal.th0_med.ult_t_rv = f.t_rv_us;
    E->cal.th0_med.t0_us    = esp_timer_get_time();
    E->cal.th0_med.activo   = 1;
    avisar(AV_EQ_E_INICIO, -1, 0, 0.0f);
}

/* l: mide la tabla de correccion del encoder */
void orden_medir_tabla(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_TABLA_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    medir_tabla(0);
    medir_tabla(1);
    nvs_marcha(0);
}

/* L: graba la tabla en la NVS */
void orden_grabar_tabla(int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
        avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return;
    }
    if (!E->hw.lut_on[0] || !E->hw.lut_on[1]) { avisar(AV_TABLA_NVS, -1, 0, 0); return; }
    const esp_err_t r = grabar_tablas();
    avisar(AV_TABLA_NVS, -1, (uint8_t)(r == ESP_OK ? 1 : 2), (float)r);
}

/* x: prueba de linealidad del encoder */
void orden_linealidad(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_LIN_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    linealidad(0);
    linealidad(1);
    nvs_marcha(0);
}

/* c: busqueda de initFOC */
void orden_calibrar(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_CAL_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    calibrar(0);
    calibrar(1);
    nvs_marcha(0);
}

/* k: graba el resultado de c */
void orden_grabar_cal(int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
        avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return;
    }
    if (E->cal.initfoc[0].hecha != 1 || E->cal.initfoc[1].hecha != 1) { avisar(AV_RECHAZO, -1, RZ_SIN_CAL, 0); return; }
    const float  cero[2]    = { E->cal.initfoc[0].cero, E->cal.initfoc[1].cero };
    const int8_t sentido[2] = { (int8_t)E->cal.initfoc[0].sentido, (int8_t)E->cal.initfoc[1].sentido };
    const esp_err_t r = grabar_nvs_valores(cero, sentido);
    avisar(AV_NVS, -1, (uint8_t)(r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO), (float)r);
}

/* Tecla l: mide la tabla de correccion del encoder */
static void medir_tabla(int m)
{
    static float suma[2][LUT_N];
    static int   cnt[2][LUT_N];
    memset(suma, 0, sizeof(suma));
    memset(cnt, 0, sizeof(cnt));
    BLDCMotor *mot = MOT[m];
    const float dos_pi = 2.0f * (float)M_PI;

    MOT[1 - m]->disable();
    E->robot.estado = EST_CALIBRANDO;
    E->hw.lut_crudo = true;
    mot->init();
    for (int k = 0; k < LUTM_ASIENTO_PASOS; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, 0.0f); vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS)); }
    ENC[m]->update();
    const float a0 = ENC[m]->getAngle();

    float s = 0.0f;
    for (int dir = 0; dir < 2; dir++) {
        for (int k = 1; k <= LUTM_PASOS; k++) {
            const int   n  = (dir == 0) ? k : (LUTM_PASOS - k);
            const float th = dos_pi * (float)PARES_POLOS * (float)n / (float)LUTM_PASOS;
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, th);
            vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS));
            ENC[m]->update();
            const float a = ENC[m]->getAngle();
            if (dir == 0 && k == LUTM_PASOS) { E->cal.LUTM_VUELTA[m] = a - a0; s = (a - a0) >= 0 ? 1.0f : -1.0f; }
            if (dir == 0 && k < 50) continue;
            const float sg = (dir == 0) ? ((a - a0) >= 0 ? 1.0f : -1.0f) : s;
            const float e  = (a - a0) - sg * dos_pi * (float)n / (float)LUTM_PASOS;
            float w = fmodf(a, dos_pi);
            if (w < 0) w += dos_pi;
            int b = (int)(w / dos_pi * (float)LUT_N);
            if (b >= LUT_N) b = LUT_N - 1;
            suma[dir][b] += e;
            cnt[dir][b]++;
        }
    }
    mot->setPhaseVoltage(0, 0, 0);
    mot->disable();
    E->hw.lut_crudo = false;

    float tab[LUT_N];
    float media = 0.0f;
    int vacios = 0, llenos = 0;
    for (int b = 0; b < LUT_N; b++) {
        if (cnt[0][b] && cnt[1][b]) {
            tab[b] = 0.5f * (suma[0][b] / cnt[0][b] + suma[1][b] / cnt[1][b]);
            media += tab[b]; llenos++;
        } else { tab[b] = NAN; vacios++; }
    }
    E->cal.LUTM_VACIOS[m] = vacios;
    if (llenos == 0 || vacios > 4) {
        E->robot.estado = EST_ARMADO;
        avisar(AV_TABLA_FIN, m, 0, 0.0f);
        return;
    }
    media /= (float)llenos;
    float mx = 0.0f;
    for (int b = 0; b < LUT_N; b++) {
        if (isnan(tab[b])) {
            float v = 0.0f; int c = 0;
            for (int d = 1; d < LUT_N && c == 0; d++) {
                const float p1 = tab[(b + d) % LUT_N], p2 = tab[(b - d + LUT_N) % LUT_N];
                if (!isnan(p1)) { v += p1; c++; }
                if (!isnan(p2)) { v += p2; c++; }
            }
            tab[b] = v / (float)c;
        }
    }
    for (int b = 0; b < LUT_N; b++) {
        E->hw.lut[m][b] = tab[b] - media;
        if (fabsf(E->hw.lut[m][b]) > mx) mx = fabsf(E->hw.lut[m][b]);
    }
    E->cal.LUTM_MAX[m] = mx;
    E->hw.lut_on[m] = true;
    E->robot.estado = EST_ARMADO;
    avisar(AV_TABLA_FIN, m, 1, 0.0f);
}

/* Tecla x: prueba de linealidad del encoder del motor m */
static void linealidad(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();
    E->robot.estado = EST_CALIBRANDO;
    mot->init();
    for (int k = 0; k < LIN_ASIENTO_PASOS; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, _3PI_2); vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS)); }
    ENC[m]->update();
    float prev = ENC[m]->getAngle();
    for (int t = 0; t < LIN_TRAMOS; t++) {
        for (int k = 1; k <= LIN_PASOS_TRAMO; k++) {
            const float ang = _3PI_2 + _2PI * ((float)k / (float)LIN_PASOS_TRAMO);
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, ang);
            vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        ENC[m]->update();
        const float a = ENC[m]->getAngle();
        E->cal.lin[m][t] = (a - prev) * RAD_A_GRADOS;
        prev = a;
    }
    mot->setPhaseVoltage(0, 0, _3PI_2);
    mot->disable();
    E->robot.estado = EST_ARMADO;
    avisar(AV_LIN_FIN, m, 0, 0.0f);
}

/* Tecla c: busqueda completa de initFOC en el motor m, sin grabar */
static void calibrar(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();

    mot->sensor_direction     = (int)NOT_SET;
    mot->zero_electric_angle  = NOT_SET;
    mot->voltage_sensor_align = V_ALINEACION_CAL;        /* 2,8 V en el robot (ver la definicion) */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    E->robot.estado = EST_CALIBRANDO;
    lazo_consola().pp_fallo = false;
    mot->init();
    const int64_t t1 = esp_timer_get_time();
    const int ok = mot->initFOC();
    const int64_t t2 = esp_timer_get_time();
    mot->disable();                                      /* sin par hasta 'g' */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    E->cal.initfoc[m].hecha   = !ok ? -1 : (lazo_consola().pp_fallo ? -2 : 1);
    E->cal.initfoc[m].sentido = mot->sensor_direction;
    E->cal.initfoc[m].cero    = mot->zero_electric_angle;
    E->cal.initfoc[m].ms      = (int)((t2 - t1) / 1000);
    E->cal.initfoc[m].veces   = E->cal.initfoc[m].veces + 1;
    E->robot.estado = EST_ARMADO;
    avisar(AV_CAL_FIN, m, (uint8_t)(E->cal.initfoc[m].hecha == 1 ? 1 : (E->cal.initfoc[m].hecha == -2 ? 2 : 0)), 0.0f);
}

/* n/N: graba o borra los datos de produccion */
void orden_nvs(orden_t o, int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    const esp_err_t r = (o == ORD_GRABAR_NVS) ? grabar_nvs_produccion() : borrar_nvs_produccion();
    const nvs_res_t res = (o == ORD_GRABAR_NVS) ? (r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO)
                                                : (r == ESP_OK ? NVS_BORRADO : NVS_BORRADO_FALLO);
    avisar(AV_NVS, -1, (uint8_t)res, (float)r);
}

/* Recibe el estado compartido (desde app_main) */
void vega_calibracion_iniciar(vega_estado_t *e)
{
    E = e;
}

static volatile float g_alt_T[ALT_N] = { 0.0f, 0.0f, 0.0f };     /* periodo del pendulo (s), 0 = sin medir */
static int64_t  g_pend_t0_us = 0, g_pend_fin_us = 0, g_pend_ult_us = 0;
static uint32_t g_pend_k = 0, g_pend_n = 0;
static int      g_pend_post = -1;
static float    g_pend_t[PEND_N];             /* s desde la tecla */
static float    g_pend_gy[PEND_N];            /* rad/s */
static float    g_pend_pitch_s = 0.0f;

/* Tecla 7: captura del pendulo colgado */
void cal_pendulo_tecla(void)
{
    const int est = E->robot.estado;
    if (E->cal.pend_activa) { ESP_LOGW(TAG, "PEND 7 RECHAZADO: ya hay una captura en marcha (12 s)"); return; }
    if (est != EST_REPOSO && est != EST_ARMADO) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: el pendulo va con los motores SIN par (REPOSO o ARMADO): ESPACIO primero");
        return;
    }
    if (E->alt.rampa_activa || E->alt.post < 0 || !E->servo.pata[0].activo || !E->servo.pata[1].activo) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: las patas tienen que estar enganchadas y quietas en una postura (s, y < o >)");
        return;
    }
    g_pend_k++;
    g_pend_post = E->alt.post;
    g_pend_n = 0;
    g_pend_pitch_s = 0.0f;
    g_pend_ult_us = 0;
    g_pend_t0_us = esp_timer_get_time();
    g_pend_fin_us = g_pend_t0_us + (int64_t)PEND_MS * 1000;
    E->cal.pend_activa = true;
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s (L %d R %d us) | %d s de captura YA: robot boca abajo cogido por las DOS "
                  "ruedas, empuja el cuerpo unos 10 gr, SUELTALO y no lo toques hasta la linea 'PEND %" PRIu32 " |'",
             g_pend_k, ALT_NOMBRE[g_pend_post], E->servo.pata[0].actual_us, E->servo.pata[1].actual_us, PEND_MS / 1000, g_pend_k);
}

/* Periodo del pendulo medido con 7 en la postura p (s; 0 = sin medir en este arranque) */
float cal_pendulo_T(int p)
{
    return g_alt_T[p];
}

/* Cuenta los pasos por cero de gy y saca T */
static void pend_analizar(void)
{
    const uint32_t n = g_pend_n;
    static float tc[PEND_MAX_CRUCES];                 /* hora de cada paso por cero confirmado (s) */
    static float pk[PEND_MAX_CRUCES];
    int nc = 0, lado = 0;
    float t_z = -1.0f, pico = 0.0f;
    for (uint32_t j = 1; j < n && nc < PEND_MAX_CRUCES; j++) {
        const float g0 = g_pend_gy[j - 1], g1 = g_pend_gy[j];
        if (((g0 < 0.0f) != (g1 < 0.0f)) && g1 != g0) {
            t_z = g_pend_t[j - 1] + (0.0f - g0) * (g_pend_t[j] - g_pend_t[j - 1]) / (g1 - g0);
        }
        if (fabsf(g1) > pico) pico = fabsf(g1);
        int nuevo = lado;
        if (g1 > PEND_HIST_RAD_S)       nuevo = +1;
        else if (g1 < -PEND_HIST_RAD_S) nuevo = -1;
        if (nuevo != lado) {
            if (lado != 0 && t_z >= 0.0f) {
                tc[nc] = t_z;
                pk[nc] = pico;
                nc++;
                pico = 0.0f;
            } else if (lado == 0) {
                pico = fabsf(g1);
            }
            lado = nuevo;
        }
    }
    int mejor_i0 = -1, mejor_len = 0, i0 = -1, len = 0;
    for (int i = 1; i < nc; i++) {
        if (pk[i] >= PEND_PICO_MIN_RAD_S) {
            if (len == 0) i0 = i;
            len++;
            if (len > mejor_len) { mejor_len = len; mejor_i0 = i0; }
        } else {
            len = 0;
        }
    }
    const int p = g_pend_post;
    const float hz = (n > 1) ? (float)(n - 1) / (g_pend_t[n - 1] - g_pend_t[0] + 1e-6f) : 0.0f;
    const float pitch_m = n ? g_pend_pitch_s / (float)n : 0.0f;
    if (mejor_len > PEND_MIN_MEDIAS) { mejor_i0++; mejor_len--; }
    if (mejor_len < PEND_MIN_MEDIAS) {
        ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | NO VALE: %d medias oscilaciones con pico >= %.2f rad/s seguidas "
                      "(hacen falta %d; pasos por cero %d) | muestras %" PRIu32 " (%.0f Hz) | empujalo algo mas (~10 gr), "
                      "sueltalo y repite 7",
                 g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, (double)PEND_PICO_MIN_RAD_S, PEND_MIN_MEDIAS, nc, n,
                 (double)hz);
        return;
    }
    const int a = mejor_i0 - 1, b = mejor_i0 + mejor_len - 1;
    const float T = 2.0f * (tc[b] - tc[a]) / (float)mejor_len;
    float hmin = 1e9f, hmax = 0.0f;
    for (int i = mejor_i0; i <= b; i++) {
        const float h = tc[i] - tc[i - 1];
        if (h < hmin) hmin = h;
        if (h > hmax) hmax = h;
    }
    const float w0 = 2.0f * (float)M_PI / T;
    const float l = EQ_G_MS2 / (w0 * w0);
    if (p >= 0) g_alt_T[p] = T;
    char kdtxt[120];
    if (g_alt_T[ALT_NOMINAL] > 0.0f) {
        for (int q = 0; q < ALT_N; q++) {
            if (q == ALT_NOMINAL || g_alt_T[q] <= 0.0f || E->alt.kd_mano[q]) continue;
            float kd = ALT_KD_REF * g_alt_T[q] / g_alt_T[ALT_NOMINAL];
            if (kd < ALT_KD_MIN) kd = ALT_KD_MIN;
            if (kd > ALT_KD_MAX) kd = ALT_KD_MAX;
            E->alt.kd[q] = kd;
            E->alt.kd_ok[q] = 1;
        }
        if (p == ALT_NOMINAL) snprintf(kdtxt, sizeof(kdtxt), "NOMINAL: Kd %.2f de referencia", (double)ALT_KD_REF);
        else if (E->alt.kd_mano[p]) snprintf(kdtxt, sizeof(kdtxt), "Kd %s %.2f puesto a mano con d/D: no se cambia", ALT_NOMBRE[p], (double)E->alt.kd[p]);
        else snprintf(kdtxt, sizeof(kdtxt), "Kd %s = %.2f x T / T_nominal = %.2f x %.3f / %.3f = %.2f", ALT_NOMBRE[p],
                      (double)ALT_KD_REF, (double)ALT_KD_REF, (double)T, (double)g_alt_T[ALT_NOMINAL], (double)E->alt.kd[p]);
    } else {
        snprintf(kdtxt, sizeof(kdtxt), "falta T de la NOMINAL en este arranque para el Kd de %s", ALT_NOMBRE[p]);
    }
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | medias oscilaciones %d (pasos por cero %d) | T %.3f s (media oscilacion "
                  "%.3f..%.3f s) | omega0 %.2f rad/s | l = g/omega0^2 %.3f m | pico gy %.2f -> %.2f rad/s | pitch medio %+.1f gr "
                  "| muestras %" PRIu32 " (%.0f Hz) | %s | diseno 1,4 Kp_min/omega0 = %.2f..%.2f (calculo)",
             g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, nc, (double)T, (double)hmin, (double)hmax, (double)w0,
             (double)l, (double)pk[mejor_i0], (double)pk[b], (double)pitch_m, n, (double)hz, kdtxt,
             (double)(1.4f * 7.7f / w0), (double)(1.4f * 12.9f / w0));
}

/* Tecla 7, cada tick: guarda la muestra del pendulo y, al acabar, lo analiza */
void cal_pendulo_tick(const imu_robot_t &r)
{
    if (E->cal.pend_activa) {
        if (r.t_gyro_m_us != g_pend_ult_us && g_pend_n < PEND_N) {
            g_pend_ult_us = r.t_gyro_m_us;
            g_pend_t[g_pend_n]  = (float)(r.t_gyro_m_us - g_pend_t0_us) / US_POR_S;
            g_pend_gy[g_pend_n] = r.gy;
            g_pend_pitch_s += r.pitch;
            g_pend_n++;
        }
        if (esp_timer_get_time() >= g_pend_fin_us) {
            E->cal.pend_activa = false;
            pend_analizar();
        }
    }
}

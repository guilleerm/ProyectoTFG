/* VEGA ensayos: pruebas de banco de fases pasadas (a + - t b z 1 2 p o T Z M); solo en modo MANUAL. */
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
#include "esp_simplefoc.h"

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_imu.h"
#include "vega_lazo_interno.h"
#include "vega_ensayos.h"

/* Solo para las lineas de u y P, que corren en la tarea de informe; lo del lazo va por la cola de avisos */
static const char *TAG = "robot";
static vega_estado_t *E = NULL;
static BLDCMotor *const MOT[2] = { vega_hw_motor(0), vega_hw_motor(1) };
static BLDCMotor &motor1 = *vega_hw_motor(0);
static BLDCMotor &motor2 = *vega_hw_motor(1);

static float arr_angulo(void);
static float arr_vel(void);
static void arr_mandar(float u);
static void arr_cerrar_rampa(float phi);

static volatile int64_t g_ensayo_t0_us = 0;

/* Una pasada del ensayo (en el lazo, ANTES de loopFOC/move) */
void arr_pasada(int64_t ahora)
{
    if (!E->ensayos.arr.activo) return;
    const float phi = arr_angulo();
    const float w = arr_vel();
    if (fabsf(phi - E->ensayos.arr.a_serie) * RAD_A_GRADOS > ARR_RECORRIDO_GR) {
        arr_mandar(0.0f);
        arr_acabar(2);
        return;
    }
    const int64_t paso_us = (int64_t)ARR_PASO_MS * 1000;
    arr_rampa_t *r = &E->ensayos.arr.r[E->ensayos.arr.k];
    switch (E->ensayos.arr.fase) {
    case 0:                                               /* reposo a 0 V: ruido de wrel */
        if (fabsf(w) > E->ensayos.arr.ruido) E->ensayos.arr.ruido = fabsf(w);
        if (ahora - E->ensayos.arr.t_fase_us >= (int64_t)ARR_REPOSO_MS * 1000) {
            portENTER_CRITICAL(&E->sync.mux_lazo);
            r->sentido = (E->ensayos.arr.k % 2 == 0) ? 1 : -1;
            r->ruido_w = E->ensayos.arr.ruido;
            r->u_arr = -1.0f;
            r->u_par = -1.0f;
            r->t_arr_s = 0.0f;
            portEXIT_CRITICAL(&E->sync.mux_lazo);
            E->ensayos.arr.fase = 1;
            E->ensayos.arr.t_fase_us = E->ensayos.arr.t_rampa_us = E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.a_rampa = phi;
            E->ensayos.arr.pasos = 1;                                /* primer escalon: 20 mV */
        }
        break;
    case 1:
        if (fabsf(phi - E->ensayos.arr.a_rampa) * RAD_A_GRADOS >= ARR_GIRA_GR) {
            portENTER_CRITICAL(&E->sync.mux_lazo);
            r->u_arr = (float)E->ensayos.arr.pasos * ARR_PASO_V;
            r->t_arr_s = (float)(ahora - E->ensayos.arr.t_rampa_us) / US_POR_S;
            portEXIT_CRITICAL(&E->sync.mux_lazo);
            E->ensayos.arr.fase = 2;
            E->ensayos.arr.pasos--;
            E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.mitad_ok = false;
        } else if (ahora - E->ensayos.arr.t_paso_us >= paso_us) {
            E->ensayos.arr.pasos++;
            E->ensayos.arr.t_paso_us = ahora;
            if ((float)E->ensayos.arr.pasos * ARR_PASO_V > ARR_UQ_MAX_V + 0.001f) {
                arr_cerrar_rampa(phi);
                return;
            }
        }
        break;
    case 2:
        if (!E->ensayos.arr.mitad_ok && ahora - E->ensayos.arr.t_paso_us >= paso_us / 2) { E->ensayos.arr.a_mitad = phi; E->ensayos.arr.mitad_ok = true; }
        if (ahora - E->ensayos.arr.t_paso_us >= paso_us) {
            const bool quieta = E->ensayos.arr.mitad_ok && fabsf(phi - E->ensayos.arr.a_mitad) * RAD_A_GRADOS < ARR_QUIETO_GR;
            if (quieta || E->ensayos.arr.pasos <= 0) {
                portENTER_CRITICAL(&E->sync.mux_lazo);
                r->u_par = (float)E->ensayos.arr.pasos * ARR_PASO_V;
                portEXIT_CRITICAL(&E->sync.mux_lazo);
                arr_cerrar_rampa(phi);
                return;
            }
            E->ensayos.arr.pasos--;
            E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.mitad_ok = false;
        }
        break;
    default:
        break;
    }
    arr_mandar((float)E->ensayos.arr.pasos * ARR_PASO_V);
}

/* Cierra la rampa k (resultado en ARR.r[k]) y pasa a la siguiente, o acaba */
static void arr_cerrar_rampa(float phi)
{
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.arr.r[E->ensayos.arr.k].giro_gr = (phi - E->ensayos.arr.a_rampa) * RAD_A_GRADOS;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_ARR_RAMPA, E->ensayos.arr.objetivo, (uint8_t)E->ensayos.arr.k, 0.0f);
    E->ensayos.arr.k++;
    E->ensayos.arr.pasos = 0;
    arr_mandar(0.0f);
    if (E->ensayos.arr.k >= ARR_N) {
        arr_acabar(0);
        return;
    }
    E->ensayos.arr.fase = 0;                                         /* 1 s a 0 V antes de la siguiente */
    E->ensayos.arr.t_fase_us = esp_timer_get_time();
    E->ensayos.arr.ruido = 0.0f;
}

/* Acaba la serie: los motores del ensayo vuelven a modo angulo sujetando donde estan */
void arr_acabar(uint8_t motivo)
{
    if (!E->ensayos.arr.activo) return;
    for (int i = 0; i < 2; i++) {
        if (!arr_usa(i)) continue;
        BLDCMotor *m = MOT[i];
        m->target = 0.0f;
        m->controller = MotionControlType::angle;
        m->target = m->shaft_angle;
        m->PID_velocity.reset();
        m->P_angle.reset();
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
        lazo_base()[i] = m->shaft_angle;
    }
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.arr.motivo_fin = motivo;
    E->ensayos.arr.giro_serie_gr = (arr_angulo() - E->ensayos.arr.a_serie) * RAD_A_GRADOS;
    E->ensayos.arr.activo = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    if (motivo == 0 && E->ensayos.arr.objetivo == ARR_OBJ_LAS_DOS) {
        float suma = 0.0f;
        int n = 0;
        for (int k = 0; k < ARR_N; k++) {
            if (E->ensayos.arr.r[k].u_par >= 0.0f) { suma += E->ensayos.arr.r[k].u_par; n++; }
        }
        if (n > 0) {
            float uf = suma / (float)n;
            if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
            E->fric.uf_v = uf;
            E->fric.uf_auto = 1;
        }
    }
    avisar(AV_ARR_FIN, E->ensayos.arr.objetivo, motivo, 0.0f);
}

/* Uq de los motores del ensayo: u >= 0 y el sentido de la rampa en curso */
static void arr_mandar(float u)
{
    const float sentido = (E->ensayos.arr.k % 2 == 0) ? 1.0f : -1.0f;
    for (int i = 0; i < 2; i++) {
        const float lado = (E->ensayos.arr.objetivo == ARR_OBJ_GIRO && i == 1) ? -1.0f : 1.0f;
        if (arr_usa(i)) MOT[i]->target = (float)E->eq.signo[i] * sentido * lado * u;
    }
}

/* Velocidad de la(s) rueda(s) del ensayo (rad/s) */
static float arr_vel(void)
{
    const float w0 = (float)E->eq.signo[0] * MOT[0]->shaft_velocity;
    const float w1 = (float)E->eq.signo[1] * MOT[1]->shaft_velocity;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC1) return w0;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC2) return w1;
    if (E->ensayos.arr.objetivo == ARR_OBJ_GIRO) return 0.5f * (w0 - w1);
    return 0.5f * (w0 + w1);
}

/* Angulo de la(s) rueda(s) del ensayo (rad) */
static float arr_angulo(void)
{
    const float a0 = (float)E->eq.signo[0] * MOT[0]->shaft_angle;
    const float a1 = (float)E->eq.signo[1] * MOT[1]->shaft_angle;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC1) return a0;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC2) return a1;
    if (E->ensayos.arr.objetivo == ARR_OBJ_GIRO) return 0.5f * (a0 - a1);
    return 0.5f * (a0 + a1);
}

/* Si el motor i participa en el ensayo de arranque */
bool arr_usa(int i)
{
    return E->ensayos.arr.objetivo == ARR_OBJ_LAS_DOS || E->ensayos.arr.objetivo == ARR_OBJ_GIRO || E->ensayos.arr.objetivo == i;
}

/* Pulso de par T: registra la respuesta y lo cierra al acabar la ventana */
void ley_pulso_pasada(int64_t ahora, float err_gr, float u)
{
    const int64_t dtp = ahora - E->ensayos.pulso.t0_us;
    if (E->ensayos.pulso.n < EQ_PULSO_N) {
        E->ensayos.pulso.t_us[E->ensayos.pulso.n] = (uint32_t)dtp;
        E->ensayos.pulso.err[E->ensayos.pulso.n]  = err_gr;
        E->ensayos.pulso.n++;
    }
    if (fabsf(u) > E->ensayos.pulso.u_max) E->ensayos.pulso.u_max = fabsf(u);
    if (fabsf(u) >= EQ_SAT_FRAC * EQ_TECHO_V) E->ensayos.pulso.n_sat++;
    if (dtp >= (int64_t)EQ_PULSO_VENTANA_MS * 1000) {
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.pulso.estado = 2;
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        avisar(AV_EQ_PULSO_FIN, -1, 0, 0.0f);
    }
}

/* T: pulso de par en equilibrio */
void orden_eq_pulso(void)
{
    if (!lazo_sesion_eq() || !E->eq.on) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_NO_EQ, 0); return; }
    if (E->ensayos.pulso.estado != 0)       { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_YA, 0); return; }
    const int64_t ahora = esp_timer_get_time();
    const float desde_s = (float)(ahora - E->eq.t0_us) / US_POR_S;
    if (desde_s < (float)EQ_PULSO_ESPERA_MS / 1000.0f) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ESPERA, desde_s); return; }
    eq_imu_t f;
    eq_foto(&f);
    const float err = f.pitch_gr - E->eq.th0_gr;
    if (fabsf(err) >= EQ_PULSO_ERR_INI_GR) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ERR, err); return; }
    E->ensayos.pulso.k++;
    E->ensayos.pulso.amp = EQ_PULSO_V[E->ensayos.pulso_idx];
    E->ensayos.pulso.t_entrada_s = desde_s;
    E->ensayos.pulso.n = 0;
    E->ensayos.pulso.u_max = 0.0f;
    E->ensayos.pulso.n_sat = 0;
    E->ensayos.pulso.th0_ini = E->eq.th0_gr;
    E->ensayos.pulso.interrumpido = false;
    E->ensayos.pulso.motivo_fin = 0;
    E->ensayos.pulso.kp = EQ_KP[E->eq.kp_idx];
    E->ensayos.pulso.kd = E->eq.kd_v;
    E->ensayos.pulso.kv = EQ_KV[E->eq.kv_idx];
    E->ensayos.pulso.trim = EQ_TRIM[E->eq.trim_idx];
    E->ensayos.pulso.imu_hz = IMU_HZ_ESC[E->imu.hz_aplicada];
    E->ensayos.pulso.t0_us = ahora;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.pulso.estado = 1;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_EQ_PULSO_INI, -1, 0, desde_s);
    if (E->pos.seg.estado == 0) seg_empezar(1, E->ensayos.pulso.k, ahora, E->pos.x_cm, E->pos.xref_cm);
}

/* a: objetivo +20 grados en modo angulo */
void orden_obj(int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    E->robot.obj_20 = !E->robot.obj_20;
    for (int i = 0; i < 2; i++) {
        MOT[i]->target = lazo_base()[i] + (E->robot.obj_20 ? OBJ_AMPLITUD_RAD : 0.0f);
    }
    avisar(AV_OBJ, -1, 0, 0);
}

/* +/-: escalon de tension */
void orden_escalon_uq(orden_t o, int est, int64_t *t_pico_us)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }   /* el bloqueo va SIEMPRE a 2,8 V */
    const int e = E->robot.escalon + (o == ORD_SUBIR ? 1 : -1);
    if (e >= N_ESCALONES) { avisar(AV_RECHAZO, -1, RZ_TECHO, 0); return; }
    if (e < 0)            { avisar(AV_RECHAZO, -1, RZ_SUELO, 0); return; }
    E->robot.escalon = e;
    fijar_uq_max(MOT[0], UQ_ESCALON[e]);
    fijar_uq_max(MOT[1], UQ_ESCALON[e]);
    if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
    else                      E->robot.pico_queda_s = 0;
    avisar(AV_UQ, -1, 0, 0);
}

/* t: periodo del lazo */
void orden_periodo(int est)
{
    if (est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    E->robot.periodo = (E->robot.periodo + 1) % N_PERIODOS;
    avisar(AV_PERIODO, -1, 0, 0);
}

/* b: ensayo de 10 minutos */
void orden_ensayo(int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    g_ensayo_t0_us  = esp_timer_get_time();
    E->ensayos.fin_us = g_ensayo_t0_us + (int64_t)ENSAYO_S * US_POR_S_ENTERO;
    E->ensayos.en_marcha = 1;
    E->robot.obj_20 = 0;
    for (int i = 0; i < 2; i++) MOT[i]->target = lazo_base()[i];
    avisar(AV_ENSAYO, -1, 0, (float)ENSAYO_S);
}

/* z: vigilante I2C */
void orden_vigilante(void)
{
    E->imu.vigilante = !E->imu.vigilante;
    avisar(AV_VIGILANTE, -1, 0, 0);
}

/* p/o: ganancia P del lazo de velocidad */
void orden_p_vel(orden_t o, int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    const int k = E->robot.p_idx + (o == ORD_P_BAJA ? 1 : -1);
    if (k >= N_P_VEL) { avisar(AV_RECHAZO, -1, RZ_P_SUELO, 0); return; }
    if (k < 0)        { avisar(AV_RECHAZO, -1, RZ_P_TECHO, 0); return; }
    E->robot.p_idx = k;
    motor1.PID_velocity.P = P_VEL_ESCALON[k];
    motor2.PID_velocity.P = P_VEL_ESCALON[k];
    avisar(AV_P, -1, 0, 0);
}

/* Ensayo de 10 minutos: alterna el objetivo cada PASO_OBJ_S */
void lazo_ensayo_10min(int64_t t0)
{
        const int fase = (int)((t0 - g_ensayo_t0_us) / ((int64_t)PASO_OBJ_S * US_POR_S_ENTERO));
        const bool alto = (fase & 1) != 0;
        for (int i = 0; i < 2; i++) {
            MOT[i]->target = lazo_base()[i] + (alto ? OBJ_AMPLITUD_RAD : 0.0f);
        }
}

/* M: serie del ensayo de arranque */
void orden_arr(int est)
{
    if (est != EST_LAZO || lazo_sesion_eq() || E->ensayos.en_marcha || E->ensayos.bloqueo) { avisar(AV_RECHAZO, -1, RZ_ARR_ESTADO, 0); return; }
    E->robot.escalon = ESCALON_CONTINUO;                    /* fuera el pico de 4,2 V si lo hubiera */
    E->robot.pico_queda_s = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset((void *)&E->ensayos.arr, 0, sizeof(E->ensayos.arr));
    E->ensayos.arr.objetivo = E->ensayos.arr_obj;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);   /* 2,8 V: la rampa nunca pasa de 1,5 */
        if (!arr_usa(i)) continue;
        m->target = 0.0f;                            /* 0 V antes de cambiar de modo: sin golpe */
        m->controller = MotionControlType::torque;
    }
    E->ensayos.arr.a_serie = arr_angulo();
    E->ensayos.arr.fase = 0;
    E->ensayos.arr.t_fase_us = esp_timer_get_time();
    E->ensayos.arr.activo = 1;
    avisar(AV_ARR_INI, E->ensayos.arr.objetivo, 0, 0.0f);
}

/* 1/2: prueba de motor bloqueado */
void orden_bloqueo(orden_t o, int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    const int k = (o == ORD_BLOQUEO1) ? 0 : 1;
    E->robot.escalon = ESCALON_CONTINUO;
    fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
    fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
    E->robot.pico_queda_s = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset(&E->ensayos.bloqueo_med, 0, sizeof(E->ensayos.bloqueo_med));
    E->ensayos.bloqueo_med.activo = 1;
    E->ensayos.bloqueo_med.motor  = k;
    E->ensayos.bloqueo_med.t0_us  = esp_timer_get_time();
    E->ensayos.bloqueo_med.base   = MOT[k]->shaft_angle;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    MOT[k]->target = E->ensayos.bloqueo_med.base + BLOQUEO_OBJ_RAD;
    E->ensayos.bloqueo = 1;
    E->ensayos.bloqueos++;
    avisar(AV_BLOQUEO, k, 0, E->ensayos.bloqueo_med.base * RAD_A_GRADOS);
}

/* Prueba de motor bloqueado: acumula y la cierra a los BLOQUEO_MS */
void lazo_bloqueo(int64_t t0)
{
        const int k = E->ensayos.bloqueo_med.motor;
        BLDCMotor *m = MOT[k];
        const float uq  = m->voltage.q;
        const float auq = fabsf(uq);
        const float mov = m->shaft_angle - E->ensayos.bloqueo_med.base;
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.bloqueo_med.n++;
        if (auq >= BLOQUEO_SAT * UQ_ESCALON[ESCALON_CONTINUO]) E->ensayos.bloqueo_med.n_sat++;
        if (auq > E->ensayos.bloqueo_med.uq_max) E->ensayos.bloqueo_med.uq_max = auq;
        E->ensayos.bloqueo_med.uq_sum += auq;
        if (fabsf(mov) > E->ensayos.bloqueo_med.mov_max) E->ensayos.bloqueo_med.mov_max = fabsf(mov);
        E->ensayos.bloqueo_med.uq = uq; E->ensayos.bloqueo_med.ua = m->Ua; E->ensayos.bloqueo_med.ub = m->Ub; E->ensayos.bloqueo_med.uc = m->Uc; E->ensayos.bloqueo_med.mov = mov;
        const bool fin = (t0 - E->ensayos.bloqueo_med.t0_us) >= (int64_t)BLOQUEO_MS * 1000;
        if (fin) {
            E->ensayos.bloqueo_med.ms = (int)((t0 - E->ensayos.bloqueo_med.t0_us) / 1000);
            E->ensayos.bloqueo_med.activo = 0;
        }
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        if (fin) {
            m->target = E->ensayos.bloqueo_med.base;
            E->ensayos.bloqueo = 0;
            avisar(AV_BLOQUEO_FIN, k, 0, 0.0f);
        }
}

/* Recibe el estado compartido (desde app_main) */
void vega_ensayos_iniciar(vega_estado_t *e)
{
    E = e;
}

static bool        g_cap_activa = false;
static int64_t     g_cap_fin_us = 0;
static uint32_t    g_cap_n = 0;
static bool        g_cap_ini_ok = false;
static imu_robot_t g_cap_ini;
static float       g_cap_pico[3];
static volatile uintptr_t s_dir_panico = 0;

void ens_captura_tecla(void)
{
    if (g_cap_activa) { ESP_LOGW(TAG, "PRUEBA DE SIGNOS: ya hay una en marcha"); return; }
    g_cap_ini_ok = imu_robot(&g_cap_ini);
    g_cap_pico[0] = g_cap_pico[1] = g_cap_pico[2] = 0.0f;
    g_cap_fin_us = esp_timer_get_time() + (int64_t)IMU_CAPTURA_MS * 1000;
    g_cap_n++;
    g_cap_activa = true;
    ESP_LOGW(TAG, "PRUEBA DE SIGNOS u %" PRIu32 ": %d s de captura YA. Inclina el robot a la postura y quedate quieto "
                  "en ella hasta que salga la linea 'IMU u %" PRIu32 "'", g_cap_n, IMU_CAPTURA_MS / 1000, g_cap_n);
}

/* Tecla u, cada tick: picos de la prueba de signos y, al acabar, la linea IMU u */
void ens_captura_tick(const imu_robot_t &r)
{
    if (!g_cap_activa) return;

    const float g[3] = { r.gx, r.gy, r.gz };
    for (int k = 0; k < 3; k++) if (fabsf(g[k]) > fabsf(g_cap_pico[k])) g_cap_pico[k] = g[k];
    if (esp_timer_get_time() < g_cap_fin_us) return;

    g_cap_activa = false;
    const imu_robot_t &a = g_cap_ini;
    float dyaw = g_cap_ini_ok ? (r.yaw - a.yaw) : 0.0f;
    while (dyaw > MEDIA_VUELTA_GR) dyaw -= VUELTA_GR;
    while (dyaw < -MEDIA_VUELTA_GR) dyaw += VUELTA_GR;
    ESP_LOGW(TAG, "IMU u %" PRIu32 " | FINAL pitch %+.1f roll %+.1f yaw %+.1f gr | CAMBIO pitch %+.1f roll %+.1f gr"
                  " | PICO gx %+.3f gy %+.3f gz %+.3f rad/s | montaje IMU %d gr | esperado: morro abajo -> pitch + y gy +;"
                  " ladeado a la izquierda -> roll - y gx - | CAMBIO yaw %+.1f gr yaw_g %+.1f gr | esperado (fase 18):"
                  " girado a SU izquierda (antihorario visto desde arriba) -> yaw + y gz +",
             g_cap_n, (double)r.pitch, (double)r.roll, (double)r.yaw,
             g_cap_ini_ok ? (double)(r.pitch - a.pitch) : 0.0, g_cap_ini_ok ? (double)(r.roll - a.roll) : 0.0,
             (double)g_cap_pico[0], (double)g_cap_pico[1], (double)g_cap_pico[2], (int)IMU_GIRO_MONTAJE_GRADOS,
             (double)dyaw, g_cap_ini_ok ? (double)(r.yaw_g - a.yaw_g) : 0.0);
}

static void __attribute__((noinline)) panico_de_prueba(void)
{
    volatile uint32_t *const p = (volatile uint32_t *)s_dir_panico;
    *p = 0xDEADBEEFu;
}

/* Tecla P P: panico de prueba con los motores parados */
void ens_panico_tecla(void)
{
    static int64_t t_primera = 0;
    const int est = E->robot.estado;
    if (est == EST_LAZO || est == EST_ARRANCANDO) {
        ESP_LOGW(TAG, "PANICO DE PRUEBA rechazado: solo con los motores DESHABILITADOS (ESPACIO primero). "
                      "En un panico el MCPWM seguiria sacando la ultima Uq hasta el reinicio");
        t_primera = 0;
        return;
    }
    const int64_t ahora = esp_timer_get_time();
    const int64_t dt = ahora - t_primera;
    if (t_primera == 0 || dt < (int64_t)PANICO_SEPARACION_MS * 1000 || dt > (int64_t)PANICO_VENTANA_MS * 1000) {
        t_primera = ahora;
        ESP_LOGW(TAG, "PANICO DE PRUEBA: pulsa P OTRA VEZ antes de %d s para provocarlo (la placa se reiniciara)",
                 PANICO_VENTANA_MS / 1000);
        return;
    }
    for (int i = 0; i < 2; i++) { E->servo.pata[i].activo = false; E->servo.pata[i].modo = SERVO_PARADO; servo_aplicar(i); }
    ESP_LOGE(TAG, "PANICO DE PRUEBA EN 1 s: escritura deliberada en la direccion 0 desde panico_de_prueba(). "
                  "Tiene que salir 'Guru Meditation Error', los registros y un Backtrace que el monitor traduce a "
                  "funcion y linea; despues, reinicio y 'reset 4 (PANIC)' en cada linea. Arranque n. %" PRIu32,
             E->prod.arranques);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));
    panico_de_prueba();
}

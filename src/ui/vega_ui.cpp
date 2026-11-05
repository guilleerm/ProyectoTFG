/* VEGA ui: teclas, ayuda y lineas de registro de la consola (los avisos, en vega_avisos.cpp). */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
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
extern "C" {
#include "bno08x_hal_spi.h"
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_imu.h"
#include "vega_lazo.h"
#include "vega_mando.h"
#include "vega_ui.h"
#include "vega_ui_interno.h"

static const char *TAG = "robot";
static vega_estado_t *E = NULL;
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);

static void recoger_ventana(vent_t *v, uint32_t *pasadas);
static void recoger_imu(imu_est_t *d);
static void resumen(const char *quien, uint32_t segundos);
static char en_mandada(void);
static void marca(void);
static void ens_captura_tecla(void);
static void cal_pendulo_tecla(void);
static void pend_analizar(void);
static void cal_pendulo_tick(const imu_robot_t &r);
static void ens_captura_tick(const imu_robot_t &r);
static float cal_pendulo_T(int p);
static void imu_tick(void);
static void eq_linea(void);
static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l);
static void __attribute__((noinline)) panico_de_prueba(void);
static void ens_panico_tecla(void);
static void tecla(char c);
static void leer_teclado(void);

static volatile float   g_bat_ultima = NAN;        /* ultima lectura del divisor (V) */
static uint32_t g_teclas = 0, g_descartados = 0, g_marcas = 0;
static uint32_t g_autorrepeticion = 0;      /* bytes tirados por autorrepeticion */
static float    g_bat_min = 99.0f, g_bat_max = 0.0f;
static int      g_pin_max_mv = 0;
static uint32_t g_bat_sat = 0, g_bat_err = 0;
static uint32_t g_aviso_bat = 0;
static volatile float g_alt_T[ALT_N] = { 0.0f, 0.0f, 0.0f };     /* periodo del pendulo (s), 0 = sin medir */

/* Ultima tension de bateria leida por la tarea de informe (V) */
float ui_bat_ultima(void)
{
    return g_bat_ultima;
}

const char *nombre_sentido(int s)
{
    if (s == (int)Direction::CW)  return "CW (+1)";
    if (s == (int)Direction::CCW) return "CCW (-1)";
    return "?";
}

/* Copias de las ventanas (una sola vez por linea de informe) */
static void recoger_ventana(vent_t *v, uint32_t *pasadas)
{
    portENTER_CRITICAL(&E->sync.mux_lazo);
    *v = E->medida.vent;
    E->medida.vent.n = 0;
    E->medida.vent.dt_max = 0;
    E->medida.vent.calc_max = E->medida.vent.calc_sum = 0;
    E->medida.vent.resto_max = E->medida.vent.resto_sum = 0;
    E->medida.vent.sobre_T = E->medida.vent.sobre_08T = E->medida.vent.pasada_larga = 0;
    for (int i = 0; i < 2; i++) {
        E->medida.vent.i2c_max[i] = E->medida.vent.i2c_sum[i] = 0;
        E->medida.vent.lf_max[i] = E->medida.vent.lf_sum[i] = 0;
        E->medida.vent.mv_max[i] = E->medida.vent.mv_sum[i] = 0;
        E->medida.vent.pos_min[i] = E->medida.vent.pos_max[i] = E->medida.vent.pos_sum[i] = 0.0f;
        E->medida.vent.uq_max[i] = E->medida.vent.uq_sum[i] = 0.0f;
    }
    *pasadas = E->medida.pasadas_total;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Copia del estado de la IMU */
static void recoger_imu(imu_est_t *d)
{
    portENTER_CRITICAL(&E->imu.mux);
    *d = E->imu.est;
    E->imu.est.lat_sum_us = 0;
    E->imu.est.lat_n = 0;
    E->imu.est.lat_max_us = 0;
    E->imu.est.bno_lat_n = 0;
    portEXIT_CRITICAL(&E->imu.mux);
}

/* Resumen: la tabla por periodo y los contadores (lo que se cita) */
static void resumen(const char *quien, uint32_t segundos)
{
    const esp_reset_reason_t motivo = esp_reset_reason();
    acum_t a[N_PERIODOS];
    uint32_t pasadas;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memcpy(a, E->medida.periodos, sizeof(a));
    pasadas = E->medida.pasadas_total;
    portEXIT_CRITICAL(&E->sync.mux_lazo);

    ESP_LOGW(TAG, "================= RESUMEN %s =================", quien);
    ESP_LOGW(TAG, "duracion citada %" PRIu32 " s | pasadas del lazo desde el arranque %" PRIu32
                  " | periodo en vigor %d ms | Uq max %.1f V | P vel %.2f",
             segundos, pasadas, PERIODO_MS[E->robot.periodo], (double)UQ_ESCALON[E->robot.escalon],
             (double)P_VEL_ESCALON[E->robot.p_idx]);
    ESP_LOGW(TAG, "criterio del lazo: cada pasada cabe si CALCULO <= 0,8 x periodo (0,8 = eleccion del procedimiento)");
    for (int k = 0; k < N_PERIODOS; k++) {
        const uint32_t T = (uint32_t)a[k].periodo_ms * 1000u;
        const float pct_T   = a[k].n ? (100.0f * a[k].sobre_T   / a[k].n) : 0.0f;
        const float pct_08T = a[k].n ? (100.0f * a[k].sobre_08T / a[k].n) : 0.0f;
        if (a[k].n == 0) {
            ESP_LOGW(TAG, "  periodo %d ms: sin datos (no se ha ensayado)", a[k].periodo_ms);
            continue;
        }
        ESP_LOGW(TAG, "  periodo %d ms (%u Hz): %" PRIu32 " pasadas | CALCULO max %" PRIu32 " us (%.0f %% de T) | "
                      "dt max %" PRIu32 " us | por trozos max: i2c1 %" PRIu32 " lf1 %" PRIu32 " mv1 %" PRIu32
                      " i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " resto %" PRIu32 " | "
                      "no caben: %" PRIu32 " (%.1f %%) sobre T, %" PRIu32 " (%.1f %%) sobre 0,8T",
                 a[k].periodo_ms, 1000 / a[k].periodo_ms, a[k].n, a[k].calc_max,
                 100.0f * a[k].calc_max / (float)T, a[k].dt_max, a[k].i2c_max[0], a[k].lf_max[0],
                 a[k].mv_max[0], a[k].i2c_max[1], a[k].lf_max[1], a[k].mv_max[1], a[k].resto_max,
                 a[k].sobre_T, pct_T, a[k].sobre_08T, pct_08T);
    }
    imu_est_t im;
    recoger_imu(&im);
    const uint32_t lat_med = (im.lat_n > 0) ? (im.lat_sum_us / im.lat_n) : 0;
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();
    ESP_LOGW(TAG, "IMU: %" PRIu32 " informes | huecos de secuencia %" PRIu32 " | tramas SPI %" PRIu32
                  " ok / %" PRIu32 " descartadas | BAD_SN %" PRIu32 " (%" PRIu32 " despues del 1er informe) | "
                  "latencia H_INTN max %" PRIu32 " us desde el arranque, sin el primer vaciado (media de la ultima ventana %" PRIu32 " us) | "
                  "sin flancos 1 s: %" PRIu32 " | escrituras %" PRIu32
                  " (aplazadas %" PRIu32 ", resets %" PRIu32 ")",
             im.rv_total, im.huecos, st->frames_ok, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_arr_us, lat_med, im.sin_flancos_1s, st->writes_ok,
             st->writes_deferred, st->resets_for_write);
    ESP_LOGW(TAG, "encoders: ENC1 %" PRIu32 " lecturas, %" PRIu32 " fallos | ENC2 %" PRIu32 " lecturas, %" PRIu32
                  " fallos | vigilante: 0x36 contesto %" PRIu32 " (ENC1) y %" PRIu32 " (ENC2) de %" PRIu32
                  " tandas de 5 s | SIN barridos del bus (fase 12)",
             enc1.lecturas, enc1.errores, enc2.lecturas, enc2.errores,
             E->imu.vig_0x36[0], E->imu.vig_0x36[1], E->imu.vig_tandas);
    ESP_LOGW(TAG, "bateria (divisor, ratio %.4f): min %.2f V, max %.2f V | pin max %d mV | lecturas saturadas %" PRIu32
                  " | errores %" PRIu32 " | avisos < %.1f V: %" PRIu32,
             (double)BAT_RATIO, (double)g_bat_min, (double)g_bat_max, g_pin_max_mv, g_bat_sat, g_bat_err,
             (double)AVISO_BAT_V, g_aviso_bat);
    ESP_LOGW(TAG, "servos: LEDC %s, f %" PRIu32 " Hz | S1 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32
                  ") | S2 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32 ") | %s",
             E->servo.ledc_ok ? "OK" : "NO", E->servo.ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             E->servo.pata[0].actual_us, E->servo.pata[0].duty, (double)duty_a_us(E->servo.pata[0].duty), E->servo.pata[0].err_ledc,
             E->servo.pata[1].actual_us, E->servo.pata[1].duty, (double)duty_a_us(E->servo.pata[1].duty), E->servo.pata[1].err_ledc,
             (E->servo.pata[0].activo || E->servo.pata[1].activo) ? "con pulsos" : "sin pulsos");
    ESP_LOGW(TAG, "cortes automaticos %" PRIu32 " | ensayos de bloqueo %" PRIu32 " | heap minimo %" PRIu32
                  " B | teclas %" PRIu32 " descartados %" PRIu32 " (autorrepeticion %" PRIu32 ") marcas %" PRIu32,
             E->robot.cortes, E->ensayos.bloqueos, esp_get_minimum_free_heap_size(), g_teclas, g_descartados,
             g_autorrepeticion, g_marcas);
    ESP_LOGW(TAG, "NVS: datos de produccion %s%s | arranque n. %" PRIu32 " | ultimo apagado (antes de este arranque): %s",
             E->prod.ok ? "" : "NO VALIDOS: ", E->prod.motivo, E->prod.arranques,
             E->prod.apagado_en_marcha == 1 ? "CON EL LAZO CERRADO" : (E->prod.apagado_en_marcha == 0 ? "con los motores parados" : "desconocido"));
    ESP_LOGW(TAG, "reset %d (%s) | uptime %" PRId64 " s | ESP-IDF %s",
             (int)motivo, nombre_reset(motivo), esp_timer_get_time() / US_POR_S_ENTERO, esp_get_idf_version());
    ESP_LOGW(TAG, "comprobaciones de riel (sustituyen al osciloscopio): si el campo reset de las lineas "
                  "hubiera cambiado a 9 (BROWNOUT), el riel bajo de 2,80 V +- 0,05 V (fase 3); "
                  "pulsa m y apunta el minimo que vea el multimetro en el pin 3V3 de la ESP32");
    ESP_LOGW(TAG, "===================================================");
}

/* Imprime los avisos que deja el lazo en la cola */

/* Letra del modo del motor para la linea A */
static char en_mandada(void)
{
    if (E->robot.estado == EST_REPOSO) return '-';
    if ((E->robot.estado == EST_LAZO || E->robot.estado == EST_ARRANCANDO || E->robot.estado == EST_CALIBRANDO)) return '1';
    return '0';
}

/* Tecla m: marca numerada */
static void marca(void)
{
    g_marcas++;
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | t %.1f s | estado %s | periodo %d ms | Uq max %.1f V | "
                  "servos %d/%d us | ensayo %s | EN1 %c EN2 %c -> apunta junto a MARCA %" PRIu32
                  " la lectura del multimetro (con su unidad y donde estaba la punta roja)",
             g_marcas, (double)(esp_timer_get_time() / 1000000.0), NOMBRE_ESTADO[E->robot.estado],
             PERIODO_MS[E->robot.periodo], (double)UQ_ESCALON[E->robot.escalon],
             E->servo.pata[0].actual_us, E->servo.pata[1].actual_us,
             E->ensayos.en_marcha ? "en marcha" : "parado", en_mandada(), en_mandada(), g_marcas);
}

static float       g_pitch_min = PITCH_CENTINELA_GR, g_pitch_max = -PITCH_CENTINELA_GR;
static bool        g_cap_activa = false;
static int64_t     g_cap_fin_us = 0;
static uint32_t    g_cap_n = 0;
static bool        g_cap_ini_ok = false;
static imu_robot_t g_cap_ini;
static float       g_cap_pico[3];

static void ens_captura_tecla(void)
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

static int64_t  g_pend_t0_us = 0, g_pend_fin_us = 0, g_pend_ult_us = 0;
static uint32_t g_pend_k = 0, g_pend_n = 0;
static int      g_pend_post = -1;
static float    g_pend_t[PEND_N];             /* s desde la tecla */
static float    g_pend_gy[PEND_N];            /* rad/s */
static float    g_pend_pitch_s = 0.0f;

/* Tecla 7: captura del pendulo colgado */
static void cal_pendulo_tecla(void)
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
static float cal_pendulo_T(int p)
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
static void cal_pendulo_tick(const imu_robot_t &r)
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

/* Tecla u, cada tick: picos de la prueba de signos y, al acabar, la linea IMU u */
static void ens_captura_tick(const imu_robot_t &r)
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

/* Cada tick: capturas u y 7 */
static void imu_tick(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    if (r.pitch < g_pitch_min) g_pitch_min = r.pitch;
    if (r.pitch > g_pitch_max) g_pitch_max = r.pitch;
    cal_pendulo_tick(r);
    ens_captura_tick(r);
}

/* Linea EQ: cada 100 ms mientras la ley manda */
static void eq_linea(void)
{
    static uint32_t n_linea = 0;
    static int64_t  t0_visto = -1;
    eqv_t v;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    v = E->medida.eq_vent;
    memset(&E->medida.eq_vent, 0, sizeof(E->medida.eq_vent));
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    if (v.n == 0) return;
    const int64_t t0 = E->eq.t0_us;
    if (t0 != t0_visto) { t0_visto = t0; n_linea = 0; }
    n_linea++;
    const float nn = (float)v.n;
    ESP_LOGI(TAG, "EQ n %" PRIu32 " | t %.1f s | Kp %.1f Kd %.2f Kv %.2f | th0 %+.2f | err %+.2f [%+.2f %+.2f] gr | "
                  "gy %+.3f rad/s | u %+.2f [%+.2f %+.2f] V techo %.2f sat %" PRIu32 " | ws %+.1f rad/s | "
                  "av FOC1 %+.0f FOC2 %+.0f gr | cruces %" PRIu32 " | imu edad max %" PRIu32 " ms | "
                  "dt max %" PRIu32 " us calc max %" PRIu32 " us | bat %.2f V | imu %d Hz muestra max %.1f ms | "
                  "x %+.1f xref %+.1f cm dx max %.1f | pos %s %.2f int %+5.2f th0 tope %" PRIu32 " | seg %" PRIu32 " | v %+5.1f cm/s | "
                  "comp %s Uf %.2f V uc %+.3f act %.0f %% | vel %s | rumbo %s psi %+.1f ref %+.1f e %+.1f max %.1f gr | "
                  "ug rms %.2f [%+.2f %+.2f] V tope %" PRIu32 " presu %" PRIu32 " | Kpsi %.1f Kr %.2f | "
                  "ALT %s lam %.2f th0b %+.2f seg %" PRIu32 " | GIRO %" PRIu32 " | T %" PRIu32,
             n_linea, (double)((esp_timer_get_time() - t0) / 1e6), (double)EQ_KP[E->eq.kp_idx],
             (double)E->eq.kd_v, (double)EQ_KV[E->eq.kv_idx], (double)E->eq.th0_gr,
             (double)(v.err_sum / nn), (double)v.err_min, (double)v.err_max, (double)(v.gy_sum / nn),
             (double)(v.u_sum / nn), (double)v.u_min, (double)v.u_max, (double)v.techo, v.n_sat,
             (double)(v.ws_sum / nn), (double)v.av[0], (double)v.av[1], v.cruces, v.edad_max_us / 1000u,
             v.dt_max, v.calc_max, (double)g_bat_ultima, IMU_HZ_ESC[E->imu.hz_aplicada],
             (double)v.muestra_max_us / 1000.0,
             (double)v.x_cm, (double)v.xref_cm, (double)v.dx_max_cm,
             E->pos.on ? "Kx" : "auto", (double)(E->pos.on ? EQ_KX[E->pos.kx_idx] : EQ_TRIM[E->eq.trim_idx]),
             (double)E->pos.int_gr, v.n_th0_tope,
             (E->pos.seg.estado == 1) ? E->pos.seg.k : (uint32_t)0, (double)E->pos.v_filt_cms,
             E->fric.comp_on ? "on" : "off", (double)E->fric.uf_v, (double)(v.uc_sum / nn),
             (double)(100.0f * (float)v.n_comp / nn), E->fric.vel10 ? "10p" : "lib",
             E->giro.on ? GIRO_FUENTE_TXT[E->giro.fuente_vigor] : "off",
             (double)v.psi, (double)v.ref, (double)v.e_psi, (double)v.e_psi_max,
             (double)sqrtf(v.ug_sum2 / nn), (double)v.ug_min, (double)v.ug_max, v.n_gtope, v.n_gpresu,
             (double)EQ_GIRO_KPSI[E->giro.kpsi_idx], (double)EQ_GIRO_KR[E->giro.kr_idx],
             E->alt.rampa_activa ? "RAMPA" : (E->alt.post >= 0 ? ALT_NOMBRE[E->alt.post] : "INTERMEDIA"),
             (double)E->alt.lambda, (double)(E->pos.on ? E->pos.th0_base : E->eq.th0_ref),
             (E->alt.seg.estado != 0) ? E->alt.seg.k : (uint32_t)0,
             (E->giro.seg.estado != 0) ? E->giro.seg.k : (uint32_t)0,
             (E->ensayos.pulso.estado == 1) ? E->ensayos.pulso.k : (uint32_t)0);
}

/* Lineas A, B, I y M de cada segundo */
static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l)
{
    vent_t v;
    uint32_t pasadas;
    recoger_ventana(&v, &pasadas);
    (void)pasadas;
    imu_est_t im;
    recoger_imu(&im);
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();

    static uint32_t rv_prev = 0;
    const float hz_imu = (ventana_us > 0) ? (float)(im.rv_total - rv_prev) * US_POR_S / (float)ventana_us : 0.0f;
    rv_prev = im.rv_total;

    const float hz = (ventana_us > 0) ? (float)v.n * US_POR_S / (float)ventana_us : 0.0f;
    const uint32_t periodo_us = (uint32_t)PERIODO_MS[E->robot.periodo] * 1000u;
    const uint32_t calc = v.calc_max;
    const char *cabe = (calc <= (uint32_t)(MARGEN_CABE * periodo_us)) ? "CABE"
                     : (calc <= periodo_us ? "JUSTO" : "NO CABE");

    ESP_LOGI(TAG, "A n %" PRIu32 " | t %.1f s | %s | lazo %d ms (%d Hz) %s%s | Uq max %.1f V%s%s%s"
                  "| CALCULO max %" PRIu32 " us (%.0f %% de T) | DESGLOSE max us: i2c1 %" PRIu32 " lf1 %" PRIu32
                  " mv1 %" PRIu32 " | i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " | resto %" PRIu32
                  " | dt max %" PRIu32 " | no caben (T / 0,8T): %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | lazo medio %.0f Hz | largas %" PRIu32 " | EQ %s",
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[E->robot.estado], PERIODO_MS[E->robot.periodo],
             1000 / PERIODO_MS[E->robot.periodo], v.n ? "" : "SIN PASADAS DE LAZO ",
             cabe, (double)UQ_ESCALON[E->robot.escalon],
             E->robot.pico_queda_s > 0 ? " PICO" : "", E->ensayos.en_marcha ? " ENSAYO" : "", E->ensayos.bloqueo ? " BLOQUEO " : " ",
             calc, 100.0f * (float)calc / (float)periodo_us,
             v.i2c_max[0], v.lf_max[0], v.mv_max[0], v.i2c_max[1], v.lf_max[1], v.mv_max[1],
             v.resto_max, v.dt_max, v.sobre_T, v.sobre_08T, v.n, (double)hz, v.pasada_larga,
             E->eq.on ? "si" : "no");

    if (v.n > 0) {
        const float k = RAD_A_GRADOS;
        ESP_LOGI(TAG, "M n %" PRIu32 " | lazo %d ms P %.2f Uq max %.1f V | M1 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V"
                      " | M2 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V | patas L %d R %d us",
                 n, PERIODO_MS[E->robot.periodo], (double)P_VEL_ESCALON[E->robot.p_idx], (double)UQ_ESCALON[E->robot.escalon],
                 (double)(v.pos_sum[0] / v.n * k), (double)(v.pos_min[0] * k), (double)(v.pos_max[0] * k),
                 (double)(v.uq_sum[0] / v.n), (double)v.uq_max[0],
                 (double)(v.pos_sum[1] / v.n * k), (double)(v.pos_min[1] * k), (double)(v.pos_max[1] * k),
                 (double)(v.uq_sum[1] / v.n), (double)v.uq_max[1],
                 E->servo.pata[0].activo ? E->servo.pata[0].actual_us : 0, E->servo.pata[1].activo ? E->servo.pata[1].actual_us : 0);
    }

    char bat_txt[16];
    if (isnan(bat)) snprintf(bat_txt, sizeof(bat_txt), "%s", l->error ? "ERROR" : "SATURADA");
    else            snprintf(bat_txt, sizeof(bat_txt), "%.2f V", (double)bat);

    imu_robot_t ir;
    static uint32_t gyro_prev = 0;
    const float hz_gyro = (ventana_us > 0) ? (float)(im.gyro_total - gyro_prev) * US_POR_S / (float)ventana_us : 0.0f;
    gyro_prev = im.gyro_total;
    if (imu_robot(&ir)) {
        ESP_LOGI(TAG, "I n %" PRIu32 " | pitch %+.2f [%+.2f %+.2f] roll %+.2f yaw %+.1f gr | gx %+.3f gy %+.3f gz %+.3f rad/s"
                      " | giro %.1f Hz | montaje IMU %d gr | yaw_g %+.2f gr | rv acc %.1f gr cal %d",
                 n, (double)ir.pitch, (double)g_pitch_min, (double)g_pitch_max, (double)ir.roll, (double)ir.yaw,
                 (double)ir.gx, (double)ir.gy, (double)ir.gz, (double)hz_gyro, (int)IMU_GIRO_MONTAJE_GRADOS,
                 (double)ir.yaw_g, (double)ir.rv_acc, ir.rv_cal);
    } else {
        ESP_LOGI(TAG, "I n %" PRIu32 " | IMU SIN DATOS | montaje IMU %d gr", n, (int)IMU_GIRO_MONTAJE_GRADOS);
    }
    g_pitch_min = PITCH_CENTINELA_GR;
    g_pitch_max = -PITCH_CENTINELA_GR;
    ESP_LOGI(TAG, "B n %" PRIu32 " | ENC1 %+9.2f gr err %" PRIu32 " | ENC2 %+9.2f gr err %" PRIu32
                  " | IMU %.1f Hz (pedidos %d) huecos %" PRIu32 " desc %" PRIu32 " BAD_SN %" PRIu32 "(%" PRIu32
                  ") lat max %" PRIu32 " us (1 s) arr %" PRIu32 " us bno lat %" PRId32 "..%" PRId32 " us inval %" PRIu32
                  " | servos S1 %d us S2 %d us %s err LEDC %" PRIu32 "/%" PRIu32
                  " f %" PRIu32 " Hz | bat %s | bat min/max %.2f/%.2f V pin %d mV sat %" PRIu32
                  " err %" PRIu32 " | vig 0x36 %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | cortes %" PRIu32 " | marcas %" PRIu32 " teclas %" PRIu32 " desc %" PRIu32
                  " | heap %" PRIu32 " | nvs %s arr %" PRIu32 " apag %s | reset %d (%s)",
             n, (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores,
             (double)hz_imu, IMU_HZ_ESC[E->imu.hz_aplicada], im.huecos, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_us, im.lat_max_arr_us,
             im.bno_lat_n ? im.bno_lat_min_us : (int32_t)0, im.bno_lat_n ? im.bno_lat_max_us : (int32_t)0,
             im.muestra_invalida,
             E->servo.pata[0].actual_us, E->servo.pata[1].actual_us,
             (E->servo.pata[0].modo == SERVO_LENTO || E->servo.pata[1].modo == SERVO_LENTO) ? "lento" :
             ((E->servo.pata[0].modo == SERVO_RAPIDO || E->servo.pata[1].modo == SERVO_RAPIDO) ? "rapido" : "parado"),
             E->servo.pata[0].err_ledc, E->servo.pata[1].err_ledc, E->servo.ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             bat_txt,
             (double)g_bat_min, (double)g_bat_max, l->mv_pin, g_bat_sat, g_bat_err,
             E->imu.vig_0x36[0], E->imu.vig_0x36[1], E->imu.vig_tandas,
             E->robot.cortes, g_marcas, g_teclas, g_descartados, esp_get_minimum_free_heap_size(),
             E->prod.ok ? "OK" : "NO", E->prod.arranques,
             E->prod.apagado_en_marcha == 1 ? "LAZO" : (E->prod.apagado_en_marcha == 0 ? "parado" : "?"),
             (int)motivo, nombre_reset(motivo));
}

/* Lista de teclas */
void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR | c CALIBRAR initFOC los dos (RUEDAS EN EL AIRE) | k grabar en la NVS lo medido con c | "
                  "n grabar NVS fase 10 / N borrar NVS (motores parados) | g ARRANQUE DE PRODUCCION (con "
                  "la NVS) + LAZO | t periodo (arranca en 3 ms; 3/5/1/2 ms) | a objetivo 0/+20 grados | "
                  "+/- Uq max (2,0/2,8/4,2 V) | b ENSAYO 10 MIN | 1 / 2 BLOQUEO de FOC1 / FOC2 (3 s, 2,8 V) | "
                  "s patas enganchar (nominal L 1424 / R 1571 us) / soltar | v barrido lento de limite a limite | "
                  "u PRUEBA DE SIGNOS DE LA IMU | x PRUEBA DEL ENCODER (una vuelta de cada rueda) | l MEDIR TABLA DEL ENCODER / L grabarla | z vigilante I2C ON/OFF | "
                  "m MARCA | j resumen | P P panico de prueba (motores parados) | ESPACIO parar motores (las patas siguen "
                  "sujetas) | h ayuda");
    ESP_LOGI(TAG, "TECLAS EQUILIBRIO (fase 14): r SIGNOS DE LAS RUEDAS (en ARMADO: rodar el robot 10 cm adelante en 3 s) | "
                  "e THETA0 (1 s quieto en el punto en que no pesa) | q ENTRAR / SALIR del equilibrio | f/F Kp sube/baja | "
                  "d/D Kd sube/baja | y/Y Kv sube/baja | A theta0 automatico 0/0,2/0,4/0,8 | G sujecion de rumbo si/no | orden: i, s, g, e, q (los signos de las ruedas ya van fijos: r solo los comprueba) | en equilibrio solo valen ESPACIO, q, "
                  "f F d D y Y, m, j, u, z, h | ESPACIO baja los EN de los drivers desde el teclado");
    ESP_LOGI(TAG, "TECLAS FASE 19 (la altura) | < baja una postura, > sube una (BAJA / NOMINAL / ALTA; con las patas "
                  "enganchadas: en REPOSO/ARMADO o EN EQUILIBRIO) | * tiempo de la rampa 1/2/3/4 s de baja a alta (arranca en "
                  "2) | / tabla de theta0 y Kd APAGADA / SALTO / INTERPOLA (arranca en SALTO) y la imprime | e EN EQUILIBRIO: "
                  "mide el theta0 de la postura (1 s, no cambia nada) | = quieto de 30 s en la postura (en equilibrio) | 7 "
                  "pendulo colgado 12 s (motores sin par, robot boca abajo) | ESPACIO congela la rampa");
    ESP_LOGI(TAG, "TECLAS FASE 18 (rumbo mandado) | en equilibrio: 0 rumbo de entrada | 3 +15 gr (a SU izquierda) | "
                  "4 -15 gr (derecha) | 5 +45 gr (izquierda) | 6 -45 gr (derecha): un escalon es la diferencia entre dos "
                  "(30 gr = 4 y luego 3; 90 gr = 6 y luego 5) | C/V Kpsi sube/baja | . / , Kr sube/baja | G sujecion "
                  "si/no | fuera: I fuente del rumbo (IMU / GIROSCOPO / RUEDAS) | Z hasta GIRO y M: signo del giro EN EL AIRE");
    ESP_LOGI(TAG, "TECLAS FASE 15 (el rebote): H tasa de la IMU 100/200/400 Hz (FUERA del equilibrio; la linea B dice "
                  "la real) | T PULSO de par en equilibrio (+A V a las dos ruedas 150 ms, registro de 4 s, linea EQ T) | "
                  "U amplitud del pulso 0,5/1,0/1,5/2,0 V (arranca en 0,5) | Kd ya sube hasta 6,0 con d");
    ESP_LOGI(TAG, "TECLAS FASE 16 (quedarse quieto): X termino de posicion si/no (apaga / devuelve el theta0 automatico) | "
                  "K/J Kx sube/baja (0,01..0,4 gr/cm, arranca en 0,02) | B factor de Kxd 1/0/0,5 del critico | "
                  "S signo del termino (solo FUERA del equilibrio) | R xref = aqui | E escalon: xref = x + 5 cm "
                  "(con el termino encendido; linea EQ POS) | el pulso T tambien abre un seguimiento EQ POS de 10 s");
    ESP_LOGI(TAG, "TECLAS FASE 17 (friccion y estimador): Z rueda del ensayo de arranque FOC1 / FOC2 / LAS DOS | "
                  "M ensayo de arranque (en LAZO, fuera del equilibrio; lineas ARR) | O compensacion de friccion si/no | "
                  "8 / 9 U_f baja / sube 20 mV | W estimador de wrel: libreria (0,05 s) / dx/dt 10 pasadas");
}

static volatile uintptr_t s_dir_panico = 0;

static void __attribute__((noinline)) panico_de_prueba(void)
{
    volatile uint32_t *const p = (volatile uint32_t *)s_dir_panico;
    *p = 0xDEADBEEFu;
}

/* Tecla P P: panico de prueba con los motores parados */
static void ens_panico_tecla(void)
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

/* A: velocidad del theta0 automatico */
static void tecla_trim_auto(void)
{
    E->eq.trim_idx = (E->eq.trim_idx + 1) % EQ_N_TRIM;
    ESP_LOGW(TAG, "EQ auto-th0 | %.1f gr/s por rad/s%s", (double)EQ_TRIM[E->eq.trim_idx],
             EQ_TRIM[E->eq.trim_idx] > 0.0f ? "" : " (APAGADO)");
}

/* U: amplitud del pulso de par T */
static void tecla_pulso_amplitud(void)
{
    E->ensayos.pulso_idx = (E->ensayos.pulso_idx + 1) % EQ_N_PULSO;
    ESP_LOGW(TAG, "EQ pulso | amplitud %+.1f V durante %d ms (T lo dispara, solo en equilibrio)",
             (double)EQ_PULSO_V[E->ensayos.pulso_idx], EQ_PULSO_MS);
}

/* H: tasa de la IMU (fuera del equilibrio) */
static void tecla_imu_tasa(void)
{
    if (E->eq.on) {
        ESP_LOGW(TAG, "IMU tasa RECHAZADO: no se cambia en equilibrio; sal con q, pulsa H y vuelve a entrar");
    } else {
        const int sig = (E->imu.hz_aplicada + 1) % IMU_N_HZ;
        E->imu.hz_pedida = sig;
        ESP_LOGW(TAG, "IMU tasa | pedida %d Hz (ahora %d); la aplica la tarea de la IMU, espera la linea 'IMU tasa ... OK'",
                 IMU_HZ_ESC[sig], IMU_HZ_ESC[E->imu.hz_aplicada]);
    }
}

/* G: sujecion de rumbo encendida/apagada */
static void tecla_giro_onoff(void)
{
    E->giro.on = !E->giro.on;
    ESP_LOGW(TAG, "EQ rumbo | sujecion de rumbo %s", E->giro.on ? "ENCENDIDA" : "APAGADA");
}

/* X: termino de posicion encendido/apagado */
static void tecla_pos_onoff(void)
{
    E->pos.pedido = !E->pos.pedido;
    if (E->eq.on) {
        ESP_LOGW(TAG, "EQ pos | pedido %s (lo aplica el lazo: espera la linea 'EQ pos | termino de posicion ...')",
                 E->pos.pedido ? "ENCENDER el termino de posicion" : "APAGAR el termino de posicion");
    } else {
        ESP_LOGW(TAG, "EQ pos | %s al entrar con q (xref = donde entra, th0 base = el th0 de ese momento)",
                 E->pos.pedido ? "termino de posicion ENCENDIDO" : "termino de posicion APAGADO (th0 automatico)");
    }
}

/* K/J: sube/baja Kx */
static void tecla_pos_kx(char c)
{
    const int k = E->pos.kx_idx + (c == 'K' ? 1 : -1);
    if (k >= 0 && k < EQ_N_KX) E->pos.kx_idx = k;
    if (!E->pos.pedido) {
        ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO (la linea viva dice "
                      "'th0 auto'): Kx no hace nada hasta que pulses X");
    }
    ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                  "sobre Kv) | signo %+d%s",
             (double)EQ_KX[E->pos.kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos.kxd_idx],
             (double)pos_kxd_como_kv(), (int)E->pos.signo,
             (k < 0 || k >= EQ_N_KX) ? (c == 'K' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
}

/* B: siguiente Kxd */
static void tecla_pos_kxd(void)
{
    E->pos.kxd_idx = (E->pos.kxd_idx + 1) % EQ_N_KXD;
    if (!E->pos.pedido) {
        ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO: Kxd no hace nada hasta que pulses X");
    }
    ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                  "sobre Kv) | signo %+d",
             (double)EQ_KX[E->pos.kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos.kxd_idx],
             (double)pos_kxd_como_kv(), (int)E->pos.signo);
}

/* S: cambia el signo del termino de posicion (fuera del equilibrio) */
static void tecla_pos_signo(void)
{
    if (E->eq.on) {
        ESP_LOGW(TAG, "EQ S RECHAZADO: el signo del termino de posicion solo se cambia fuera del equilibrio "
                      "(sal con q o ESPACIO)");
    } else {
        E->pos.signo = -E->pos.signo;
        ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                      "sobre Kv) | signo %+d (CAMBIADO)",
                 (double)EQ_KX[E->pos.kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos.kxd_idx],
                 (double)pos_kxd_como_kv(), (int)E->pos.signo);
    }
}

/* R: fija x_ref donde esta */
static void tecla_pos_ref(void)
{
    if (!E->eq.on) ESP_LOGW(TAG, "EQ R RECHAZADO: x_ref solo se fija en equilibrio (al entrar ya se fija sola)");
    else if (E->pos.seg.estado != 0) ESP_LOGW(TAG, "EQ R RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
    else E->pos.ref_pide = E->pos.ref_pide + 1;
}

/* E: escalon de +5 cm */
static void tecla_pos_escalon(void)
{
    if (!E->eq.on)                ESP_LOGW(TAG, "EQ E RECHAZADO: el escalon solo va en equilibrio (q primero)");
    else if (!E->pos.on)       ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_OFF));
    else if (E->pos.seg.estado != 0) ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
    else E->pos.esc_pide = E->pos.esc_pide + 1;
}

/* Z: rueda(s) del ensayo de arranque */
static void tecla_arr_rueda(void)
{
    if (E->ensayos.arr.activo) {
        ESP_LOGW(TAG, "ARR rueda RECHAZADO: hay un ensayo de arranque en marcha (espera a ARR FIN o ESPACIO)");
    } else {
        E->ensayos.arr_obj = (E->ensayos.arr_obj + 1) % ARR_N_OBJ;
        ESP_LOGW(TAG, "ARR rueda | %s (%s) | M lanza la serie", ARR_NOMBRE[E->ensayos.arr_obj],
                 E->ensayos.arr_obj == ARR_OBJ_LAS_DOS ? "EN EL SUELO: robot de pie, la mano encima, nada delante"
                 : E->ensayos.arr_obj == ARR_OBJ_GIRO  ? "EN EL AIRE: robot sobre los libros, las dos ruedas libres; rampa 1 = "
                                                "u_giro + (FOC1 adelante, FOC2 atras): mira que rueda va ADELANTE"
                                              : "EN EL AIRE: robot sobre los libros, rueda libre");
    }
}

/* O: compensacion de friccion encendida/apagada */
static void tecla_fric_onoff(void)
{
    E->fric.comp_on = !E->fric.comp_on;
    ESP_LOGW(TAG, "F17 comp | compensacion de friccion %s | U_f %.3f V%s | zona muerta %.3f / %.3f rad/s",
             E->fric.comp_on ? "ENCENDIDA" : "APAGADA", (double)E->fric.uf_v,
             E->fric.uf_auto ? " (de la serie ARR en el suelo)" : " (a mano)",
             (double)F17_ZM_ENTRA_RAD_S, (double)F17_ZM_SALE_RAD_S);
}

/* 8/9: baja/sube U_f a mano */
static void tecla_fric_uf(char c)
{
    float uf = E->fric.uf_v + (c == '9' ? F17_UF_PASO_V : -F17_UF_PASO_V);
    if (uf < 0.0f) uf = 0.0f;
    if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
    uf = roundf(uf / F17_UF_PASO_V) * F17_UF_PASO_V;
    E->fric.uf_v = uf;
    E->fric.uf_auto = 0;
    ESP_LOGW(TAG, "F17 comp | U_f %.3f V (a mano) | compensacion %s", (double)uf,
             E->fric.comp_on ? "ENCENDIDA" : "APAGADA (O la enciende)");
}

/* W: estimador de velocidad del termino Kv */
static void tecla_fric_vel(void)
{
    E->fric.vel10 = !E->fric.vel10;
    ESP_LOGW(TAG, "F17 vel | estimador de wrel del termino Kv: %s",
             E->fric.vel10 ? "dx/dt sobre 10 pasadas (~36 ms)" : "libreria (filtro 0,05 s)");
}

/* ESPACIO: quita el par (EN a 0 aqui mismo) y pide parar al lazo */
static void tecla_parar(void)
{
    if (E->robot.estado != EST_REPOSO) {
        gpio_set_level((gpio_num_t)FOC[0].en, 0);
        gpio_set_level((gpio_num_t)FOC[1].en, 0);
    }
    enviar(ORD_PARAR);
}

/* 0/3/4/5/6: rumbo mandado respecto al de entrada */
static void tecla_giro_rumbo(char c)
{
    const int off = (c == '3') ? GIRO_PASO_CORTO_GR : (c == '4') ? -GIRO_PASO_CORTO_GR : (c == '5') ? GIRO_PASO_LARGO_GR : (c == '6') ? -GIRO_PASO_LARGO_GR : 0;
    E->giro.tecla = c;
    if (!E->eq.on) {
        ESP_LOGW(TAG, "EQ %c RECHAZADO: el rumbo solo se manda en equilibrio (q primero); al entrar, la referencia "
                      "es el rumbo de entrada", c);
    } else if (!E->giro.on) {
        ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_OFF));
    } else if (E->giro.seg.estado == 1) {
        ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_SEG));
    } else {
        E->giro.off_pedido = off;
        E->giro.off_pide = E->giro.off_pide + 1;
        ESP_LOGW(TAG, "EQ giro pedido | desfase %+d gr respecto al rumbo de entrada (%s); lo aplica el lazo: espera "
                      "la linea 'EQ giro ref'", off,
                 off > 0 ? "a SU izquierda" : (off < 0 ? "a SU derecha" : "volver al de entrada"));
    }
}

/* C/V: sube/baja Kpsi */
static void tecla_giro_kpsi(char c)
{
    const int k = E->giro.kpsi_idx + (c == 'C' ? 1 : -1);
    const bool fuera = (k < 0 || k >= EQ_N_KPSI);
    if (!fuera) E->giro.kpsi_idx = k;
    ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                  "tope %.1f V%s", (double)EQ_GIRO_KPSI[E->giro.kpsi_idx],
             (double)(EQ_GIRO_KPSI[E->giro.kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[E->giro.kr_idx],
             GIRO_FUENTE_TXT[E->giro.fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
             fuera ? (c == 'C' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
}

/* ./,: sube/baja Kr */
static void tecla_giro_kr(char c)
{
    const int k = E->giro.kr_idx + (c == '.' ? 1 : -1);
    const bool fuera = (k < 0 || k >= EQ_N_KR);
    if (!fuera) E->giro.kr_idx = k;
    ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                  "tope %.1f V%s", (double)EQ_GIRO_KPSI[E->giro.kpsi_idx],
             (double)(EQ_GIRO_KPSI[E->giro.kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[E->giro.kr_idx],
             GIRO_FUENTE_TXT[E->giro.fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
             fuera ? (c == '.' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
}

/* I: fuente del rumbo (fuera del equilibrio) */
static void tecla_giro_fuente(void)
{
    if (E->eq.on) {
        ESP_LOGW(TAG, "EQ I RECHAZADO: la fuente del rumbo solo se cambia fuera del equilibrio (sal con q o ESPACIO)");
    } else {
        E->giro.fuente = (E->giro.fuente + 1) % GIRO_N_FUENTES;
        ESP_LOGW(TAG, "EQ giro fuente | %s (%s) | se aplica al entrar con q", GIRO_FUENTE_TXT[E->giro.fuente],
                 E->giro.fuente == GIRO_FUENTE_RV ? "yaw del vector de rotacion, con magnetometro"
                 : E->giro.fuente == GIRO_FUENTE_GIRO ? "gz integrado, solo giroscopo"
                                                      : "a_d de las ruedas x 0,323 (inferencia)");
    }
}

/* *: duracion de la rampa de altura */
static void tecla_alt_rampa(void)
{
    if (E->alt.rampa_activa) {
        ESP_LOGW(TAG, "ALT * RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
    } else {
        E->alt.rampa_idx = (E->alt.rampa_idx + 1) % ALT_N_RAMPA;
        ESP_LOGW(TAG, "ALT rampa | %.0f s para todo el recorrido baja <-> alta (%.1f s de una postura a la de al lado)",
                 (double)ALT_RAMPA_S[E->alt.rampa_idx], (double)(0.5f * ALT_RAMPA_S[E->alt.rampa_idx]));
    }
}

/* /: modo de la tabla de altura */
static void tecla_alt_tabla(void)
{
    if (E->alt.rampa_activa) {
        ESP_LOGW(TAG, "ALT / RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
    } else {
        E->alt.tabla_modo = (E->alt.tabla_modo + 1) % ALT_N_TABLA;
        ESP_LOGW(TAG, "ALT tabla | modo %s | th0: BAJA %+.2f (%d tomas) NOMINAL %+.2f (%d) ALTA %+.2f (%d) gr | "
                      "T: BAJA %.3f NOMINAL %.3f ALTA %.3f s | Kd: BAJA %s%.2f NOMINAL %s%.2f ALTA %s%.2f",
                 ALT_TABLA_TXT[E->alt.tabla_modo], (double)E->alt.th0[0], E->alt.th0_n[0], (double)E->alt.th0[1],
                 E->alt.th0_n[1], (double)E->alt.th0[2], E->alt.th0_n[2], (double)cal_pendulo_T(0), (double)cal_pendulo_T(1),
                 (double)cal_pendulo_T(2), E->alt.kd_ok[0] ? "" : "(sin) ", (double)E->alt.kd[0],
                 E->alt.kd_ok[1] ? "" : "(sin) ", (double)E->alt.kd[1], E->alt.kd_ok[2] ? "" : "(sin) ", (double)E->alt.kd[2]);
    }
}

/* Una tecla del teclado */
static void tecla(char c)
{
    g_teclas++;
    switch (c) {
    /* Parar y motores */
    case ' ': tecla_parar(); break;
    case 'i': enviar(ORD_ARMAR); break;
    case 'g': enviar(ORD_ARRANCAR); break;
    case 'p': enviar(ORD_P_BAJA); break;
    case 'o': enviar(ORD_P_SUBE); break;
    case 't': enviar(ORD_PERIODO); break;
    case 'H': tecla_imu_tasa(); break;
    /* Patas */
    case 's': enviar(ORD_SERVO_ENGANCHAR); break;
    case 'v': enviar(ORD_SERVO_LENTO); break;
    case 'w': enviar(ORD_SERVO_RAPIDO); break;
    /* Equilibrio */
    case 'q': enviar(ORD_EQ_Q); break;
    case 'f': enviar(ORD_EQ_KP_SUBE); break;
    case 'F': enviar(ORD_EQ_KP_BAJA); break;
    case 'd': enviar(ORD_EQ_KD_SUBE); break;
    case 'D': enviar(ORD_EQ_KD_BAJA); break;
    case 'y': enviar(ORD_EQ_KV_SUBE); break;
    case 'Y': enviar(ORD_EQ_KV_BAJA); break;
    case 'A': tecla_trim_auto(); break;
    /* Posicion */
    case 'X': tecla_pos_onoff(); break;
    case 'K':
    case 'J': tecla_pos_kx(c); break;
    case 'B': tecla_pos_kxd(); break;
    case 'S': tecla_pos_signo(); break;
    case 'R': tecla_pos_ref(); break;
    case 'E': tecla_pos_escalon(); break;
    /* Giro */
    case 'G': tecla_giro_onoff(); break;
    case '0':
    case '3':
    case '4':
    case '5':
    case '6': tecla_giro_rumbo(c); break;
    case 'C':
    case 'V': tecla_giro_kpsi(c); break;
    case '.':
    case ',': tecla_giro_kr(c); break;
    case 'I': tecla_giro_fuente(); break;
    /* Friccion */
    case 'O': tecla_fric_onoff(); break;
    case '8':
    case '9': tecla_fric_uf(c); break;
    case 'W': tecla_fric_vel(); break;
    /* Altura */
    case '<': enviar(ORD_ALT_BAJA); break;
    case '>': enviar(ORD_ALT_SUBE); break;
    case '=': enviar(ORD_ALT_QUIETO); break;
    case '*': tecla_alt_rampa(); break;
    case '/': tecla_alt_tabla(); break;
    /* Calibraciones */
    case 'c': enviar(ORD_CALIBRAR); break;
    case 'k': enviar(ORD_GRABAR_CAL); break;
    case 'n': enviar(ORD_GRABAR_NVS); break;
    case 'N': enviar(ORD_BORRAR_NVS); break;
    case 'l': enviar(ORD_MEDIR_TABLA); break;
    case 'L': enviar(ORD_GRABAR_TABLA); break;
    case 'r': enviar(ORD_EQ_SIGNOS); break;
    case 'e': enviar(ORD_EQ_TH0); break;
    case '7': if (E->ensayos.ok) cal_pendulo_tecla(); break;
    /* Ensayos de banco */
    case 'a': enviar(ORD_OBJ); break;
    case '+': enviar(ORD_SUBIR); break;
    case '-': enviar(ORD_BAJAR); break;
    case 'b': enviar(ORD_ENSAYO); break;
    case 'z': enviar(ORD_VIGILANTE); break;
    case '1': enviar(ORD_BLOQUEO1); break;
    case '2': enviar(ORD_BLOQUEO2); break;
    case 'x': enviar(ORD_LINEALIDAD); break;
    case 'T': enviar(ORD_EQ_PULSO); break;
    case 'U': tecla_pulso_amplitud(); break;
    case 'Z': tecla_arr_rueda(); break;
    case 'M': enviar(ORD_ARR); break;
    case 'u': if (E->ensayos.ok) ens_captura_tecla(); break;
    case 'P': if (E->ensayos.ok) ens_panico_tecla(); break;
    /* Consola */
    case 'm': marca(); break;
    case 'j': resumen("a peticion", (uint32_t)(esp_timer_get_time() / US_POR_S_ENTERO)); break;
    case 'h':
    case '?': ayuda(); break;
    case '\r':
    case '\n': g_teclas--; break;
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?',
                 (unsigned)(uint8_t)c);
        break;
    }
}

/* Lee el USB y entrega las teclas (descarta el eco del PC) */
static void leer_teclado(void)
{
    if (!E->hw.teclado_ok) return;
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (r <= 0) return;
    const bool arranque = esp_timer_get_time() < (int64_t)IGNORAR_TECLAS_MS * 1000;
    if (arranque || r > MAX_BYTES_LECTURA) {
        g_descartados += (uint32_t)r;
        ESP_LOGW(TAG, "DESCARTADOS %d bytes %s: no son teclas (eco del PC); total %" PRIu32,
                 r, arranque ? "en el arranque" : "de golpe en 10 ms", g_descartados);
        return;
    }
    static uint8_t ultimo = 0;
    static int64_t t_ultimo = 0;
    const int64_t ahora = esp_timer_get_time();
    for (int j = 0; j < r; j++) {
        if (buf[j] == ultimo && (ahora - t_ultimo) < (int64_t)AUTOREPETICION_MS * 1000) {
            g_descartados++;
            g_autorrepeticion++;
            t_ultimo = ahora;
            continue;
        }
        ultimo = buf[j];
        t_ultimo = ahora;
        if (!mando_filtrar_tecla((char)buf[j], ahora)) continue;
        tecla((char)buf[j]);
    }
}

/* Tarea de informe: teclado, servos, mando, avisos y lineas de cada segundo */
void tarea_informe(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1;
    int64_t t_inf = esp_timer_get_time();
    float bat = NAN;
    bat_lectura_t l = {};
    TickType_t ultimo = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_TECLADO_MS));
        leer_teclado();
        imprimir_avisos();
        servo_control_tick();          /* los servos, cada 10 ms */
        imu_tick();
        mando_tick(esp_timer_get_time());

        const int64_t ahora = esp_timer_get_time();

        static uint32_t perro_visto = 0;
        if (E->robot.perro_disparos != perro_visto) {
            perro_visto = E->robot.perro_disparos;
            ESP_LOGE(TAG, "CORTE perro guardian: el lazo lleva %d ms sin pasada. EN de FOC1 y FOC2 a 0 desde la tarea "
                          "del perro; equilibrio fuera. Trae el log", EQ_PERRO_MS);
        }
        static int64_t t_eq = 0;
        if (E->eq.on && (ahora - t_eq) >= (int64_t)EQ_LINEA_MS * 1000) {
            eq_linea();
            t_eq = ahora;
        }

        static int64_t t_blq = 0;
        if (E->ensayos.bloqueo && (ahora - t_blq) >= (int64_t)BLOQUEO_INFORME_MS * 1000) {
            imprimir_bloqueo(false);
            t_blq = ahora;
        }

        if (E->ensayos.en_marcha && ahora >= E->ensayos.fin_us) {
            const orden_t fin = ORD_PARAR;
            if (xQueueSend(E->sync.q_orden, &fin, 0) == pdTRUE) {
                vTaskDelay(pdMS_TO_TICKS(100));
                resumen("FIN DEL ENSAYO DE 10 MINUTOS", (uint32_t)ENSAYO_S);
            }
        }

        if (ahora - t_inf >= (int64_t)PERIODO_INFORME_MS * 1000) {
            bat = bat_volts(&l);
            g_bat_ultima = bat;
            if (l.error)         g_bat_err++;
            if (l.sat_raw || l.sat_techo) g_bat_sat++;
            if (l.mv_pin > g_pin_max_mv) g_pin_max_mv = l.mv_pin;
            if (!isnan(bat)) {
                if (bat < g_bat_min) g_bat_min = bat;
                if (bat > g_bat_max) g_bat_max = bat;
                if (bat < AVISO_BAT_V) {
                    g_aviso_bat++;
                    ESP_LOGW(TAG, "AVISO: el divisor lee %.2f V, por debajo de %.1f V", (double)bat,
                             (double)AVISO_BAT_V);
                }
            }
            informar(n, ahora - t_inf, motivo, bat, &l);
            md_linea_c(n, motivo);
            t_inf = ahora;
            n++;
        }
    }
}

/* Instala el driver del USB para leer teclas */
bool teclado_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {};
        cfg.tx_buffer_size = 1024;
        cfg.rx_buffer_size = 256;
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
            ESP_LOGE(TAG, "no se ha podido instalar el driver del USB nativo: SIN TECLADO");
            return false;
        }
    }
    usb_serial_jtag_vfs_use_driver();
    return true;
}

/* Recibe el estado compartido (desde app_main) */
void vega_ui_iniciar(vega_estado_t *e)
{
    E = e;
    vega_avisos_iniciar(e);
}

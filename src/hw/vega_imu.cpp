/* VEGA imu: la IMU BNO085 por SPI (informes SH2, foto para el lazo, tarea de la IMU). */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
extern "C" {
#include "bno08x_hal_spi.h"
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "shtp.h"
}

#include "vega_config.h"
#include "vega_pines.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_imu.h"

static const char *TAG = "robot";
static vega_estado_t *E = NULL;

static eq_imu_t g_eq_imu = { 0.0f, 0.0f, 0.0f, 0, 0, false, 0, 0, 0, 0.0f, 0.0f, 0.0f };
static float g_imu_yaw_g_rad = 0.0f;
static float g_imu_rv_acc_rad = 0.0f;
static int   g_imu_rv_cal = 0;

/* Copia de la foto de la IMU */
void eq_foto(eq_imu_t *f)
{
    portENTER_CRITICAL(&E->imu.mux);
    *f = g_eq_imu;
    portEXIT_CRITICAL(&E->imu.mux);
}

/* Edad de la foto en us = ahora - la hora MAS VIEJA de los dos informes que usa la ley */
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora)
{
    const int64_t t_viejo = (f->t_rv_us < f->t_gyro_us) ? f->t_rv_us : f->t_gyro_us;
    int64_t e = ahora - t_viejo;
    if (e < 0) e = 0;
    if (e > EDAD_TOPE_US) e = EDAD_TOPE_US;
    return (uint32_t)e;
}

void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    switch (pEvent->eventId) {
    case SH2_RESET:
        ESP_LOGW(TAG, "IMU: el modulo ha anunciado su reset ('reset complete', canal 1)");
        break;
    case SH2_SHTP_EVENT:
        portENTER_CRITICAL(&E->imu.mux);
        if (pEvent->shtpEvent == SHTP_BAD_SN) {
            E->imu.est.bad_sn_total++;
            if (E->imu.est.primer_informe) E->imu.est.bad_sn_tras_1o++;
        }
        portEXIT_CRITICAL(&E->imu.mux);
        ESP_LOGW(TAG, "IMU: evento de transporte SHTP %u", (unsigned)pEvent->shtpEvent);
        break;
    default:
        break;
    }
}

/* La hora de la MUESTRA de un informe, en el reloj esp_timer */
static int64_t imu_hora_muestra(const sh2_SensorEvent_t *pEvent, int64_t t_llegada)
{
    const int32_t lat_bno = (int32_t)(-pEvent->delay_uS);
    if (E->imu.est.bno_lat_n == 0) {
        E->imu.est.bno_lat_min_us = E->imu.est.bno_lat_max_us = lat_bno;
    } else {
        if (lat_bno < E->imu.est.bno_lat_min_us) E->imu.est.bno_lat_min_us = lat_bno;
        if (lat_bno > E->imu.est.bno_lat_max_us) E->imu.est.bno_lat_max_us = lat_bno;
    }
    E->imu.est.bno_lat_n++;
    const uint32_t edad = (uint32_t)t_llegada - (uint32_t)pEvent->timestamp_uS;
    if (edad > (uint32_t)IMU_EDAD_MUESTRA_MAX_US) {
        E->imu.est.muestra_invalida++;
        return t_llegada;
    }
    return t_llegada - (int64_t)edad;
}

/* Informe de la IMU: guarda vector de rotacion y giroscopo con su hora de muestra */
void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t v;
    if (sh2_decodeSensorEvent(&v, pEvent) != SH2_OK) return;

    if (v.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        const int64_t t = esp_timer_get_time();
        portENTER_CRITICAL(&E->imu.mux);
        E->imu.est.gx = v.un.gyroscope.x;
        E->imu.est.gy = v.un.gyroscope.y;
        E->imu.est.gz = v.un.gyroscope.z;
        E->imu.est.gyro_total++;
        E->imu.est.hay_gyro = true;
        E->imu.est.t_gyro_us = t;
        E->imu.est.t_gyro_m_us = imu_hora_muestra(pEvent, t);
        {
            static int64_t t_ant = 0;
            const int64_t tm = E->imu.est.t_gyro_m_us;
            if (t_ant != 0) {
                const float dt = (float)(tm - t_ant) / US_POR_S;
                if (dt > 0.0f && dt < 0.1f) g_imu_yaw_g_rad += v.un.gyroscope.z * dt;
            }
            t_ant = tm;
        }
        portEXIT_CRITICAL(&E->imu.mux);
        return;
    }
    if (v.sensorId != SH2_ROTATION_VECTOR) return;

    static uint8_t last_seq = 0;
    static bool    seq_ok   = false;
    const int64_t t = esp_timer_get_time();
    portENTER_CRITICAL(&E->imu.mux);
    if (seq_ok && (uint8_t)(v.sequence - last_seq) != 1) E->imu.est.huecos++;
    last_seq = v.sequence;
    seq_ok   = true;
    E->imu.est.rv_total++;
    E->imu.est.primer_informe = true;
    E->imu.est.qw = v.un.rotationVector.real;
    E->imu.est.qi = v.un.rotationVector.i;
    E->imu.est.qj = v.un.rotationVector.j;
    E->imu.est.qk = v.un.rotationVector.k;
    g_imu_rv_acc_rad = v.un.rotationVector.accuracy;     /* precision que estima el BNO085 (rad) */
    g_imu_rv_cal = (int)(v.status & 0x03);               /* calidad 0-3 (bits 1-0 del estado, sh2_SensorValue.h:487) */
    E->imu.est.t_rv_us = t;
    E->imu.est.t_rv_m_us = imu_hora_muestra(pEvent, t);
    portEXIT_CRITICAL(&E->imu.mux);
}

/* Angulos y velocidades de la IMU en los ejes del robot */
bool imu_robot(imu_robot_t *r)
{
    float w0, i0, j0, k0, gxs, gys, gz;
    bool ok;
    portENTER_CRITICAL(&E->imu.mux);
    w0 = E->imu.est.qw; i0 = E->imu.est.qi; j0 = E->imu.est.qj; k0 = E->imu.est.qk;
    gxs = E->imu.est.gx; gys = E->imu.est.gy; gz = E->imu.est.gz;
    ok = E->imu.est.primer_informe;
    r->t_rv_us = E->imu.est.t_rv_us;
    r->t_gyro_us = E->imu.est.t_gyro_us;
    r->t_rv_m_us = E->imu.est.t_rv_m_us;
    r->t_gyro_m_us = E->imu.est.t_gyro_m_us;
    r->yaw_g = g_imu_yaw_g_rad * RAD_A_GRADOS;
    r->rv_acc = g_imu_rv_acc_rad * RAD_A_GRADOS;
    r->rv_cal = g_imu_rv_cal;
    portEXIT_CRITICAL(&E->imu.mux);
    if (!ok) return false;

    const float a  = (float)IMU_GIRO_MONTAJE_GRADOS / RAD_A_GRADOS;
    const float cw = cosf(0.5f * a), sk = sinf(0.5f * a);
    const float w = w0 * cw - k0 * sk;
    const float i = i0 * cw + j0 * sk;
    const float j = j0 * cw - i0 * sk;
    const float k = w0 * sk + k0 * cw;

    float s = 2.0f * (w * j - k * i);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    r->roll  = atan2f(2.0f * (w * i + j * k), 1.0f - 2.0f * (i * i + j * j)) * RAD_A_GRADOS;
    r->pitch = asinf(s) * RAD_A_GRADOS;
    r->yaw   = atan2f(2.0f * (w * k + i * j), 1.0f - 2.0f * (j * j + k * k)) * RAD_A_GRADOS;

    const float ca = cosf(a), sa = sinf(a);
    r->gx =  ca * gxs + sa * gys;
    r->gy = -sa * gxs + ca * gys;
    r->gz = gz;
    return true;
}

static uint32_t s_ult_lat_us = 0;

/* Vacia los informes pendientes de la IMU */
static void drain_pending_reports(bool medir)
{
    static uint32_t ult_flanco = 0;
    const uint32_t flanco = bno08x_hal_spi_last_edge_us();
    const uint32_t lat = (uint32_t)esp_timer_get_time() - flanco;
    const bool nuevo = (flanco != ult_flanco);
    ult_flanco = flanco;
    portENTER_CRITICAL(&E->imu.mux);
    E->imu.est.lecturas++;
    if (medir && nuevo && lat < 0x7FFFFFFF) {
        if (lat > E->imu.est.lat_max_us) E->imu.est.lat_max_us = lat;
        if (lat > E->imu.est.lat_max_arr_us) E->imu.est.lat_max_arr_us = lat;
        E->imu.est.lat_sum_us += lat;
        E->imu.est.lat_n++;
        s_ult_lat_us = lat;
    }
    portEXIT_CRITICAL(&E->imu.mux);

    int guard = 0;
    while (gpio_get_level(IMU_INT_GPIO) == 0 && guard++ < 32) {
        sh2_service();
    }
    sh2_service();
}

/* Foto para el lazo, tras cada vaciado */
static void eq_foto_publicar(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    portENTER_CRITICAL(&E->imu.mux);
    g_eq_imu.pitch_gr  = r.pitch;
    g_eq_imu.roll_gr   = r.roll;
    g_eq_imu.gy        = r.gy;
    g_eq_imu.t_rv_us   = r.t_rv_us;
    g_eq_imu.t_gyro_us = r.t_gyro_us;
    g_eq_imu.t_rv_m_us = r.t_rv_m_us;
    g_eq_imu.t_gyro_m_us = r.t_gyro_m_us;
    g_eq_imu.lat_us    = s_ult_lat_us;
    g_eq_imu.yaw_gr    = r.yaw;
    g_eq_imu.yaw_g_gr  = r.yaw_g;
    g_eq_imu.gz        = r.gz;
    g_eq_imu.valida    = true;
    portEXIT_CRITICAL(&E->imu.mux);
}

/* Tecla H: la tarea de la IMU cambia la tasa del vector de rotacion y del giroscopo */
static void imu_aplicar_tasa(int idx)
{
    const int hz = IMU_HZ_ESC[idx];
    const uint32_t periodo_us = 1000000u / (uint32_t)hz;
    sh2_SensorConfig_t c = {};
    c.reportInterval_us = periodo_us;
    const int r1 = sh2_setSensorConfig(SH2_ROTATION_VECTOR, &c);
    sh2_SensorConfig_t g = {};
    g.reportInterval_us = periodo_us;
    const int r2 = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &g);
    if (r1 == SH2_OK && r2 == SH2_OK) {
        E->imu.hz_aplicada = idx;
        ESP_LOGW(TAG, "IMU tasa | pedidos %d Hz al vector de rotacion y al giroscopo (periodo %" PRIu32 " us) | OK | "
                      "mira la tasa REAL en la linea B ('IMU ... Hz') y en la I ('giro ... Hz')", hz, periodo_us);
    } else {
        ESP_LOGE(TAG, "IMU tasa | %d Hz | FALLO (vector de rotacion %d, giroscopo %d): sigue en %d Hz",
                 hz, r1, r2, IMU_HZ_ESC[E->imu.hz_aplicada]);
        E->imu.hz_pedida = E->imu.hz_aplicada;
    }
}

/* Tarea de la IMU: espera H_INTN, vacia los informes y publica la foto */
void tarea_imu(void *arg)
{
    (void)arg;
    bno08x_hal_spi_set_int_task(xTaskGetCurrentTaskHandle());
    drain_pending_reports(false);
    eq_foto_publicar();

    while (true) {
        const bool flanco = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) != 0);
        if (!flanco) {
            portENTER_CRITICAL(&E->imu.mux);
            E->imu.est.sin_flancos_1s++;
            portEXIT_CRITICAL(&E->imu.mux);
            ESP_LOGW(TAG, "IMU: 1 s sin flanco en H_INTN (¿sensor parado o interrupcion perdida?)");
        }
        drain_pending_reports(flanco);
        eq_foto_publicar();
        const int pedida = E->imu.hz_pedida;
        if (pedida != E->imu.hz_aplicada && !E->eq.on) imu_aplicar_tasa(pedida);
    }
}

/* Recibe el estado compartido (desde app_main) */
void vega_imu_iniciar(vega_estado_t *e)
{
    E = e;
}

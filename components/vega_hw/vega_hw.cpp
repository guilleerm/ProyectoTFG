/* ---- (fase 21) pegamento del modulo vega_hw: includes, etiqueta, estado compartido, prototipos ---- */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"           /* (fase 20) RTC_NOINIT_ATTR: guardian de reinicios */
#include "esp_chip_info.h"
#include "esp_heap_caps.h"      /* (fase 20) heap interno minimo en la linea C */
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"        /* esp_rom_crc32_le: CRC de los datos de la NVS */
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"            /* i2c_bus_create: handle del bus para el vigilante */
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_simplefoc.h"      /* BLDCMotor, BLDCDriver3PWM, AS5600, Print */
extern "C" {
#include "bno08x_hal_spi.h"     /* hal SPI del BNO085 (fase 7) */
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "shtp.h"               /* SHTP_BAD_SN (6): evento de transporte */
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"

static const char *TAG = "robot";   /* la misma etiqueta en todo el programa: es la de las lineas de evidencia */
static vega_estado_t *E = NULL;        /* estado compartido: lo fija vega_hw_iniciar() al principio de app_main */

/* funciones privadas del modulo (definidas mas abajo) */
static float lut_error(int i, float a);
static uint32_t crc_prod(const nvs_prod_t *d);
static bool prod_valido(const nvs_prod_t *d, const char **motivo);
static int64_t imu_hora_muestra(const sh2_SensorEvent_t *pEvent, int64_t t_llegada);
static void drain_pending_reports(bool medir);
static void eq_foto_publicar(void);
static void imu_aplicar_tasa(int idx);
static void vigilante_tanda(void);
static uint32_t us_a_duty(int us);
/* ---- fin del pegamento ---- */


static float lut_error(int i, float a)       /* a en [0, 2pi) */
{
    const float paso = 2.0f * (float)M_PI / (float)LUT_N;
    float f = a / paso - 0.5f;                /* posicion respecto a los centros */
    int   k = (int)floorf(f);
    const float w = f - (float)k;
    const int k0 = (k % LUT_N + LUT_N) % LUT_N;
    const int k1 = (k0 + 1) % LUT_N;
    return E->lut[i][k0] * (1.0f - w) + E->lut[i][k1] * w;
}

/* (fase 21) la clase AS5600Seguro se declara en vega_hw.h; aqui su metodo con cuerpo */
float AS5600Seguro::getSensorAngle()
{
    const int64_t t0 = esp_timer_get_time();
    float a = AS5600::getSensorAngle();
    const int64_t t1 = esp_timer_get_time();

    us_lectura = (uint32_t)(t1 - t0);
    lecturas   = lecturas + 1;

    if (a < 0.0f) {                    /* la clase devuelve -1 si falla el I2C */
        errores  = errores + 1;        /* sin ++: C++20 lo desaconseja en volatile */
        seguidos = seguidos + 1;
        return ultimo_angulo;          /* el ultimo bueno: no es un salto de vuelta */
    }
    seguidos = 0;
    ultimo_crudo = a;
    if (E->lut_on[idx] && !E->lut_crudo) {          /* (robot) correccion de la tabla */
        a -= lut_error(idx, a);
        const float dos_pi = 2.0f * (float)M_PI;
        if (a < 0.0f)    a += dos_pi;
        if (a >= dos_pi) a -= dos_pi;
    }
    ultimo_angulo = a;
    return a;
}

static BLDCDriver3PWM driver1(7, 6, 5, 4);       /* (IN1, IN2, IN3, EN) */
static BLDCDriver3PWM driver2(18, 17, 16, 15);
static BLDCMotor      motor1(PARES_POLOS);       /* sin R de fase: Uq = salida del PID */
static BLDCMotor      motor2(PARES_POLOS);
/* OJO: el constructor del AS5600 es (puerto, SCL, SDA) */
static AS5600Seguro   enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42, 0);
static AS5600Seguro   enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40, 1);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Seguro   *const ENC[2] = { &enc1, &enc2 };
static bool              g_nvs_ok = false;         /* la NVS arranco */
static uint8_t           g_marcha_nvs = 0;         /* ultimo valor escrito de "en_marcha" */

/* ------------------------------- Divisor --------------------------------- */
static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;      /* NULL = sin calibracion de fabrica */
static volatile uint32_t g_vig_err[2] = { 0, 0 };
static i2c_master_bus_handle_t g_bus_master[2] = { NULL, NULL };
static i2c_bus_handle_t        g_bus_legacy[2] = { NULL, NULL };
static eq_imu_t g_eq_imu = { 0.0f, 0.0f, 0.0f, 0, 0, false, 0, 0, 0, 0.0f, 0.0f, 0.0f };   /* SIEMPRE bajo mux_imu */
/* (fase 18, cabecera R1) gz integrado y precision del vector de rotacion: los
 * escribe on_sensor() y los lee imu_robot(), los dos bajo mux_imu. */
static float g_imu_yaw_g_rad = 0.0f;
static float g_imu_rv_acc_rad = 0.0f;
static int   g_imu_rv_cal = 0;

/* ========================= Utilidades ==================================== */

const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:    return "UNKNOWN";
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT";
    case ESP_RST_SW:         return "SW";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
    case ESP_RST_USB:        return "USB";
    case ESP_RST_JTAG:       return "JTAG";
    case ESP_RST_EFUSE:      return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    default:                 return "?";
    }
}

/* Limite de Uq en lazo cerrado: hay que tocar LOS DOS (trampa c de la cabecera) */
void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;
}

/* ============================ NVS (fase 12) ============================== */

static uint32_t crc_prod(const nvs_prod_t *d)
{
    return esp_rom_crc32_le(0, (const uint8_t *)d, (uint32_t)offsetof(nvs_prod_t, crc));
}

/* Un dato de produccion solo vale si TODO cuadra: version, CRC, sentido +-1 y
 * cero en [0, 2*pi). Si algo falla, 'g' no arranca (y se dice por que). */
static bool prod_valido(const nvs_prod_t *d, const char **motivo)
{
    if (d->version != NVS_VERSION) { *motivo = "version distinta"; return false; }
    if (crc_prod(d) != d->crc)     { *motivo = "CRC MAL (dato corrupto)"; return false; }
    for (int i = 0; i < 2; i++) {
        if (d->sentido[i] != 1 && d->sentido[i] != -1) { *motivo = "sentido fuera de +-1"; return false; }
        if (!(d->cero[i] >= 0.0f && d->cero[i] < 2.0f * (float)M_PI)) { *motivo = "cero fuera de [0, 2pi)"; return false; }
    }
    *motivo = "OK (version y CRC comprobados)";
    return true;
}

/* En app_main, ANTES de crear las tareas y con los motores en REPOSO: arranca
 * la NVS, lee los datos de produccion, suma uno al contador de arranques y lee
 * (y pone a 0) la marca del ultimo apagado. Si la NVS no arranca NO se borra
 * nada (el ejemplo de ESP-IDF borra la particion; aqui eso destruiria el dato
 * que se quiere demostrar): se dice y 'g' queda bloqueado. */
void nvs_arranque(void)
{
    esp_err_t r = nvs_flash_init();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_flash_init ha devuelto %s: sin NVS (no se borra nada); g no arrancara",
                 esp_err_to_name(r));
        E->prod_motivo = "la NVS no arranca";
        return;
    }
    nvs_handle_t h;
    r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_open(\"%s\") ha devuelto %s", NVS_ESPACIO, esp_err_to_name(r));
        E->prod_motivo = "no se puede abrir el espacio de la NVS";
        return;
    }
    g_nvs_ok = true;

    /* (robot) Tablas de correccion de los encoders: si estan, se aplican desde ya */
    for (int i = 0; i < 2; i++) {
        size_t tl = sizeof(E->lut[i]);
        const esp_err_t rl = nvs_get_blob(h, i == 0 ? "lut1" : "lut2", E->lut[i], &tl);
        E->lut_on[i] = (rl == ESP_OK && tl == sizeof(E->lut[i]));
        if (!E->lut_on[i]) memset(E->lut[i], 0, sizeof(E->lut[i]));
        float mx = 0.0f;
        for (int k = 0; k < LUT_N; k++) if (fabsf(E->lut[i][k]) > mx) mx = fabsf(E->lut[i][k]);
        ESP_LOGW(TAG, "NVS: tabla del encoder %d %s (error max %.1f grados de eje)", i + 1,
                 E->lut_on[i] ? "CARGADA y aplicada" : "NO grabada: el encoder se lee SIN corregir (mide con l, graba con L)",
                 (double)(mx * RAD_A_GRADOS));
    }

    size_t tam = sizeof(E->prod_nvs);
    r = nvs_get_blob(h, NVS_CLAVE_PROD, &E->prod_nvs, &tam);
    if (r == ESP_ERR_NVS_NOT_FOUND)                  E->prod_motivo = "VACIA (nunca se han grabado: pulsa n)";
    else if (r != ESP_OK || tam != sizeof(E->prod_nvs)) E->prod_motivo = "ilegible (tamano o error de lectura)";
    else                                              E->prod_ok = prod_valido(&E->prod_nvs, &E->prod_motivo);

    uint32_t arr = 0;
    (void)nvs_get_u32(h, NVS_CLAVE_ARR, &arr);       /* si no existe, se queda en 0 */
    E->arranques = arr + 1;
    (void)nvs_set_u32(h, NVS_CLAVE_ARR, E->arranques);

    uint8_t marcha = 0;
    r = nvs_get_u8(h, NVS_CLAVE_MARCHA, &marcha);
    E->apagado_en_marcha = (r == ESP_OK) ? (int)marcha : -1;
    (void)nvs_set_u8(h, NVS_CLAVE_MARCHA, 0);
    g_marcha_nvs = 0;

    r = nvs_commit(h);
    nvs_close(h);
    if (r != ESP_OK) ESP_LOGE(TAG, "NVS: nvs_commit ha devuelto %s", esp_err_to_name(r));
}

/* Marca "en_marcha". SOLO se llama con los motores DESHABILITADOS: escribir
 * la flash para la cache de los dos nucleos unos ms (con el lazo cerrado eso
 * seria una pasada larga). Si el valor no cambia, no escribe. */
void nvs_marcha(uint8_t v)
{
    if (!g_nvs_ok || v == g_marcha_nvs) return;
    nvs_handle_t h;
    if (nvs_open(NVS_ESPACIO, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u8(h, NVS_CLAVE_MARCHA, v) == ESP_OK && nvs_commit(h) == ESP_OK) g_marcha_nvs = v;
    nvs_close(h);
}

/* Tecla n: graba los valores medidos en la fase 10; tecla k (robot): graba
 * los que acaba de medir 'c'. Los dos los RELEEN para comprobarlos (lo que
 * queda en g_prod_nvs es lo releido, no lo escrito). */
esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2])
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_prod_t d;
    memset(&d, 0, sizeof(d));
    d.version = NVS_VERSION;
    for (int i = 0; i < 2; i++) {
        d.cero[i]    = cero[i];
        d.sentido[i] = sentido[i];
    }
    d.crc = crc_prod(&d);

    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, NVS_CLAVE_PROD, &d, sizeof(d));
    if (r == ESP_OK) r = nvs_commit(h);
    if (r == ESP_OK) {
        size_t tam = sizeof(E->prod_nvs);
        r = nvs_get_blob(h, NVS_CLAVE_PROD, &E->prod_nvs, &tam);
        if (r == ESP_OK && tam != sizeof(E->prod_nvs)) r = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(h);
    if (r == ESP_OK) E->prod_ok = prod_valido(&E->prod_nvs, &E->prod_motivo);
    return r;
}

esp_err_t grabar_nvs_produccion(void)
{
    return grabar_nvs_valores(CERO_MEDIDO_FASE10, SENTIDO_MEDIDO_FASE10);
}

/* Tecla N: borra SOLO los datos de produccion (el contador de arranques se queda). */
esp_err_t borrar_nvs_produccion(void)
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_erase_key(h, NVS_CLAVE_PROD);
    if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;   /* ya estaba vacia */
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    if (r == ESP_OK) { E->prod_ok = false; E->prod_motivo = "BORRADA con N (pulsa n para grabarla)"; }
    return r;
}

/* ===================== (FASE 14) Modo equilibrio: utilidades ============== */

/* Copia de la foto de la IMU (la deja la tarea de la IMU; aqui solo se lee). */
void eq_foto(eq_imu_t *f)
{
    portENTER_CRITICAL(&E->mux_imu);
    *f = g_eq_imu;
    portEXIT_CRITICAL(&E->mux_imu);
}

/* Edad de la foto en us = ahora - la hora MAS VIEJA de los dos informes que
 * usa la ley (vector de rotacion para el pitch, giroscopo para gy). Sin
 * giroscopo (t_gyro_us = 0) sale enorme: corte / rechazo, que es lo que
 * toca, porque sin gy la ley no tiene su termino derivativo. */
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora)
{
    const int64_t t_viejo = (f->t_rv_us < f->t_gyro_us) ? f->t_rv_us : f->t_gyro_us;
    int64_t e = ahora - t_viejo;
    if (e < 0) e = 0;                       /* la foto puede ser de despues de 'ahora' (otro nucleo) */
    if (e > 0x7FFFFFFF) e = 0x7FFFFFFF;
    return (uint32_t)e;
}

esp_err_t grabar_tablas(void)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, "lut1", E->lut[0], sizeof(E->lut[0]));
    if (r == ESP_OK) r = nvs_set_blob(h, "lut2", E->lut[1], sizeof(E->lut[1]));
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    return r;
}

/* ====================== TAREA DE LA IMU (nucleo 1) ====================== */

void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    switch (pEvent->eventId) {
    case SH2_RESET:
        ESP_LOGW(TAG, "IMU: el modulo ha anunciado su reset ('reset complete', canal 1)");
        break;
    case SH2_SHTP_EVENT:
        portENTER_CRITICAL(&E->mux_imu);
        if (pEvent->shtpEvent == SHTP_BAD_SN) {
            E->IMU.bad_sn_total++;
            if (E->IMU.primer_informe) E->IMU.bad_sn_tras_1o++;
        }
        portEXIT_CRITICAL(&E->mux_imu);
        ESP_LOGW(TAG, "IMU: evento de transporte SHTP %u", (unsigned)pEvent->shtpEvent);
        break;
    default:
        break;
    }
}

/* (fase 15) La hora de la MUESTRA de un informe, en el reloj esp_timer, y lo
 * que tardo el BNO085 de la muestra al aviso. El SH-2 (sh2.c:725-727) da
 *   timestamp_uS = hora del aviso H_INTN (la que apunto la ISR, 32 bits del
 *                  esp_timer) + delay_uS
 * con delay_uS = (referenceDelta + delay) x 100 us, que sale de los campos
 * del propio informe. Asi que:
 *   - del aviso a la muestra: -delay_uS (la fusion interna; positivo si la
 *     lectura del manual es buena: lo confirma el banco con 'bno lat');
 *   - edad de la muestra al decodificar = (hora de ahora - timestamp_uS), con
 *     los 32 bits de abajo, que son los del esp_timer (aritmetica modular).
 * Si la edad no es creible (> 200 ms o 'negativa'), se cuenta como invalida y
 * se usa la hora de llegada (la de la fase 14). Llamar DENTRO de mux_imu. */
static int64_t imu_hora_muestra(const sh2_SensorEvent_t *pEvent, int64_t t_llegada)
{
    const int32_t lat_bno = (int32_t)(-pEvent->delay_uS);
    if (E->IMU.bno_lat_n == 0) {
        E->IMU.bno_lat_min_us = E->IMU.bno_lat_max_us = lat_bno;
    } else {
        if (lat_bno < E->IMU.bno_lat_min_us) E->IMU.bno_lat_min_us = lat_bno;
        if (lat_bno > E->IMU.bno_lat_max_us) E->IMU.bno_lat_max_us = lat_bno;
    }
    E->IMU.bno_lat_n++;
    const uint32_t edad = (uint32_t)t_llegada - (uint32_t)pEvent->timestamp_uS;
    if (edad > (uint32_t)IMU_EDAD_MUESTRA_MAX_US) {
        E->IMU.muestra_invalida++;
        return t_llegada;
    }
    return t_llegada - (int64_t)edad;
}

void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t v;
    if (sh2_decodeSensorEvent(&v, pEvent) != SH2_OK) return;

    /* (robot) giroscopo calibrado: se guarda tal cual llega, en ejes del
     * sensor; la correccion del montaje se hace al leerlo (imu_robot()). */
    if (v.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        const int64_t t = esp_timer_get_time();          /* (fase 14) hora de llegada */
        portENTER_CRITICAL(&E->mux_imu);
        E->IMU.gx = v.un.gyroscope.x;
        E->IMU.gy = v.un.gyroscope.y;
        E->IMU.gz = v.un.gyroscope.z;
        E->IMU.gyro_total++;
        E->IMU.hay_gyro = true;
        E->IMU.t_gyro_us = t;
        E->IMU.t_gyro_m_us = imu_hora_muestra(pEvent, t);   /* (fase 15) */
        /* (fase 18, cabecera R1) yaw solo del giroscopo: gz (el eje z del
         * sensor es el del robot: el montaje gira alrededor de z) por el dt
         * entre las horas de MUESTRA de dos informes seguidos. Un dt fuera de
         * 0-100 ms (el primero, o tras un hueco) no suma. */
        {
            static int64_t t_ant = 0;
            const int64_t tm = E->IMU.t_gyro_m_us;
            if (t_ant != 0) {
                const float dt = (float)(tm - t_ant) / 1e6f;
                if (dt > 0.0f && dt < 0.1f) g_imu_yaw_g_rad += v.un.gyroscope.z * dt;
            }
            t_ant = tm;
        }
        portEXIT_CRITICAL(&E->mux_imu);
        return;
    }
    if (v.sensorId != SH2_ROTATION_VECTOR) return;

    static uint8_t last_seq = 0;
    static bool    seq_ok   = false;
    const int64_t t = esp_timer_get_time();              /* (fase 14) hora de llegada */
    portENTER_CRITICAL(&E->mux_imu);
    if (seq_ok && (uint8_t)(v.sequence - last_seq) != 1) E->IMU.huecos++;
    last_seq = v.sequence;
    seq_ok   = true;
    E->IMU.rv_total++;
    E->IMU.primer_informe = true;
    E->IMU.qw = v.un.rotationVector.real;
    E->IMU.qi = v.un.rotationVector.i;
    E->IMU.qj = v.un.rotationVector.j;
    E->IMU.qk = v.un.rotationVector.k;
    g_imu_rv_acc_rad = v.un.rotationVector.accuracy;     /* (fase 18) precision que estima el BNO085 (rad) */
    g_imu_rv_cal = (int)(v.status & 0x03);               /* (fase 18) calidad 0-3 (bits 1-0 del estado, sh2_SensorValue.h:487) */
    E->IMU.t_rv_us = t;
    E->IMU.t_rv_m_us = imu_hora_muestra(pEvent, t);         /* (fase 15) */
    portEXIT_CRITICAL(&E->mux_imu);
}

bool imu_robot(imu_robot_t *r)
{
    float w0, i0, j0, k0, gxs, gys, gz;
    bool ok;
    portENTER_CRITICAL(&E->mux_imu);
    w0 = E->IMU.qw; i0 = E->IMU.qi; j0 = E->IMU.qj; k0 = E->IMU.qk;
    gxs = E->IMU.gx; gys = E->IMU.gy; gz = E->IMU.gz;
    ok = E->IMU.primer_informe;
    r->t_rv_us = E->IMU.t_rv_us;          /* (fase 14) las horas, en la MISMA copia que los datos */
    r->t_gyro_us = E->IMU.t_gyro_us;
    r->t_rv_m_us = E->IMU.t_rv_m_us;      /* (fase 15) */
    r->t_gyro_m_us = E->IMU.t_gyro_m_us;
    r->yaw_g = g_imu_yaw_g_rad * RAD_A_GRADOS;       /* (fase 18) */
    r->rv_acc = g_imu_rv_acc_rad * RAD_A_GRADOS;
    r->rv_cal = g_imu_rv_cal;
    portEXIT_CRITICAL(&E->mux_imu);
    if (!ok) return false;

    /* q_robot = q_sensor (x) qz(a): producto con un cuaternion que solo tiene
     * parte real y componente k */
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

/* (fase 15) despertar medido en el ultimo vaciado (lo copia la foto) */
static uint32_t s_ult_lat_us = 0;

static void drain_pending_reports(bool medir)
{
    /* Latencia de atencion de H_INTN: del flanco a empezar a vaciar (datasheet
     * 1.2.4.1: ~10 ms). H_INTN se libera en cuanto el modulo ve CS, asi que tras
     * una lectura puede volver a bajar: de ahi el bucle.
     * (fase 15) CORREGIDO: solo se cuenta si hay un flanco NUEVO desde el
     * ultimo vaciado contado y si el vaciado lo ha despertado ese flanco
     * (medir = true). Antes contaba tambien el primer vaciado, que mide desde
     * el ultimo flanco de la configuracion del arranque (de ahi los ~19 ms
     * fijos de 'lat max' desde 'B n 1'), y el de los 1 s sin flanco. */
    static uint32_t ult_flanco = 0;
    const uint32_t flanco = bno08x_hal_spi_last_edge_us();
    const uint32_t lat = (uint32_t)esp_timer_get_time() - flanco;
    const bool nuevo = (flanco != ult_flanco);
    ult_flanco = flanco;
    portENTER_CRITICAL(&E->mux_imu);
    E->IMU.lecturas++;
    if (medir && nuevo && lat < 0x7FFFFFFF) {
        if (lat > E->IMU.lat_max_us) E->IMU.lat_max_us = lat;
        if (lat > E->IMU.lat_max_arr_us) E->IMU.lat_max_arr_us = lat;
        E->IMU.lat_sum_us += lat;
        E->IMU.lat_n++;
        s_ult_lat_us = lat;
    }
    portEXIT_CRITICAL(&E->mux_imu);

    int guard = 0;
    while (gpio_get_level(IMU_INT_GPIO) == 0 && guard++ < 32) {
        sh2_service();
    }
    sh2_service();
}

/* (fase 14) Foto para el lazo, tras cada vaciado (26 par. 2): los angulos y
 * gy en ejes del robot y la hora de cada informe, copiados bajo mux_imu. El
 * coste (la cuenta de imu_robot(), unas decenas de us) va en el nucleo 1, no
 * en el lazo. */
static void eq_foto_publicar(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    portENTER_CRITICAL(&E->mux_imu);
    g_eq_imu.pitch_gr  = r.pitch;
    g_eq_imu.roll_gr   = r.roll;
    g_eq_imu.gy        = r.gy;
    g_eq_imu.t_rv_us   = r.t_rv_us;
    g_eq_imu.t_gyro_us = r.t_gyro_us;
    g_eq_imu.t_rv_m_us = r.t_rv_m_us;    /* (fase 15) */
    g_eq_imu.t_gyro_m_us = r.t_gyro_m_us;
    g_eq_imu.lat_us    = s_ult_lat_us;
    g_eq_imu.yaw_gr    = r.yaw;               /* (fase 18) */
    g_eq_imu.yaw_g_gr  = r.yaw_g;
    g_eq_imu.gz        = r.gz;
    g_eq_imu.valida    = true;
    portEXIT_CRITICAL(&E->mux_imu);
}

/* (fase 15) Tecla H: la tarea de la IMU cambia la tasa del vector de
 * rotacion y del giroscopo (los dos a la vez, la misma). Solo desde AQUI: el
 * SH-2 no es reentrante y esta es la unica tarea que lo atiende despues del
 * arranque. sh2_setSensorConfig() espera la respuesta del modulo atendiendo
 * el transporte ella misma, asi que los informes que lleguen mientras tanto
 * se decodifican igual. */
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
        E->imu_hz_aplicada = idx;
        ESP_LOGW(TAG, "IMU tasa | pedidos %d Hz al vector de rotacion y al giroscopo (periodo %" PRIu32 " us) | OK | "
                      "mira la tasa REAL en la linea B ('IMU ... Hz') y en la I ('giro ... Hz')", hz, periodo_us);
    } else {
        ESP_LOGE(TAG, "IMU tasa | %d Hz | FALLO (vector de rotacion %d, giroscopo %d): sigue en %d Hz",
                 hz, r1, r2, IMU_HZ_ESC[E->imu_hz_aplicada]);
        E->imu_hz_pedida = E->imu_hz_aplicada;
    }
}

void tarea_imu(void *arg)
{
    (void)arg;
    bno08x_hal_spi_set_int_task(xTaskGetCurrentTaskHandle());
    drain_pending_reports(false);                 /* (fase 15) este no se mide: viene del arranque */
    eq_foto_publicar();

    while (true) {
        const bool flanco = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) != 0);
        if (!flanco) {
            portENTER_CRITICAL(&E->mux_imu);
            E->IMU.sin_flancos_1s++;
            portEXIT_CRITICAL(&E->mux_imu);
            ESP_LOGW(TAG, "IMU: 1 s sin flanco en H_INTN (¿sensor parado o interrupcion perdida?)");
        }
        drain_pending_reports(flanco);
        eq_foto_publicar();
        /* (fase 15) tecla H: cambio de tasa pedido (fuera del equilibrio) */
        const int pedida = E->imu_hz_pedida;
        if (pedida != E->imu_hz_aplicada && !E->eq) imu_aplicar_tasa(pedida);
    }
}

/* ========================= Vigilante I2C ================================= */

/* Prueba de la direccion 0x36 (los encoders) en los DOS buses cada 5 s, con
 * i2c_master_probe sobre el bus que ya abrio la clase AS5600 (no se crea ni se
 * reconfigura nada). La 0x3A ya no se prueba: el [DATO PENDIENTE] n. 10 se
 * cerro el 13/10/2026 (era una direccion fantasma del barrido, no un
 * dispositivo). Y NO se barre el bus: ver la cabecera, punto 5. */
static void vigilante_tanda(void)
{
    for (int b = 0; b < 2; b++) {
        i2c_master_bus_handle_t h = g_bus_master[b];
        if (h == NULL) { g_vig_err[b] = g_vig_err[b] + 1; continue; }
        if (i2c_master_probe(h, 0x36, pdMS_TO_TICKS(VIGILANTE_TIMEOUT_MS)) == ESP_OK) E->vig_0x36[b] = E->vig_0x36[b] + 1;
    }
    E->vig_tandas = E->vig_tandas + 1;
}

void tarea_vigilante(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VIGILANTE_MS));
        if (E->vigilante) vigilante_tanda();
    }
}

/* ===================== TAREA DE INFORME Y TECLADO (nucleo 1) ============== */

/* ---- Servos ---- */
static uint32_t us_a_duty(int us)      { return (uint32_t)lroundf((float)us * SERVO_CUENTAS / SERVO_PERIODO_US); }
float    duty_a_us(uint32_t d)  { return (float)d * SERVO_PERIODO_US / SERVO_CUENTAS; }

/* (robot) Todo pulso que sale hacia una pata pasa por aqui: nunca fuera de
 * [min, max] de SU pata (R1 de la cabecera). */
int servo_us_limitado(int i, int us)
{
    if (us < SERVO_MIN_US[i]) us = SERVO_MIN_US[i];
    if (us > SERVO_MAX_US[i]) us = SERVO_MAX_US[i];
    return us;
}

/* theta (convenio del CAD, grados) que corresponde a un pulso, con el ancla
 * 1500 us = -55 grados y la pendiente de la fase 8. Es CALCULADO: ningun
 * theta del robot montado se ha medido con transportador. */
float servo_theta_de_us(int i, int us)
{
    return SERVO_ANCLA_THETA + ((float)us - SERVO_ANCLA_US) / ((float)SERVO_SIGNO[i] * SERVO_US_POR_GRADO[i]);
}

bool servo_ledc_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = SERVO_MODO;
    t.duty_resolution = SERVO_RES;
    t.timer_num       = SERVO_TIMER;
    t.freq_hz         = SERVO_FREQ_HZ;
    t.clk_cfg         = LEDC_USE_APB_CLK;
    esp_err_t r = ledc_timer_config(&t);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config ha fallado (%s): 300 Hz con 14 bits no caben", esp_err_to_name(r));
        return false;
    }
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num   = SERVO[i].gpio;
        c.speed_mode = SERVO_MODO;
        c.channel    = SERVO[i].canal;
        c.timer_sel  = SERVO_TIMER;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.duty       = 0;                    /* arranca SIN PULSOS */
        c.hpoint     = 0;
        r = ledc_channel_config(&c);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config de %s ha fallado (%s)", SERVO[i].nombre, esp_err_to_name(r));
            return false;
        }
    }
    return true;
}

void servo_aplicar(int i)
{
    servo_est_t *e = &E->SERVO_EST[i];
    if (e->activo) e->actual_us = servo_us_limitado(i, e->actual_us);   /* (robot) cinturon y tirantes */
    const uint32_t d = e->activo ? us_a_duty(e->actual_us) : 0;
    if (d == e->duty) return;
    if (ledc_set_duty(SERVO_MODO, SERVO[i].canal, d) != ESP_OK ||
        ledc_update_duty(SERVO_MODO, SERVO[i].canal) != ESP_OK) {
        e->err_ledc++;
        ESP_LOGE(TAG, "%s: el LEDC ha devuelto error al cambiar el pulso (errores %" PRIu32 ")",
                 SERVO[i].nombre, e->err_ledc);
        return;
    }
    e->duty = d;
}

/* Un tick de control de 10 ms: rampa del barrido lento, o salto directo en el
 * rapido. El LEDC sigue emitiendo a 300 Hz por su cuenta. */
void servo_control_tick(void)
{
    for (int i = 0; i < 2; i++) {
        servo_est_t *e = &E->SERVO_EST[i];
        if (!e->activo) { servo_aplicar(i); continue; }

        if (e->modo != SERVO_PARADO) {
            e->espera_ms += CONTROL_MS;
            if (e->espera_ms >= VAIVEN_PAUSA_S * 1000) {
                e->espera_ms = 0;
                e->extremo = !e->extremo;
                /* (robot) de limite a limite de SU pata, nunca mas alla */
                e->objetivo_us = e->extremo ? SERVO_MAX_US[i] : SERVO_MIN_US[i];
            }
        }
        e->objetivo_us = servo_us_limitado(i, e->objetivo_us);
        if (e->actual_us == e->objetivo_us) { servo_aplicar(i); continue; }

        if (e->modo == SERVO_RAPIDO) {
            e->actual_us = e->objetivo_us;         /* peor caso del buck */
        } else {
            const int paso = RAMPA_US_TICK;
            if (e->objetivo_us > e->actual_us) e->actual_us += (e->objetivo_us - e->actual_us > paso) ? paso : (e->objetivo_us - e->actual_us);
            else                               e->actual_us -= (e->actual_us - e->objetivo_us > paso) ? paso : (e->actual_us - e->objetivo_us);
        }
        servo_aplicar(i);
    }
}

/* ---- Divisor de bateria ---- */
bool adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit = {};
    unit.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&unit, &s_adc) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo new_unit"); return false; }
    adc_oneshot_chan_cfg_t ch = {};
    ch.atten    = BAT_ATTEN;
    ch.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(s_adc, BAT_CH, &ch) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo config_channel"); return false; }
    adc_cali_curve_fitting_config_t cali = {};
    cali.unit_id  = ADC_UNIT_1;
    cali.chan     = BAT_CH;
    cali.atten    = BAT_ATTEN;
    cali.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali, &s_cali) != ESP_OK) {
        s_cali = NULL;      /* regla de tres aproximada; la leyenda lo dice */
        ESP_LOGW(TAG, "ADC: sin calibracion de fabrica (eFuse): la tension sale por regla de tres");
    }
    return true;
}

float bat_volts(bat_lectura_t *l)
{
    long acc = 0;
    l->n_ok = 0; l->raw_min = ADC_RAW_MAX; l->raw_max = 0;
    l->sat_raw = l->sat_techo = l->error = false;
    l->raw_medio = 0; l->mv_pin = 0;

    for (int i = 0; i < ADC_MUESTRAS; i++) {
        int r = 0;
        if (adc_oneshot_read(s_adc, BAT_CH, &r) != ESP_OK) continue;
        acc += r; l->n_ok++;
        if (r < l->raw_min) l->raw_min = r;
        if (r > l->raw_max) l->raw_max = r;
        if (r >= ADC_RAW_MAX) l->sat_raw = true;
    }
    if (l->n_ok < ADC_MUESTRAS) { l->error = true; return NAN; }

    l->raw_medio = (int)((acc + l->n_ok / 2) / l->n_ok);
    int mv = 0;
    if (s_cali) {
        if (adc_cali_raw_to_voltage(s_cali, l->raw_medio, &mv) != ESP_OK) { l->error = true; return NAN; }
    } else {
        mv = l->raw_medio * ADC_TECHO_MV / ADC_RAW_MAX;
    }
    l->mv_pin = mv;
    if (mv >= ADC_TECHO_MV) l->sat_techo = true;
    if (l->sat_raw || l->sat_techo) return NAN;
    return (mv / 1000.0f) * BAT_RATIO;
}

/* Recoger el handle del bus que ya abrio la clase AS5600, para el vigilante:
 * con el bus ya abierto, i2c_bus_create() devuelve el mismo (aviso "uses the
 * externally initialized bus handle"). OJO (fase 6): reutilizar un bus
 * abierto pone a 0 la cuenta de dispositivos y crea otro mutex; es inocuo
 * mientras nadie llame a deinit()/i2c_bus_delete(). En la fase 12 ya NO se
 * barre el bus con este handle (punto 5 de la cabecera). */
void preparar_vigilante(void)
{
    for (int b = 0; b < 2; b++) {
        const i2c_port_t puerto = (b == 0) ? I2C_NUM_0 : I2C_NUM_1;
        const gpio_num_t scl = (b == 0) ? GPIO_NUM_41 : GPIO_NUM_39;
        const gpio_num_t sda = (b == 0) ? GPIO_NUM_42 : GPIO_NUM_40;
        i2c_config_t conf = {};
        conf.mode = I2C_MODE_MASTER;
        conf.sda_io_num = sda;
        conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
        conf.scl_io_num = scl;
        conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
        conf.master.clk_speed = 400 * 1000;
        conf.clk_flags = 0;
        g_bus_legacy[b] = i2c_bus_create(puerto, &conf);
        if (g_bus_legacy[b] != NULL) {
            g_bus_master[b] = i2c_bus_get_internal_bus_handle(g_bus_legacy[b]);
        }
        ESP_LOGI(TAG, "bus %d (ENC%d) listo para el vigilante: %s", b, b + 1,
                 g_bus_master[b] ? "handle del driver nuevo OK" : "SIN handle");
    }
}

/* (fase 21) los demas modulos usan los MISMOS objetos (MOT[i], ENC[i], DRV[i]) a traves de estas tres */
BLDCMotor      *vega_hw_motor(int i)   { return MOT[i]; }
BLDCDriver3PWM *vega_hw_driver(int i)  { return DRV[i]; }
AS5600Seguro   *vega_hw_encoder(int i) { return ENC[i]; }

/* (fase 21) el modulo recibe el estado compartido una vez, al principio de app_main */
void vega_hw_iniciar(vega_estado_t *e)
{
    E = e;
}

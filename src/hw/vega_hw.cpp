/*
 * VEGA · hw/vega_hw.cpp — el hardware: motores, encoders, servos, bateria y vigilante I2C
 *
 * Es la unica parte del programa que habla con los perifericos (salvo la IMU, en vega_imu.cpp,
 * y la flash, en vega_nvs.cpp). Los demas modulos usan las funciones de vega_hw.h y no tocan
 * los pines directamente.
 *
 * Contenido:
 *   1. Los objetos de los motores: driver, motor y encoder de cada rueda
 *   2. Motores: techo de tension y quitar el par
 *   3. Encoders: lectura segura y tabla de correccion
 *   4. Vigilante I2C: comprueba cada 5 s que los dos encoders contestan
 *   5. Servos de las patas: pulso en us, limites y rampa
 *   6. Bateria: lectura del divisor de tension por el ADC
 *   7. Utilidades
 */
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
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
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

static const char *TAG = "robot";
static vega_estado_t *E = NULL;

static float lut_error(int i, float a);
static void vigilante_tanda(void);
static uint32_t us_a_duty(int us);


/* ======================================================================================
 * 1. Los objetos de los motores
 *    Cada rueda tiene un driver trifasico (3 PWM + EN), un motor de 11 pares de polos y un
 *    encoder AS5600. Son objetos de SimpleFOC; se crean aqui y los demas modulos los piden
 *    con vega_hw_motor(i), vega_hw_driver(i) y vega_hw_encoder(i). Indice 0 = FOC1, 1 = FOC2.
 * ====================================================================================== */

static BLDCDriver3PWM driver1(FOC[0].in1, FOC[0].in2, FOC[0].in3, FOC[0].en);
static BLDCDriver3PWM driver2(FOC[1].in1, FOC[1].in2, FOC[1].in3, FOC[1].en);
static BLDCMotor      motor1(PARES_POLOS);
static BLDCMotor      motor2(PARES_POLOS);
static AS5600Seguro   enc1(ENC_PINES[0].puerto, ENC_PINES[0].scl, ENC_PINES[0].sda, 0);
static AS5600Seguro   enc2(ENC_PINES[1].puerto, ENC_PINES[1].scl, ENC_PINES[1].sda, 1);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Seguro   *const ENC[2] = { &enc1, &enc2 };

/* Motor i (0 = FOC1, 1 = FOC2) */
BLDCMotor      *vega_hw_motor(int i)   { return MOT[i]; }
/* Driver FOC i */
BLDCDriver3PWM *vega_hw_driver(int i)  { return DRV[i]; }
/* Encoder i */
AS5600Seguro   *vega_hw_encoder(int i) { return ENC[i]; }

/* Recibe el estado compartido (desde app_main) */
void vega_hw_iniciar(vega_estado_t *e)
{
    E = e;
}


/* ======================================================================================
 * 2. Motores
 * ====================================================================================== */

/* Techo de tension de un motor en lazo cerrado. Hay que poner LOS DOS limites de la libreria:
   el del motor y el del PID de velocidad; si solo se pone uno, el otro sigue mandando. */
void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;
}

/* EN de FOC1 y FOC2 a 0: los drivers dejan de dar par al momento.
   Lo usan ESPACIO (consola), LB+RB (hilo del mando) y el perro (si el lazo se para). */
void hw_quitar_en(void)
{
    gpio_set_level((gpio_num_t)FOC[0].en, 0);
    gpio_set_level((gpio_num_t)FOC[1].en, 0);
}


/* ======================================================================================
 * 3. Encoders
 *    AS5600Seguro es el encoder de SimpleFOC con tres anadidos: cuenta los fallos de lectura,
 *    devuelve el ultimo angulo bueno si una lectura falla, y resta el error medido con l
 *    (la tabla de correccion, E->hw.lut) para que el angulo sea mas exacto.
 * ====================================================================================== */

/* Error del encoder i en el angulo a (rad): interpola entre los dos trozos de la tabla mas cercanos */
static float lut_error(int i, float a)
{
    const float paso = 2.0f * (float)M_PI / (float)LUT_N;
    float f = a / paso - 0.5f;
    int   k = (int)floorf(f);
    const float w = f - (float)k;
    const int k0 = (k % LUT_N + LUT_N) % LUT_N;
    const int k1 = (k0 + 1) % LUT_N;
    return E->hw.lut[i][k0] * (1.0f - w) + E->hw.lut[i][k1] * w;
}

/* Lectura del AS5600 con recuento de fallos, ultimo angulo bueno y correccion por tabla.
   La llama SimpleFOC en cada vuelta del lazo; si falla CORTE_I2C_SEGUIDAS veces seguidas, el lazo corta. */
float AS5600Seguro::getSensorAngle()
{
    const int64_t t0 = esp_timer_get_time();
    float a = AS5600::getSensorAngle();
    const int64_t t1 = esp_timer_get_time();

    us_lectura = (uint32_t)(t1 - t0);
    lecturas   = lecturas + 1;

    if (a < 0.0f) {
        errores  = errores + 1;
        seguidos = seguidos + 1;
        return ultimo_angulo;
    }
    seguidos = 0;
    ultimo_crudo = a;
    if (E->hw.lut_on[idx] && !E->hw.lut_crudo) {
        a -= lut_error(idx, a);
        const float dos_pi = 2.0f * (float)M_PI;
        if (a < 0.0f)    a += dos_pi;
        if (a >= dos_pi) a -= dos_pi;
    }
    ultimo_angulo = a;
    return a;
}


/* ======================================================================================
 * 4. Vigilante I2C (tecla z)
 *    Una tarea de baja prioridad que cada 5 s pregunta a la direccion 0x36 de los dos buses,
 *    para saber si los encoders siguen conectados aunque el lazo no los este leyendo.
 * ====================================================================================== */

static volatile uint32_t g_vig_err[2] = { 0, 0 };
static i2c_master_bus_handle_t g_bus_master[2] = { NULL, NULL };
static i2c_bus_handle_t        g_bus_legacy[2] = { NULL, NULL };

/* Recoge el handle de cada bus I2C, que ya abrio el encoder al iniciarse (se llama despues de enc.init) */
void preparar_vigilante(void)
{
    for (int b = 0; b < 2; b++) {
        const i2c_port_t puerto = ENC_PINES[b].puerto;
        const gpio_num_t scl = ENC_PINES[b].scl;
        const gpio_num_t sda = ENC_PINES[b].sda;
        i2c_config_t conf = {};
        conf.mode = I2C_MODE_MASTER;
        conf.sda_io_num = sda;
        conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
        conf.scl_io_num = scl;
        conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
        conf.master.clk_speed = I2C_CLK_HZ;
        conf.clk_flags = 0;
        g_bus_legacy[b] = i2c_bus_create(puerto, &conf);
        if (g_bus_legacy[b] != NULL) {
            g_bus_master[b] = i2c_bus_get_internal_bus_handle(g_bus_legacy[b]);
        }
        ESP_LOGI(TAG, "bus %d (ENC%d) listo para el vigilante: %s", b, b + 1,
                 g_bus_master[b] ? "handle del driver nuevo OK" : "SIN handle");
    }
}

/* Una tanda: pregunta a 0x36 en los dos buses y cuenta las respuestas */
static void vigilante_tanda(void)
{
    for (int b = 0; b < 2; b++) {
        i2c_master_bus_handle_t h = g_bus_master[b];
        if (h == NULL) { g_vig_err[b] = g_vig_err[b] + 1; continue; }
        if (i2c_master_probe(h, 0x36, pdMS_TO_TICKS(VIGILANTE_TIMEOUT_MS)) == ESP_OK) E->vig.resp_0x36[b] = E->vig.resp_0x36[b] + 1;
    }
    E->vig.tandas = E->vig.tandas + 1;
}

/* Tarea del vigilante: una tanda cada VIGILANTE_MS mientras este encendido */
void tarea_vigilante(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VIGILANTE_MS));
        if (E->vig.on) vigilante_tanda();
    }
}


/* ======================================================================================
 * 5. Servos de las patas
 *    El servo se manda con un pulso de 1265..1733 us repetido a 300 Hz, generado por el LEDC.
 *    El LEDC cuenta en duty (cuentas de 14 bits por periodo), de ahi las conversiones.
 *    E->servo.pata[i] guarda a donde va cada pata; servo_control_tick la mueve cada 10 ms.
 * ====================================================================================== */

/* Pulso del servo (us) a duty del LEDC */
static uint32_t us_a_duty(int us)      { return (uint32_t)lroundf((float)us * SERVO_CUENTAS / SERVO_PERIODO_US); }
/* Duty del LEDC a pulso del servo (us) */
float    duty_a_us(uint32_t d)  { return (float)d * SERVO_PERIODO_US / SERVO_CUENTAS; }

/* Todo pulso que sale hacia una pata pasa por aqui: nunca fuera de [min, max] de SU pata */
int servo_us_limitado(int i, int us)
{
    if (us < SERVO_MIN_US[i]) us = SERVO_MIN_US[i];
    if (us > SERVO_MAX_US[i]) us = SERVO_MAX_US[i];
    return us;
}

/* Angulo theta de la pata (convenio del CAD, grados) que corresponde a un pulso */
float servo_theta_de_us(int i, int us)
{
    return SERVO_ANCLA_THETA + ((float)us - SERVO_ANCLA_US) / ((float)SERVO_SIGNO[i] * SERVO_US_POR_GRADO[i]);
}

/* Configura el LEDC de los dos servos SIN sacar pulso (duty 0): las patas no se mueven hasta s */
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
        c.duty       = 0;
        c.hpoint     = 0;
        r = ledc_channel_config(&c);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config de %s ha fallado (%s)", SERVO[i].nombre, esp_err_to_name(r));
            return false;
        }
    }
    return true;
}

/* Saca el pulso actual del servo i (o ninguno si esta desenganchado); solo toca el LEDC si cambia */
void servo_aplicar(int i)
{
    servo_est_t *e = &E->servo.pata[i];
    if (e->activo) e->actual_us = servo_us_limitado(i, e->actual_us);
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

/* Un tick de control (cada 10 ms, tarea de informe): acerca cada pata a su objetivo.
   PARADO: va a su objetivo a RAMPA_US_TICK us por tick y se queda alli.
   LENTO / RAPIDO (teclas v / w): vaiven entre los dos extremos, cambiando cada 3 s; el rapido
   salta de golpe en vez de ir con rampa. */
void servo_control_tick(void)
{
    for (int i = 0; i < 2; i++) {
        servo_est_t *e = &E->servo.pata[i];
        if (!e->activo) { servo_aplicar(i); continue; }

        if (e->modo != SERVO_PARADO) {
            e->espera_ms += CONTROL_MS;
            if (e->espera_ms >= VAIVEN_PAUSA_S * 1000) {
                e->espera_ms = 0;
                e->extremo = !e->extremo;
                e->objetivo_us = e->extremo ? SERVO_MAX_US[i] : SERVO_MIN_US[i];
            }
        }
        e->objetivo_us = servo_us_limitado(i, e->objetivo_us);
        if (e->actual_us == e->objetivo_us) { servo_aplicar(i); continue; }

        if (e->modo == SERVO_RAPIDO) {
            e->actual_us = e->objetivo_us;
        } else {
            const int paso = RAMPA_US_TICK;
            if (e->objetivo_us > e->actual_us) e->actual_us += (e->objetivo_us - e->actual_us > paso) ? paso : (e->objetivo_us - e->actual_us);
            else                               e->actual_us -= (e->actual_us - e->objetivo_us > paso) ? paso : (e->actual_us - e->objetivo_us);
        }
        servo_aplicar(i);
    }
}


/* ======================================================================================
 * 6. Bateria
 *    La tension de la bateria (hasta 12,6 V) pasa por un divisor que la baja a menos de 3,1 V
 *    para el ADC. Se leen 32 muestras, se hace la media y se pasa a mV con la calibracion de
 *    fabrica del chip (si la tiene).
 * ====================================================================================== */

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;

/* Configura el ADC del divisor (false si no se puede: el robot sigue, sin dato de bateria) */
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
        s_cali = NULL;
        ESP_LOGW(TAG, "ADC: sin calibracion de fabrica (eFuse): la tension sale por regla de tres");
    }
    return true;
}

/* Tension de la bateria (V); NAN si el ADC falla o satura. Rellena l con el detalle de la lectura */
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


/* ======================================================================================
 * 7. Utilidades
 * ====================================================================================== */

/* Nombre del motivo del ultimo reset (para la cabecera y la linea C) */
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

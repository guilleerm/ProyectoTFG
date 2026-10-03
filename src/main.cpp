/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 4 - divisor de bateria (GPIO1 / ADC1_CH0)
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 3 (la ESP32 alimentada solo por
 *  el buck), que sigue recuperable en el repositorio con
 *  `git show 7e9f231:src/main.cpp`. Las cifras de la fase 3 (3,349 V / 3,323 V,
 *  34,5 mA, 142 latidos sin reinicio) las produjo ESE programa, no este.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Mide la tension de la bateria 3S a traves del divisor de la placa y la
 *  imprime una vez por segundo. La bateria (hasta 12,6 V) no puede entrar tal
 *  cual en el ESP32, que solo admite 3,3 V en el pin: el divisor la reparte
 *  entre dos resistencias y al pin llega una fraccion.
 *
 *      VBAT --[ R10 ]--+--[ R9 ]-- GND        el punto medio (con 100 nF a GND)
 *                      |                      va al GPIO1 = ADC1_CH0
 *                      +-- GPIO1
 *
 *      V_pin = VBAT * R9 / (R9 + R10)    ->    VBAT = V_pin * (R10 + R9) / R9
 *
 *  El numero (R10 + R9) / R9 es el "ratio" del divisor. Con las resistencias
 *  nominales (100 k + 33 k) sale 4,0303 (REFERENCIA_Hardware_Pinout_y_
 *  Aclaraciones.md, §4 y §7). OJO: los 4.13 y 4.128 que circulaban por el
 *  firmware antiguo son INCORRECTOS. Aqui el ratio no es el nominal sino el que
 *  sale de las resistencias que midio el alumno con el multimetro (mas abajo):
 *  el error de las resistencias entra multiplicado directamente en la lectura
 *  de la bateria, y el multimetro es la referencia del criterio.
 *
 *  COMO SE LEE LA TENSION DEL PIN
 *  ---------------------------------------------------------------------------
 *  El convertidor (ADC) da un numero entero ("crudo", de 0 a 4095 con 12 bits).
 *  Ese numero no es proporcional a la tension: la unidad de calibracion de
 *  ESP-IDF (esquema "curve fitting", que usa los datos grabados en la eFuse de
 *  fabrica) lo convierte a milivoltios. Para reducir ruido se promedian
 *  ADC_MUESTRAS lecturas por linea.
 *
 *  EL TECHO DEL ADC, QUE ESTE PROGRAMA NO CALLA
 *  ---------------------------------------------------------------------------
 *  Con la atenuacion de 12 dB (ADC_ATTEN_DB_12) el convertidor mide de 0 a
 *  3100 mV, no hasta 3300 mV, y su error total es de +/-50 mV (ESP32-S3 Series
 *  Datasheet, tabla "ADC Calibration Results"; cifras en 16_TABLERO.md §9.1,
 *  porque el PDF pierde los digitos al extraer el texto). Espressif avisa ademas
 *  de que en algunos chips el maximo real baja a ~2900 mV.
 *
 *  Consecuencias, ya decididas (el alumno acepta el techo y lo declara; no se
 *  toca el divisor ni el buck):
 *    - Techo de la lectura garantizada en la bateria = 3100 mV * ratio
 *      (12,49 V con el ratio nominal; el programa imprime el suyo al arrancar).
 *      Una bateria llena (12,6 V) queda POR ENCIMA.
 *    - +/-50 mV en el pin son +/-50 mV * ratio = +/-0,20 V en la bateria: en el
 *      peor caso el ADC se come el presupuesto entero del criterio (0,2 V).
 *    - Por encima del techo el ADC no se limita a "dar el maximo": la calibracion
 *      sigue sacando un numero que parece bueno y no lo es (la funcion de
 *      ESP-IDF solo recorta el crudo a 4095, no la tension). Por eso el programa
 *      declara la lectura SATURADA, en vez de imprimir una cifra, cuando:
 *        (a) alguna de las muestras CRUDAS toca el maximo (4095), o
 *        (b) la lectura calibrada llega a 3100 mV.
 *      Una linea saturada dice ">= X V" (cota inferior) y nada mas.
 *    - Eso NO es el limite de dano del pin. El limite de dano es 3,3 V y esta
 *      bien: 12,6 V / 4,0303 = 3,126 V. El programa tambien avisa si el pin
 *      calculado pasa de 3300 mV.
 *
 *  COMO SE USA (resumen; el procedimiento completo esta en el plan de pruebas,
 *  §FASE 4)
 *  ---------------------------------------------------------------------------
 *  1) Monitor abierto y escuchando; alimentar desde el buck con la bateria
 *     puesta y el divisor conectado al GPIO1.
 *  2) En cada punto de ensayo, con el nodo CARGADO (el ESP32 ya conectado al
 *     divisor y el programa corriendo: un nodo de alta impedancia no se
 *     caracteriza en circuito abierto), leer con el multimetro la tension en el
 *     extremo de R10 que va a la bateria (respecto a GND) y apuntarla junto con
 *     el numero de linea `n` de la consola de ese instante.
 *  3) Criterio: |bat - multimetro| <= 0,2 V en los DOS puntos, y los dos DENTRO
 *     del rango (por debajo del techo): un punto en la zona saturada no vale.
 *
 *  El programa solo imprime. Las tensiones y las resistencias las mide el alumno.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fase4";

/* ---------------------------------------------------------------------------
 * Divisor: resistencias MEDIDAS por el alumno con el multimetro el 03/10/2026,
 * EN CIRCUITO y con la bateria desconectada (R9 = 32,5 kohm entre el punto medio
 * y GND; R10 = 98,2 kohm entre el punto medio y el lado de bateria; las dos en
 * serie, 130,8 kohm). Nominales: 100 k y 33 k (ratio 4,0303). Al estar medidas
 * en circuito pueden leer algo bajo por caminos en paralelo: si el plan manda
 * repetirlas con una pata levantada, se actualizan AQUI y se recompila.
 * ------------------------------------------------------------------------- */
#define BAT_R10_KOHM   98.2f
#define BAT_R9_KOHM    32.5f
#define BAT_RATIO      ((BAT_R10_KOHM + BAT_R9_KOHM) / BAT_R9_KOHM)   /* 4,0215 */
#define BAT_RATIO_NOMINAL  ((100.0f + 33.0f) / 33.0f)                 /* 4,0303 */

/* ---------------------------------------------------------------------------
 * ADC: GPIO1 = ADC1_CH0 en el ESP32-S3.
 * ------------------------------------------------------------------------- */
#define BAT_CH         ADC_CHANNEL_0
#define BAT_ATTEN      ADC_ATTEN_DB_12
#define ADC_MUESTRAS   32        /* promedio por linea (reduce el ruido) */

/* Maximo del numero crudo con 12 bits (SOC_ADC_RTC_MAX_BITWIDTH = 12 en el S3). */
#define ADC_RAW_MAX    4095

/* Datasheet ESP32-S3, tabla "ADC Calibration Results", atenuacion de 12 dB:
 * rango de medida efectivo 0-3100 mV y error total +/-50 mV (16_TABLERO.md §9.1). */
#define ADC_TECHO_MV   3100
#define ADC_ERROR_MV   50

/* Limite de DANO del pin (no es el del ADC): por encima de 3,3 V se estropea. */
#define PIN_MAX_MV     3300

#define PERIODO_MS     1000
#define TASK_STACK     4096

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;     /* NULL = sin calibracion de fabrica */

/* Resultado de una lectura, con todo lo necesario para no callar nada. */
typedef struct {
    int  n_ok;          /* muestras leidas sin error de las ADC_MUESTRAS pedidas */
    int  raw_medio;     /* media de los crudos */
    int  raw_min;       /* crudo minimo de la ventana */
    int  raw_max;       /* crudo maximo de la ventana (dispersion = max - min) */
    int  mv_pin;        /* tension en el pin, ya calibrada, en mV */
    bool sat_raw;       /* alguna muestra cruda ha tocado el maximo (4095) */
    bool sat_techo;     /* la lectura calibrada ha llegado al techo de 3100 mV */
    bool error;         /* no se ha podido leer (no se da cifra) */
} bat_lectura_t;

/* Nombre del motivo del ultimo reset (enumerado esp_reset_reason_t de ESP-IDF). */
static const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:   return "UNKNOWN";
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "EFUSE";
    case ESP_RST_PWR_GLITCH:return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP:return "CPU_LOCKUP";
    default:                return "?";
    }
}

/* Techo de la lectura garantizada, expresado en voltios de bateria. */
static float bat_techo_volts(void)
{
    return (ADC_TECHO_MV / 1000.0f) * BAT_RATIO;
}

/*
 * Configura el ADC1 y su calibracion. Devuelve true si el ADC esta listo; la
 * calibracion puede faltar (s_cali == NULL) y en ese caso cada linea lo dice.
 */
static bool bat_init(void)
{
    adc_oneshot_unit_init_cfg_t unit = { };
    unit.unit_id = ADC_UNIT_1;
    esp_err_t e = adc_oneshot_new_unit(&unit, &s_adc);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit fallo: %s", esp_err_to_name(e));
        return false;
    }

    adc_oneshot_chan_cfg_t chan = { };
    chan.atten    = BAT_ATTEN;
    chan.bitwidth = ADC_BITWIDTH_DEFAULT;       /* en el S3: 12 bits */
    e = adc_oneshot_config_channel(s_adc, BAT_CH, &chan);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel fallo: %s", esp_err_to_name(e));
        return false;
    }

    adc_cali_curve_fitting_config_t cali = { };
    cali.unit_id  = ADC_UNIT_1;
    cali.chan     = BAT_CH;
    cali.atten    = BAT_ATTEN;
    cali.bitwidth = ADC_BITWIDTH_DEFAULT;
    e = adc_cali_create_scheme_curve_fitting(&cali, &s_cali);
    if (e != ESP_OK) {
        /* El esquema usa los datos de fabrica de la eFuse. Sin ellos la
         * tension sale de una regla de tres que NO es la calibracion: se
         * sigue, pero cada linea lleva la marca cal=NO. */
        s_cali = NULL;
        ESP_LOGW(TAG, "sin calibracion de fabrica (%s): las tensiones saldran de una regla de "
                      "tres aproximada y cada linea llevara cal=NO", esp_err_to_name(e));
    }
    return true;
}

/*
 * Lectura de la bateria. Promedia ADC_MUESTRAS crudos, los pasa a mV con la
 * calibracion y multiplica por el ratio.
 *
 * Devuelve la tension de la bateria en VOLTIOS, o NAN cuando NO hay una cifra
 * que dar: lectura saturada (crudo en el maximo o lectura en el techo de
 * 3100 mV) o error de lectura. Quien la llame no puede confundir una lectura
 * saturada con una buena: el NAN se propaga, y `l` dice por que.
 */
static float bat_volts(bat_lectura_t *l)
{
    long acc = 0;
    l->n_ok = 0;
    l->raw_min = ADC_RAW_MAX;
    l->raw_max = 0;
    l->sat_raw = l->sat_techo = l->error = false;
    l->raw_medio = l->mv_pin = 0;

    for (int i = 0; i < ADC_MUESTRAS; i++) {
        int r = 0;
        if (adc_oneshot_read(s_adc, BAT_CH, &r) != ESP_OK) continue;
        acc += r;
        l->n_ok++;
        if (r < l->raw_min) l->raw_min = r;
        if (r > l->raw_max) l->raw_max = r;
        if (r >= ADC_RAW_MAX) l->sat_raw = true;     /* (a) una muestra toca el maximo */
    }
    if (l->n_ok < ADC_MUESTRAS) {       /* cualquier fallo de lectura invalida la linea */
        l->error = true;
        return NAN;
    }

    l->raw_medio = (int)((acc + l->n_ok / 2) / l->n_ok);

    int mv = 0;
    if (s_cali) {
        if (adc_cali_raw_to_voltage(s_cali, l->raw_medio, &mv) != ESP_OK) {
            l->error = true;
            return NAN;
        }
    } else {
        mv = l->raw_medio * ADC_TECHO_MV / ADC_RAW_MAX;     /* aproximacion SIN calibrar */
    }
    l->mv_pin = mv;
    if (mv >= ADC_TECHO_MV) l->sat_techo = true;            /* (b) la lectura llega al techo */

    if (l->sat_raw || l->sat_techo) return NAN;             /* saturada: no se da cifra */
    return (mv / 1000.0f) * BAT_RATIO;
}

/*
 * Una linea por segundo. Campos:
 *   n          numero de linea (para casar con las notas del banco).
 *   crudo      media de las 32 muestras y entre parentesis el minimo y el maximo
 *              de la ventana; el 4095 es el tope del convertidor.
 *   pin        tension calibrada en el GPIO1, en mV (lo que ve el chip).
 *   bat        tension de la bateria = pin * ratio, o SATURADA (">= X V": solo
 *              una cota inferior, NO una medida).
 *   sat        cuantas lineas llevan saturadas desde el arranque.
 *   pin_max    maximo del pin visto desde el arranque; el limite de dano es 3300.
 *   cal        curve = calibracion de fabrica; NO = regla de tres aproximada.
 *   reset      motivo del ultimo reset (si es 9 BROWNOUT, la bateria con carga
 *              ha hundido el riel de 3,3 V y la medida de ese punto no vale).
 */
static void adc_task(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 0, n_sat = 0;
    int pin_max = 0;

    for (;;) {
        bat_lectura_t l;
        const float v = bat_volts(&l);
        n++;

        if (l.mv_pin > pin_max) pin_max = l.mv_pin;
        const bool saturada = l.sat_raw || l.sat_techo;
        if (saturada) n_sat++;

        if (l.error) {
            ESP_LOGE(TAG, "n=%" PRIu32 " | ERROR de lectura del ADC (%d de %d muestras): sin cifra",
                     n, l.n_ok, ADC_MUESTRAS);
        } else if (saturada) {
            ESP_LOGW(TAG, "n=%" PRIu32 " | crudo %d (min %d, max %d) | pin %d mV | bat SATURADA: >= %.2f V, "
                          "FUERA DE RANGO, no es una medida (%s%s%s) | sat %" PRIu32 " | pin_max %d mV | cal=%s | reset %d (%s)",
                     n, l.raw_medio, l.raw_min, l.raw_max, l.mv_pin, bat_techo_volts(),
                     l.sat_raw ? "crudo en el maximo" : "",
                     (l.sat_raw && l.sat_techo) ? " y " : "",
                     l.sat_techo ? "lectura en el techo de 3100 mV" : "",
                     n_sat, pin_max, s_cali ? "curve" : "NO", (int)motivo, nombre_reset(motivo));
        } else {
            ESP_LOGI(TAG, "n=%" PRIu32 " | crudo %d (min %d, max %d) | pin %d mV | bat %.2f V | sat %" PRIu32
                          " | pin_max %d mV | cal=%s | reset %d (%s)",
                     n, l.raw_medio, l.raw_min, l.raw_max, l.mv_pin, v,
                     n_sat, pin_max, s_cali ? "curve" : "NO", (int)motivo, nombre_reset(motivo));
        }

        /* Limite de dano del pin: independiente del techo del ADC. */
        if (l.mv_pin > PIN_MAX_MV) {
            ESP_LOGE(TAG, "!!! PIN POR ENCIMA DE 3,3 V (%d mV): desconectar la bateria", l.mv_pin);
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS));
    }
}

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 4: divisor de bateria (GPIO1 / ADC1_CH0) ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)",
             esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100),
             (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "divisor: R10 = %.1f kohm, R9 = %.1f kohm (multimetro, en circuito, 03/10/2026) -> "
                  "ratio %.4f (nominal 100k+33k = %.4f)",
             BAT_R10_KOHM, BAT_R9_KOHM, BAT_RATIO, BAT_RATIO_NOMINAL);
    ESP_LOGI(TAG, "ADC1_CH0, atenuacion 12 dB, %d muestras por linea; rango garantizado 0-%d mV, "
                  "error total +/-%d mV", ADC_MUESTRAS, ADC_TECHO_MV, ADC_ERROR_MV);
    ESP_LOGI(TAG, "TECHO de la bateria: %d mV * %.4f = %.2f V (por encima la lectura sale SATURADA); "
                  "error del ADC en la bateria: +/-%.2f V",
             ADC_TECHO_MV, BAT_RATIO, bat_techo_volts(), (ADC_ERROR_MV / 1000.0f) * BAT_RATIO);
    ESP_LOGI(TAG, "limite de dano del pin: %d mV (a 12,6 V de bateria entran %.3f V)",
             PIN_MAX_MV, 12.6f / BAT_RATIO);

    if (motivo == ESP_RST_BROWNOUT) {
        ESP_LOGW(TAG, "el ultimo reset fue BROWNOUT: el riel de 3,3 V se ha caido (carga de la "
                      "bateria?). Se sigue midiendo, pero la medida de ese punto no vale.");
    }

    if (!bat_init()) {
        ESP_LOGE(TAG, "no se ha podido inicializar el ADC: sin ADC no hay ensayo");
        return;
    }
    ESP_LOGI(TAG, "calibracion de fabrica (curve fitting): %s", s_cali ? "SI" : "NO");

    if (xTaskCreate(adc_task, "adc", TASK_STACK, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea de lectura");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; una linea por segundo en la tarea 'adc'");
}

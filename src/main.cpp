/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 5 - barrido I2C de los dos buses de encoder (2x AS5600)
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 4 (divisor de bateria), que
 *  sigue recuperable en el repositorio con `git show bd0dfb3:src/main.cpp`
 *  (y el de la fase 3 con `git show 7e9f231:src/main.cpp`). Las cifras de esas
 *  fases las produjeron ESOS programas, no este.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Pregunta, direccion por direccion, quien contesta en cada uno de los dos
 *  buses I2C de los encoders. Un bus I2C son dos cables, SDA (datos) y SCL
 *  (reloj), con una resistencia de subida (pull-up) a 3V3 en cada uno. El
 *  maestro (el ESP32) manda en el bus una direccion de 7 bits y si hay un
 *  dispositivo con esa direccion, responde con un bit de "recibido" (ACK). El
 *  barrido es repetir eso con las direcciones 1..126 y apuntar las que
 *  contestan. Un AS5600 contesta en 0x36 (datasheet del AS5600, "The slave
 *  address of the AS5600 is 0x36"). Los dos AS5600 tienen la MISMA direccion;
 *  por eso hay dos buses, uno por encoder, y lo que contesta en un bus no dice
 *  nada del otro.
 *
 *      Bus   Encoder   SDA      SCL      Puerto del ESP32   Conector
 *      ENC1  (rueda 1) GPIO42   GPIO41   I2C_NUM_0          J7 o J8 (*)
 *      ENC2  (rueda 2) GPIO40   GPIO39   I2C_NUM_1          J8 o J7 (*)
 *
 *      (*) el netlist no dice que conector es cual: se averigua por
 *          continuidad (plan de pruebas, §FASE 5). Pinout:
 *          REFERENCIA_Hardware_Pinout_y_Aclaraciones.md §2.
 *
 *  CRITERIO DE LA FASE: 0x36 en CADA bus. El programa lo declara en una linea
 *  por bus ("CRITERIO 0x36: OK" o "FALLA"), diciendo puerto y GPIO.
 *
 *  POR QUE EL BARRIDO USA LA CAPA `i2c_bus` Y NO `i2c_master` A PELO
 *  ---------------------------------------------------------------------------
 *  La clase AS5600 de esp_simplefoc (la de las fases 6 y 10) crea su propio bus
 *  con `i2c_bus_create()` y lo borra con `i2c_bus_delete()`
 *  (components/esp_simplefoc/port/angle_sensor/as5600.cpp, `init()` y
 *  `deinit()`). El barrido usa exactamente esas mismas llamadas, de modo que
 *  al terminar el puerto queda libre y la clase lo puede tomar: aqui NO se
 *  llama a `i2c_new_master_bus()` ni a nada de `driver/i2c_master.h`.
 *
 *  Matiz leido en el codigo (no esta en el plan): en ESTA compilacion
 *  (ESP-IDF 5.5.0) el componente `i2c_bus` se compila desde `i2c_bus_v2.c`,
 *  que por dentro ya usa el driver nuevo (`i2c_new_master_bus`), porque su
 *  CMakeLists solo elige `i2c_bus.c` (driver antiguo) si IDF < 5.3 o si esta
 *  activo CONFIG_I2C_BUS_BACKWARD_CONFIG (aqui no lo esta, sdkconfig). Es
 *  decir: "antiguo" describe la API `i2c_bus_*`, no el driver de debajo. La
 *  regla practica no cambia: hay que pasar por `i2c_bus_*`.
 *
 *  OJO con las resistencias de subida internas: igual que la clase AS5600, el
 *  barrido activa las de dentro del ESP32 (~decenas de kohm). Con ellas un bus
 *  corto puede contestar aunque los 4,7 kohm de la placa no estuvieran. Para
 *  ensayar SOLO con los de la placa, poner USAR_PULLUP_INTERNO a 0 y recompilar.
 *
 *  LECTURA INFORMATIVA DE LOS REGISTROS (no entra en el criterio)
 *  ---------------------------------------------------------------------------
 *  Si un bus contesta en 0x36, el programa lee dos registros del AS5600:
 *    STATUS (0x0B): bit 5 = MD (iman detectado), bit 4 = ML (ganancia al
 *                   maximo, iman demasiado debil), bit 3 = MH (ganancia al
 *                   minimo, iman demasiado fuerte).
 *    AGC    (0x1A): ganancia automatica; el rango es 0-255 a 5 V y 0-128 a 3,3 V.
 *  (Datasheet del AS5600, mapa de registros y descripcion de STATUS y AGC.)
 *  Sirve para dejar escrito que encoder lleva el iman delante. Un AS5600 SIN
 *  iman contesta el barrido igual que uno con iman (0x36): lo que cambia son
 *  estos registros (MD = 0, ML = 1, AGC al tope de 128 a 3,3 V). Eso es la
 *  lectura esperada de un encoder sin iman, NO una averia, y no cambia el
 *  veredicto del barrido.
 *
 *  FORMA DEL ENSAYO
 *  ---------------------------------------------------------------------------
 *  Un solo bloque de arranque y despues un barrido completo cada 5 s. Se
 *  repite a proposito: si el monitor se abre tarde no se pierde el resultado, y
 *  si se mueve un cable con el programa corriendo, el barrido siguiente lo
 *  refleja. Cada barrido crea el bus, lo barre y lo BORRA (el puerto queda
 *  libre antes del siguiente). El motivo del reset va en cada resumen.
 *
 *  El programa solo escucha y lee: no escribe en ningun registro del AS5600.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "fase5";

/* Direccion de 7 bits del AS5600 (datasheet: 0x36 = 0110110). */
#define AS5600_ADDR        0x36
#define AS5600_REG_STATUS  0x0B
#define AS5600_REG_AGC     0x1A
#define AS5600_MD          (1u << 5)    /* iman detectado */
#define AS5600_ML          (1u << 4)    /* iman demasiado debil (ganancia al maximo) */
#define AS5600_MH          (1u << 3)    /* iman demasiado fuerte (ganancia al minimo) */

/* Reloj del bus: 400 kHz, el mismo que usa la clase AS5600 (as5600.cpp, init()). */
#define I2C_HZ             (400 * 1000)

/* 1 = resistencias de subida internas del ESP32 activadas (como la clase AS5600);
 * 0 = solo las de 4,7 kohm de la placa (ver la cabecera).
 * 04/10/2026: puesto a 0 para la prueba de 10 minutos de la fase 5. La ejecucion
 * que cierra la fase (commit feb9113) se hizo con 1. Cada resumen de barrido
 * imprime el valor en uso (campo `pullup_interno`) para que el volcado lo diga
 * aunque se pierda el bloque de arranque. */
#define USAR_PULLUP_INTERNO 0

#define PERIODO_MS         5000
#define MAX_DISP           16           /* tamano del buffer de direcciones */
#define TASK_STACK         4096

/* Descripcion fija de cada bus: nombre, puerto y los dos GPIO. */
typedef struct {
    const char  *nombre;
    i2c_port_t   puerto;
    const char  *puerto_txt;
    gpio_num_t   sda;
    gpio_num_t   scl;
} bus_t;

static const bus_t BUSES[2] = {
    { "ENC1", I2C_NUM_0, "I2C_NUM_0", GPIO_NUM_42, GPIO_NUM_41 },   /* SDA 42, SCL 41 */
    { "ENC2", I2C_NUM_1, "I2C_NUM_1", GPIO_NUM_40, GPIO_NUM_39 },   /* SDA 40, SCL 39 */
};

/* Resultado de barrer un bus. */
typedef struct {
    bool     bus_ok;            /* se pudo crear el bus */
    uint8_t  n;                 /* dispositivos que contestaron (puede pasar de MAX_DISP) */
    uint8_t  dir[MAX_DISP];     /* sus direcciones (solo las primeras MAX_DISP) */
    bool     hay_36;            /* 0x36 entre ellos: el criterio */
    bool     reg_ok;            /* se pudieron leer STATUS y AGC */
    uint8_t  status;            /* registro 0x0B */
    uint8_t  agc;               /* registro 0x1A */
    bool     liberado;          /* el bus se borro bien al terminar */
} barrido_t;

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

/*
 * Lee STATUS y AGC del AS5600 que contesta en 0x36 de este bus. Crea un
 * "dispositivo" sobre el bus, lee dos bytes y lo borra: el bus queda sin
 * dispositivos colgando, que es lo que exige `i2c_bus_delete()` para poder
 * liberar el puerto (cuenta de referencias a 0).
 */
static void leer_registros(i2c_bus_handle_t bus, barrido_t *r)
{
    r->reg_ok = false;
    i2c_bus_device_handle_t dev = i2c_bus_device_create(bus, AS5600_ADDR, 0);   /* 0 = reloj del bus */
    if (dev == NULL) return;

    uint8_t st = 0, agc = 0;
    const esp_err_t e1 = i2c_bus_read_byte(dev, AS5600_REG_STATUS, &st);
    const esp_err_t e2 = i2c_bus_read_byte(dev, AS5600_REG_AGC, &agc);
    if (e1 == ESP_OK && e2 == ESP_OK) {
        r->status = st;
        r->agc = agc;
        r->reg_ok = true;
    }
    i2c_bus_device_delete(&dev);
}

/*
 * Un barrido completo de un bus: crear el bus -> barrer 1..126 -> (si contesta
 * 0x36) leer STATUS y AGC -> BORRAR el bus. Es la secuencia del plan, §FASE 5.
 */
static void barrer(const bus_t *b, barrido_t *r)
{
    *r = barrido_t{};

    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = b->sda;
    conf.sda_pullup_en = USAR_PULLUP_INTERNO ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    conf.scl_io_num = b->scl;
    conf.scl_pullup_en = USAR_PULLUP_INTERNO ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    conf.master.clk_speed = I2C_HZ;
    conf.clk_flags = 0;

    i2c_bus_handle_t bus = i2c_bus_create(b->puerto, &conf);
    if (bus == NULL) return;                    /* bus_ok = false: no se pudo ni crear */
    r->bus_ok = true;

    r->n = i2c_bus_scan(bus, r->dir, MAX_DISP);
    const uint8_t guardadas = (r->n < MAX_DISP) ? r->n : MAX_DISP;
    for (uint8_t i = 0; i < guardadas; i++) {
        if (r->dir[i] == AS5600_ADDR) r->hay_36 = true;
    }

    if (r->hay_36) leer_registros(bus, r);

    /* Liberar el puerto antes de que la clase AS5600 (fase 6) lo tome. */
    r->liberado = (i2c_bus_delete(&bus) == ESP_OK) && (bus == NULL);
}

/* Imprime las lineas de un bus. La primera es la que cierra el criterio. */
static void informar(const bus_t *b, const barrido_t *r)
{
    char lista[MAX_DISP * 6 + 8] = "";
    size_t k = 0;
    const uint8_t guardadas = (r->n < MAX_DISP) ? r->n : MAX_DISP;
    for (uint8_t i = 0; i < guardadas && k + 6 < sizeof(lista); i++) {
        k += snprintf(lista + k, sizeof(lista) - k, "%s0x%02X", i ? " " : "", r->dir[i]);
    }

    if (!r->bus_ok) {
        ESP_LOGE(TAG, "%s | %s | SDA GPIO%d | SCL GPIO%d | NO SE PUDO CREAR EL BUS (i2c_bus_create devolvio NULL) | "
                      "CRITERIO 0x36: FALLA",
                 b->nombre, b->puerto_txt, (int)b->sda, (int)b->scl);
        return;
    }

    if (r->hay_36) {
        ESP_LOGI(TAG, "%s | %s | SDA GPIO%d | SCL GPIO%d | %u dispositivo(s): %s | CRITERIO 0x36: OK",
                 b->nombre, b->puerto_txt, (int)b->sda, (int)b->scl, (unsigned)r->n, lista);
        if (r->reg_ok) {
            const bool md = (r->status & AS5600_MD) != 0;
            const bool ml = (r->status & AS5600_ML) != 0;
            const bool mh = (r->status & AS5600_MH) != 0;
            ESP_LOGI(TAG, "%s |   registros (informativo): STATUS 0x%02X -> MD=%d ML=%d MH=%d | AGC=%u | %s",
                     b->nombre, r->status, md, ml, mh, (unsigned)r->agc,
                     md ? "iman detectado"
                        : (ml ? "SIN IMAN delante (MD=0, ML=1): lectura esperada de un AS5600 sin iman, no es averia"
                              : "MD=0 sin ML: ni detecta iman ni marca ganancia al maximo; mirar con calma"));
        } else {
            ESP_LOGW(TAG, "%s |   contesta en 0x36 pero no se pudieron leer STATUS/AGC (no afecta al criterio)",
                     b->nombre);
        }
    } else if (r->n == 0) {
        ESP_LOGW(TAG, "%s | %s | SDA GPIO%d | SCL GPIO%d | 0 dispositivo(s): BUS VACIO | CRITERIO 0x36: FALLA "
                      "(comprobar con el multimetro: 3V3 en el encoder, 4,7 kohm a 3V3 en SDA y SCL, "
                      "SDA/SCL no cruzados; ver plan §FASE 5)",
                 b->nombre, b->puerto_txt, (int)b->sda, (int)b->scl);
    } else {
        ESP_LOGW(TAG, "%s | %s | SDA GPIO%d | SCL GPIO%d | %u dispositivo(s): %s | CRITERIO 0x36: FALLA "
                      "(contesta algo, pero no el 0x36)",
                 b->nombre, b->puerto_txt, (int)b->sda, (int)b->scl, (unsigned)r->n, lista);
    }

    if (!r->liberado) {
        ESP_LOGW(TAG, "%s |   el bus NO se libero bien al terminar (i2c_bus_delete): la clase AS5600 no podria tomarlo",
                 b->nombre);
    }
}

/*
 * Una pasada cada PERIODO_MS. Campos del resumen de cada pasada:
 *   barrido  numero de pasada (para casar con las notas del banco).
 *   ENC1/ENC2  OK si ese bus contesto en 0x36 en ESTA pasada, FALLA si no.
 *   aciertos  en cuantas de las pasadas hechas contesto el 0x36 (n/total): lo
 *            que importa para decir "estable" y no "salio una vez".
 *   pullup_interno  1 = resistencias de subida internas del ESP32 activadas, 0 = solo
 *            las de 4,7 kohm de la placa (campo anadido el 04/10/2026).
 *   reset    motivo del ultimo reset (1 = POWERON es el arranque limpio).
 */
static void barrido_task(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 0;
    uint32_t aciertos[2] = {0, 0};

    for (;;) {
        n++;
        barrido_t r[2];
        for (int i = 0; i < 2; i++) {
            barrer(&BUSES[i], &r[i]);
            informar(&BUSES[i], &r[i]);
            if (r[i].hay_36) aciertos[i]++;
        }
        ESP_LOGI(TAG, "barrido %" PRIu32 " | ENC1 %s | ENC2 %s | aciertos ENC1 %" PRIu32 "/%" PRIu32
                      ", ENC2 %" PRIu32 "/%" PRIu32 " | pullup_interno %d | reset %d (%s)",
                 n, r[0].hay_36 ? "OK" : "FALLA", r[1].hay_36 ? "OK" : "FALLA",
                 aciertos[0], n, aciertos[1], n, USAR_PULLUP_INTERNO, (int)motivo, nombre_reset(motivo));

        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS));
    }
}

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 5: barrido I2C de los dos buses de encoder (AS5600, 0x36) ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)",
             esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100),
             (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: %s, SDA GPIO%d, SCL GPIO%d, %d kHz",
                 BUSES[i].nombre, BUSES[i].puerto_txt, (int)BUSES[i].sda, (int)BUSES[i].scl, I2C_HZ / 1000);
    }
    ESP_LOGI(TAG, "resistencias de subida internas del ESP32: %s",
             USAR_PULLUP_INTERNO ? "ACTIVADAS (como la clase AS5600)"
                                 : "DESACTIVADAS (solo las de 4,7 kohm de la placa)");
    ESP_LOGI(TAG, "criterio: 0x36 en cada bus; un barrido cada %d s y cada bus se crea y se BORRA en cada pasada",
             PERIODO_MS / 1000);

    if (xTaskCreate(barrido_task, "scan", TASK_STACK, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea del barrido");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; los barridos salen de la tarea 'scan'");
}

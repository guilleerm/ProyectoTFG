/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 7 - IMU BNO085 por SPI
 *  REPETIDO A 3 MHz el 05/10/2026 (1afcb20) Y, AL FALLAR, A 1 MHz el 09/10/2026
 * ===========================================================================
 *
 *  ESTE FICHERO ES EL ENSAYO DE LA FASE 7 (git show 40b0763:src/main.cpp) CON
 *  UN SOLO CAMBIO DE CONFIGURACION: el reloj del SPI de la IMU pasa de 1 MHz a
 *  3 MHz (IMU_SPI_CLOCK_HZ, mas abajo). Lo demas son cuatro campos nuevos en el
 *  resumen de cada 5 s, para que cualquier linea del volcado diga con que
 *  configuracion se produjo: reloj del SPI, tick de FreeRTOS (desde el commit
 *  anterior, 1000 Hz), cuenta de eventos de transporte SHTP (el aviso suelto
 *  puede perderse en el volcado; la cuenta no) y motivo del ultimo reset, mas
 *  una linea de arranque con el reloj REAL que da el driver (el divisor no
 *  siempre clava el pedido). `git diff 40b0763 -- src/main.cpp` ensena eso, el
 *  titulo del arranque y estos comentarios, y nada mas.
 *  Sustituye al ensayo de la fase 8, que sigue recuperable con
 *  `git show 73b74b4:src/main.cpp`.
 *
 *  CRITERIO DEL CAMBIO A 3 MHz (16_TABLERO.md, seccion 9, decision 4): con el
 *  ensayo corriendo, que sigan en 0 las tramas descartadas y que no aparezca el
 *  evento SHTP_BAD_SN (6). Si aparece cualquiera de los dos, se vuelve a 1 MHz,
 *  se anota y se sigue con la fase 9. Las cifras de la fase 7 (100 Hz, 0 tramas
 *  descartadas, latencia 22-23 us) siguen valiendo, declaradas como medidas a
 *  1 MHz y con el tick a 100 Hz.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  1) Abre el hal SPI del BNO085 (componente sh2_bno08x, bno08x_hal_spi.c): crea
 *     el bus SPI en modo 3, configura H_INTN como interrupcion, NRST como salida
 *     y hace el pulso de reset.
 *  2) sh2_open() arranca la pila SH-2 y espera (hasta 200 ms, tope interno de la
 *     libreria) el anuncio de reset del modulo: "reset complete" por el canal 1.
 *     Ese anuncio es la primera prueba de que el enlace SPI funciona.
 *  3) sh2_getProdIds() pide la version de firmware del sensor hub: queda en el
 *     registro del ensayo (numero de parte, version, causa del ultimo reset).
 *  4) Activa el vector de rotacion (SH2_ROTATION_VECTOR = 0x05) a 100 Hz. Eso es
 *     un "Set Feature" (0xFD) por el canal de control de SH-2 con
 *     reportInterval_us = 10000.
 *  5) Una tarea de servicio se despierta con LA INTERRUPCION de H_INTN (GPIO 14),
 *     no con sondeo a ciegas: el ISR del hal apunta el instante del flanco y
 *     despierta la tarea; la tarea vacia todas las tramas pendientes y cada
 *     200 ms imprime el cuaternion y los angulos de Euler en grados.
 *  6) Cada 5 s imprime un resumen con los numeros que hay que anotar en el plan de
 *     pruebas: tasa real de informes, huecos de secuencia (informes perdidos),
 *     latencia maxima de atencion de H_INTN y estado del transporte SPI.
 *
 *  PINOUT (continuidad verificada el 2/10/2026) Y COLORES DEL ARNES
 *  ---------------------------------------------------------------------------
 *    SCK=GPIO12 amarillo | MISO=GPIO11 verde | MOSI=GPIO13 azul
 *    CS =GPIO10 blanco   | INT =GPIO14 negro | RST =GPIO9 rojo
 *    OJO: en este arnes el ROJO y el NEGRO son SENALES, no alimentacion
 *    (VCC y GND van por otro cableado). PS0 y PS1 van unidos a 3,3 V (modo SPI);
 *    los pull-up de 10k de la placa estan en CS y en RST.
 *
 *  Nota sobre los pines del ESP32-S3: el IO_MUX asigna por defecto FSPID/MOSI a
 *  GPIO11 y FSPIQ/MISO a GPIO13, es decir, al reves que este arnes. Por eso los
 *  pines se dan siempre de forma explicita y nunca se deja que el driver los
 *  elija: con el driver de SPI master los dos van por la matriz de GPIO y no hay
 *  ninguna pega, pero confiar en los valores por defecto si la tendria.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"   /* esp_reset_reason(), para el campo reset del resumen */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bno08x_hal_spi.h"
#include "sh2.h"
#include "sh2_err.h"   /* SH2_OK y los codigos de error */

/*
 * euler.h y sh2_SensorValue.h NO llevan guardas extern "C" y sus .c se compilan
 * como C: incluidas sin mas desde este fichero C++, el compilador buscaria
 * simbolos con nombre C++ ("mangled") y el enlazado fallaria al no encontrarlos.
 */
extern "C" {
#include "euler.h"
#include "sh2_SensorValue.h"
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "ENSAYO";

/* ---------------------------- Pinout de la placa ------------------------- */
#define IMU_SPI_HOST     SPI2_HOST
#define IMU_SCK_GPIO     GPIO_NUM_12   /* amarillo */
#define IMU_MISO_GPIO    GPIO_NUM_11   /* verde  (= H_MISO del BNO085) */
#define IMU_MOSI_GPIO    GPIO_NUM_13   /* azul   (= H_MOSI del BNO085) */
#define IMU_CS_GPIO      GPIO_NUM_10   /* blanco */
#define IMU_INT_GPIO     GPIO_NUM_14   /* negro  (H_INTN, activo en bajo) */
#define IMU_RST_GPIO     GPIO_NUM_9    /* rojo   (NRST) */

/*
 * Reloj del bus. La fase 7 arranco a 1 MHz para el primer encendido: el
 * datasheet permite hasta 3 MHz (6.5.2) y el hal avisa si se pasa. Subirlo es
 * cambiar este numero cuando la trama llegue entera, no tocar el hal.
 *
 * 05/10/2026: 1 MHz -> 3 MHz, el techo del propio componente
 * (BNO08X_SPI_MAX_CLOCK_HZ, bno08x_hal_spi.h:33). Por que ahora: con el FOC en
 * marcha, cada trama de la IMU ocupa el bus y la tarea un tercio del tiempo
 * (una trama del vector de rotacion son 23 B, medidos en la fase 7: 184 us de
 * reloj a 1 MHz, 61 us a 3 MHz).
 * Si sale alguna trama descartada o un SHTP_BAD_SN, se vuelve a (1000 * 1000).
 *
 * 09/10/2026: VUELTA A 1 MHz por el criterio. A 3 MHz (commit 1afcb20) el
 * enlace no llego a levantarse en dos arranques seguidos
 * (logs/device-monitor-261009-113509.log y ...113538.log): la cabecera SHTP
 * llega como 32767 B (los dos bytes de longitud a 0xFF: MISO leido siempre en
 * alto), la trama se descarta y el modulo no anuncia su reset en 200 ms. El
 * modulo SI respondio al reset (hal_open no dio error: H_INTN bajo tras NRST),
 * asi que alimentacion, RST e INT funcionan. Esta repeticion a 1 MHz, con el
 * tick ya a 1000 Hz, separa las dos causas posibles: si aqui va, falla el
 * reloj de 3 MHz con este arnes; si aqui tampoco va, es otra cosa (cableado o
 * el cambio de tick) y no se sigue.
 */
#define IMU_SPI_CLOCK_HZ (1000 * 1000)

/* Vector de rotacion a 100 Hz: 10 000 us entre informes (maximo del RV: 400 Hz). */
#define IMU_RV_PERIOD_US (10000)
#define IMU_RV_RATE_HZ   (1000000 / IMU_RV_PERIOD_US)

/* Tope de espera del primer informe tras activar el sensor. */
#define IMU_FIRST_REPORT_TIMEOUT_US (5000000)   /* 5 s */

/* Ritmos de impresion. Un cuaternion+angulos son unos 150 caracteres: a 115200
 * baudios (11520 B/s) son 13 ms por linea, o sea ~77 lineas/s. Si se imprimiera
 * cada informe (100 Hz) la consola se saturaria y el retraso se comeria la
 * atencion de H_INTN; por eso se imprime 1 de cada 20 (5 Hz). */
#define IMU_PRINT_PERIOD_US   (200000)
#define IMU_SUMMARY_PERIOD_US (5000000)

/* ------------------------------ Estado global ---------------------------- */
/* Lo escribe el callback de sensores y lo lee la tarea de servicio. Es el mismo
 * contexto de tarea (ambos se ejecutan dentro de sh2_service()), asi que no hace
 * falta proteccion: el ISR no toca nada de esto. */
static sh2_SensorValue_t last_value;
static bool     have_rv = false;
static uint32_t rv_count = 0;
static uint32_t rv_gaps = 0;
static uint8_t  last_seq = 0;
static bool     seq_valid = false;

/* Latencia de atencion de H_INTN: de flanco a bus vacio. Son los us que se
 * anotan en el plan de pruebas (el datasheet pide atenderlo en ~10 ms). */
static uint32_t int_lat_max_us = 0;
static uint32_t int_lat_sum_us = 0;
static uint32_t int_lat_n = 0;

static volatile bool reset_seen = false;

/* Eventos de transporte SHTP (anadido para la repeticion a 3 MHz): el aviso
 * suelto de sh2_event_cb se puede perder en un volcado largo; la cuenta va en
 * cada resumen. BAD_SN (6) es el que pide el criterio del cambio de reloj. */
static uint32_t shtp_eventos = 0;
static uint32_t shtp_bad_sn = 0;

/* Reloj REAL del SPI en kHz, el que ha podido sacar el driver (lo pide
 * spi_device_get_actual_freq() en el arranque). El driver elige el divisor mas
 * cercano al pedido, por arriba o por abajo (hal/esp32s3/include/hal/spi_ll.h,
 * spi_ll_master_cal_clock), asi que el numero que se cita es este, no el
 * pedido. 0 = no se ha podido leer. */
static int spi_khz_real = 0;

/* Nombre del motivo de reset (enumerado esp_reset_reason_t de ESP-IDF 5.5,
 * components/esp_system/include/esp_system.h). */
static const char *nombre_reset(esp_reset_reason_t r)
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

/* --------------------------- Callbacks de SH-2 --------------------------- */

/* Eventos asincronos: reset del modulo y eventos del transporte. */
static void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;

    switch (pEvent->eventId) {
    case SH2_RESET:
        reset_seen = true;
        ESP_LOGI(TAG, "SH-2: el modulo ha anunciado su reset ('reset complete', canal 1)");
        break;

    case SH2_SHTP_EVENT:
        /* Si aparecen SHTP_BAD_SN (6) o SHTP_BAD_FRAGMENT (5) de forma repetida,
         * la lectura SPI no esta reconstruyendo bien las tramas. */
        shtp_eventos++;
        if (pEvent->shtpEvent == SH2_SHTP_BAD_SN) {
            shtp_bad_sn++;
        }
        ESP_LOGW(TAG, "SH-2: evento de transporte SHTP %u", (unsigned)pEvent->shtpEvent);
        break;

    case SH2_GET_FEATURE_RESP:
        ESP_LOGI(TAG, "SH-2: configuracion leida del sensor 0x%02X (intervalo %" PRIu32 " us)",
                 (unsigned)pEvent->sh2SensorConfigResp.sensorId,
                 pEvent->sh2SensorConfigResp.sensorConfig.reportInterval_us);
        break;

    default:
        break;
    }
}

/* Callback de informes de sensor. Aqui llega la trama ya despiezada por SH-2. */
static void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;

    sh2_SensorValue_t value;
    if (sh2_decodeSensorEvent(&value, pEvent) != SH2_OK) {
        return;
    }
    if (value.sensorId != SH2_ROTATION_VECTOR) {
        return;
    }

    /* Control de continuidad: el numero de secuencia sube de uno en uno; cada
     * salto es un informe que se ha perdido (o que no se ha leido a tiempo). */
    if (seq_valid && (uint8_t)(value.sequence - last_seq) != 1) {
        rv_gaps++;
    }
    last_seq = value.sequence;
    seq_valid = true;

    last_value = value;
    have_rv = true;
    rv_count++;
}

/* ------------------------------ Impresion -------------------------------- */

static void print_quaternion(void)
{
    const sh2_RotationVectorWAcc_t *q = &last_value.un.rotationVector;
    const float R2D = 180.0f / (float)M_PI;

    /*
     * Se usan las tres funciones sueltas de euler.c y NO q_to_ypr(): en euler.h
     * el prototipo nombra los parametros al reves que la implementacion (el 5o
     * argumento recibe el yaw, no el roll). Con q_to_yaw/q_to_pitch/q_to_roll no
     * hay lugar a confusion.
     */
    float roll  = q_to_roll(q->real, q->i, q->j, q->k) * R2D;
    float pitch = q_to_pitch(q->real, q->i, q->j, q->k) * R2D;
    float yaw   = q_to_yaw(q->real, q->i, q->j, q->k) * R2D;

    /* Marco de referencia: el Android del datasheet (2), X a la derecha, Y hacia
     * arriba en la cara del modulo, Z hacia fuera. El roll gira sobre X, el pitch
     * sobre Y y el yaw sobre Z; el yaw es relativo al norte magnetico. */
    ESP_LOGI(TAG, "RV #%" PRIu32 " q(w,i,j,k)=(%+.4f %+.4f %+.4f %+.4f) | R=%+7.2f P=%+7.2f Y=%+7.2f deg | calidad=%u/3 prec=%+.2f deg",
             rv_count, q->real, q->i, q->j, q->k,
             roll, pitch, yaw,
             (unsigned)(last_value.status & 0x03), q->accuracy * R2D);
}

static void print_summary(uint32_t window_us, uint32_t reports_in_window)
{
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();

    float hz_real = (window_us > 0) ? (reports_in_window * 1000000.0f / (float)window_us) : 0.0f;
    uint32_t lat_med = (int_lat_n > 0) ? (int_lat_sum_us / int_lat_n) : 0;

    /* int_lat_max_us es global (no se reinicia nunca): interesa el peor caso de
     * toda la sesion. La media, en cambio, es de esta ventana de 5 s.
     * Los cuatro ultimos campos (SPI, tick, SHTP, reset) se anaden en la
     * repeticion a 3 MHz: dicen con que configuracion salio ESTA linea aunque se
     * pierda el bloque de arranque. */
    const esp_reset_reason_t motivo = esp_reset_reason();
    ESP_LOGI(TAG, "--- %" PRIu32 " ms: %" PRIu32 " informes (pedidos %.1f Hz, medidos %.1f Hz) | huecos de secuencia %" PRIu32
                  " | flancos H_INTN %" PRIu32 " | latencia H_INTN max %" PRIu32 " us (media %" PRIu32 " us)"
                  " | tramas SPI %" PRIu32 " ok / %" PRIu32 " descartadas | escrituras %" PRIu32 " (aplazadas %" PRIu32
                  ", resets %" PRIu32 ") | ultima trama %u B cabecera %02X %02X %02X %02X"
                  " | SPI %d Hz (real %d kHz) | tick %d Hz | eventos SHTP %" PRIu32 " (BAD_SN %" PRIu32 ") | reset %d (%s)",
             window_us / 1000, reports_in_window, (double)IMU_RV_RATE_HZ, (double)hz_real,
             rv_gaps, st->irq_edges, int_lat_max_us, lat_med,
             st->frames_ok, st->frames_dropped,
             st->writes_ok, st->writes_deferred, st->resets_for_write,
             (unsigned)st->last_len, st->last_hdr[0], st->last_hdr[1],
             st->last_hdr[2], st->last_hdr[3],
             (int)IMU_SPI_CLOCK_HZ, spi_khz_real, (int)configTICK_RATE_HZ, shtp_eventos, shtp_bad_sn,
             (int)motivo, nombre_reset(motivo));

    int_lat_sum_us = 0;
    int_lat_n = 0;
}

/* ------------------------ Tarea de servicio (INT) ------------------------ */

/*
 * Vacia SHTP mientras el modulo siga pidiendo atencion.
 * H_INTN se libera en cuanto el BNO085 ve CS, asi que tras una lectura puede
 * volver a bajar en ~1 us si le queda algo por entregar: de ahi el bucle.
 */
static void drain_pending_reports(void)
{
    /* Latencia de atencion de H_INTN: del flanco de bajada al momento de empezar
     * a atenderlo. Es la medida que se compara con el limite de ~10 ms del
     * datasheet (1.2.4.1) y la que hay que anotar en el plan de pruebas. */
    uint32_t lat = (uint32_t)esp_timer_get_time() - bno08x_hal_spi_last_edge_us();
    if (lat < 0x7FFFFFFF) {
        if (lat > int_lat_max_us) {
            int_lat_max_us = lat;
        }
        int_lat_sum_us += lat;
        int_lat_n++;
    }

    int guard = 0;
    while (gpio_get_level(IMU_INT_GPIO) == 0 && guard++ < 32) {
        sh2_service();
    }
    /* Un servicio mas: cubre el caso de haber terminado justo en el flanco. Si no
     * hay nada, read() devuelve 0 sin tocar el bus. */
    sh2_service();
}

static void imu_task(void *arg)
{
    (void)arg;

    /* La tarea entrega su handle al hal: desde este momento el ISR de H_INTN la
     * despierta con vTaskNotifyGiveFromISR. */
    bno08x_hal_spi_set_int_task(xTaskGetCurrentTaskHandle());
    ESP_LOGI(TAG, "tarea de servicio lista; esperando avisos de H_INTN (GPIO%d)", (int)IMU_INT_GPIO);

    /* Vaciar lo que pudiera haber llegado entre la configuracion del sensor y el
     * registro del handle: si H_INTN ya esta en bajo, no habra flanco nuevo que
     * esperar. */
    drain_pending_reports();

    int64_t  t_print      = esp_timer_get_time();
    int64_t  t_summary    = t_print;
    uint32_t summary_base = rv_count;

    while (true) {
        /*
         * Espera REAL a la interrupcion. El tope de 1 s no es un sondeo: es una
         * red de seguridad para que, si el modulo deja de avisar, se vea por
         * consola en vez de quedarse el programa callado.
         */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) == 0) {
            ESP_LOGW(TAG, "1 s sin flanco en H_INTN: no llegan informes (sensor parado o "
                          "interrupcion perdida)");
        }

        drain_pending_reports();

        int64_t now = esp_timer_get_time();

        if (have_rv && (now - t_print) >= IMU_PRINT_PERIOD_US) {
            print_quaternion();
            t_print = now;
        }
        if ((now - t_summary) >= IMU_SUMMARY_PERIOD_US) {
            uint32_t window_us = (uint32_t)(now - t_summary);
            print_summary(window_us, rv_count - summary_base);
            t_summary = now;
            summary_base = rv_count;
        }
    }
}

/* --------------------------------- main ---------------------------------- */

extern "C" void app_main(void)
{
    /* DIAGNOSTICO (09/10/2026): espera antes de tocar la IMU. Al arrancar, el
     * USB nativo se vuelve a enumerar y el monitor tarda ~0,5 s en engancharse:
     * en los volcados del 09/10 se perdio todo lo anterior a ~600 ms, que es
     * justo donde el hal cuenta que ve. Con 5 s de espera, el monitor ya esta
     * escuchando cuando empieza el ensayo. No cambia nada de lo que se mide. */
    for (int s = 5; s > 0; s--) {
        ESP_LOGI(TAG, "el ensayo de la IMU empieza en %d s (espera para que el monitor se enganche)", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(TAG, "=== fase 7: BNO085 por SPI (repeticion a %d Hz para la fase 9, tick %d Hz) ===",
             (int)IMU_SPI_CLOCK_HZ, (int)configTICK_RATE_HZ);
    ESP_LOGI(TAG, "cableado: SCK=%d MISO=%d MOSI=%d CS=%d INT=%d RST=%d (rojo y negro son SENAL)",
             (int)IMU_SCK_GPIO, (int)IMU_MISO_GPIO, (int)IMU_MOSI_GPIO,
             (int)IMU_CS_GPIO, (int)IMU_INT_GPIO, (int)IMU_RST_GPIO);

    /* 1) hal SPI: bus + dispositivo + pines. */
    bno08x_hal_spi_config_t cfg = {
        .host      = IMU_SPI_HOST,
        .sck_pin   = IMU_SCK_GPIO,
        .miso_pin  = IMU_MISO_GPIO,
        .mosi_pin  = IMU_MOSI_GPIO,
        .cs_pin    = IMU_CS_GPIO,
        .intn_pin  = IMU_INT_GPIO,
        .rst_pin   = IMU_RST_GPIO,
        .clock_hz  = IMU_SPI_CLOCK_HZ,
    };
    sh2_Hal_t *hal = bno08x_hal_spi_init(&cfg);
    if (hal == nullptr) {
        ESP_LOGE(TAG, "no se ha podido inicializar el bus SPI");
        return;
    }

    /* Reloj real (anadido en la repeticion a 3 MHz). El sh2_Hal_t que devuelve
     * el hal es el PRIMER campo de bno08x_hal_spi_context_t (bno08x_hal_spi.h),
     * y el propio hal hace este mismo molde en hal_open(): asi se llega al
     * dispositivo SPI sin tocar el componente. */
    {
        const bno08x_hal_spi_context_t *ctx = (const bno08x_hal_spi_context_t *)hal;
        if (spi_device_get_actual_freq(ctx->spi, &spi_khz_real) != ESP_OK) {
            spi_khz_real = 0;
        }
        ESP_LOGI(TAG, "reloj SPI pedido %d Hz, real %d kHz (techo del BNO085: %d Hz)",
                 (int)IMU_SPI_CLOCK_HZ, spi_khz_real, (int)BNO08X_SPI_MAX_CLOCK_HZ);
    }

    /* 2) SH-2: hal_open() hace el pulso de reset y espera a que el modulo baje
     * H_INTN; despues se espera el anuncio de reset (200 ms de tope). */
    int rc = sh2_open(hal, sh2_event_cb, nullptr);
    if (rc != SH2_OK) {
        ESP_LOGE(TAG, "sh2_open ha fallado (%d): el modulo no ha dado senales de vida", rc);
        return;
    }
    if (!reset_seen) {
        /* El modulo no ha anunciado su reset. No se sigue: sin enlace no tiene
         * sentido configurar sensores. Causas tipicas, por orden de probabilidad:
         * CS que no llega, MISO/MOSI cambiados, PS0/PS1 sin 3,3 V o el modulo sin
         * alimentacion. */
        ESP_LOGE(TAG, "el modulo no ha anunciado su reset en 200 ms: ENLACE SPI CAIDO.");
        ESP_LOGE(TAG, "  revisar: CS(10 blanco) -> H_CSN, MISO(11 verde) -> H_MISO, "
                      "MOSI(13 azul) -> H_MOSI, SCK(12 amarillo) -> H_SCK, masa comun");
        ESP_LOGE(TAG, "  y PS0 y PS1 a 3,3 V (sin ellos el modulo no arranca en modo SPI)");
        /* DIAGNOSTICO (09/10/2026): que ha visto el transporte, repetido cada
         * 2 s para que salga en el volcado aunque el monitor llegue tarde.
         * Como leerlo (junto con los avisos del hal que salen justo antes):
         * "trama de 32767 B" = cabecera FF FF, MISO leido siempre en alto
         * (cable de MISO abierto o CS que no llega al modulo); "cabecera SHTP
         * inverosimil: 00 00 00 00" = MISO siempre en bajo; tramas ok > 0 sin
         * reset = llegan tramas pero no la del reset (la cabecera de esta
         * linea es la de la ultima trama BUENA); flancos H_INTN = cuantas veces
         * ha pedido atencion el modulo. */
        for (;;) {
            const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();
            ESP_LOGE(TAG, "DIAG | t %.1f s | SPI %d Hz (real %d kHz) | tick %d Hz | flancos H_INTN %" PRIu32
                          " | H_INTN ahora %d | tramas %" PRIu32 " ok / %" PRIu32 " descartadas | ultima trama ok %u B"
                          " cabecera %02X %02X %02X %02X | escrituras %" PRIu32 " (aplazadas %" PRIu32 ", resets %" PRIu32 ")"
                          " | eventos SHTP %" PRIu32 " | reset %d (%s)",
                     (double)(esp_timer_get_time() / 1e6), (int)IMU_SPI_CLOCK_HZ, spi_khz_real,
                     (int)configTICK_RATE_HZ, st->irq_edges, gpio_get_level(IMU_INT_GPIO),
                     st->frames_ok, st->frames_dropped, (unsigned)st->last_len,
                     st->last_hdr[0], st->last_hdr[1], st->last_hdr[2], st->last_hdr[3],
                     st->writes_ok, st->writes_deferred, st->resets_for_write, shtp_eventos,
                     (int)esp_reset_reason(), nombre_reset(esp_reset_reason()));
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    /* 3) Callback de informes y activacion del vector de rotacion a 100 Hz.
     * El ORDEN importa con este hardware: la primera escritura al modulo tiene
     * que abrirse la ventana con un reset por NRST (ver el hal SPI), y cualquier
     * cosa que se le pregunte antes obliga a ese reset despues, borrando la
     * configuracion. Configurando primero, el modulo empieza a entregar informes
     * y H_INTN se activa a 100 Hz: desde ahi las escrituras ya tienen ventana
     * propia y no hace falta resetear nada. */
    sh2_setSensorCallback(on_sensor, nullptr);

    sh2_SensorConfig_t rv_cfg;
    memset(&rv_cfg, 0, sizeof(rv_cfg));
    rv_cfg.reportInterval_us = IMU_RV_PERIOD_US;   /* 10 000 us = 100 Hz */

    rc = sh2_setSensorConfig(SH2_ROTATION_VECTOR, &rv_cfg);
    if (rc != SH2_OK) {
        ESP_LOGE(TAG, "no se ha podido activar el vector de rotacion (%d)", rc);
        return;
    }
    ESP_LOGI(TAG, "vector de rotacion activado a %d Hz (intervalo %d us)",
             (int)IMU_RV_RATE_HZ, (int)IMU_RV_PERIOD_US);

    /* 4) Esperar al primer informe. Lo sirve esta misma tarea, porque la tarea de
     * servicio todavia no existe (dos contextos sirviendo el mismo hub a la vez
     * seria un problema). Si el primer informe no llega, no hay nada que medir y
     * se dice por consola en vez de crear una tarea que no va a imprimir nada. */
    int64_t t_wait = esp_timer_get_time();
    while (!have_rv && (esp_timer_get_time() - t_wait) < IMU_FIRST_REPORT_TIMEOUT_US) {
        sh2_service();
        vTaskDelay(1);
    }
    if (!have_rv) {
        ESP_LOGE(TAG, "no ha llegado ningun informe de rotacion en %d s: el sensor no se ha "
                      "activado (revisar el log del hal por si no hubo ventana de escritura)",
                 (int)(IMU_FIRST_REPORT_TIMEOUT_US / 1000000));
        return;
    }
    ESP_LOGI(TAG, "primer informe de rotacion %lld ms despues de activar el sensor",
             (esp_timer_get_time() - t_wait) / 1000);

    /* 5) Identificacion del sensor hub: dato para el registro del ensayo. Se
     * pregunta AHORA, con el modulo entregando informes, porque asi la escritura
     * ya tiene ventana. (sh2_getProdIds() no lleva tope de tiempo propio: su
     * operacion espera indefinidamente, y por eso no se llama antes.) */
    sh2_ProductIds_t ids;
    rc = sh2_getProdIds(&ids);
    if (rc == SH2_OK) {
        for (unsigned i = 0; i < ids.numEntries; i++) {
            const sh2_ProductId_t *p = &ids.entry[i];
            ESP_LOGI(TAG, "producto %u: SW v%u.%u.%u (parte 0x%08" PRIX32 ", build 0x%08" PRIX32
                          ", causa de reset %u)",
                     i, p->swVersionMajor, p->swVersionMinor, p->swVersionPatch,
                     p->swPartNumber, p->swBuildNumber, p->resetCause);
        }
    } else {
        ESP_LOGW(TAG, "sin respuesta al Product ID (%d): sigo, pero apunta el aviso", rc);
    }

    /* 6) Tarea de servicio, anclada al nucleo 1 (la tarea principal y, mas
     * adelante, el lazo de control se quedan en el 0). Se crea la ultima: desde
     * aqui el unico que sirve el hub es ella. */
    if (xTaskCreatePinnedToCore(imu_task, "imu_task", 4096, nullptr, 10, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea de servicio");
        return;
    }

    ESP_LOGI(TAG, "app_main termina; el ensayo sigue en imu_task");
}

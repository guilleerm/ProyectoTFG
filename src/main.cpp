/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 3 - la ESP32 alimentada SOLO por el buck de 3V3
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 7 (la IMU por SPI), que sigue
 *  recuperable en el repositorio con `git show 7197c14:src/main.cpp`. Se
 *  sustituye a proposito: lo que mide la fase 3 es la alimentacion, y con la
 *  IMU (o con la logica de los drivers) conectada el consumo del riel de 3,3 V
 *  ya no seria el de esta fase.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Es lo mas corto posible a proposito: no inicializa radios, ni buses, ni un
 *  solo GPIO. Durante esta fase el unico consumidor del riel de 3,3 V tiene que
 *  ser el propio ESP32; cualquier periferico encendido falsearia la medida de
 *  tension y de corriente.
 *
 *  1) Al arrancar imprime el motivo del ultimo reset (`esp_reset_reason()`) con
 *     su numero y su nombre. Ese numero es un testigo que deja el hardware: si
 *     el riel se cae, el detector de brownout reinicia el chip y lo deja
 *     escrito (codigo 9).
 *  2) Lanza una tarea que cada 5 s imprime un latido: el tiempo que lleva
 *     encendido (uptime), la memoria libre y el minimo historico de memoria
 *     libre. El minimo se pide porque un consumo creciente de RAM tambien
 *     reiniciaria la placa, y aqui se veria bajar antes.
 *  3) Cuando el uptime pasa de 600 s imprime UNA sola vez la linea del
 *     criterio: a partir de ahi, si el bloque de arranque no se ha repetido y
 *     el uptime no ha vuelto a cero, el ensayo ha pasado los 10 minutos.
 *
 *  COMO SE LEE EL RESULTADO (lo que hay que poder demostrar en la fase 3)
 *  ---------------------------------------------------------------------------
 *  - "La consola imprime": las lineas de latido, con el uptime creciendo.
 *  - "Sin reinicios ciclicos": el bloque de arranque NO se repite y el uptime
 *    pasa de 600 s sin volver a cero.
 *  - "3,30 V +/- 0,05 V": NO lo mide este programa. Se mide con el multimetro
 *    EN EL PIN 3V3 DEL ESP32 (no en la salida del buck) y con el codigo
 *    corriendo.
 *  - "Corriente del riel 3V3": tampoco la mide el programa. Multimetro en serie
 *    con el riel, anotando que hay conectado en ese momento (en esta fase: solo
 *    el ESP32).
 *
 *  COMO SE USA (resumen; el procedimiento completo esta en el plan de pruebas)
 *  ---------------------------------------------------------------------------
 *  1) Monitor ABIERTO y escuchando ANTES de dar tension: si la placa arranca
 *     antes de abrir el monitor, el bloque de arranque se pierde y con el el
 *     motivo de reset (a partir de ahi solo se ven latidos).
 *  2) Alimentar desde el buck (bateria puesta) y anotar esa primera linea.
 *  3) Dejar correr 10 minutos sin tocar nada: ni el boton de reset, ni
 *     reenchufar el USB.
 *
 *  NOTA SOBRE EL "MOTIVO DE RESET = 0" DEL CRITERIO
 *  ---------------------------------------------------------------------------
 *  En ESP-IDF el 0 es `ESP_RST_UNKNOWN`, o sea "no se ha podido determinar", NO
 *  "arranque limpio": una puesta en tension normal desde el buck sale como 1
 *  (`ESP_RST_POWERON`). La tabla de abajo es el enumerado `esp_reset_reason_t`
 *  tal cual (components/esp_system/include/esp_system.h del ESP-IDF que compila
 *  el proyecto), no de memoria. Por eso el programa imprime numero Y nombre, y
 *  la prueba de "sin reinicios ciclicos" que se sostiene sobre la consola es un
 *  solo bloque de arranque con uptime > 600 s. El texto del criterio no se
 *  toca: lo que haya que retocar lo decide quien dirige.
 *
 *  QUE MENSAJES DE AVERIA MIRAR (y que significa cada uno)
 *  ---------------------------------------------------------------------------
 *    `I BOD: Brownout detector was triggered` - lo imprime el manejador de
 *                   interrupcion del detector DE ESP-IDF (no este programa,
 *                   components/esp_hw_support/power_supply/brownout.c) en el
 *                   mismo instante en que la tension cae por debajo del umbral,
 *                   y acto seguido reinicia el chip.
 *                   OJO CON ESTE AVISO: sale TAMBIEN al apagar la placa a
 *                   proposito. La tension no cae a cero de golpe (los 2 x 10 uF
 *                   del riel 3V3 y los condensadores del propio modulo buck la
 *                   sostienen unos milisegundos), asi que al cortar la
 *                   alimentacion el chip atraviesa el umbral mientras todavia
 *                   corre e imprime el aviso. Un BOD en el instante de apagar
 *                   NO es un fallo del riel: es el apagado.
 *                   Para distinguirlos: el BOD que importa aparece con el ensayo
 *                   EN MARCHA y la bateria puesta, y va seguido de un arranque
 *                   nuevo (el bloque de arranque se repite, el latido vuelve a 1
 *                   y el motivo del reset pasa a 9). Si el volcado se acaba ahi y
 *                   despues no hay bloque de arranque, lo que ha pasado es que se
 *                   ha quitado la alimentacion.
 *    9  BROWNOUT  - la alimentacion ha bajado por debajo del umbral del detector
 *                   (nivel 7 = 2,80 V +/- 0,05 V, tabla del detector en la
 *                   documentacion de ESP-IDF). Es EL fallo que busca esta fase:
 *                   el buck no aguanta la carga. No se sigue con la fase 4.
 *    4  PANIC     - excepcion del programa; no es un problema de alimentacion.
 *    5  INT_WDT / 6 TASK_WDT / 7 WDT - ha reiniciado un vigilante.
 *   14  PWR_GLITCH, 15 CPU_LOCKUP - indicios de riel inestable o de reloj.
 *    1  POWERON   - lo esperado al dar la bateria con el cable ya enchufado.
 *    2  EXT       - alguien ha pulsado el boton de reset (o el cable ha tirado
 *                   de EN): el ensayo se empieza de nuevo.
 *   11  USB / 12 JTAG - el reinicio lo ha pedido el puerto de depuracion (es lo
 *                   que ocurre justo despues de flashear).
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_chip_info.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fase3";

/* Ritmo del latido y uptime a partir del cual el criterio de los 10 minutos
 * queda demostrado en la consola. */
#define HB_PERIOD_MS       5000
#define HB_PERIOD_S        (HB_PERIOD_MS / 1000)
#define CRITERIO_UPTIME_S  600

/* Pila de la tarea del latido: solo formatea una linea de texto. */
#define HB_TASK_STACK      3072

/*
 * Nombre del motivo del ultimo reset. Los numeros son el enumerado
 * esp_reset_reason_t de ESP-IDF (`ESP_RST_UNKNOWN = 0` ... `ESP_RST_CPU_LOCKUP
 * = 15`). El `default` esta porque ese enumerado ha ido creciendo entre
 * versiones y no se quiere imprimir un nombre inventado si aparece un valor
 * nuevo.
 */
static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:   return "UNKNOWN (0: no se ha podido determinar)";
    case ESP_RST_POWERON:   return "POWERON (1: puesta en tension)";
    case ESP_RST_EXT:       return "EXT (2: pin externo / boton de reset)";
    case ESP_RST_SW:        return "SW (3: esp_restart)";
    case ESP_RST_PANIC:     return "PANIC (4: excepcion del programa)";
    case ESP_RST_INT_WDT:   return "INT_WDT (5: vigilante de interrupciones)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (6: vigilante de tareas)";
    case ESP_RST_WDT:       return "WDT (7: otro vigilante)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP (8: salida de sueno profundo)";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (9: la tension ha caido por debajo del umbral)";
    case ESP_RST_SDIO:      return "SDIO (10: reinicio por SDIO)";
    case ESP_RST_USB:       return "USB (11: lo ha pedido el puerto USB)";
    case ESP_RST_JTAG:      return "JTAG (12: lo ha pedido el depurador)";
    case ESP_RST_EFUSE:     return "EFUSE (13: error de efuse)";
    case ESP_RST_PWR_GLITCH:return "PWR_GLITCH (14: microcorte en la alimentacion)";
    case ESP_RST_CPU_LOCKUP:return "CPU_LOCKUP (15: el nucleo se ha quedado colgado)";
    default:                return "desconocido (fuera de la tabla de esta version de ESP-IDF)";
    }
}

/*
 * Nombre CORTO del motivo del reset, para la linea del latido. La tabla larga de
 * arriba se usa en el bloque de arranque; aqui solo el nombre, para que una linea
 * del volcado se lea sin tener que buscar el numero en una tabla.
 */
static const char *reset_reason_short(esp_reset_reason_t r)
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
 * Latido. Cada 5 s una linea con:
 *   - uptime: segundos desde el arranque. Es el contador que demuestra que la
 *     placa NO se ha reiniciado (un reinicio lo devuelve a cero).
 *   - heap libre / heap libre minimo: memoria disponible y el minimo historico.
 *     El minimo no sube nunca; si bajase en picado, el programa estaria
 *     reservando memoria y ese seria el motivo real de un reinicio, no el riel.
 *   - reset: el motivo del ultimo reset, repetido en TODAS las lineas a
 *     proposito. El monitor casi nunca esta enganchado cuando el chip arranca,
 *     asi que el bloque de arranque se pierde; con este campo el motivo del
 *     reset queda en cualquier linea del volcado. esp_reset_reason() devuelve el
 *     valor que se fijo al arrancar, no cambia mientras el ensayo corre
 *     (components/esp_system/port/soc/esp32s3/reset_reason.c).
 */
static void hb_task(void *arg)
{
    (void)arg;
    uint32_t latido = 0;
    bool avisado_10min = false;
    const esp_reset_reason_t motivo = esp_reset_reason();

    for (;;) {
        const int64_t uptime_s = esp_timer_get_time() / 1000000;

        latido++;
        ESP_LOGI(TAG, "latido %" PRIu32 " | uptime %" PRId64 " s | heap libre %" PRIu32
                      " B | heap libre minimo %" PRIu32 " B | reset %d (%s)",
                 latido, uptime_s,
                 (uint32_t)esp_get_free_heap_size(),
                 (uint32_t)esp_get_minimum_free_heap_size(),
                 (int)motivo, reset_reason_short(motivo));

        /* Aviso unico: la linea del criterio. Si el uptime nunca vuelve a cero,
         * el ensayo ha pasado los 10 minutos. */
        if (!avisado_10min && uptime_s >= CRITERIO_UPTIME_S) {
            avisado_10min = true;
            ESP_LOGI(TAG, "CRITERIO 10 MIN: uptime %" PRId64 " s y el bloque de arranque no se ha "
                          "repetido -> sin reinicios ciclicos", uptime_s);
            ESP_LOGI(TAG, "  (anotar ya la tension en el pin 3V3 y la corriente del riel: la medida "
                          "se toma con el ensayo corriendo)");
        }

        vTaskDelay(pdMS_TO_TICKS(HB_PERIOD_MS));
    }
}

extern "C" void app_main(void)
{
    /* Identificacion minima del banco de pruebas: version de ESP-IDF y chip. Las
     * dos cosas van al registro del ensayo (la version de ESP-IDF la pide el
     * plan de pruebas en cada fase). */
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 3: ESP32 alimentada SOLO por el buck de 3V3 ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)",
             esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100),
             (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, reset_reason_name(motivo));
    ESP_LOGI(TAG, "desde aqui, una linea cada %d s; el bloque de arranque solo se repite si el "
                  "ESP32 se reinicia", HB_PERIOD_S);

    /* El unico motivo de reset que este ensayo puede achacar a la alimentacion:
     * lo dice el propio chip, asi que no hay ambiguedad. Se avisa y se para:
     * seguir midiendo encima de un riel que se cae no aporta nada. */
    if (motivo == ESP_RST_BROWNOUT) {
        ESP_LOGE(TAG, "BROWNOUT: el riel ha caido por debajo del umbral del detector (nivel 7 = "
                      "2,80 V +/- 0,05 V en la documentacion de ESP-IDF). NO se sigue con la "
                      "fase 4: revisar el buck y la masa comun.");
        return;
    }

    /* De aqui en adelante el programa solo imprime: ni un periferico encendido,
     * para que la corriente que se mida sea la del ESP32 y nada mas. */
    if (xTaskCreate(hb_task, "hb", HB_TASK_STACK, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea del latido: sin ella no hay ensayo");
        return;
    }

    ESP_LOGI(TAG, "app_main termina; el ensayo sigue en la tarea 'hb'");
}

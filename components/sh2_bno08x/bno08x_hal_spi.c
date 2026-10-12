/*
 * bno08x_hal_spi.c - hal SPI del BNO085 (componente sh2_bno08x)
 * ---------------------------------------------------------------------------
 * QUE TIENE QUE CUMPLIR ESTE FICHERO
 * ---------------------------------------------------------------------------
 * 1) El contrato de shtp.c: read() devuelve LA TRAMA COMPLETA, con la cabecera
 *    SHTP de 4 bytes incluida, y como longitud el total (cabecera + carga).
 *    shtp.c lo hace asi (rxAssemble(), lineas 196-199 y 279):
 *        payloadLen = (in[0] + (in[1] << 8)) & (~0x8000);
 *        chan = in[2]; seq = in[3];
 *        memcpy(payload, in + SHTP_HDR_LEN, len - SHTP_HDR_LEN);
 *    Es decir: si aqui se devolviera solo la carga, shtp.c la interpretaria
 *    como cabecera y todo se desincronizaria.
 *
 * 2) El patron de lectura que autoriza el datasheet (1.3.1): "a host could read
 *    the first 4 bytes to determine the number of clocks to generate and then
 *    repeat the read with the required number of clocks". Por eso se hacen DOS
 *    transacciones SPI: la primera de 4 bytes para conocer la longitud y la
 *    segunda con la longitud total. La segunda vuelve a entregar la cabecera
 *    delante de la carga, que es justo lo que quiere shtp.c.
 *
 * 3) La forma de onda: SPI modo 3 (CPOL=1, CPHA=1, el reloj reposa en alto y el
 *    dato se captura en el flanco de subida), MSB primero, cualquier numero de
 *    bytes por asercion de CS (datasheet 1.2.4.2).
 *
 * TRAMPAS DEL DATASHEET QUE ESTE CODIGO YA TIENE EN CUENTA
 * ---------------------------------------------------------------------------
 * - H_INTN se desactiva EN CUANTO EL MODULO VE CS (tcsid <= 800 ns, figura
 *   6-12). Consecuencia practica: entre la lectura de la cabecera y la lectura
 *   de la trama completa NO se puede volver a comprobar el pin, porque ya estara
 *   en alto. Aqui no se comprueba.
 * - H_INTN es activo a nivel bajo y hay que atenderlo en ~10 ms o el
 *   BNO085/086 aborta la operacion y la repite (datasheet 1.2.4.1). Aqui el pin
 *   no se sondea a ciegas: genera una interrupcion de flanco de bajada.
 * - PS0 va atado a 3,3 V en esta placa, asi que la funcion de "wake" del
 *   datasheet no se puede usar: si el modulo se durmiera, la recuperacion es un
 *   reset por NRST (lo hace hal_open). Es una limitacion de diseno, no un fallo.
 * - El silkscreen del modulo usa los nombres de I2C: el pin que alli se llama
 *   SDA es H_MISO y el que se llama SA0/ADO es H_MOSI.
 */
#include "bno08x_hal_spi.h"

#include <inttypes.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BNO085_SPI";

/* Cabecera SHTP: longitud LSB, longitud MSB (bit 15 = continuacion), canal, seq.
 * La longitud INCLUYE estos 4 bytes. */
#define SHTP_HDR_LEN (4)

/* Traza de depuracion del transporte: imprime las primeras tramas leidas y las
 * escrituras, con sus longitudes. Poner a 1 para depurar el enlace; a 0 en uso
 * normal (el ensayo imprime por su cuenta lo que interesa). */
#define BNO08X_SPI_DEBUG (0)

/* Tope sin ventana de escritura (H_INTN alto) antes de pulsar NRST para abrirla. */
#define BNO08X_SPI_NO_WINDOW_MS (200)

/*
 * Cargos del arranque que hay que haber entregado antes de escribirle al modulo.
 * Medido en el banco: tras un reset el modulo manda su advertisement (canal 0),
 * su respuesta de inicializacion (canal 2) y su "reset complete" (canal 1), y solo
 * a partir de ahi acepta ordenes del host. Escribir antes se pierde sin aviso:
 *   - con el advertisement pendiente (110 ms tras el reset) -> ignorada
 *   - con el "reset complete" pendiente (180 ms tras el reset) -> aceptada
 */
#define BNO08X_SPI_BOOT_MIN_CARGOS (2)

/* Red de seguridad: pasados estos ms desde el reset se escribe aunque no se hayan
 * contado los cargos (para no quedarse esperando si un dia el arranque cambia). */
#define BNO08X_SPI_BOOT_WAIT_MS (500)

/* Sondeo corto de la ventana de escritura: 60 x 50 us = 3 ms como maximo. */
#define BNO08X_SPI_WINDOW_POLL_US    (50)
#define BNO08X_SPI_WINDOW_POLL_ITERS (60)

static bno08x_hal_spi_context_t   hal_ctx;
static bno08x_hal_spi_stats_t     stats;

/*
 * Bytes que se envian por MOSI en las LECTURAS. El BNO085 no interpreta MOSI
 * mientras se lee (la lectura empieza con CS y acaba con CS), asi que se manda
 * cero. OJO: no puede ser "const" (iria a flash y el DMA del SPI necesita RAM
 * interna).
 */
static uint8_t dummy_tx[SH2_HAL_MAX_TRANSFER_IN];

/* Sumidero para tramas que hay que vaciar sin guardarlas (aparte del anterior,
 * que tiene que seguir siendo todo ceros para MOSI). */
static uint8_t dummy_rx[SH2_HAL_MAX_TRANSFER_IN];

/*
 * Buffers de la escritura. En SPI, SHTP es full-duplex: el cargo del host viaja
 * por MOSI *a la vez* que el del modulo por MISO, y la transferencia tiene que
 * cubrir el mas largo de los dos (si el del modulo es mas largo, el del host se
 * rellena con ceros: SHTP 2.3.1). write_tx lleva el cargo del host y ceros de
 * relleno; dummy_rx recoge lo que el modulo mande de paso.
 */
static uint8_t write_tx[SH2_HAL_MAX_TRANSFER_IN];

/* Cargo que el modulo entrego durante una escritura: no se tira, se guarda para
 * entregarlo en la siguiente llamada a read(). */
static uint8_t  pending_buf[SH2_HAL_MAX_TRANSFER_IN];
static uint16_t pending_len = 0;
static uint32_t pending_t_us = 0;

/* Momento en que se comprobo por ultima vez que no habia ventana de escritura. */
static int64_t t_no_window_us = 0;

/* Cargos entregados desde el ultimo reset por NRST (ver BNO08X_SPI_BOOT_MIN_CARGOS). */
static uint32_t boot_cargos = 0;
static int64_t  t_last_rst_us = 0;

static volatile uint32_t last_edge_us = 0;   /* instante del ultimo flanco     */
static volatile bool     edge_pending = false;/* hay flanco sin usar como marca */
static volatile uint32_t edge_count = 0;
static volatile TaskHandle_t int_task = NULL; /* tarea a despertar (puede ser 0) */
                                              /* volatile: la escribe una tarea y
                                               * la lee el ISR */

/* ------------------------------------------------------------------------- */
/* ISR de H_INTN                                                             */
/* ------------------------------------------------------------------------- */
static void IRAM_ATTR bno08x_spi_int_isr(void *arg)
{
    (void)arg;

    /* El unico trabajo del ISR es apuntar CUANDO ha pedido atencion el modulo y
     * despertar a la tarea de servicio. Nada de SPI aqui dentro: las
     * transacciones se hacen en contexto de tarea (el driver de SPI puede
     * bloquear y no es reentrante con SH-2). */
    last_edge_us = (uint32_t)esp_timer_get_time();
    edge_pending = true;
    edge_count++;

    TaskHandle_t task = int_task;   /* copia local: puede cambiar en otro contexto */
    if (task != NULL) {
        BaseType_t higher_prio_woken = pdFALSE;
        vTaskNotifyGiveFromISR(task, &higher_prio_woken);
        if (higher_prio_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Transacciones SPI                                                         */
/* ------------------------------------------------------------------------- */

/*
 * Lee n bytes del modulo (MISO) mandando ceros por MOSI.
 * keep_active = true deja CS BAJO al terminar, para continuar la misma asercion
 * de CS (exige haber cogido el bus con spi_device_acquire_bus()).
 */
static esp_err_t spi_read(bno08x_hal_spi_context_t *ctx, uint8_t *dst, size_t n, bool keep_active)
{
    if (n == 0 || n > sizeof(dummy_tx)) {
        return ESP_ERR_INVALID_SIZE;
    }

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length    = n * 8;      /* el driver cuenta en BITS */
    t.tx_buffer = dummy_tx;   /* ceros: el modulo ignora MOSI durante una lectura */
    t.rx_buffer = dst;
    if (keep_active) {
        t.flags = SPI_TRANS_CS_KEEP_ACTIVE;
    }

    return spi_device_polling_transmit(ctx->spi, &t);
}

/*
 * Transferencia duplex: n bytes por MOSI (tx) y n por MISO (rx) en la misma
 * asercion de CS. Es lo que usa la escritura, porque SHTP sobre SPI es
 * full-duplex: el cargo del host y el del modulo viajan a la vez (SHTP 3.3).
 */
static esp_err_t spi_duplex(bno08x_hal_spi_context_t *ctx, const uint8_t *tx,
                            uint8_t *rx, size_t n)
{
    if (n == 0 || n > SH2_HAL_MAX_TRANSFER_IN) {
        return ESP_ERR_INVALID_SIZE;
    }

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length    = n * 8;
    t.rxlength  = n * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    return spi_device_polling_transmit(ctx->spi, &t);
}

/*
 * Cierra una asercion de CS que se haya quedado abierta (cualquier transaccion
 * sin la bandera CS_KEEP_ACTIVE vuelve a subir CS). Los caminos de error lo
 * usan para no dejar la linea baja: con CS bajo el modulo no vuelve a hablar.
 */
static void cs_close(bno08x_hal_spi_context_t *ctx)
{
    uint8_t trash;
    (void)spi_read(ctx, &trash, 1, false);
}

/* ------------------------------------------------------------------------- */
/* Las cinco funciones del contrato sh2_hal.h                                */
/* ------------------------------------------------------------------------- */

static int hal_open(sh2_Hal_t *self)
{
    bno08x_hal_spi_context_t *ctx = (bno08x_hal_spi_context_t *)self;

    /* H_INTN: entrada con pull-up (el modulo solo lo baja) e interrupcion por
     * flanco de bajada. El pull-up interno es un extra: el modulo lo empuja. */
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << ctx->intn_pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&int_cfg);

    /* NRST: salida. La placa lleva pull-up de 10k, asi que en reposo el modulo
     * esta fuera de reset aunque el GPIO quede en alta impedancia. */
    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << ctx->rst_pin),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&rst_cfg);

    /* Servicio de interrupciones de GPIO. Si otro componente ya lo instalo
     * (ESP_ERR_INVALID_STATE) no es un error: se sigue. */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service fallo: %s", esp_err_to_name(err));
        return -1;
    }
    err = gpio_isr_handler_add(ctx->intn_pin, bno08x_spi_int_isr, ctx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add(GPIO%d) fallo: %s",
                 (int)ctx->intn_pin, esp_err_to_name(err));
        return -1;
    }

    /* Pulso de reset: 10 ms en bajo (el datasheet pide 10 ns; sobra margen) y
     * despues se suelta. */
    gpio_set_level(ctx->rst_pin, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(ctx->rst_pin, 1);

    /* Espera a que el modulo pida atencion (H_INTN en bajo). El datasheet
     * (6.5.3) dice que se puede empezar a hablar con el "after it has asserted
     * H_INTN", asi que no se espera un tiempo a ciegas: se mide. Si el pin no
     * baja en 1 s, el modulo no esta (PS0/PS1 mal, sin alimentacion o cableado)
     * y se devuelve error para que se vea por consola en vez de colgarse. */
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(ctx->intn_pin) != 0) {
        if ((esp_timer_get_time() - t0) > 1000000) {   /* 1 s */
            ESP_LOGE(TAG, "H_INTN sigue alto 1 s despues del reset: revisar PS0/PS1 a 3V3, "
                          "VCC/GND y los seis cables (CS, SCK, MISO, MOSI)");
            return -1;
        }
        /* Se espera de tick en tick: la medida tiene la granularidad de un
         * tick (1 ms con CONFIG_FREERTOS_HZ=1000; eran 10 ms con 100 Hz hasta
         * el commit f2fc35f), de sobra para un dato de banco. */
        vTaskDelay(1);
    }
    ESP_LOGI(TAG, "reset OK: el modulo pide atencion %.0f ms despues de liberar RST (tick=%u ms)",
             (esp_timer_get_time() - t0) / 1000.0, (unsigned)portTICK_PERIOD_MS);

    return 0;   /* SH2_OK */
}

static void hal_close(sh2_Hal_t *self)
{
    bno08x_hal_spi_context_t *ctx = (bno08x_hal_spi_context_t *)self;

    /* Dejar el modulo en reset es el estado seguro: CS y NRST quedan en alto por
     * los pull-up de 10k de la placa y el modulo no maneja el bus. */
    gpio_set_level(ctx->rst_pin, 0);
}

static int hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    bno08x_hal_spi_context_t *ctx = (bno08x_hal_spi_context_t *)self;

    /* Si una escritura se trajo de paso un cargo del modulo (en la transferencia
     * duplex), se entrega ahora: es un cargo mas de la cola, no se ha perdido. */
    if (pending_len > 0) {
        if (pending_len > len) {
            pending_len = 0;
            stats.frames_dropped++;
            return 0;
        }
        memcpy(pBuffer, pending_buf, pending_len);
        *t_us = pending_t_us;
        uint16_t n = pending_len;
        pending_len = 0;
        boot_cargos++;
        stats.frames_ok++;
        stats.last_len = n;
        memcpy(stats.last_hdr, pBuffer, SHTP_HDR_LEN);
        return (int)n;
    }

    /* H_INTN en alto = no hay nada que leer. Esta es la puerta que evita
     * cualquier transaccion SPI inutil. */
    if (gpio_get_level(ctx->intn_pin) != 0) {
        return 0;
    }

    /* Marca de tiempo del aviso: el contrato pide "the time the interrupt was
     * detected". Se usa la del ultimo flanco que apunto el ISR; si no habia ISR
     * (arranque), la del momento actual. */
    if (edge_pending) {
        *t_us = last_edge_us;
        edge_pending = false;
    } else {
        *t_us = (uint32_t)esp_timer_get_time();
    }

    /* --------------------------------------------------------------------
     * Lectura de la trama: ENTERA dentro de una sola asercion de CS.
     *
     * El BNO085 no acepta que se le parta la trama en dos aserciones de CS. Con
     * el patron de dos CS (leer la cabecera, soltar CS, volver a leer) la
     * segunda lectura devolvia ceros, medido en el banco: cabecera 14 01 00 00
     * (= 276 B, canal 0, seq 0: el advertisement de SHTP) y despues 00 00 00 00.
     *
     * Solucion: coger el bus y mantener CS BAJO entre las dos transacciones
     * (SPI_TRANS_CS_KEEP_ACTIVE). Para el modulo es una unica lectura y, como la
     * segunda transaccion lee justo lo que sigue a la cabecera, la trama queda
     * montada tal y como la pide shtp.c: los 4 bytes de cabecera delante y la
     * carga detras, con la longitud total.
     * ------------------------------------------------------------------ */
    if (spi_device_acquire_bus(ctx->spi, portMAX_DELAY) != ESP_OK) {
        stats.frames_dropped++;
        return 0;
    }

    /* Transaccion 1: cabecera SHTP (4 bytes). CS se queda bajo. */
    uint8_t hdr[SHTP_HDR_LEN];
    esp_err_t err = spi_read(ctx, hdr, SHTP_HDR_LEN, true);
    if (err != ESP_OK) {
        cs_close(ctx);
        spi_device_release_bus(ctx->spi);
        stats.frames_dropped++;
        if (stats.frames_dropped <= 5) {
            ESP_LOGE(TAG, "fallo leyendo la cabecera SHTP: %s", esp_err_to_name(err));
        }
        return 0;
    }

    uint16_t packet_len = (uint16_t)((hdr[0] | ((uint16_t)hdr[1] << 8)) & 0x7FFF);

    if (packet_len < SHTP_HDR_LEN + 1) {
        /* Longitud imposible, o trama sin carga util (no aporta nada).
         * OJO con poner aqui un minimo mas alto: el mensaje "reset complete" del
         * canal ejecutable son 5 bytes (cabecera + 1 byte de carga) y es
         * imprescindible para arrancar SH-2. Filtrado por error en el banco:
         * "05 00 01 00" (canal 1) acababa descartado y el enlace parecia caido.
         * Si se repite el aviso, el primer sospechoso es MISO/MOSI cambiados o
         * CS que no llega. */
        cs_close(ctx);
        spi_device_release_bus(ctx->spi);
        stats.frames_dropped++;
        if (stats.frames_dropped <= 5) {
            ESP_LOGE(TAG, "cabecera SHTP inverosimil: %02X %02X %02X %02X (%u B) "
                          "- revisar MISO/MOSI/CS y la masa",
                     hdr[0], hdr[1], hdr[2], hdr[3], packet_len);
        }
        return 0;
    }

    if (packet_len > len) {
        /* No cabe en el buffer de SH-2 (SH2_HAL_MAX_TRANSFER_IN = 1024 B). Hay
         * que vaciarla igualmente, en trozos y sin soltar CS, o el modulo no
         * vuelve a bajar H_INTN y el programa se queda sin recibir nada. */
        ESP_LOGW(TAG, "trama de %u B mayor que el buffer de %u B: se descarta",
                 packet_len, len);
        uint16_t rest = packet_len - SHTP_HDR_LEN;
        while (rest > 0) {
            size_t chunk = (rest > sizeof(dummy_rx)) ? sizeof(dummy_rx) : rest;
            if (spi_read(ctx, dummy_rx, chunk, rest > chunk) != ESP_OK) {
                cs_close(ctx);
                break;
            }
            rest -= (uint16_t)chunk;
        }
        spi_device_release_bus(ctx->spi);
        stats.frames_dropped++;
        return 0;
    }

    /* Transaccion 2: la carga. Esta si vuelve a subir CS al terminar. */
    err = spi_read(ctx, pBuffer + SHTP_HDR_LEN, packet_len - SHTP_HDR_LEN, false);
    spi_device_release_bus(ctx->spi);
    if (err != ESP_OK) {
        cs_close(ctx);
        stats.frames_dropped++;
        /* Aqui NO se puede drenar el resto de la trama: la transaccion ha
         * terminado con CS alto (spi_read con keep_cs=false), asi que el resto
         * ya no se puede leer dentro de la misma trama. Reabrir CS para
         * "drenarlo" devolveria ceros, que es justo lo medido con el patron de
         * dos CS (cabecera 14 01 00 00 y despues 00 00 00 00). El modulo se
         * recupera solo con la trama siguiente; lo que faltaba era enterarse
         * del fallo, porque el contador subia sin decir por que. */
        if (stats.frames_dropped <= 5) {
            ESP_LOGE(TAG, "fallo leyendo la carga de la trama (%u B): %s",
                     (unsigned)(packet_len - SHTP_HDR_LEN), esp_err_to_name(err));
        }
        return 0;
    }

    /* La cabecera de la trama es la de la primera transaccion. */
    memcpy(pBuffer, hdr, SHTP_HDR_LEN);

    stats.frames_ok++;
    stats.last_len = packet_len;
    memcpy(stats.last_hdr, hdr, SHTP_HDR_LEN);
    boot_cargos++;

#if BNO08X_SPI_DEBUG
    static uint32_t dbg_n = 0;
    if (dbg_n < 12) {
        ESP_LOGI(TAG, "DBG trama %" PRIu32 ": %u B, canal %u, seq %u | carga: "
                      "%02X %02X %02X %02X %02X %02X %02X %02X",
                 dbg_n, packet_len, hdr[2], hdr[3],
                 pBuffer[4], pBuffer[5], pBuffer[6], pBuffer[7],
                 pBuffer[8], pBuffer[9], pBuffer[10], pBuffer[11]);
        dbg_n++;
    }
#endif

    return (int)packet_len;   /* cabecera + carga */
}

static int hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    bno08x_hal_spi_context_t *ctx = (bno08x_hal_spi_context_t *)self;

    if (len == 0 || len > sizeof(write_tx)) {
        return -1;
    }

    /* ---------------------------------------------------------------- *
     * VENTANA DE ESCRITURA (handshake de SHTP 3.1)
     *
     * El modulo solo escucha MOSI mientras H_INTN esta activo: HINT activo
     * significa "listo para una transferencia duplex". Con PS0/WAKE atado a
     * 3,3 V en esta placa no se le puede pedir la ventana (datasheet 1.2.4.3:
     * pulsando WAKE el modulo activa H_INTN y "the host can initiate SPI
     * accesses"), pero el modulo la abre solo cuando tiene un cargo que
     * entregar (tras un reset, su anuncio de arranque).
     *
     * Por eso, sin ventana NO se escribe a lo bruto: se devuelve 0 y shtp.c
     * (txProcess) vuelve a intentarlo sirviendo el hub entre intentos. Si la
     * ventana no aparece en BNO08X_SPI_NO_WINDOW_MS, se pulsa NRST para que la
     * abra: es lo mismo que hacen las librerias de referencia (SparkFun y
     * Adafruit) dentro de su wait_for_int.
     * ---------------------------------------------------------------- */
    /* HINTN en alto: el modulo no pide atencion (no hay ventana). La ventana se
     * abre en microsegundos, asi que se sondea en corto y sin dormir: si se
     * devolviera 0 al instante, shtp.c serviria el hub entre intentos y se
     * comeria la ventana antes de que volvieramos a mirar el pin (medido: el
     * bucle de escritura nunca llegaba a ver H_INTN bajo).
     *
     * Si lleva demasiado sin aparecer, se pulsa NRST: con PS0/WAKE atado a 3,3 V
     * es la unica forma de que el modulo la abra (ver la cabecera de esta
     * funcion). */
    if (gpio_get_level(ctx->intn_pin) != 0) {
        int64_t now = esp_timer_get_time();

        if (t_no_window_us == 0) {
            t_no_window_us = now;
        } else if ((now - t_no_window_us) > (BNO08X_SPI_NO_WINDOW_MS * 1000)) {
            ESP_LOGW(TAG, "sin ventana de escritura (H_INTN alto): pulso NRST para abrirla");
            gpio_set_level(ctx->rst_pin, 0);
            vTaskDelay(pdMS_TO_TICKS(10));
            gpio_set_level(ctx->rst_pin, 1);
            /* La marca se toma DESPUES de liberar RST, que es cuando el modulo
             * empieza a arrancar. Tomandola antes del pulso, el plazo de
             * arranque de BNO08X_SPI_BOOT_WAIT_MS empezaba 10 ms antes de
             * tiempo (quedaba en 490 ms efectivos). */
            now             = esp_timer_get_time();
            t_no_window_us  = now;
            t_last_rst_us   = now;
            boot_cargos     = 0;
            stats.resets_for_write++;
        }

        for (int i = 0; i < BNO08X_SPI_WINDOW_POLL_ITERS && gpio_get_level(ctx->intn_pin) != 0; i++) {
            esp_rom_delay_us(BNO08X_SPI_WINDOW_POLL_US);
        }

        if (gpio_get_level(ctx->intn_pin) != 0) {
            stats.writes_deferred++;
            return 0;   /* que shtp.c sirva el hub y vuelva a intentarlo */
        }
    }
    t_no_window_us = 0;

    /* Hay ventana, pero tras un reset el modulo todavia tiene que entregar su
     * arranque antes de aceptar ordenes (ver BNO08X_SPI_BOOT_MIN_CARGOS). Se
     * devuelve 0 para que shtp.c lea el cargo pendiente y vuelva a intentarlo. */
    if (boot_cargos < BNO08X_SPI_BOOT_MIN_CARGOS &&
        ((esp_timer_get_time() - t_last_rst_us) < (BNO08X_SPI_BOOT_WAIT_MS * 1000))) {
        stats.writes_deferred++;
        return 0;
    }

    if (spi_device_acquire_bus(ctx->spi, portMAX_DELAY) != ESP_OK) {
        return -1;
    }

    /*
     * Transferencia duplex unica. Dos reglas de SHTP 2.3.1/3.3 mandan aqui:
     *
     *  - El cargo del host tiene que empezar en el PRIMER byte del flujo MOSI:
     *    si delante van ceros, el modulo lee una "cabecera nula" (length = 0) y
     *    descarta el resto de la transferencia ("bytes beyond the cargo length are
     *    ignored"). Medido en el banco: espie la cabecera antes de escribir y el
     *    modulo se trago el Set Feature sin decir nada.
     *  - La transferencia tiene que cubrir el cargo MAS LARGO de los dos. Si el
     *    del modulo es mas largo (tras un reset, su advertisement de ~259 B), el
     *    del host se rellena con ceros ("a write cargo must be padded if the host
     *    is simultaneously reading a cargo that is longer than the write cargo").
     *    Sin relleno, el modulo descarta la escritura (medido tambien).
     *
     * Como el cargo del modulo puede medir hasta SH2_HAL_MAX_TRANSFER_IN, se
     * rellena hasta ahi y se recoge lo que venga: nunca hace falta saber su
     * longitud de antemano. A 1 MHz son 8 ms de transaccion por orden enviada, y
     * en todo el ensayo solo se manda una o dos.
     */
    size_t xfer = sizeof(write_tx);
    if (len > xfer) {
        xfer = len;
    }
    memset(write_tx, 0, xfer);        /* relleno */
    memcpy(write_tx, pBuffer, len);   /* el cargo del host, al principio */

    if (spi_duplex(ctx, write_tx, dummy_rx, xfer) != ESP_OK) {
        cs_close(ctx);
        spi_device_release_bus(ctx->spi);
        return -1;
    }
    spi_device_release_bus(ctx->spi);

    /* El cargo del modulo que venia en la misma transferencia NO se tira: se
     * guarda para entregarlo en la siguiente llamada a read() (si se tirara, se
     * perderian cosas como el "reset complete" y SH-2 no se enteraria del reset). */
    uint16_t hub_len = (uint16_t)((dummy_rx[0] | ((uint16_t)dummy_rx[1] << 8)) & 0x7FFF);
    if (hub_len >= SHTP_HDR_LEN && hub_len <= sizeof(pending_buf)) {
        memcpy(pending_buf, dummy_rx, hub_len);
        pending_len  = hub_len;
        pending_t_us = (uint32_t)esp_timer_get_time();
    }

    stats.writes_ok++;

#if BNO08X_SPI_DEBUG
    static uint32_t dbg_w = 0;
    if (dbg_w < 8) {
        ESP_LOGI(TAG, "DBG escritura %" PRIu32 ": %u B (transferencia duplex de %u B, cargo del "
                      "modulo de paso: %u B) | %02X %02X %02X %02X %02X %02X ...",
                 dbg_w, len, (unsigned)xfer, hub_len,
                 pBuffer[0], pBuffer[1], pBuffer[2], pBuffer[3], pBuffer[4], pBuffer[5]);
        dbg_w++;
    }
#endif

    return (int)len;
}

static uint32_t hal_get_time_us(sh2_Hal_t *self)
{
    (void)self;
    return (uint32_t)esp_timer_get_time();
}

/* ------------------------------------------------------------------------- */
/* API publica                                                               */
/* ------------------------------------------------------------------------- */

sh2_Hal_t *bno08x_hal_spi_init(const bno08x_hal_spi_config_t *cfg)
{
    if (cfg == NULL) {
        return NULL;
    }

    memset(&hal_ctx, 0, sizeof(hal_ctx));
    memset(&stats, 0, sizeof(stats));

    if (cfg->clock_hz > BNO08X_SPI_MAX_CLOCK_HZ) {
        ESP_LOGW(TAG, "reloj de %d Hz por encima del maximo del BNO085 (%d Hz)",
                 cfg->clock_hz, BNO08X_SPI_MAX_CLOCK_HZ);
    }

    /* Bus SPI. Los pines se dan siempre de forma explicita: el ESP32-S3 tiene sus
     * propios pines FSPI por defecto (MOSI=11, MISO=13) y aqui van al reves. */
    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = cfg->mosi_pin,
        .miso_io_num     = cfg->miso_pin,
        .sclk_io_num     = cfg->sck_pin,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = SH2_HAL_MAX_TRANSFER_IN + SHTP_HDR_LEN,
    };
    esp_err_t err = spi_bus_initialize(cfg->host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "spi_bus_initialize fallo: %s", esp_err_to_name(err));
        return NULL;
    }

    /* Dispositivo SPI del BNO085. mode = 3 es CPOL=1 y CPHA=1 (datasheet 1.2.4.2).
     * queue_size = 1: las transacciones son "polling", no hace falta cola. */
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = cfg->clock_hz,
        .mode           = 3,
        .spics_io_num   = cfg->cs_pin,
        .queue_size     = 1,
        .flags          = 0,   /* CS activo en bajo (por defecto) */
    };
    err = spi_bus_add_device(cfg->host, &dev_cfg, &hal_ctx.spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device fallo: %s", esp_err_to_name(err));
        return NULL;
    }

    hal_ctx.intn_pin = cfg->intn_pin;
    hal_ctx.rst_pin  = cfg->rst_pin;

    hal_ctx.sh2_hal.open      = hal_open;
    hal_ctx.sh2_hal.close     = hal_close;
    hal_ctx.sh2_hal.read      = hal_read;
    hal_ctx.sh2_hal.write     = hal_write;
    hal_ctx.sh2_hal.getTimeUs = hal_get_time_us;

    ESP_LOGI(TAG, "hal SPI listo: SCK=%d MISO=%d MOSI=%d CS=%d INT=%d RST=%d a %d Hz (modo 3)",
             (int)cfg->sck_pin, (int)cfg->miso_pin, (int)cfg->mosi_pin,
             (int)cfg->cs_pin, (int)cfg->intn_pin, (int)cfg->rst_pin, cfg->clock_hz);

    return &hal_ctx.sh2_hal;
}

void bno08x_hal_spi_set_int_task(TaskHandle_t task)
{
    int_task = task;
}

const bno08x_hal_spi_stats_t *bno08x_hal_spi_stats(void)
{
    stats.irq_edges = edge_count;   /* lo cuenta el ISR */
    return &stats;
}

uint32_t bno08x_hal_spi_last_edge_us(void)
{
    return last_edge_us;
}

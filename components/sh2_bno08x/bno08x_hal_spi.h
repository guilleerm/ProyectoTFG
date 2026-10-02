/*
 * bno08x_hal_spi.h - hal SPI del BNO085 para el componente sh2_bno08x
 * ---------------------------------------------------------------------------
 * Este fichero NO toca el hal de I2C (bno08x_hal.c / bno08x_hal.h): aquel
 * funciona y se deja como esta. Aqui vive el hal que usa la placa del TFG,
 * que tiene la IMU cableada por SPI.
 *
 * El hal SPI implementa las cinco funciones que exige sh2_hal.h
 * (open, close, read, write, getTimeUs) y devuelve un puntero a un sh2_Hal_t
 * listo para sh2_open().
 */
#ifndef BNO08X_HAL_SPI_H
#define BNO08X_HAL_SPI_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sh2_hal.h"

/*
 * Techo de reloj del BNO085 por SPI: 3 MHz (datasheet 6.5.2, "SPI (CLK) clock
 * frequency ... Max 3 MHz"). Por encima de ese valor el modulo no esta
 * especificado y las tramas llegan corruptas.
 */
#define BNO08X_SPI_MAX_CLOCK_HZ (3000000)

/* Pinout de la IMU en la placa del TFG (verificado por continuidad). */
typedef struct {
    spi_host_device_t host;     /* periferico SPI a usar, p. ej. SPI2_HOST      */
    gpio_num_t        sck_pin;  /* SCK   (GPIO12 en la placa)                    */
    gpio_num_t        miso_pin; /* H_MISO del BNO085 (GPIO11)                    */
    gpio_num_t        mosi_pin; /* H_MOSI del BNO085 (GPIO13)                    */
    gpio_num_t        cs_pin;   /* H_CSN (GPIO10)                                */
    gpio_num_t        intn_pin; /* H_INTN, interrupcion activa a nivel bajo (14) */
    gpio_num_t        rst_pin;  /* NRST (GPIO9)                                  */
    int               clock_hz; /* reloj del bus SPI, <= BNO08X_SPI_MAX_CLOCK_HZ */
} bno08x_hal_spi_config_t;

/*
 * Contadores del transporte SPI. No son decorativos: son la evidencia que se
 * anota en el plan de pruebas (tramas entregadas, descartadas y de que tamano)
 * y el primer sitio donde se mira cuando la IMU no responde.
 */
typedef struct {
    uint32_t irq_edges;      /* flancos de bajada contados en H_INTN por el ISR */
    uint32_t frames_ok;      /* tramas SHTP completas entregadas a SH-2         */
    uint32_t frames_dropped; /* tramas descartadas (cabecera ilegible o error)  */
    uint32_t writes_ok;      /* escrituras entregadas al modulo                 */
    uint32_t writes_deferred;/* escrituras aplazadas por no haber ventana (INT) */
    uint32_t resets_for_write;/* resets por NRST para abrir ventana de escritura */
    uint16_t last_len;       /* longitud de la ultima trama entregada           */
    uint8_t  last_hdr[4];    /* cabecera SHTP de la ultima trama entregada      */
} bno08x_hal_spi_stats_t;

/* Estado del hal. Misma idea que bno08x_hal_context_t del hal de I2C. */
typedef struct {
    sh2_Hal_t           sh2_hal;  /* vistas por SH-2: open/close/read/write/... */
    spi_device_handle_t spi;      /* dispositivo SPI ya anadido al bus          */
    gpio_num_t          intn_pin; /* copias de los pines, para leer/tocar en    */
    gpio_num_t          rst_pin;  /* las funciones del hal                      */
} bno08x_hal_spi_context_t;

/*
 * Crea el bus SPI y el dispositivo (modo 3, MSB primero) con los pines de cfg y
 * devuelve el sh2_Hal_t listo para sh2_open().
 * Devuelve NULL si no puede crear el bus o el dispositivo.
 */
sh2_Hal_t *bno08x_hal_spi_init(const bno08x_hal_spi_config_t *cfg);

/*
 * Tarea a la que el ISR de H_INTN avisa (vTaskNotifyGiveFromISR) cada vez que el
 * modulo pide atencion. Se registra desde la propia tarea, despues de crearla y
 * despues de configurar los sensores. Si nadie la registra, el ISR solo guarda
 * la marca de tiempo del flanco.
 */
void bno08x_hal_spi_set_int_task(TaskHandle_t task);

/* Contadores del transporte (puntero al estado interno, solo lectura). */
const bno08x_hal_spi_stats_t *bno08x_hal_spi_stats(void);

/* Instante (us desde el arranque) del ultimo flanco de bajada de H_INTN. */
uint32_t bno08x_hal_spi_last_edge_us(void);

#ifdef __cplusplus
}
#endif

#endif /* BNO08X_HAL_SPI_H */

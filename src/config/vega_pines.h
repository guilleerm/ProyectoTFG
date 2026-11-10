#pragma once
/*
 * VEGA · vega_pines.h — pines y perifericos de la placa
 *
 * Que pin del ESP32-S3 va a cada cosa: drivers de los motores, encoders, servos, IMU,
 * bateria y boton BOOT. Si se recablea la placa, solo cambia este fichero.
 */
#include "driver/gpio.h"
#include "hal/i2c_types.h"
#include "driver/ledc.h"
#include "driver/spi_common.h"
#include "hal/adc_types.h"

/* ---- Drivers de los motores (uno por rueda) ----
   in1, in2, in3: las tres fases del motor (PWM); en: habilitacion del driver (a 0 = sin par).
   grupo_mcpwm: el bloque de PWM del ESP32 que genera sus tres senales. */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },
    { "FOC2", 18, 17, 16, 15, 1 },
};

/* ---- Encoder AS5600 de cada motor: cada uno en su propio bus I2C (los dos tienen la misma direccion 0x36) ---- */
typedef struct {
    i2c_port_t puerto;
    gpio_num_t scl, sda;
} enc_def_t;

static const enc_def_t ENC_PINES[2] = {
    { I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42 },
    { I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40 },
};

/* ---- Servos de las patas: pin de la senal y canal LEDC (el PWM de baja velocidad del ESP32) ---- */
typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};

/* Temporizador LEDC de los servos: 14 bits de resolucion (16384 cuentas por periodo) */
static constexpr auto SERVO_RES          = LEDC_TIMER_14_BIT;
static constexpr auto SERVO_TIMER        = LEDC_TIMER_2;
static constexpr auto SERVO_MODO         = LEDC_LOW_SPEED_MODE;

/* ---- IMU BNO085 por SPI (INT avisa de que hay dato; RST la reinicia) ---- */
static constexpr auto IMU_SPI_HOST     = SPI2_HOST;
static constexpr auto IMU_SCK_GPIO     = GPIO_NUM_12;
static constexpr auto IMU_MISO_GPIO    = GPIO_NUM_11;
static constexpr auto IMU_MOSI_GPIO    = GPIO_NUM_13;
static constexpr auto IMU_CS_GPIO      = GPIO_NUM_10;
static constexpr auto IMU_INT_GPIO     = GPIO_NUM_14;
static constexpr auto IMU_RST_GPIO     = GPIO_NUM_9;
static constexpr auto IMU_SPI_CLOCK_HZ = (3000 * 1000);

/* ---- Bateria: divisor de tension en GPIO1 = ADC1 canal 0; atenuacion 12 dB (lee hasta ~3,1 V) ---- */
static constexpr auto BAT_CH          = ADC_CHANNEL_0;
static constexpr auto BAT_ATTEN       = ADC_ATTEN_DB_12;

/* ---- Boton BOOT de la placa (a 0 cuando se pulsa) ---- */
static constexpr auto BOOT_GPIO              = GPIO_NUM_0;

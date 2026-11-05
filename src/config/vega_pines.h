#pragma once
/* VEGA: pines y perifericos de la placa (drivers FOC, encoders, servos, IMU, bateria, BOOT). */
#include "driver/gpio.h"
#include "hal/i2c_types.h"
#include "driver/ledc.h"
#include "driver/spi_common.h"
#include "hal/adc_types.h"

/* Drivers, motores y encoders */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },
    { "FOC2", 18, 17, 16, 15, 1 },
};

/* Encoder AS5600 de cada motor: bus I2C y pines */
typedef struct {
    i2c_port_t puerto;
    gpio_num_t scl, sda;
} enc_def_t;

static const enc_def_t ENC_PINES[2] = {
    { I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42 },
    { I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40 },
};

/* Servos */
typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};

static constexpr auto SERVO_RES          = LEDC_TIMER_14_BIT;
static constexpr auto SERVO_TIMER        = LEDC_TIMER_2;
static constexpr auto SERVO_MODO         = LEDC_LOW_SPEED_MODE;

static constexpr auto IMU_SPI_HOST     = SPI2_HOST;
static constexpr auto IMU_SCK_GPIO     = GPIO_NUM_12;
static constexpr auto IMU_MISO_GPIO    = GPIO_NUM_11;
static constexpr auto IMU_MOSI_GPIO    = GPIO_NUM_13;
static constexpr auto IMU_CS_GPIO      = GPIO_NUM_10;
static constexpr auto IMU_INT_GPIO     = GPIO_NUM_14;
static constexpr auto IMU_RST_GPIO     = GPIO_NUM_9;
static constexpr auto IMU_SPI_CLOCK_HZ = (3000 * 1000);

static constexpr auto BAT_CH          = ADC_CHANNEL_0;
static constexpr auto BAT_ATTEN       = ADC_ATTEN_DB_12;

static constexpr auto BOOT_GPIO              = GPIO_NUM_0;

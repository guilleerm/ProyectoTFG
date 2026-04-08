#include "bno08x_hal.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static bno08x_hal_context_t hal_ctx;

static int hal_open(sh2_Hal_t *self)
{
    bno08x_hal_context_t *ctx = (bno08x_hal_context_t *)self;

    // Configurar INT como entrada pullup
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << ctx->intn_pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&int_cfg);

    // Configurar RST como salida
    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << ctx->rst_pin),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&rst_cfg);

    // Hardware reset
    gpio_set_level(ctx->rst_pin, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(ctx->rst_pin, 1);
    vTaskDelay(pdMS_TO_TICKS(150));

    return 0; // SH2_OK
}

static void hal_close(sh2_Hal_t *self)
{
    bno08x_hal_context_t *ctx = (bno08x_hal_context_t *)self;
    gpio_set_level(ctx->rst_pin, 0);
}

static int hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    bno08x_hal_context_t *ctx = (bno08x_hal_context_t *)self;

    // Sin datos si INT en alto
    if (gpio_get_level(ctx->intn_pin) == 1) return 0;

    // Leer header 4 bytes
    uint8_t header[4];
    esp_err_t err = i2c_master_receive(ctx->dev_handle,
                                       header, 4,
                                       pdMS_TO_TICKS(50));
    if (err != ESP_OK) return 0;

    uint16_t packet_len = (header[0] | (header[1] << 8)) & 0x7FFF;
    if (packet_len == 0 || packet_len > len) return 0;

    // Leer paquete completo
    err = i2c_master_receive(ctx->dev_handle,
                             pBuffer, packet_len,
                             pdMS_TO_TICKS(50));
    if (err != ESP_OK) return 0;

    *t_us = (uint32_t)esp_timer_get_time();
    return packet_len;
}

static int hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    bno08x_hal_context_t *ctx = (bno08x_hal_context_t *)self;

    esp_err_t err = i2c_master_transmit(ctx->dev_handle,
                                        pBuffer, len,
                                        pdMS_TO_TICKS(100));
    return (err == ESP_OK) ? (int)len : 0;
}

static uint32_t hal_get_time_us(sh2_Hal_t *self)
{
    return (uint32_t)esp_timer_get_time();
}

sh2_Hal_t* bno08x_hal_init(i2c_master_bus_handle_t bus_handle,
                            uint8_t                 addr,
                            gpio_num_t              intn_pin,
                            gpio_num_t              rst_pin)
{
    // Registrar dispositivo en el bus
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = 400000, // 400kHz Fast Mode
    };
    i2c_master_bus_add_device(bus_handle, &dev_cfg, &hal_ctx.dev_handle);

    hal_ctx.intn_pin = intn_pin;
    hal_ctx.rst_pin  = rst_pin;

    hal_ctx.sh2_hal.open      = hal_open;
    hal_ctx.sh2_hal.close     = hal_close;
    hal_ctx.sh2_hal.read      = hal_read;
    hal_ctx.sh2_hal.write     = hal_write;
    hal_ctx.sh2_hal.getTimeUs = hal_get_time_us;

    return &hal_ctx.sh2_hal;
}
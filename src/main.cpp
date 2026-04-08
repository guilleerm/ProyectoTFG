#include "esp_simplefoc.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "bno08x_hal.h"
#include "sh2.h"

static const char *TAG = "MAIN";

extern "C" void app_main()
{
    // Test SimpleFOC
    BLDCMotor motor = BLDCMotor(7);
    ESP_LOGI(TAG, "SimpleFOC: OK");

    // Bus I2C — sintaxis C++ compatible
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port                    = I2C_NUM_0;
    bus_cfg.sda_io_num                  = GPIO_NUM_8;
    bus_cfg.scl_io_num                  = GPIO_NUM_9;
    bus_cfg.clk_source                  = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt           = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    // Test BNO086
    sh2_Hal_t *hal = bno08x_hal_init(bus_handle,
                                      0x4A,
                                      GPIO_NUM_4,
                                      GPIO_NUM_5);
    int ret = sh2_open(hal, NULL, NULL);
    ESP_LOGI(TAG, "BNO086: %s", ret == 0 ? "OK" : "FAIL");

    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
// bno08x_hal.h
#ifndef BNO08X_HAL_H
#define BNO08X_HAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sh2_hal.h"
#include "driver/gpio.h"

// Forward declare para evitar conflicto i2c headers
struct i2c_master_bus_t;
typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;

struct i2c_master_dev_t;
typedef struct i2c_master_dev_t *i2c_master_dev_handle_t;

typedef struct {
    sh2_Hal_t               sh2_hal;
    i2c_master_dev_handle_t dev_handle;
    gpio_num_t              intn_pin;
    gpio_num_t              rst_pin;
} bno08x_hal_context_t;

sh2_Hal_t* bno08x_hal_init(i2c_master_bus_handle_t bus_handle,
                            uint8_t                 addr,
                            gpio_num_t              intn_pin,
                            gpio_num_t              rst_pin);

#ifdef __cplusplus
}
#endif

#endif
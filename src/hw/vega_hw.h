#pragma once
/* VEGA hw: interfaz del hardware. */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_pines.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "esp_system.h"
#include "esp_simplefoc.h"

class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda, int indice) : AS5600(p, scl, sda), idx(indice) {}

    float getSensorAngle() override;

    volatile uint32_t errores = 0;
    volatile uint32_t seguidos = 0;
    volatile uint32_t lecturas = 0;
    volatile uint32_t us_lectura = 0;      /* lo que duro LA ULTIMA lectura (us) */
    volatile float    ultimo_crudo = 0.0f;

private:
    const int idx;
    float ultimo_angulo = 0.0f;
};

void vega_hw_iniciar(vega_estado_t *e);
BLDCMotor      *vega_hw_motor(int i);
BLDCDriver3PWM *vega_hw_driver(int i);
AS5600Seguro   *vega_hw_encoder(int i);
const char *nombre_reset(esp_reset_reason_t r);
void fijar_uq_max(BLDCMotor *m, float uq);
void tarea_vigilante(void *arg);
float duty_a_us(uint32_t d);
int servo_us_limitado(int i, int us);
float servo_theta_de_us(int i, int us);
bool servo_ledc_init(void);
void servo_aplicar(int i);
void servo_control_tick(void);
bool adc_init(void);
float bat_volts(bat_lectura_t *l);
void preparar_vigilante(void);
void hw_quitar_en(void);

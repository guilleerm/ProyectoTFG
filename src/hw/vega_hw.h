#pragma once
/* (fase 21) interfaz del modulo vega_hw: lo que llaman los demas modulos y app_main. */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "esp_system.h"
#include "esp_simplefoc.h"
extern "C" {
#include "sh2.h"
#include "sh2_SensorValue.h"
}

class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda, int indice) : AS5600(p, scl, sda), idx(indice) {}

    float getSensorAngle() override;      /* (fase 21) definida en vega_hw.cpp, mismo cuerpo */

    volatile uint32_t errores = 0;         /* fallos de I2C desde el arranque */
    volatile uint32_t seguidos = 0;        /* fallos seguidos (para el corte) */
    volatile uint32_t lecturas = 0;        /* lecturas buenas+fallidas desde el arranque */
    volatile uint32_t us_lectura = 0;      /* lo que duro LA ULTIMA lectura (us) */
    volatile float    ultimo_crudo = 0.0f; /* (robot) ultimo angulo SIN corregir, [0, 2pi) */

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
void nvs_arranque(void);
void nvs_marcha(uint8_t v);
esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2]);
esp_err_t grabar_nvs_produccion(void);
esp_err_t borrar_nvs_produccion(void);
void eq_foto(eq_imu_t *f);
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora);
esp_err_t grabar_tablas(void);
void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent);
void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent);
bool imu_robot(imu_robot_t *r);
void tarea_imu(void *arg);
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

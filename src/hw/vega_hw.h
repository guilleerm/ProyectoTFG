#pragma once
/*
 * VEGA · hw/vega_hw.h — interfaz del hardware
 *
 * Lo que los demas modulos pueden pedir al hardware: los objetos de los motores, el techo de
 * tension, quitar el par, los servos de las patas, la bateria y el vigilante I2C.
 * La IMU esta en vega_imu.h y la flash (NVS) en vega_nvs.h.
 */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_pines.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "esp_system.h"
#include "esp_simplefoc.h"

/* Encoder AS5600 con recuento de fallos, ultimo angulo bueno y correccion por tabla.
   Los contadores los lee la consola (linea B) y el lazo (corte por fallos seguidos). */
class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda, int indice) : AS5600(p, scl, sda), idx(indice) {}

    float getSensorAngle() override;

    volatile uint32_t errores = 0;         /* lecturas fallidas desde el arranque */
    volatile uint32_t seguidos = 0;        /* lecturas fallidas seguidas (0 tras una buena) */
    volatile uint32_t lecturas = 0;
    volatile uint32_t us_lectura = 0;      /* lo que duro LA ULTIMA lectura (us) */
    volatile float    ultimo_crudo = 0.0f; /* ultimo angulo SIN la correccion de la tabla (rad) */

private:
    const int idx;                         /* 0 = ENC1, 1 = ENC2 (que fila de la tabla usa) */
    float ultimo_angulo = 0.0f;
};

/* ---- Arranque y objetos de los motores (i: 0 = FOC1, 1 = FOC2) ---- */
void vega_hw_iniciar(vega_estado_t *e);
BLDCMotor      *vega_hw_motor(int i);
BLDCDriver3PWM *vega_hw_driver(int i);
AS5600Seguro   *vega_hw_encoder(int i);

/* ---- Motores ---- */
void fijar_uq_max(BLDCMotor *m, float uq);   /* techo de tension en lazo cerrado (V) */
void hw_quitar_en(void);                     /* EN de los dos drivers a 0: sin par al momento */

/* ---- Vigilante I2C (tecla z) ---- */
void preparar_vigilante(void);               /* despues de iniciar los encoders */
void tarea_vigilante(void *arg);

/* ---- Servos de las patas (i: 0 = L, 1 = R) ---- */
bool servo_ledc_init(void);
void servo_aplicar(int i);                   /* saca el pulso actual de la pata i */
void servo_control_tick(void);               /* cada 10 ms: acerca las patas a su objetivo */
int servo_us_limitado(int i, int us);        /* recorta un pulso a los limites de la pata */
float servo_theta_de_us(int i, int us);      /* angulo de la pata (gr) para un pulso */
float duty_a_us(uint32_t d);

/* ---- Bateria ---- */
bool adc_init(void);
float bat_volts(bat_lectura_t *l);           /* V, o NAN si el ADC falla o satura */

/* ---- Utilidades ---- */
const char *nombre_reset(esp_reset_reason_t r);

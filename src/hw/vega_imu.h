#pragma once
/*
 * VEGA · hw/vega_imu.h — interfaz de la IMU
 *
 * El lazo lee la IMU con eq_foto() (una copia de lo ultimo que llego) y comprueba con
 * eq_edad_us() que no es vieja. La consola y las calibraciones usan imu_robot(), que da los
 * angulos ya en los ejes del robot.
 */
#include <stdint.h>
#include <stdbool.h>
#include "vega_tipos.h"
#include "vega_estado.h"

/* ---- Arranque (app_main) ---- */
void vega_imu_iniciar(vega_estado_t *e);
void vega_imu_arrancar(void);                          /* SPI, informes y espera al primero */
void tarea_imu(void *arg);

/* ---- Lectura ---- */
void eq_foto(eq_imu_t *f);                             /* copia de la foto para el lazo */
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora); /* edad de esa foto (us) */
bool imu_robot(imu_robot_t *r);                        /* angulos y velocidades en ejes del robot; false si aun no hay datos */

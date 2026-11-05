#pragma once
/* VEGA imu: interfaz de la IMU (foto para el lazo, angulos en ejes del robot, tarea). */
#include <stdint.h>
#include <stdbool.h>
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_imu_iniciar(vega_estado_t *e);
void vega_imu_arrancar(void);
void eq_foto(eq_imu_t *f);
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora);
bool imu_robot(imu_robot_t *r);
void tarea_imu(void *arg);

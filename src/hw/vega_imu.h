#pragma once
/* VEGA imu: interfaz de la IMU (foto para el lazo, angulos en ejes del robot, tarea). */
#include <stdint.h>
#include <stdbool.h>
#include "vega_tipos.h"
#include "vega_estado.h"
extern "C" {
#include "sh2.h"
#include "sh2_SensorValue.h"
}

void vega_imu_iniciar(vega_estado_t *e);
void eq_foto(eq_imu_t *f);
uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora);
void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent);
void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent);
bool imu_robot(imu_robot_t *r);
void tarea_imu(void *arg);

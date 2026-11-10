#pragma once
/*
 * VEGA · calibracion/vega_calibracion.h — interfaz de las calibraciones
 *
 * Para el lazo: las ordenes de cada calibracion y las dos medidas que corren en su vuelta.
 * Para la consola: el pendulo (tecla 7), que corre en la tarea de informe.
 */
#include <stdint.h>
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_calibracion_iniciar(vega_estado_t *e);

/* ---- En la vuelta del lazo ---- */
void eq_r_revisar(int64_t ahora);
void eq_e_muestrear(int64_t ahora);

/* ---- Ordenes (las llama aplicar_orden en la tarea del lazo) ---- */
void orden_eq_signos(int est);               /* r */
void orden_eq_th0(int est);                  /* e */
void orden_medir_tabla(int est);             /* l */
void orden_grabar_tabla(int est);            /* L */
void orden_linealidad(int est);              /* x */
void orden_calibrar(int est);                /* c */
void orden_grabar_cal(int est);              /* k */
void orden_nvs(orden_t o, int est);          /* n / N */

/* ---- Tecla 7, el pendulo (tarea de informe) ---- */
void cal_pendulo_tecla(void);
float cal_pendulo_T(int p);                  /* periodo medido en la postura p (s), 0 = sin medir */
void cal_pendulo_tick(const imu_robot_t &r); /* cada vuelta: guarda la muestra y analiza al acabar */

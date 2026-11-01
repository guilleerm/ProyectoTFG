#pragma once
/* VEGA calibracion: interfaz para el lazo (ordenes de calibracion y medidas que corren en la vuelta). */
#include <stdint.h>
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_calibracion_iniciar(vega_estado_t *e);
void eq_r_revisar(int64_t ahora);
void eq_e_muestrear(int64_t ahora);
void orden_eq_signos(int est);
void orden_eq_th0(int est);
void orden_medir_tabla(int est);
void orden_grabar_tabla(int est);
void orden_linealidad(int est);
void orden_calibrar(int est);
void orden_grabar_cal(int est);
void orden_nvs(orden_t o, int est);

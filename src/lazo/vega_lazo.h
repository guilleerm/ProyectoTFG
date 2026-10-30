#pragma once
/* (fase 21) interfaz del modulo vega_lazo: lo que llaman los demas modulos y app_main. */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_lazo_iniciar(vega_estado_t *e);
float pos_kxd_actual(void);
float pos_kxd_como_kv(void);
float alt_theta_L(int us);
void tarea_lazo(void *arg);
void tarea_perro(void *arg);
void enviar(orden_t o);

#pragma once
/* VEGA ui: interfaz de la consola. */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_ui_iniciar(vega_estado_t *e);
const char *nombre_sentido(int s);
void ayuda(void);
void tarea_informe(void *arg);
bool teclado_init(void);

#pragma once
/* VEGA ui: lo que comparten vega_ui.cpp y vega_avisos.cpp (no es para el resto de modulos). */
#include <stdint.h>
#include <stdbool.h>
#include "vega_estado.h"

/* vega_avisos.cpp */
void vega_avisos_iniciar(vega_estado_t *e);
const char *texto_eq_rechazo(uint8_t m);
void imprimir_bloqueo(bool final);
void imprimir_avisos(void);

/* vega_ui.cpp, para vega_avisos.cpp */
float ui_bat_ultima(void);

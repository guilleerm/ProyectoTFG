#pragma once
/*
 * VEGA · ui/vega_ui_interno.h — lo que comparten vega_ui.cpp y vega_avisos.cpp
 *
 * Solo para los dos ficheros de la consola; el resto del programa usa vega_ui.h.
 */
#include <stdint.h>
#include <stdbool.h>
#include "vega_estado.h"

/* ---- De vega_avisos.cpp ---- */
void vega_avisos_iniciar(vega_estado_t *e);
const char *texto_eq_rechazo(uint8_t m);     /* por que se rechaza una tecla del equilibrio */
void imprimir_bloqueo(bool final);           /* linea del ensayo de bloqueo (final = resumen) */
void imprimir_avisos(void);                  /* vacia la cola de avisos */

/* ---- De vega_ui.cpp, para vega_avisos.cpp ---- */
float ui_bat_ultima(void);                   /* ultima tension de bateria (V), o NAN */

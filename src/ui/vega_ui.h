#pragma once
/*
 * VEGA · ui/vega_ui.h — interfaz de la consola (la usa main)
 */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_ui_iniciar(vega_estado_t *e);
bool teclado_init(void);                     /* driver del USB para leer teclas */
void tarea_informe(void *arg);               /* teclas, avisos, servos, mando y lineas (nucleo 1) */
void ayuda(void);                            /* lista de teclas */
const char *nombre_sentido(int s);           /* CW (+1) / CCW (-1) */

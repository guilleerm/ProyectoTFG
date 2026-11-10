#pragma once
/*
 * VEGA · mando/vega_mando.h — interfaz de la maquina del mando (la usan main y la consola)
 */
#include <stdint.h>
#include <stdbool.h>
#include "esp_system.h"
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_mando_iniciar(vega_estado_t *e);
void md_nvs_leer_mac(void);                              /* app_main: carga el mando emparejado */
bool mando_filtrar_tecla(char c, int64_t ahora);         /* false = la tecla se queda aqui (no va a la consola) */
void mando_tick(int64_t ahora);                          /* una vuelta de la maquina (tarea de informe) */
void md_linea_c(uint32_t n, esp_reset_reason_t motivo);  /* la linea C de cada segundo */

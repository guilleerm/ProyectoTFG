#pragma once
/* VEGA mando: interfaz de la maquina del mando. */
#include <stdint.h>
#include <stdbool.h>
#include "esp_system.h"
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_mando_iniciar(vega_estado_t *e);
void md_nvs_leer_mac(void);
bool mando_filtrar_tecla(char c, int64_t ahora);
void mando_tick(int64_t ahora);
void md_linea_c(uint32_t n, esp_reset_reason_t motivo);

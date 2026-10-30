#pragma once
/* (fase 21) interfaz del modulo vega_mando: lo que llaman los demas modulos y app_main. */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_mando_iniciar(vega_estado_t *e);
void md_nvs_leer_mac(void);
bool mando_filtrar_tecla(char c, int64_t ahora);
void mando_tick(int64_t ahora);
void md_linea_c(uint32_t n, esp_reset_reason_t motivo);

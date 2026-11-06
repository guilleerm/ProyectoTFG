#pragma once
/* VEGA nvs: interfaz de lo que se graba en la flash. */
#include <stdint.h>
#include "esp_err.h"
#include "vega_estado.h"

void vega_nvs_iniciar(vega_estado_t *e);
void nvs_arranque(void);
void nvs_marcha(uint8_t v);
esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2]);
esp_err_t grabar_nvs_produccion(void);
esp_err_t borrar_nvs_produccion(void);
esp_err_t grabar_tablas(void);
bool nvs_mando_leer(uint8_t mac[6]);
esp_err_t nvs_mando_grabar(const uint8_t mac[6]);
esp_err_t nvs_mando_borrar(void);

#pragma once
/*
 * VEGA · hw/vega_nvs.h — interfaz de la flash (NVS)
 *
 * Todo lo que se graba en la flash pasa por aqui. Las grabaciones devuelven el codigo de
 * error de ESP-IDF (ESP_OK si ha ido bien).
 */
#include <stdint.h>
#include "esp_err.h"
#include "vega_estado.h"

/* ---- Arranque (app_main) ---- */
void vega_nvs_iniciar(vega_estado_t *e);
void nvs_arranque(void);                               /* lee todo y sube el contador de arranques */

/* ---- Datos de produccion: cero y sentido de cada motor ---- */
esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2]);
esp_err_t grabar_nvs_produccion(void);                 /* tecla n */
esp_err_t borrar_nvs_produccion(void);                 /* tecla N */

/* ---- Marca en_marcha y tablas del encoder ---- */
void nvs_marcha(uint8_t v);
esp_err_t grabar_tablas(void);                         /* tecla L */

/* ---- Mando emparejado ---- */
bool nvs_mando_leer(uint8_t mac[6]);
esp_err_t nvs_mando_grabar(const uint8_t mac[6]);
esp_err_t nvs_mando_borrar(void);

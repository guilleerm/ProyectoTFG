/*
 * VEGA · hw/vega_nvs.cpp — lo que se guarda en la flash (NVS)
 *
 * La NVS es una zona de la flash donde se guardan datos con nombre (claves) que sobreviven
 * a los reinicios y a quitar la bateria. Todas las claves viven en el espacio tfg_foc:
 *   prod        cero electrico y sentido de cada motor (con version y CRC): sin ellos, g no arranca
 *   lut1, lut2  tabla de correccion de cada encoder (medida con l, grabada con L)
 *   arranques   contador de arranques (sube en cada encendido)
 *   en_marcha   1 mientras los motores tienen par: si al arrancar vale 1, se apago en marcha
 *   mando_mac   direccion del mando emparejado
 *
 * Contenido:
 *   1. Estado interno y comprobacion de los datos de produccion
 *   2. Arranque: leerlo todo
 *   3. Datos de produccion: grabar y borrar
 *   4. Marca en_marcha y tablas del encoder
 *   5. Mando emparejado
 */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_nvs.h"

static const char *TAG = "robot";
static vega_estado_t *E = NULL;


/* ======================================================================================
 * 1. Estado interno y comprobacion
 * ====================================================================================== */

/* La NVS arranco bien (si no, ninguna grabacion lo intenta) */
static bool              g_nvs_ok = false;
/* Ultimo valor grabado de en_marcha (para no escribir la flash si no cambia) */
static uint8_t           g_marcha_nvs = 0;

/* Recibe el estado compartido (desde app_main) */
void vega_nvs_iniciar(vega_estado_t *e)
{
    E = e;
}

/* CRC de los datos de produccion: de todos los bytes menos el propio campo crc */
static uint32_t crc_prod(const nvs_prod_t *d)
{
    return esp_rom_crc32_le(0, (const uint8_t *)d, (uint32_t)offsetof(nvs_prod_t, crc));
}

/* Un dato de produccion solo vale si TODO cuadra: version, CRC, sentido +-1 y cero en [0, 2*pi) */
static bool prod_valido(const nvs_prod_t *d, const char **motivo)
{
    if (d->version != NVS_VERSION) { *motivo = "version distinta"; return false; }
    if (crc_prod(d) != d->crc)     { *motivo = "CRC MAL (dato corrupto)"; return false; }
    for (int i = 0; i < 2; i++) {
        if (d->sentido[i] != 1 && d->sentido[i] != -1) { *motivo = "sentido fuera de +-1"; return false; }
        if (!(d->cero[i] >= 0.0f && d->cero[i] < 2.0f * (float)M_PI)) { *motivo = "cero fuera de [0, 2pi)"; return false; }
    }
    *motivo = "OK (version y CRC comprobados)";
    return true;
}


/* ======================================================================================
 * 2. Arranque
 * ====================================================================================== */

/* En app_main, ANTES de crear las tareas y con los motores en REPOSO: arranca la NVS y lee
   las tablas del encoder, los datos de produccion, el contador de arranques (y lo sube) y la
   marca en_marcha (y la pone a 0). Si algo falla lo dice en E->prod.motivo; no borra nada. */
void nvs_arranque(void)
{
    esp_err_t r = nvs_flash_init();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_flash_init ha devuelto %s: sin NVS (no se borra nada); g no arrancara",
                 esp_err_to_name(r));
        E->prod.motivo = "la NVS no arranca";
        return;
    }
    nvs_handle_t h;
    r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_open(\"%s\") ha devuelto %s", NVS_ESPACIO, esp_err_to_name(r));
        E->prod.motivo = "no se puede abrir el espacio de la NVS";
        return;
    }
    g_nvs_ok = true;

    for (int i = 0; i < 2; i++) {
        size_t tl = sizeof(E->hw.lut[i]);
        const esp_err_t rl = nvs_get_blob(h, i == 0 ? "lut1" : "lut2", E->hw.lut[i], &tl);
        E->hw.lut_on[i] = (rl == ESP_OK && tl == sizeof(E->hw.lut[i]));
        if (!E->hw.lut_on[i]) memset(E->hw.lut[i], 0, sizeof(E->hw.lut[i]));
        float mx = 0.0f;
        for (int k = 0; k < LUT_N; k++) if (fabsf(E->hw.lut[i][k]) > mx) mx = fabsf(E->hw.lut[i][k]);
        ESP_LOGW(TAG, "NVS: tabla del encoder %d %s (error max %.1f grados de eje)", i + 1,
                 E->hw.lut_on[i] ? "CARGADA y aplicada" : "NO grabada: el encoder se lee SIN corregir (mide con l, graba con L)",
                 (double)(mx * RAD_A_GRADOS));
    }

    size_t tam = sizeof(E->prod.nvs);
    r = nvs_get_blob(h, NVS_CLAVE_PROD, &E->prod.nvs, &tam);
    if (r == ESP_ERR_NVS_NOT_FOUND)                  E->prod.motivo = "VACIA (nunca se han grabado: pulsa n)";
    else if (r != ESP_OK || tam != sizeof(E->prod.nvs)) E->prod.motivo = "ilegible (tamano o error de lectura)";
    else                                              E->prod.ok = prod_valido(&E->prod.nvs, &E->prod.motivo);

    uint32_t arr = 0;
    (void)nvs_get_u32(h, NVS_CLAVE_ARR, &arr);
    E->prod.arranques = arr + 1;
    (void)nvs_set_u32(h, NVS_CLAVE_ARR, E->prod.arranques);

    uint8_t marcha = 0;
    r = nvs_get_u8(h, NVS_CLAVE_MARCHA, &marcha);
    E->prod.apagado_en_marcha = (r == ESP_OK) ? (int)marcha : -1;
    (void)nvs_set_u8(h, NVS_CLAVE_MARCHA, 0);
    g_marcha_nvs = 0;

    r = nvs_commit(h);
    nvs_close(h);
    if (r != ESP_OK) ESP_LOGE(TAG, "NVS: nvs_commit ha devuelto %s", esp_err_to_name(r));
}


/* ======================================================================================
 * 3. Datos de produccion
 * ====================================================================================== */

/* Graba un cero y un sentido por motor, los vuelve a leer y los comprueba */
esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2])
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_prod_t d;
    memset(&d, 0, sizeof(d));
    d.version = NVS_VERSION;
    for (int i = 0; i < 2; i++) {
        d.cero[i]    = cero[i];
        d.sentido[i] = sentido[i];
    }
    d.crc = crc_prod(&d);

    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, NVS_CLAVE_PROD, &d, sizeof(d));
    if (r == ESP_OK) r = nvs_commit(h);
    if (r == ESP_OK) {
        size_t tam = sizeof(E->prod.nvs);
        r = nvs_get_blob(h, NVS_CLAVE_PROD, &E->prod.nvs, &tam);
        if (r == ESP_OK && tam != sizeof(E->prod.nvs)) r = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(h);
    if (r == ESP_OK) E->prod.ok = prod_valido(&E->prod.nvs, &E->prod.motivo);
    return r;
}

/* Tecla n: graba el cero y el sentido medidos en la fase 10 (los de vega_config.h) */
esp_err_t grabar_nvs_produccion(void)
{
    return grabar_nvs_valores(CERO_MEDIDO_FASE10, SENTIDO_MEDIDO_FASE10);
}

/* Tecla N: borra SOLO los datos de produccion (el contador de arranques se queda) */
esp_err_t borrar_nvs_produccion(void)
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_erase_key(h, NVS_CLAVE_PROD);
    if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    if (r == ESP_OK) { E->prod.ok = false; E->prod.motivo = "BORRADA con N (pulsa n para grabarla)"; }
    return r;
}


/* ======================================================================================
 * 4. Marca en_marcha y tablas del encoder
 * ====================================================================================== */

/* Marca en_marcha: 1 cuando los motores van a tener par (g, calibraciones), 0 al pararlos (solo escribe si cambia) */
void nvs_marcha(uint8_t v)
{
    if (!g_nvs_ok || v == g_marcha_nvs) return;
    nvs_handle_t h;
    if (nvs_open(NVS_ESPACIO, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u8(h, NVS_CLAVE_MARCHA, v) == ESP_OK && nvs_commit(h) == ESP_OK) g_marcha_nvs = v;
    nvs_close(h);
}

/* Tecla L: graba las tablas de correccion de los dos encoders */
esp_err_t grabar_tablas(void)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, "lut1", E->hw.lut[0], sizeof(E->hw.lut[0]));
    if (r == ESP_OK) r = nvs_set_blob(h, "lut2", E->hw.lut[1], sizeof(E->hw.lut[1]));
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    return r;
}


/* ======================================================================================
 * 5. Mando emparejado (lo llama vega_mando.cpp; la comprobacion de motores sin par es suya)
 * ====================================================================================== */

/* Lee la direccion del mando emparejado (true si hay una valida de 6 bytes) */
bool nvs_mando_leer(uint8_t mac[6])
{
    size_t tam = 6;
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(NVS_ESPACIO, NVS_READONLY, &h) == ESP_OK) {
        ok = (nvs_get_blob(h, NVS_CLAVE_MANDO, mac, &tam) == ESP_OK && tam == 6);
        nvs_close(h);
    }
    return ok;
}

/* Graba la direccion del mando */
esp_err_t nvs_mando_grabar(const uint8_t mac[6])
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r == ESP_OK) {
        r = nvs_set_blob(h, NVS_CLAVE_MANDO, mac, 6);
        if (r == ESP_OK) r = nvs_commit(h);
        nvs_close(h);
    }
    return r;
}

/* Borra la direccion del mando (si ya no estaba, tambien es OK) */
esp_err_t nvs_mando_borrar(void)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r == ESP_OK) {
        r = nvs_erase_key(h, NVS_CLAVE_MANDO);
        if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;
        if (r == ESP_OK) r = nvs_commit(h);
        nvs_close(h);
    }
    return r;
}

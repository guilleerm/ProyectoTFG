/* VEGA mando: interfaz del enlace BLE. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MB_A      (1u << 0)
#define MB_B      (1u << 1)
#define MB_X      (1u << 2)
#define MB_Y      (1u << 3)
#define MB_LB     (1u << 4)
#define MB_RB     (1u << 5)
#define MB_ARRIBA (1u << 6)
#define MB_ABAJO  (1u << 7)

/* Patrones de vibracion (corta 150 ms, larga 600 ms, separacion 150 ms) */
enum {
    MV_CORTA1 = 1,
    MV_CORTA2,
    MV_CORTA3,
    MV_LARGA1,
    MV_LARGA3,
};

typedef struct {
    int32_t  ax, ay;
    uint16_t botones;
    uint8_t  bateria;
    int64_t  t_us;
    uint32_t n;
} mando_foto_t;

void mando_bp32_arrancar(void);
void mando_bp32_foto(mando_foto_t *f);
bool mando_bp32_enlazado(void);
void mando_bp32_emparejar(void);
void mando_bp32_olvidar(void);
void mando_bp32_vibrar(int patron);
bool mando_bp32_emparejando(void);
uint32_t mando_bp32_gap_ventana_ms(void);
uint32_t mando_bp32_gap_total_ms(void);
void mando_bp32_poner_mac(const uint8_t mac[6], bool valida);
bool mando_bp32_mac_pendiente(uint8_t mac[6]);
void mando_bp32_mac_grabada(void);
bool mando_bp32_borrado_pendiente(void);
void mando_bp32_borrado_hecho(void);
/* Eventos para la consola (los imprime vega_mando, md_eventos, desde la tarea de informe) */
enum { ME_NADA = 0, ME_CONECTADO, ME_DESCONECTADO, ME_EMPAREJADO, ME_EMPAREJAR_ABRE, ME_EMPAREJAR_NADIE,
       ME_OLVIDADO, ME_RECHAZADO };
int mando_bp32_evento(uint8_t mac[6]);

void mando_matar(void);

#ifdef __cplusplus
}
#endif

/*
 * VEGA · mando/mando_bp32.h — interfaz del enlace BLE con el mando (fichero C)
 *
 * Todas las funciones se pueden llamar desde cualquier tarea: lo que toca el Bluetooth se
 * pide al hilo BLE y este lo hace en su turno.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bits de mando_foto_t.botones */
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

/* Lo ultimo que ha mandado el mando */
typedef struct {
    int32_t  ax, ay;                 /* stick izquierdo, sin escalar (lo que da Bluepad32) */
    uint16_t botones;
    uint8_t  bateria;
    int64_t  t_us;                   /* hora del ultimo informe (0 = ninguno) */
    uint32_t n;                      /* informes recibidos */
} mando_foto_t;

/* ---- Arranque y lectura ---- */
void mando_bp32_arrancar(void);                  /* crea la tarea BLE */
void mando_bp32_foto(mando_foto_t *f);
bool mando_bp32_enlazado(void);
/* ---- Emparejar, olvidar, vibrar ---- */
void mando_bp32_emparejar(void);                 /* tecla #: 60 s para emparejar uno nuevo */
void mando_bp32_olvidar(void);                   /* tecla $ */
void mando_bp32_vibrar(int patron);              /* MV_* */
bool mando_bp32_emparejando(void);
/* ---- Huecos entre informes (linea C) ---- */
uint32_t mando_bp32_gap_ventana_ms(void);
uint32_t mando_bp32_gap_total_ms(void);
/* ---- Direccion del mando: el hilo BLE no graba la NVS; lo marca y lo graba vega_mando ---- */
void mando_bp32_poner_mac(const uint8_t mac[6], bool valida);
bool mando_bp32_mac_pendiente(uint8_t mac[6]);
void mando_bp32_mac_grabada(void);
bool mando_bp32_borrado_pendiente(void);
void mando_bp32_borrado_hecho(void);
/* Eventos para la consola (los imprime vega_mando, md_eventos, desde la tarea de informe) */
enum { ME_NADA = 0, ME_CONECTADO, ME_DESCONECTADO, ME_EMPAREJADO, ME_EMPAREJAR_ABRE, ME_EMPAREJAR_NADIE,
       ME_OLVIDADO, ME_RECHAZADO };
int mando_bp32_evento(uint8_t mac[6]);

/* La define vega_mando.cpp: el hilo BLE la llama al ver LB + RB */
void mando_matar(void);

#ifdef __cplusplus
}
#endif

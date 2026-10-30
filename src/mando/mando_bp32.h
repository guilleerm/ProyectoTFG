/* =============================================================================
 *  mando_bp32.h  —  (FASE 20) Mando de Xbox Series (modelo 1914) por BLE
 * -----------------------------------------------------------------------------
 *  Interfaz en C entre la plataforma propia de Bluepad32 (mando_bp32.c, que
 *  corre en el hilo de BTstack, nucleo 1) y el programa del robot (main.cpp).
 *  Diseno: _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md.
 *
 *  Reglas:
 *   - El mando solo DEJA una foto (ejes, botones, hora). Quien decide que hacer
 *     con ella es main.cpp: el lazo mira la hora de la foto para decidir si el
 *     enlace se ha perdido, asi que no depende de que el hilo BLE siga vivo.
 *   - La unica accion que el hilo BLE hace por su cuenta es MATAR (LB + RB a la
 *     vez): llama a mando_matar(), que baja los EN de los drivers como ESPACIO.
 *   - Las funciones uni_* solo se llaman desde el hilo de BTstack; las peticiones
 *     de otras tareas (emparejar, olvidar, vibrar) se encolan a ese hilo.
 * ============================================================================= */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Botones que usa el robot (bits propios, independientes de Bluepad32) */
#define MB_A      (1u << 0)
#define MB_B      (1u << 1)
#define MB_X      (1u << 2)
#define MB_Y      (1u << 3)
#define MB_LB     (1u << 4)
#define MB_RB     (1u << 5)
#define MB_ARRIBA (1u << 6)   /* cruceta */
#define MB_ABAJO  (1u << 7)

/* Patrones de vibracion (corta 150 ms, larga 600 ms, separacion 150 ms) */
enum {
    MV_CORTA1 = 1,   /* conectado / tope 0,05 */
    MV_CORTA2,       /* emparejado / tope 0,10 */
    MV_CORTA3,       /* stick no centrado: ignorado */
    MV_LARGA1,       /* corte o matar */
    MV_LARGA3,       /* auto-arranque ABORTADO */
};

typedef struct {
    int32_t  ax, ay;      /* stick izquierdo, -512..511 (Bluepad32): ay < 0 = adelante, ax < 0 = izquierda */
    uint16_t botones;     /* MB_* */
    uint8_t  bateria;     /* 0 = no disponible, 1 = vacia, 255 = llena */
    int64_t  t_us;        /* esp_timer de la ultima foto (0 = nunca) */
    uint32_t n;           /* informes recibidos desde el arranque */
} mando_foto_t;

/* Crea la tarea BLE (nucleo 1). No vuelve a llamarse. */
void mando_bp32_arrancar(void);
/* Copia la ultima foto (bajo un portMUX propio). */
void mando_bp32_foto(mando_foto_t *f);
/* true entre on_device_ready aceptado y la desconexion. */
bool mando_bp32_enlazado(void);
/* Ventana de emparejamiento de 60 s / olvidar el mando / vibrar. Se encolan al hilo BLE. */
void mando_bp32_emparejar(void);
void mando_bp32_olvidar(void);
void mando_bp32_vibrar(int patron);
bool mando_bp32_emparejando(void);
/* Hueco maximo entre informes del mando (ms): en la ventana (y la reinicia) y desde el arranque. */
uint32_t mando_bp32_gap_ventana_ms(void);
uint32_t mando_bp32_gap_total_ms(void);
/* Direccion del mando emparejado (la pone main.cpp al arrancar, leida de la NVS). */
void mando_bp32_poner_mac(const uint8_t mac[6], bool valida);
/* Si hay una direccion nueva sin grabar (emparejamiento), la copia y devuelve true.
 * main.cpp la graba en la NVS SOLO con los motores sin par y luego llama a _grabada(). */
bool mando_bp32_mac_pendiente(uint8_t mac[6]);
void mando_bp32_mac_grabada(void);
/* Olvido pedido: main.cpp borra la clave de la NVS (motores sin par) y llama a _borrada(). */
bool mando_bp32_borrado_pendiente(void);
void mando_bp32_borrado_hecho(void);
/* Eventos para la consola (los imprime main.cpp desde la tarea de informe). */
enum { ME_NADA = 0, ME_CONECTADO, ME_DESCONECTADO, ME_EMPAREJADO, ME_EMPAREJAR_ABRE, ME_EMPAREJAR_NADIE,
       ME_OLVIDADO, ME_RECHAZADO };
int mando_bp32_evento(uint8_t mac[6]);

/* --- Implementadas en main.cpp --- */
void mando_matar(void);             /* EN a 0 (como ESPACIO) + ORD_PARAR */

#ifdef __cplusplus
}
#endif

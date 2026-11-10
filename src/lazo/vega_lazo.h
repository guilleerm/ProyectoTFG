#pragma once
/*
 * VEGA · lazo/vega_lazo.h — interfaz del lazo para el resto del programa
 *
 * Los demas modulos no tocan los motores: le mandan ordenes al lazo con enviar() y el lazo
 * las ejecuta en su tarea. Lo demas son tres cuentas que la consola tambien necesita.
 */
#include <stdint.h>
#include <stdbool.h>
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"

/* ---- Arranque y tareas ---- */
void vega_lazo_iniciar(vega_estado_t *e);
void tarea_lazo(void *arg);                  /* la vuelta de control (nucleo 0) */
void tarea_perro(void *arg);                 /* corta si el lazo se para con la ley mandando */

/* ---- Ordenes ---- */
void enviar(orden_t o);                      /* mete una orden en la cola del lazo */

/* ---- Cuentas que tambien usa la consola ---- */
float pos_kxd_actual(void);                  /* Kxd en vigor, gr/(cm/s) */
float pos_kxd_como_kv(void);                 /* lo mismo visto como un Kv sobre la rueda */
float alt_theta_L(int us);                   /* angulo de la pata L (gr) para un pulso */

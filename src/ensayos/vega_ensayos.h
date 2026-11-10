#pragma once
/*
 * VEGA · ensayos/vega_ensayos.h — interfaz de las pruebas de banco
 *
 * Para el lazo: las ordenes de cada ensayo y los pasos que corren en su vuelta.
 * Para la consola: las teclas u y P, que corren en la tarea de informe.
 */
#include <stdint.h>
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_ensayos_iniciar(vega_estado_t *e);

/* ---- Ensayo de arranque ---- */
bool arr_usa(int i);                         /* si el motor i esta en el ensayo */
void arr_acabar(uint8_t motivo);             /* acaba la serie (tambien al parar o cortar) */
void arr_pasada(int64_t ahora);              /* cada vuelta, entre eq_ley y loopFOC */

/* ---- Ordenes (las llama aplicar_orden en la tarea del lazo) ---- */
void orden_arr(int est);                     /* M */
void orden_bloqueo(orden_t o, int est);      /* 1 / 2 */
void orden_ensayo(int est);                  /* b */
void orden_obj(int est);                     /* a */
void orden_escalon_uq(orden_t o, int est, int64_t *t_pico_us);   /* + / - */
void orden_periodo(int est);                 /* t */
void orden_vigilante(void);                  /* z */
void orden_eq_pulso(void);                   /* T */
void orden_p_vel(orden_t o, int est);        /* p / o */

/* ---- Pasos dentro de la vuelta del lazo ---- */
void lazo_bloqueo(int64_t t0);
void lazo_ensayo_10min(int64_t t0);
void ley_pulso_pasada(int64_t ahora, float err_gr, float u);

/* ---- Teclas u y P (tarea de informe) ---- */
void ens_captura_tecla(void);
void ens_captura_tick(const imu_robot_t &r);
void ens_panico_tecla(void);

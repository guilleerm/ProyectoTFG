#pragma once
/* VEGA ensayos: interfaz para el lazo (ordenes de ensayo y pasos que corren en la vuelta)
   y para la consola (teclas u y P, que corren en la tarea de informe). */
#include <stdint.h>
#include "vega_tipos.h"
#include "vega_estado.h"

void vega_ensayos_iniciar(vega_estado_t *e);
bool arr_usa(int i);
void arr_acabar(uint8_t motivo);
void arr_pasada(int64_t ahora);
void orden_arr(int est);
void orden_bloqueo(orden_t o, int est);
void orden_ensayo(int est);
void orden_obj(int est);
void orden_escalon_uq(orden_t o, int est, int64_t *t_pico_us);
void orden_periodo(int est);
void orden_vigilante(void);
void orden_eq_pulso(void);
void orden_p_vel(orden_t o, int est);
void lazo_bloqueo(int64_t t0);
void lazo_ensayo_10min(int64_t t0);
void ley_pulso_pasada(int64_t ahora, float err_gr, float u);

/* Teclas u y P (tarea de informe) */
void ens_captura_tecla(void);
void ens_captura_tick(const imu_robot_t &r);
void ens_panico_tecla(void);

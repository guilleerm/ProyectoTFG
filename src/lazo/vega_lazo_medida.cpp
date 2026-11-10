/*
 * VEGA · lazo/vega_lazo_medida.cpp — lo que el lazo apunta para la consola
 *
 * El lazo no imprime; va apuntando medidas en E y avisa cuando hay algo que contar. Aqui estan
 * esos apuntes, todos llamados desde la tarea del lazo (dentro de eq_ley o al cerrar):
 *   1. Seguimiento EQ POS: que tal sigue el robot un escalon de posicion (E) o un pulso (T).
 *   2. Seguimiento EQ GIRO: un escalon de rumbo, en dos fases: el escalon y el sostenido.
 *   3. Seguimiento EQ ALT: un cambio de postura (rampa, y despues hasta que se asienta) o
 *      los 30 s quieto de la tecla =.
 *   4. Ventanas EQ: estadisticas de cada pasada del equilibrio (linea EQ cada segundo y EQ FIN).
 *
 * Cada seguimiento tiene un estado (0 = ninguno, 1, 2... = su fase). Al acabar, se copia bajo
 * mux_lazo y se manda un aviso: la tarea de informe lee la copia y la imprime.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_imu.h"
#include "vega_lazo.h"
#include "vega_lazo_interno.h"

static vega_estado_t *E = NULL;

static void gir_publicar(int que, bool interrumpido, uint8_t motivo);
static void alt_seg_publicar(int que, bool interrumpido, uint8_t motivo);

/* ======================================================================================
 * 1. Seguimiento EQ POS
 * ====================================================================================== */

/* Empieza un seguimiento: tipo 0 = escalon de posicion (E), 1 = pulso (T, pulso_k = su numero) */
void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm)
{
    E->pos.seg.k++;
    E->pos.seg.tipo = tipo;
    E->pos.seg.pulso_k = pulso_k;
    E->pos.seg.t0_us = ahora;
    E->pos.seg.t_entrada_s = (float)(ahora - E->eq.t0_us) / US_POR_S;
    E->pos.seg.x0_cm = x_cm;
    E->pos.seg.xref_cm = xref_cm;
    E->pos.seg.dir = (xref_cm >= x_cm) ? 1.0f : -1.0f;
    E->pos.seg.t_llega_s = -1.0f;
    E->pos.seg.sobrepaso_cm = 0.0f;
    E->pos.seg.dx_max_cm = 0.0f;
    E->pos.seg.t_dx_max_s = 0.0f;
    E->pos.seg.dx_tras_cm = 0.0f;
    E->pos.seg.t_fuera_s = -1.0f;
    E->pos.seg.dx_fin_cm = x_cm - xref_cm;
    E->pos.seg.dur_s = 0.0f;
    E->pos.seg.interrumpido = false;
    E->pos.seg.motivo_fin = 0;
    E->pos.seg.kx = EQ_KX[E->pos.kx_idx];
    E->pos.seg.kxd = pos_kxd_actual();
    E->pos.seg.signo = E->pos.signo;
    E->pos.seg.pos_on = E->pos.on;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->pos.seg.estado = 1;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Cierra el seguimiento y lo pasa a la tarea de informe (SOLO el lazo) */
void seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->pos.seg.estado != 1) return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->pos.seg.interrumpido = interrumpido;
    E->pos.seg.motivo_fin = motivo;
    E->pos.seg.estado = 2;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_EQ_POS_FIN, -1, 0, 0.0f);
}

/* Una pasada del seguimiento (SOLO el lazo, con la x de esta pasada). Escalon: apunta cuando llega
   (a menos de EQ_SEG_LLEGA_CM), el sobrepaso y lo que se mueve despues; acaba EQ_SEG_QUEDA_S tras
   llegar, o a los EQ_SEG_NO_LLEGA_S si no llega. Pulso: acaba a los EQ_SEG_PULSO_S. */
void seg_pasada(int64_t ahora, float x_cm)
{
    if (E->pos.seg.estado != 1) return;
    const float t = (float)(ahora - E->pos.seg.t0_us) / US_POR_S;
    const float dx = x_cm - E->pos.seg.xref_cm;
    const float adx = fabsf(dx);
    E->pos.seg.dur_s = t;
    E->pos.seg.dx_fin_cm = dx;
    if (adx > E->pos.seg.dx_max_cm) { E->pos.seg.dx_max_cm = adx; E->pos.seg.t_dx_max_s = t; }
    if (adx > EQ_SEG_DENTRO_CM) E->pos.seg.t_fuera_s = t;
    if (E->pos.seg.tipo == 0) {
        const float pasa = E->pos.seg.dir * dx;
        if (pasa > E->pos.seg.sobrepaso_cm) E->pos.seg.sobrepaso_cm = pasa;
        if (E->pos.seg.t_llega_s < 0.0f && adx <= EQ_SEG_LLEGA_CM) E->pos.seg.t_llega_s = t;
        if (E->pos.seg.t_llega_s >= 0.0f && adx > E->pos.seg.dx_tras_cm) E->pos.seg.dx_tras_cm = adx;
        const bool fin = (E->pos.seg.t_llega_s >= 0.0f) ? (t >= E->pos.seg.t_llega_s + EQ_SEG_QUEDA_S) : (t >= EQ_SEG_NO_LLEGA_S);
        if (fin) seg_cerrar(false, 0);
    } else {
        if (t >= EQ_SEG_PULSO_S) seg_cerrar(false, 0);
    }
}

/* ======================================================================================
 * 2. Seguimiento EQ GIRO
 * ====================================================================================== */

/* Empieza el seguimiento de un escalon de rumbo (del desfase off_de al off_a, en gr) */
void gir_empezar(int64_t ahora, int off_de, int off_a, float psi)
{
    const uint32_t k = E->giro.seg.k + 1;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset((void *)&E->giro.seg, 0, sizeof(E->giro.seg));
    E->giro.seg.k = k;
    E->giro.seg.t0_us = ahora;
    E->giro.seg.t_entrada_s = (float)(ahora - E->eq.t0_us) / US_POR_S;
    E->giro.seg.off_de = off_de;
    E->giro.seg.off_a = off_a;
    E->giro.seg.escalon_gr = (float)(off_a - off_de);
    E->giro.seg.dir = (off_a >= off_de) ? 1.0f : -1.0f;
    E->giro.seg.t_llega_s = -1.0f;
    E->giro.seg.psi_ant = psi;
    E->giro.seg.kpsi = EQ_GIRO_KPSI[E->giro.kpsi_idx];
    E->giro.seg.kr = EQ_GIRO_KR[E->giro.kr_idx];
    E->giro.seg.fuente = E->giro.fuente_vigor;
    E->giro.seg.estado = 1;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Copia el registro para la tarea de informe y avisa: que = 1 la linea del escalon, 2 la del sostenido */
static void gir_publicar(int que, bool interrumpido, uint8_t motivo)
{
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->giro.seg.interrumpido = interrumpido;
    E->giro.seg.motivo_fin = motivo;
    if (que == 1) E->giro.seg_esc = E->giro.seg;
    else          E->giro.seg_sos = E->giro.seg;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(que == 1 ? AV_EQ_GIRO_ESC : AV_EQ_GIRO_SOS, -1, 0, 0.0f);
}

/* Cierra el seguimiento en curso (otra referencia, q, ESPACIO o un corte) */
void gir_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->giro.seg.estado == 1)      gir_publicar(1, interrumpido, motivo);
    else if (E->giro.seg.estado == 2) gir_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->giro.seg.estado = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Una pasada del seguimiento del rumbo. Fase 1 (escalon, EQ_GIRO_FASE1_S): llegada, sobrepaso,
   picos de error, u y u_giro. Fase 2 (sostenido, hasta EQ_GIRO_FASE2_S): media y dispersion del
   error de rumbo. Cada fase se publica en su linea. */
void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug,
                       bool sat, bool tope, bool presu, float dx)
{
    if (E->giro.seg.estado == 0) return;
    const float t = (float)(ahora - E->giro.seg.t0_us) / US_POR_S;
    const float ae = fabsf(e);
    E->giro.seg.dur_s = t;
    E->giro.seg.e_fin = e;
    if (fabsf(psi - E->giro.seg.psi_ant) > MEDIA_VUELTA_GR) E->giro.seg.cruza180 = true;
    E->giro.seg.psi_ant = psi;
    if (E->giro.seg.estado == 1) {
        E->giro.seg.n1++;
        E->giro.seg.p2_1 += err * err;
        if (fabsf(err) > E->giro.seg.pmax_1) E->giro.seg.pmax_1 = fabsf(err);
        if (fabsf(u) > E->giro.seg.umax_1) E->giro.seg.umax_1 = fabsf(u);
        if (fabsf(ug) > E->giro.seg.ugmax_1) E->giro.seg.ugmax_1 = fabsf(ug);
        if (sat) E->giro.seg.sat1++;
        if (tope) E->giro.seg.tope1++;
        if (presu) E->giro.seg.presu1++;
        if (fabsf(dx) > E->giro.seg.dx_max_1) E->giro.seg.dx_max_1 = fabsf(dx);
        const float pasa = E->giro.seg.dir * e;
        if (pasa > E->giro.seg.sobrepaso_gr) E->giro.seg.sobrepaso_gr = pasa;
        if (E->giro.seg.t_llega_s < 0.0f && ae <= EQ_GIRO_LLEGA_GR) E->giro.seg.t_llega_s = t;
        if (ae > EQ_GIRO_LLEGA_GR) E->giro.seg.t_fuera_s = t;
        if (t >= EQ_GIRO_FASE1_S) {
            gir_publicar(1, false, 0);
            portENTER_CRITICAL(&E->sync.mux_lazo);
            E->giro.seg.estado = 2;
            portEXIT_CRITICAL(&E->sync.mux_lazo);
        }
    } else {
        E->giro.seg.n2++;
        E->giro.seg.e2_sum += e;
        E->giro.seg.e2_sum2 += e * e;
        if (ae > E->giro.seg.e2_max) E->giro.seg.e2_max = ae;
        E->giro.seg.p2_2 += err * err;
        if (sat) E->giro.seg.sat2++;
        if (presu) E->giro.seg.presu2++;
        if (fabsf(dx) > E->giro.seg.dx_max_2) E->giro.seg.dx_max_2 = fabsf(dx);
        if (t >= EQ_GIRO_FASE2_S) gir_cerrar(false, 0);
    }
}

/* ======================================================================================
 * 3. Seguimiento EQ ALT
 * ====================================================================================== */

/* Copia el seguimiento para la tarea de informe y avisa: que = 1 la linea del cambio, 2 la del quieto */
static void alt_seg_publicar(int que, bool interrumpido, uint8_t motivo)
{
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->alt.seg.interrumpido = interrumpido;
    E->alt.seg.motivo_fin = motivo;
    if (que == 1) E->alt.seg_cambio = E->alt.seg;
    else          E->alt.seg_quieto = E->alt.seg;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(que == 1 ? AV_ALT_CAMBIO : AV_ALT_QUIETO, -1, 0, 0.0f);
}

/* Cierra el seguimiento en curso (otra postura, q, ESPACIO o un corte) */
void alt_seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2) alt_seg_publicar(1, interrumpido, motivo);
    else if (E->alt.seg.estado == 3)               alt_seg_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->alt.seg.estado = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Abre un seguimiento: tipo 0 = un cambio de postura (empieza en la rampa), 1 = 30 s quieto (=) */
void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur)
{
    const uint32_t k = E->alt.seg.k + 1;
    eq_imu_t f;
    eq_foto(&f);
    const float base = alt_base_actual();
    const float kd = E->eq.kd_v;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset((void *)&E->alt.seg, 0, sizeof(E->alt.seg));
    E->alt.seg.k = k;
    E->alt.seg.tipo = tipo;
    E->alt.seg.de = de;
    E->alt.seg.a = a;
    E->alt.seg.modo_tabla = E->alt.tabla_modo;
    E->alt.seg.dur_rampa_s = dur;
    E->alt.seg.t0_us = ahora;
    E->alt.seg.t_entrada_s = (float)(ahora - E->eq.t0_us) / US_POR_S;
    E->alt.seg.th0_antes = E->alt.seg.th0_desp = base;
    E->alt.seg.kd_antes = E->alt.seg.kd_desp = kd;
    E->alt.seg.t_fuera_s = -1.0f;
    E->alt.seg.pitch_ini = E->alt.seg.pitch_fin = f.pitch_gr;
    E->alt.seg.roll_ini = E->alt.seg.roll_min = E->alt.seg.roll_max = E->alt.seg.roll_fin = f.roll_gr;
    if (tipo == 1) { E->alt.seg.t_q0_us = ahora; E->alt.seg.estado = 3; }
    else           { E->alt.seg.estado = 1; }
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    if (tipo == 1) avisar(AV_ALT_QUIETO_INI, -1, 0, 0.0f);
}

/* Una pasada del seguimiento (dentro de eq_ley, despues de la ley). Estados:
   1 = rampa en marcha; 2 = rampa acabada, hasta ALT_FASE1_S (cuanto tarda en asentarse);
   3 = quieto, hasta ALT_QUIETO_S (error, deriva y roll medios). */
void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx)
{
    if (E->alt.seg.estado == 0) return;
    const float ae = fabsf(err);
    if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2) {
        E->alt.seg.n1++;
        if (sat) E->alt.seg.sat1++;
        if (fabsf(u) > E->alt.seg.u_max) E->alt.seg.u_max = fabsf(u);
        if (fabsf(dx) > E->alt.seg.dx_max_1) E->alt.seg.dx_max_1 = fabsf(dx);
        E->alt.seg.dx_fin = dx;
        if (roll < E->alt.seg.roll_min) E->alt.seg.roll_min = roll;
        if (roll > E->alt.seg.roll_max) E->alt.seg.roll_max = roll;
        const float dr = fabsf(roll - E->alt.seg.roll_ini);
        if (dr > E->alt.seg.droll_max) E->alt.seg.droll_max = dr;
        E->alt.seg.roll_fin = roll;
        E->alt.seg.pitch_fin = pitch;
        if (E->alt.seg.estado == 1) {
            if (ae > E->alt.seg.err_max_r) E->alt.seg.err_max_r = ae;
            if (E->alt.rampa.llego || !E->alt.rampa.activo) {
                E->alt.seg.t_fin_us = ahora;
                E->alt.seg.dur_rampa_s = (float)(ahora - E->alt.seg.t0_us) / US_POR_S;
                E->alt.seg.th0_desp = alt_base_actual();
                E->alt.seg.kd_desp = E->eq.kd_v;
                portENTER_CRITICAL(&E->sync.mux_lazo);
                E->alt.seg.estado = 2;
                portEXIT_CRITICAL(&E->sync.mux_lazo);
            }
        } else {
            if (ae > E->alt.seg.err_max_t) E->alt.seg.err_max_t = ae;
            const float t = (float)(ahora - E->alt.seg.t_fin_us) / US_POR_S;
            if (ae > ALT_ASIENTA_GR) E->alt.seg.t_fuera_s = t;
            if (t >= ALT_FASE1_S) {
                alt_seg_publicar(1, false, 0);
                portENTER_CRITICAL(&E->sync.mux_lazo);
                E->alt.seg.estado = 3;
                E->alt.seg.t_q0_us = ahora;
                portEXIT_CRITICAL(&E->sync.mux_lazo);
            }
        }
    } else {
        E->alt.seg.n3++;
        if (sat) E->alt.seg.sat3++;
        E->alt.seg.e3_sum2 += err * err;
        if (ae > E->alt.seg.e3_max) E->alt.seg.e3_max = ae;
        if (fabsf(dx) > E->alt.seg.dx3_max) E->alt.seg.dx3_max = fabsf(dx);
        E->alt.seg.dx3_sum2 += dx * dx;
        E->alt.seg.roll3_sum += roll;
        E->alt.seg.dur_q_s = (float)(ahora - E->alt.seg.t_q0_us) / US_POR_S;
        if (E->alt.seg.dur_q_s >= ALT_QUIETO_S) alt_seg_cerrar(false, 0);
    }
}

/* ======================================================================================
 * 4. Ventanas EQ
 * ====================================================================================== */

/* Suma una pasada a una ventana de estadisticas del equilibrio: minimos, maximos y sumas
   (de las sumas salen medias y rms al imprimir). Se usa para la ventana de 1 s y para la sesion */
void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc)
{
    if (v->n == 0) {
        v->err_min = v->err_max = p->err_gr;
        v->gy_min  = v->gy_max  = p->gy;
        v->u_min   = v->u_max   = p->u;
    } else {
        if (p->err_gr < v->err_min) v->err_min = p->err_gr;
        if (p->err_gr > v->err_max) v->err_max = p->err_gr;
        if (p->gy < v->gy_min) v->gy_min = p->gy;
        if (p->gy > v->gy_max) v->gy_max = p->gy;
        if (p->u < v->u_min) v->u_min = p->u;
        if (p->u > v->u_max) v->u_max = p->u;
    }
    if (v->n == 0 || p->ug < v->ug_min) v->ug_min = p->ug;
    if (v->n == 0 || p->ug > v->ug_max) v->ug_max = p->ug;
    v->n++;
    v->err_sum += p->err_gr;  v->err_sum2 += p->err_gr * p->err_gr;
    v->gy_sum  += p->gy;
    v->u_sum   += p->u;       v->u_sum2   += p->u * p->u;
    if (p->sat)   v->n_sat++;
    if (p->cruce) v->cruces++;
    v->ws_sum += p->ws;
    for (int i = 0; i < 2; i++) {
        v->av[i] = p->av_gr[i];
        if (fabsf(p->av_gr[i]) > v->av_max[i]) v->av_max[i] = fabsf(p->av_gr[i]);
    }
    if (p->edad_us > v->edad_max_us) v->edad_max_us = p->edad_us;
    if (p->muestra_us > v->muestra_max_us) v->muestra_max_us = p->muestra_us;
    if (p->lat_us > v->lat_max_us) v->lat_max_us = p->lat_us;
    if (dt > v->dt_max)     v->dt_max = dt;
    if (calc > v->calc_max) v->calc_max = calc;
    v->techo = p->techo;
    v->x_cm = p->x_cm;
    v->xref_cm = p->xref_cm;
    const float dx = p->x_cm - p->xref_cm;
    if (fabsf(dx) > v->dx_max_cm) v->dx_max_cm = fabsf(dx);
    v->dx_sum2 += dx * dx;
    if (p->th0_tope) v->n_th0_tope++;
    v->uc_sum += p->ucomp;
    if (p->comp_activa) v->n_comp++;
    if (p->comp_cambio) v->comp_cambios++;
    v->psi = p->psi;
    v->ref = p->ref;
    v->e_psi = p->e_psi;
    if (fabsf(p->e_psi) > v->e_psi_max) v->e_psi_max = fabsf(p->e_psi);
    v->e_psi_sum2 += p->e_psi * p->e_psi;
    v->ug_sum2 += p->ug * p->ug;
    if (p->g_tope) v->n_gtope++;
    if (p->g_presu) v->n_gpresu++;
}

/* Recibe el estado compartido (desde app_main) */
void vega_lazo_medida_iniciar(vega_estado_t *e)
{
    E = e;
}

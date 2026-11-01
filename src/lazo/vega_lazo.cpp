/* VEGA lazo: la vuelta de control (ordenes, ley de equilibrio, posicion, giro, altura, cortes). */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_simplefoc.h"
extern "C" {
#include "bno08x_hal_spi.h"
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "mando_bp32.h"
#include "shtp.h"
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_lazo.h"

static const char *TAG = "robot";
static vega_estado_t *E = NULL;

/* Suma una pasada a una ventana (EQV o EQS) */
typedef struct {
    bool     hecha;
    float    err_gr, gy, u, ws, techo;
    float    av_gr[2];
    bool     sat, cruce;
    uint32_t edad_us;
    uint32_t muestra_us;
    uint32_t lat_us;
    float    x_cm, xref_cm;
    bool     th0_tope;            /* theta0 en su tope de 8 gr */
    float    ucomp;               /* u_comp de esta pasada (V) */
    bool     comp_activa;
    bool     comp_cambio;
    float    psi, ref, e_psi, gz, ug;   /* rumbo, referencia, error (gr), gz (rad/s), u_giro (V) */
    bool     g_tope, g_presu;     /* giro en su tope de 0,8 V / recortado por el presupuesto */
} eq_pasada_t;
static BLDCMotor *const MOT[2] = { vega_hw_motor(0), vega_hw_motor(1) };
static BLDCDriver3PWM *const DRV[2] = { vega_hw_driver(0), vega_hw_driver(1) };
static AS5600Seguro *const ENC[2] = { vega_hw_encoder(0), vega_hw_encoder(1) };
static BLDCMotor &motor1 = *vega_hw_motor(0);
static BLDCMotor &motor2 = *vega_hw_motor(1);
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor);
static float pos_kxd_critico(float kx_gr_cm);
static void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm);
static void seg_cerrar(bool interrumpido, uint8_t motivo);
static void seg_pasada(int64_t ahora, float x_cm);
static float envolver180(float a);
static void gir_empezar(int64_t ahora, int off_de, int off_a, float psi);
static void gir_publicar(int que, bool interrumpido, uint8_t motivo);
static void gir_cerrar(bool interrumpido, uint8_t motivo);
static void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug, bool sat, bool tope, bool presu, float dx);
static int alt_destino(int sube);
static float alt_base_actual(void);
static void alt_fijar_base(float b);
static void alt_rampa_empezar(int a, int64_t ahora);
static void alt_rampa_pasada(int64_t ahora);
static void alt_rampa_parar(uint8_t motivo);
static void alt_seg_publicar(int que, bool interrumpido, uint8_t motivo);
static void alt_seg_cerrar(bool interrumpido, uint8_t motivo);
static void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur);
static void alt_aplicar_tabla(void);
static void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx);
static void eq_cerrar(uint8_t motivo);
static void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc);
static inline bool arr_usa(int i);
static float arr_angulo(void);
static float arr_vel(void);
static void arr_mandar(float u);
static void arr_acabar(uint8_t motivo);
static void arr_cerrar_rampa(float phi);
static void arr_pasada(int64_t ahora);
static void parar_todo(void);
static void cortar(int m, corte_t motivo, float valor);
static void eq_ley(int64_t ahora, eq_pasada_t *p);
static uint8_t eq_entrar(int est, float *valor);
static void eq_r_revisar(int64_t ahora);
static void eq_e_muestrear(int64_t ahora);
static void arrancar_produccion(void);
static void calibrar(int m);
static void linealidad(int m);
static void medir_tabla(int m);
static void aplicar_orden(orden_t o, int64_t *t_pico_us);

/* Consola para los mensajes de la libreria */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { vigilar(c); return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { for (size_t k = 0; k < n; k++) vigilar(b[k]); return fwrite(b, 1, n, stdout); }

    volatile bool pp_fallo = false;

private:
    void vigilar(uint8_t c)
    {
        static const char PATRON[] = "PP check: fail";
        if (c == (uint8_t)PATRON[pos]) {
            pos++;
            if (PATRON[pos] == '\0') { pp_fallo = true; pos = 0; }
        } else {
            pos = (c == (uint8_t)PATRON[0]) ? 1 : 0;
        }
    }
    size_t pos = 0;
};
static ConsolaUSB consola;
static volatile int64_t g_ensayo_t0_us = 0;

/* Posicion de cada eje al cerrar el lazo (rad) */
static float g_base[2] = { 0.0f, 0.0f };
static volatile bool  g_md_enlace_lazo = false;
static float   s_md_psi_gr = 0.0f;
static float   s_md_epsi_prev = 0.0f;
static int64_t s_md_ult_us = 0;
static int64_t s_md_seg_desde_us = 0;        /* SOLO el lazo: desde cuando |dx| > 25 cm */
static bool           s_eq_sesion = false;
static volatile int   g_eq_kd_idx = EQ_KD_INICIAL;
static uint32_t       s_giro_off_visto = 0;
static int            s_giro_off = 0;
static bool           s_giro_ini = false;
static float          s_giro_psi0 = 0.0f;           /* SOLO el lazo: rumbo de entrada (gr) */
static float          s_giro_e_min = 0.0f;
static int64_t        s_giro_corte_desde_us = 0;
static uint32_t       s_pos_ref_visto = 0;
static uint32_t       s_pos_esc_visto = 0;
static int64_t        s_pos_v_ult_us = 0;
static int64_t        s_pos_i_ult_us = 0;
static volatile uint8_t g_pos_aviso_motivo = 0;
static int64_t        s_eq_trim_ult_us = 0;
static volatile int   g_eq_dir_r[2] = { EQ_SIGNO_DIR_INICIAL[0], EQ_SIGNO_DIR_INICIAL[1] };
static int            s_f17_lado = 0;
static float          s_f17_phi[F17_VEL_PASADAS + 1];   /* SOLO el lazo: angulo medio de rueda (rad, + adelante) */
static int64_t        s_f17_t[F17_VEL_PASADAS + 1];
static int            s_f17_n = 0;
static int            s_f17_i = 0;
static float          s_f17_pitch0_gr = 0.0f;
static bool           s_f17_pitch0_ok = false;
static float          g_eq_pos0[2] = { 0.0f, 0.0f };/* shaft_angle de cada rueda al entrar (rad) */
static volatile int64_t g_eq_caida_desde_us = 0;    /* desde cuando |pitch - theta0| > 20 gr (0 = no) */
static volatile int64_t g_eq_sat_desde_us = 0;      /* desde cuando |u_avance| >= 0,98 x 2,8 V (0 = no) */
static int            s_eq_cruce_lado = 0;          /* SOLO el lazo: -1 / +1 = lado del ultimo error fuera de la histeresis */
static volatile int   g_perro_pend = 0;
static eqv_t EQS;

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor)
{
    aviso_t a;
    a.cod    = (uint8_t)cod;
    a.motor  = (int8_t)motor;
    a.motivo = motivo;
    a.valor  = valor;
    (void)xQueueSend(E->sync.q_aviso, &a, 0);
}

/* Kxd critico del modelo de masa puntual para un Kx dado */
static float pos_kxd_critico(float kx_gr_cm)
{
    const float kx_si = kx_gr_cm / RAD_A_GRADOS * CM_POR_M;          /* rad/m */
    const float kxd_si = 2.0f * sqrtf(kx_si / EQ_G_MS2);            /* rad/(m/s) */
    return kxd_si * RAD_A_GRADOS / CM_POR_M;                          /* gr/(cm/s) */
}

/* Kxd en vigor (gr/(cm/s)) */
float pos_kxd_actual(void)
{
    return EQ_KXD_FACTOR[E->pos.kxd_idx] * pos_kxd_critico(EQ_KX[E->pos.kx_idx]);
}

/* Lo que Kxd anade a la u, visto como un Kv sobre la rueda: u += Kp x Kxd x r x wrel */
float pos_kxd_como_kv(void)
{
    const float kxd_si = pos_kxd_actual() / RAD_A_GRADOS * CM_POR_M;  /* rad/(m/s) */
    return EQ_KP[E->eq.kp_idx] * kxd_si * EQ_RUEDA_R_M;
}

/* Empieza un seguimiento */
static void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm)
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
static void seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->pos.seg.estado != 1) return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->pos.seg.interrumpido = interrumpido;
    E->pos.seg.motivo_fin = motivo;
    E->pos.seg.estado = 2;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_EQ_POS_FIN, -1, 0, 0.0f);
}

/* Una pasada del seguimiento (SOLO el lazo, con la x de esta pasada) */
static void seg_pasada(int64_t ahora, float x_cm)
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

/* Angulo llevado a (-180, 180] gr */
static float envolver180(float a)
{
    while (a > MEDIA_VUELTA_GR)   a -= VUELTA_GR;
    while (a <= -MEDIA_VUELTA_GR) a += VUELTA_GR;
    return a;
}

/* Empieza el seguimiento de un escalon de rumbo */
static void gir_empezar(int64_t ahora, int off_de, int off_a, float psi)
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
static void gir_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->giro.seg.estado == 1)      gir_publicar(1, interrumpido, motivo);
    else if (E->giro.seg.estado == 2) gir_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->giro.seg.estado = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Una pasada del seguimiento del rumbo */
static void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug,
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

/* theta calculado de la pata L para unos us: sirve para ordenar posturas */
float alt_theta_L(int us)
{
    return SERVO_ANCLA_THETA + ((float)us - SERVO_ANCLA_US) / ((float)SERVO_SIGNO[0] * SERVO_US_POR_GRADO[0]);
}

/* Postura de llegada de < (sube = 0) o > (sube = 1), o -1 si ya esta en ese extremo */
static int alt_destino(int sube)
{
    const int p = E->alt.post;
    if (p >= 0) {
        const int a = p + (sube ? 1 : -1);
        return (a >= 0 && a < ALT_N) ? a : -1;
    }
    const float th = alt_theta_L(E->servo.pata[0].actual_us);
    int mejor = -1;
    float dmejor = 1e9f;
    for (int q = 0; q < ALT_N; q++) {
        const float tq = alt_theta_L(ALT_US[q][0]);
        const float d = sube ? (th - tq) : (tq - th);
        if (d > ALT_MARGEN_POSTURA_GR && d < dmejor) { dmejor = d; mejor = q; }
    }
    return mejor;
}

/* Base del theta0 que esta mandando (gr): con el termino de posicion */
static float alt_base_actual(void)
{
    return E->pos.on ? (E->pos.th0_base + E->pos.int_gr) : E->eq.th0_gr;
}

/* Pone la base del theta0 (gr) */
static void alt_fijar_base(float b)
{
    if (E->pos.on) {
        E->pos.th0_base = b;
        E->pos.int_gr = 0.0f;
    } else {
        E->eq.th0_gr = b;
        E->eq.th0_ref = b;
    }
}

/* Empieza la rampa hacia la postura a */
static void alt_rampa_empezar(int a, int64_t ahora)
{
    float dmax = 0.0f;
    for (int i = 0; i < 2; i++) {
        E->alt.rampa.us0[i] = E->servo.pata[i].actual_us;
        E->alt.rampa.us1[i] = servo_us_limitado(i, ALT_US[a][i]);
        const float d = fabsf((float)(E->alt.rampa.us1[i] - E->alt.rampa.us0[i])) / SERVO_US_POR_GRADO[i];
        if (d > dmax) dmax = d;
        E->servo.pata[i].modo = SERVO_PARADO;
    }
    float dur = ALT_RAMPA_S[E->alt.rampa_idx] * dmax / ALT_RECORRIDO_GR;
    if (dur < ALT_RAMPA_MIN_S) dur = ALT_RAMPA_MIN_S;
    E->alt.rampa.k++;
    E->alt.rampa.t0_us  = ahora;
    E->alt.rampa.dur_s  = dur;
    E->alt.rampa.de     = E->alt.post;
    E->alt.rampa.a      = a;
    E->alt.rampa.lambda = 0.0f;
    E->alt.rampa.llego  = 0;
    E->alt.rampa.en_eq  = (s_eq_sesion && E->eq.on) ? 1 : 0;
    E->alt.rampa.activo = 1;
    E->alt.rampa_activa = 1;
    E->alt.lambda = 0.0f;
    E->alt.post = -1;
    avisar(AV_ALT_EMPIEZA, -1, (uint8_t)a, dur);
}

/* Cada pasada del lazo, en CUALQUIER estado: avanza la rampa */
static void alt_rampa_pasada(int64_t ahora)
{
    E->alt.rampa.llego = 0;
    if (!E->alt.rampa.activo) return;
    float lam = (float)(ahora - E->alt.rampa.t0_us) / (E->alt.rampa.dur_s * US_POR_S);
    if (lam < 0.0f) lam = 0.0f;
    if (lam > 1.0f) lam = 1.0f;
    E->alt.rampa.lambda = lam;
    E->alt.lambda = lam;
    for (int i = 0; i < 2; i++) {
        const int us = (int)lroundf((float)E->alt.rampa.us0[i] + lam * (float)(E->alt.rampa.us1[i] - E->alt.rampa.us0[i]));
        E->servo.pata[i].objetivo_us = us;
        E->servo.pata[i].actual_us   = us;
    }
    if (lam >= 1.0f) {
        E->alt.rampa.activo = 0;
        E->alt.rampa_activa = 0;
        E->alt.rampa.llego = 1;
        E->alt.post = E->alt.rampa.a;
        avisar(AV_ALT_LLEGA, -1, (uint8_t)E->alt.rampa.a, E->alt.rampa.dur_s);
    }
}

/* ESPACIO, q o un corte con la rampa en marcha: las patas se quedan sujetas donde estan */
static void alt_rampa_parar(uint8_t motivo)
{
    if (!E->alt.rampa.activo) return;
    E->alt.rampa.activo = 0;
    E->alt.rampa_activa = 0;
    for (int i = 0; i < 2; i++) E->servo.pata[i].objetivo_us = E->servo.pata[i].actual_us;
    E->alt.post = (E->alt.rampa.lambda <= 0.0f) ? E->alt.rampa.de : -1;
    avisar(AV_ALT_PARADA, -1, motivo, E->alt.rampa.lambda);
}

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
static void alt_seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2) alt_seg_publicar(1, interrumpido, motivo);
    else if (E->alt.seg.estado == 3)               alt_seg_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->alt.seg.estado = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Abre un seguimiento: tipo 0 = un cambio de postura (empieza en la rampa) */
static void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur)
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

static float s_alt_i_th0_0 = 0.0f;
static float s_alt_i_kd0 = ALT_KD_REF;

/* Dentro de eq_ley, antes del theta0 automatico y del termino de posicion */
static void alt_aplicar_tabla(void)
{
    if (!E->alt.rampa.en_eq || E->alt.rampa.a < 0) return;
    if (!E->alt.rampa.activo && !E->alt.rampa.llego) return;
    const int modo = E->alt.seg.modo_tabla;
    if (modo == ALT_TABLA_OFF) return;
    const int a = E->alt.rampa.a;
    const bool th_ok = E->alt.th0_n[a] > 0;
    const bool kd_ok = E->alt.kd_ok[a] != 0;
    if (modo == ALT_TABLA_INTERP) {
        const float lam = E->alt.rampa.lambda;
        if (th_ok) alt_fijar_base(s_alt_i_th0_0 + lam * (E->alt.th0[a] - s_alt_i_th0_0));
        if (kd_ok) E->eq.kd_v = s_alt_i_kd0 + lam * (E->alt.kd[a] - s_alt_i_kd0);
        if (!E->alt.rampa.llego) return;
        E->alt.av_th0_de = s_alt_i_th0_0;
        E->alt.av_kd_de = s_alt_i_kd0;
    } else {
        if (!E->alt.rampa.llego) return;
        E->alt.av_th0_de = alt_base_actual();
        E->alt.av_kd_de = E->eq.kd_v;
        if (th_ok) {
            E->alt.seg.salto_gr = E->alt.th0[a] - E->alt.av_th0_de;
            E->alt.seg.salto = true;
            alt_fijar_base(E->alt.th0[a]);
        }
        if (kd_ok) E->eq.kd_v = E->alt.kd[a];
    }
    E->alt.av_th0_a = alt_base_actual();
    E->alt.av_kd_a = E->eq.kd_v;
    E->alt.av_post = a;
    E->alt.av_th0_ok = th_ok ? 1 : 0;
    E->alt.av_kd_ok = kd_ok ? 1 : 0;
    avisar(AV_ALT_TABLA, -1, (uint8_t)modo, 0.0f);
}

/* Una pasada del seguimiento (dentro de eq_ley, despues de la ley) */
static void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx)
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

/* Cierra la sesion de equilibrio (SOLO desde la tarea del lazo) */
static void eq_cerrar(uint8_t motivo)
{
    E->eq.on = 0;
    s_eq_sesion = false;
    if (E->ensayos.pulso.estado == 1) {
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.pulso.interrumpido = true;
        E->ensayos.pulso.motivo_fin = motivo;
        E->ensayos.pulso.estado = 2;
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        avisar(AV_EQ_PULSO_FIN, -1, 0, 0.0f);
    }
    seg_cerrar(true, motivo);
    gir_cerrar(true, motivo);
    alt_seg_cerrar(true, motivo);
    alt_rampa_parar(motivo);
    const int64_t ahora = esp_timer_get_time();
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        m->controller = MotionControlType::angle;
        m->target = m->shaft_angle;
        m->PID_velocity.reset();
        m->P_angle.reset();
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
        g_base[i] = m->shaft_angle;
    }
    E->robot.escalon = ESCALON_CONTINUO;
    E->robot.obj_20 = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->medida.eq_fin.s      = EQS;
    E->medida.eq_fin.motivo = motivo;
    E->medida.eq_fin.dur_s  = (float)(ahora - E->eq.t0_us) / US_POR_S;
    E->medida.eq_fin.kp     = EQ_KP[E->eq.kp_idx];
    E->medida.eq_fin.kd     = E->eq.kd_v;
    E->medida.eq_fin.kv     = EQ_KV[E->eq.kv_idx];
    E->medida.eq_fin.th0    = E->eq.th0_gr;
    E->medida.eq_fin.pos_on = E->pos.on;
    E->medida.eq_fin.pos_signo = E->pos.signo;
    E->medida.eq_fin.pos_kx = EQ_KX[E->pos.kx_idx];
    E->medida.eq_fin.pos_kxd = pos_kxd_actual();
    E->medida.eq_fin.pos_th0_base = E->pos.th0_base;
    E->medida.eq_fin.comp_on = E->fric.comp_on;
    E->medida.eq_fin.uf      = E->fric.uf_v;
    E->medida.eq_fin.vel10   = E->fric.vel10;
    E->medida.eq_fin.giro_on = E->giro.on ? 1 : 0;
    E->medida.eq_fin.giro_fuente = E->giro.fuente_vigor;
    E->medida.eq_fin.kpsi    = EQ_GIRO_KPSI[E->giro.kpsi_idx];
    E->medida.eq_fin.kr      = EQ_GIRO_KR[E->giro.kr_idx];
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    if (E->pos.on) {
        E->eq.th0_gr = E->pos.th0_base;
        E->pos.on = 0;
    }
    avisar(AV_EQ_FIN, -1, motivo, E->medida.eq_fin.dur_s);
}

/* Suma una pasada a una ventana de estadisticas del equilibrio */
static void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc)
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
    v->gy_sum  += p->gy;      v->gy_sum2  += p->gy * p->gy;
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

/* Si el motor i participa en el ensayo de arranque */
static inline bool arr_usa(int i)
{
    return E->ensayos.arr.objetivo == ARR_OBJ_LAS_DOS || E->ensayos.arr.objetivo == ARR_OBJ_GIRO || E->ensayos.arr.objetivo == i;
}

/* Angulo de la(s) rueda(s) del ensayo (rad) */
static float arr_angulo(void)
{
    const float a0 = (float)E->eq.signo[0] * MOT[0]->shaft_angle;
    const float a1 = (float)E->eq.signo[1] * MOT[1]->shaft_angle;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC1) return a0;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC2) return a1;
    if (E->ensayos.arr.objetivo == ARR_OBJ_GIRO) return 0.5f * (a0 - a1);
    return 0.5f * (a0 + a1);
}

/* Velocidad de la(s) rueda(s) del ensayo (rad/s) */
static float arr_vel(void)
{
    const float w0 = (float)E->eq.signo[0] * MOT[0]->shaft_velocity;
    const float w1 = (float)E->eq.signo[1] * MOT[1]->shaft_velocity;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC1) return w0;
    if (E->ensayos.arr.objetivo == ARR_OBJ_FOC2) return w1;
    if (E->ensayos.arr.objetivo == ARR_OBJ_GIRO) return 0.5f * (w0 - w1);
    return 0.5f * (w0 + w1);
}

/* Uq de los motores del ensayo: u >= 0 y el sentido de la rampa en curso */
static void arr_mandar(float u)
{
    const float sentido = (E->ensayos.arr.k % 2 == 0) ? 1.0f : -1.0f;
    for (int i = 0; i < 2; i++) {
        const float lado = (E->ensayos.arr.objetivo == ARR_OBJ_GIRO && i == 1) ? -1.0f : 1.0f;
        if (arr_usa(i)) MOT[i]->target = (float)E->eq.signo[i] * sentido * lado * u;
    }
}

/* Acaba la serie: los motores del ensayo vuelven a modo angulo sujetando donde estan */
static void arr_acabar(uint8_t motivo)
{
    if (!E->ensayos.arr.activo) return;
    for (int i = 0; i < 2; i++) {
        if (!arr_usa(i)) continue;
        BLDCMotor *m = MOT[i];
        m->target = 0.0f;
        m->controller = MotionControlType::angle;
        m->target = m->shaft_angle;
        m->PID_velocity.reset();
        m->P_angle.reset();
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
        g_base[i] = m->shaft_angle;
    }
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.arr.motivo_fin = motivo;
    E->ensayos.arr.giro_serie_gr = (arr_angulo() - E->ensayos.arr.a_serie) * RAD_A_GRADOS;
    E->ensayos.arr.activo = 0;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    if (motivo == 0 && E->ensayos.arr.objetivo == ARR_OBJ_LAS_DOS) {
        float suma = 0.0f;
        int n = 0;
        for (int k = 0; k < ARR_N; k++) {
            if (E->ensayos.arr.r[k].u_par >= 0.0f) { suma += E->ensayos.arr.r[k].u_par; n++; }
        }
        if (n > 0) {
            float uf = suma / (float)n;
            if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
            E->fric.uf_v = uf;
            E->fric.uf_auto = 1;
        }
    }
    avisar(AV_ARR_FIN, E->ensayos.arr.objetivo, motivo, 0.0f);
}

/* Cierra la rampa k (resultado en ARR.r[k]) y pasa a la siguiente, o acaba */
static void arr_cerrar_rampa(float phi)
{
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.arr.r[E->ensayos.arr.k].giro_gr = (phi - E->ensayos.arr.a_rampa) * RAD_A_GRADOS;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_ARR_RAMPA, E->ensayos.arr.objetivo, (uint8_t)E->ensayos.arr.k, 0.0f);
    E->ensayos.arr.k++;
    E->ensayos.arr.pasos = 0;
    arr_mandar(0.0f);
    if (E->ensayos.arr.k >= ARR_N) {
        arr_acabar(0);
        return;
    }
    E->ensayos.arr.fase = 0;                                         /* 1 s a 0 V antes de la siguiente */
    E->ensayos.arr.t_fase_us = esp_timer_get_time();
    E->ensayos.arr.ruido = 0.0f;
}

/* Una pasada del ensayo (en el lazo, ANTES de loopFOC/move) */
static void arr_pasada(int64_t ahora)
{
    if (!E->ensayos.arr.activo) return;
    const float phi = arr_angulo();
    const float w = arr_vel();
    if (fabsf(phi - E->ensayos.arr.a_serie) * RAD_A_GRADOS > ARR_RECORRIDO_GR) {
        arr_mandar(0.0f);
        arr_acabar(2);
        return;
    }
    const int64_t paso_us = (int64_t)ARR_PASO_MS * 1000;
    arr_rampa_t *r = &E->ensayos.arr.r[E->ensayos.arr.k];
    switch (E->ensayos.arr.fase) {
    case 0:                                               /* reposo a 0 V: ruido de wrel */
        if (fabsf(w) > E->ensayos.arr.ruido) E->ensayos.arr.ruido = fabsf(w);
        if (ahora - E->ensayos.arr.t_fase_us >= (int64_t)ARR_REPOSO_MS * 1000) {
            portENTER_CRITICAL(&E->sync.mux_lazo);
            r->sentido = (E->ensayos.arr.k % 2 == 0) ? 1 : -1;
            r->ruido_w = E->ensayos.arr.ruido;
            r->u_arr = -1.0f;
            r->u_par = -1.0f;
            r->t_arr_s = 0.0f;
            portEXIT_CRITICAL(&E->sync.mux_lazo);
            E->ensayos.arr.fase = 1;
            E->ensayos.arr.t_fase_us = E->ensayos.arr.t_rampa_us = E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.a_rampa = phi;
            E->ensayos.arr.pasos = 1;                                /* primer escalon: 20 mV */
        }
        break;
    case 1:
        if (fabsf(phi - E->ensayos.arr.a_rampa) * RAD_A_GRADOS >= ARR_GIRA_GR) {
            portENTER_CRITICAL(&E->sync.mux_lazo);
            r->u_arr = (float)E->ensayos.arr.pasos * ARR_PASO_V;
            r->t_arr_s = (float)(ahora - E->ensayos.arr.t_rampa_us) / US_POR_S;
            portEXIT_CRITICAL(&E->sync.mux_lazo);
            E->ensayos.arr.fase = 2;
            E->ensayos.arr.pasos--;
            E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.mitad_ok = false;
        } else if (ahora - E->ensayos.arr.t_paso_us >= paso_us) {
            E->ensayos.arr.pasos++;
            E->ensayos.arr.t_paso_us = ahora;
            if ((float)E->ensayos.arr.pasos * ARR_PASO_V > ARR_UQ_MAX_V + 0.001f) {
                arr_cerrar_rampa(phi);
                return;
            }
        }
        break;
    case 2:
        if (!E->ensayos.arr.mitad_ok && ahora - E->ensayos.arr.t_paso_us >= paso_us / 2) { E->ensayos.arr.a_mitad = phi; E->ensayos.arr.mitad_ok = true; }
        if (ahora - E->ensayos.arr.t_paso_us >= paso_us) {
            const bool quieta = E->ensayos.arr.mitad_ok && fabsf(phi - E->ensayos.arr.a_mitad) * RAD_A_GRADOS < ARR_QUIETO_GR;
            if (quieta || E->ensayos.arr.pasos <= 0) {
                portENTER_CRITICAL(&E->sync.mux_lazo);
                r->u_par = (float)E->ensayos.arr.pasos * ARR_PASO_V;
                portEXIT_CRITICAL(&E->sync.mux_lazo);
                arr_cerrar_rampa(phi);
                return;
            }
            E->ensayos.arr.pasos--;
            E->ensayos.arr.t_paso_us = ahora;
            E->ensayos.arr.mitad_ok = false;
        }
        break;
    default:
        break;
    }
    arr_mandar((float)E->ensayos.arr.pasos * ARR_PASO_V);
}

/* Quita el par de los dos motores y para ensayos y barridos (las patas siguen sujetas) */
static void parar_todo(void)
{
    motor1.disable();
    motor2.disable();
    E->robot.pico_queda_s = 0;
    arr_acabar(1);
    if (E->ensayos.bloqueo) {
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.bloqueo_med.ms = (int)((esp_timer_get_time() - E->ensayos.bloqueo_med.t0_us) / 1000);
        E->ensayos.bloqueo_med.activo = 0;
        E->ensayos.bloqueo_med.cancelado = 1;
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.bloqueo = 0;
        avisar(AV_BLOQUEO_FIN, E->ensayos.bloqueo_med.motor, 1, 0.0f);
    }
    nvs_marcha(0);
}

static int g_vel_alta_ms[2] = { 0, 0 };

/* Corte automatico: quita el par, vuelve a ARMADO y lo avisa */
static void cortar(int m, corte_t motivo, float valor)
{
    if (s_eq_sesion) eq_cerrar((uint8_t)(EQM_CORTE + (int)motivo));
    parar_todo();
    E->ensayos.en_marcha = 0;
    E->robot.estado = EST_ARMADO;
    E->robot.cortes = E->robot.cortes + 1;
    avisar(AV_CORTE, m, (uint8_t)motivo, valor);
}

/* Velocidad de las ruedas por diferencias sobre F17_VEL_PASADAS pasadas (rad/s) */
static float ley_vel10(int64_t ahora, float phi, float w_rel_lib)
{
    float w_rel_10 = w_rel_lib;
    const int viejo = (s_f17_i + 1) % (F17_VEL_PASADAS + 1);
    s_f17_phi[s_f17_i] = phi;
    s_f17_t[s_f17_i] = ahora;
    s_f17_i = viejo;
    if (s_f17_n < F17_VEL_PASADAS + 1) s_f17_n++;
    if (s_f17_n == F17_VEL_PASADAS + 1) {
        const float dt10 = (float)(ahora - s_f17_t[viejo]) / US_POR_S;
        if (dt10 > 0.0f) w_rel_10 = (phi - s_f17_phi[viejo]) / dt10;
    }
    return w_rel_10;
}

/* Peticiones al termino de posicion: encender/apagar (X), fijar x_ref (R), escalon (E) */
static void ley_pos_peticiones(int64_t ahora, float x_cm)
{
    if (E->pos.pedido != E->pos.on) {
        if (E->pos.pedido) {
            E->pos.th0_base = E->eq.th0_gr;
            E->pos.xref_cm = x_cm;
        } else {
            E->eq.th0_gr = E->pos.th0_base;
        }
        E->pos.on = E->pos.pedido;
        seg_cerrar(true, 255);
        E->pos.aviso_x_cm = x_cm;
        avisar(AV_EQ_POS_MODO, -1, (uint8_t)E->pos.on, 0.0f);
    }
    if (E->pos.ref_pide != s_pos_ref_visto) {
        s_pos_ref_visto = E->pos.ref_pide;
        seg_cerrar(true, 255);
        E->pos.xref_cm = x_cm;
        E->pos.int_gr = 0.0f;
        E->pos.aviso_x_cm = x_cm;
        g_pos_aviso_motivo = 0;
        avisar(AV_EQ_POS_REF, -1, 0, x_cm);
    }
    if (E->pos.esc_pide != s_pos_esc_visto) {
        s_pos_esc_visto = E->pos.esc_pide;
        if (E->pos.on && E->pos.seg.estado == 0) {
            E->pos.xref_cm = x_cm + EQ_POS_ESCALON_CM;
            E->pos.int_gr = 0.0f;
            E->pos.aviso_x_cm = x_cm;
            g_pos_aviso_motivo = 1;
            seg_empezar(0, 0, ahora, x_cm, E->pos.xref_cm);
            avisar(AV_EQ_POS_REF, -1, 1, E->pos.xref_cm);
        } else {
            avisar(AV_EQ_RECHAZO, 'E', E->pos.on ? EQRZ_POS_SEG : EQRZ_POS_OFF, 0.0f);
        }
    }
}

/* Mando: rampas de v y w pedidas, x_ref y rumbo que avanzan, corte por seguimiento. false = ha cortado */
static bool ley_mando(int64_t ahora, float x_cm)
{
    if (E->mando.modo) {
        if (s_md_ult_us < E->eq.t0_us) s_md_ult_us = ahora;
        float dt_md = (float)(ahora - s_md_ult_us) / US_POR_S;
        s_md_ult_us = ahora;
        if (dt_md < 0.0f) dt_md = 0.0f;
        if (dt_md > DT_TOPE_S) dt_md = DT_TOPE_S;
        mando_foto_t mf;
        mando_bp32_foto(&mf);
        const bool enlace = mando_bp32_enlazado() && mf.t_us != 0;
        g_md_enlace_lazo = enlace;
        float v_obj = enlace ? E->mando.v_obj : 0.0f;
        float w_obj = enlace ? E->mando.w_obj : 0.0f;
        const float dx_md = x_cm - E->pos.xref_cm;
        if (fabsf(dx_md) > MANDO_SEG_CONGELA_CM) v_obj = 0.0f;
        if (fabsf(s_md_epsi_prev) > MANDO_PSI_CONGELA_GR) w_obj = 0.0f;
        {
            float v = E->mando.v_ref;
            const bool acel_v = (fabsf(v_obj) > fabsf(v)) && (v_obj * v >= 0.0f);
            const float pv = (acel_v ? MANDO_ACEL_M_S2 : MANDO_FRENA_M_S2) * dt_md;
            if (v < v_obj) { v += pv; if (v > v_obj) v = v_obj; }
            else if (v > v_obj) { v -= pv; if (v < v_obj) v = v_obj; }
            E->mando.v_ref = v;
            float w = E->mando.w_ref;
            const bool acel_w = (fabsf(w_obj) > fabsf(w)) && (w_obj * w >= 0.0f);
            const float pw = (acel_w ? MANDO_ACEL_W_GRS2 : MANDO_FRENA_W_GRS2) * dt_md;
            if (w < w_obj) { w += pw; if (w > w_obj) w = w_obj; }
            else if (w > w_obj) { w -= pw; if (w < w_obj) w = w_obj; }
            E->mando.w_ref = w;
        }
        if (E->pos.on && fabsf(dx_md) <= MANDO_SEG_CONGELA_CM) E->pos.xref_cm += CM_POR_M * E->mando.v_ref * dt_md;
        if (fabsf(s_md_epsi_prev) <= MANDO_PSI_CONGELA_GR) s_md_psi_gr = envolver180(s_md_psi_gr + E->mando.w_ref * dt_md);
        E->mando.dx_cm = dx_md;
        if (fabsf(dx_md) > MANDO_SEG_CORTE_CM) {
            if (s_md_seg_desde_us == 0) s_md_seg_desde_us = ahora;
            else if (ahora - s_md_seg_desde_us >= (int64_t)MANDO_SEG_CORTE_MS * 1000) {
                cortar(-1, CORTE_SEGUIMIENTO, dx_md);
                return false;
            }
        } else {
            s_md_seg_desde_us = 0;
        }
    } else {
        E->mando.v_ref = 0.0f;
        E->mando.w_ref = 0.0f;
        g_md_enlace_lazo = false;
    }
    return true;
}

/* theta0 automatico (sin termino de posicion): se mueve contra la velocidad */
static void ley_th0_auto(int64_t ahora, float frac, float w_s)
{
    if (s_eq_trim_ult_us < E->eq.t0_us) s_eq_trim_ult_us = ahora;
    float dt_s = (float)(ahora - s_eq_trim_ult_us) / US_POR_S;
    s_eq_trim_ult_us = ahora;
    if (dt_s > DT_TOPE_S) dt_s = DT_TOPE_S;
    const float k_trim = EQ_TRIM[E->eq.trim_idx];
    if (!E->pos.on && k_trim > 0.0f && frac >= 1.0f) {
        float th = E->eq.th0_gr - k_trim * w_s * dt_s;
        const float ref = E->eq.th0_ref;
        if (th > ref + EQ_TRIM_MAX_GR) th = ref + EQ_TRIM_MAX_GR;
        if (th < ref - EQ_TRIM_MAX_GR) th = ref - EQ_TRIM_MAX_GR;
        E->eq.th0_gr = th;
    }
}

/* Termino de posicion: theta0 = base + Kx (x - xref) + Kxd v + integral, con tope. Devuelve si ha topado */
static bool ley_pos_termino(int64_t ahora, float x_cm, float v_cms)
{
    bool th0_tope = false;
    float dv = (float)(ahora - s_pos_v_ult_us) / US_POR_S;
    s_pos_v_ult_us = ahora;
    if (dv < 0.0f) dv = 0.0f;
    if (dv > POS_DT_TOPE_S) dv = POS_DT_TOPE_S;
    if (E->pos.v_filt_cms != E->pos.v_filt_cms) E->pos.v_filt_cms = v_cms;
    E->pos.v_filt_cms += (v_cms - E->pos.v_filt_cms) * (dv / (EQ_POS_TAU_V_S + dv));
    float di = (float)(ahora - s_pos_i_ult_us) / US_POR_S;
    s_pos_i_ult_us = ahora;
    if (di < 0.0f) di = 0.0f;
    if (di > POS_DT_TOPE_S) di = POS_DT_TOPE_S;
    E->pos.int_gr += -(float)E->pos.signo * EQ_KX[E->pos.kx_idx] * (x_cm - E->pos.xref_cm) * di / EQ_POS_TI_S;
    if (E->pos.int_gr >  EQ_POS_INT_MAX_GR) E->pos.int_gr =  EQ_POS_INT_MAX_GR;
    if (E->pos.int_gr < -EQ_POS_INT_MAX_GR) E->pos.int_gr = -EQ_POS_INT_MAX_GR;
    const float termino = EQ_KX[E->pos.kx_idx] * (x_cm - E->pos.xref_cm) + pos_kxd_actual() * E->pos.v_filt_cms;
    float d = -(float)E->pos.signo * termino + E->pos.int_gr;
    if (d >  EQ_POS_TH0_MAX_GR) { d =  EQ_POS_TH0_MAX_GR; th0_tope = true; }
    if (d < -EQ_POS_TH0_MAX_GR) { d = -EQ_POS_TH0_MAX_GR; th0_tope = true; }
    E->eq.th0_gr = E->pos.th0_base + d;
    return th0_tope;
}

/* Rumbo medido segun la fuente en vigor (gr) */
static float ley_psi(const eq_imu_t &f, const float av[2])
{
    const float a_d_gr = 0.5f * (av[0] - av[1]);
    float psi;
    if (E->giro.fuente_vigor == GIRO_FUENTE_GIRO)        psi = envolver180(f.yaw_g_gr);
    else if (E->giro.fuente_vigor == GIRO_FUENTE_RUEDAS) psi = envolver180((float)EQ_GIRO_SIGNO * EQ_GIRO_K_ODO * a_d_gr);
    else                                          psi = envolver180(f.yaw_gr);
    return psi;
}

/* Rumbo: primera pasada y peticiones de cambio de referencia (teclas 0/3/4/5/6) */
static void ley_rumbo_peticion(int64_t ahora, float psi)
{
    if (!s_giro_ini) {
        s_giro_ini = true;
        s_giro_psi0 = psi;
        s_giro_off = 0;
        s_giro_e_min = 0.0f;
        E->giro.psi0_gr = psi;
    }
    if (E->giro.off_pide != s_giro_off_visto) {
        s_giro_off_visto = E->giro.off_pide;
        if (!E->giro.on) {
            avisar(AV_EQ_RECHAZO, (int)E->giro.tecla, EQRZ_GIRO_OFF, 0.0f);
        } else if (E->giro.seg.estado == 1) {
            avisar(AV_EQ_RECHAZO, (int)E->giro.tecla, EQRZ_GIRO_SEG, 0.0f);
        } else {
            gir_cerrar(true, 254);
            const int de = s_giro_off;
            s_giro_off = E->giro.off_pedido;
            const float ref_n = envolver180(s_giro_psi0 + (float)s_giro_off + s_md_psi_gr);
            s_giro_e_min = fabsf(envolver180(psi - ref_n));
            s_giro_corte_desde_us = 0;
            E->giro.off_de = de;
            E->giro.ref_gr = ref_n;
            gir_empezar(ahora, de, s_giro_off, psi);
            avisar(AV_EQ_GIRO_REF, -1, 0, (float)s_giro_off);
        }
    }
}

/* u de giro: Kpsi e_psi + Kr (gz - w_ref), con su tope y el presupuesto que deja la ley */
static float ley_u_giro(float e_psi, float gz, float frac, float techo, float u, bool *g_tope, bool *g_presu)
{
    float u_giro;
    u_giro = -(float)EQ_GIRO_SIGNO * (EQ_GIRO_KPSI[E->giro.kpsi_idx] * e_psi / RAD_A_GRADOS
                                      + EQ_GIRO_KR[E->giro.kr_idx] * (gz - E->mando.w_ref / RAD_A_GRADOS));
    const float tope_g = EQ_GIRO_MAX_V * frac;
    if (u_giro >  tope_g) { u_giro =  tope_g; *g_tope = true; }
    if (u_giro < -tope_g) { u_giro = -tope_g; *g_tope = true; }
    float presu = techo - fabsf(u);
    if (presu < 0.0f) presu = 0.0f;
    if (u_giro >  presu) { u_giro =  presu; *g_presu = true; }
    if (u_giro < -presu) { u_giro = -presu; *g_presu = true; }
    return u_giro;
}

/* Pulso de par T: registra la respuesta y lo cierra al acabar la ventana */
static void ley_pulso_pasada(int64_t ahora, float err_gr, float u)
{
    const int64_t dtp = ahora - E->ensayos.pulso.t0_us;
    if (E->ensayos.pulso.n < EQ_PULSO_N) {
        E->ensayos.pulso.t_us[E->ensayos.pulso.n] = (uint32_t)dtp;
        E->ensayos.pulso.err[E->ensayos.pulso.n]  = err_gr;
        E->ensayos.pulso.n++;
    }
    if (fabsf(u) > E->ensayos.pulso.u_max) E->ensayos.pulso.u_max = fabsf(u);
    if (fabsf(u) >= EQ_SAT_FRAC * EQ_TECHO_V) E->ensayos.pulso.n_sat++;
    if (dtp >= (int64_t)EQ_PULSO_VENTANA_MS * 1000) {
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.pulso.estado = 2;
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        avisar(AV_EQ_PULSO_FIN, -1, 0, 0.0f);
    }
}

/* Cortes del equilibrio: roll, caida, saturacion, recorrido, giro de las ruedas, rumbo */
static void ley_cortes(int64_t ahora, const eq_imu_t &f, float err_gr, bool sat, const float av[2], float e_psi, float frac)
{
    if (fabsf(f.roll_gr) > EQ_ROLL_GR) { cortar(-1, CORTE_CAIDA_ROLL, f.roll_gr); return; }
    if (fabsf(err_gr) > EQ_CAIDA_GR) {
        if (g_eq_caida_desde_us == 0) g_eq_caida_desde_us = ahora;
        else if (ahora - g_eq_caida_desde_us >= (int64_t)EQ_CAIDA_MS * 1000) {
            cortar(-1, CORTE_CAIDA, err_gr);
            return;
        }
    } else {
        g_eq_caida_desde_us = 0;
    }
    if (sat) {
        if (g_eq_sat_desde_us == 0) g_eq_sat_desde_us = ahora;
        else if (ahora - g_eq_sat_desde_us >= (int64_t)EQ_SAT_MS * 1000) {
            cortar(-1, CORTE_SATURACION, (float)(ahora - g_eq_sat_desde_us) / 1000.0f);
            return;
        }
    } else {
        g_eq_sat_desde_us = 0;
    }
    if (!E->mando.modo) {
        for (int i = 0; i < 2; i++) {
            if (fabsf(av[i]) > EQ_RECORRIDO_GR) { cortar(i, CORTE_RECORRIDO, av[i]); return; }
        }
        if (fabsf(av[0] - av[1]) > EQ_DIFERENCIA_GR) { cortar(-1, CORTE_GIRO, av[0] - av[1]); return; }
    }
    {
        const float ae = fabsf(e_psi);
        if (!E->giro.on || ae < s_giro_e_min) s_giro_e_min = ae;
        if (E->giro.on && frac >= 1.0f && ae > s_giro_e_min + EQ_GIRO_CORTE_GR) {
            if (s_giro_corte_desde_us == 0) s_giro_corte_desde_us = ahora;
            else if (ahora - s_giro_corte_desde_us >= (int64_t)EQ_GIRO_CORTE_MS * 1000) {
                cortar(-1, CORTE_RUMBO, e_psi);
                return;
            }
        } else {
            s_giro_corte_desde_us = 0;
        }
    }
}

/* Ley de equilibrio: una pasada, antes de loopFOC/move, con los cortes del equilibrio */
static void eq_ley(int64_t ahora, eq_pasada_t *p)
{
    eq_imu_t f;
    eq_foto(&f);
    const uint32_t edad = eq_edad_us(&f, ahora);
    uint32_t muestra;
    {
        const int64_t t_m = (f.t_rv_m_us < f.t_gyro_m_us) ? f.t_rv_m_us : f.t_gyro_m_us;
        int64_t e = ahora - t_m;
        if (e < 0) e = 0;
        if (e > EDAD_TOPE_US) e = EDAD_TOPE_US;
        muestra = (uint32_t)e;
    }
    const float s0 = (float)E->eq.signo[0];
    const float s1 = (float)E->eq.signo[1];

    float av[2];
    for (int i = 0; i < 2; i++) {
        av[i] = (float)E->eq.signo[i] * (MOT[i]->shaft_angle - g_eq_pos0[i]) * RAD_A_GRADOS;
    }

    if (!f.valida || edad > (uint32_t)EQ_IMU_EDAD_MAX_MS * 1000u) {
        cortar(-1, CORTE_IMU, f.valida ? (float)edad / 1000.0f : -1.0f);
        return;
    }

    float frac = (float)(ahora - E->eq.t0_us) / ((float)EQ_RAMPA_MS * 1000.0f);
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;

    const float w_rel_lib = 0.5f * (s0 * MOT[0]->shaft_velocity + s1 * MOT[1]->shaft_velocity);
    const float phi = 0.5f * (s0 * MOT[0]->shaft_angle + s1 * MOT[1]->shaft_angle);
    const float w_rel_10 = ley_vel10(ahora, phi, w_rel_lib);
    const float w_rel = E->fric.vel10 ? w_rel_10 : w_rel_lib;
    const float w_s = w_rel + f.gy;
    if (!s_f17_pitch0_ok) { s_f17_pitch0_gr = f.pitch_gr; s_f17_pitch0_ok = true; }
    const float x_cm = CM_POR_M * EQ_RUEDA_R_M * (0.5f * (av[0] + av[1]) + (f.pitch_gr - s_f17_pitch0_gr)) / RAD_A_GRADOS;
    const float v_cms = CM_POR_M * EQ_RUEDA_R_M * w_rel_lib;
    E->pos.x_cm = x_cm;
    ley_pos_peticiones(ahora, x_cm);
    seg_pasada(ahora, x_cm);
    if (!ley_mando(ahora, x_cm)) return;
    alt_aplicar_tabla();
    bool th0_tope = false;
    ley_th0_auto(ahora, frac, w_s);
    if (E->pos.on) th0_tope = ley_pos_termino(ahora, x_cm, v_cms);
    const float err_gr = f.pitch_gr - E->eq.th0_gr;
    const float e_rad  = err_gr / RAD_A_GRADOS;
    const float kp = EQ_KP[E->eq.kp_idx];
    const float kd = E->eq.kd_v;
    const float kv = EQ_KV[E->eq.kv_idx];
    const float w_ref_md = E->mando.v_ref / EQ_RUEDA_R_M;
    float u_avance = kp * e_rad + kd * f.gy + kv * (w_s - w_ref_md);
    if (E->ensayos.pulso.estado == 1 && (ahora - E->ensayos.pulso.t0_us) < (int64_t)EQ_PULSO_MS * 1000) u_avance += E->ensayos.pulso.amp;
    int lado = s_f17_lado;
    if (w_rel_lib > F17_ZM_ENTRA_RAD_S)       lado = +1;
    else if (w_rel_lib < -F17_ZM_ENTRA_RAD_S) lado = -1;
    else if (fabsf(w_rel_lib) < F17_ZM_SALE_RAD_S) lado = 0;
    const bool comp_on = (E->fric.comp_on != 0);
    const bool comp_cambio = comp_on && (lado != s_f17_lado) && (lado != 0);
    s_f17_lado = lado;
    const float u_comp = comp_on ? E->fric.uf_v * (float)lado * frac : 0.0f;
    const float u_pedida = u_avance + u_comp;
    const float techo = EQ_TECHO_V * frac;
    float u = u_pedida;
    if (u >  techo) u =  techo;
    if (u < -techo) u = -techo;
    E->mando.u_abs = fabsf(u);
    const float psi = ley_psi(f, av);
    ley_rumbo_peticion(ahora, psi);
    const float ref = envolver180(s_giro_psi0 + (float)s_giro_off + s_md_psi_gr);
    E->giro.ref_gr = ref;
    const float e_psi = envolver180(psi - ref);   /* CAMINO CORTO: nunca mas de 180 gr */
    s_md_epsi_prev = e_psi;
    E->mando.epsi_gr = e_psi;
    float u_giro = 0.0f;
    bool g_tope = false, g_presu = false;
    if (E->giro.on) u_giro = ley_u_giro(e_psi, f.gz, frac, techo, u, &g_tope, &g_presu);
    float c0 = u + u_giro, c1 = u - u_giro;
    if (c0 >  techo) c0 =  techo;
    if (c0 < -techo) c0 = -techo;
    if (c1 >  techo) c1 =  techo;
    if (c1 < -techo) c1 = -techo;
    MOT[0]->target = s0 * c0;
    MOT[1]->target = s1 * c1;

    const bool sat = fabsf(u_pedida) >= EQ_SAT_FRAC * EQ_TECHO_V;
    bool cruce = false;                     /* cruce por cero con histeresis de +-0,3 gr */
    if (err_gr > EQ_CRUCE_HIST_GR) {
        if (s_eq_cruce_lado < 0) cruce = true;
        s_eq_cruce_lado = 1;
    } else if (err_gr < -EQ_CRUCE_HIST_GR) {
        if (s_eq_cruce_lado > 0) cruce = true;
        s_eq_cruce_lado = -1;
    }
    p->hecha   = true;
    p->err_gr  = err_gr;
    p->gy      = f.gy;
    p->u       = u;
    p->ws      = w_s;
    p->techo   = techo;
    p->av_gr[0] = av[0];
    p->av_gr[1] = av[1];
    p->sat     = sat;
    p->cruce   = cruce;
    p->edad_us = edad;
    p->muestra_us = muestra;
    p->lat_us  = f.lat_us;
    p->x_cm    = x_cm;
    p->xref_cm = E->pos.xref_cm;
    p->th0_tope = th0_tope;
    p->ucomp   = u_comp;
    p->comp_activa = comp_on && lado != 0;
    p->comp_cambio = comp_cambio;
    p->psi     = psi;
    p->ref     = ref;
    p->e_psi   = e_psi;
    p->gz      = f.gz;
    p->ug      = u_giro;
    p->g_tope  = g_tope;
    p->g_presu = g_presu;
    gir_pasada(ahora, e_psi, psi, err_gr, u, u_giro, sat, g_tope, g_presu, x_cm - E->pos.xref_cm);
    alt_seg_pasada(ahora, err_gr, f.pitch_gr, f.roll_gr, u, sat, x_cm - E->pos.xref_cm);

    if (E->ensayos.pulso.estado == 1) ley_pulso_pasada(ahora, err_gr, u);

    ley_cortes(ahora, f, err_gr, sat, av, e_psi, frac);
}

/* Tecla q: entra en equilibrio si se cumplen las condiciones */
static uint8_t eq_entrar(int est, float *valor)
{
    *valor = 0.0f;
    if (est != EST_LAZO) return EQRZ_NO_LAZO;
    if (E->ensayos.en_marcha)        return EQRZ_ENSAYO;
    if (E->ensayos.bloqueo)       return EQRZ_BLOQUEO;
    if (E->ensayos.arr.activo)      return EQRZ_ARR;
    if (E->eq.signo[0] == 0 || E->eq.signo[1] == 0) return EQRZ_SIN_SIGNOS;
    for (int i = 0; i < 2; i++) {
        if ((int)MOT[i]->sensor_direction != g_eq_dir_r[i]) return EQRZ_SENTIDO;
    }
    if (!E->eq.th0_ok) return EQRZ_SIN_TH0;
    if (E->imu.hz_pedida != E->imu.hz_aplicada) return EQRZ_IMU_TASA;
    eq_imu_t f;
    eq_foto(&f);
    const int64_t ahora = esp_timer_get_time();
    if (!f.valida) return EQRZ_IMU;
    const uint32_t edad = eq_edad_us(&f, ahora);
    if (edad >= (uint32_t)EQ_IMU_EDAD_ENTRAR_MS * 1000u) { *valor = (float)edad / 1000.0f; return EQRZ_IMU_EDAD; }
    if (fabsf(f.pitch_gr - E->eq.th0_gr) >= EQ_ENTRAR_ERR_GR) { *valor = f.pitch_gr - E->eq.th0_gr; return EQRZ_ERR; }
    if (fabsf(f.roll_gr) >= EQ_ENTRAR_ROLL_GR) { *valor = f.roll_gr; return EQRZ_ROLL; }
    if (!E->servo.pata[0].activo || !E->servo.pata[1].activo) return EQRZ_PATAS;
    if (E->alt.rampa.activo) return EQRZ_ALT_RAMPA;

    {
        const int p = E->alt.post;
        if (E->alt.tabla_modo != ALT_TABLA_OFF && p >= 0 && E->alt.kd_ok[p]) E->eq.kd_v = E->alt.kd[p];
        else                                                               E->eq.kd_v = EQ_KD[g_eq_kd_idx];
        E->alt.seg.estado = 0;
    }
    E->robot.escalon = ESCALON_CONTINUO;                        /* el techo es 2,8 V */
    E->robot.pico_queda_s = 0;
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, EQ_TECHO_V);                     /* voltage_limit = 2,8 V: segundo recorte, el de la libreria */
        m->target = 0.0f;                                /* 0 V antes de cambiar de modo: sin golpe */
        m->controller = MotionControlType::torque;
        g_eq_pos0[i] = m->shaft_angle;
    }
    g_eq_caida_desde_us = 0;
    g_eq_sat_desde_us = 0;
    s_eq_cruce_lado = 0;
    E->pos.x_cm = 0.0f;
    E->pos.xref_cm = 0.0f;
    E->pos.on = 0;
    E->pos.int_gr = 0.0f;
    s_pos_i_ult_us = 0;
    s_pos_ref_visto = E->pos.ref_pide;
    s_pos_esc_visto = E->pos.esc_pide;
    s_f17_n = 0;
    s_f17_i = 0;
    s_f17_lado = 0;
    s_giro_ini = false;
    E->giro.fuente_vigor = E->giro.fuente;
    s_giro_off = 0;
    E->giro.off_pedido = 0;
    s_giro_off_visto = E->giro.off_pide;
    s_giro_corte_desde_us = 0;
    s_giro_e_min = 0.0f;
    E->giro.seg.estado = 0;
    s_f17_pitch0_ok = false;
    E->mando.v_ref = 0.0f;
    E->mando.w_ref = 0.0f;
    s_md_psi_gr = 0.0f;
    s_md_epsi_prev = 0.0f;
    s_md_ult_us = 0;
    s_md_seg_desde_us = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset(&E->medida.eq_vent, 0, sizeof(E->medida.eq_vent));
    memset(&EQS, 0, sizeof(EQS));
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    E->eq.t0_us = ahora;
    s_eq_sesion = true;
    E->eq.on = 1;
    avisar(AV_EQ_ENTRA, -1, 0, 0.0f);
    return 0;
}

/* Tecla r: mide el signo de cada rueda mientras se rueda el robot */
static void eq_r_revisar(int64_t ahora)
{
    if (!E->cal.signos.activo || (ahora - E->cal.signos.t0_us) < (int64_t)EQ_RUEDAS_MS * 1000) return;
    E->cal.signos.activo = 0;
    for (int i = 0; i < 2; i++) {
        E->cal.signos.d_gr[i] = (float)E->cal.signos.dir[i] * (ENC[i]->getAngle() - E->cal.signos.a0[i]) * RAD_A_GRADOS;
    }
    const float a1 = fabsf(E->cal.signos.d_gr[0]), a2 = fabsf(E->cal.signos.d_gr[1]);
    E->cal.signos.cociente = (a2 > 0.0f) ? a1 / a2 : 0.0f;
    E->cal.signos.ok = 0;
    if (a1 < EQ_RUEDAS_MIN_GR || a2 < EQ_RUEDAS_MIN_GR) {
        E->cal.signos.motivo = "alguna rueda ha girado menos de 60 gr: rueda el robot unos 10 cm hacia delante dentro de los 3 s";
    } else if ((E->cal.signos.d_gr[0] > 0.0f) == (E->cal.signos.d_gr[1] > 0.0f)) {
        E->cal.signos.motivo = "mismo signo: contradice el espejo. PARA EL BANCO y trae el log";
    } else if (E->cal.signos.cociente < EQ_RUEDAS_COC_MIN || E->cal.signos.cociente > EQ_RUEDAS_COC_MAX) {
        E->cal.signos.motivo = "las dos ruedas no han girado lo mismo (|d1|/|d2| fuera de 0,8-1,25): ha patinado o girado; repite r en linea recta";
    } else {
        E->cal.signos.ok = 1;
        E->cal.signos.motivo = "ACEPTADO";
        for (int i = 0; i < 2; i++) {
            E->eq.signo[i] = (E->cal.signos.d_gr[i] > 0.0f) ? 1 : -1;
            g_eq_dir_r[i] = E->cal.signos.dir[i];
        }
    }
    avisar(AV_EQ_R_FIN, -1, (uint8_t)E->cal.signos.ok, 0.0f);
}

/* Tecla e: acumula el pitch para medir theta0 */
static void eq_e_muestrear(int64_t ahora)
{
    if (!E->cal.th0_med.activo) return;
    eq_imu_t f;
    eq_foto(&f);
    if (f.valida && f.t_rv_us != E->cal.th0_med.ult_t_rv) {
        E->cal.th0_med.ult_t_rv = f.t_rv_us;
        if (E->cal.th0_med.n == 0) E->cal.th0_med.ref = f.pitch_gr;
        const float d = f.pitch_gr - E->cal.th0_med.ref;
        E->cal.th0_med.s  += d;
        E->cal.th0_med.s2 += d * d;
        E->cal.th0_med.n++;
    }
    if (E->cal.th0_med.en_eq && f.valida) {
        E->cal.th0_med.th0_s  += E->eq.th0_gr;
        E->cal.th0_med.roll_s += f.roll_gr;
        E->cal.th0_med.n_lazo++;
    }
    if ((ahora - E->cal.th0_med.t0_us) < (int64_t)EQ_TH0_MS * 1000) return;
    E->cal.th0_med.activo = 0;
    E->cal.th0_med.ok = 0;
    if (E->cal.th0_med.n < 2) {
        E->cal.th0_med.media = 0.0f;
        E->cal.th0_med.desv = 0.0f;
        E->cal.th0_med.motivo = "la IMU no ha dado informes en 1 s";
    } else if (E->cal.th0_med.en_eq) {
        const float m = E->cal.th0_med.s / (float)E->cal.th0_med.n;
        float var = E->cal.th0_med.s2 / (float)E->cal.th0_med.n - m * m;
        if (var < 0.0f) var = 0.0f;
        E->cal.th0_med.media = E->cal.th0_med.ref + m;
        E->cal.th0_med.desv  = sqrtf(var);
        const float nl = E->cal.th0_med.n_lazo ? (float)E->cal.th0_med.n_lazo : 1.0f;
        E->cal.th0_med.th0_media  = E->cal.th0_med.th0_s / nl;
        E->cal.th0_med.roll_media = E->cal.th0_med.roll_s / nl;
        const int p = E->cal.th0_med.post;
        if (!(s_eq_sesion && E->eq.on))                  E->cal.th0_med.motivo = "el equilibrio se ha cerrado durante la toma";
        else if (p < 0 || E->alt.post != p)           E->cal.th0_med.motivo = "las patas han cambiado de postura durante la toma";
        else if (fabsf(E->cal.th0_med.media) > EQ_TH0_MAX_GR)   E->cal.th0_med.motivo = "|pitch medio| mayor de 15 gr: no estaba equilibrando quieto";
        else if (E->cal.th0_med.desv > ALT_E_DESV_MAX_GR)       E->cal.th0_med.motivo = "desviacion mayor de 1 gr: el robot se movia; repite e con el robot quieto";
        else {
            const int n = E->alt.th0_n[p];
            E->alt.th0[p] = (E->alt.th0[p] * (float)n + E->cal.th0_med.media) / (float)(n + 1);
            E->alt.th0_n[p] = n + 1;
            E->cal.th0_med.ok = 1;
            E->cal.th0_med.motivo = "ACEPTADO";
        }
        E->cal.th0_med.tabla_media = E->alt.th0[p >= 0 ? p : 0];
        E->cal.th0_med.tabla_n = (p >= 0) ? E->alt.th0_n[p] : 0;
    } else {
        const float m = E->cal.th0_med.s / (float)E->cal.th0_med.n;
        float var = E->cal.th0_med.s2 / (float)E->cal.th0_med.n - m * m;
        if (var < 0.0f) var = 0.0f;
        E->cal.th0_med.media = E->cal.th0_med.ref + m;
        E->cal.th0_med.desv  = sqrtf(var);
        if (fabsf(E->cal.th0_med.media) > EQ_TH0_MAX_GR)        E->cal.th0_med.motivo = "|theta0| mayor de 15 gr: no estaba en el punto de equilibrio";
        else if (E->cal.th0_med.desv > EQ_TH0_DESV_MAX_GR)      E->cal.th0_med.motivo = "desviacion mayor de 0,5 gr: no estaba quieto";
        else {
            E->cal.th0_med.ok = 1;
            E->cal.th0_med.motivo = "ACEPTADO";
            E->eq.th0_gr = E->cal.th0_med.media;
            E->eq.th0_ref = E->cal.th0_med.media;
            E->eq.th0_ok = true;
        }
    }
    avisar(AV_EQ_E_FIN, -1, (uint8_t)E->cal.th0_med.ok, 0.0f);
}

/* Tecla g: initFOC con el cero y el sentido de la NVS y cierra el lazo */
static void arrancar_produccion(void)
{
    E->robot.estado = EST_ARRANCANDO;
    nvs_marcha(1);
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);
        m->voltage_sensor_align = V_ALINEACION;

        const int64_t t0 = esp_timer_get_time();
        m->init();                                       /* 1 s de esperas + habilita el driver */
        const int64_t t1 = esp_timer_get_time();
        const int ok = m->initFOC(E->prod.nvs.cero[i], (Direction)E->prod.nvs.sentido[i]);
        const int64_t t2 = esp_timer_get_time();

        E->prod.datos[i].hecha     = ok ? 1 : -1;
        E->prod.datos[i].ms_init   = (int)((t1 - t0) / 1000);
        E->prod.datos[i].ms_initfoc = (int)((t2 - t1) / 1000);
        E->prod.datos[i].sentido   = m->sensor_direction;
        E->prod.datos[i].cero      = m->zero_electric_angle;
    }
    if (E->prod.datos[0].hecha == 1 && E->prod.datos[1].hecha == 1) {
        for (int i = 0; i < 2; i++) {
            ENC[i]->update();
            g_base[i] = MOT[i]->shaftAngle();
            MOT[i]->target = g_base[i];
            MOT[i]->PID_velocity.reset();
            MOT[i]->P_angle.reset();
            ENC[i]->seguidos = 0;
            MOT[i]->enable();
        }
        E->robot.escalon = ESCALON_ARRANQUE;
        E->robot.obj_20 = 0;
        g_vel_alta_ms[0] = g_vel_alta_ms[1] = 0;
        E->robot.estado = EST_LAZO;
        avisar(AV_LAZO, -1, 0, 0.0f);
    } else {
        parar_todo();
        E->robot.estado = EST_ARMADO;
        avisar(AV_ARRANQUE_FIN, -1, (uint8_t)((E->prod.datos[0].hecha != 1) | ((E->prod.datos[1].hecha != 1) << 1)), 0.0f);
    }
}

/* Tecla c: busqueda completa de initFOC en el motor m, sin grabar */
static void calibrar(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();

    mot->sensor_direction     = (int)NOT_SET;
    mot->zero_electric_angle  = NOT_SET;
    mot->voltage_sensor_align = V_ALINEACION_CAL;        /* 2,8 V en el robot (ver la definicion) */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    E->robot.estado = EST_CALIBRANDO;
    consola.pp_fallo = false;
    mot->init();
    const int64_t t1 = esp_timer_get_time();
    const int ok = mot->initFOC();
    const int64_t t2 = esp_timer_get_time();
    mot->disable();                                      /* sin par hasta 'g' */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    E->cal.initfoc[m].hecha   = !ok ? -1 : (consola.pp_fallo ? -2 : 1);
    E->cal.initfoc[m].sentido = mot->sensor_direction;
    E->cal.initfoc[m].cero    = mot->zero_electric_angle;
    E->cal.initfoc[m].ms      = (int)((t2 - t1) / 1000);
    E->cal.initfoc[m].veces   = E->cal.initfoc[m].veces + 1;
    E->robot.estado = EST_ARMADO;
    avisar(AV_CAL_FIN, m, (uint8_t)(E->cal.initfoc[m].hecha == 1 ? 1 : (E->cal.initfoc[m].hecha == -2 ? 2 : 0)), 0.0f);
}

/* Tecla x: prueba de linealidad del encoder del motor m */
static void linealidad(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();
    E->robot.estado = EST_CALIBRANDO;
    mot->init();
    for (int k = 0; k < LIN_ASIENTO_PASOS; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, _3PI_2); vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS)); }
    ENC[m]->update();
    float prev = ENC[m]->getAngle();
    for (int t = 0; t < LIN_TRAMOS; t++) {
        for (int k = 1; k <= LIN_PASOS_TRAMO; k++) {
            const float ang = _3PI_2 + _2PI * ((float)k / (float)LIN_PASOS_TRAMO);
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, ang);
            vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        ENC[m]->update();
        const float a = ENC[m]->getAngle();
        E->cal.lin[m][t] = (a - prev) * RAD_A_GRADOS;
        prev = a;
    }
    mot->setPhaseVoltage(0, 0, _3PI_2);
    mot->disable();
    E->robot.estado = EST_ARMADO;
    avisar(AV_LIN_FIN, m, 0, 0.0f);
}

/* Tecla l: mide la tabla de correccion del encoder */
static void medir_tabla(int m)
{
    static float suma[2][LUT_N];
    static int   cnt[2][LUT_N];
    memset(suma, 0, sizeof(suma));
    memset(cnt, 0, sizeof(cnt));
    BLDCMotor *mot = MOT[m];
    const float dos_pi = 2.0f * (float)M_PI;

    MOT[1 - m]->disable();
    E->robot.estado = EST_CALIBRANDO;
    E->hw.lut_crudo = true;
    mot->init();
    for (int k = 0; k < LUTM_ASIENTO_PASOS; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, 0.0f); vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS)); }
    ENC[m]->update();
    const float a0 = ENC[m]->getAngle();

    float s = 0.0f;
    for (int dir = 0; dir < 2; dir++) {
        for (int k = 1; k <= LUTM_PASOS; k++) {
            const int   n  = (dir == 0) ? k : (LUTM_PASOS - k);
            const float th = dos_pi * (float)PARES_POLOS * (float)n / (float)LUTM_PASOS;
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, th);
            vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS));
            ENC[m]->update();
            const float a = ENC[m]->getAngle();
            if (dir == 0 && k == LUTM_PASOS) { E->cal.LUTM_VUELTA[m] = a - a0; s = (a - a0) >= 0 ? 1.0f : -1.0f; }
            if (dir == 0 && k < 50) continue;
            const float sg = (dir == 0) ? ((a - a0) >= 0 ? 1.0f : -1.0f) : s;
            const float e  = (a - a0) - sg * dos_pi * (float)n / (float)LUTM_PASOS;
            float w = fmodf(a, dos_pi);
            if (w < 0) w += dos_pi;
            int b = (int)(w / dos_pi * (float)LUT_N);
            if (b >= LUT_N) b = LUT_N - 1;
            suma[dir][b] += e;
            cnt[dir][b]++;
        }
    }
    mot->setPhaseVoltage(0, 0, 0);
    mot->disable();
    E->hw.lut_crudo = false;

    float tab[LUT_N];
    float media = 0.0f;
    int vacios = 0, llenos = 0;
    for (int b = 0; b < LUT_N; b++) {
        if (cnt[0][b] && cnt[1][b]) {
            tab[b] = 0.5f * (suma[0][b] / cnt[0][b] + suma[1][b] / cnt[1][b]);
            media += tab[b]; llenos++;
        } else { tab[b] = NAN; vacios++; }
    }
    E->cal.LUTM_VACIOS[m] = vacios;
    if (llenos == 0 || vacios > 4) {
        E->robot.estado = EST_ARMADO;
        avisar(AV_TABLA_FIN, m, 0, 0.0f);
        return;
    }
    media /= (float)llenos;
    float mx = 0.0f;
    for (int b = 0; b < LUT_N; b++) {
        if (isnan(tab[b])) {
            float v = 0.0f; int c = 0;
            for (int d = 1; d < LUT_N && c == 0; d++) {
                const float p1 = tab[(b + d) % LUT_N], p2 = tab[(b - d + LUT_N) % LUT_N];
                if (!isnan(p1)) { v += p1; c++; }
                if (!isnan(p2)) { v += p2; c++; }
            }
            tab[b] = v / (float)c;
        }
    }
    for (int b = 0; b < LUT_N; b++) {
        E->hw.lut[m][b] = tab[b] - media;
        if (fabsf(E->hw.lut[m][b]) > mx) mx = fabsf(E->hw.lut[m][b]);
    }
    E->cal.LUTM_MAX[m] = mx;
    E->hw.lut_on[m] = true;
    E->robot.estado = EST_ARMADO;
    avisar(AV_TABLA_FIN, m, 1, 0.0f);
}

/* Ejecuta una orden del teclado o del mando (en la tarea del lazo) */
/* Ordenes del programa final (mando y arranque autonomo): las unicas que valen fuera de MANUAL */
static bool orden_del_final(orden_t o)
{
    switch (o) {
    case ORD_ARMAR: case ORD_ARRANCAR: case ORD_PARAR: case ORD_SERVO_ENGANCHAR: case ORD_EQ_Q:
    case ORD_ALT_IR_BAJA: case ORD_ALT_IR_NOMINAL: case ORD_ALT_IR_ALTA:
        return true;
    default:
        return false;
    }
}

/* r: empieza la medida de los signos de las ruedas */
static void orden_eq_signos(int est)
{
    if (est != EST_ARMADO) { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_ESTADO, 0); return; }
    if (E->cal.signos.activo)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_YA, 0); return; }
    if (!E->prod.ok)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_SIN_NVS, 0); return; }
    for (int i = 0; i < 2; i++) {
        ENC[i]->update();
        E->cal.signos.a0[i]  = ENC[i]->getAngle();
        E->cal.signos.dir[i] = (int)E->prod.nvs.sentido[i];
    }
    E->cal.signos.t0_us  = esp_timer_get_time();
    E->cal.signos.activo = 1;
    avisar(AV_EQ_R_INICIO, -1, 0, 0.0f);
}

/* e: empieza la medida de theta0 */
static void orden_eq_th0(int est)
{
    if (s_eq_sesion) {
        if (!E->eq.on)                                 { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); return; }
        if (E->cal.th0_med.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); return; }
        if (E->alt.rampa.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_RAMPA, 0); return; }
        if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2)    { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_SEG, 0); return; }
        if (E->alt.post < 0)                        { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_POSTURA, 0); return; }
        eq_imu_t f;
        eq_foto(&f);
        memset(&E->cal.th0_med, 0, sizeof(E->cal.th0_med));
        E->cal.th0_med.en_eq    = 1;
        E->cal.th0_med.post     = E->alt.post;
        E->cal.th0_med.ult_t_rv = f.t_rv_us;
        E->cal.th0_med.t0_us    = esp_timer_get_time();
        E->cal.th0_med.activo   = 1;
        E->alt.e_post = E->cal.th0_med.post;
        avisar(AV_EQ_E_INICIO, -1, 1, 0.0f);
        return;
    }
    if (est != EST_ARMADO && est != EST_LAZO) { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); return; }
    if (E->cal.th0_med.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); return; }
    eq_imu_t f;
    eq_foto(&f);
    E->eq.th0_ok = false;
    memset(&E->cal.th0_med, 0, sizeof(E->cal.th0_med));
    E->cal.th0_med.ult_t_rv = f.t_rv_us;
    E->cal.th0_med.t0_us    = esp_timer_get_time();
    E->cal.th0_med.activo   = 1;
    avisar(AV_EQ_E_INICIO, -1, 0, 0.0f);
}

/* q: entra en equilibrio o sale */
static void orden_eq_q(int est)
{
    if (s_eq_sesion) { eq_cerrar(EQM_TECLA_Q); return; }
    float valor = 0.0f;
    const uint8_t rz = eq_entrar(est, &valor);
    if (rz != 0) avisar(AV_EQ_RECHAZO, 'q', rz, valor);
}

/* T: pulso de par en equilibrio */
static void orden_eq_pulso(void)
{
    if (!s_eq_sesion || !E->eq.on) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_NO_EQ, 0); return; }
    if (E->ensayos.pulso.estado != 0)       { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_YA, 0); return; }
    const int64_t ahora = esp_timer_get_time();
    const float desde_s = (float)(ahora - E->eq.t0_us) / US_POR_S;
    if (desde_s < (float)EQ_PULSO_ESPERA_MS / 1000.0f) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ESPERA, desde_s); return; }
    eq_imu_t f;
    eq_foto(&f);
    const float err = f.pitch_gr - E->eq.th0_gr;
    if (fabsf(err) >= EQ_PULSO_ERR_INI_GR) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ERR, err); return; }
    E->ensayos.pulso.k++;
    E->ensayos.pulso.amp = EQ_PULSO_V[E->ensayos.pulso_idx];
    E->ensayos.pulso.t_entrada_s = desde_s;
    E->ensayos.pulso.n = 0;
    E->ensayos.pulso.u_max = 0.0f;
    E->ensayos.pulso.n_sat = 0;
    E->ensayos.pulso.th0_ini = E->eq.th0_gr;
    E->ensayos.pulso.interrumpido = false;
    E->ensayos.pulso.motivo_fin = 0;
    E->ensayos.pulso.kp = EQ_KP[E->eq.kp_idx];
    E->ensayos.pulso.kd = E->eq.kd_v;
    E->ensayos.pulso.kv = EQ_KV[E->eq.kv_idx];
    E->ensayos.pulso.trim = EQ_TRIM[E->eq.trim_idx];
    E->ensayos.pulso.imu_hz = IMU_HZ_ESC[E->imu.hz_aplicada];
    E->ensayos.pulso.t0_us = ahora;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->ensayos.pulso.estado = 1;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    avisar(AV_EQ_PULSO_INI, -1, 0, desde_s);
    if (E->pos.seg.estado == 0) seg_empezar(1, E->ensayos.pulso.k, ahora, E->pos.x_cm, E->pos.xref_cm);
}

/* f/F d/D y/Y: ganancias de la ley */
static void orden_eq_ganancias(orden_t o)
{
    volatile int *idx;
    int n;
    const bool sube = (o == ORD_EQ_KP_SUBE || o == ORD_EQ_KD_SUBE || o == ORD_EQ_KV_SUBE);
    if (o == ORD_EQ_KD_SUBE || o == ORD_EQ_KD_BAJA) {
        const float kv_ahora = E->eq.kd_v;
        int k = -1;
        if (sube) { for (int j = 0; j < EQ_N_KD; j++)      if (EQ_KD[j] > kv_ahora + 1e-3f) { k = j; return; } }
        else      { for (int j = EQ_N_KD - 1; j >= 0; j--) if (EQ_KD[j] < kv_ahora - 1e-3f) { k = j; return; } }
        if (k < 0) return;
        g_eq_kd_idx = k;
        E->eq.kd_v = EQ_KD[k];
        const int p = E->alt.post;
        if (p >= 0 && !E->alt.rampa.activo) {
            E->alt.kd[p] = EQ_KD[k];
            E->alt.kd_ok[p] = 1;
            E->alt.kd_mano[p] = 1;
        }
        avisar(AV_EQ_GANANCIAS, -1, 0, 0.0f);
        return;
    }
    if (o == ORD_EQ_KP_SUBE || o == ORD_EQ_KP_BAJA) { idx = &E->eq.kp_idx; n = EQ_N_KP; }
    else                                            { idx = &E->eq.kv_idx; n = EQ_N_KV; }
    const int k = *idx + (sube ? 1 : -1);
    if (k < 0 || k >= n) return;
    *idx = k;
    avisar(AV_EQ_GANANCIAS, -1, 0, 0.0f);
}

/* l: mide la tabla de correccion del encoder */
static void orden_medir_tabla(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_TABLA_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    medir_tabla(0);
    medir_tabla(1);
    nvs_marcha(0);
}

/* L: graba la tabla en la NVS */
static void orden_grabar_tabla(int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
        avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return;
    }
    if (!E->hw.lut_on[0] || !E->hw.lut_on[1]) { avisar(AV_TABLA_NVS, -1, 0, 0); return; }
    const esp_err_t r = grabar_tablas();
    avisar(AV_TABLA_NVS, -1, (uint8_t)(r == ESP_OK ? 1 : 2), (float)r);
}

/* x: prueba de linealidad del encoder */
static void orden_linealidad(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_LIN_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    linealidad(0);
    linealidad(1);
    nvs_marcha(0);
}

/* c: busqueda de initFOC */
static void orden_calibrar(int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    avisar(AV_CAL_AVISO, -1, 0, (float)ESPERA_CAL_MS);
    vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
    nvs_marcha(1);
    calibrar(0);
    calibrar(1);
    nvs_marcha(0);
}

/* k: graba el resultado de c */
static void orden_grabar_cal(int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
        avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return;
    }
    if (E->cal.initfoc[0].hecha != 1 || E->cal.initfoc[1].hecha != 1) { avisar(AV_RECHAZO, -1, RZ_SIN_CAL, 0); return; }
    const float  cero[2]    = { E->cal.initfoc[0].cero, E->cal.initfoc[1].cero };
    const int8_t sentido[2] = { (int8_t)E->cal.initfoc[0].sentido, (int8_t)E->cal.initfoc[1].sentido };
    const esp_err_t r = grabar_nvs_valores(cero, sentido);
    avisar(AV_NVS, -1, (uint8_t)(r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO), (float)r);
}

/* i: arma (drivers, encoders, motores sin par) */
static void orden_armar(int est)
{
    if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_YA_ARMADO, 0); return; }
    uint8_t fallos = 0;
    for (int i = 0; i < 2; i++) {
        gpio_set_level((gpio_num_t)FOC[i].en, 0);
        DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
        DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
        if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) {
            fallos |= (uint8_t)(1u << i);
        }
        DRV[i]->disable();
        BLDCMotor *m = MOT[i];
        m->linkDriver(DRV[i]);
        m->linkSensor(ENC[i]);
        m->controller        = MotionControlType::angle;
        m->torque_controller = TorqueControlType::voltage;
        m->foc_modulation    = FOCModulationType::SinePWM;
        m->PID_velocity.P    = P_VEL_ESCALON[E->robot.p_idx];
        m->PID_velocity.I    = I_VEL;
        m->PID_velocity.D    = 0.0f;
        m->LPF_velocity.Tf   = TF_VEL_S;
        m->P_angle.P         = P_ANG;
        m->P_angle.D         = D_ANG;
        m->velocity_limit    = VEL_LIMITE_RAD_S;
        m->voltage_sensor_align = V_ALINEACION;
        fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);
        m->useMonitoring(consola);
    }
    if (fallos == 0) {
        E->robot.estado = EST_ARMADO;
        avisar(AV_ARMADO, -1, 0, 0);
    } else {
        avisar(AV_ARMADO_FALLO, -1, fallos, 0);
    }
}

/* g: arranque de produccion */
static void orden_arrancar(int est)
{
    if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    if (est != EST_ARMADO)  { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    if (!E->prod.ok)         { avisar(AV_RECHAZO, -1, RZ_SIN_NVS, 0); return; }
    avisar(AV_ARRANCANDO, -1, 0, 0);
    arrancar_produccion();
}

/* a: objetivo +20 grados en modo angulo */
static void orden_obj(int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    E->robot.obj_20 = !E->robot.obj_20;
    for (int i = 0; i < 2; i++) {
        MOT[i]->target = g_base[i] + (E->robot.obj_20 ? OBJ_AMPLITUD_RAD : 0.0f);
    }
    avisar(AV_OBJ, -1, 0, 0);
}

/* +/-: escalon de tension */
static void orden_escalon_uq(orden_t o, int est, int64_t *t_pico_us)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }   /* el bloqueo va SIEMPRE a 2,8 V */
    const int e = E->robot.escalon + (o == ORD_SUBIR ? 1 : -1);
    if (e >= N_ESCALONES) { avisar(AV_RECHAZO, -1, RZ_TECHO, 0); return; }
    if (e < 0)            { avisar(AV_RECHAZO, -1, RZ_SUELO, 0); return; }
    E->robot.escalon = e;
    fijar_uq_max(MOT[0], UQ_ESCALON[e]);
    fijar_uq_max(MOT[1], UQ_ESCALON[e]);
    if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
    else                      E->robot.pico_queda_s = 0;
    avisar(AV_UQ, -1, 0, 0);
}

/* t: periodo del lazo */
static void orden_periodo(int est)
{
    if (est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    E->robot.periodo = (E->robot.periodo + 1) % N_PERIODOS;
    avisar(AV_PERIODO, -1, 0, 0);
}

/* b: ensayo de 10 minutos */
static void orden_ensayo(int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    g_ensayo_t0_us  = esp_timer_get_time();
    E->ensayos.fin_us = g_ensayo_t0_us + (int64_t)ENSAYO_S * 1000000;
    E->ensayos.en_marcha = 1;
    E->robot.obj_20 = 0;
    for (int i = 0; i < 2; i++) MOT[i]->target = g_base[i];
    avisar(AV_ENSAYO, -1, 0, (float)ENSAYO_S);
}

/* s/v/w: patas enganchadas, barrido lento o rapido */
static void orden_servos(orden_t o, int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_PATAS_LAZO, 0); return; }
    if (o == ORD_SERVO_RAPIDO) { avisar(AV_RECHAZO, -1, RZ_SIN_RAPIDO, 0); return; }
    if (E->alt.rampa.activo) { avisar(AV_RECHAZO, -1, RZ_ALT_RAMPA, 0); return; }
    if (o == ORD_SERVO_ENGANCHAR) {
        for (int i = 0; i < 2; i++) {
            E->servo.pata[i].activo   = !E->servo.pata[i].activo;
            if (E->servo.pata[i].activo) {
                E->servo.pata[i].objetivo_us = SERVO_NOMINAL_US[i];
                E->servo.pata[i].actual_us   = SERVO_NOMINAL_US[i];
                E->servo.pata[i].espera_ms   = 0;
                E->servo.pata[i].modo        = SERVO_PARADO;
            } else {
                E->servo.pata[i].modo = SERVO_PARADO;
            }
        }
        E->alt.post = (E->servo.pata[0].activo && E->servo.pata[1].activo) ? ALT_NOMINAL : -1;
    } else {
        for (int i = 0; i < 2; i++) {
            if (!E->servo.pata[i].activo) {
                E->servo.pata[i].activo      = true;
                E->servo.pata[i].objetivo_us = SERVO_NOMINAL_US[i];
                E->servo.pata[i].actual_us   = SERVO_NOMINAL_US[i];
            }
            if (E->servo.pata[i].modo == SERVO_LENTO) {
                E->servo.pata[i].modo = SERVO_PARADO;
                E->servo.pata[i].objetivo_us = SERVO_NOMINAL_US[i];
            } else {
                E->servo.pata[i].modo = SERVO_LENTO;
            }
            E->servo.pata[i].espera_ms = 0;
        }
        E->alt.post = (E->servo.pata[0].modo == SERVO_LENTO) ? -1 : ALT_NOMINAL;
    }
    avisar(AV_SERVO, -1, 0, 0);
}

/* z: vigilante I2C */
static void orden_vigilante(void)
{
    E->imu.vigilante = !E->imu.vigilante;
    avisar(AV_VIGILANTE, -1, 0, 0);
}

/* < > y X/Y/B del mando: cambio de postura */
static void orden_altura(orden_t o, int est)
{
    const bool sube = (o == ORD_ALT_SUBE);
    const int ir = (o == ORD_ALT_IR_BAJA) ? ALT_BAJA : (o == ORD_ALT_IR_NOMINAL) ? ALT_NOMINAL
                 : (o == ORD_ALT_IR_ALTA) ? ALT_ALTA : -1;
    const int tecla_c = (o == ORD_ALT_IR_BAJA) ? 'X' : (o == ORD_ALT_IR_NOMINAL) ? 'Y'
                      : (o == ORD_ALT_IR_ALTA) ? 'B' : (sube ? '>' : '<');
    const bool en_eq = s_eq_sesion && E->eq.on;
    const int64_t ahora = esp_timer_get_time();
    if (s_eq_sesion && !E->eq.on)                          { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_ESTADO, 0); return; }
    if (!en_eq && est != EST_REPOSO && est != EST_ARMADO) { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_ESTADO, 0); return; }
    if (E->alt.rampa.activo)                                    { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_RAMPA, 0); return; }
    if (E->cal.pend_activa)                                 { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_OCUPADO, 0); return; }
    bool patas_ok = E->servo.ledc_ok;
    for (int i = 0; i < 2; i++) {
        if (!E->servo.pata[i].activo || E->servo.pata[i].modo != SERVO_PARADO ||
            E->servo.pata[i].actual_us != E->servo.pata[i].objetivo_us) patas_ok = false;
    }
    if (!patas_ok)                                     { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_PATAS, 0); return; }
    if (en_eq) {
        if (ir >= 0 && (E->alt.seg.estado == 1 || E->alt.seg.estado == 2) && !E->alt.rampa.activo) alt_seg_cerrar(true, 253);
        if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2)        { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_SEG, 0); return; }
        if (E->ensayos.pulso.estado != 0 || E->giro.seg.estado == 1 || E->cal.th0_med.activo ||
            (ahora - E->eq.t0_us) < (int64_t)EQ_RAMPA_MS * 1000) {
            avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_OCUPADO, 0);
            return;
        }
    }
    const int a = (ir >= 0) ? ((ir == E->alt.post) ? -1 : ir) : alt_destino(sube ? 1 : 0);
    if (a < 0)                                         { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_TOPE, 0); return; }
    const int de = E->alt.post;
    if (en_eq) {
        if (E->alt.seg.estado == 3) alt_seg_cerrar(true, 253);
        if (E->alt.tabla_modo == ALT_TABLA_INTERP) {
            const float b = alt_base_actual();
            if (E->pos.on) { E->pos.th0_base = b; E->pos.int_gr = 0.0f; }
            s_alt_i_th0_0 = b;
            s_alt_i_kd0 = E->eq.kd_v;
        }
    }
    alt_rampa_empezar(a, ahora);
    if (en_eq) alt_seg_empezar(0, ahora, de, a, E->alt.rampa.dur_s);
}

/* =: 30 s quieto */
static void orden_alt_quieto(void)
{
    if (!(s_eq_sesion && E->eq.on))                        { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_NO_EQ, 0); return; }
    if (E->alt.rampa.activo)                                    { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_RAMPA, 0); return; }
    if (E->alt.seg.estado == 1 || E->alt.seg.estado == 2)            { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_SEG, 0); return; }
    if (E->alt.seg.estado == 3) alt_seg_cerrar(true, 253);
    alt_seg_empezar(1, esp_timer_get_time(), E->alt.post, E->alt.post, 0.0f);
}

/* M: serie del ensayo de arranque */
static void orden_arr(int est)
{
    if (est != EST_LAZO || s_eq_sesion || E->ensayos.en_marcha || E->ensayos.bloqueo) { avisar(AV_RECHAZO, -1, RZ_ARR_ESTADO, 0); return; }
    E->robot.escalon = ESCALON_CONTINUO;                    /* fuera el pico de 4,2 V si lo hubiera */
    E->robot.pico_queda_s = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset((void *)&E->ensayos.arr, 0, sizeof(E->ensayos.arr));
    E->ensayos.arr.objetivo = E->ensayos.arr_obj;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);   /* 2,8 V: la rampa nunca pasa de 1,5 */
        if (!arr_usa(i)) continue;
        m->target = 0.0f;                            /* 0 V antes de cambiar de modo: sin golpe */
        m->controller = MotionControlType::torque;
    }
    E->ensayos.arr.a_serie = arr_angulo();
    E->ensayos.arr.fase = 0;
    E->ensayos.arr.t_fase_us = esp_timer_get_time();
    E->ensayos.arr.activo = 1;
    avisar(AV_ARR_INI, E->ensayos.arr.objetivo, 0, 0.0f);
}

/* 1/2: prueba de motor bloqueado */
static void orden_bloqueo(orden_t o, int est)
{
    if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); return; }
    if (E->ensayos.en_marcha)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); return; }
    if (E->ensayos.bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); return; }
    const int k = (o == ORD_BLOQUEO1) ? 0 : 1;
    E->robot.escalon = ESCALON_CONTINUO;
    fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
    fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
    E->robot.pico_queda_s = 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    memset(&E->ensayos.bloqueo_med, 0, sizeof(E->ensayos.bloqueo_med));
    E->ensayos.bloqueo_med.activo = 1;
    E->ensayos.bloqueo_med.motor  = k;
    E->ensayos.bloqueo_med.t0_us  = esp_timer_get_time();
    E->ensayos.bloqueo_med.base   = MOT[k]->shaft_angle;
    portEXIT_CRITICAL(&E->sync.mux_lazo);
    MOT[k]->target = E->ensayos.bloqueo_med.base + BLOQUEO_OBJ_RAD;
    E->ensayos.bloqueo = 1;
    E->ensayos.bloqueos++;
    avisar(AV_BLOQUEO, k, 0, E->ensayos.bloqueo_med.base * RAD_A_GRADOS);
}

/* n/N: graba o borra los datos de produccion */
static void orden_nvs(orden_t o, int est)
{
    if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); return; }
    const esp_err_t r = (o == ORD_GRABAR_NVS) ? grabar_nvs_produccion() : borrar_nvs_produccion();
    const nvs_res_t res = (o == ORD_GRABAR_NVS) ? (r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO)
                                                : (r == ESP_OK ? NVS_BORRADO : NVS_BORRADO_FALLO);
    avisar(AV_NVS, -1, (uint8_t)res, (float)r);
}

/* p/o: ganancia P del lazo de velocidad */
static void orden_p_vel(orden_t o, int est)
{
    if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); return; }
    const int k = E->robot.p_idx + (o == ORD_P_BAJA ? 1 : -1);
    if (k >= N_P_VEL) { avisar(AV_RECHAZO, -1, RZ_P_SUELO, 0); return; }
    if (k < 0)        { avisar(AV_RECHAZO, -1, RZ_P_TECHO, 0); return; }
    E->robot.p_idx = k;
    motor1.PID_velocity.P = P_VEL_ESCALON[k];
    motor2.PID_velocity.P = P_VEL_ESCALON[k];
    avisar(AV_P, -1, 0, 0);
}

/* ESPACIO: quita el par y vuelve a ARMADO */
static void orden_parar(int est)
{
    if (est == EST_REPOSO) {
        alt_rampa_parar(EQM_ESPACIO);
        avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0);
        return;
    }
    if (s_eq_sesion) eq_cerrar(EQM_ESPACIO);
    alt_rampa_parar(EQM_ESPACIO);
    parar_todo();
    E->ensayos.en_marcha = 0;
    for (int i = 0; i < 2; i++) {
        E->servo.pata[i].modo = SERVO_PARADO;
        E->servo.pata[i].objetivo_us = E->servo.pata[i].actual_us;
    }
    E->robot.estado = EST_ARMADO;
    avisar(AV_PARA, -1, 0, 0);
}

static void aplicar_orden(orden_t o, int64_t *t_pico_us)
{
    const int est = E->robot.estado;

    if (!E->ensayos.ok && !orden_del_final(o)) {
        avisar(AV_RECHAZO, -1, RZ_NO_MANUAL, 0);
        return;
    }

    if (s_eq_sesion) {
        switch (o) {
        case ORD_SUBIR: case ORD_BAJAR: case ORD_OBJ: case ORD_ENSAYO:
        case ORD_BLOQUEO1: case ORD_BLOQUEO2: case ORD_PERIODO: case ORD_P_BAJA: case ORD_P_SUBE:
        case ORD_ARR:
        case ORD_CALIBRAR: case ORD_LINEALIDAD: case ORD_MEDIR_TABLA: case ORD_GRABAR_TABLA:
        case ORD_GRABAR_NVS: case ORD_BORRAR_NVS: case ORD_GRABAR_CAL:
        case ORD_SERVO_ENGANCHAR: case ORD_SERVO_LENTO: case ORD_SERVO_RAPIDO:
            avisar(AV_RECHAZO, -1, RZ_EQ, 0);
            return;
        case ORD_EQ_SIGNOS:
            avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_ESTADO, 0);
            return;
        default:
            break;
        }
    }
    if (E->cal.signos.activo && (o == ORD_ARRANCAR || o == ORD_CALIBRAR || o == ORD_LINEALIDAD || o == ORD_MEDIR_TABLA)) {
        avisar(AV_RECHAZO, -1, RZ_R_EN_MARCHA, 0);
        return;
    }
    if (E->ensayos.arr.activo && o != ORD_PARAR && o != ORD_VIGILANTE) {
        avisar(AV_RECHAZO, -1, RZ_ARR, 0);
        return;
    }

    switch (o) {
    case ORD_EQ_SIGNOS: orden_eq_signos(est); break;
    case ORD_EQ_TH0: orden_eq_th0(est); break;
    case ORD_EQ_Q: orden_eq_q(est); break;
    case ORD_EQ_PULSO: orden_eq_pulso(); break;
    case ORD_EQ_KP_SUBE: case ORD_EQ_KP_BAJA:
    case ORD_EQ_KD_SUBE: case ORD_EQ_KD_BAJA:
    case ORD_EQ_KV_SUBE: case ORD_EQ_KV_BAJA: orden_eq_ganancias(o); break;
    case ORD_MEDIR_TABLA: orden_medir_tabla(est); break;
    case ORD_GRABAR_TABLA: orden_grabar_tabla(est); break;
    case ORD_LINEALIDAD: orden_linealidad(est); break;
    case ORD_CALIBRAR: orden_calibrar(est); break;
    case ORD_GRABAR_CAL: orden_grabar_cal(est); break;
    case ORD_ARMAR: orden_armar(est); break;
    case ORD_ARRANCAR: orden_arrancar(est); break;
    case ORD_OBJ: orden_obj(est); break;
    case ORD_SUBIR:
    case ORD_BAJAR: orden_escalon_uq(o, est, t_pico_us); break;
    case ORD_PERIODO: orden_periodo(est); break;
    case ORD_ENSAYO: orden_ensayo(est); break;
    case ORD_SERVO_ENGANCHAR:
    case ORD_SERVO_LENTO:
    case ORD_SERVO_RAPIDO: orden_servos(o, est); break;
    case ORD_VIGILANTE: orden_vigilante(); break;
    case ORD_ALT_BAJA:
    case ORD_ALT_SUBE:
    case ORD_ALT_IR_BAJA:
    case ORD_ALT_IR_NOMINAL:
    case ORD_ALT_IR_ALTA: orden_altura(o, est); break;
    case ORD_ALT_QUIETO: orden_alt_quieto(); break;
    case ORD_ARR: orden_arr(est); break;
    case ORD_BLOQUEO1:
    case ORD_BLOQUEO2: orden_bloqueo(o, est); break;
    case ORD_GRABAR_NVS:
    case ORD_BORRAR_NVS: orden_nvs(o, est); break;
    case ORD_P_BAJA:
    case ORD_P_SUBE: orden_p_vel(o, est); break;
    case ORD_PARAR: orden_parar(est); break;
    }
}

/* El perro guardian ha visto el lazo parado: corta (o cierra la sesion) desde aqui */
static void lazo_perro_pendiente(void)
{
    if (g_perro_pend) {
        g_perro_pend = 0;
        if (E->robot.estado == EST_LAZO) cortar(-1, CORTE_PERRO, (float)EQ_PERRO_MS);
        else if (s_eq_sesion)     eq_cerrar((uint8_t)(EQM_CORTE + CORTE_PERRO));
    }
}

/* Ensayo de 10 minutos: alterna el objetivo cada PASO_OBJ_S */
static void lazo_ensayo_10min(int64_t t0)
{
        const int fase = (int)((t0 - g_ensayo_t0_us) / ((int64_t)PASO_OBJ_S * 1000000));
        const bool alto = (fase & 1) != 0;
        for (int i = 0; i < 2; i++) {
            MOT[i]->target = g_base[i] + (alto ? OBJ_AMPLITUD_RAD : 0.0f);
        }
}

/* FOC de los dos motores, midiendo lo que tarda cada trozo */
static void lazo_foc(uint32_t lf[2], uint32_t mv[2], uint32_t i2c[2])
{
    for (int i = 0; i < 2; i++) {
        const int64_t a = esp_timer_get_time();
        MOT[i]->loopFOC();
        const int64_t b = esp_timer_get_time();
        MOT[i]->move();
        const int64_t c = esp_timer_get_time();
        lf[i]  = (uint32_t)(b - a);
        mv[i]  = (uint32_t)(c - b);
        i2c[i] = ENC[i]->us_lectura;
    }
}

/* Prueba de motor bloqueado: acumula y la cierra a los BLOQUEO_MS */
static void lazo_bloqueo(int64_t t0)
{
        const int k = E->ensayos.bloqueo_med.motor;
        BLDCMotor *m = MOT[k];
        const float uq  = m->voltage.q;
        const float auq = fabsf(uq);
        const float mov = m->shaft_angle - E->ensayos.bloqueo_med.base;
        portENTER_CRITICAL(&E->sync.mux_lazo);
        E->ensayos.bloqueo_med.n++;
        if (auq >= BLOQUEO_SAT * UQ_ESCALON[ESCALON_CONTINUO]) E->ensayos.bloqueo_med.n_sat++;
        if (auq > E->ensayos.bloqueo_med.uq_max) E->ensayos.bloqueo_med.uq_max = auq;
        E->ensayos.bloqueo_med.uq_sum += auq;
        if (fabsf(mov) > E->ensayos.bloqueo_med.mov_max) E->ensayos.bloqueo_med.mov_max = fabsf(mov);
        E->ensayos.bloqueo_med.uq = uq; E->ensayos.bloqueo_med.ua = m->Ua; E->ensayos.bloqueo_med.ub = m->Ub; E->ensayos.bloqueo_med.uc = m->Uc; E->ensayos.bloqueo_med.mov = mov;
        const bool fin = (t0 - E->ensayos.bloqueo_med.t0_us) >= (int64_t)BLOQUEO_MS * 1000;
        if (fin) {
            E->ensayos.bloqueo_med.ms = (int)((t0 - E->ensayos.bloqueo_med.t0_us) / 1000);
            E->ensayos.bloqueo_med.activo = 0;
        }
        portEXIT_CRITICAL(&E->sync.mux_lazo);
        if (fin) {
            m->target = E->ensayos.bloqueo_med.base;
            E->ensayos.bloqueo = 0;
            avisar(AV_BLOQUEO_FIN, k, 0, 0.0f);
        }
}

/* Cortes por motor: error de posicion, I2C y velocidad */
static void lazo_cortes_motor(void)
{
    for (int i = 0; i < 2 && E->robot.estado == EST_LAZO; i++) {
        BLDCMotor *m = MOT[i];
        const float err = m->target - m->shaft_angle;
        const float lim_err = E->ensayos.bloqueo ? CORTE_ERR_BLOQUEO_RAD : CORTE_ERR_RAD;
        if (!s_eq_sesion && !(E->ensayos.arr.activo && arr_usa(i)) && fabsf(err) > lim_err) {
            cortar(i, CORTE_ERROR, err * RAD_A_GRADOS);
        } else if (ENC[i]->seguidos >= CORTE_I2C_SEGUIDAS) {
            cortar(i, CORTE_I2C, (float)ENC[i]->seguidos);
        } else {
            if (fabsf(m->shaft_velocity) > CORTE_VEL_RAD_S) g_vel_alta_ms[i]++;
            else                                            g_vel_alta_ms[i] = 0;
            if (g_vel_alta_ms[i] >= CORTE_VEL_MS) cortar(i, CORTE_VELOCIDAD, m->shaft_velocity);
        }
    }
}

/* Fin del escalon de pico de tension a los T_PICO_MS */
static void lazo_pico(int64_t t0, int64_t t_pico_us)
{
    if (E->robot.estado == EST_LAZO && E->robot.escalon == N_ESCALONES - 1) {
        const int64_t queda_us = (int64_t)T_PICO_MS * 1000 - (t0 - t_pico_us);
        if (queda_us <= 0) {
            E->robot.escalon = ESCALON_CONTINUO;
            fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
            fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
            E->robot.pico_queda_s = 0;
            avisar(AV_PICO_FIN, -1, 0, 0);
        } else {
            E->robot.pico_queda_s = (int)((queda_us + 999999) / 1000000);
        }
    }
}

/* Medidas de carga de esta pasada: ventana de 1 s y peor caso por periodo */
static void lazo_medir(uint32_t calc, uint32_t dt, uint32_t periodo_us, uint32_t pasada_larga,
                       const uint32_t lf[2], const uint32_t mv[2], const uint32_t i2c[2])
{
    const uint32_t suma_trozos = lf[0] + mv[0] + lf[1] + mv[1];
    const uint32_t resto = (calc > suma_trozos) ? (calc - suma_trozos) : 0;
    portENTER_CRITICAL(&E->sync.mux_lazo);
    E->medida.vent.n++;
    if (dt > E->medida.vent.dt_max) E->medida.vent.dt_max = dt;
    E->medida.vent.calc_sum += calc;
    if (calc > E->medida.vent.calc_max) E->medida.vent.calc_max = calc;
    E->medida.vent.resto_sum += resto;
    if (resto > E->medida.vent.resto_max) E->medida.vent.resto_max = resto;
    for (int i = 0; i < 2; i++) {
        E->medida.vent.lf_sum[i] += lf[i];
        if (lf[i] > E->medida.vent.lf_max[i]) E->medida.vent.lf_max[i] = lf[i];
        E->medida.vent.mv_sum[i] += mv[i];
        if (mv[i] > E->medida.vent.mv_max[i]) E->medida.vent.mv_max[i] = mv[i];
        E->medida.vent.i2c_sum[i] += i2c[i];
        if (i2c[i] > E->medida.vent.i2c_max[i]) E->medida.vent.i2c_max[i] = i2c[i];
        const float pos = MOT[i]->shaft_angle - g_base[i];
        const float auq = fabsf(MOT[i]->voltage.q);
        if (E->medida.vent.n == 1 || pos < E->medida.vent.pos_min[i]) E->medida.vent.pos_min[i] = pos;
        if (E->medida.vent.n == 1 || pos > E->medida.vent.pos_max[i]) E->medida.vent.pos_max[i] = pos;
        E->medida.vent.pos_sum[i] += pos;
        if (auq > E->medida.vent.uq_max[i]) E->medida.vent.uq_max[i] = auq;
        E->medida.vent.uq_sum[i] += auq;
    }
    if (calc > periodo_us)                           E->medida.vent.sobre_T++;
    if (calc > (uint32_t)(MARGEN_CABE * periodo_us)) E->medida.vent.sobre_08T++;
    E->medida.vent.pasada_larga += pasada_larga;

    acum_t *ac = &E->medida.periodos[E->robot.periodo];
    ac->n++;
    if (calc > ac->calc_max) ac->calc_max = calc;
    if (dt > ac->dt_max) ac->dt_max = dt;
    if (resto > ac->resto_max) ac->resto_max = resto;
    if (calc > periodo_us)                           ac->sobre_T++;
    if (calc > (uint32_t)(MARGEN_CABE * periodo_us)) ac->sobre_08T++;
    for (int i = 0; i < 2; i++) {
        if (lf[i] > ac->lf_max[i]) ac->lf_max[i] = lf[i];
        if (mv[i] > ac->mv_max[i]) ac->mv_max[i] = mv[i];
        if (i2c[i] > ac->i2c_max[i]) ac->i2c_max[i] = i2c[i];
    }
    portEXIT_CRITICAL(&E->sync.mux_lazo);
}

/* Tarea del lazo: ordenes, ley, FOC de los dos motores, cortes y medida del tiempo de cada pasada */
void tarea_lazo(void *arg)
{
    (void)arg;
    int64_t t_prev = esp_timer_get_time();
    int64_t t_pico_us = 0;

    for (;;) {
        const int64_t t_ord0 = esp_timer_get_time();
        orden_t o;
        while (xQueueReceive(E->sync.q_orden, &o, 0) == pdTRUE) {
            aplicar_orden(o, &t_pico_us);
        }
        const int64_t t0 = esp_timer_get_time();
        const bool orden_larga = (t0 - t_ord0) > ORDEN_LARGA_US;
        if (orden_larga) t_prev = t0;

        lazo_perro_pendiente();
        eq_e_muestrear(t0);
        alt_rampa_pasada(t0);

        const bool en_lazo = (E->robot.estado == EST_LAZO);
        uint32_t lf[2] = { 0, 0 }, mv[2] = { 0, 0 }, i2c[2] = { 0, 0 };
        uint32_t pasada_larga = 0;
        eq_pasada_t eqp;
        memset(&eqp, 0, sizeof(eqp));

        if (en_lazo) {
            if (E->ensayos.en_marcha) lazo_ensayo_10min(t0);

            if (s_eq_sesion && E->eq.on) eq_ley(t0, &eqp);
            arr_pasada(t0);

            lazo_foc(lf, mv, i2c);

            if (E->ensayos.bloqueo) lazo_bloqueo(t0);

            lazo_cortes_motor();

            lazo_pico(t0, t_pico_us);
        } else if ((E->medida.pasadas_total % PASADAS_ENC_OTRO) == 0) {
            enc1.update();
            enc2.update();
            eq_r_revisar(t0);
        }
        const int64_t t1 = esp_timer_get_time();

        const uint32_t calc = (uint32_t)(t1 - t0);
        const uint32_t dt   = (uint32_t)(t0 - t_prev);
        const uint32_t periodo_us = (uint32_t)PERIODO_MS[E->robot.periodo] * 1000u;
        t_prev = t0;
        E->medida.pasadas_total++;

        if (calc > CORTE_PASADA_US) pasada_larga = 1;

        if (!orden_larga && en_lazo) lazo_medir(calc, dt, periodo_us, pasada_larga, lf, mv, i2c);

        if (eqp.hecha && s_eq_sesion) {
            portENTER_CRITICAL(&E->sync.mux_lazo);
            eqv_sumar(&E->medida.eq_vent, &eqp, dt, calc);
            eqv_sumar(&EQS, &eqp, dt, calc);
            portEXIT_CRITICAL(&E->sync.mux_lazo);
        }

        if (pasada_larga && E->robot.estado == EST_LAZO) {
            cortar(-1, CORTE_PASADA, (float)calc);
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS[E->robot.periodo]));
    }
}

/* Perro guardian: si el lazo lleva EQ_PERRO_MS sin pasar con la ley mandando, corta */
void tarea_perro(void *arg)
{
    (void)arg;
    uint32_t ult = 0;
    int64_t  t_cambio = esp_timer_get_time();
    TickType_t tick = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(EQ_PERRO_TICK_MS));
        const uint32_t p = *(volatile uint32_t *)&E->medida.pasadas_total;
        const int64_t ahora = esp_timer_get_time();
        if (p != ult || !E->eq.on) { ult = p; t_cambio = ahora; continue; }
        if (ahora - t_cambio >= (int64_t)EQ_PERRO_MS * 1000) {
            gpio_set_level((gpio_num_t)FOC[0].en, 0);
            gpio_set_level((gpio_num_t)FOC[1].en, 0);
            E->eq.on = 0;
            g_perro_pend = 1;
            E->robot.perro_disparos = E->robot.perro_disparos + 1;
            t_cambio = ahora;
        }
    }
}

/* Envia una orden a la tarea del lazo */
void enviar(orden_t o)
{
    if (xQueueSend(E->sync.q_orden, &o, 0) != pdTRUE) {
        ESP_LOGW(TAG, "cola de ordenes llena: tecla perdida, repitela");
    }
}

/* Recibe el estado compartido (desde app_main) */
void vega_lazo_iniciar(vega_estado_t *e)
{
    E = e;
}

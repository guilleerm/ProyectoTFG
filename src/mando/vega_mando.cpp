/*
 * VEGA · mando/vega_mando.cpp — el mando de Xbox y el arranque autonomo
 *
 * Al encenderlo, el robot espera 8 s (la VENTANA): si en ese tiempo llega una tecla por la
 * consola o se pulsa BOOT, pasa a MANUAL (el modo de banco, con todas las teclas). Si no, se
 * pone en pie solo y despues obedece al mando. Esta maquina de estados lo hace; corre en la
 * tarea de informe (nucleo 1), una vez por vuelta, y manda ordenes al lazo con enviar().
 *
 * Los estados y por que cambian (entre parentesis, la funcion de cada uno):
 *
 *   VENTANA (md_ventana)        8 s; tecla o BOOT -> MANUAL; si no, -> COMPROBAR
 *   COMPROBAR (md_comprobar)    IMU, NVS, sentido, tabla de posturas y encoders; algo mal -> ABORTADO
 *   PREPARAR (md_preparar)      arma (i), engancha las patas en NOMINAL, pone theta0 de la tabla
 *   ESPERA_ERGUIDO (md_espera)  espera a que lo sujetes derecho y quieto 2 s, manda g -> MOTORES
 *   MOTORES (md_motores)        espera a que g cierre el lazo -> ENTRAR; si no llega -> ABORTADO
 *   ENTRAR (md_entrar)          manda q -> QUIETO; si se rechaza, vuelve a ESPERA (3 veces -> ABORTADO)
 *   QUIETO / CONDUCE / ALTURA   en equilibrio (md_equilibrando): el stick conduce, X/Y/B cambian
 *                               de altura; si el equilibrio cae -> CORTADO
 *   CORTADO (md_cortado)        motores sin par; mantener A 1 s -> PREPARAR (otra vez)
 *   ABORTADO (md_abortado)      repite el motivo cada pocos segundos
 *   MANUAL                      la maquina no hace nada: manda la consola
 *
 *   LB + RB a la vez, en cualquier estado: corta al momento desde el hilo BLE (mando_matar).
 *   ESPACIO durante el arranque (PREPARAR a ENTRAR) -> CORTADO.
 *   Q Q (dos Q en 1 s) en QUIETO, ESPERA_ERGUIDO, CORTADO o ABORTADO -> MANUAL.
 *
 * Contenido:
 *   1. Estado interno         5. Teclas en modo mando
 *   2. Utilidades             6. Lo que se mira en cada vuelta: eventos, LB+RB, stick, botones, BOOT
 *   3. NVS y LB + RB          7. Un estado, una funcion
 *   4. Tramos de conduccion   8. La maquina (mando_tick) y la linea C
 *
 * El enlace BLE en si (Bluepad32) esta en mando_bp32.c; aqui solo se usa su interfaz.
 */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "esp_log.h"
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
#include "mando_bp32.h"
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_imu.h"
#include "vega_nvs.h"
#include "vega_lazo.h"
#include "vega_mando.h"

static const char *TAG = "robot";
static vega_estado_t *E = NULL;


/* ======================================================================================
 * 1. Estado interno
 * ====================================================================================== */

/* Estados de la maquina del mando */
typedef enum { MD_VENTANA, MD_COMPROBAR, MD_PREPARAR, MD_ESPERA, MD_MOTORES, MD_ENTRAR, MD_QUIETO,
               MD_CONDUCE, MD_ALTURA, MD_CORTADO, MD_ABORTADO, MD_MANUAL, MD_N } md_est_t;

/* Un tramo de conduccion (tecla !) */
typedef struct {
    float t0_s, dur_s, tope, v_media, x_cm, psi_gr, u_media, u_max, dx_max;
    uint32_t n, n_v, n_sat;
    float v_suma, u_suma, x0;
} md_tramo_t;
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);

static float md_t_s(int64_t t);
static void md_cambiar(md_est_t e, int64_t ahora);
static bool md_motores_sin_par(void);
static void md_abortar(const char *motivo, int64_t ahora);
static bool md_erguido(int64_t ahora, bool enlace, bool centrado, float *dp, float *rl, float *gyg);
static float md_zona_muerta(float n);
static void md_mac_txt(const uint8_t *m, char *b);
static void md_nvs_tick(void);
static void md_tramo_cerrar(void);
static void md_tramo_tick(int64_t ahora, float dt);
static void md_volcar(void);

/* LB+RB: contador que sube el hilo BLE (mando_matar) y atiende md_matar_tick */
static volatile uint32_t g_md_matar = 0;
static bool s_md_enganchado = false;    /* el stick vale: se engancha tras 1 s centrado */
static bool s_md_avisado = false;       /* ya se ha dicho que el stick no esta centrado */
static int64_t s_md_centrado_desde = 0;
static const char *const MD_NOMBRE[MD_N] = { "VENTANA", "COMPROBAR", "PREPARAR", "ESPERA_ERGUIDO", "MOTORES",
                                             "ENTRAR", "QUIETO", "CONDUCE", "ALTURA", "CORTADO", "ABORTADO",
                                             "MANUAL" };
/* Estado actual, desde cuando, y el motivo si se ha abortado */
static md_est_t s_md = MD_VENTANA;
static int64_t  s_md_t_est = 0;
static const char *s_md_motivo = "";
static char     s_md_motivo_buf[96];
/* Veces que se ha rechazado la q en este arranque */
static int      s_md_rechazos = 0;
static uint32_t s_md_err_enc0[2] = { 0, 0 };
/* fallos I2C al empezar la ventana */
static float    s_md_tt[5] = { -1.0f, -1.0f, -1.0f, -1.0f, -1.0f };   /* fin ventana, patas, erguido, g fin, EQUILIBRIO */
/* Tramos de conduccion guardados (tecla !) y el que esta abierto */
static md_tramo_t s_tramos[MANDO_N_TRAMOS];
static int s_tramo_n = 0;
static md_tramo_t s_tramo;
static bool s_tramo_abierto = false;
static int64_t s_tramo_cero_desde = 0;

/* Lo que cada funcion recuerda de una vuelta a la siguiente */
static int64_t  s_md_t_q = 0;               /* mando_filtrar_tecla: hora de la primera Q */
static uint32_t s_md_matar_visto = 0;       /* md_matar_tick: ultimo LB+RB atendido */
static bool     s_md_enlace_prev = false;   /* md_leer_stick: enlace en la vuelta anterior */
static uint16_t s_md_b_prev = 0;            /* md_botones: botones en la vuelta anterior */
static int64_t  s_md_t_stick = 0;           /* md_botones: ultima linea del stick */
static int64_t  s_md_ref0_desde = 0;        /* md_botones: desde cuando las referencias valen 0 */
static int64_t  s_md_boot_desde = 0;        /* md_boot: desde cuando esta pulsado BOOT */
static bool     s_md_boot_hecho = false;    /* md_boot: ya se atendio esta pulsacion */
static int64_t  s_md_t_prev = 0;            /* mando_tick: hora de la vuelta anterior */
static int64_t  s_md_erg_desde = 0, s_md_no_erg_desde = 0;   /* mando_tick: desde cuando esta (o no) erguido */
static int64_t  s_md_q_t = 0;               /* MD_ENTRAR: hora de la q mandada */
static int64_t  s_md_t_cada_s = 0;          /* mando_tick: ultima linea de cada segundo */
static int64_t  s_md_a_desde = 0;           /* MD_ESPERA y MD_CORTADO: desde cuando se mantiene A */
static int      s_md_prep_paso = 0;         /* MD_PREPARAR: paso (0 armar, 1 patas, 2 esperar) */
static int64_t  s_md_t_paso = 0;            /* MD_PREPARAR: hora del paso */

/* ======================================================================================
 * 2. Utilidades
 * ====================================================================================== */

/* Segundos desde t */
static float md_t_s(int64_t t) { return (float)t / US_POR_S; }

/* Cambia el estado del mando y lo dice */
static void md_cambiar(md_est_t e, int64_t ahora)
{
    if (e != s_md) ESP_LOGI(TAG, "MANDO estado %s -> %s", MD_NOMBRE[s_md], MD_NOMBRE[e]);
    s_md = e;
    s_md_t_est = ahora;
    E->mando.modo = (e != MD_VENTANA && e != MD_MANUAL);
    if (e == MD_MANUAL) E->ensayos.ok = 1;
}

/* Si los motores estan sin par */
static bool md_motores_sin_par(void) { return E->robot.estado == EST_REPOSO || E->robot.estado == EST_ARMADO; }

/* Aborta el arranque autonomo con su motivo */
static void md_abortar(const char *motivo, int64_t ahora)
{
    s_md_motivo = motivo;
    ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", motivo);
    if (E->robot.estado != EST_REPOSO) enviar(ORD_PARAR);
    if (E->servo.pata[0].activo || E->servo.pata[1].activo) enviar(ORD_SERVO_ENGANCHAR);
    if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA3);
    md_cambiar(MD_ABORTADO, ahora);
}

/* Erguido: cerca del theta0 de la postura, quieto, IMU fresca y, si hay mando enlazado */
static bool md_erguido(int64_t ahora, bool enlace, bool centrado, float *dp, float *rl, float *gyg)
{
    eq_imu_t f;
    eq_foto(&f);
    *dp = f.pitch_gr - E->eq.th0_gr;
    *rl = f.roll_gr;
    *gyg = f.gy * RAD_A_GRADOS;
    if (!f.valida) return false;
    if (eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) return false;
    if (fabsf(*dp) >= AUTO_ERG_PITCH_GR || fabsf(*rl) >= AUTO_ERG_ROLL_GR || fabsf(*gyg) >= AUTO_ERG_GY_GRS) return false;
    if (enlace && !centrado) return false;
    return true;
}

/* Stick con la zona muerta aplicada */
static float md_zona_muerta(float n)
{
    const float a = fabsf(n);
    if (a < MANDO_ZONA_MUERTA) return 0.0f;
    const float r = (a - MANDO_ZONA_MUERTA) / (1.0f - MANDO_ZONA_MUERTA);
    return (n < 0.0f) ? -r : r;
}

/* Direccion del mando como texto */
static void md_mac_txt(const uint8_t *m, char *b) { sprintf(b, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]); }

/* ======================================================================================
 * 3. NVS del mando y LB + RB
 * ====================================================================================== */

/* Direccion del mando en la NVS: se lee en app_main y se escribe SOLO con los motores sin par */
void md_nvs_leer_mac(void)
{
    uint8_t mac[6] = { 0 };
    const bool ok = nvs_mando_leer(mac);
    mando_bp32_poner_mac(mac, ok);
    char t[20];
    md_mac_txt(mac, t);
    ESP_LOGW(TAG, "MANDO: emparejado guardado en la NVS: %s", ok ? t : "NINGUNO (pulsa # o BOOT 5 s con los motores sin par)");
}

/* Graba o borra la direccion del mando en la NVS, solo con los motores sin par */
static void md_nvs_tick(void)
{
    if (!md_motores_sin_par()) return;
    uint8_t mac[6];
    if (mando_bp32_mac_pendiente(mac)) {
        const esp_err_t r = nvs_mando_grabar(mac);
        char t[20];
        md_mac_txt(mac, t);
        ESP_LOGW(TAG, "MANDO: %s grabado en la NVS: %s", t, esp_err_to_name(r));
        mando_bp32_mac_grabada();
    }
    if (mando_bp32_borrado_pendiente()) {
        const esp_err_t r = nvs_mando_borrar();
        ESP_LOGW(TAG, "MANDO: direccion borrada de la NVS: %s", esp_err_to_name(r));
        mando_bp32_borrado_hecho();
    }
}

/* MATAR desde el hilo BLE (LB + RB): lo mismo que ESPACIO, sin pasar por el lazo */
extern "C" void mando_matar(void)
{
    if (E->robot.estado != EST_REPOSO) {
        hw_quitar_en();
    }
    const orden_t o = ORD_PARAR;
    (void)xQueueSend(E->sync.q_orden, &o, 0);
    g_md_matar = g_md_matar + 1;
}

/* ======================================================================================
 * 4. Tramos de conduccion (tecla !)
 *    Un tramo empieza cuando el stick pide algo y acaba 2 s despues de volver a cero.
 *    Se guarda su duracion, velocidad media, distancia, giro y tension, para comparar.
 * ====================================================================================== */

/* Cierra un tramo de conduccion */
static void md_tramo_cerrar(void)
{
    md_tramo_t *t = &s_tramo;
    t->v_media = t->n_v ? t->v_suma / (float)t->n_v : 0.0f;
    t->u_media = t->n ? t->u_suma / (float)t->n : 0.0f;
    t->x_cm = E->pos.x_cm - t->x0;
    s_tramos[s_tramo_n % MANDO_N_TRAMOS] = *t;
    s_tramo_n++;
    s_tramo_abierto = false;
}

/* Tramos: empiezan cuando el stick pide algo y acaban 2 s despues de volver a 0 */
static void md_tramo_tick(int64_t ahora, float dt)
{
    const bool pide = (E->mando.v_obj != 0.0f || E->mando.w_obj != 0.0f);
    const bool en_eq = (E->eq.on != 0);
    if (!s_tramo_abierto) {
        if (!(pide && en_eq)) return;
        memset(&s_tramo, 0, sizeof(s_tramo));
        s_tramo.t0_s = md_t_s(ahora);
        s_tramo.tope = MANDO_V_MAX_M_S;
        s_tramo.x0 = E->pos.x_cm;
        s_tramo_abierto = true;
        s_tramo_cero_desde = 0;
    }
    md_tramo_t *t = &s_tramo;
    const float v = E->mando.v_ref, u = E->mando.u_abs, dx = fabsf(E->mando.dx_cm);
    t->dur_s = md_t_s(ahora) - t->t0_s;
    t->tope = MANDO_V_MAX_M_S;
    if (fabsf(v) >= MANDO_TRAMO_TOPE_FRAC * t->tope) { t->v_suma += v; t->n_v++; }
    t->u_suma += u;
    t->n++;
    if (u > t->u_max) t->u_max = u;
    if (u >= MANDO_TRAMO_SAT_FRAC * EQ_TECHO_V) t->n_sat++;
    if (dx > t->dx_max) t->dx_max = dx;
    t->psi_gr += E->mando.w_ref * dt;
    if (!en_eq) { md_tramo_cerrar(); return; }
    if (pide) s_tramo_cero_desde = 0;
    else if (s_tramo_cero_desde == 0) s_tramo_cero_desde = ahora;
    else if (ahora - s_tramo_cero_desde >= (int64_t)MANDO_TRAMO_FIN_MS * 1000) md_tramo_cerrar();
}

/* Tecla !: vuelca los tramos de conduccion */
static void md_volcar(void)
{
    ESP_LOGW(TAG, "AUTO tiempos: fin ventana %.1f s, patas %.1f, erguido %.1f, g fin %.1f, EQUILIBRIO %.1f "
                  "(s desde el encendido; -1 = no ha pasado)",
             (double)s_md_tt[0], (double)s_md_tt[1], (double)s_md_tt[2], (double)s_md_tt[3], (double)s_md_tt[4]);
    const int n = (s_tramo_n < MANDO_N_TRAMOS) ? s_tramo_n : MANDO_N_TRAMOS;
    ESP_LOGW(TAG, "MANDO tramos: %d cerrados (se guardan los ultimos %d)%s", s_tramo_n, MANDO_N_TRAMOS,
             s_tramo_abierto ? " + 1 abierto (sale al cerrarse)" : "");
    for (int k = 0; k < n; k++) {
        const int idx = (s_tramo_n - n + k) % MANDO_N_TRAMOS;
        const md_tramo_t *t = &s_tramos[idx];
        ESP_LOGW(TAG, "MANDO tramo %d: t0 %.1f s dur %.1f s | tope %.2f v_ref media a tope %+.3f m/s (%" PRIu32
                      " muestras) | x %+.1f cm psi %+.0f gr | |u| medio %.2f max %.2f V sat %" PRIu32 " | dx max %.1f cm",
                 s_tramo_n - n + k + 1, (double)t->t0_s, (double)t->dur_s, (double)t->tope, (double)t->v_media,
                 t->n_v, (double)t->x_cm, (double)t->psi_gr, (double)t->u_media, (double)t->u_max, t->n_sat,
                 (double)t->dx_max);
    }
}

/* ======================================================================================
 * 5. Teclas en modo mando
 * ====================================================================================== */

/* Teclas en modo mando */
bool mando_filtrar_tecla(char c, int64_t ahora)
{
    if (c == '#' || c == '$') {
        if (!E->mando.ble_on) { ESP_LOGW(TAG, "MANDO %c RECHAZADO: el BLE esta desactivado en este arranque", c); return false; }
        if (!md_motores_sin_par() || s_md == MD_MOTORES || s_md == MD_ENTRAR) {
            ESP_LOGW(TAG, "MANDO %c RECHAZADO: solo con los motores sin par (graba en la flash)", c);
            return false;
        }
        if (c == '#') mando_bp32_emparejar(); else mando_bp32_olvidar();
        return false;
    }
    if (c == '!') { md_volcar(); return false; }
    if (s_md == MD_VENTANA) {
        ESP_LOGW(TAG, "AUTO -> MANUAL (tecla '%c')", c);
        md_cambiar(MD_MANUAL, ahora);
        return true;
    }
    if (s_md == MD_MANUAL) return true;
    if (c == 'Q') {
        if (s_md_t_q != 0 && (ahora - s_md_t_q) < (int64_t)MANDO_QQ_MS * 1000 &&
            (s_md == MD_QUIETO || s_md == MD_ESPERA || s_md == MD_CORTADO || s_md == MD_ABORTADO)) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (Q Q)");
            md_cambiar(MD_MANUAL, ahora);
            s_md_t_q = 0;
        } else {
            s_md_t_q = ahora;
            ESP_LOGW(TAG, "MANDO Q: otra Q en 1 s para pasar a MANUAL (en QUIETO, ESPERA_ERGUIDO, CORTADO o ABORTADO)");
        }
        return false;
    }
    if (c == ' ' && (s_md == MD_PREPARAR || s_md == MD_ESPERA || s_md == MD_MOTORES || s_md == MD_ENTRAR)) {
        ESP_LOGW(TAG, "AUTO: ESPACIO cancela el arranque autonomo -> CORTADO (A 1 s para re-armar)");
        md_cambiar(MD_CORTADO, ahora);
    }
    if (c == ' ' || c == 'j' || c == 'm' || c == '?' || c == 'h') return true;
    ESP_LOGW(TAG, "MANDO tecla '%c' RECHAZADO: en modo mando solo valen ESPACIO # $ ! j m ? Q Q", c);
    return false;
}

/* ======================================================================================
 * 6. Lo que se mira en cada vuelta, en cualquier estado
 * ====================================================================================== */

/* Lineas de los eventos del enlace BLE (conectado, emparejado...) */
static void md_eventos(void)
{
    uint8_t mac[6];
    char t[20];
    int ev;
    while ((ev = mando_bp32_evento(mac)) != ME_NADA) {
        md_mac_txt(mac, t);
        switch (ev) {
        case ME_CONECTADO:       ESP_LOGW(TAG, "MANDO conectado %s", t); break;
        case ME_DESCONECTADO:    ESP_LOGW(TAG, "MANDO desconectado %s", t); break;
        case ME_EMPAREJADO:      ESP_LOGW(TAG, "MANDO emparejado %s", t); break;
        case ME_EMPAREJAR_ABRE:  ESP_LOGW(TAG, "MANDO emparejar 60 s: enciende el mando y manten 3 s su boton de emparejar"); break;
        case ME_EMPAREJAR_NADIE: ESP_LOGW(TAG, "MANDO emparejar: nadie en 60 s"); break;
        case ME_OLVIDADO:        ESP_LOGW(TAG, "MANDO olvidado"); break;
        case ME_RECHAZADO:       ESP_LOGW(TAG, "MANDO RECHAZADO %s: no es el emparejado (# para emparejar otro)", t); break;
        default: break;
        }
        if (ev == ME_CONECTADO && s_md == MD_ABORTADO) mando_bp32_vibrar(MV_LARGA3);
    }
}

/* LB+RB visto desde el hilo BLE: lo dice y corta la maquina */
static void md_matar_tick(int64_t ahora)
{
    if (g_md_matar != s_md_matar_visto) {
        s_md_matar_visto = g_md_matar;
        ESP_LOGE(TAG, "MANDO MATAR (LB+RB): EN de FOC1 y FOC2 a 0 desde la tarea del BLE");
        if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
        if (s_md != MD_ABORTADO && s_md != MD_MANUAL && s_md != MD_VENTANA) md_cambiar(MD_CORTADO, ahora);
    }
}

/* Lo que da el stick en esta vuelta */
typedef struct {
    mando_foto_t mf;
    bool enlace, centrado;
    float nx, ny, v_obj, w_obj;
} md_stick_t;

/* Stick: limita, engancha tras 1 s centrado y calcula la velocidad y el giro pedidos */
static void md_leer_stick(int64_t ahora, md_stick_t *st)
{
    mando_foto_t mf;
    mando_bp32_foto(&mf);
    const bool enlace = mando_bp32_enlazado() && mf.t_us != 0;
    float nx = (float)mf.ax / MANDO_STICK_ESCALA, ny = (float)mf.ay / MANDO_STICK_ESCALA;
    if (nx > 1.0f) nx = 1.0f;
    if (nx < -1.0f) nx = -1.0f;
    if (ny > 1.0f) ny = 1.0f;
    if (ny < -1.0f) ny = -1.0f;
    const bool centrado = fabsf(nx) < MANDO_CENTRADO && fabsf(ny) < MANDO_CENTRADO;
    if (enlace && !s_md_enlace_prev) { s_md_enganchado = false; s_md_avisado = false; s_md_centrado_desde = 0; }
    s_md_enlace_prev = enlace;
    if (!enlace) { s_md_enganchado = false; s_md_centrado_desde = 0; }
    else if (!s_md_enganchado) {
        if (centrado) {
            if (s_md_centrado_desde == 0) s_md_centrado_desde = ahora;
            else if (ahora - s_md_centrado_desde >= (int64_t)MANDO_CENTRADO_MS * 1000) { s_md_enganchado = true; s_md_avisado = false; }
        } else {
            s_md_centrado_desde = 0;
            if (!s_md_avisado) {
                s_md_avisado = true;
                mando_bp32_vibrar(MV_CORTA3);
                ESP_LOGW(TAG, "MANDO stick no centrado: ignorado hasta soltarlo 1 s");
            }
        }
    }
    float v_obj = 0.0f, w_obj = 0.0f;
    if (enlace && s_md_enganchado && (s_md == MD_QUIETO || s_md == MD_CONDUCE)) {
        v_obj = (float)MANDO_SIGNO_V * (-md_zona_muerta(ny)) * MANDO_V_MAX_M_S;
        w_obj = (float)MANDO_SIGNO_W * (-md_zona_muerta(nx)) * MANDO_W_MAX_GRS;
    }
    E->mando.v_obj = v_obj;
    E->mando.w_obj = w_obj;
    st->mf = mf;
    st->enlace = enlace;
    st->centrado = centrado;
    st->nx = nx;
    st->ny = ny;
    st->v_obj = v_obj;
    st->w_obj = w_obj;
}

/* Botones: lineas con los motores sin par y X/Y/B para la altura */
static void md_botones(int64_t ahora, const md_stick_t &st, uint16_t b)
{
    const bool enlace = st.enlace;
    const float nx = st.nx, ny = st.ny, v_obj = st.v_obj, w_obj = st.w_obj;
    const uint16_t pulsa = (uint16_t)(b & ~s_md_b_prev);
    s_md_b_prev = b;
    if (md_motores_sin_par() && pulsa) {
        static const char *const NB[8] = { "A", "B", "X", "Y", "LB", "RB", "cruceta arriba", "cruceta abajo" };
        for (int k = 0; k < 8; k++) if (pulsa & (1u << k)) ESP_LOGI(TAG, "MANDO boton %s", NB[k]);
    }
    if (md_motores_sin_par() && enlace && (md_zona_muerta(nx) != 0.0f || md_zona_muerta(ny) != 0.0f) &&
        (ahora - s_md_t_stick) >= (int64_t)MANDO_STICK_LINEA_MS * 1000) {
        s_md_t_stick = ahora;
        ESP_LOGI(TAG, "MANDO stick x %+.2f y %+.2f", (double)nx, (double)ny);
    }
    if (fabsf(E->mando.v_ref) < 1e-4f && fabsf(E->mando.w_ref) < 1e-3f && v_obj == 0.0f && w_obj == 0.0f) {
        if (s_md_ref0_desde == 0) s_md_ref0_desde = ahora;
    } else {
        s_md_ref0_desde = 0;
    }
    if (pulsa & (MB_X | MB_Y | MB_B)) {
        const int dest = (pulsa & MB_X) ? ALT_BAJA : (pulsa & MB_Y) ? ALT_NOMINAL : ALT_ALTA;
        if (s_md != MD_QUIETO && s_md != MD_CONDUCE) {
            if (s_md != MD_MANUAL && !md_motores_sin_par()) ESP_LOGW(TAG, "MANDO altura RECHAZADO: no esta equilibrando quieto (estado %s)", MD_NOMBRE[s_md]);
        } else if (s_md == MD_CONDUCE || s_md_ref0_desde == 0 || (ahora - s_md_ref0_desde) < MANDO_ALTURA_REF0_US) {
            ESP_LOGW(TAG, "MANDO altura RECHAZADO: conduciendo (suelta el stick 1 s)");
        } else if (dest == E->alt.post) {
            ESP_LOGW(TAG, "MANDO altura: ya esta en esa postura");
        } else {
            enviar(dest == ALT_BAJA ? ORD_ALT_IR_BAJA : dest == ALT_NOMINAL ? ORD_ALT_IR_NOMINAL : ORD_ALT_IR_ALTA);
            md_cambiar(MD_ALTURA, ahora);
        }
    }
}

/* Boton BOOT: en la ventana pasa a MANUAL; mantenido 5 s, empareja */
static void md_boot(int64_t ahora)
{
    if (gpio_get_level(BOOT_GPIO) == 0) {
        if (s_md_boot_desde == 0) { s_md_boot_desde = ahora; s_md_boot_hecho = false; }
        if (s_md == MD_VENTANA && E->mando.t_app_fin != 0) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (BOOT)");
            md_cambiar(MD_MANUAL, ahora);
            s_md_boot_hecho = true;
        } else if (!s_md_boot_hecho && (ahora - s_md_boot_desde) >= (int64_t)MANDO_BOOT_EMPAREJAR_MS * 1000) {
            s_md_boot_hecho = true;
            if (E->mando.ble_on && md_motores_sin_par() && s_md != MD_MOTORES && s_md != MD_ENTRAR) {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s -> emparejar");
                mando_bp32_emparejar();
            } else {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s RECHAZADO (motores con par o BLE desactivado)");
            }
        }
    } else {
        s_md_boot_desde = 0;
    }
}

/* ======================================================================================
 * 7. Un estado, una funcion
 * ====================================================================================== */

/* Lo que cada estado del mando necesita de esta vuelta (lo calcula mando_tick una vez para todos) */
typedef struct {
    int64_t  ahora, en_est;
    uint16_t b;
    bool     enlace, centrado;
    float    v_obj, w_obj;
    bool     erg;
    float    dp, rl, gyg;
    bool     cada_s;
} md_vuelta_t;

/* VENTANA: espera los 8 s de la ventana (tecla o BOOT = manual) */
static void md_ventana(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const bool cada_s = v.cada_s;
    if (E->mando.t_app_fin == 0) return;
    if (s_md_t_est < E->mando.t_app_fin) {
        s_md_t_est = E->mando.t_app_fin;
        s_md_err_enc0[0] = enc1.errores;
        s_md_err_enc0[1] = enc2.errores;
    }
    const int64_t queda = (int64_t)AUTO_VENTANA_MS * 1000 - (ahora - s_md_t_est);
    if (cada_s && queda > 0)
        ESP_LOGW(TAG, "AUTO ventana: quedan %d s (tecla o BOOT = modo manual)", (int)((queda + US_POR_S_ENTERO - 1) / US_POR_S_ENTERO));
    if (queda <= 0) { s_md_tt[0] = md_t_s(ahora); md_cambiar(MD_COMPROBAR, ahora); }
}

/* COMPROBAR: IMU, NVS, sentido, tabla y encoders antes de arrancar solo */
static void md_comprobar(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    eq_imu_t f;
    eq_foto(&f);
    if (E->mando.anomalos >= 1) {
        snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "reinicio por %s", nombre_reset(esp_reset_reason()));
        md_abortar(s_md_motivo_buf, ahora);
    } else if (!E->imu.lista || !f.valida || eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) {
        md_abortar("IMU no lista o sin informes recientes", ahora);
    } else if (!E->prod.ok) {
        md_abortar("NVS de produccion no valida (ceros de initFOC): c/k con el PC, plan FASE 13", ahora);
    } else if ((int)E->prod.nvs.sentido[0] != EQ_SIGNO_DIR_INICIAL[0] || (int)E->prod.nvs.sentido[1] != EQ_SIGNO_DIR_INICIAL[1]) {
        md_abortar("sentido de la NVS distinto del de los signos medidos: haz r con el PC", ahora);
    } else if (E->alt.tabla_modo != ALT_TABLA_INTERP) {
        md_abortar("la tabla de posturas no esta en INTERPOLA", ahora);
    } else if (enc1.errores != s_md_err_enc0[0] || enc2.errores != s_md_err_enc0[1]) {
        snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "fallos I2C de encoder en la ventana: ENC1 %" PRIu32 " ENC2 %" PRIu32,
                 enc1.errores - s_md_err_enc0[0], enc2.errores - s_md_err_enc0[1]);
        md_abortar(s_md_motivo_buf, ahora);
    } else {
        ESP_LOGW(TAG, "AUTO comprobado: IMU, NVS, sentido, tabla INTERPOLA y encoders");
        s_md_prep_paso = 0;
        md_cambiar(MD_PREPARAR, ahora);
    }
}

/* PREPARAR: armar y llevar las patas a NOMINAL; theta0 de la tabla */
static void md_preparar(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const int64_t en_est = v.en_est;
    if (en_est >= (int64_t)AUTO_PREPARAR_MAX_MS * 1000 + (int64_t)AUTO_ESPERA_PATAS_MS * 1000) {
        md_abortar("no se ha podido armar o llevar las patas a NOMINAL", ahora);
        return;
    }
    if (s_md_prep_paso == 0) {
        if (E->robot.estado == EST_REPOSO) enviar(ORD_ARMAR);
        s_md_prep_paso = 1;
        s_md_t_paso = ahora;
    } else if (s_md_prep_paso == 1) {
        if (E->robot.estado != EST_ARMADO) {
            if (ahora - s_md_t_paso > AUTO_ARMAR_MAX_US) md_abortar("armar (i) ha fallado", ahora);
            return;
        }
        ESP_LOGW(TAG, "AUTO paso i OK");
        if (!E->servo.pata[0].activo || !E->servo.pata[1].activo) enviar(ORD_SERVO_ENGANCHAR);
        else if (E->alt.post != ALT_NOMINAL && !E->alt.rampa.activo) enviar(ORD_ALT_IR_NOMINAL);
        s_md_prep_paso = 2;
        s_md_t_paso = ahora;
    } else {
        const bool patas = E->servo.pata[0].activo && E->servo.pata[1].activo && !E->alt.rampa.activo && E->alt.post == ALT_NOMINAL;
        if (!patas || (ahora - s_md_t_paso) < (int64_t)AUTO_ESPERA_PATAS_MS * 1000) return;
        if (s_md_tt[1] < 0.0f) s_md_tt[1] = md_t_s(ahora);
        ESP_LOGW(TAG, "AUTO paso s OK (NOMINAL)");
        ESP_LOGW(TAG, "AUTO paso r SALTADO (signos de EQ_SIGNO_INICIAL %+d %+d; sentido de la NVS coincide)",
                 EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1]);
        E->eq.th0_gr = E->alt.th0[ALT_NOMINAL];
        E->eq.th0_ref = E->alt.th0[ALT_NOMINAL];
        E->eq.th0_ok = true;
        ESP_LOGW(TAG, "AUTO paso e SALTADO (theta0 de la tabla NOMINAL %.2f gr)", (double)E->alt.th0[ALT_NOMINAL]);
        s_md_rechazos = 0;
        md_cambiar(MD_ESPERA, ahora);
    }
}

/* ESPERA_ERGUIDO: A 1 s re-arma; 2 s erguido y quieto -> g */
static void md_espera(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const uint16_t b = v.b;
    const bool enlace = v.enlace;
    const bool centrado = v.centrado;
    const bool erg = v.erg;
    const float dp = v.dp;
    const float rl = v.rl;
    const float gyg = v.gyg;
    const bool cada_s = v.cada_s;
    if (b & MB_A) {
        if (s_md_a_desde == 0) s_md_a_desde = ahora;
        else if (ahora - s_md_a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
            ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
            s_md_a_desde = 0;
            s_md_prep_paso = 0;
            md_cambiar(MD_PREPARAR, ahora);
            return;
        }
    } else {
        s_md_a_desde = 0;
    }
    if (E->robot.estado != EST_ARMADO) return;
    const bool emparejando = mando_bp32_emparejando();
    const float quieto = (erg && !emparejando) ? (float)(ahora - s_md_erg_desde) / US_POR_S : 0.0f;
    if (cada_s)
        ESP_LOGI(TAG, "AUTO esperando erguido: pitch-th0 %+.1f roll %+.1f gy %+.0f stick %s quieto %.1f/2,0 s%s",
                 (double)dp, (double)rl, (double)gyg, !enlace ? "sin mando" : (centrado ? "centrado" : "NO centrado"),
                 (double)quieto, emparejando ? " (emparejando: espera)" : "");
    if (quieto >= (float)AUTO_ERGUIDO_MS / 1000.0f) {
        if (s_md_tt[2] < 0.0f) s_md_tt[2] = md_t_s(ahora);
        enviar(ORD_ARRANCAR);
        md_cambiar(MD_MOTORES, ahora);
    }
}

/* MOTORES: espera a que g cierre el lazo */
static void md_motores(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const int64_t en_est = v.en_est;
    if (E->robot.estado == EST_LAZO) {
        if (s_md_tt[3] < 0.0f) s_md_tt[3] = md_t_s(ahora);
        ESP_LOGW(TAG, "AUTO paso g OK (FOC1 init %d ms initFOC %d ms | FOC2 init %d ms initFOC %d ms)",
                 E->prod.datos[0].ms_init, E->prod.datos[0].ms_initfoc, E->prod.datos[1].ms_init, E->prod.datos[1].ms_initfoc);
        s_md_q_t = 0;
        md_cambiar(MD_ENTRAR, ahora);
    } else if (en_est >= (int64_t)AUTO_G_MAX_MS * 1000) {
        snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "g ha fallado (FOC1 %d FOC2 %d)", E->prod.datos[0].hecha, E->prod.datos[1].hecha);
        md_abortar(s_md_motivo_buf, ahora);
    }
}

/* ENTRAR: manda q cuando lleva erguido lo bastante; caida o rechazos */
static void md_entrar(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const bool erg = v.erg;
    if (s_md_q_t == 0) {
        if (E->robot.estado != EST_LAZO) { md_cambiar(MD_ESPERA, ahora); return; }
        if (!erg && s_md_no_erg_desde != 0 && (ahora - s_md_no_erg_desde) >= (int64_t)AUTO_PIERDE_ERGUIDO_MS * 1000) {
            ESP_LOGW(TAG, "AUTO: se ha caido antes de equilibrar: motores fuera -> CORTADO (A 1 s para re-armar)");
            enviar(ORD_PARAR);
            if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
            md_cambiar(MD_CORTADO, ahora);
            return;
        }
        if (erg && (ahora - s_md_erg_desde) >= (int64_t)AUTO_RECHEQUEO_MS * 1000 && !E->eq.on) {
            enviar(ORD_EQ_Q);
            s_md_q_t = ahora;
        }
    } else if (E->eq.on) {
        if (s_md_tt[4] < 0.0f) s_md_tt[4] = md_t_s(ahora);
        ESP_LOGW(TAG, "AUTO EQUILIBRIO a los %.1f s del arranque", (double)md_t_s(ahora));
        s_md_enganchado = false;                          /* el stick se vuelve a enganchar: 1 s centrado */
        s_md_centrado_desde = 0;
        md_cambiar(MD_QUIETO, ahora);
    } else if (ahora - s_md_q_t >= (int64_t)AUTO_Q_ESPERA_MS * 1000) {
        s_md_rechazos++;
        ESP_LOGW(TAG, "AUTO: q rechazada (%d de %d): motores fuera, vuelve a esperar", s_md_rechazos, AUTO_RECHAZOS_MAX);
        enviar(ORD_PARAR);
        if (s_md_rechazos >= AUTO_RECHAZOS_MAX) md_abortar("la q se ha rechazado 3 veces (mira las lineas EQ q RECHAZADO)", ahora);
        else md_cambiar(MD_ESPERA, ahora);
    }
}

/* QUIETO, CONDUCE y ALTURA: corta si el equilibrio cae; QUIETO <-> CONDUCE con el stick */
static void md_equilibrando(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const int64_t en_est = v.en_est;
    const float v_obj = v.v_obj;
    const float w_obj = v.w_obj;
    if (!E->eq.on) {
        ESP_LOGE(TAG, "MANDO CORTADO: equilibrio fuera (el motivo va en la linea EQ FIN). A 1 s para re-armar");
        if (E->robot.estado == EST_LAZO) enviar(ORD_PARAR);
        if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
        md_cambiar(MD_CORTADO, ahora);
        return;
    }
    if (s_md == MD_ALTURA) {
        if (en_est > (int64_t)AUTO_Q_ESPERA_MS * 1000 && !E->alt.rampa.activo) md_cambiar(MD_QUIETO, ahora);
    } else {
        const md_est_t e = (v_obj != 0.0f || w_obj != 0.0f) ? MD_CONDUCE : MD_QUIETO;
        if (e != s_md) { s_md = e; s_md_t_est = ahora; }
    }
}

/* CORTADO: para el lazo si sigue cerrado; A 1 s re-arma */
static void md_cortado(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    const int64_t en_est = v.en_est;
    const uint16_t b = v.b;
    if (E->robot.estado == EST_LAZO && !E->eq.on && en_est > AUTO_PARAR_ESPERA_US) { enviar(ORD_PARAR); s_md_t_est = ahora; }
    if (b & MB_A) {
        if (s_md_a_desde == 0) s_md_a_desde = ahora;
        else if (ahora - s_md_a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
            ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
            s_md_a_desde = 0;
            s_md_enganchado = false;
            s_md_centrado_desde = 0;
            s_md_avisado = false;
            s_md_prep_paso = 0;
            md_cambiar(MD_PREPARAR, ahora);
        }
    } else {
        s_md_a_desde = 0;
    }
}

/* ABORTADO: repite el motivo cada pocos segundos */
static void md_abortado(const md_vuelta_t &v)
{
    const int64_t ahora = v.ahora;
    if ((ahora - s_md_t_est) >= AUTO_ABORTADO_REPITE_US) {
        s_md_t_est = ahora;
        ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", s_md_motivo);
    }
}

/* ======================================================================================
 * 8. La maquina y la linea C
 * ====================================================================================== */

/* Maquina de estados del mando y del arranque autonomo (tarea de informe, una vez por vuelta):
   primero lo comun (eventos, NVS, LB+RB, stick, botones, BOOT, erguido), despues el estado actual */
void mando_tick(int64_t ahora)
{
    const float dt = (s_md_t_prev == 0) ? 0.0f : (float)(ahora - s_md_t_prev) / US_POR_S;
    s_md_t_prev = ahora;

    md_eventos();
    md_nvs_tick();
    md_matar_tick(ahora);

    md_stick_t st;
    md_leer_stick(ahora, &st);
    const bool enlace = st.enlace, centrado = st.centrado;
    const float v_obj = st.v_obj, w_obj = st.w_obj;
    const uint16_t b = enlace ? st.mf.botones : 0;
    md_botones(ahora, st, b);
    md_boot(ahora);

    const int64_t en_est = ahora - s_md_t_est;
    float dp = 0.0f, rl = 0.0f, gyg = 0.0f;
    const bool erg = md_erguido(ahora, enlace, centrado, &dp, &rl, &gyg);
    if (erg) { if (s_md_erg_desde == 0) s_md_erg_desde = ahora; s_md_no_erg_desde = 0; }
    else     { s_md_erg_desde = 0; if (s_md_no_erg_desde == 0) s_md_no_erg_desde = ahora; }
    const bool cada_s = (ahora - s_md_t_cada_s) >= AUTO_LINEA_CADA_US;
    if (cada_s) s_md_t_cada_s = ahora;

    const md_vuelta_t v = { ahora, en_est, b, enlace, centrado, v_obj, w_obj, erg, dp, rl, gyg, cada_s };
    switch (s_md) {
    case MD_VENTANA:   md_ventana(v); break;
    case MD_COMPROBAR: md_comprobar(v); break;
    case MD_PREPARAR:  md_preparar(v); break;
    case MD_ESPERA:    md_espera(v); break;
    case MD_MOTORES:   md_motores(v); break;
    case MD_ENTRAR:    md_entrar(v); break;
    case MD_QUIETO:
    case MD_CONDUCE:
    case MD_ALTURA:    md_equilibrando(v); break;
    case MD_CORTADO:   md_cortado(v); break;
    case MD_ABORTADO:  md_abortado(v); break;
    case MD_MANUAL:
    default:
        break;
    }
    md_tramo_tick(ahora, dt);
}

/* Linea C, una por segundo, despues de las A y B */
void md_linea_c(uint32_t n, esp_reset_reason_t motivo)
{
    mando_foto_t mf;
    mando_bp32_foto(&mf);
    nvs_stats_t st = {};
    (void)nvs_get_stats(NULL, &st);
    const bool enl = mando_bp32_enlazado();
    float nx = (float)mf.ax / MANDO_STICK_ESCALA, ny = (float)mf.ay / MANDO_STICK_ESCALA;
    ESP_LOGI(TAG, "robot: C n %" PRIu32 " | modo %s est %s | enlace %s gap %" PRIu32 "/%" PRIu32 " ms bat %u | tope %.2f "
                  "v_obj %+.3f v_ref %+.3f m/s w_ref %+.1f gr/s | dx %+.1f cm epsi %+.1f gr | stick %+.2f %+.2f | "
                  "NVS libres %u/%u | heap min %u | BLE %s | reset %d",
             n, E->mando.modo ? "MANDO" : (s_md == MD_VENTANA ? "VENTANA" : "MANUAL"), MD_NOMBRE[s_md],
             enl ? "SI" : (mando_bp32_emparejando() ? "EMPAREJANDO" : "NO"),
             mando_bp32_gap_ventana_ms(), mando_bp32_gap_total_ms(), (unsigned)mf.bateria,
             (double)MANDO_V_MAX_M_S, (double)E->mando.v_obj, (double)E->mando.v_ref, (double)E->mando.w_ref,
             (double)E->mando.dx_cm, (double)E->mando.epsi_gr, (double)nx, (double)ny, (unsigned)st.free_entries,
             (unsigned)st.total_entries, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             E->mando.ble_on ? "on" : "OFF", (int)motivo);
}

/* Recibe el estado compartido (desde app_main) */
void vega_mando_iniciar(vega_estado_t *e)
{
    E = e;
}

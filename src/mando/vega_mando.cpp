/* ---- (fase 21) pegamento del modulo vega_mando: includes, etiqueta, estado compartido, prototipos ---- */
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
#include "esp_attr.h"           /* (fase 20) RTC_NOINIT_ATTR: guardian de reinicios */
#include "esp_chip_info.h"
#include "esp_heap_caps.h"      /* (fase 20) heap interno minimo en la linea C */
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"        /* esp_rom_crc32_le: CRC de los datos de la NVS */
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"            /* i2c_bus_create: handle del bus para el vigilante */
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_simplefoc.h"      /* BLDCMotor, BLDCDriver3PWM, AS5600, Print */
extern "C" {
#include "bno08x_hal_spi.h"     /* hal SPI del BNO085 (fase 7) */
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "mando_bp32.h"         /* (fase 20) mando de Xbox por BLE (Bluepad32) */
#include "shtp.h"               /* SHTP_BAD_SN (6): evento de transporte */
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_lazo.h"
#include "vega_mando.h"

static const char *TAG = "robot";   /* la misma etiqueta en todo el programa: es la de las lineas de evidencia */
static vega_estado_t *E = NULL;        /* estado compartido: lo fija vega_mando_iniciar() al principio de app_main */
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);

/* funciones privadas del modulo (definidas mas abajo) */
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
/* ---- fin del pegamento ---- */

static volatile uint32_t g_md_matar = 0;     /* pulsaciones de LB+RB (las cuenta el hilo BLE) */
static const char *const MD_NOMBRE[MD_N] = { "VENTANA", "COMPROBAR", "PREPARAR", "ESPERA_ERGUIDO", "MOTORES",
                                             "ENTRAR", "QUIETO", "CONDUCE", "ALTURA", "CORTADO", "ABORTADO",
                                             "MANUAL" };
static md_est_t s_md = MD_VENTANA;
static int64_t  s_md_t_est = 0;               /* hora de entrada en el estado */
static const char *s_md_motivo = "";
static char     s_md_motivo_buf[96];
static int      s_md_rechazos = 0;
static uint32_t s_md_err_enc0[2] = { 0, 0 };  /* fallos I2C al empezar la ventana */
/* tiempos del auto-arranque (s desde el encendido; -1 = aun no) */
static float    s_md_tt[5] = { -1.0f, -1.0f, -1.0f, -1.0f, -1.0f };   /* fin ventana, patas, erguido, g fin, EQUILIBRIO */
static md_tramo_t s_tramos[MANDO_N_TRAMOS];
static int s_tramo_n = 0;          /* tramos cerrados (el anillo guarda los ultimos 16) */
static md_tramo_t s_tramo;         /* el abierto */
static bool s_tramo_abierto = false;
static int64_t s_tramo_cero_desde = 0;

static float md_t_s(int64_t t) { return (float)t / 1e6f; }

static void md_cambiar(md_est_t e, int64_t ahora)
{
    if (e != s_md) ESP_LOGI(TAG, "MANDO estado %s -> %s", MD_NOMBRE[s_md], MD_NOMBRE[e]);
    s_md = e;
    s_md_t_est = ahora;
    E->md_modo = (e != MD_VENTANA && e != MD_MANUAL);
}

static bool md_motores_sin_par(void) { return E->estado == EST_REPOSO || E->estado == EST_ARMADO; }

static void md_abortar(const char *motivo, int64_t ahora)
{
    s_md_motivo = motivo;
    ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", motivo);
    if (E->estado != EST_REPOSO) enviar(ORD_PARAR);
    /* Patas SIN PULSOS: es la senal visible del aborto (no hay LED: GPIO48 es el servo S2).
     * ORD_SERVO_ENGANCHAR alterna; solo se manda si estan enganchadas. */
    if (E->SERVO_EST[0].activo || E->SERVO_EST[1].activo) enviar(ORD_SERVO_ENGANCHAR);
    if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA3);
    md_cambiar(MD_ABORTADO, ahora);
}

/* "Erguido": cerca del theta0 de la postura, quieto, IMU fresca y, si hay mando
 * enlazado, el stick en el centro. */
static bool md_erguido(int64_t ahora, bool enlace, bool centrado, float *dp, float *rl, float *gyg)
{
    eq_imu_t f;
    eq_foto(&f);
    *dp = f.pitch_gr - E->eq_th0_gr;
    *rl = f.roll_gr;
    *gyg = f.gy * RAD_A_GRADOS;
    if (!f.valida) return false;
    if (eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) return false;
    if (fabsf(*dp) >= AUTO_ERG_PITCH_GR || fabsf(*rl) >= AUTO_ERG_ROLL_GR || fabsf(*gyg) >= AUTO_ERG_GY_GRS) return false;
    if (enlace && !centrado) return false;
    return true;
}

static float md_zona_muerta(float n)
{
    const float a = fabsf(n);
    if (a < MANDO_ZONA_MUERTA) return 0.0f;
    const float r = (a - MANDO_ZONA_MUERTA) / (1.0f - MANDO_ZONA_MUERTA);
    return (n < 0.0f) ? -r : r;
}

static void md_mac_txt(const uint8_t *m, char *b) { sprintf(b, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]); }

/* Direccion del mando en la NVS: se lee en app_main y se escribe SOLO con los
 * motores sin par (una escritura en flash para la cache de los dos nucleos). */
void md_nvs_leer_mac(void)
{
    uint8_t mac[6] = { 0 };
    size_t tam = sizeof(mac);
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(NVS_ESPACIO, NVS_READONLY, &h) == ESP_OK) {
        ok = (nvs_get_blob(h, NVS_CLAVE_MANDO, mac, &tam) == ESP_OK && tam == sizeof(mac));
        nvs_close(h);
    }
    mando_bp32_poner_mac(mac, ok);
    char t[20];
    md_mac_txt(mac, t);
    ESP_LOGW(TAG, "MANDO: emparejado guardado en la NVS: %s", ok ? t : "NINGUNO (pulsa # o BOOT 5 s con los motores sin par)");
}

static void md_nvs_tick(void)
{
    if (!md_motores_sin_par()) return;
    uint8_t mac[6];
    if (mando_bp32_mac_pendiente(mac)) {
        nvs_handle_t h;
        esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
        if (r == ESP_OK) {
            r = nvs_set_blob(h, NVS_CLAVE_MANDO, mac, sizeof(mac));
            if (r == ESP_OK) r = nvs_commit(h);
            nvs_close(h);
        }
        char t[20];
        md_mac_txt(mac, t);
        ESP_LOGW(TAG, "MANDO: %s grabado en la NVS: %s", t, esp_err_to_name(r));
        mando_bp32_mac_grabada();
    }
    if (mando_bp32_borrado_pendiente()) {
        nvs_handle_t h;
        esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
        if (r == ESP_OK) {
            r = nvs_erase_key(h, NVS_CLAVE_MANDO);
            if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;
            if (r == ESP_OK) r = nvs_commit(h);
            nvs_close(h);
        }
        ESP_LOGW(TAG, "MANDO: direccion borrada de la NVS: %s", esp_err_to_name(r));
        mando_bp32_borrado_hecho();
    }
}

/* MATAR desde el hilo BLE (LB + RB): lo mismo que ESPACIO, sin pasar por el lazo. */
extern "C" void mando_matar(void)
{
    if (E->estado != EST_REPOSO) {
        gpio_set_level((gpio_num_t)FOC[0].en, 0);
        gpio_set_level((gpio_num_t)FOC[1].en, 0);
    }
    const orden_t o = ORD_PARAR;
    (void)xQueueSend(E->q_orden, &o, 0);
    g_md_matar = g_md_matar + 1;
}

static void md_tramo_cerrar(void)
{
    md_tramo_t *t = &s_tramo;
    t->v_media = t->n_v ? t->v_suma / (float)t->n_v : 0.0f;
    t->u_media = t->n ? t->u_suma / (float)t->n : 0.0f;
    t->x_cm = E->pos_x_cm - t->x0;
    s_tramos[s_tramo_n % MANDO_N_TRAMOS] = *t;
    s_tramo_n++;
    s_tramo_abierto = false;
}

/* Tramos: empiezan cuando el stick pide algo y acaban 2 s despues de volver a 0. */
static void md_tramo_tick(int64_t ahora, float dt)
{
    const bool pide = (E->md_v_obj != 0.0f || E->md_w_obj != 0.0f);
    const bool en_eq = (E->eq != 0);
    if (!s_tramo_abierto) {
        if (!(pide && en_eq)) return;
        memset(&s_tramo, 0, sizeof(s_tramo));
        s_tramo.t0_s = md_t_s(ahora);
        s_tramo.tope = MANDO_V_MAX_M_S;
        s_tramo.x0 = E->pos_x_cm;
        s_tramo_abierto = true;
        s_tramo_cero_desde = 0;
    }
    md_tramo_t *t = &s_tramo;
    const float v = E->md_v_ref, u = E->md_u_abs, dx = fabsf(E->md_dx_cm);
    t->dur_s = md_t_s(ahora) - t->t0_s;
    t->tope = MANDO_V_MAX_M_S;
    if (fabsf(v) >= 0.95f * t->tope) { t->v_suma += v; t->n_v++; }
    t->u_suma += u;
    t->n++;
    if (u > t->u_max) t->u_max = u;
    if (u >= 0.9f * EQ_TECHO_V) t->n_sat++;
    if (dx > t->dx_max) t->dx_max = dx;
    t->psi_gr += E->md_w_ref * dt;
    if (!en_eq) { md_tramo_cerrar(); return; }
    if (pide) s_tramo_cero_desde = 0;
    else if (s_tramo_cero_desde == 0) s_tramo_cero_desde = ahora;
    else if (ahora - s_tramo_cero_desde >= (int64_t)MANDO_TRAMO_FIN_MS * 1000) md_tramo_cerrar();
}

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

/* Teclas en modo mando. Devuelve true si la tecla sigue a tecla() (lo de siempre). */
bool mando_filtrar_tecla(char c, int64_t ahora)
{
    /* Las teclas propias del mando valen en cualquier estado */
    if (c == '#' || c == '$') {
        if (!E->md_ble_on) { ESP_LOGW(TAG, "MANDO %c RECHAZADO: el BLE esta desactivado en este arranque", c); return false; }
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
        static int64_t t_q = 0;
        if (t_q != 0 && (ahora - t_q) < (int64_t)MANDO_QQ_MS * 1000 &&
            (s_md == MD_QUIETO || s_md == MD_ESPERA || s_md == MD_CORTADO || s_md == MD_ABORTADO)) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (Q Q)");
            md_cambiar(MD_MANUAL, ahora);
            t_q = 0;
        } else {
            t_q = ahora;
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

void mando_tick(int64_t ahora)
{
    static int64_t t_prev = 0;
    const float dt = (t_prev == 0) ? 0.0f : (float)(ahora - t_prev) / 1e6f;
    t_prev = ahora;

    /* ---- Eventos del hilo BLE -> consola ---- */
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
    md_nvs_tick();

    /* ---- MATAR (LB+RB) ---- */
    static uint32_t matar_visto = 0;
    if (g_md_matar != matar_visto) {
        matar_visto = g_md_matar;
        ESP_LOGE(TAG, "MANDO MATAR (LB+RB): EN de FOC1 y FOC2 a 0 desde la tarea del BLE");
        if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
        if (s_md != MD_ABORTADO && s_md != MD_MANUAL && s_md != MD_VENTANA) md_cambiar(MD_CORTADO, ahora);
    }

    /* ---- Foto del mando y stick ---- */
    mando_foto_t mf;
    mando_bp32_foto(&mf);
    const bool enlace = mando_bp32_enlazado() && mf.t_us != 0;      /* (B4) la conexion, no la edad */
    float nx = (float)mf.ax / 512.0f, ny = (float)mf.ay / 512.0f;
    if (nx > 1.0f) nx = 1.0f;
    if (nx < -1.0f) nx = -1.0f;
    if (ny > 1.0f) ny = 1.0f;
    if (ny < -1.0f) ny = -1.0f;
    const bool centrado = fabsf(nx) < MANDO_CENTRADO && fabsf(ny) < MANDO_CENTRADO;
    static bool enganchado = false, enlace_prev = false, avisado = false;
    static int64_t centrado_desde = 0;
    if (enlace && !enlace_prev) { enganchado = false; avisado = false; centrado_desde = 0; }
    enlace_prev = enlace;
    if (!enlace) { enganchado = false; centrado_desde = 0; }
    else if (!enganchado) {
        if (centrado) {
            if (centrado_desde == 0) centrado_desde = ahora;
            else if (ahora - centrado_desde >= (int64_t)MANDO_CENTRADO_MS * 1000) { enganchado = true; avisado = false; }
        } else {
            centrado_desde = 0;
            if (!avisado) {
                avisado = true;
                mando_bp32_vibrar(MV_CORTA3);
                ESP_LOGW(TAG, "MANDO stick no centrado: ignorado hasta soltarlo 1 s");
            }
        }
    }
    /* Objetivos para el lazo (solo en QUIETO / CONDUCE) */
    float v_obj = 0.0f, w_obj = 0.0f;
    if (enlace && enganchado && (s_md == MD_QUIETO || s_md == MD_CONDUCE)) {
        v_obj = (float)MANDO_SIGNO_V * (-md_zona_muerta(ny)) * MANDO_V_MAX_M_S;
        w_obj = (float)MANDO_SIGNO_W * (-md_zona_muerta(nx)) * MANDO_W_MAX_GRS;
    }
    E->md_v_obj = v_obj;
    E->md_w_obj = w_obj;

    /* ---- Botones (flancos) ---- */
    static uint16_t b_prev = 0;
    const uint16_t b = enlace ? mf.botones : 0;
    const uint16_t pulsa = (uint16_t)(b & ~b_prev);
    b_prev = b;
    if (md_motores_sin_par() && pulsa) {
        static const char *const NB[8] = { "A", "B", "X", "Y", "LB", "RB", "cruceta arriba", "cruceta abajo" };
        for (int k = 0; k < 8; k++) if (pulsa & (1u << k)) ESP_LOGI(TAG, "MANDO boton %s", NB[k]);
    }
    static int64_t t_stick = 0;
    if (md_motores_sin_par() && enlace && (md_zona_muerta(nx) != 0.0f || md_zona_muerta(ny) != 0.0f) &&
        (ahora - t_stick) >= (int64_t)MANDO_STICK_LINEA_MS * 1000) {
        t_stick = ahora;
        ESP_LOGI(TAG, "MANDO stick x %+.2f y %+.2f", (double)nx, (double)ny);
    }
    /* Altura: X / Y / B, solo en QUIETO con las referencias a 0 desde hace >= 1 s */
    static int64_t ref0_desde = 0;
    if (fabsf(E->md_v_ref) < 1e-4f && fabsf(E->md_w_ref) < 1e-3f && v_obj == 0.0f && w_obj == 0.0f) {
        if (ref0_desde == 0) ref0_desde = ahora;
    } else {
        ref0_desde = 0;
    }
    if (pulsa & (MB_X | MB_Y | MB_B)) {
        const int dest = (pulsa & MB_X) ? ALT_BAJA : (pulsa & MB_Y) ? ALT_NOMINAL : ALT_ALTA;
        if (s_md != MD_QUIETO && s_md != MD_CONDUCE) {
            if (s_md != MD_MANUAL && !md_motores_sin_par()) ESP_LOGW(TAG, "MANDO altura RECHAZADO: no esta equilibrando quieto (estado %s)", MD_NOMBRE[s_md]);
        } else if (s_md == MD_CONDUCE || ref0_desde == 0 || (ahora - ref0_desde) < 1000000) {
            ESP_LOGW(TAG, "MANDO altura RECHAZADO: conduciendo (suelta el stick 1 s)");
        } else if (dest == E->alt_post) {
            ESP_LOGW(TAG, "MANDO altura: ya esta en esa postura");
        } else {
            enviar(dest == ALT_BAJA ? ORD_ALT_IR_BAJA : dest == ALT_NOMINAL ? ORD_ALT_IR_NOMINAL : ORD_ALT_IR_ALTA);
            md_cambiar(MD_ALTURA, ahora);
        }
    }

    /* ---- BOOT de la placa ---- */
    static int64_t boot_desde = 0;
    static bool boot_hecho = false;
    if (gpio_get_level(BOOT_GPIO) == 0) {
        if (boot_desde == 0) { boot_desde = ahora; boot_hecho = false; }
        if (s_md == MD_VENTANA && E->md_t_app_fin != 0) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (BOOT)");
            md_cambiar(MD_MANUAL, ahora);
            boot_hecho = true;
        } else if (!boot_hecho && (ahora - boot_desde) >= (int64_t)MANDO_BOOT_EMPAREJAR_MS * 1000) {
            boot_hecho = true;
            if (E->md_ble_on && md_motores_sin_par() && s_md != MD_MOTORES && s_md != MD_ENTRAR) {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s -> emparejar");
                mando_bp32_emparejar();
            } else {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s RECHAZADO (motores con par o BLE desactivado)");
            }
        }
    } else {
        boot_desde = 0;
    }

    /* ---- Maquina de estados ---- */
    const int64_t en_est = ahora - s_md_t_est;
    static int64_t erg_desde = 0, no_erg_desde = 0, q_t = 0, t_cada_s = 0, a_desde = 0;
    static int prep_paso = 0;
    float dp = 0.0f, rl = 0.0f, gyg = 0.0f;
    const bool erg = md_erguido(ahora, enlace, centrado, &dp, &rl, &gyg);
    if (erg) { if (erg_desde == 0) erg_desde = ahora; no_erg_desde = 0; }
    else     { erg_desde = 0; if (no_erg_desde == 0) no_erg_desde = ahora; }
    const bool cada_s = (ahora - t_cada_s) >= 1000000;
    if (cada_s) t_cada_s = ahora;

    switch (s_md) {
    case MD_VENTANA: {
        if (E->md_t_app_fin == 0) break;
        if (s_md_t_est < E->md_t_app_fin) {               /* la ventana empieza en 'app_main termina' */
            s_md_t_est = E->md_t_app_fin;
            s_md_err_enc0[0] = enc1.errores;
            s_md_err_enc0[1] = enc2.errores;
        }
        const int64_t queda = (int64_t)AUTO_VENTANA_MS * 1000 - (ahora - s_md_t_est);
        if (cada_s && queda > 0)
            ESP_LOGW(TAG, "AUTO ventana: quedan %d s (tecla o BOOT = modo manual)", (int)((queda + 999999) / 1000000));
        if (queda <= 0) { s_md_tt[0] = md_t_s(ahora); md_cambiar(MD_COMPROBAR, ahora); }
        break;
    }
    case MD_COMPROBAR: {
        eq_imu_t f;
        eq_foto(&f);
        if (E->md_anomalos >= 1) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "reinicio por %s", nombre_reset(esp_reset_reason()));
            md_abortar(s_md_motivo_buf, ahora);
        } else if (!E->imu_lista || !f.valida || eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) {
            md_abortar("IMU no lista o sin informes recientes", ahora);
        } else if (!E->prod_ok) {
            md_abortar("NVS de produccion no valida (ceros de initFOC): c/k con el PC, plan FASE 13", ahora);
        } else if ((int)E->prod_nvs.sentido[0] != EQ_SIGNO_DIR_INICIAL[0] || (int)E->prod_nvs.sentido[1] != EQ_SIGNO_DIR_INICIAL[1]) {
            md_abortar("sentido de la NVS distinto del de los signos medidos: haz r con el PC", ahora);
        } else if (E->alt_tabla_modo != ALT_TABLA_INTERP) {
            md_abortar("la tabla de posturas no esta en INTERPOLA", ahora);
        } else if (enc1.errores != s_md_err_enc0[0] || enc2.errores != s_md_err_enc0[1]) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "fallos I2C de encoder en la ventana: ENC1 %" PRIu32 " ENC2 %" PRIu32,
                     enc1.errores - s_md_err_enc0[0], enc2.errores - s_md_err_enc0[1]);
            md_abortar(s_md_motivo_buf, ahora);
        } else {
            ESP_LOGW(TAG, "AUTO comprobado: IMU, NVS, sentido, tabla INTERPOLA y encoders");
            prep_paso = 0;
            md_cambiar(MD_PREPARAR, ahora);
        }
        break;
    }
    case MD_PREPARAR: {
        /* paso 0: armar; 1: enganchar las patas o llevarlas a NOMINAL; 2: esperar a que lleguen */
        static int64_t t_paso = 0;
        if (en_est >= (int64_t)AUTO_PREPARAR_MAX_MS * 1000 + (int64_t)AUTO_ESPERA_PATAS_MS * 1000) {
            md_abortar("no se ha podido armar o llevar las patas a NOMINAL", ahora);
            break;
        }
        if (prep_paso == 0) {
            if (E->estado == EST_REPOSO) enviar(ORD_ARMAR);
            prep_paso = 1;
            t_paso = ahora;
        } else if (prep_paso == 1) {
            if (E->estado != EST_ARMADO) {
                if (ahora - t_paso > 2000000) md_abortar("armar (i) ha fallado", ahora);
                break;
            }
            ESP_LOGW(TAG, "AUTO paso i OK");
            if (!E->SERVO_EST[0].activo || !E->SERVO_EST[1].activo) enviar(ORD_SERVO_ENGANCHAR);
            else if (E->alt_post != ALT_NOMINAL && !E->ALR.activo) enviar(ORD_ALT_IR_NOMINAL);
            prep_paso = 2;
            t_paso = ahora;
        } else {
            const bool patas = E->SERVO_EST[0].activo && E->SERVO_EST[1].activo && !E->ALR.activo && E->alt_post == ALT_NOMINAL;
            if (!patas || (ahora - t_paso) < (int64_t)AUTO_ESPERA_PATAS_MS * 1000) break;
            if (s_md_tt[1] < 0.0f) s_md_tt[1] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO paso s OK (NOMINAL)");
            ESP_LOGW(TAG, "AUTO paso r SALTADO (signos de EQ_SIGNO_INICIAL %+d %+d; sentido de la NVS coincide)",
                     EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1]);
            /* theta0 sin e: lo mismo que hace la aceptacion de la e, con el de la tabla */
            E->eq_th0_gr = E->alt_th0[ALT_NOMINAL];
            E->eq_th0_ref = E->alt_th0[ALT_NOMINAL];
            E->eq_th0_ok = true;
            ESP_LOGW(TAG, "AUTO paso e SALTADO (theta0 de la tabla NOMINAL %.2f gr)", (double)E->alt_th0[ALT_NOMINAL]);
            s_md_rechazos = 0;
            md_cambiar(MD_ESPERA, ahora);
        }
        break;
    }
    case MD_ESPERA: {
        /* (B9) A 1 s tambien aqui: vuelve a llevar las patas a NOMINAL y espera */
        if (b & MB_A) {
            if (a_desde == 0) a_desde = ahora;
            else if (ahora - a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
                ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
                a_desde = 0;
                prep_paso = 0;
                md_cambiar(MD_PREPARAR, ahora);
                break;
            }
        } else {
            a_desde = 0;
        }
        if (E->estado != EST_ARMADO) break;               /* sin par mientras espera */
        const bool emparejando = mando_bp32_emparejando();
        const float quieto = (erg && !emparejando) ? (float)(ahora - erg_desde) / 1e6f : 0.0f;
        if (cada_s)
            ESP_LOGI(TAG, "AUTO esperando erguido: pitch-th0 %+.1f roll %+.1f gy %+.0f stick %s quieto %.1f/2,0 s%s",
                     (double)dp, (double)rl, (double)gyg, !enlace ? "sin mando" : (centrado ? "centrado" : "NO centrado"),
                     (double)quieto, emparejando ? " (emparejando: espera)" : "");
        if (quieto >= (float)AUTO_ERGUIDO_MS / 1000.0f) {
            if (s_md_tt[2] < 0.0f) s_md_tt[2] = md_t_s(ahora);
            enviar(ORD_ARRANCAR);
            md_cambiar(MD_MOTORES, ahora);
        }
        break;
    }
    case MD_MOTORES:
        if (E->estado == EST_LAZO) {
            if (s_md_tt[3] < 0.0f) s_md_tt[3] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO paso g OK (FOC1 init %d ms initFOC %d ms | FOC2 init %d ms initFOC %d ms)",
                     E->PROD[0].ms_init, E->PROD[0].ms_initfoc, E->PROD[1].ms_init, E->PROD[1].ms_initfoc);
            q_t = 0;
            md_cambiar(MD_ENTRAR, ahora);
        } else if (en_est >= (int64_t)AUTO_G_MAX_MS * 1000) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "g ha fallado (FOC1 %d FOC2 %d)", E->PROD[0].hecha, E->PROD[1].hecha);
            md_abortar(s_md_motivo_buf, ahora);
        }
        break;
    case MD_ENTRAR:
        if (q_t == 0) {
            if (E->estado != EST_LAZO) { md_cambiar(MD_ESPERA, ahora); break; }
            if (!erg && no_erg_desde != 0 && (ahora - no_erg_desde) >= (int64_t)AUTO_PIERDE_ERGUIDO_MS * 1000) {
                /* (B9) se ha caido mientras entraba: es un corte como otro cualquiera,
                 * y se re-arma con A (antes volvia a esperar solo y A no hacia nada) */
                ESP_LOGW(TAG, "AUTO: se ha caido antes de equilibrar: motores fuera -> CORTADO (A 1 s para re-armar)");
                enviar(ORD_PARAR);
                if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
                md_cambiar(MD_CORTADO, ahora);
                break;
            }
            if (erg && (ahora - erg_desde) >= (int64_t)AUTO_RECHEQUEO_MS * 1000 && !E->eq) {
                enviar(ORD_EQ_Q);
                q_t = ahora;
            }
        } else if (E->eq) {
            if (s_md_tt[4] < 0.0f) s_md_tt[4] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO EQUILIBRIO a los %.1f s del arranque", (double)md_t_s(ahora));
            enganchado = false;                          /* el stick se vuelve a enganchar: 1 s centrado */
            centrado_desde = 0;
            md_cambiar(MD_QUIETO, ahora);
        } else if (ahora - q_t >= (int64_t)AUTO_Q_ESPERA_MS * 1000) {
            s_md_rechazos++;
            ESP_LOGW(TAG, "AUTO: q rechazada (%d de %d): motores fuera, vuelve a esperar", s_md_rechazos, AUTO_RECHAZOS_MAX);
            enviar(ORD_PARAR);
            if (s_md_rechazos >= AUTO_RECHAZOS_MAX) md_abortar("la q se ha rechazado 3 veces (mira las lineas EQ q RECHAZADO)", ahora);
            else md_cambiar(MD_ESPERA, ahora);
        }
        break;
    case MD_QUIETO:
    case MD_CONDUCE:
    case MD_ALTURA:
        if (!E->eq) {
            ESP_LOGE(TAG, "MANDO CORTADO: equilibrio fuera (el motivo va en la linea EQ FIN). A 1 s para re-armar");
            if (E->estado == EST_LAZO) enviar(ORD_PARAR);
            if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
            md_cambiar(MD_CORTADO, ahora);
            break;
        }
        if (s_md == MD_ALTURA) {
            if (en_est > (int64_t)AUTO_Q_ESPERA_MS * 1000 && !E->ALR.activo) md_cambiar(MD_QUIETO, ahora);
        } else {
            const md_est_t e = (v_obj != 0.0f || w_obj != 0.0f) ? MD_CONDUCE : MD_QUIETO;
            if (e != s_md) { s_md = e; s_md_t_est = ahora; }   /* sin linea: cambia cada vez que se toca el stick */
        }
        break;
    case MD_CORTADO:
        if (E->estado == EST_LAZO && !E->eq && en_est > 200000) { enviar(ORD_PARAR); s_md_t_est = ahora; }
        if (b & MB_A) {
            if (a_desde == 0) a_desde = ahora;
            else if (ahora - a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
                ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
                a_desde = 0;
                enganchado = false;
                centrado_desde = 0;
                avisado = false;
                prep_paso = 0;
                md_cambiar(MD_PREPARAR, ahora);
            }
        } else {
            a_desde = 0;
        }
        break;
    case MD_ABORTADO:
        if ((ahora - s_md_t_est) >= 2000000) {
            s_md_t_est = ahora;
            ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", s_md_motivo);
        }
        break;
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
    float nx = (float)mf.ax / 512.0f, ny = (float)mf.ay / 512.0f;
    ESP_LOGI(TAG, "robot: C n %" PRIu32 " | modo %s est %s | enlace %s gap %" PRIu32 "/%" PRIu32 " ms bat %u | tope %.2f "
                  "v_obj %+.3f v_ref %+.3f m/s w_ref %+.1f gr/s | dx %+.1f cm epsi %+.1f gr | stick %+.2f %+.2f | "
                  "NVS libres %u/%u | heap min %u | BLE %s | reset %d",
             n, E->md_modo ? "MANDO" : (s_md == MD_VENTANA ? "VENTANA" : "MANUAL"), MD_NOMBRE[s_md],
             enl ? "SI" : (mando_bp32_emparejando() ? "EMPAREJANDO" : "NO"),
             mando_bp32_gap_ventana_ms(), mando_bp32_gap_total_ms(), (unsigned)mf.bateria,
             (double)MANDO_V_MAX_M_S, (double)E->md_v_obj, (double)E->md_v_ref, (double)E->md_w_ref,
             (double)E->md_dx_cm, (double)E->md_epsi_gr, (double)nx, (double)ny, (unsigned)st.free_entries,
             (unsigned)st.total_entries, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             E->md_ble_on ? "on" : "OFF", (int)motivo);
}

/* (fase 21) el modulo recibe el estado compartido una vez, al principio de app_main */
void vega_mando_iniciar(vega_estado_t *e)
{
    E = e;
}

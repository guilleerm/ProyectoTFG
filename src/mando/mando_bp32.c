/* =============================================================================
 *  mando_bp32.c  —  (FASE 20) Plataforma propia de Bluepad32 para el robot VEGA
 * -----------------------------------------------------------------------------
 *  Bluepad32 5.0.0-beta0 (herramientas/traer_bluepad32.sh) sobre BTstack, con el
 *  controlador BLE de ESP-IDF en el nucleo 1 (CONFIG_BT_CTRL_PINNED_TO_CORE_1).
 *  Todo lo de este fichero que empieza por "bp_" corre en el HILO DE BTSTACK
 *  (tarea "bt", nucleo 1, prioridad 3: por debajo de la IMU (10) y del perro
 *  (11), por encima del informe (2)).
 *
 *  FILTRO DEL MANDO (comprobado en el codigo de Bluepad32): la "allowlist" de
 *  Bluepad32 solo se consulta en el camino BR/EDR (uni_bt_bredr.c:369), NO en el
 *  BLE, asi que con BLE no sirve para quedarse con un solo mando. Por eso el
 *  filtro es propio: on_device_discovered solo acepta la direccion guardada en la
 *  NVS del robot, salvo durante la ventana de emparejamiento (60 s), en la que
 *  acepta el primer mando de juego que anuncie.
 *
 *  NADA de ESP_LOG en bp_on_controller_data (llega a cada informe del mando).
 * ============================================================================= */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <uni.h>
#include <gap.h>

#include "mando_bp32.h"

#define EMPAREJAR_MS   60000      /* ventana de emparejamiento */
#define VIB_CORTA_MS   150
#define VIB_LARGA_MS   600
#define VIB_HUECO_MS   150
#define VIB_FUERZA     128        /* intensidad media (0..255) */

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* ---- Estado compartido (bajo s_mux) ---- */
static mando_foto_t s_foto;
static volatile bool s_enlazado = false;
static volatile bool s_emparejando = false;
static uint32_t s_gap_ventana_us = 0, s_gap_total_us = 0;
static uint8_t  s_mac[6];
static bool     s_mac_valida = false;
static uint8_t  s_mac_nueva[6];
static volatile bool s_mac_pendiente = false;
static volatile bool s_borrado_pendiente = false;

/* Cola de eventos para la consola (8 huecos; si se llena se pierde el mas nuevo) */
typedef struct { int ev; uint8_t mac[6]; } evento_t;
static evento_t s_ev[8];
static int s_ev_lee = 0, s_ev_escribe = 0;

static void poner_evento(int ev, const uint8_t *mac)
{
    portENTER_CRITICAL(&s_mux);
    const int sig = (s_ev_escribe + 1) % 8;
    if (sig != s_ev_lee) {
        s_ev[s_ev_escribe].ev = ev;
        if (mac) memcpy(s_ev[s_ev_escribe].mac, mac, 6); else memset(s_ev[s_ev_escribe].mac, 0, 6);
        s_ev_escribe = sig;
    }
    portEXIT_CRITICAL(&s_mux);
}

/* ---- Peticiones de otras tareas al hilo BLE (bits + un solo registro) ---- */
#define PET_EMPAREJAR (1u << 0)
#define PET_OLVIDAR   (1u << 1)
#define PET_VIBRAR    (1u << 2)
static volatile uint32_t s_peticiones = 0;
static volatile int s_vib_pedida = 0;
static volatile bool s_reg_pendiente = false;
static btstack_context_callback_registration_t s_reg;

/* ---- Solo hilo BLE ---- */
static uni_hid_device_t *s_dev = NULL;
static btstack_timer_source_t s_t_emparejar;
static btstack_timer_source_t s_t_vib;
static int s_vib_quedan = 0, s_vib_dur = 0;

static void bp_vib_paso(btstack_timer_source_t *ts)
{
    (void)ts;
    if (s_vib_quedan <= 0 || s_dev == NULL) { s_vib_quedan = 0; return; }
    if (s_dev->report_parser.play_dual_rumble != NULL) {
        s_dev->report_parser.play_dual_rumble(s_dev, 0, (uint16_t)s_vib_dur, VIB_FUERZA, VIB_FUERZA);
    }
    s_vib_quedan--;
    if (s_vib_quedan > 0) {
        btstack_run_loop_set_timer(&s_t_vib, (uint32_t)(s_vib_dur + VIB_HUECO_MS));
        btstack_run_loop_set_timer_handler(&s_t_vib, bp_vib_paso);
        btstack_run_loop_add_timer(&s_t_vib);
    }
}

static void bp_vibrar(int patron)
{
    switch (patron) {
    case MV_CORTA1: s_vib_quedan = 1; s_vib_dur = VIB_CORTA_MS; break;
    case MV_CORTA2: s_vib_quedan = 2; s_vib_dur = VIB_CORTA_MS; break;
    case MV_CORTA3: s_vib_quedan = 3; s_vib_dur = VIB_CORTA_MS; break;
    case MV_LARGA1: s_vib_quedan = 1; s_vib_dur = VIB_LARGA_MS; break;
    case MV_LARGA3: s_vib_quedan = 3; s_vib_dur = VIB_LARGA_MS; break;
    default: return;
    }
    btstack_run_loop_remove_timer(&s_t_vib);
    bp_vib_paso(NULL);
}

static void bp_fin_emparejar(btstack_timer_source_t *ts)
{
    (void)ts;
    if (s_emparejando) {
        s_emparejando = false;
        poner_evento(ME_EMPAREJAR_NADIE, NULL);
    }
}

static void bp_peticiones(void *ctx)
{
    (void)ctx;
    portENTER_CRITICAL(&s_mux);
    const uint32_t p = s_peticiones;
    s_peticiones = 0;
    s_reg_pendiente = false;
    const int vib = s_vib_pedida;
    portEXIT_CRITICAL(&s_mux);

    if (p & PET_OLVIDAR) {
        /* Se olvida: la direccion propia (main.cpp borra la NVS) y las claves de BTstack.
         * Solo se pide con los motores sin par (lo comprueba main.cpp). */
        if (s_dev != NULL) uni_hid_device_disconnect(s_dev);
        uni_bt_del_keys_unsafe();
        portENTER_CRITICAL(&s_mux);
        s_mac_valida = false;
        s_borrado_pendiente = true;
        portEXIT_CRITICAL(&s_mux);
        poner_evento(ME_OLVIDADO, NULL);
    }
    if (p & PET_EMPAREJAR) {
        s_emparejando = true;
        btstack_run_loop_remove_timer(&s_t_emparejar);
        btstack_run_loop_set_timer(&s_t_emparejar, EMPAREJAR_MS);
        btstack_run_loop_set_timer_handler(&s_t_emparejar, bp_fin_emparejar);
        btstack_run_loop_add_timer(&s_t_emparejar);
        poner_evento(ME_EMPAREJAR_ABRE, NULL);
    }
    if (p & PET_VIBRAR) bp_vibrar(vib);
}

static void pedir(uint32_t bit)
{
    bool registrar = false;
    portENTER_CRITICAL(&s_mux);
    s_peticiones |= bit;
    if (!s_reg_pendiente) { s_reg_pendiente = true; registrar = true; }
    portEXIT_CRITICAL(&s_mux);
    if (registrar) {
        s_reg.callback = bp_peticiones;
        s_reg.context = NULL;
        btstack_run_loop_execute_on_main_thread(&s_reg);
    }
}

/* ---- Callbacks de la plataforma ---- */
static void bp_init(int argc, const char **argv) { (void)argc; (void)argv; }

static void bp_on_init_complete(void)
{
    /* NO se borran las claves aqui (el ejemplo de Bluepad32 lo hace: borraria el
     * emparejamiento en cada arranque y escribiria la flash). Se escanea siempre:
     * el filtro de on_device_discovered decide a quien se conecta. */
    uni_bt_start_scanning_and_autoconnect_unsafe();
}

static bool es_el_nuestro(const uint8_t *addr)
{
    bool ok;
    portENTER_CRITICAL(&s_mux);
    ok = s_mac_valida && memcmp(addr, s_mac, 6) == 0;
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

static uni_error_t bp_on_device_discovered(bd_addr_t addr, const char *name, uint16_t cod, uint8_t rssi)
{
    (void)name; (void)rssi;
    if (es_el_nuestro(addr)) return UNI_ERROR_SUCCESS;
    if (s_emparejando && (cod & UNI_BT_COD_MAJOR_PERIPHERAL) == UNI_BT_COD_MAJOR_PERIPHERAL &&
        (cod & (UNI_BT_COD_MINOR_GAMEPAD | UNI_BT_COD_MINOR_JOYSTICK)) != 0) {
        return UNI_ERROR_SUCCESS;
    }
    return UNI_ERROR_IGNORE_DEVICE;
}

static void bp_on_device_connected(uni_hid_device_t *d) { (void)d; }

static void bp_on_device_disconnected(uni_hid_device_t *d)
{
    if (d == s_dev) {
        s_dev = NULL;
        s_enlazado = false;
        s_vib_quedan = 0;
        btstack_run_loop_remove_timer(&s_t_vib);
        poner_evento(ME_DESCONECTADO, d->conn.btaddr);
    }
}

/* (B4, 30/10/2026) El mando de Xbox por BLE solo manda informe cuando algo
 * cambia: con el stick quieto pasan segundos sin informes (hasta 80 s medidos),
 * asi que la "edad de la foto" no sirve para saber si el enlace vive. Lo que
 * dice que el enlace se ha perdido es la DESCONEXION: al apagar el mando llega
 * en el acto; si la senal se corta sin aviso, llega al vencer el "supervision
 * timeout" de la conexion BLE. Se le pide al mando 500 ms (50 x 10 ms), con
 * intervalo de 7,5-15 ms y latencia 0. El mando puede no aceptarlo: el tiempo
 * real se mide quitando las pilas al mando conduciendo. */
static void bp_pedir_parametros(uni_hid_device_t *d)
{
    (void)gap_update_connection_parameters(d->conn.handle, 6, 12, 0, 50);
}

static uni_error_t bp_on_device_ready(uni_hid_device_t *d)
{
    if (s_dev != NULL) return UNI_ERROR_IGNORE_DEVICE;          /* ya hay uno */
    if (!es_el_nuestro(d->conn.btaddr)) {
        if (!s_emparejando) { poner_evento(ME_RECHAZADO, d->conn.btaddr); return UNI_ERROR_IGNORE_DEVICE; }
        /* Emparejado: la direccion nueva queda en RAM; main.cpp la graba en la NVS
         * cuando los motores esten sin par. */
        portENTER_CRITICAL(&s_mux);
        memcpy(s_mac, d->conn.btaddr, 6);
        memcpy(s_mac_nueva, d->conn.btaddr, 6);
        s_mac_valida = true;
        s_mac_pendiente = true;
        portEXIT_CRITICAL(&s_mux);
        s_emparejando = false;
        btstack_run_loop_remove_timer(&s_t_emparejar);
        poner_evento(ME_EMPAREJADO, d->conn.btaddr);
        s_dev = d;
        s_enlazado = true;
        bp_pedir_parametros(d);
        bp_vibrar(MV_CORTA2);
        return UNI_ERROR_SUCCESS;
    }
    s_dev = d;
    s_enlazado = true;
    bp_pedir_parametros(d);
    poner_evento(ME_CONECTADO, d->conn.btaddr);
    bp_vibrar(MV_CORTA1);
    return UNI_ERROR_SUCCESS;
}

static void bp_on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl)
{
    if (d != s_dev || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    const uni_gamepad_t *gp = &ctl->gamepad;
    uint16_t b = 0;
    if (gp->buttons & BUTTON_A)          b |= MB_A;
    if (gp->buttons & BUTTON_B)          b |= MB_B;
    if (gp->buttons & BUTTON_X)          b |= MB_X;
    if (gp->buttons & BUTTON_Y)          b |= MB_Y;
    if (gp->buttons & BUTTON_SHOULDER_L) b |= MB_LB;
    if (gp->buttons & BUTTON_SHOULDER_R) b |= MB_RB;
    if (gp->dpad & DPAD_UP)              b |= MB_ARRIBA;
    if (gp->dpad & DPAD_DOWN)            b |= MB_ABAJO;
    const int64_t ahora = esp_timer_get_time();

    portENTER_CRITICAL(&s_mux);
    if (s_foto.t_us != 0) {
        const int64_t g = ahora - s_foto.t_us;
        const uint32_t gu = (g > 0x7FFFFFFF) ? 0x7FFFFFFFu : (uint32_t)g;
        if (gu > s_gap_ventana_us) s_gap_ventana_us = gu;
        if (gu > s_gap_total_us)   s_gap_total_us = gu;
    }
    s_foto.ax = gp->axis_x;
    s_foto.ay = gp->axis_y;
    s_foto.botones = b;
    s_foto.bateria = ctl->battery;
    s_foto.t_us = ahora;
    s_foto.n++;
    portEXIT_CRITICAL(&s_mux);

    /* MATAR: LB y RB a la vez en el mismo informe. Lo hace el hilo BLE por su
     * cuenta, sin pasar por el lazo (mando_matar baja los EN como ESPACIO). */
    static bool matar_prev = false;
    const bool matar = (b & (MB_LB | MB_RB)) == (MB_LB | MB_RB);
    if (matar && !matar_prev) mando_matar();          /* una vez por pulsacion (no en cada informe) */
    matar_prev = matar;
}

static const uni_property_t *bp_get_property(uni_property_idx_t idx) { (void)idx; return NULL; }
static void bp_on_oob_event(uni_platform_oob_event_t event, void *data) { (void)event; (void)data; }

static struct uni_platform s_plataforma = {
    .name = "VEGA",
    .init = bp_init,
    .on_init_complete = bp_on_init_complete,
    .on_device_discovered = bp_on_device_discovered,
    .on_device_connected = bp_on_device_connected,
    .on_device_disconnected = bp_on_device_disconnected,
    .on_device_ready = bp_on_device_ready,
    .on_gamepad_data = NULL,
    .on_controller_data = bp_on_controller_data,
    .get_property = bp_get_property,
    .on_oob_event = bp_on_oob_event,
    .device_dump = NULL,
    .register_console_cmds = NULL,
};

/* Tarea BLE: el orden es el de main.c del ejemplo de Bluepad32, sin btstack_stdio_init()
 * (el USB es el teclado del robot). btstack_run_loop_execute() no vuelve. */
static void tarea_bt(void *arg)
{
    (void)arg;
    btstack_init();
    uni_platform_set_custom(&s_plataforma);
    uni_init(0, NULL);
    btstack_run_loop_execute();
    vTaskDelete(NULL);
}

/* ---- API para main.cpp ---- */
void mando_bp32_arrancar(void)
{
    xTaskCreatePinnedToCore(tarea_bt, "bt", 8192, NULL, 3, NULL, 1);
}

void mando_bp32_foto(mando_foto_t *f)
{
    portENTER_CRITICAL(&s_mux);
    *f = s_foto;
    portEXIT_CRITICAL(&s_mux);
}

bool mando_bp32_enlazado(void)   { return s_enlazado; }
bool mando_bp32_emparejando(void) { return s_emparejando; }
void mando_bp32_emparejar(void)  { pedir(PET_EMPAREJAR); }
void mando_bp32_olvidar(void)    { pedir(PET_OLVIDAR); }
void mando_bp32_vibrar(int patron)
{
    portENTER_CRITICAL(&s_mux);
    s_vib_pedida = patron;
    portEXIT_CRITICAL(&s_mux);
    pedir(PET_VIBRAR);
}

uint32_t mando_bp32_gap_ventana_ms(void)
{
    portENTER_CRITICAL(&s_mux);
    const uint32_t g = s_gap_ventana_us;
    s_gap_ventana_us = 0;
    portEXIT_CRITICAL(&s_mux);
    return g / 1000u;
}

uint32_t mando_bp32_gap_total_ms(void)
{
    portENTER_CRITICAL(&s_mux);
    const uint32_t g = s_gap_total_us;
    portEXIT_CRITICAL(&s_mux);
    return g / 1000u;
}

void mando_bp32_poner_mac(const uint8_t mac[6], bool valida)
{
    portENTER_CRITICAL(&s_mux);
    memcpy(s_mac, mac, 6);
    s_mac_valida = valida;
    portEXIT_CRITICAL(&s_mux);
}

bool mando_bp32_mac_pendiente(uint8_t mac[6])
{
    bool p;
    portENTER_CRITICAL(&s_mux);
    p = s_mac_pendiente;
    if (p) memcpy(mac, s_mac_nueva, 6);
    portEXIT_CRITICAL(&s_mux);
    return p;
}
void mando_bp32_mac_grabada(void) { s_mac_pendiente = false; }
bool mando_bp32_borrado_pendiente(void) { return s_borrado_pendiente; }
void mando_bp32_borrado_hecho(void) { s_borrado_pendiente = false; }

int mando_bp32_evento(uint8_t mac[6])
{
    int ev = ME_NADA;
    portENTER_CRITICAL(&s_mux);
    if (s_ev_lee != s_ev_escribe) {
        ev = s_ev[s_ev_lee].ev;
        memcpy(mac, s_ev[s_ev_lee].mac, 6);
        s_ev_lee = (s_ev_lee + 1) % 8;
    }
    portEXIT_CRITICAL(&s_mux);
    return ev;
}

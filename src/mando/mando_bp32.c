/*
 * VEGA · mando/mando_bp32.c — el enlace Bluetooth (BLE) con el mando de Xbox
 *
 * Usa Bluepad32 (que entiende los mandos) sobre BTstack (la pila Bluetooth). Las dos corren en
 * su propio hilo, tarea_bt, con un bucle de eventos: todo lo que pasa en el enlace llega como
 * una llamada a las funciones bp_on_* de este fichero. Esta en C porque Bluepad32 es C.
 *
 * Como habla con el resto del programa (que corre en otras tareas):
 *   - del mando hacia fuera: una foto (stick, botones, bateria) bajo s_mux, y una cola de
 *     eventos (conectado, emparejado...) que la tarea de informe vacia e imprime;
 *   - de fuera hacia el mando: peticiones (emparejar, olvidar, vibrar) que se marcan en bits y
 *     se atienden dentro del hilo BLE, porque BTstack solo se puede tocar desde su hilo;
 *   - LB + RB: el hilo BLE llama directamente a mando_matar(), sin esperar a nadie.
 *
 * Solo se acepta el mando emparejado (su direccion, en la NVS). Con # se abre una ventana de
 * 60 s en la que vale cualquiera, y el primero que se conecta queda emparejado.
 *
 * Contenido:
 *   1. Estado interno y cola de eventos
 *   2. Vibracion y peticiones al hilo BLE
 *   3. Lo que avisa Bluepad32 (bp_on_*)
 *   4. La tarea BLE
 *   5. Lo que usan los demas (mando_bp32_*)
 */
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

/* ======================================================================================
 * 1. Estado interno y cola de eventos
 * ====================================================================================== */

/* Ventana de emparejamiento (#) y patrones de vibracion */
#define EMPAREJAR_MS   60000
#define VIB_CORTA_MS   150
#define VIB_LARGA_MS   600
#define VIB_HUECO_MS   150
#define VIB_FUERZA     128

/* Cerrojo de todo lo que se comparte con otras tareas */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* Ultima foto del mando, enlace y ventana de emparejamiento */
static mando_foto_t s_foto;
static volatile bool s_enlazado = false;
static volatile bool s_emparejando = false;
/* Mayor hueco entre dos informes del mando (us): en la ventana actual y desde el arranque */
static uint32_t s_gap_ventana_us = 0, s_gap_total_us = 0;
/* Direccion del mando emparejado, y la nueva o el borrado que falta pasar a la NVS */
static uint8_t  s_mac[6];
static bool     s_mac_valida = false;
static uint8_t  s_mac_nueva[6];
static volatile bool s_mac_pendiente = false;
static volatile bool s_borrado_pendiente = false;

/* Cola de eventos para la consola: un anillo de 8 (si se llena, el evento se pierde) */
typedef struct { int ev; uint8_t mac[6]; } evento_t;
static evento_t s_ev[8];
static int s_ev_lee = 0, s_ev_escribe = 0;

/* Mete un evento del mando en la cola para la consola */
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

#define PET_EMPAREJAR (1u << 0)
#define PET_OLVIDAR   (1u << 1)
#define PET_VIBRAR    (1u << 2)
static volatile uint32_t s_peticiones = 0;
static volatile int s_vib_pedida = 0;
static volatile bool s_reg_pendiente = false;
static btstack_context_callback_registration_t s_reg;

static uni_hid_device_t *s_dev = NULL;
static btstack_timer_source_t s_t_emparejar;
static btstack_timer_source_t s_t_vib;
static int s_vib_quedan = 0, s_vib_dur = 0;

/* ======================================================================================
 * 2. Vibracion y peticiones al hilo BLE
 * ====================================================================================== */

/* Un paso del patron de vibracion */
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

/* Empieza un patron de vibracion */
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

/* Cierra la ventana de emparejamiento */
static void bp_fin_emparejar(btstack_timer_source_t *ts)
{
    (void)ts;
    if (s_emparejando) {
        s_emparejando = false;
        poner_evento(ME_EMPAREJAR_NADIE, NULL);
    }
}

/* Atiende en el hilo BLE las peticiones de otras tareas */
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

/* Pide algo al hilo BLE */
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

/* ======================================================================================
 * 3. Lo que avisa Bluepad32
 * ====================================================================================== */

/* Callbacks de la plataforma Bluepad32 */
static void bp_init(int argc, const char **argv) { (void)argc; (void)argv; }

/* Bluepad32 listo: empieza a buscar el mando */
static void bp_on_init_complete(void)
{
    uni_bt_start_scanning_and_autoconnect_unsafe();
}

/* Si la direccion es la del mando emparejado */
static bool es_el_nuestro(const uint8_t *addr)
{
    bool ok;
    portENTER_CRITICAL(&s_mux);
    ok = s_mac_valida && memcmp(addr, s_mac, 6) == 0;
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

/* Dispositivo visto: solo se acepta el emparejado (o cualquiera al emparejar) */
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

/* Mando conectado */
static void bp_on_device_connected(uni_hid_device_t *d) { (void)d; }

/* Mando desconectado: el enlace cae al momento */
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

/* Pide un supervision timeout de 500 ms al mando */
static void bp_pedir_parametros(uni_hid_device_t *d)
{
    (void)gap_update_connection_parameters(d->conn.handle, 6, 12, 0, 50);
}

/* Mando listo: pide los parametros de conexion */
static uni_error_t bp_on_device_ready(uni_hid_device_t *d)
{
    if (s_dev != NULL) return UNI_ERROR_IGNORE_DEVICE;
    if (!es_el_nuestro(d->conn.btaddr)) {
        if (!s_emparejando) { poner_evento(ME_RECHAZADO, d->conn.btaddr); return UNI_ERROR_IGNORE_DEVICE; }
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

/* Informe del mando: guarda stick y botones; LB+RB mata */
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

    static bool matar_prev = false;
    const bool matar = (b & (MB_LB | MB_RB)) == (MB_LB | MB_RB);
    if (matar && !matar_prev) mando_matar();
    matar_prev = matar;
}

/* Sin propiedades */
static const uni_property_t *bp_get_property(uni_property_idx_t idx) { (void)idx; return NULL; }
/* Sin eventos fuera de banda */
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

/* ======================================================================================
 * 4. La tarea BLE
 * ====================================================================================== */

/* Tarea BLE: arranca BTstack y Bluepad32 y corre su bucle */
static void tarea_bt(void *arg)
{
    (void)arg;
    btstack_init();
    uni_platform_set_custom(&s_plataforma);
    uni_init(0, NULL);
    btstack_run_loop_execute();
    vTaskDelete(NULL);
}

/* Crea la tarea BLE */
void mando_bp32_arrancar(void)
{
    xTaskCreatePinnedToCore(tarea_bt, "bt", 8192, NULL, 3, NULL, 1);
}

/* ======================================================================================
 * 5. Lo que usan los demas modulos
 * ====================================================================================== */

/* Ultima foto del mando */
void mando_bp32_foto(mando_foto_t *f)
{
    portENTER_CRITICAL(&s_mux);
    *f = s_foto;
    portEXIT_CRITICAL(&s_mux);
}

/* Si hay un mando conectado */
bool mando_bp32_enlazado(void)   { return s_enlazado; }
/* Si la ventana de emparejamiento esta abierta */
bool mando_bp32_emparejando(void) { return s_emparejando; }
/* Abre la ventana de emparejamiento (tecla #) */
void mando_bp32_emparejar(void)  { pedir(PET_EMPAREJAR); }
/* Olvida el mando emparejado (tecla $) */
void mando_bp32_olvidar(void)    { pedir(PET_OLVIDAR); }
/* Pide un patron de vibracion */
void mando_bp32_vibrar(int patron)
{
    portENTER_CRITICAL(&s_mux);
    s_vib_pedida = patron;
    portEXIT_CRITICAL(&s_mux);
    pedir(PET_VIBRAR);
}

/* Mayor hueco entre informes en la ultima ventana (ms) */
uint32_t mando_bp32_gap_ventana_ms(void)
{
    portENTER_CRITICAL(&s_mux);
    const uint32_t g = s_gap_ventana_us;
    s_gap_ventana_us = 0;
    portEXIT_CRITICAL(&s_mux);
    return g / 1000u;
}

/* Mayor hueco entre informes desde el arranque (ms) */
uint32_t mando_bp32_gap_total_ms(void)
{
    portENTER_CRITICAL(&s_mux);
    const uint32_t g = s_gap_total_us;
    portEXIT_CRITICAL(&s_mux);
    return g / 1000u;
}

/* Fija la direccion del mando emparejado */
void mando_bp32_poner_mac(const uint8_t mac[6], bool valida)
{
    portENTER_CRITICAL(&s_mux);
    memcpy(s_mac, mac, 6);
    s_mac_valida = valida;
    portEXIT_CRITICAL(&s_mux);
}

/* Si hay una direccion nueva para grabar en la NVS */
bool mando_bp32_mac_pendiente(uint8_t mac[6])
{
    bool p;
    portENTER_CRITICAL(&s_mux);
    p = s_mac_pendiente;
    if (p) memcpy(mac, s_mac_nueva, 6);
    portEXIT_CRITICAL(&s_mux);
    return p;
}
/* Confirma que la direccion ya esta en la NVS */
void mando_bp32_mac_grabada(void) { s_mac_pendiente = false; }
/* Si hay que borrar la direccion de la NVS */
bool mando_bp32_borrado_pendiente(void) { return s_borrado_pendiente; }
/* Confirma el borrado de la NVS */
void mando_bp32_borrado_hecho(void) { s_borrado_pendiente = false; }

/* Saca el siguiente evento del mando para la consola */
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

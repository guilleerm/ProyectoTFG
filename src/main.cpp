/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas VEGA (ETSISI-UPM)
 *  VARIANTE DE BANCO - LIMITES DE LAS PATAS, GRADO A GRADO (v2)
 *  (robot montado, patas en el aire). SOLO MUEVE LOS SERVOS DE CADERA.
 * ===========================================================================
 *
 *  NO ES EL PROGRAMA DE NINGUNA FASE NI EL DE INTEGRACION. Es una variante,
 *  como la d9f4087: el commit siguiente a este devuelve src/main.cpp al
 *  programa de integracion (fase 12, a35dfb4). Para usar la variante:
 *      git checkout <hash de esta variante> -- src/main.cpp
 *  y para volver al de integracion:
 *      git checkout HEAD -- src/main.cpp
 *  Sustituye a la primera version de esta variante (b144ac8), que arrancaba
 *  sin pulsos y movia una sola pata. Cambios pedidos por el alumno el
 *  26/10/2026: (1) al arrancar, LAS DOS PATAS se ponen solas en la nominal y
 *  de ahi se parte; (2) primero se buscan los limites de las dos patas; la
 *  comprobacion de la nominal con el transportador va despues.
 *
 *  PARA QUE SIRVE
 *  ---------------------------------------------------------------------------
 *  Mover cada pata desde su postura nominal un grado por pulsacion, hacia
 *  "extender" y hacia "recoger", para medir con las piezas reales (a) donde
 *  empieza a rozar y (b) hasta donde llega de verdad. El CAD solo comprobo
 *  posturas sueltas (3D/Registro_CAD_pata_v7.md, seccion 2) y no comprobo la
 *  rueda y el neumatico contra el cuerpo.
 *
 *  CONVENIO DE ANGULO (el del CAD, 3D/Pata_v7_vista_lateral.md)
 *  ---------------------------------------------------------------------------
 *  theta = angulo del femur (el brazo del servo) desde la horizontal, hacia
 *  el lado de la biela, NEGATIVO HACIA ABAJO. Nominal -52 grados. Mas
 *  negativo = la pata se EXTIENDE (baja la rueda); menos negativo = se RECOGE.
 *
 *  DE DONDE SALEN LOS MICROSEGUNDOS (datos del plan, FASE 8; no se derivan aqui)
 *  ---------------------------------------------------------------------------
 *  - Brazo montado el 24/10/2026 con el eje en el neutro: a 1500 us el brazo
 *    queda a theta = -55 grados (transportador, alumno). Es el ANCLA.
 *  - Pendientes medidas en la fase 8: S1 10,21 us/grado, S2 10,14 us/grado.
 *  - Sentido: "subir us -> antihorario visto desde el brazo", y los dos lados
 *    son espejo: en S1 subir us EXTIENDE la pata, en S2 la RECOGE. Por eso:
 *        S1:  us = 1500 + 10,21 * (-55 - theta)
 *        S2:  us = 1500 + 10,14 * (theta + 55)
 *    -> nominal -52: S1 1469 us, S2 1530 us (CALCULO SIN COMPROBAR: la tecla
 *       m, con E/R, sirve para verificarlo con el transportador al final).
 *
 *  FRENO EN EL CODIGO (eleccion del procedimiento, prompt de la sesion)
 *  ---------------------------------------------------------------------------
 *  1) Nunca mas de 20 grados desde la nominal (theta -72 .. -32): la pulsacion
 *     que pasaria de ahi no mueve nada y lo dice en su linea.
 *  2) Al marcar ROCE o TOPE, ese lado queda BLOQUEADO para esa pata (no se
 *     puede volver a alejar de la nominal por ese lado; si hacia ella), y la
 *     pata SE APARTA un grado hacia la nominal en el mismo momento, para no
 *     quedarse apretando contra lo que toca (un DS3218MG bloqueado tira de
 *     1,5-1,8 A, datasheet 3-4). Para repetir un lado: reiniciar la placa.
 *  3) A los 4 s del arranque las DOS patas se enganchan en su nominal (salto
 *     a la velocidad del servo) y se quedan sujetas ahi. Solo se mueve la pata
 *     ELEGIDA; al cambiar de pata con d, la que se deja vuelve a su nominal y
 *     se queda sujeta.
 *  4) Rampa de 5 us cada 10 ms (la del barrido lento de la fase 8): un grado
 *     tarda ~20 ms y volver a la nominal desde 20 grados, ~0,4 s.
 *  5) Ventana de software 1000-2000 us por encima de todo (la de la fase 8).
 *  ESPACIO quita el PULSO de las dos, no la tension: si algo zumba, huele o se
 *  calienta, QUITAR LA BATERIA.
 *
 *  LO QUE ESTE PROGRAMA NO ARRANCA
 *  ---------------------------------------------------------------------------
 *  - Motores de las ruedas: EN1 (GPIO4) y EN2 (GPIO15) se ponen a 0 como
 *    salidas en el arranque (deshabilitados a proposito, ademas de los
 *    pull-down de la placa) y no se crea ningun driver ni motor.
 *  - IMU: no se arranca (ni SPI ni sh2). Encoders, ADC, NVS: tampoco.
 *
 *  EL REGISTRO: UNA PULSACION = UNA LINEA, Y NADA MAS
 *  ---------------------------------------------------------------------------
 *  Sin latidos ni estados periodicos. Lineas del programa:
 *   INICIO ...   linea de arranque de la pata elegida (sale a los 4 s del
 *                arranque, al enganchar las dos patas, porque el monitor del
 *                USB nativo se engancha ~0,6 s tarde; otra vez con d y con ?).
 *   BARRIDO L 07/20 | theta -59.0 | S1 1541 us [| AVISO o MARCA]
 *       L/R      pata (L = pIZQ = S1 = GPIO47; R = pDER = S2 = GPIO48)
 *       07/20    grados desde la nominal (redondeado) / freno de software
 *       theta    angulo ORDENADO segun el mapa calculado (no medido)
 *       S1 us    pulso ORDENADO a ese servo
 *   Marcas: ROCE k / TOPE k (k = numero de marca correlativo, para apuntar a
 *   su lado QUE roza con QUE) y NOMINAL MEDIDA (la pata esta en -52 segun el
 *   transportador). Las teclas desconocidas no imprimen nada. Los bytes que
 *   llegan en los 3 primeros segundos, las rafagas de mas de 2 bytes en 10 ms
 *   y la autorrepeticion (mismo byte antes de 60 ms) se tiran sin imprimir
 *   (filtro de las fases 8 y 12: el eco del PC entra como teclas).
 *   Al arrancar, ESP-IDF imprime sus propias lineas (bootloader, cpu_start):
 *   no son del programa. Los avisos de los drivers se callan (nivel ERROR).
 *
 *  TECLADO (en `pio device monitor`)
 *  ---------------------------------------------------------------------------
 *     e        EXTENDER un grado          r   RECOGER un grado
 *     x        marcar ROCE (bloquea ese lado y se aparta un grado)
 *     t        marcar TOPE (igual)
 *     n        volver a la NOMINAL calculada
 *     d        cambiar de pata (L <-> R; la que se deja vuelve a la nominal)
 *     E        extender 1 us (fino)       R   recoger 1 us (fino; solo para
 *                                             llevar la pata a -52 con el
 *                                             transportador)
 *     m        marcar NOMINAL MEDIDA (el transportador dice -52 ahora)
 *     espacio  soltar las dos (sin pulsos)
 *     s        volver a enganchar las dos en la nominal (tras espacio)
 *     ?        repetir la linea de arranque
 *
 *  Lo que NO toca: sdkconfig, particiones, componentes, platformio.ini.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ------------------------------- Servos ---------------------------------- */
#define SERVO_FREQ_HZ      300                 /* datasheet DS3218MG 4-6: 50-330 Hz */
#define SERVO_RES          LEDC_TIMER_14_BIT
#define SERVO_CUENTAS      16384.0f            /* 2^14 cuentas = un periodo */
#define SERVO_TIMER        LEDC_TIMER_2        /* el mismo que en las fases 8-12 */
#define SERVO_MODO         LEDC_LOW_SPEED_MODE
#define SERVO_PERIODO_US   (1000000.0f / SERVO_FREQ_HZ)
#define LIM_MIN_US         1000                /* ventana de software (fase 8) */
#define LIM_MAX_US         2000

/* ------------------------- Geometria del barrido -------------------------- */
#define THETA_ANCLA        (-55.0f)            /* brazo a -55 con el eje a 1500 us (24/10/2026) */
#define US_ANCLA           1500.0f
#define THETA_NOM          (-52.0f)            /* nominal de la pata v7 */
#define MAX_GRADOS         20                  /* freno: +-20 grados desde la nominal */
#define EPS_GRADOS         0.001f
#define RAMPA_US_TICK      5                   /* 5 us cada 10 ms (barrido lento de la fase 8) */
#define CONTROL_MS         10

/* --------------------------- Motores (apagados) --------------------------- */
#define EN1_GPIO           GPIO_NUM_4          /* EN de FOC1 (continuidad 06/10/2026) */
#define EN2_GPIO           GPIO_NUM_15         /* EN de FOC2 */

/* ------------------------------- Teclado --------------------------------- */
#define IGNORAR_TECLAS_MS  3000                /* eco del PC al abrir el puerto */
#define MAX_BYTES_LECTURA  2                   /* mas en 10 ms = rafaga de eco */
#define AUTOREPETICION_MS  60                  /* tecla mantenida (fase 12) */
#define INICIO_MS          4000                /* enganche automatico y linea de arranque */

typedef struct {
    const char     *letra;     /* L / R */
    const char     *pieza;     /* pIZQ / pDER */
    const char     *servo;     /* S1 / S2 */
    int             gpio;
    ledc_channel_t  canal;
    float           k;         /* us por grado medido (fase 8) */
    float           signo;     /* +1: subir us extiende (S1); -1: subir us recoge (S2) */
} pata_def_t;

static const pata_def_t PATA[2] = {
    { "L", "pIZQ", "S1", 47, LEDC_CHANNEL_2, 10.21f, +1.0f },
    { "R", "pDER", "S2", 48, LEDC_CHANNEL_3, 10.14f, -1.0f },
};

/* Estado: lo toca SOLO la tarea del barrido (teclado + rampa), sin carreras. */
static int   g_pata = 0;                          /* pata elegida: empieza la izquierda (S1) */
static bool  g_activo = false;                    /* las dos reciben pulsos */
static float g_theta[2]  = { THETA_NOM, THETA_NOM };   /* theta ordenado de cada pata */
static int   g_obj_us[2] = { 0, 0 };              /* pulso ordenado */
static int   g_act_us[2] = { 0, 0 };              /* pulso que sale (rampa) */
static bool  g_bloq[2][2] = { { false, false }, { false, false } };  /* [pata][0 extender, 1 recoger] */
static int   g_ultimo_lado[2] = { -1, -1 };       /* lado del ultimo paso: 0 extender, 1 recoger */
static int   g_marcas = 0;
static bool  g_teclado_ok = false;
static esp_reset_reason_t g_motivo;

/* ============================= Conversiones ============================== */

/* S1: us = 1500 + k*(ancla - theta)   S2: us = 1500 - k*(ancla - theta) */
static int us_de_theta(int p, float theta)
{
    int us = (int)lroundf(US_ANCLA + PATA[p].signo * PATA[p].k * (THETA_ANCLA - theta));
    if (us < LIM_MIN_US) us = LIM_MIN_US;
    if (us > LIM_MAX_US) us = LIM_MAX_US;
    return us;
}

static float theta_de_us(int p, int us)
{
    return THETA_ANCLA - ((float)us - US_ANCLA) / (PATA[p].signo * PATA[p].k);
}

static uint32_t us_a_duty(int us) { return (uint32_t)lroundf((float)us * SERVO_CUENTAS / SERVO_PERIODO_US); }

static const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_USB:      return "USB";
    case ESP_RST_JTAG:     return "JTAG";
    default:               return "otro";
    }
}

/* ================================ LEDC =================================== */

static bool servo_ledc_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = SERVO_MODO;
    t.duty_resolution = SERVO_RES;
    t.timer_num       = SERVO_TIMER;
    t.freq_hz         = SERVO_FREQ_HZ;
    t.clk_cfg         = LEDC_USE_APB_CLK;
    if (ledc_timer_config(&t) != ESP_OK) return false;
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num   = PATA[i].gpio;
        c.speed_mode = SERVO_MODO;
        c.channel    = PATA[i].canal;
        c.timer_sel  = SERVO_TIMER;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.duty       = 0;                      /* sin pulsos hasta el enganche automatico */
        c.hpoint     = 0;
        if (ledc_channel_config(&c) != ESP_OK) return false;
    }
    return true;
}

static void pulso(int p, int us)               /* us = 0 -> sin pulso */
{
    const uint32_t d = (us > 0) ? us_a_duty(us) : 0;
    if (ledc_set_duty(SERVO_MODO, PATA[p].canal, d) != ESP_OK ||
        ledc_update_duty(SERVO_MODO, PATA[p].canal) != ESP_OK) {
        printf("ERROR LEDC en %s: el pulso no ha cambiado\n", PATA[p].servo);
    }
}

/* Rampa: cada 10 ms el pulso que sale de cada pata se acerca 5 us al ordenado. */
static void rampa_tick(void)
{
    if (!g_activo) return;
    for (int p = 0; p < 2; p++) {
        if (g_act_us[p] == g_obj_us[p]) continue;
        const int d = g_obj_us[p] - g_act_us[p];
        g_act_us[p] += (d > RAMPA_US_TICK) ? RAMPA_US_TICK : ((d < -RAMPA_US_TICK) ? -RAMPA_US_TICK : d);
        pulso(p, g_act_us[p]);
    }
}

/* ================================ Lineas ================================= */

static void linea_inicio(void)
{
    const pata_def_t *p = &PATA[g_pata];
    const int us_nom = us_de_theta(g_pata, THETA_NOM);
    const int us_ext = us_de_theta(g_pata, THETA_NOM - MAX_GRADOS);
    const int us_rec = us_de_theta(g_pata, THETA_NOM + MAX_GRADOS);
    printf("INICIO BARRIDO pata %s = %s | %s GPIO%d | nominal theta %.1f = %d us | extender = %s us, "
           "recoger = %s us | freno +-%d grados: extender hasta theta %.1f = %d us, recoger hasta %.1f = %d us | "
           "%s (L S1 %d us, R S2 %d us) | motores EN1/EN2 a 0, IMU sin arrancar | reset %d (%s)\n",
           p->letra, p->pieza, p->servo, p->gpio, (double)THETA_NOM, us_nom,
           p->signo > 0 ? "sube" : "baja", p->signo > 0 ? "baja" : "sube", MAX_GRADOS,
           (double)(THETA_NOM - MAX_GRADOS), us_ext, (double)(THETA_NOM + MAX_GRADOS), us_rec,
           g_activo ? "LAS DOS PATAS SUJETAS" : "LAS DOS SIN PULSOS (s engancha)",
           g_obj_us[0], g_obj_us[1], (int)g_motivo, nombre_reset(g_motivo));
}

static void linea(const char *aviso)
{
    const pata_def_t *p = &PATA[g_pata];
    const int grados = (int)lroundf(fabsf(g_theta[g_pata] - THETA_NOM));
    printf("BARRIDO %s %02d/%02d | theta %.1f | %s %d us%s%s\n", p->letra, grados, MAX_GRADOS,
           (double)g_theta[g_pata], p->servo, g_obj_us[g_pata], aviso ? " | " : "", aviso ? aviso : "");
}

/* ============================== Maniobra ================================= */

/* Lado de la nominal en el que esta theta: 0 extender (mas negativo), 1 recoger */
static int lado_de(float theta)
{
    const float d = theta - THETA_NOM;
    if (d < -EPS_GRADOS) return 0;
    if (d > EPS_GRADOS)  return 1;
    return -1;                                 /* en la nominal */
}

static void a_nominal(int p)                   /* ordena la nominal (la rampa la lleva) */
{
    g_theta[p] = THETA_NOM;
    g_obj_us[p] = us_de_theta(p, THETA_NOM);
    g_ultimo_lado[p] = -1;
}

/* Mueve la pata elegida a 'nuevo' si el freno lo permite; si no, dice por que. */
static void mover_a(float nuevo, int us_fino)
{
    const int p = g_pata;
    if (!g_activo) { linea("SIN PULSOS: pulsa s para enganchar las dos en la nominal"); return; }

    const float d_viejo = fabsf(g_theta[p] - THETA_NOM);
    const float d_nuevo = fabsf(nuevo - THETA_NOM);
    const int lado = lado_de(nuevo);
    const bool se_aleja = d_nuevo > d_viejo + EPS_GRADOS;

    if (se_aleja && lado >= 0 && g_bloq[p][lado]) {
        linea(lado == 0 ? "NO SIGUE: ROCE/TOPE ya marcado hacia extender"
                        : "NO SIGUE: ROCE/TOPE ya marcado hacia recoger");
        return;
    }
    if (d_nuevo > (float)MAX_GRADOS + EPS_GRADOS) {
        linea("NO SIGUE: freno de software (20 grados desde la nominal)");
        return;
    }
    g_theta[p] = nuevo;
    g_obj_us[p] = (us_fino > 0) ? us_fino : us_de_theta(p, nuevo);
    if (lado >= 0) g_ultimo_lado[p] = lado;
    linea(NULL);
}

static void paso_grados(float dtheta)          /* extender = -1, recoger = +1 */
{
    mover_a(g_theta[g_pata] + dtheta, 0);
}

static void paso_fino(int extender)            /* 1 us en el sentido de la pata */
{
    const int p = g_pata;
    const int dus = (extender ? +1 : -1) * (PATA[p].signo > 0 ? +1 : -1);
    const int us = g_obj_us[p] + dus;
    mover_a(theta_de_us(p, us), us);
}

static void marcar(const char *que)            /* "ROCE" o "TOPE" */
{
    const int p = g_pata;
    if (!g_activo) { linea("SIN PULSOS: no hay nada que marcar"); return; }
    char txt[112];
    g_marcas++;
    int lado = lado_de(g_theta[p]);
    if (lado < 0) lado = g_ultimo_lado[p];
    if (lado < 0) {                            /* en la nominal y sin haberse movido */
        snprintf(txt, sizeof(txt), "%s %d | en la nominal, sin sentido: no bloquea nada", que, g_marcas);
        linea(txt);
        return;
    }
    g_bloq[p][lado] = true;

    /* Se aparta un grado hacia la nominal (o hasta ella si queda menos) */
    float aparta = g_theta[p] + (lado == 0 ? +1.0f : -1.0f);
    if (lado_de(aparta) != lado) aparta = THETA_NOM;
    const int us_aparta = us_de_theta(p, aparta);
    snprintf(txt, sizeof(txt), "%s %d | bloqueado hacia %s | se aparta a theta %.1f = %d us", que, g_marcas,
             lado == 0 ? "extender" : "recoger", (double)aparta, us_aparta);
    linea(txt);                                /* la linea lleva la postura DE LA MARCA */
    g_theta[p] = aparta;
    g_obj_us[p] = us_aparta;
}

/* Las dos patas a la nominal y sujetas: salto a la velocidad del servo,
 * porque no se sabe donde estan (sin pulso cuelgan sueltas). */
static void enganchar_las_dos(void)
{
    for (int p = 0; p < 2; p++) {
        a_nominal(p);
        g_act_us[p] = g_obj_us[p];
        pulso(p, g_act_us[p]);
    }
    g_activo = true;
}

static void soltar(void)
{
    pulso(0, 0);
    pulso(1, 0);
    const bool estaba = g_activo;
    g_activo = false;
    linea(estaba ? "SUELTAS LAS DOS (sin pulsos)" : "ya estaban sin pulsos");
}

static void cambiar_pata(void)
{
    a_nominal(g_pata);                         /* la que se deja vuelve a su nominal, sujeta */
    g_pata = 1 - g_pata;
    linea_inicio();
}

static void tecla(char c)
{
    switch (c) {
    case 'e': paso_grados(-1.0f); break;
    case 'r': paso_grados(+1.0f); break;
    case 'E': paso_fino(1); break;
    case 'R': paso_fino(0); break;
    case 'x': marcar("ROCE"); break;
    case 't': marcar("TOPE"); break;
    case 'n':
        if (!g_activo) { linea("SIN PULSOS: pulsa s para enganchar las dos en la nominal"); break; }
        a_nominal(g_pata);
        linea("NOMINAL");
        break;
    case 'm':
        if (!g_activo) { linea("SIN PULSOS: no hay nada que marcar"); break; }
        g_marcas++;
        {
            char txt[64];
            snprintf(txt, sizeof(txt), "NOMINAL MEDIDA %d (transportador en -52)", g_marcas);
            linea(txt);
        }
        break;
    case 'd': cambiar_pata(); break;
    case 's':
        if (g_activo) { linea("YA ENGANCHADAS"); break; }
        enganchar_las_dos();
        linea("ENGANCHADAS LAS DOS EN LA NOMINAL");
        break;
    case ' ': soltar(); break;
    case '?': linea_inicio(); break;
    default: break;                            /* nada que no sea de la maniobra */
    }
}

/* ============================== Teclado ================================== */

static bool teclado_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {};
        cfg.tx_buffer_size = 1024;
        cfg.rx_buffer_size = 256;
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) return false;
    }
    usb_serial_jtag_vfs_use_driver();
    return true;
}

static void leer_teclado(void)
{
    if (!g_teclado_ok) return;
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (r <= 0) return;
    const int64_t ahora = esp_timer_get_time();
    if (ahora < (int64_t)IGNORAR_TECLAS_MS * 1000 || r > MAX_BYTES_LECTURA) return;   /* eco, en silencio */
    static uint8_t ultimo = 0;
    static int64_t t_ultimo = 0;
    for (int j = 0; j < r; j++) {
        if (buf[j] == ultimo && (ahora - t_ultimo) < (int64_t)AUTOREPETICION_MS * 1000) {
            t_ultimo = ahora;                  /* tecla mantenida: se queda en una */
            continue;
        }
        ultimo = buf[j];
        t_ultimo = ahora;
        tecla((char)buf[j]);
    }
}

/* ================================ Tarea ================================== */

static void tarea_barrido(void *arg)
{
    (void)arg;
    bool arrancado = false;
    TickType_t t = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&t, pdMS_TO_TICKS(CONTROL_MS));
        if (!arrancado) {
            if (esp_timer_get_time() < (int64_t)INICIO_MS * 1000) continue;
            enganchar_las_dos();               /* las dos patas a la nominal, solas */
            linea_inicio();
            arrancado = true;
        }
        leer_teclado();
        rampa_tick();
    }
}

extern "C" void app_main(void)
{
    g_motivo = esp_reset_reason();
    esp_log_level_set("*", ESP_LOG_ERROR);     /* nada que no sea de la maniobra */

    /* Motores de las ruedas DESHABILITADOS a proposito: EN1 y EN2 a 0 */
    gpio_config_t en = {};
    en.pin_bit_mask = (1ULL << EN1_GPIO) | (1ULL << EN2_GPIO);
    en.mode = GPIO_MODE_OUTPUT;
    en.pull_down_en = GPIO_PULLDOWN_ENABLE;
    gpio_config(&en);
    gpio_set_level(EN1_GPIO, 0);
    gpio_set_level(EN2_GPIO, 0);

    if (!servo_ledc_init()) {
        printf("ERROR: el LEDC de los servos no se ha podido configurar; el programa no movera nada\n");
        return;
    }
    for (int p = 0; p < 2; p++) g_obj_us[p] = g_act_us[p] = us_de_theta(p, THETA_NOM);
    g_teclado_ok = teclado_init();
    if (!g_teclado_ok) printf("ERROR: sin teclado por el USB nativo; las patas iran a la nominal y no se moveran mas\n");

    if (xTaskCreatePinnedToCore(tarea_barrido, "barrido", 6144, NULL, 3, NULL, 1) != pdPASS) {
        printf("ERROR: no se ha podido crear la tarea del barrido\n");
    }
}

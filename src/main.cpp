/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 8 - servos de cadera (2x DS3218MG) SIN carga mecanica
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 6 (lectura de los AS5600), que
 *  sigue recuperable con `git show 2c40776:src/main.cpp`. Los de las fases
 *  anteriores: fase 5 `git show feb9113:src/main.cpp` (y `88a1623`, prueba de
 *  10 min), fase 4 `git show bd0dfb3:src/main.cpp`, fase 3
 *  `git show 7e9f231:src/main.cpp`. Las cifras de esas fases las produjeron
 *  ESOS programas, no este.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Genera la senal de los dos servos de cadera con el periferico LEDC del
 *  ESP32-S3 (un generador de PWM por hardware: una vez configurado, el pulso
 *  sale solo, sin que la CPU intervenga en cada periodo) y deja moverlos
 *  DESDE EL TECLADO del monitor serie, para buscar a mano los dos puntos de la
 *  calibracion theta -> microsegundos. Cada segundo imprime una linea por servo
 *  y una de resumen (con el motivo del reset), todas con el mismo numero `n`.
 *
 *      Servo  GPIO    Canal LEDC       Temporizador LEDC
 *      S1     47      LEDC_CHANNEL_2   LEDC_TIMER_2
 *      S2     48      LEDC_CHANNEL_3   LEDC_TIMER_2
 *
 *  QUE ES EL "MAPEO theta -> us" (lo que esta fase tiene que medir)
 *  ---------------------------------------------------------------------------
 *  Un servo de modelismo no recibe un angulo: recibe un pulso cada periodo, y
 *  la ANCHURA del pulso (en microsegundos) le dice a que posicion ir. Para que
 *  el firmware pueda pedir "pon la cadera a 10 grados" hace falta la recta que
 *  convierte grados en microsegundos. El datasheet del DS3218MG da esa recta
 *  para la variante de 180 grados (500-2500 us = 180 grados, su apartado 4-4);
 *  el servo montado es la variante de 270 grados, asi que la recta se MIDE:
 *  se lleva el brazo del servo a dos rayas conocidas de un transportador y se
 *  apunta el pulso que hace falta para cada una. Dos puntos -> una recta.
 *  Este programa NO calcula la recta: la calcula quien analiza el volcado, con
 *  las marcas (`MARCA k`) que deja el alumno y la raya que lee en cada una.
 *
 *  POR QUE 300 Hz (y no 333)
 *  ---------------------------------------------------------------------------
 *  Datasheet DS3218MG (Datasheets/DS3218MG_Servo_20KG_Datasheet.pdf.pdf,
 *  leido con `pdftotext -layout`), apartado 4-6: frecuencia de trabajo
 *  50-330 Hz. 333 Hz queda FUERA de ese rango; 300 Hz deja margen. El periodo
 *  es 1/300 s = 3333,3 us, y el pulso mas ancho del datasheet (2500 us,
 *  apartado 4-2) cabe dentro con 833 us de sobra.
 *
 *  POR QUE 14 BITS
 *  ---------------------------------------------------------------------------
 *  El LEDC reparte cada periodo en 2^14 = 16384 cuentas: 3333,3 us / 16384 =
 *  0,20 us por cuenta. La banda muerta del servo es 3 us (apartado 4-5): el
 *  servo no distingue cambios menores que eso, asi que 0,2 us de paso sobra
 *  (unas 15 cuentas por banda muerta). Con 80 MHz de APB el divisor del
 *  temporizador sale 80e6 / (300 * 16384) = 16,3, que el LEDC admite; si no
 *  cupiera, ledc_timer_config() devolveria error y el arranque lo diria.
 *  El pulso se convierte a cuentas con 2^14 (no 2^14 - 1): una cuenta mas o
 *  menos son 0,2 us, pero 2^14 cuentas son exactamente un periodo.
 *
 *  POR QUE LEDC_TIMER_2 (y por que el motor no lo pisa)
 *  ---------------------------------------------------------------------------
 *  Leido en el codigo del componente, no en su documentacion
 *  (components/esp_simplefoc/port/esp/esp_hal_bldc_3pwm.cpp):
 *   - lineas 14-26: tabla de recursos con DOS grupos MCPWM (0 y 1) y canales
 *     LEDC 0..8;
 *   - lineas 153-169 (checkAvailableDriver): busca PRIMERO un grupo MCPWM
 *     libre y solo si no queda ninguno pasa a LEDC (lineas 173-187);
 *   - lineas 346-371: la ruta LEDC usa SIEMPRE `LEDC_TIMER_0`.
 *  El ESP32-S3 tiene 2 grupos MCPWM (sdkconfig: CONFIG_SOC_MCPWM_GROUPS=2),
 *  asi que los dos motores (dos BLDCDriver3PWM) se quedan uno con cada grupo
 *  MCPWM y la ruta LEDC no se usa. Y el `arduino-foc` gestionado no compila
 *  su fichero de LEDC (esp32_ledc_mcu.cpp no esta en su CMakeLists.txt).
 *  Aun asi los servos van al temporizador 2 y a los canales 2 y 3: si algun
 *  dia un tercer driver cayera en la ruta LEDC, usaria el temporizador 0 (no
 *  el nuestro), aunque sus canales automaticos serian el 0, 1 y 2 y el 2
 *  CHOCARIA con S1: no se puede crear un tercer driver sin cambiar esto.
 *  Reloj: en el S3 todos los temporizadores LEDC comparten fuente de reloj
 *  (comentario de `clk_cfg` en driver/ledc.h); se usa APB, la misma que usa
 *  la ruta LEDC del componente, para que nunca choquen.
 *
 *  SEGURIDAD (lo que hace el programa para no enclavar un servo)
 *  ---------------------------------------------------------------------------
 *   - Arranca SIN PULSOS: la salida LEDC se queda a 0 y los servos no reciben
 *     ninguna orden hasta que el alumno pulsa `p`. Asi el monitor recoge el
 *     bloque de arranque antes de que se mueva nada.
 *   - Al enganchar (`p`) va al neutro, 1500 us (apartado 4-3 del datasheet).
 *     Desde donde este el brazo hasta el neutro va a la velocidad del propio
 *     servo, porque el programa no sabe donde estaba: por eso SIN carga.
 *   - VENTANA DE SOFTWARE 1000-2000 us: ninguna tecla lleva el pulso fuera de
 *     ella. Es un parametro de este programa (no una medida) y esta muy dentro
 *     de los 500-2500 us del datasheet: no hace falta llegar a los topes
 *     electricos para calibrar, y lejos de ellos no hay riesgo de que el
 *     servo se quede empujando contra su tope interno (bloqueo = 1,5 A a 5 V
 *     y 1,8 A a 6,8 V, apartado 3-4 del datasheet).
 *   - RAMPA: en modo LENTO (el de arranque) el pulso cambia como mucho 5 us
 *     cada 10 ms (500 us/s), mas despacio de lo que el servo puede seguir, asi
 *     que el movimiento es suave y la corriente no pega tirones. El modo
 *     RAPIDO (`f`) quita la rampa: el servo va a su maxima velocidad. Sirve
 *     para ver el peor caso de la tension del buck, no para trabajar.
 *   - `espacio` suelta los dos servos (pulso a 0). OJO: quitar el pulso NO
 *     quita la alimentacion del servo. Si algo zumba o se calienta, lo que
 *     manda es QUITAR LA BATERIA.
 *
 *  TECLADO (en `pio device monitor`, cada tecla se envia al pulsarla)
 *  ---------------------------------------------------------------------------
 *     1 / 2 / 3   elegir servo: S1 / S2 / los dos
 *     p           enganchar el elegido al neutro (1500 us)
 *     s           soltar el elegido (sin pulsos)       espacio: soltar los dos
 *     + / -       +10 / -10 us     . / ,  +1 / -1 us     > / <  +100 / -100 us
 *     n           ir al neutro (1500 us)
 *     a / b       guardar la posicion actual como punto A / punto B
 *     A / B       ir al punto A / al punto B (mayusculas)
 *     v           vaiven A <-> B, 5 ciclos con 3 s de pausa en cada extremo
 *                 (cualquier tecla lo para)
 *     f           cambiar modo LENTO (rampa) / RAPIDO (sin rampa)
 *     m           MARCA: imprime el pulso exacto de los dos servos con un
 *                 numero; el alumno apunta junto a ese numero la raya leida
 *     h / ?       ayuda
 *
 *  Las teclas de los 3 primeros segundos tras el arranque se tiran, y una
 *  lectura de 10 ms con mas de 2 bytes tambien (es una rafaga de eco del PC,
 *  no una persona tecleando): ver el FILTRO DE TECLAS en control_task().
 *
 *  COMO LLEGA EL TECLADO (leido en el codigo de ESP-IDF 5.5)
 *  ---------------------------------------------------------------------------
 *  El sdkconfig tiene la UART0 como consola principal y el USB nativo
 *  (USB-Serial-JTAG) como SECUNDARIA, y la secundaria solo sirve para SALIDA
 *  (components/esp_vfs_console/vfs_console.c, lineas 28-29). Para leer
 *  teclas por el USB nativo el programa instala el driver del USB-Serial-JTAG
 *  y le dice a su VFS que escriba tambien a traves del driver
 *  (usb_serial_jtag_vfs_use_driver(), usb_serial_jtag_vfs.c lineas 727-736):
 *  asi la salida de los logs y la entrada de teclas pasan por el mismo driver
 *  y no se pisan. Si no hay nadie escuchando, la escritura descarta texto tras
 *  50 ms en vez de bloquear (lineas 691-707): el programa no se cuelga con el
 *  monitor cerrado. No se cambia el sdkconfig.
 *
 *  POR QUE CADA 10 ms
 *  ---------------------------------------------------------------------------
 *  CONFIG_FREERTOS_HZ=100 (1 tick = 10 ms) y NO se cambia aqui (la fase 7 se
 *  midio con ese valor; el cambio a 1000 es de la fase 9). La rampa se
 *  actualiza cada tick; el LEDC sigue emitiendo a 300 Hz por su cuenta.
 *
 *  El programa no toca los drivers de motor, ni los encoders, ni la IMU.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fase8";

/* ---- Senal del servo (datasheet DS3218MG, apartado 4, y plan §FASE 8) ---- */
#define SERVO_FREQ_HZ      300                      /* 4-6: 50-330 Hz -> 300 */
#define SERVO_RES          LEDC_TIMER_14_BIT
#define SERVO_CUENTAS      16384.0f                 /* 2^14 cuentas = un periodo */
#define SERVO_TIMER        LEDC_TIMER_2             /* NO el 0: es el de la ruta LEDC de esp_simplefoc */
#define SERVO_MODO         LEDC_LOW_SPEED_MODE      /* el S3 solo tiene modo de baja velocidad */
#define PERIODO_US         (1000000.0f / SERVO_FREQ_HZ)
#define NEUTRO_US          1500                     /* 4-3: neutro 1500 us */

/* ---- Parametros del ensayo (definidos por este programa, no son medidas) ---- */
#define LIM_MIN_US         1000                     /* ventana de software: ninguna tecla sale de aqui */
#define LIM_MAX_US         2000
#define RAMPA_US_TICK      5                        /* modo LENTO: 5 us cada 10 ms = 500 us/s */
#define TICKS_CONTROL      1                        /* 1 tick = 10 ms con CONFIG_FREERTOS_HZ=100 */
#define TICKS_POR_LINEA    100                      /* una linea por servo cada segundo */
#define VAIVEN_CICLOS      5
#define VAIVEN_PAUSA_TICKS 300                      /* 3 s quieto en cada extremo (para escuchar) */
#define TASK_STACK         6144
#define IGNORAR_TECLAS_MS  3000                     /* lo que llegue antes se tira (eco del arranque) */
#define MAX_TECLAS_TICK    2                        /* mas bytes en una lectura de 10 ms = rafaga, no teclas */

typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};

typedef struct {
    bool     activo;          /* recibe pulsos */
    int      objetivo_us;     /* a donde se le ha mandado ir */
    int      actual_us;       /* lo que esta saliendo ahora (avanza con la rampa) */
    uint32_t duty;            /* cuentas LEDC que estan saliendo (0 = sin pulso) */
    int      punto_a, punto_b;/* puntos guardados, 0 = sin guardar */
    uint32_t ticks_mov;       /* ticks que lleva moviendose el movimiento en curso */
    /* acumulados de la linea en curso */
    int      l_min_us, l_max_us;
    uint32_t err_ledc;        /* llamadas al LEDC que han devuelto error (desde el arranque) */
} servo_est_t;

static servo_est_t EST[2];
static int      g_sel = 0;            /* 0 = S1, 1 = S2, 2 = los dos */
static bool     g_rapido = false;
static uint32_t g_marcas = 0, g_teclas = 0;
static bool     g_teclado_ok = false;
static uint32_t g_descartados = 0;    /* bytes tirados por el filtro de teclas */

/* Vaiven A <-> B */
static bool     g_vaiven = false;
static bool     g_vaiven_hacia_b = false;
static uint32_t g_vaiven_ciclo = 0, g_vaiven_pausa = 0;

static const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:   return "UNKNOWN";
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "EFUSE";
    case ESP_RST_PWR_GLITCH:return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP:return "CPU_LOCKUP";
    default:                return "?";
    }
}

static const char *nombre_sel(void)
{
    return g_sel == 0 ? "S1" : (g_sel == 1 ? "S2" : "S1+S2");
}

static bool elegido(int i)
{
    return g_sel == 2 || g_sel == i;
}

/* Microsegundos -> cuentas LEDC. 2^14 cuentas son un periodo de 3333,3 us. */
static uint32_t us_a_duty(int us)
{
    return (uint32_t)lroundf((float)us * SERVO_CUENTAS / PERIODO_US);
}

/* Cuentas LEDC -> microsegundos que salen de verdad (lo que se cita). */
static float duty_a_us(uint32_t duty)
{
    return (float)duty * PERIODO_US / SERVO_CUENTAS;
}

/* Escribe en el LEDC lo que toca: el pulso actual si esta activo, 0 si no. */
static void aplicar(int i)
{
    servo_est_t *e = &EST[i];
    const uint32_t d = e->activo ? us_a_duty(e->actual_us) : 0;
    if (ledc_set_duty(SERVO_MODO, SERVO[i].canal, d) != ESP_OK ||
        ledc_update_duty(SERVO_MODO, SERVO[i].canal) != ESP_OK) {
        e->err_ledc++;
        ESP_LOGE(TAG, "%s: el LEDC ha devuelto error al cambiar el pulso (errores %" PRIu32 ")",
                 SERVO[i].nombre, e->err_ledc);
        return;
    }
    e->duty = d;
}

/* Fija un objetivo nuevo dentro de la ventana de software. */
static void ir_a(int i, int us, const char *motivo)
{
    servo_est_t *e = &EST[i];
    if (!e->activo) {
        ESP_LOGW(TAG, "%s esta SUELTO (sin pulsos): pulsa p para engancharlo primero", SERVO[i].nombre);
        return;
    }
    int r = us;
    if (r < LIM_MIN_US) r = LIM_MIN_US;
    if (r > LIM_MAX_US) r = LIM_MAX_US;
    e->objetivo_us = r;
    if (r != us) {
        ESP_LOGW(TAG, "%s: LIMITE DE SOFTWARE, se queda en %d us (ventana %d-%d us, parametro del programa)",
                 SERVO[i].nombre, r, LIM_MIN_US, LIM_MAX_US);
    }
    ESP_LOGI(TAG, "%s: objetivo %d us (%s)%s", SERVO[i].nombre, r, motivo,
             g_rapido ? " | RAPIDO, sin rampa" : "");
}

static void mover_elegidos(int delta)
{
    char m[16];
    snprintf(m, sizeof(m), "%+d us", delta);
    for (int i = 0; i < 2; i++) if (elegido(i)) ir_a(i, EST[i].objetivo_us + delta, m);
}

static void enganchar(int i)
{
    servo_est_t *e = &EST[i];
    if (e->activo) {
        ESP_LOGI(TAG, "%s ya estaba enganchado (%d us)", SERVO[i].nombre, e->actual_us);
        return;
    }
    e->activo = true;
    e->objetivo_us = e->actual_us = NEUTRO_US;   /* sin rampa: no se sabe donde estaba el brazo */
    e->ticks_mov = 0;
    aplicar(i);
    ESP_LOGW(TAG, "%s ENGANCHADO al neutro %d us (pulso %.1f us, duty %" PRIu32 "): va a su velocidad "
                  "desde donde estuviera", SERVO[i].nombre, NEUTRO_US, duty_a_us(e->duty), e->duty);
}

static void soltar(int i)
{
    servo_est_t *e = &EST[i];
    e->activo = false;
    aplicar(i);
    ESP_LOGW(TAG, "%s SUELTO: sin pulsos (la alimentacion del servo sigue puesta)", SERVO[i].nombre);
}

static void parar_vaiven(const char *por)
{
    if (!g_vaiven) return;
    g_vaiven = false;
    ESP_LOGW(TAG, "VAIVEN PARADO (%s) en el ciclo %" PRIu32 " de %d", por, g_vaiven_ciclo, VAIVEN_CICLOS);
    /* Cada servo se queda donde le pille la rampa: se fija el objetivo ahi. */
    for (int i = 0; i < 2; i++) EST[i].objetivo_us = EST[i].actual_us;
}

static void marca(uint32_t n)
{
    g_marcas++;
    char t[2][96];
    for (int i = 0; i < 2; i++) {
        const servo_est_t *e = &EST[i];
        if (!e->activo) {
            snprintf(t[i], sizeof(t[i]), "%s SUELTO", SERVO[i].nombre);
        } else {
            snprintf(t[i], sizeof(t[i]), "%s %d us (pulso %.1f us, duty %" PRIu32 ") %s", SERVO[i].nombre,
                     e->actual_us, duty_a_us(e->duty), e->duty,
                     e->actual_us == e->objetivo_us ? "QUIETO" : "SE ESTA MOVIENDO: esta marca no vale");
        }
    }
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | n %" PRIu32 " | %s | %s | elegido %s | -> apunta la raya del "
                  "transportador junto a MARCA %" PRIu32, g_marcas, n, t[0], t[1], nombre_sel(), g_marcas);
}

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: 1/2/3 elegir S1/S2/los dos | p enganchar al neutro (%d us) | s soltar el elegido | "
                  "ESPACIO soltar los dos", NEUTRO_US);
    ESP_LOGI(TAG, "TECLAS: +/- 10 us | ./, 1 us | >/< 100 us | n neutro | a/b guardar punto A/B | "
                  "A/B ir al punto | v vaiven A<->B | f lento/rapido | m MARCA | h ayuda");
}

static void empezar_vaiven(void)
{
    for (int i = 0; i < 2; i++) {
        if (!elegido(i)) continue;
        const servo_est_t *e = &EST[i];
        if (!e->activo || e->punto_a == 0 || e->punto_b == 0 || e->punto_a == e->punto_b) {
            ESP_LOGW(TAG, "VAIVEN no empieza: %s tiene que estar enganchado y con A y B guardados y distintos "
                          "(A %d, B %d)", SERVO[i].nombre, e->punto_a, e->punto_b);
            return;
        }
    }
    g_vaiven = true;
    g_vaiven_hacia_b = false;
    g_vaiven_ciclo = 0;
    g_vaiven_pausa = 0;
    for (int i = 0; i < 2; i++) if (elegido(i)) EST[i].objetivo_us = EST[i].punto_a;
    ESP_LOGW(TAG, "VAIVEN EMPIEZA: %s, %d ciclos A->B->A, %d s de pausa en cada extremo, modo %s",
             nombre_sel(), VAIVEN_CICLOS, VAIVEN_PAUSA_TICKS / 100, g_rapido ? "RAPIDO" : "LENTO");
}

static void tecla(char c, uint32_t n)
{
    g_teclas++;
    /* Durante el vaiven, cualquier tecla lo para (salvo la marca y la ayuda);
     * el espacio y la s ademas sueltan. */
    if (g_vaiven && c != 'm' && c != 'h' && c != '?') {
        parar_vaiven("tecla");
        if (c != ' ' && c != 's') return;
    }
    switch (c) {
    case '1': g_sel = 0; ESP_LOGI(TAG, "elegido S1 (GPIO%d)", SERVO[0].gpio); break;
    case '2': g_sel = 1; ESP_LOGI(TAG, "elegido S2 (GPIO%d)", SERVO[1].gpio); break;
    case '3': g_sel = 2; ESP_LOGI(TAG, "elegidos los dos"); break;
    case 'p': for (int i = 0; i < 2; i++) if (elegido(i)) enganchar(i); break;
    case 's': for (int i = 0; i < 2; i++) if (elegido(i)) soltar(i); break;
    case ' ': for (int i = 0; i < 2; i++) soltar(i); break;
    case '+': mover_elegidos(+10); break;
    case '-': mover_elegidos(-10); break;
    case '.': mover_elegidos(+1); break;
    case ',': mover_elegidos(-1); break;
    case '>': mover_elegidos(+100); break;
    case '<': mover_elegidos(-100); break;
    case 'n': for (int i = 0; i < 2; i++) if (elegido(i)) ir_a(i, NEUTRO_US, "neutro"); break;
    case 'a':
    case 'b':
        for (int i = 0; i < 2; i++) {
            if (!elegido(i)) continue;
            servo_est_t *e = &EST[i];
            if (!e->activo || e->actual_us != e->objetivo_us) {
                ESP_LOGW(TAG, "%s: no se guarda el punto %c (suelto o moviendose)", SERVO[i].nombre, c - 32);
                continue;
            }
            if (c == 'a') e->punto_a = e->actual_us; else e->punto_b = e->actual_us;
            ESP_LOGI(TAG, "%s: punto %c = %d us guardado", SERVO[i].nombre, c - 32, e->actual_us);
        }
        break;
    case 'A':
    case 'B':
        for (int i = 0; i < 2; i++) {
            if (!elegido(i)) continue;
            const int p = (c == 'A') ? EST[i].punto_a : EST[i].punto_b;
            if (p == 0) ESP_LOGW(TAG, "%s: el punto %c no esta guardado", SERVO[i].nombre, c);
            else        ir_a(i, p, c == 'A' ? "punto A" : "punto B");
        }
        break;
    case 'v': empezar_vaiven(); break;
    case 'f':
        g_rapido = !g_rapido;
        ESP_LOGW(TAG, "modo %s", g_rapido ? "RAPIDO: sin rampa, el servo va a su maxima velocidad"
                                          : "LENTO: rampa de 5 us cada 10 ms");
        break;
    case 'm': marca(n); break;
    case 'h':
    case '?': ayuda(); break;
    case '\r':
    case '\n': g_teclas--; break;           /* el Intro no cuenta */
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?', (unsigned)(uint8_t)c);
        break;
    }
}

/* Un paso de control (cada 10 ms): rampa de cada servo y vaiven. */
static void paso_control(void)
{
    bool todos_llegaron = true;
    for (int i = 0; i < 2; i++) {
        servo_est_t *e = &EST[i];
        if (!e->activo) continue;
        const int dif = e->objetivo_us - e->actual_us;
        if (dif != 0) {
            const int paso = g_rapido ? dif : (dif > RAMPA_US_TICK ? RAMPA_US_TICK
                                            : (dif < -RAMPA_US_TICK ? -RAMPA_US_TICK : dif));
            e->actual_us += paso;
            e->ticks_mov++;
            aplicar(i);
            if (e->actual_us == e->objetivo_us && e->ticks_mov > 1) {
                ESP_LOGI(TAG, "%s LLEGA a %d us (pulso %.1f us) en %" PRIu32 " ms", SERVO[i].nombre,
                         e->actual_us, duty_a_us(e->duty), e->ticks_mov * (uint32_t)portTICK_PERIOD_MS);
            }
        }
        if (e->actual_us == e->objetivo_us) e->ticks_mov = 0;
        if (e->actual_us < e->l_min_us) e->l_min_us = e->actual_us;
        if (e->actual_us > e->l_max_us) e->l_max_us = e->actual_us;
        if (elegido(i) && e->actual_us != e->objetivo_us) todos_llegaron = false;
    }

    if (!g_vaiven) return;
    /* En modo RAPIDO el pulso llega en un tick pero el brazo tarda mas: la
     * pausa de 3 s en cada extremo le da tiempo de sobra a llegar. */
    if (!todos_llegaron) return;
    if (++g_vaiven_pausa < VAIVEN_PAUSA_TICKS) return;
    g_vaiven_pausa = 0;
    if (g_vaiven_hacia_b) {
        g_vaiven_ciclo++;
        ESP_LOGI(TAG, "VAIVEN ciclo %" PRIu32 "/%d completo (A->B->A)", g_vaiven_ciclo, VAIVEN_CICLOS);
        if (g_vaiven_ciclo >= VAIVEN_CICLOS) {
            g_vaiven = false;
            ESP_LOGW(TAG, "VAIVEN TERMINADO: %d ciclos; los servos se quedan en A", VAIVEN_CICLOS);
            return;
        }
    }
    g_vaiven_hacia_b = !g_vaiven_hacia_b;
    for (int i = 0; i < 2; i++) {
        if (elegido(i)) EST[i].objetivo_us = g_vaiven_hacia_b ? EST[i].punto_b : EST[i].punto_a;
    }
}

static void reset_linea(void)
{
    for (int i = 0; i < 2; i++) {
        EST[i].l_min_us = 100000;
        EST[i].l_max_us = -1;
    }
}

static void informar(uint32_t n, esp_reset_reason_t motivo)
{
    for (int i = 0; i < 2; i++) {
        const servo_est_t *e = &EST[i];
        char rango[32], ab[32];
        if (e->activo && e->l_max_us >= 0) snprintf(rango, sizeof(rango), "%d..%d", e->l_min_us, e->l_max_us);
        else                                snprintf(rango, sizeof(rango), "--");
        snprintf(ab, sizeof(ab), "A %d B %d", e->punto_a, e->punto_b);
        ESP_LOGI(TAG, "n %" PRIu32 " | %s GPIO%d | %s | obj %4d us | pulso %6.1f us (duty %5" PRIu32 ") | "
                      "rango linea %s us | %s | %s | err LEDC %" PRIu32 "%s",
                 n, SERVO[i].nombre, SERVO[i].gpio, e->activo ? "ON " : "OFF", e->objetivo_us,
                 duty_a_us(e->duty), e->duty, rango,
                 !e->activo ? "SUELTO" : (e->actual_us == e->objetivo_us ? "QUIETO" : "MOVIENDO"),
                 ab, e->err_ledc, elegido(i) ? " | <- elegido" : "");
    }
    /* La frecuencia del LEDC y el estado del teclado van en CADA resumen y no
     * solo en el arranque: el bloque de arranque se pierde a menudo (fases 3-6
     * y el intento 1 de esta). */
    ESP_LOGI(TAG, "n %" PRIu32 " | resumen | t %.1f s | elegido %s | modo %s | vaiven %s | marcas %" PRIu32
                  " | teclas %" PRIu32 " descartados %" PRIu32 " | teclado %s | f_LEDC %" PRIu32 " Hz | heap min %" PRIu32
                  " | reset %d (%s)",
             n, esp_timer_get_time() / 1e6, nombre_sel(), g_rapido ? "RAPIDO" : "LENTO",
             g_vaiven ? (g_vaiven_hacia_b ? "->B" : "->A") : "NO", g_marcas, g_teclas, g_descartados,
             g_teclado_ok ? "OK" : "NO", ledc_get_freq(SERVO_MODO, SERVO_TIMER), esp_get_minimum_free_heap_size(),
             (int)motivo, nombre_reset(motivo));
}

static void control_task(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1, k = 0;
    reset_linea();

    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&ultimo, TICKS_CONTROL);

        if (g_teclado_ok) {
            /* FILTRO DE TECLAS (anadido tras el intento 1 del 05/10/2026, volcado
             * device-monitor-261005-164416.log): al abrir el puerto, el PC
             * devolvio al ESP32 un trozo de su propio texto de arranque (eco
             * del terminal antes de que el monitor lo pusiera en modo crudo), y
             * el programa lo tomo por 24 teclas: entre ellas una `p` que
             * engancho los dos servos y una `f` que paso a RAPIDO. Dos defensas:
             *  (1) lo que llegue en los primeros IGNORAR_TECLAS_MS se tira;
             *  (2) una persona no teclea mas de MAX_TECLAS_TICK teclas en 10 ms;
             *      un eco llega a rafagas (paquetes USB de hasta 64 bytes), asi
             *      que una lectura con mas bytes se tira entera y se avisa. */
            uint8_t buf[64];
            const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);   /* 0 = no espera */
            if (r > 0) {
                const bool arranque = esp_timer_get_time() < (int64_t)IGNORAR_TECLAS_MS * 1000;
                if (arranque || r > MAX_TECLAS_TICK) {
                    g_descartados += (uint32_t)r;
                    ESP_LOGW(TAG, "DESCARTADOS %d bytes %s: no son teclas (eco del PC); total descartados %" PRIu32,
                             r, arranque ? "en el arranque" : "de golpe en 10 ms", g_descartados);
                } else {
                    for (int j = 0; j < r; j++) tecla((char)buf[j], n);
                }
            }
        }
        paso_control();

        if ((++k % TICKS_POR_LINEA) == 0) {
            informar(n, motivo);
            reset_linea();
            n++;
        }
    }
}

static bool teclado_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {};
        cfg.tx_buffer_size = 1024;
        cfg.rx_buffer_size = 256;
        const esp_err_t r = usb_serial_jtag_driver_install(&cfg);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "no se ha podido instalar el driver del USB nativo (%s): SIN TECLADO, los servos "
                          "se quedan sin pulsos", esp_err_to_name(r));
            return false;
        }
    }
    usb_serial_jtag_vfs_use_driver();   /* logs y teclas por el mismo driver */
    return true;
}

static bool servos_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = SERVO_MODO;
    t.duty_resolution = SERVO_RES;
    t.timer_num       = SERVO_TIMER;
    t.freq_hz         = SERVO_FREQ_HZ;
    t.clk_cfg         = LEDC_USE_APB_CLK;
    esp_err_t r = ledc_timer_config(&t);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config ha fallado (%s): 300 Hz con 14 bits no caben en el temporizador",
                 esp_err_to_name(r));
        return false;
    }
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num   = SERVO[i].gpio;
        c.speed_mode = SERVO_MODO;
        c.channel    = SERVO[i].canal;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.timer_sel  = SERVO_TIMER;
        c.duty       = 0;                 /* arranca SIN pulsos */
        c.hpoint     = 0;
        r = ledc_channel_config(&c);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config de %s ha fallado (%s)", SERVO[i].nombre, esp_err_to_name(r));
            return false;
        }
        EST[i].activo = false;
        EST[i].objetivo_us = EST[i].actual_us = NEUTRO_US;
        EST[i].duty = 0;
    }
    return true;
}

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 8: servos de cadera (2x DS3218MG) sin carga, LEDC a %d Hz ===", SERVO_FREQ_HZ);
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));

    if (!servos_init()) {
        ESP_LOGE(TAG, "LEDC sin configurar: el programa no da pulsos. Traer este volcado.");
        return;
    }
    ESP_LOGI(TAG, "LEDC: temporizador %d, %d bits, frecuencia que da el driver %" PRIu32 " Hz (pedidos %d), "
                  "periodo %.1f us, %.3f us por cuenta", (int)SERVO_TIMER, 14,
             ledc_get_freq(SERVO_MODO, SERVO_TIMER), SERVO_FREQ_HZ, PERIODO_US, PERIODO_US / SERVO_CUENTAS);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: GPIO%d, canal LEDC %d, SIN PULSOS hasta pulsar p (neutro %d us = duty %" PRIu32 ")",
                 SERVO[i].nombre, SERVO[i].gpio, (int)SERVO[i].canal, NEUTRO_US, us_a_duty(NEUTRO_US));
    }
    ESP_LOGI(TAG, "ventana de software %d-%d us | rampa LENTA %d us cada %u ms | vaiven %d ciclos, pausa %d s",
             LIM_MIN_US, LIM_MAX_US, RAMPA_US_TICK, (unsigned)(TICKS_CONTROL * portTICK_PERIOD_MS),
             VAIVEN_CICLOS, VAIVEN_PAUSA_TICKS / 100);

    g_teclado_ok = teclado_init();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");
    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: si un servo zumba parado o se calienta, QUITA LA BATERIA (soltar el pulso no "
                  "quita la alimentacion)");

    if (xTaskCreate(control_task, "servos", TASK_STACK, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea de control");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; el control sale de la tarea 'servos'");
}

/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 10 - LAZO CERRADO con el encoder (AS5600 + initFOC)
 *  SimpleFOC Mini + GM3506, control de POSICION, un motor cada vez
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 9 (driver FOC en vacio, lazo
 *  abierto), que sigue recuperable con `git show ea0d845:src/main.cpp` (el de
 *  `e4385cf` es el mismo). Los de las fases anteriores: fase 8 `73b74b4`,
 *  fase 7 `40b0763` (a 3 MHz: `1afcb20`), fase 6 `2c40776`, fase 5 `feb9113` /
 *  `88a1623`, fase 4 `bd0dfb3`, fase 3 `7e9f231`. Las cifras de esas fases las
 *  produjeron ESOS programas.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  1) CALIBRA el motor elegido con initFOC(): la libreria mueve el motor ella
 *     sola (un barrido de una vuelta ELECTRICA adelante y otra atras, 1/11 de
 *     vuelta de eje = 33 grados) para averiguar DOS datos que el programa no
 *     puede saber de antemano:
 *       - el SENTIDO del sensor: si el angulo del AS5600 crece o decrece
 *         cuando el campo del motor avanza (CW = +1 o CCW = -1);
 *       - el ANGULO ELECTRICO CERO: que lectura del sensor corresponde al
 *         origen del angulo electrico del motor.
 *     Son el [DATO PENDIENTE] n. 6 del plan. Se imprimen en cada linea de
 *     resumen para anotarlos a mano: con ellos, en produccion, se llama a
 *     motor.initFOC(cero, sentido) y el motor arranca SIN moverse.
 *  2) Cierra el LAZO de POSICION: el motor sujeta el eje en el angulo en que
 *     estaba al pulsar 'g' y, con 'a', se va a +90 grados y lo mantiene. Si se
 *     aparta el eje con la mano, el lazo empuja de vuelta (criterio del plan).
 *
 *  POR QUE initFOC() FUNCIONA AHORA Y EN LA FASE 9 NO HABRIA FUNCIONADO
 *  ---------------------------------------------------------------------------
 *  El barrido de initFOC() son 2 x 501 pasos con `_delay(2)` entre paso y paso
 *  (arduino-foc, BLDCMotor.cpp:218-234), y el delay() del puerto es
 *  vTaskDelay(ms / portTICK_PERIOD_MS) (esp_hal_misc.cpp:40-43). Con el tick a
 *  100 Hz, 2 / 10 = 0 ticks: el barrido entero se hacia sin esperar y el rotor
 *  no tenia tiempo de seguir al campo. Con el tick a 1000 Hz (commit f2fc35f)
 *  cada paso espera 2 ms y el barrido dura ~2 s. El programa MIDE lo que dura
 *  initFOC() y lo imprime: las esperas suman 4124 ms (500 + 2 x 1002 + 200 +
 *  700 + 20 + 200 + 500, BLDCMotor.cpp:143-276), asi que una duracion de
 *  unos 4,1-4,4 s es la prueba de que el barrido espera de verdad.
 *
 *  QUE SENTIDO DEBERIA SALIR (inferencia de la fase 9, no medida)
 *  ---------------------------------------------------------------------------
 *  En la fase 9, con +5 rad/s ordenados en lazo abierto, los dos encoders
 *  midieron -5: el angulo del AS5600 DECRECE cuando el campo avanza. En el
 *  barrido de initFOC() el campo avanza primero (mid_angle) y retrocede
 *  despues (end_angle); si el sensor decrece al avanzar, mid_angle < end_angle
 *  y la libreria declara CCW (BLDCMotor.cpp:243-249). Asi que lo coherente con
 *  la fase 9 es CCW (-1) en los dos motores. Si sale CW, algo no cuadra: NO se
 *  cierra el lazo y se trae el volcado.
 *
 *  PINES (continuidad pin a pin del 06/10/2026)
 *  ---------------------------------------------------------------------------
 *      Driver   IN1  IN2  IN3  EN    Grupo MCPWM   Encoder (mismo motor)
 *      FOC1      7    6    5    4    0             ENC1 I2C_NUM_0 SCL 41 SDA 42
 *      FOC2     18   17   16   15    1             ENC2 I2C_NUM_1 SCL 39 SDA 40
 *  ENC1 es el del motor del driver 1 y ENC2 el del driver 2 (fase 9, 10/10).
 *
 *  TENSIONES: QUE SE COPIA DEL PLAN Y QUE NO (el listado del FASE 10 es
 *  anterior a lo medido en la fase 9)
 *  ---------------------------------------------------------------------------
 *  - driver.voltage_power_supply = 12,6 V, no 11,1 V: el driver divide por
 *    este numero para sacar el ciclo de trabajo (esp_hal_bldc_3pwm.cpp:102-104),
 *    asi que con 11,1 V declarados y la bateria a ~12,3 V la tension real sale
 *    un 11 % por ENCIMA de la ordenada. Con 12,6 V (3S llena) nunca la supera.
 *  - Limite de Uq = 2,8 V (1,0 A continuos con R_fase = 2,8 ohm), no 6 V:
 *    6 V serian ~2,1 A, un 43 % por encima del pico del motor (1,5 A = 4,2 V).
 *    Escalera 2,0 / 2,8 / 4,2 V; 'g' arranca en 2,8 V (el continuo); 4,2 V
 *    (pico) dura como mucho T_PICO_MS y vuelve solo a 2,8 V.
 *  - driver.voltage_limit = 8,4 V = 2 x 4,2: la modulacion senoidal centra las
 *    fases en driver.voltage_limit / 2 (BLDCMotor.cpp:556-561) y el driver
 *    recorta cada una a [0, driver.voltage_limit]; con los dos limites
 *    iguales al motor le llega la MITAD de lo ordenado (el error que se
 *    corrigio en la fase 9).
 *  - OJO, propio del lazo cerrado: en modo angulo y "voltage" sin resistencia
 *    de fase, la Uq que sale es directamente la salida del PID de velocidad
 *    (BLDCMotor.cpp:423-427) y lo que la limita es PID_velocity.limit, que
 *    motor.init() iguala a motor.voltage_limit UNA vez (BLDCMotor.cpp:86-90).
 *    Por eso cada cambio de escalon toca LOS DOS (fijar_uq_max()): cambiar
 *    solo motor.voltage_limit no limitaria nada.
 *  - Tension de alineacion (voltage_sensor_align) = 2,0 V: durante la
 *    calibracion el campo esta quieto y la corriente es la de rotor parado,
 *    ~2,0 / 2,8 = 0,71 A de pico de fase, por debajo de 1,0 A. El valor de
 *    defecto de la libreria es 3,0 V (defaults.h:44), que se pasaria.
 *
 *  GANANCIAS: PUNTO DE PARTIDA, NO DATO DEL MOTOR
 *  ---------------------------------------------------------------------------
 *  Del caso "position control" del test oficial del componente
 *  (components/esp_simplefoc/test_apps/main/test_esp_simplefoc.cpp:170-179),
 *  el mismo del que salen el P = 0,9 e I = 2,2 del plan: PID_velocity P 0,9,
 *  I 2,2; filtro de velocidad Tf 0,05 s; P_angle P 15,5, D 0,05. Cambios
 *  respecto al test, todos por seguridad o por lo medido: limite de Uq (11 V
 *  en el test, aqui la escalera), velocity_limit 10 rad/s (200 en el test;
 *  eleccion del procedimiento: el paso de 90 grados tarda ~0,2 s), y
 *  modulacion senoidal (el test usa SVPWM; la senoidal es la que se valido en
 *  la fase 9 con el limite del driver al doble). Si oscila: 'p' baja la P del
 *  PID de velocidad por escalones (0,9 -> 0,6 -> 0,4 -> 0,25 -> 0,15), y 'o'
 *  la sube. La P en uso va en cada linea.
 *
 *  SEGURIDAD (lo que hace el programa; lo que hace el alumno va en el plan)
 *  ---------------------------------------------------------------------------
 *   - REPOSO al arrancar: EN1 (GPIO4) y EN2 (GPIO15) no se tocan (las sujeta a
 *     0 V el pull-down de la placa). 'i' arma los drivers DESHABILITADOS.
 *   - 'c' avisa y espera 3 s antes de que initFOC() mueva el motor: MANOS FUERA.
 *   - CORTE AUTOMATICO en lazo cerrado (umbrales = eleccion del procedimiento,
 *     no datos del motor). Deshabilita el motor (EN a 0) y dice por que si:
 *       a) |error de posicion| > 180 grados (media vuelta): el lazo no
 *          sujeta; es lo primero que se ve si el sentido estuviera mal
 *          (realimentacion positiva = el motor se EMBALA);
 *       b) |velocidad| > 20 rad/s durante 100 ms seguidos: el lazo no pasa de
 *          10 rad/s por si mismo. Cota de lo que alcanzaria embalado, solo
 *          como orden de magnitud: KV 134-148 rpm/V (iPower_GM3506_datasheet.md
 *          §3.2) y ~4,8 V entre fases con Uq 2,8 V dan del orden de 70 rad/s;
 *       c) 5 lecturas I2C fallidas seguidas del encoder del lazo.
 *     El corte quita el PAR, NO la tension: si algo huele, suena raro o
 *     acelera, QUITAR LA BATERIA.
 *   - Lectura I2C fallida: la clase AS5600 del componente devuelve -1 como si
 *     fuera un angulo (as5600.cpp:61-64) y Sensor::update() lo tomaria por un
 *     salto de casi una vuelta (Sensor.cpp:7-13): en lazo cerrado eso es un
 *     golpe de par. AS5600Seguro (abajo) devuelve el ultimo angulo bueno y
 *     cuenta el fallo; el componente no se toca.
 *   - Un solo motor habilitado a la vez; ESPACIO deshabilita los dos.
 *   - El lazo NO imprime nunca (escribir por consola puede bloquear decenas de
 *     ms): ordenes por una cola, avisos por otra, imprime la tarea de informe
 *     en el otro nucleo. Excepcion: durante la calibracion la libreria escribe
 *     sus propios mensajes ("MOT: ..."), y para que no se mezclen la tarea de
 *     informe calla mientras dura (el lazo no esta corriendo en ese momento).
 *
 *  TECLADO (en `pio device monitor`)
 *  ---------------------------------------------------------------------------
 *     i        ARMAR: iniciar los dos drivers, deshabilitados
 *     1 / 2    elegir FOC1 / FOC2 (solo parado)
 *     c        CALIBRAR el elegido: initFOC() (el motor se mueve solo ~4 s)
 *     g        LAZO CERRADO: sujeta la posicion actual (Uq max 2,8 V)
 *     a        objetivo: alterna entre la posicion inicial y +90 grados
 *     + / -    escalon del limite de Uq (2,0 / 2,8 / 4,2 V)
 *     p / o    bajar / subir la P del PID de velocidad
 *     espacio  PARAR: deshabilitar los dos (EN a 0)
 *     m        MARCA numerada (se apunta junto a ella la lectura del multimetro)
 *     h / ?    ayuda
 *
 *  Lo que no toca: los servos (sin pulsos: el LEDC no se configura), la IMU
 *  (alimentada pero sin abrir) y el divisor de bateria.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_simplefoc.h"   /* BLDCMotor, BLDCDriver3PWM, AS5600, Print, SimpleFOCDebug */

/* Con menos de 1000 Hz, delay(2) = 0 ticks y el barrido de initFOC() no
 * espera (ver la cabecera). Mejor que no compile a que calibre mal. */
static_assert(configTICK_RATE_HZ >= 1000,
              "fase 10: CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig, commit f2fc35f)");

static const char *TAG = "fase10";

/* ---- Motor ---- */
#define PARES_POLOS        11          /* GM3506: 22 polos = 11 pares */
#define PERIODO_LAZO_MS    1           /* 1 tick = 1 ms con el tick a 1000 Hz */

/* ---- Tensiones (ver la cabecera: de donde sale cada una) ---- */
#define V_ALIM_DECLARADA   12.6f       /* bateria 3S llena: la real nunca supera la ordenada */
#define UQ_MAX_V           4.2f        /* 1,5 A de pico x 2,8 ohm */
#define V_LIMITE_DRIVER    (2.0f * UQ_MAX_V)   /* 8,4 V: senoidal sin recorte hasta 4,2 V */
#define V_ALINEACION       2.0f        /* initFOC: ~0,71 A de fase con el rotor parado */
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
#define N_ESCALONES        3
#define ESCALON_INICIAL    1           /* 'g' arranca en 2,8 V = 1,0 A continuos */
#define ESCALON_CONTINUO   1           /* a donde se vuelve tras el pico */
#define T_PICO_MS          10000       /* eleccion del procedimiento, no dato del motor */

/* ---- Ganancias: test oficial del componente (ver la cabecera) ---- */
static const float P_VEL_ESCALON[] = { 0.9f, 0.6f, 0.4f, 0.25f, 0.15f };
#define N_P_VEL            5
#define I_VEL              2.2f
#define TF_VEL_S           0.05f
#define P_ANG              15.5f
#define D_ANG              0.05f
#define VEL_LIMITE_RAD_S   10.0f       /* eleccion del procedimiento (el test usa 200) */

/* ---- Corte automatico (eleccion del procedimiento, no datos del motor) ---- */
#define CORTE_ERR_RAD      ((float)M_PI)   /* media vuelta */
#define CORTE_VEL_RAD_S    20.0f
#define CORTE_VEL_MS       100
#define CORTE_I2C_SEGUIDAS 5

/* ---- Procedimiento ---- */
#define ESPERA_CAL_MS      3000        /* aviso -> manos fuera -> initFOC() */
#define OBJ_GIRO_RAD       ((float)M_PI_2) /* +90 grados */

/* ---- Ritmos del ensayo (parametros de este programa, no medidas) ---- */
#define PERIODO_TECLADO_MS 10
#define PERIODO_INFORME_MS 1000
#define PASADAS_ENC_OTRO   10          /* el encoder que no esta en el lazo, cada 10 ms */
#define IGNORAR_TECLAS_MS  3000        /* lo que llegue antes se tira (eco del arranque) */
#define MAX_BYTES_LECTURA  2           /* mas bytes en una lectura de 10 ms = rafaga de eco */

#define RAD_A_GRADOS       (180.0f / (float)M_PI)

/* ---- Consola para los mensajes propios de la libreria ----
 * SimpleFOCDebug escribe en un objeto Print. El Serial del puerto es la UART0
 * (esp_hal_serial.cpp:38-51), que aqui no se mira: la consola es el USB nativo.
 * Esta clase manda cada caracter a stdout, que va al USB nativo. */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { return fwrite(b, 1, n, stdout); }
};
static ConsolaUSB consola;

/* ---- AS5600 que no confunde un fallo de I2C con un angulo ----
 * AS5600::getSensorAngle() devuelve -1 si la lectura I2C falla
 * (components/esp_simplefoc/port/angle_sensor/as5600.cpp:61-64), y
 * Sensor::update() trataria ese -1 como un angulo: un salto aparente de hasta
 * casi una vuelta, que en lazo cerrado es un golpe de par. Esta subclase
 * devuelve el ultimo angulo bueno y cuenta el fallo; el lazo corta el motor
 * si hay CORTE_I2C_SEGUIDAS fallos seguidos. Solo la llama la tarea del lazo,
 * asi que los contadores no necesitan cerrojo para escribirse (son palabras
 * de 32 bits: el informe los lee de una vez). */
class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda) : AS5600(p, scl, sda) {}
    float getSensorAngle() override
    {
        const float a = AS5600::getSensorAngle();
        if (a < 0.0f) {
            errores = errores + 1;     /* sin ++: C++20 lo desaconseja en volatile */
            seguidos = seguidos + 1;
            return ultimo;
        }
        seguidos = 0;
        ultimo = a;
        return a;
    }
    volatile uint32_t errores = 0;
    volatile uint32_t seguidos = 0;
private:
    float ultimo = 0.0f;
};

/* ---- Drivers, motores y encoders ---- */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },   /* IN1 7, IN2 6, IN3 5, EN 4 (continuidad 06/10/2026) */
    { "FOC2", 18, 17, 16, 15, 1 },   /* IN1 18, IN2 17, IN3 16, EN 15 */
};

static BLDCDriver3PWM driver1(7, 6, 5, 4);      /* (IN1, IN2, IN3, EN) */
static BLDCDriver3PWM driver2(18, 17, 16, 15);
static BLDCMotor      motor1(PARES_POLOS);       /* sin R de fase: Uq = salida del PID */
static BLDCMotor      motor2(PARES_POLOS);
/* OJO: el constructor del AS5600 es (puerto, SCL, SDA) */
static AS5600Seguro   enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42);
static AS5600Seguro   enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Seguro   *const ENC[2] = { &enc1, &enc2 };

/* ---- Estado del ensayo ----
 * Solo lo ESCRIBE la tarea del lazo; la de informe lo lee. Palabras de 32
 * bits: en el Xtensa su lectura y escritura son atomicas. */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_CALIBRANDO, EST_LAZO } estado_t;
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "CALIBRANDO", "LAZO" };

static volatile int g_estado = EST_REPOSO;
static volatile int g_sel = -1;              /* -1 ninguno, 0 FOC1, 1 FOC2 */
static volatile int g_escalon = ESCALON_INICIAL;
static volatile int g_p_idx = 0;             /* indice en P_VEL_ESCALON */
static volatile int g_obj_90 = 0;            /* 0: posicion inicial, 1: +90 grados */
static volatile int g_pico_queda_s = 0;
static volatile uint32_t g_cortes = 0;

/* Resultado de la ultima calibracion de cada motor (lo que se anota a mano) */
typedef struct {
    volatile int   hecha;       /* 0 nunca, 1 bien, -1 fallo */
    volatile int   sentido;     /* motor.sensor_direction: +1 CW, -1 CCW */
    volatile float cero;        /* motor.zero_electric_angle (rad electricos) */
    volatile int   ms;          /* lo que duro initFOC() */
    volatile int   veces;       /* calibraciones hechas desde el arranque */
} cal_t;
static cal_t CAL[2] = { { 0, 0, 0.0f, 0, 0 }, { 0, 0, 0.0f, 0, 0 } };

/* ---- Ordenes (teclado -> lazo) y avisos (lazo -> informe) ---- */
typedef enum {
    ORD_ARMAR, ORD_SEL1, ORD_SEL2, ORD_CALIBRAR, ORD_LAZO, ORD_PARAR, ORD_SUBIR, ORD_BAJAR,
    ORD_OBJ, ORD_P_BAJA, ORD_P_SUBE
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_SEL, AV_CAL_AVISO, AV_CAL_FIN, AV_LAZO, AV_PARA, AV_UQ,
    AV_OBJ, AV_P, AV_PICO_FIN, AV_CORTE, AV_RECHAZO
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_SIN_MOTOR, RZ_EN_MARCHA, RZ_YA_ARMADO, RZ_NO_LAZO, RZ_TECHO, RZ_SUELO,
    RZ_SIN_CAL, RZ_P_TECHO, RZ_P_SUELO
} rechazo_t;

typedef enum { CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C } corte_t;

typedef struct {
    uint8_t cod;      /* aviso_cod_t */
    int8_t  motor;    /* 0 / 1, -1 si no aplica */
    uint8_t motivo;   /* rechazo_t, corte_t, o mascara de fallos de init */
    float   valor;    /* velocidad o error en un corte */
} aviso_t;

static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

/* ---- Estadisticas (las escribe el lazo, las recoge el informe cada 1 s) ---- */
static portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lz_n = 0;            /* pasadas del lazo en la ventana */
static uint32_t lz_dt_max_us = 0;    /* mayor separacion entre dos pasadas */
static uint32_t lz_calc_max_us = 0;  /* mayor tiempo de loopFOC() + move() */

typedef struct {
    uint32_t n;
    float pos_suma, pos_min, pos_max;   /* posicion respecto a la inicial (grados) */
    float w_min, w_max;                 /* velocidad del eje filtrada (rad/s) */
    float uq_suma, uq_min, uq_max;      /* Uq que sale del PID (V) */
} lazo_vent_t;
static lazo_vent_t LV;

/* ---- Teclado ---- */
static bool     g_teclado_ok = false;
static uint32_t g_teclas = 0, g_descartados = 0, g_marcas = 0;

/* ------------------------------------------------------------------------- */

static const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:    return "UNKNOWN";
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT";
    case ESP_RST_SW:         return "SW";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
    case ESP_RST_USB:        return "USB";
    case ESP_RST_JTAG:       return "JTAG";
    case ESP_RST_EFUSE:      return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    default:                 return "?";
    }
}

static const char *nombre_sentido(int s)
{
    if (s == (int)Direction::CW)  return "CW (+1)";
    if (s == (int)Direction::CCW) return "CCW (-1)";
    return "?";
}

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor)
{
    aviso_t a;
    a.cod    = (uint8_t)cod;
    a.motor  = (int8_t)motor;
    a.motivo = motivo;
    a.valor  = valor;
    (void)xQueueSend(q_aviso, &a, 0);   /* sin esperar: el lazo no se bloquea nunca */
}

/* ===================== TAREA DEL LAZO (nucleo 0) ========================= */

static float g_pos_base = 0.0f;     /* posicion (rad de eje) al pulsar 'g' */
static int   g_vel_alta_ms = 0;     /* pasadas seguidas por encima de CORTE_VEL */

/* Limite de Uq en lazo cerrado: hay que tocar LOS DOS (ver la cabecera). */
static void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;
}

static void parar_todo(void)
{
    motor1.disable();   /* PWM a 0 y EN a 0 (BLDCMotor.cpp:103-111) */
    motor2.disable();
    g_pico_queda_s = 0;
}

static void calibrar(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();                 /* el otro, seguro que sin par */

    /* Olvidar la calibracion anterior: si sensor_direction y
     * zero_electric_angle estan puestos, alignSensor() se salta las dos
     * busquedas (BLDCMotor.cpp:214 y 259). Asi cada 'c' es una medida nueva. */
    mot->sensor_direction    = (int)NOT_SET;
    mot->zero_electric_angle = NOT_SET;
    mot->voltage_sensor_align = V_ALINEACION;
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_INICIAL]);

    g_estado = EST_CALIBRANDO;
    const int64_t t0 = esp_timer_get_time();
    /* init(): comprueba limites, fija PID_velocity.limit = voltage_limit y
     * P_angle.limit = velocity_limit, y habilita el driver (500 + 500 ms). */
    mot->init();
    const int64_t t1 = esp_timer_get_time();
    /* initFOC(): barrido de sentido + alineacion del cero. Mueve el motor. */
    const int ok = mot->initFOC();
    const int64_t t2 = esp_timer_get_time();
    (void)t0;

    mot->disable();                        /* sin par hasta que se pulse 'g' */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_INICIAL]);   /* init() no lo cambia, pero por si acaso */

    CAL[m].hecha   = ok ? 1 : -1;
    CAL[m].sentido = mot->sensor_direction;
    CAL[m].cero    = mot->zero_electric_angle;
    CAL[m].ms      = (int)((t2 - t1) / 1000);
    CAL[m].veces = CAL[m].veces + 1;
    g_estado = EST_ARMADO;
    avisar(AV_CAL_FIN, m, (uint8_t)(ok ? 1 : 0), 0.0f);
}

static void aplicar_orden(orden_t o, int64_t *t_pico_us)
{
    const int est = g_estado;
    const int sel = g_sel;

    switch (o) {
    case ORD_ARMAR: {
        if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_YA_ARMADO, 0); break; }
        uint8_t fallos = 0;
        for (int i = 0; i < 2; i++) {
            /* 1) latch de salida de EN a 0 ANTES de que el pin sea salida. */
            gpio_set_level((gpio_num_t)FOC[i].en, 0);
            DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
            DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
            /* 2) MCPWM en su grupo (20 kHz). */
            if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) {
                fallos |= (uint8_t)(1u << i);
            }
            /* 3) deshabilitado: PWM a 0 y EN a 0. */
            DRV[i]->disable();
            BLDCMotor *m = MOT[i];
            m->linkDriver(DRV[i]);
            m->linkSensor(ENC[i]);                 /* ENC1 -> motor 1, ENC2 -> motor 2 */
            m->controller        = MotionControlType::angle;
            m->torque_controller = TorqueControlType::voltage;   /* sin sensor de corriente */
            m->foc_modulation    = FOCModulationType::SinePWM;   /* la validada en la fase 9 */
            m->PID_velocity.P    = P_VEL_ESCALON[0];
            m->PID_velocity.I    = I_VEL;
            m->PID_velocity.D    = 0.0f;
            m->LPF_velocity.Tf   = TF_VEL_S;
            m->P_angle.P         = P_ANG;
            m->P_angle.D         = D_ANG;
            m->velocity_limit    = VEL_LIMITE_RAD_S;
            m->voltage_sensor_align = V_ALINEACION;
            fijar_uq_max(m, UQ_ESCALON[ESCALON_INICIAL]);
            m->useMonitoring(consola);   /* solo para los mensajes "MOT: ..." de initFOC() */
        }
        if (fallos == 0) {
            g_estado = EST_ARMADO;
            avisar(AV_ARMADO, -1, 0, 0);
        } else {
            avisar(AV_ARMADO_FALLO, -1, fallos, 0);
        }
        break;
    }
    case ORD_SEL1:
    case ORD_SEL2:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, sel, RZ_EN_MARCHA, 0); break; }
        g_sel = (o == ORD_SEL1) ? 0 : 1;
        avisar(AV_SEL, g_sel, 0, 0);
        break;

    case ORD_CALIBRAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (sel < 0)           { avisar(AV_RECHAZO, -1, RZ_SIN_MOTOR, 0); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, sel, RZ_EN_MARCHA, 0); break; }
        avisar(AV_CAL_AVISO, sel, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));   /* manos fuera */
        calibrar(sel);
        break;

    case ORD_LAZO: {
        if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (sel < 0)            { avisar(AV_RECHAZO, -1, RZ_SIN_MOTOR, 0); break; }
        if (est != EST_ARMADO)  { avisar(AV_RECHAZO, sel, RZ_EN_MARCHA, 0); break; }
        if (CAL[sel].hecha != 1) { avisar(AV_RECHAZO, sel, RZ_SIN_CAL, 0); break; }
        BLDCMotor *m = MOT[sel];
        MOT[1 - sel]->disable();
        /* Objetivo = donde esta el eje AHORA: al cerrar el lazo no hay salto.
         * shaftAngle() ya va corregido con el sentido calibrado. */
        ENC[sel]->update();
        g_pos_base = m->shaftAngle();
        m->target  = g_pos_base;
        g_obj_90   = 0;
        g_escalon  = ESCALON_INICIAL;
        fijar_uq_max(m, UQ_ESCALON[ESCALON_INICIAL]);
        m->PID_velocity.reset();               /* sin integral de un ensayo anterior */
        m->P_angle.reset();
        g_vel_alta_ms = 0;
        ENC[sel]->seguidos = 0;
        m->enable();                           /* EN arriba, PWM a 0 */
        g_estado = EST_LAZO;
        avisar(AV_LAZO, sel, 0, 0);
        break;
    }
    case ORD_PARAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        parar_todo();
        g_estado = EST_ARMADO;
        avisar(AV_PARA, sel, 0, 0);
        break;

    case ORD_SUBIR:
    case ORD_BAJAR: {
        if (est != EST_LAZO) { avisar(AV_RECHAZO, sel, RZ_NO_LAZO, 0); break; }
        const int e = g_escalon + (o == ORD_SUBIR ? 1 : -1);
        if (e >= N_ESCALONES) { avisar(AV_RECHAZO, sel, RZ_TECHO, 0); break; }
        if (e < 0)            { avisar(AV_RECHAZO, sel, RZ_SUELO, 0); break; }
        g_escalon = e;
        fijar_uq_max(MOT[sel], UQ_ESCALON[e]);
        if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
        else                      g_pico_queda_s = 0;
        avisar(AV_UQ, sel, 0, 0);
        break;
    }
    case ORD_OBJ:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, sel, RZ_NO_LAZO, 0); break; }
        g_obj_90 = !g_obj_90;
        MOT[sel]->target = g_pos_base + (g_obj_90 ? OBJ_GIRO_RAD : 0.0f);
        avisar(AV_OBJ, sel, 0, 0);
        break;

    case ORD_P_BAJA:
    case ORD_P_SUBE: {
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        const int k = g_p_idx + (o == ORD_P_BAJA ? 1 : -1);
        if (k >= N_P_VEL) { avisar(AV_RECHAZO, sel, RZ_P_SUELO, 0); break; }
        if (k < 0)        { avisar(AV_RECHAZO, sel, RZ_P_TECHO, 0); break; }
        g_p_idx = k;
        motor1.PID_velocity.P = P_VEL_ESCALON[k];
        motor2.PID_velocity.P = P_VEL_ESCALON[k];
        avisar(AV_P, sel, 0, 0);
        break;
    }
    }
}

/* Corte automatico: deshabilita, vuelve a ARMADO y lo dice. */
static void cortar(int m, corte_t motivo, float valor)
{
    parar_todo();
    g_estado = EST_ARMADO;
    g_cortes = g_cortes + 1;
    avisar(AV_CORTE, m, (uint8_t)motivo, valor);
}

static void tarea_lazo(void *arg)
{
    (void)arg;
    int64_t t_prev = esp_timer_get_time();
    int64_t t_pico_us = 0;
    uint32_t pasada = 0;

    for (;;) {
        orden_t o;
        while (xQueueReceive(q_orden, &o, 0) == pdTRUE) {
            aplicar_orden(o, &t_pico_us);
        }

        const int64_t t0 = esp_timer_get_time();
        pasada++;
        if (g_estado == EST_LAZO) {
            const int s = g_sel;
            BLDCMotor *m = MOT[s];
            /* El nucleo del ensayo, como el bucle del plan: loopFOC() lee el
             * sensor y aplica Uq en el angulo electrico; move() corre el lazo
             * de posicion (P_angle) y el de velocidad (PID_velocity). */
            m->loopFOC();
            m->move();               /* sin argumento: usa m->target */

            /* Corte automatico (ver la cabecera). */
            const float err = m->target - m->shaft_angle;
            if (fabsf(err) > CORTE_ERR_RAD) {
                cortar(s, CORTE_ERROR, err * RAD_A_GRADOS);
            } else if (ENC[s]->seguidos >= CORTE_I2C_SEGUIDAS) {
                cortar(s, CORTE_I2C, (float)ENC[s]->seguidos);
            } else {
                if (fabsf(m->shaft_velocity) > CORTE_VEL_RAD_S) g_vel_alta_ms++;
                else                                            g_vel_alta_ms = 0;
                if (g_vel_alta_ms >= CORTE_VEL_MS) cortar(s, CORTE_VELOCIDAD, m->shaft_velocity);
            }

            /* Pico: como mucho T_PICO_MS en 4,2 V; despues, a 2,8 V. */
            if (g_estado == EST_LAZO && g_escalon == N_ESCALONES - 1) {
                const int64_t queda_us = (int64_t)T_PICO_MS * 1000 - (t0 - t_pico_us);
                if (queda_us <= 0) {
                    g_escalon = ESCALON_CONTINUO;
                    fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
                    g_pico_queda_s = 0;
                    avisar(AV_PICO_FIN, s, 0, 0);
                } else {
                    g_pico_queda_s = (int)((queda_us + 999999) / 1000000);
                }
            }

            /* Estadisticas del segundo (las saca el informe). */
            if (g_estado == EST_LAZO) {
                const float pos = (m->shaft_angle - g_pos_base) * RAD_A_GRADOS;
                const float w = m->shaft_velocity;
                const float uq = m->voltage.q;
                portENTER_CRITICAL(&mux_lazo);
                if (LV.n == 0) {
                    LV.pos_suma = 0; LV.uq_suma = 0;
                    LV.pos_min = LV.pos_max = pos;
                    LV.w_min = LV.w_max = w;
                    LV.uq_min = LV.uq_max = uq;
                }
                LV.n++;
                LV.pos_suma += pos; LV.uq_suma += uq;
                if (pos < LV.pos_min) LV.pos_min = pos;
                if (pos > LV.pos_max) LV.pos_max = pos;
                if (w < LV.w_min) LV.w_min = w;
                if (w > LV.w_max) LV.w_max = w;
                if (uq < LV.uq_min) LV.uq_min = uq;
                if (uq > LV.uq_max) LV.uq_max = uq;
                portEXIT_CRITICAL(&mux_lazo);
            }

            /* El encoder del otro motor, cada 10 ms: tiene que quedarse quieto. */
            if (pasada % PASADAS_ENC_OTRO == 0) ENC[1 - s]->update();
        } else if (pasada % PASADAS_ENC_OTRO == 0) {
            /* Fuera del lazo, los dos encoders cada 10 ms (instrumento, y
             * carga del riel de 3V3 para el [DATO PENDIENTE] n. 9). */
            enc1.update();
            enc2.update();
        }
        const int64_t t1 = esp_timer_get_time();

        const uint32_t dt   = (uint32_t)(t0 - t_prev);
        const uint32_t calc = (uint32_t)(t1 - t0);
        t_prev = t0;
        portENTER_CRITICAL(&mux_lazo);
        lz_n++;
        if (dt > lz_dt_max_us)     lz_dt_max_us = dt;
        if (calc > lz_calc_max_us) lz_calc_max_us = calc;
        portEXIT_CRITICAL(&mux_lazo);

        vTaskDelay(pdMS_TO_TICKS(PERIODO_LAZO_MS));
    }
}

/* =================== TAREA DE INFORME Y TECLADO (nucleo 1) =============== */

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR | 1/2 elegir FOC1/FOC2 (parado) | c CALIBRAR (initFOC, el motor se mueve solo) | "
                  "g LAZO CERRADO (sujeta donde esta) | a objetivo 0 / +90 grados | +/- limite de Uq (2,0/2,8/4,2 V) | "
                  "p/o bajar/subir P de velocidad | ESPACIO parar | m MARCA | h ayuda");
}

static const char *texto_rechazo(uint8_t m)
{
    switch (m) {
    case RZ_NO_ARMADO: return "no esta armado: pulsa i primero";
    case RZ_SIN_MOTOR: return "no hay motor elegido: pulsa 1 o 2";
    case RZ_EN_MARCHA: return "hay un motor en marcha o calibrando: para primero con ESPACIO";
    case RZ_YA_ARMADO: return "ya estaba armado";
    case RZ_NO_LAZO:   return "el lazo no esta cerrado: pulsa g";
    case RZ_TECHO:     return "ya esta en el escalon mas alto (4,2 V, limite de pico)";
    case RZ_SUELO:     return "ya esta en el escalon mas bajo (2,0 V)";
    case RZ_SIN_CAL:   return "ese motor no esta calibrado (o fallo su calibracion): pulsa c";
    case RZ_P_TECHO:   return "la P ya esta en el valor del test oficial (0,9), el mas alto";
    case RZ_P_SUELO:   return "la P ya esta en el escalon mas bajo (0,15)";
    default:           return "?";
    }
}

static const char *texto_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:     return "error de posicion de mas de media vuelta (el lazo no sujeta: sentido o cero mal?)";
    case CORTE_VELOCIDAD: return "velocidad por encima de 20 rad/s durante 100 ms (EMBALADO)";
    case CORTE_I2C:       return "lecturas I2C fallidas seguidas en el encoder del lazo";
    default:              return "?";
    }
}

static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(q_aviso, &a, 0) == pdTRUE) {
        const int mi = (a.motor >= 0 && a.motor < 2) ? a.motor : -1;
        const char *mot = (mi >= 0) ? FOC[mi].nombre : "-";
        switch (a.cod) {
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 en MCPWM grupo 0 con ENC1, FOC2 en grupo 1 con ENC2, los dos DESHABILITADOS "
                          "(EN a 0). V_alim declarada %.1f V, limite del driver %.1f V. Elige motor con 1 o 2",
                     (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER);
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO: init() del driver ha devuelto error en %s%s. Trae este volcado",
                     (a.motivo & 1) ? "FOC1 " : "", (a.motivo & 2) ? "FOC2" : "");
            break;
        case AV_SEL:
            ESP_LOGI(TAG, "elegido %s (IN %d/%d/%d, EN GPIO%d, encoder ENC%d). El multimetro en serie va en la "
                          "alimentacion de ESTE driver", mot, FOC[mi].in1, FOC[mi].in2, FOC[mi].in3, FOC[mi].en, mi + 1);
            break;
        case AV_CAL_AVISO:
            ESP_LOGW(TAG, "CALIBRANDO %s EN %d s: initFOC() va a MOVER EL MOTOR SOLO (~1/11 de vuelta adelante y "
                          "atras) durante ~5 s. MANOS FUERA y nada en el radio de giro. Uq de alineacion %.1f V",
                     mot, ESPERA_CAL_MS / 1000, (double)V_ALINEACION);
            break;
        case AV_CAL_FIN:
            if (a.motivo) {
                ESP_LOGW(TAG, "CALIBRACION %s TERMINADA BIEN (n. %d): sentido del sensor = %s | angulo electrico "
                              "cero = %.4f rad | initFOC() duro %d ms | -> ANOTA LOS DOS VALORES. "
                              "Esperado por la fase 9: CCW (-1). Motor deshabilitado: g para cerrar el lazo",
                         mot, CAL[mi].veces, nombre_sentido(CAL[mi].sentido), (double)CAL[mi].cero, CAL[mi].ms);
            } else {
                ESP_LOGE(TAG, "CALIBRACION %s FALLIDA (n. %d): initFOC() devolvio 0 (sentido %d, cero %.4f, %d ms). "
                              "Mira los mensajes MOT: de arriba. NO se puede cerrar el lazo con este motor",
                         mot, CAL[mi].veces, CAL[mi].sentido, (double)CAL[mi].cero, CAL[mi].ms);
            }
            break;
        case AV_LAZO:
            ESP_LOGW(TAG, "LAZO CERRADO %s: sujeta la posicion actual (objetivo 0 grados), Uq max %.1f V, P vel %.2f. "
                          "Pulsa a para ir a +90 grados. Si acelera solo o suena raro: ESPACIO y BATERIA FUERA",
                     mot, (double)UQ_ESCALON[ESCALON_INICIAL], (double)P_VEL_ESCALON[g_p_idx]);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos a 0, motores sin par (giran a mano). La bateria SIGUE en el driver. "
                          "Las calibraciones se conservan");
            break;
        case AV_UQ:
            if (g_escalon == N_ESCALONES - 1) {
                ESP_LOGW(TAG, "%s: Uq max -> %.1f V = LIMITE DE PICO: vuelve solo a %.1f V en %d s", mot,
                         (double)UQ_ESCALON[g_escalon], (double)UQ_ESCALON[ESCALON_CONTINUO], T_PICO_MS / 1000);
            } else {
                ESP_LOGW(TAG, "%s: Uq max -> %.1f V", mot, (double)UQ_ESCALON[g_escalon]);
            }
            break;
        case AV_OBJ:
            ESP_LOGW(TAG, "%s: objetivo -> %s", mot, g_obj_90 ? "+90 grados" : "0 grados (posicion inicial)");
            break;
        case AV_P:
            ESP_LOGW(TAG, "P del PID de velocidad -> %.2f (I %.1f sin cambio)", (double)P_VEL_ESCALON[g_p_idx],
                     (double)I_VEL);
            break;
        case AV_PICO_FIN:
            ESP_LOGW(TAG, "%s: FIN DEL PICO (%d s): Uq max vuelve a %.1f V", mot, T_PICO_MS / 1000,
                     (double)UQ_ESCALON[ESCALON_CONTINUO]);
            break;
        case AV_CORTE:
            ESP_LOGE(TAG, "CORTE AUTOMATICO %s: %s (valor %.2f). Motor deshabilitado (EN a 0). Si el motor se "
                          "embalo: BATERIA FUERA y trae el volcado", mot, texto_corte(a.motivo), (double)a.valor);
            break;
        case AV_RECHAZO:
            ESP_LOGW(TAG, "orden rechazada: %s", texto_rechazo(a.motivo));
            break;
        default:
            break;
        }
    }
}

static char en_mandada(int i)
{
    if (g_estado == EST_REPOSO) return '-';
    if ((g_estado == EST_LAZO || g_estado == EST_CALIBRANDO) && g_sel == i) return '1';
    return '0';
}

static void texto_cal(char *buf, size_t n, int i)
{
    if (CAL[i].hecha == 0) {
        snprintf(buf, n, "cal%d -", i + 1);
    } else {
        snprintf(buf, n, "cal%d %s n%d %s cero %.4f rad %d ms", i + 1, CAL[i].hecha > 0 ? "OK" : "FALLO",
                 CAL[i].veces, nombre_sentido(CAL[i].sentido), (double)CAL[i].cero, CAL[i].ms);
    }
}

static void texto_uq(char *buf, size_t n)
{
    if (g_estado != EST_LAZO) {
        snprintf(buf, n, "Uq max - (sin lazo)");
    } else if (g_pico_queda_s > 0) {
        snprintf(buf, n, "Uq max %.1f V (PICO quedan %d s)", (double)UQ_ESCALON[g_escalon], g_pico_queda_s);
    } else {
        snprintf(buf, n, "Uq max %.1f V", (double)UQ_ESCALON[g_escalon]);
    }
}

static void marca(uint32_t n)
{
    g_marcas++;
    char uq[48];
    texto_uq(uq, sizeof(uq));
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | n %" PRIu32 " | %s | motor %s | %s | objetivo %s | EN1 %c EN2 %c | "
                  "-> apunta junto a MARCA %" PRIu32 " la lectura del multimetro (con su unidad)",
             g_marcas, n, NOMBRE_ESTADO[g_estado], g_sel >= 0 ? FOC[g_sel].nombre : "-", uq,
             g_estado == EST_LAZO ? (g_obj_90 ? "+90" : "0") : "-", en_mandada(0), en_mandada(1), g_marcas);
}

static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo)
{
    uint32_t ln, ldt, lcalc;
    lazo_vent_t v;
    portENTER_CRITICAL(&mux_lazo);
    ln = lz_n; ldt = lz_dt_max_us; lcalc = lz_calc_max_us;
    lz_n = 0; lz_dt_max_us = 0; lz_calc_max_us = 0;
    v = LV;
    LV.n = 0;
    portEXIT_CRITICAL(&mux_lazo);

    char uq[48], lazo[160], c1[72], c2[72];
    texto_uq(uq, sizeof(uq));
    texto_cal(c1, sizeof(c1), 0);
    texto_cal(c2, sizeof(c2), 1);
    if (g_estado == EST_LAZO && v.n > 0) {
        snprintf(lazo, sizeof(lazo), "obj %s | pos %+7.2f [%+7.2f %+7.2f] grados | w [%+6.2f %+6.2f] rad/s | "
                                     "Uq %+5.2f [%+5.2f %+5.2f] V",
                 g_obj_90 ? "+90" : "  0", (double)(v.pos_suma / (float)v.n), (double)v.pos_min,
                 (double)v.pos_max, (double)v.w_min, (double)v.w_max, (double)(v.uq_suma / (float)v.n),
                 (double)v.uq_min, (double)v.uq_max);
    } else {
        snprintf(lazo, sizeof(lazo), "obj - | pos - | w - | Uq -");
    }
    const float hz = (ventana_us > 0) ? (float)ln * 1e6f / (float)ventana_us : 0.0f;

    /* Cada linea lleva TODO lo que hace falta para citarla sola (estado,
     * calibraciones, tick y motivo del reset): el bloque de arranque se
     * pierde a menudo (fases 3-9). Los angulos ENCk son los del sensor en
     * bruto (sin el sentido calibrado), desenrollados, en grados. */
    ESP_LOGI(TAG, "n %" PRIu32 " | t %.1f s | %s | motor %s | %s | P %.2f I %.1f | %s | EN1 %c EN2 %c | "
                  "ENC1 %+9.2f gr err %" PRIu32 " | ENC2 %+9.2f gr err %" PRIu32 " | %s | %s | cortes %" PRIu32
                  " | lazo %.0f Hz dt max %" PRIu32 " us calc max %" PRIu32 " us | marcas %" PRIu32
                  " teclas %" PRIu32 " desc %" PRIu32 " | tick %d Hz | reset %d (%s)",
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[g_estado],
             g_sel >= 0 ? FOC[g_sel].nombre : "-", uq, (double)P_VEL_ESCALON[g_p_idx], (double)I_VEL, lazo,
             en_mandada(0), en_mandada(1), (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores, c1, c2, g_cortes, (double)hz, ldt, lcalc,
             g_marcas, g_teclas, g_descartados, (int)configTICK_RATE_HZ, (int)motivo, nombre_reset(motivo));
}

static void enviar(orden_t o)
{
    if (xQueueSend(q_orden, &o, 0) != pdTRUE) {
        ESP_LOGW(TAG, "cola de ordenes llena: tecla perdida, repitela");
    }
}

static void tecla(char c, uint32_t n)
{
    g_teclas++;
    switch (c) {
    case 'i': enviar(ORD_ARMAR); break;
    case '1': enviar(ORD_SEL1); break;
    case '2': enviar(ORD_SEL2); break;
    case 'c': enviar(ORD_CALIBRAR); break;
    case 'g': enviar(ORD_LAZO); break;
    case 'a': enviar(ORD_OBJ); break;
    case ' ': enviar(ORD_PARAR); break;
    case '+': enviar(ORD_SUBIR); break;
    case '-': enviar(ORD_BAJAR); break;
    case 'p': enviar(ORD_P_BAJA); break;
    case 'o': enviar(ORD_P_SUBE); break;
    case 'm': marca(n); break;
    case 'h':
    case '?': ayuda(); break;
    case '\r':
    case '\n': g_teclas--; break;     /* el Intro no cuenta */
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?',
                 (unsigned)(uint8_t)c);
        break;
    }
}

static void leer_teclado(uint32_t n)
{
    if (!g_teclado_ok) return;
    /* FILTRO DE TECLAS (el de la fase 8, commit 73b74b4): el PC devuelve un
     * trozo del texto de arranque como si fueran teclas al abrir el puerto.
     *  (1) lo que llegue en los primeros IGNORAR_TECLAS_MS se tira;
     *  (2) una persona no teclea mas de MAX_BYTES_LECTURA teclas en 10 ms. */
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);   /* 0 = no espera */
    if (r <= 0) return;
    const bool arranque = esp_timer_get_time() < (int64_t)IGNORAR_TECLAS_MS * 1000;
    if (arranque || r > MAX_BYTES_LECTURA) {
        g_descartados += (uint32_t)r;
        ESP_LOGW(TAG, "DESCARTADOS %d bytes %s: no son teclas (eco del PC); total descartados %" PRIu32,
                 r, arranque ? "en el arranque" : "de golpe en 10 ms", g_descartados);
        return;
    }
    for (int j = 0; j < r; j++) tecla((char)buf[j], n);
}

static void tarea_informe(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1;
    int64_t t_inf = esp_timer_get_time();

    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_TECLADO_MS));
        leer_teclado(n);
        /* Mientras calibra, la libreria escribe sus "MOT: ..." caracter a
         * caracter: el informe calla para no mezclar lineas. */
        if (g_estado == EST_CALIBRANDO) continue;
        imprimir_avisos();
        const int64_t ahora = esp_timer_get_time();
        if (ahora - t_inf >= (int64_t)PERIODO_INFORME_MS * 1000) {
            informar(n, ahora - t_inf, motivo);
            t_inf = ahora;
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
            ESP_LOGE(TAG, "no se ha podido instalar el driver del USB nativo (%s): SIN TECLADO, los motores "
                          "no se pueden armar", esp_err_to_name(r));
            return false;
        }
    }
    usb_serial_jtag_vfs_use_driver();   /* logs y teclas por el mismo driver (fase 8) */
    return true;
}

/* ================================ main ==================================== */

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 10: lazo cerrado con el encoder (AS5600 + initFOC), control de posicion, un motor cada vez ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "tick FreeRTOS %d Hz: delay(2) de initFOC = %u tick(s) (con 100 Hz serian 0)",
             (int)configTICK_RATE_HZ, (unsigned)(2 / portTICK_PERIOD_MS));
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: IN1/IN2/IN3 = GPIO %d/%d/%d, EN = GPIO%d, MCPWM grupo %d, encoder ENC%d", FOC[i].nombre,
                 FOC[i].in1, FOC[i].in2, FOC[i].in3, FOC[i].en, FOC[i].grupo_mcpwm, i + 1);
    }
    ESP_LOGI(TAG, "motor: %d pares de polos | Uq max %.1f / %.1f / %.1f V (arranca en %.1f, pico %d s) | "
                  "alineacion %.1f V | V_alim declarada %.1f V | limite del driver %.1f V",
             PARES_POLOS, (double)UQ_ESCALON[0], (double)UQ_ESCALON[1], (double)UQ_ESCALON[2],
             (double)UQ_ESCALON[ESCALON_INICIAL], T_PICO_MS / 1000, (double)V_ALINEACION,
             (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER);
    ESP_LOGI(TAG, "ganancias (test oficial): PID vel P %.2f I %.1f, Tf %.2f s | P_angle P %.1f D %.2f | "
                  "velocity_limit %.0f rad/s | corte: error > %.0f grados, |w| > %.0f rad/s %d ms, %d fallos I2C seguidos",
             (double)P_VEL_ESCALON[0], (double)I_VEL, (double)TF_VEL_S, (double)P_ANG, (double)D_ANG,
             (double)VEL_LIMITE_RAD_S, (double)(CORTE_ERR_RAD * RAD_A_GRADOS), (double)CORTE_VEL_RAD_S,
             CORTE_VEL_MS, CORTE_I2C_SEGUIDAS);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano");

    q_orden = xQueueCreate(8, sizeof(orden_t));
    q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (q_orden == NULL || q_aviso == NULL) {
        ESP_LOGE(TAG, "no se han podido crear las colas: el programa se queda en REPOSO");
        return;
    }

    ESP_LOGI(TAG, "encoders: ENC1 I2C_NUM_0 SCL 41 SDA 42 | ENC2 I2C_NUM_1 SCL 39 SDA 40");
    enc1.init();
    enc2.init();

    g_teclado_ok = teclado_init();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");
    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si el motor acelera solo, huele, quema al tacto "
                  "o suena raro: QUITA LA BATERIA");

    /* Lazo en el nucleo 0 con prioridad alta (pila holgada: la calibracion
     * imprime con stringstream dentro de esta tarea); informe en el 1. */
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 8192, NULL, 5, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_informe, "informe", 6144, NULL, 2, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; una linea de resumen por segundo desde la tarea 'informe'");
}

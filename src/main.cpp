/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 9 - driver FOC EN VACIO (SimpleFOC Mini + GM3506)
 *  Lazo abierto (velocity_openloop), un motor cada vez, sin carga mecanica
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE A LA REPETICION A 3 MHz DEL ENSAYO DE LA FASE 7
 *  (`git show 1afcb20:src/main.cpp`), que a su vez sustituyo al de la fase 8
 *  (`git show 73b74b4:src/main.cpp`). Los de las fases anteriores: fase 7
 *  `40b0763`, fase 6 `2c40776`, fase 5 `feb9113` / `88a1623`, fase 4 `bd0dfb3`,
 *  fase 3 `7e9f231`. Las cifras de esas fases las produjeron ESOS programas.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Mueve UN motor GM3506 cada vez, en lazo abierto, con el codigo del plan
 *  (motor.move(5 rad/s) + motor.loopFOC() + vTaskDelay de 1 ms), y deja que el
 *  alumno decida desde el teclado cuando se habilita el driver, que motor gira,
 *  en que sentido y con que tension. Cada segundo imprime una linea de resumen
 *  con todo lo que hace falta para citar el ensayo: estado, motor, tension,
 *  sentido, lo que se manda a las dos lineas EN, a que ritmo va el lazo y la
 *  velocidad que leen los dos encoders.
 *
 *  Arranca en REPOSO: no toca ni un pin de los drivers. Asi la primera medida
 *  de la fase (las EN a 0 V en reposo) mide lo que hace la PLACA al encender
 *  (la resistencia de 10 k a GND de cada EN), no lo que hace el programa.
 *
 *  PINES (CORREGIDOS el 06/10/2026 por la continuidad del paso A3 de la fase 9,
 *  medida por el alumno pin a pin del ESP32 al pin del Mini con ese nombre)
 *  ---------------------------------------------------------------------------
 *      Driver   IN1  IN2  IN3  EN    Grupo MCPWM
 *      FOC1      7    6    5    4    0
 *      FOC2     18   17   16   15    1     (la EN del driver 2 es la 15, no la 18)
 *  Hasta el commit 6c299d1 este programa (y el plan) decian IN1/IN2/IN3 =
 *  5/6/7 y 16/17/18: en la placa IN1 e IN3 estan intercambiados. Efecto de
 *  haberlo dejado asi: el campo giraria al reves (intercambiar dos fases
 *  invierte el sentido), sin dano; pero el sentido medido no coincidiria con
 *  el ordenado y la fase 10 calibraria con el orden equivocado.
 *      ENC1  I2C_NUM_0  SCL 41  SDA 42      ENC2  I2C_NUM_1  SCL 39  SDA 40
 *  Cada driver se ata a un grupo MCPWM concreto con init(grupo) en vez de
 *  dejar que la clase elija: si un grupo no estuviera libre, init() devuelve 0
 *  y el programa lo dice, en vez de caer en silencio a la ruta LEDC
 *  (esp_hal_bldc_3pwm.cpp, lineas 388-415).
 *
 *  QUE ES "LAZO ABIERTO" Y QUE ES Uq
 *  ---------------------------------------------------------------------------
 *  Sin encoder en el lazo, el programa no sabe donde esta el rotor: impone un
 *  campo magnetico que gira a 5 rad/s y el rotor (sin carga) lo sigue. En cada
 *  paso, velocityOpenloop() (arduino-foc, BLDCMotor.cpp:668-695) avanza el
 *  angulo ordenado w*Ts y aplica una tension de amplitud Uq en ese angulo.
 *  Como aqui NO se le da la resistencia de fase al BLDCMotor, Uq es
 *  exactamente motor.voltage_limit (BLDCMotor.cpp:682: `float Uq =
 *  voltage_limit;`). Uq es la AMPLITUD de la tension de cada fase, y a 5 rad/s
 *  la corriente de fase es casi Uq / R_fase (la fuerza contraelectromotriz y la
 *  inductancia apenas cuentan a esa velocidad).
 *
 *  LA ESCALERA DE TENSION: 2,0 -> 2,8 -> 4,2 V (y por que no 6 V)
 *  ---------------------------------------------------------------------------
 *  El texto del plan dice "2 -> 4 -> 6 V", pero es anterior a la medida de la
 *  resistencia de fase del 23/09/2026: 5,6 ohm entre fases -> 2,8 ohm por fase
 *  (plan, [DATO PENDIENTE] n. 5). Con ella, los limites del motor que ya usa el
 *  proyecto son 1,0 A continuos = 2,8 V y 1,5 A de pico = 4,2 V; 6 V serian
 *  ~2,1 A, un 43 % por encima del pico. Por eso:
 *    - escalon 1: 2,0 V (la tension del criterio del plan, "< 1 A con 2 V");
 *    - escalon 2: 2,8 V (limite continuo);
 *    - escalon 3: 4,2 V (limite de PICO): el programa lo mantiene solo
 *      T_PICO_MS y vuelve solo a 2,8 V. Los 10 s son una eleccion del
 *      procedimiento (lo justo para leer el multimetro), NO un dato del motor.
 *  Ninguna tecla pasa de 4,2 V. Y 'g' arranca SIEMPRE en el escalon 1.
 *  OJO: el SimpleFOC Mini no mide corriente, asi que Uq NO es un limite de
 *  corriente: lo real se vigila con el multimetro en serie y con la mano.
 *
 *  POR QUE voltage_power_supply = 12,6 V Y driver.voltage_limit = 8,4 V
 *  (el codigo del plan pone 11,1 V y 2 V; aqui no se copia, y este es el motivo)
 *  ---------------------------------------------------------------------------
 *  1) El driver convierte cada tension en ciclo de trabajo dividiendo por
 *     voltage_power_supply (esp_hal_bldc_3pwm.cpp:102-104), y lo que sale de
 *     verdad es ese ciclo por la tension REAL de la bateria. Con 11,1 V
 *     declarados y una bateria a 12,3 V, la tension real seria un 11 % MAYOR que
 *     la ordenada (4,2 V -> 4,65 V, por encima del pico). Declarando 12,6 V
 *     (bateria 3S llena, el umbral "lleno" del firmware en
 *     REFERENCIA_Hardware_Pinout_y_Aclaraciones.md, seccion 3), la real es
 *     Uq * V_bat / 12,6: nunca MAYOR que la ordenada. Por eso se anota V_bat.
 *  2) La modulacion senoidal (SinePWM, la de defecto) centra las tres fases en
 *     driver.voltage_limit / 2 y despues recorta cada fase a [0,
 *     driver.voltage_limit] (BLDCMotor.cpp:556-560 y esp_hal_bldc_3pwm.cpp:97-99).
 *     Con los DOS limites iguales, como en el codigo del plan (2 y 2), una
 *     senoide de amplitud 2 V alrededor de 1 V se recorta a +-1 V: al motor le
 *     llega una onda recortada de la mitad de amplitud, no 2 V. Para que no
 *     haya recorte hasta Uq = 4,2 V, driver.voltage_limit = 2 x 4,2 = 8,4 V.
 *     Ademas acota el peor caso de un fallo del programa: el driver no puede
 *     poner mas de 8,4 V entre fases; con una fase arriba y dos abajo son
 *     8,4 / (2,8 + 1,4) ohm = 2,0 A, por debajo de los 2,5 A continuos del
 *     DRV8313 (Datasheets/documentacionMarkDown/simplefocmini_reference.md, 4.1).
 *
 *  POR QUE EL TICK TIENE QUE SER 1000 Hz (commit f2fc35f)
 *  ---------------------------------------------------------------------------
 *  El lazo duerme vTaskDelay(pdMS_TO_TICKS(1)). pdMS_TO_TICKS es una division
 *  entera (projdefs.h:46): con 100 Hz da 0 ticks, y vTaskDelay(0) no duerme
 *  (tasks.c:1583), asi que el lazo no dejaria correr a la tarea IDLE de su
 *  nucleo. Con 1000 Hz es 1 tick = 1 ms: el lazo va a 1 kHz y en cada paso el
 *  angulo ordenado avanza 5 mrad de eje (3,2 grados electricos), un campo que
 *  gira suave. El static_assert de mas abajo impide compilar con menos.
 *
 *  POR QUE NO SE LLAMA A motor.init()
 *  ---------------------------------------------------------------------------
 *  En lazo abierto, motor.init() solo ajusta limites y HABILITA el driver
 *  medio segundo despues, sin preguntar (BLDCMotor.cpp:64-99). Aqui la
 *  habilitacion la decide el alumno con 'g', y los limites se ponen a mano:
 *  motor.voltage_limit = escalon (<= driver.voltage_limit, que es lo unico que
 *  motor.init() comprobaria). motor.enable()/disable() son los de la libreria
 *  (BLDCMotor.cpp:103-121): EN arriba + PWM a 0 / PWM a 0 + EN abajo.
 *  No se llama a initFOC(): no hay sensor enlazado (es la fase 10), asi que
 *  el [DATO PENDIENTE] n. 6 del plan (sentido y cero electrico) sigue abierto.
 *
 *  SEGURIDAD (lo que hace el programa)
 *  ---------------------------------------------------------------------------
 *   - REPOSO al arrancar: EN1 (GPIO4) y EN2 (GPIO15) no se tocan; las mantiene
 *     a 0 V la resistencia de 10 k a GND de la placa. Con EN a 0 el DRV8313
 *     deja las tres fases en alta impedancia (motor libre: gira a mano),
 *     tabla de verdad en simplefocmini_reference.md, seccion 5.1.
 *   - 'i' (ARMAR) pone el latch de salida de cada EN a 0 ANTES de convertir el
 *     pin en salida, inicia los dos drivers y los deja DESHABILITADOS.
 *   - Solo un motor habilitado a la vez: elegir motor solo se puede parado, y
 *     'g' deshabilita el otro antes de habilitar el elegido.
 *   - Escalera con techo en 4,2 V y vuelta automatica de 4,2 a 2,8 V.
 *   - ESPACIO deshabilita los dos (EN a 0). OJO: eso NO quita la tension del
 *     driver. Si algo huele, se calienta de verdad o hace ruido raro: QUITAR LA
 *     BATERIA.
 *   - El lazo NO imprime nunca: escribir por la consola puede bloquear decenas
 *     de ms, y en lazo abierto un paso de 30 ms es un salto de angulo (un
 *     tiron). Las ordenes van al lazo por una cola y los avisos vuelven por
 *     otra; imprime la tarea de informe, en el otro nucleo.
 *   - Filtro de teclas (el de la fase 8): lo que llegue en los 3 primeros
 *     segundos se tira, y una lectura de 10 ms con mas de 2 bytes tambien (es
 *     eco del PC, no una persona). Ademas, para que algo gire hacen falta tres
 *     teclas en orden (i, 1 o 2, g).
 *
 *  LOS ENCODERS COMO INSTRUMENTO (no estan en el lazo)
 *  ---------------------------------------------------------------------------
 *  Una tarea aparte lee los dos AS5600 cada 10 ms con la clase de esp_simplefoc
 *  (la misma de la fase 6), desenrolla el angulo y calcula la velocidad de eje
 *  en ventanas de 50 ms. Cada linea de resumen da, por encoder, la media, la
 *  minima y la maxima de esas ventanas. Sirve para tres cosas: (1) poner un
 *  numero a "gira suave, sin tirones" (un tiron es una ventana muy por debajo
 *  o por encima de la media); (2) comprobar que el eje gira a la velocidad
 *  ordenada y que al invertir cambia el signo; (3) que los encoders esten
 *  trabajando mientras se mide la corriente del riel 3V3 ([DATO PENDIENTE]
 *  n. 9). Solo vale el encoder que tenga el iman delante: el otro da angulos
 *  sin sentido (fase 6: sin iman, AGC 128).
 *
 *  TECLADO (en `pio device monitor`, cada tecla se envia al pulsarla)
 *  ---------------------------------------------------------------------------
 *     i        ARMAR: iniciar los dos drivers y dejarlos deshabilitados (EN a 0)
 *     1 / 2    elegir FOC1 / FOC2 (solo parado)
 *     g        GIRAR el elegido: lazo abierto a 5 rad/s, Uq 2,0 V
 *     + / -    subir / bajar un escalon de Uq (2,0 / 2,8 / 4,2 V)
 *     r        invertir el sentido (tambien girando)
 *     espacio  PARAR: deshabilitar los dos (EN a 0)
 *     m        MARCA: linea numerada con el estado; se apunta junto a ella la
 *              lectura del multimetro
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

#include "esp_simplefoc.h"   /* BLDCMotor, BLDCDriver3PWM y la clase AS5600 */

/* Con menos de 1000 Hz, pdMS_TO_TICKS(1) = 0 y el lazo no dormiria (ver la
 * cabecera). Mejor que no compile a que gire mal. */
static_assert(configTICK_RATE_HZ >= 1000,
              "fase 9: CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig, commit f2fc35f)");

static const char *TAG = "fase9";

/* ---- Motor y lazo (plan, seccion FASE 9) ---- */
#define PARES_POLOS        11          /* GM3506: 22 polos = 11 pares */
#define W_ORDEN_RAD_S      5.0f        /* velocidad del lazo abierto del plan */
#define PERIODO_LAZO_MS    1           /* vTaskDelay(pdMS_TO_TICKS(1)), como el plan */

/* ---- Tensiones (ver la cabecera: de donde sale cada una) ---- */
#define V_ALIM_DECLARADA   12.6f       /* bateria 3S llena: la real nunca supera la ordenada */
#define UQ_MAX_V           4.2f        /* 1,5 A de pico x 2,8 ohm */
#define V_LIMITE_DRIVER    (2.0f * UQ_MAX_V)   /* 8,4 V: SinePWM sin recorte hasta 4,2 V */
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
#define N_ESCALONES        3
#define ESCALON_CONTINUO   1           /* 2,8 V: a donde se vuelve tras el pico */
#define T_PICO_MS          10000       /* eleccion del procedimiento, no dato del motor */

/* ---- Ritmos del ensayo (parametros de este programa, no medidas) ---- */
#define PERIODO_TECLADO_MS 10
#define PERIODO_INFORME_MS 1000
#define PERIODO_ENC_MS     10
#define VENTANA_VEL_MS     50
#define IGNORAR_TECLAS_MS  3000        /* lo que llegue antes se tira (eco del arranque) */
#define MAX_BYTES_LECTURA  2           /* mas bytes en una lectura de 10 ms = rafaga de eco */

/* ---- Drivers y motores ---- */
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
static BLDCMotor      motor1(PARES_POLOS);       /* sin R de fase: Uq = voltage_limit */
static BLDCMotor      motor2(PARES_POLOS);
static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };

/* ---- Encoders (solo instrumento). OJO: el constructor es (puerto, SCL, SDA) ---- */
static AS5600 enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42);
static AS5600 enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40);

/* ---- Estado del ensayo ----
 * Solo lo ESCRIBE la tarea del lazo; la de informe lo lee. Son palabras de
 * 32 bits: en el Xtensa su lectura y escritura son atomicas. */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_GIRANDO } estado_t;
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "GIRANDO" };

static volatile int g_estado = EST_REPOSO;
static volatile int g_sel = -1;              /* -1 ninguno, 0 FOC1, 1 FOC2 */
static volatile int g_escalon = 0;
static volatile int g_sentido = +1;          /* +1 / -1 */
static volatile int g_pico_queda_s = 0;      /* segundos que le quedan al pico */

/* ---- Ordenes (teclado -> lazo) y avisos (lazo -> informe) ---- */
typedef enum {
    ORD_ARMAR, ORD_SEL1, ORD_SEL2, ORD_GIRAR, ORD_PARAR, ORD_SUBIR, ORD_BAJAR, ORD_INVERTIR
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_SEL, AV_GIRA, AV_PARA, AV_UQ, AV_SENTIDO, AV_PICO_FIN, AV_RECHAZO
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_SIN_MOTOR, RZ_GIRANDO, RZ_YA_ARMADO, RZ_NO_GIRA, RZ_TECHO, RZ_SUELO
} rechazo_t;

typedef struct {
    uint8_t cod;      /* aviso_cod_t */
    int8_t  motor;    /* 0 / 1, -1 si no aplica */
    int8_t  escalon;
    int8_t  sentido;
    uint8_t motivo;   /* rechazo_t, o resultado de init en AV_ARMADO_FALLO */
} aviso_t;

static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

/* ---- Estadisticas del lazo (las escribe el lazo, las recoge el informe) ---- */
static portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lz_n = 0;            /* pasadas del lazo en la ventana */
static uint32_t lz_dt_max_us = 0;    /* mayor separacion entre dos pasadas */
static uint32_t lz_calc_max_us = 0;  /* mayor tiempo de move() + loopFOC() */

/* ---- Estadisticas de los encoders ---- */
typedef struct {
    uint32_t n;          /* ventanas de 50 ms con velocidad */
    float    suma, min, max;
} enc_vent_t;

static portMUX_TYPE mux_enc = portMUX_INITIALIZER_UNLOCKED;
static enc_vent_t   ENC_V[2];
static uint32_t     enc_err[2] = { 0, 0 };   /* lecturas I2C fallidas desde el arranque */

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

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo)
{
    aviso_t a;
    a.cod     = (uint8_t)cod;
    a.motor   = (int8_t)motor;
    a.escalon = (int8_t)g_escalon;
    a.sentido = (int8_t)g_sentido;
    a.motivo  = motivo;
    (void)xQueueSend(q_aviso, &a, 0);   /* sin esperar: el lazo no se bloquea nunca */
}

/* ===================== TAREA DEL LAZO (nucleo 0) ========================= */

/* Aplica una orden. Es lo UNICO que toca drivers y motores, y corre siempre en
 * la tarea del lazo: un solo dueno, sin carreras entre nucleos. */
static void aplicar_orden(orden_t o, int64_t *t_pico_us)
{
    const int est = g_estado;
    const int sel = g_sel;

    switch (o) {
    case ORD_ARMAR: {
        if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_YA_ARMADO); break; }
        uint8_t fallos = 0;
        for (int i = 0; i < 2; i++) {
            /* 1) latch de salida de EN a 0 ANTES de que el pin sea salida:
             *    al convertirlo (pinMode -> gpio_config) sale ya a 0. */
            gpio_set_level((gpio_num_t)FOC[i].en, 0);
            DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
            DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
            /* 2) MCPWM en su grupo (20 kHz, esp_hal_bldc_3pwm.h:20). */
            if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) {
                fallos |= (uint8_t)(1u << i);
            }
            /* 3) deshabilitado: PWM a 0 y EN a 0. */
            DRV[i]->disable();
            MOT[i]->linkDriver(DRV[i]);
            MOT[i]->controller    = MotionControlType::velocity_openloop;
            MOT[i]->voltage_limit = UQ_ESCALON[0];
        }
        if (fallos == 0) {
            g_estado = EST_ARMADO;
            avisar(AV_ARMADO, -1, 0);
        } else {
            avisar(AV_ARMADO_FALLO, -1, fallos);
        }
        break;
    }
    case ORD_SEL1:
    case ORD_SEL2:
        if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO); break; }
        if (est == EST_GIRANDO) { avisar(AV_RECHAZO, sel, RZ_GIRANDO); break; }
        g_sel = (o == ORD_SEL1) ? 0 : 1;
        avisar(AV_SEL, g_sel, 0);
        break;

    case ORD_GIRAR:
        if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO); break; }
        if (sel < 0)            { avisar(AV_RECHAZO, -1, RZ_SIN_MOTOR); break; }
        if (est == EST_GIRANDO) { avisar(AV_RECHAZO, sel, RZ_GIRANDO); break; }
        MOT[1 - sel]->disable();                 /* el otro, seguro que sin par */
        g_escalon = 0;                           /* siempre se arranca en 2,0 V */
        MOT[sel]->voltage_limit = UQ_ESCALON[0];
        MOT[sel]->enable();                      /* EN arriba, PWM a 0 */
        g_estado = EST_GIRANDO;
        avisar(AV_GIRA, sel, 0);
        break;

    case ORD_PARAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO); break; }
        motor1.disable();
        motor2.disable();
        g_estado = EST_ARMADO;
        g_pico_queda_s = 0;
        avisar(AV_PARA, sel, 0);
        break;

    case ORD_SUBIR:
    case ORD_BAJAR: {
        if (est != EST_GIRANDO) { avisar(AV_RECHAZO, sel, RZ_NO_GIRA); break; }
        int e = g_escalon + (o == ORD_SUBIR ? 1 : -1);
        if (e >= N_ESCALONES) { avisar(AV_RECHAZO, sel, RZ_TECHO); break; }
        if (e < 0)            { avisar(AV_RECHAZO, sel, RZ_SUELO); break; }
        g_escalon = e;
        MOT[sel]->voltage_limit = UQ_ESCALON[e];
        if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
        else                      g_pico_queda_s = 0;
        avisar(AV_UQ, sel, 0);
        break;
    }
    case ORD_INVERTIR:
        /* Tambien girando: el angulo ordenado no salta, solo cambia de sentido
         * de avance, asi que no hay escalon de tension. */
        g_sentido = -g_sentido;
        avisar(AV_SENTIDO, est == EST_GIRANDO ? sel : -1, 0);   /* -1: vale para el proximo g */
        break;
    }
}

static void tarea_lazo(void *arg)
{
    (void)arg;
    int64_t t_prev = esp_timer_get_time();
    int64_t t_pico_us = 0;

    for (;;) {
        orden_t o;
        while (xQueueReceive(q_orden, &o, 0) == pdTRUE) {
            aplicar_orden(o, &t_pico_us);
        }

        const int64_t t0 = esp_timer_get_time();
        if (g_estado == EST_GIRANDO) {
            BLDCMotor *m = MOT[g_sel];
            /* El nucleo del ensayo, igual que el codigo del plan. */
            m->move((float)g_sentido * W_ORDEN_RAD_S);
            m->loopFOC();   /* sin sensor y en lazo abierto no hace nada; se deja como en el plan */

            /* Pico: como mucho T_PICO_MS en 4,2 V; despues, a 2,8 V. */
            if (g_escalon == N_ESCALONES - 1) {
                const int64_t queda_us = (int64_t)T_PICO_MS * 1000 - (t0 - t_pico_us);
                if (queda_us <= 0) {
                    g_escalon = ESCALON_CONTINUO;
                    m->voltage_limit = UQ_ESCALON[ESCALON_CONTINUO];
                    g_pico_queda_s = 0;
                    avisar(AV_PICO_FIN, g_sel, 0);
                } else {
                    g_pico_queda_s = (int)((queda_us + 999999) / 1000000);
                }
            }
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

/* ==================== TAREA DE ENCODERS (nucleo 1) ======================= */

static void tarea_encoders(void *arg)
{
    (void)arg;
    AS5600 *const S[2] = { &enc1, &enc2 };
    float   prev[2]     = { 0.0f, 0.0f };
    bool    hay_prev[2] = { false, false };
    double  acum[2]     = { 0.0, 0.0 };   /* angulo desenrollado (rad) */
    double  acum_ini[2] = { 0.0, 0.0 };   /* al empezar la ventana de 50 ms */
    int64_t t_ini[2]    = { 0, 0 };
    int64_t t_ult[2]    = { 0, 0 };       /* instante de la ultima lectura buena */
    int64_t t_vent      = esp_timer_get_time();

    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_ENC_MS));
        const int64_t ahora = esp_timer_get_time();

        for (int i = 0; i < 2; i++) {
            const float a = S[i]->getSensorAngle();   /* RAW ANGLE en rad; -1 = error I2C */
            if (a < 0.0f) {
                portENTER_CRITICAL(&mux_enc);
                enc_err[i]++;
                portEXIT_CRITICAL(&mux_enc);
                continue;
            }
            if (hay_prev[i]) {
                /* Desenrollar: entre dos lecturas de 10 ms el eje gira 0,05 rad a
                 * 5 rad/s; un salto de mas de media vuelta es el paso por 0/2pi. */
                float d = a - prev[i];
                if (d > _PI)       d -= _2PI;
                else if (d < -_PI) d += _2PI;
                acum[i] += d;
            } else {
                hay_prev[i] = true;
                acum_ini[i] = acum[i];
                t_ini[i]    = ahora;
            }
            prev[i]  = a;
            t_ult[i] = ahora;
        }

        if (ahora - t_vent >= (int64_t)VENTANA_VEL_MS * 1000) {
            t_vent = ahora;
            for (int i = 0; i < 2; i++) {
                if (!hay_prev[i] || t_ult[i] <= t_ini[i]) continue;
                const float w = (float)((acum[i] - acum_ini[i]) / ((double)(t_ult[i] - t_ini[i]) / 1e6));
                acum_ini[i] = acum[i];
                t_ini[i]    = t_ult[i];
                portENTER_CRITICAL(&mux_enc);
                enc_vent_t *v = &ENC_V[i];
                if (v->n == 0) { v->min = w; v->max = w; v->suma = 0.0f; }
                v->suma += w;
                if (w < v->min) v->min = w;
                if (w > v->max) v->max = w;
                v->n++;
                portEXIT_CRITICAL(&mux_enc);
            }
        }
    }
}

/* =================== TAREA DE INFORME Y TECLADO (nucleo 1) =============== */

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR (iniciar drivers, EN a 0) | 1/2 elegir FOC1/FOC2 (parado) | g GIRAR (2,0 V) | "
                  "+/- escalon de Uq (2,0/2,8/4,2 V) | r invertir sentido | ESPACIO parar | m MARCA | h ayuda");
}

static const char *texto_rechazo(uint8_t m)
{
    switch (m) {
    case RZ_NO_ARMADO: return "no esta armado: pulsa i primero";
    case RZ_SIN_MOTOR: return "no hay motor elegido: pulsa 1 o 2";
    case RZ_GIRANDO:   return "esta girando: para primero con ESPACIO";
    case RZ_YA_ARMADO: return "ya estaba armado";
    case RZ_NO_GIRA:   return "no esta girando: pulsa g";
    case RZ_TECHO:     return "ya esta en el escalon mas alto (4,2 V, limite de pico)";
    case RZ_SUELO:     return "ya esta en el escalon mas bajo (2,0 V)";
    default:           return "?";
    }
}

static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(q_aviso, &a, 0) == pdTRUE) {
        const char *mot = (a.motor >= 0 && a.motor < 2) ? FOC[a.motor].nombre : "-";
        switch (a.cod) {
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 en MCPWM grupo 0, FOC2 en grupo 1, los dos DESHABILITADOS (EN mandadas a 0, "
                          "sin par). V_alim declarada %.1f V, limite del driver %.1f V. Elige motor con 1 o 2",
                     (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER);
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO: init() del driver ha devuelto error en %s%s. EN a 0. Trae este volcado",
                     (a.motivo & 1) ? "FOC1 " : "", (a.motivo & 2) ? "FOC2" : "");
            break;
        case AV_SEL:
            ESP_LOGI(TAG, "elegido %s (IN %d/%d/%d, EN GPIO%d). El multimetro en serie va en la alimentacion de ESTE driver",
                     mot, FOC[a.motor].in1, FOC[a.motor].in2, FOC[a.motor].in3, FOC[a.motor].en);
            break;
        case AV_GIRA:
            ESP_LOGW(TAG, "GIRANDO %s: lazo abierto a %+.1f rad/s, Uq %.1f V (escalon 1/%d), EN GPIO%d a 1",
                     mot, (double)(a.sentido * W_ORDEN_RAD_S), (double)UQ_ESCALON[0], N_ESCALONES, FOC[a.motor].en);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos a 0, motores sin par (giran a mano). La bateria SIGUE en el driver");
            break;
        case AV_UQ:
            if (a.escalon == N_ESCALONES - 1) {
                ESP_LOGW(TAG, "%s: Uq -> %.1f V (escalon %d/%d) = LIMITE DE PICO: vuelve solo a %.1f V en %d s",
                         mot, (double)UQ_ESCALON[a.escalon], a.escalon + 1, N_ESCALONES,
                         (double)UQ_ESCALON[ESCALON_CONTINUO], T_PICO_MS / 1000);
            } else {
                ESP_LOGW(TAG, "%s: Uq -> %.1f V (escalon %d/%d)", mot, (double)UQ_ESCALON[a.escalon],
                         a.escalon + 1, N_ESCALONES);
            }
            break;
        case AV_SENTIDO:
            ESP_LOGW(TAG, "sentido %s: w ordenada %+.1f rad/s%s", a.sentido > 0 ? "DIRECTO" : "INVERTIDO",
                     (double)(a.sentido * W_ORDEN_RAD_S), a.motor >= 0 ? "" : " (para el proximo g)");
            break;
        case AV_PICO_FIN:
            ESP_LOGW(TAG, "%s: FIN DEL PICO (%d s): Uq vuelve a %.1f V", mot, T_PICO_MS / 1000,
                     (double)UQ_ESCALON[ESCALON_CONTINUO]);
            break;
        case AV_RECHAZO:
            ESP_LOGW(TAG, "orden rechazada: %s", texto_rechazo(a.motivo));
            break;
        default:
            break;
        }
    }
}

/* Lo que el programa MANDA a cada EN: '-' = no se toca (la sujeta la
 * resistencia de 10 k a GND), '0' o '1' = salida del ESP32. */
static char en_mandada(int i)
{
    if (g_estado == EST_REPOSO) return '-';
    if (g_estado == EST_GIRANDO && g_sel == i) return '1';
    return '0';
}

static void texto_enc(char *buf, size_t n, int i, const enc_vent_t *v, uint32_t err)
{
    if (v->n == 0) {
        snprintf(buf, n, "ENC%d sin lecturas err %" PRIu32, i + 1, err);
    } else {
        snprintf(buf, n, "ENC%d w %+6.2f [%+6.2f %+6.2f] rad/s (%" PRIu32 " x 50 ms) err %" PRIu32,
                 i + 1, (double)(v->suma / (float)v->n), (double)v->min, (double)v->max, v->n, err);
    }
}

static void texto_uq(char *buf, size_t n)
{
    if (g_estado != EST_GIRANDO) {
        snprintf(buf, n, "Uq - (parado)");
    } else if (g_pico_queda_s > 0) {
        snprintf(buf, n, "Uq %.1f V (escalon %d/%d, PICO quedan %d s)", (double)UQ_ESCALON[g_escalon],
                 g_escalon + 1, N_ESCALONES, g_pico_queda_s);
    } else {
        snprintf(buf, n, "Uq %.1f V (escalon %d/%d)", (double)UQ_ESCALON[g_escalon], g_escalon + 1, N_ESCALONES);
    }
}

static void marca(uint32_t n)
{
    g_marcas++;
    char uq[64];
    texto_uq(uq, sizeof(uq));
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | n %" PRIu32 " | %s | motor %s | %s | sentido %s | EN1 %c EN2 %c | "
                  "-> apunta junto a MARCA %" PRIu32 " la lectura del multimetro (con su unidad)",
             g_marcas, n, NOMBRE_ESTADO[g_estado], g_sel >= 0 ? FOC[g_sel].nombre : "-", uq,
             g_sentido > 0 ? "DIRECTO" : "INVERTIDO", en_mandada(0), en_mandada(1), g_marcas);
}

static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo)
{
    uint32_t ln, ldt, lcalc;
    portENTER_CRITICAL(&mux_lazo);
    ln = lz_n; ldt = lz_dt_max_us; lcalc = lz_calc_max_us;
    lz_n = 0; lz_dt_max_us = 0; lz_calc_max_us = 0;
    portEXIT_CRITICAL(&mux_lazo);

    enc_vent_t v[2];
    uint32_t err[2];
    portENTER_CRITICAL(&mux_enc);
    for (int i = 0; i < 2; i++) {
        v[i] = ENC_V[i];
        err[i] = enc_err[i];
        ENC_V[i].n = 0;
    }
    portEXIT_CRITICAL(&mux_enc);

    char uq[64], e1[96], e2[96];
    texto_uq(uq, sizeof(uq));
    texto_enc(e1, sizeof(e1), 0, &v[0], err[0]);
    texto_enc(e2, sizeof(e2), 1, &v[1], err[1]);
    const float hz = (ventana_us > 0) ? (float)ln * 1e6f / (float)ventana_us : 0.0f;
    const bool gira = (g_estado == EST_GIRANDO);

    /* Cada linea lleva TODO lo que hace falta para citarla sola (estado,
     * tension, sentido, tick y motivo del reset): el bloque de arranque se
     * pierde a menudo (fases 3-8). */
    ESP_LOGI(TAG, "n %" PRIu32 " | t %.1f s | %s | motor %s | %s | w orden %+.2f rad/s | EN1 %c EN2 %c | "
                  "lazo %.0f Hz dt max %" PRIu32 " us calc max %" PRIu32 " us | %s | %s | marcas %" PRIu32
                  " teclas %" PRIu32 " descartados %" PRIu32 " | tick %d Hz | reset %d (%s)",
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[g_estado],
             g_sel >= 0 ? FOC[g_sel].nombre : "-", uq,
             gira ? (double)(g_sentido * W_ORDEN_RAD_S) : 0.0, en_mandada(0), en_mandada(1),
             (double)hz, ldt, lcalc, e1, e2, g_marcas, g_teclas, g_descartados,
             (int)configTICK_RATE_HZ, (int)motivo, nombre_reset(motivo));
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
    case 'g': enviar(ORD_GIRAR); break;
    case ' ': enviar(ORD_PARAR); break;
    case '+': enviar(ORD_SUBIR); break;
    case '-': enviar(ORD_BAJAR); break;
    case 'r': enviar(ORD_INVERTIR); break;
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
     *  (2) una persona no teclea mas de MAX_BYTES_LECTURA teclas en 10 ms; un
     *      eco llega a rafagas, asi que una lectura con mas bytes se tira. */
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

    ESP_LOGI(TAG, "=== FASE 9: driver FOC en vacio (SimpleFOC Mini + GM3506), lazo abierto, un motor cada vez ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "tick FreeRTOS %d Hz: pdMS_TO_TICKS(%d) = %u tick(s) -> el lazo duerme %d ms por pasada",
             (int)configTICK_RATE_HZ, PERIODO_LAZO_MS, (unsigned)pdMS_TO_TICKS(PERIODO_LAZO_MS),
             (int)(pdMS_TO_TICKS(PERIODO_LAZO_MS) * portTICK_PERIOD_MS));
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: IN1/IN2/IN3 = GPIO %d/%d/%d, EN = GPIO%d, MCPWM grupo %d", FOC[i].nombre,
                 FOC[i].in1, FOC[i].in2, FOC[i].in3, FOC[i].en, FOC[i].grupo_mcpwm);
    }
    ESP_LOGI(TAG, "motor: %d pares de polos, lazo abierto a %.1f rad/s | escalera Uq %.1f / %.1f / %.1f V "
                  "(pico %d s) | V_alim declarada %.1f V | limite del driver %.1f V",
             PARES_POLOS, (double)W_ORDEN_RAD_S, (double)UQ_ESCALON[0], (double)UQ_ESCALON[1],
             (double)UQ_ESCALON[2], T_PICO_MS / 1000, (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i. Las sujeta a 0 V la resistencia "
                  "de 10 k de la placa: es el momento de medirlas, y los motores deben girar libres a mano");

    q_orden = xQueueCreate(8, sizeof(orden_t));
    q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (q_orden == NULL || q_aviso == NULL) {
        ESP_LOGE(TAG, "no se han podido crear las colas: el programa se queda en REPOSO");
        return;
    }

    /* Encoders (instrumento). Si uno falla, la clase lo dice y sus lecturas
     * cuentan como error; el ensayo de los motores sigue. */
    ESP_LOGI(TAG, "encoders: ENC1 I2C_NUM_0 SCL 41 SDA 42 | ENC2 I2C_NUM_1 SCL 39 SDA 40 (solo miden, no estan en el lazo)");
    enc1.init();
    enc2.init();

    g_teclado_ok = teclado_init();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");
    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si algo huele, quema al tacto o suena raro: "
                  "QUITA LA BATERIA");

    /* Lazo en el nucleo 0 con prioridad alta; encoders e informe en el 1. */
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 4096, NULL, 5, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_encoders, "enc", 4096, NULL, 4, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_informe, "informe", 6144, NULL, 2, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; una linea de resumen por segundo desde la tarea 'informe'");
}

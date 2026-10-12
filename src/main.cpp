/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 11 - INTEGRACION COMPLETA
 *  Todo conectado y en marcha a la vez: los DOS motores GM3506 en lazo
 *  cerrado de posicion (2 x AS5600 por I2C), los DOS servos DS3218MG (LEDC),
 *  la IMU BNO085 (SPI 3 MHz) y el divisor de bateria (GPIO1 / ADC1_CH0).
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 10 (lazo cerrado de un motor,
 *  AS5600 + initFOC), que sigue recuperable con `git show 3c33d48:src/main.cpp`.
 *  Los de las fases anteriores: fase 9 `ea0d845` (`e4385cf` es el mismo),
 *  fase 8 `73b74b4`, fase 7 `40b0763` (a 3 MHz: `1afcb20`), fase 6 `2c40776`,
 *  fase 5 `feb9113` / `88a1623`, fase 4 `bd0dfb3`, fase 3 `7e9f231`. Las cifras
 *  de esas fases las produjeron ESOS programas.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  1) ARRANQUE DE PRODUCCION, sin calibrar: llama a initFOC(cero, sentido) con
 *     los valores MEDIDOS en la fase 10 (FOC1 2,1936 rad, FOC2 1,1167 rad, los
 *     dos CCW). La libreria ve los dos datos puestos y se salta las dos
 *     busquedas ("MOT: Skip dir calib." y "MOT: Skip offset calib."): el motor
 *     NO se mueve al arrancar. Es el objetivo final del TFG y aqui se demuestra
 *     por primera vez. El programa mide y imprime lo que dura (init() +
 *     initFOC()), que con las esperas de la libreria son ~2 s POR MOTOR (~4 s
 *     los dos; medido el 12/10/2026: init 1000+999 ms y initFOC 1003+1003 ms).
 *     OJO CON LA PRUEBA, que el banco del 12/10 dejo clara: `MOT: Align sensor.`
 *     SIEMPRE sale (es el mensaje de entrada de alignSensor(), que initFOC()
 *     llama tambien en produccion); lo que NO puede salir es
 *     `MOT: sensor_direction==...`, `MOT: PP check:` ni `MOT: Zero elec. angle:`
 *     (las tres solo se imprimen cuando la libreria busca de verdad), y el eje
 *     no puede moverse.
 *  2) LAZO DE POSICION CON LOS DOS MOTORES A LA VEZ: cada pasada lee los dos
 *     encoders (uno por bus I2C) y aplica Uq a los dos drivers (uno por grupo
 *     MCPWM). Objetivo = la posicion del eje al cerrar; 'a' alterna +20 grados.
 *  3) DESGLOSE DEL TIEMPO DE LA PASADA, que es el trabajo principal de esta
 *     fase: el programa mide con esp_timer, POR SEPARADO, la lectura I2C, el
 *     loopFOC() y el move() de CADA motor, y lo que queda (resto). La fase 10
 *     midio `calc max` con mediana 1,13 ms y maximo 1,86 ms con UN motor, con
 *     lo que alguna pasada no cabe en 1 ms y salta un tick; con dos motores hay
 *     dos lecturas I2C por pasada. Con este desglose se decide, con el numero
 *     en la mano, entre BAJARLO, SUBIR EL PERIODO o dejar el lazo a la
 *     frecuencia que garantice que cada pasada cabe ('t' recorre 1/2/3/5 ms y
 *     el programa acumula, para cada periodo, el peor caso y cuantas pasadas
 *     no caben; 'j' imprime esa tabla).
 *  4) LOS SERVOS EN MARCHA con sus pulsos por LEDC (temporizador 2, el de la
 *     fase 8) y el mapa medido: S1 us = 1488,8 + 10,21*theta y
 *     S2 us = 1494,5 + 10,14*theta, con |theta| <= 40 grados (el recorrido
 *     calibrado). Barrido lento y rapido en los dos.
 *  5) LA IMU LEYENDO a 100 Hz por SPI a 3 MHz en su propia tarea, con los
 *     contadores de la fase 7 (informes, huecos de secuencia, tramas
 *     descartadas, latencia de H_INTN) y el contador de SHTP_BAD_SN: el
 *     criterio es que NO haya ninguno despues del arranque (los ~3 del
 *     arranque los da el reset que hace el hal para abrir la ventana).
 *  6) EL ENSAYO DE 10 MINUTOS ('b'): los dos motores alternando extremo cada
 *     5 s (arranque e inversion de los dos a la vez) y los dos servos en
 *     barrido lento, con la IMU, los encoders y el divisor leyendo. Al final
 *     el programa para, imprime el resumen completo (con el motivo del ultimo
 *     reset) y deja el banco quieto. Ese resumen es lo que se cita en el plan.
 *  7) EL VIGILANTE I2C: cada 5 s prueba las direcciones 0x36 (los encoders) y
 *     0x3A (el [DATO PENDIENTE] n. 10, visto una sola vez en la fase 5) en los
 *     DOS buses, con los motores girando. El barrido completo de los dos buses
 *     (la herramienta de la fase 5) se hace al armar, al acabar el ensayo y con
 *     'k', con los motores parados: asi el barrido no ensucia el desglose.
 *
 *  LO QUE LLEGA YA MEDIDO Y NO SE VUELVE A DERIVAR
 *  ---------------------------------------------------------------------------
 *   - initFOC() de produccion: FOC1 (2,1936 rad, CCW), FOC2 (1,1167 rad, CCW).
 *     Validos CON EL IMAN Y LA CARCASA COMO ESTAN MONTADOS: si se desmontan,
 *     hay que recalibrar (fase 10).
 *   - Pines de los drivers (continuidad pin a pin del 06/10/2026):
 *      FOC1 IN1/IN2/IN3 = 7/6/5, EN = 4, MCPWM grupo 0, encoder ENC1
 *      FOC2 IN1/IN2/IN3 = 18/17/16, EN = 15, MCPWM grupo 1, encoder ENC2
 *     ENC1 = I2C_NUM_0 (SCL 41, SDA 42); ENC2 = I2C_NUM_1 (SCL 39, SDA 40).
 *     ENC1 es el encoder del motor 1 y ENC2 el del motor 2 (fases 9 y 10).
 *   - Configuracion de hoy: tick a 1000 Hz, SPI de la IMU a 3 MHz,
 *     voltage_power_supply = 12,6 V, limite del driver al doble del del motor,
 *     escalera 2,0 / 2,8 / 4,2 V (nunca 6 V).
 *   - Mapa de los servos (fase 8) y su buck: minimo medido 5,78 V con los dos a
 *     la vez en rapido (el criterio del buck es >= 5,5 V).
 *   - Divisor de bateria: ratio 4,0215 (R9 32,5 k, R10 98,2 k en circuito).
 *   - IMU: SCK 12, MISO 11, MOSI 13, CS 10, INT 14, RST 9; PS0 = PS1 = 3,3 V.
 *     En este arnes ROJO (RST) y NEGRO (INT) son SENALES, no alimentacion.
 *
 *  TRAMPAS QUE ESTE PROGRAMA YA TIENE EN CUENTA (todas leidas en el codigo)
 *  ---------------------------------------------------------------------------
 *   a) `motor.init()` HABILITA EL DRIVER por su cuenta (BLDCMotor.cpp:64-99,
 *      dos esperas de 500 ms). Por eso NO se llama al armar: se llama al cerrar
 *      el lazo, y hasta entonces las EN las sujeta a 0 el pull-down de la
 *      placa (el programa no toca el pin).
 *   b) `initFOC(cero, sentido)` con los dos valores puestos fija
 *      sensor_direction y zero_electric_angle y alignSensor() no hace mas que
 *      imprimir "Skip": NO MUEVE EL MOTOR. Si en el log aparece "MOT: Align
 *      sensor" con barrido, los valores de produccion no se han aplicado.
 *   c) `motor.init()` iguala PID_velocity.limit a voltage_limit UNA vez
 *      (BLDCMotor.cpp:86-90): los limites se fijan ANTES de init(), y cada
 *      cambio de escalon toca LOS DOS (fijar_uq_max()).
 *   d) UNA LECTURA I2C PUEDE BLOQUEAR HASTA 200 ms, no 100 us: i2c_bus v2 usa
 *      `i2c_master_transmit_receive` con CONFIG_I2C_MS_TO_WAIT = 200. Si un
 *      encoder deja de contestar, el lazo se queda parado con la ultima Uq
 *      aplicada. De ahi el corte por PASADA LARGA (> 20 ms) y el corte por 5
 *      lecturas fallidas seguidas.
 *   e) La clase AS5600 devuelve -1 como si fuera un angulo si falla la lectura
 *      (as5600.cpp:61-64) y Sensor::update() lo toma por un salto de casi una
 *      vuelta (Sensor.cpp:7-13): en lazo cerrado eso es un golpe de par.
 *      AS5600Seguro devuelve el ultimo angulo bueno, cuenta el fallo y MIDE lo
 *      que dura la lectura (el trozo que se quiere desglosar).
 *   f) El puerto LEDC de esp_simplefoc usa SIEMPRE LEDC_TIMER_0 y el tercer
 *      driver cae a LEDC con los canales 0/1/2 (canal 2 = S1): los servos van
 *      en LEDC_TIMER_2, canales 2 y 3, como en la fase 8.
 *   g) La IMU y su hal son de la fase 7: la primera escritura necesita la
 *      ventana del reset por NRST, asi que el sensor se configura ANTES de
 *      preguntar el Product ID. Los ~3 SHTP_BAD_SN del arranque son de ese
 *      reset, no del reloj.
 *   h) El LED RGB de la DevKitM-1 cuelga del GPIO48 (el de S2): se enciende con
 *      los pulsos de ese servo, no es una averia.
 *   i) El eco del PC al abrir el puerto entra como teclas (fase 8): filtro de
 *      los primeros 3 s y descarte de rafagas de mas de 2 bytes en 10 ms.
 *   j) El monitor del USB nativo se engancha ~0,6 s despues del arranque, asi
 *      que el bloque de arranque se pierde: el motivo del reset va en CADA
 *      linea de informe y en el resumen final.
 *
 *  TENSOINES Y LIMITES (ver la cabecera de la fase 9/10 para el porque)
 *  ---------------------------------------------------------------------------
 *   - driver.voltage_power_supply = 12,6 V: el driver divide por ese numero
 *     para el ciclo de trabajo (esp_hal_bldc_3pwm.cpp:102-104); declarando
 *     11,1 V con la bateria a ~12,3 V la tension real saldria un 11 % por
 *     ENCIMA de la ordenada.
 *   - driver.voltage_limit = 8,4 V = 2 x 4,2: la modulacion senoidal centra las
 *     fases en driver.voltage_limit / 2, asi que con los dos limites iguales al
 *     motor le llega la MITAD de lo ordenado.
 *   - Limite de Uq: 2,0 / 2,8 / 4,2 V. 2,8 V = 1,0 A continuos (R_fase 2,8 ohm);
 *     4,2 V = 1,5 A de pico y SOLO 10 s (eleccion del procedimiento); 6 V
 *     serian ~2,1 A, un 43 % por encima del pico del motor.
 *   - El lazo arranca en 2,8 V con los dos motores: el consumo de bateria es el
 *     doble que en las fases 9 y 10 (la escalera no cambia).
 *
 *  GANANCIAS: PUNTO DE PARTIDA (test oficial del componente), NO DATO DEL MOTOR
 *  ---------------------------------------------------------------------------
 *   PID_velocity P 0,9 / I 2,2, Tf 0,05 s; P_angle P 15,5 / D 0,05;
 *   velocity_limit 10 rad/s. Con el periodo del lazo a 2 ms o mas las ganancias
 *   son las mismas: si aparece oscilacion (zumbido, pos que va y viene), 'p' las
 *   baja por escalones (0,9 -> 0,6 -> 0,4 -> 0,25 -> 0,15) y 'o' las sube.
 *   Ese cambio va en el plan como condicion de la decision del periodo.
 *
 *  SEGURIDAD (lo que hace el programa; lo que hace el alumno va en el plan)
 *  ---------------------------------------------------------------------------
 *   - REPOSO al arrancar: EN1 (GPIO4) y EN2 (GPIO15) no se tocan.
 *   - CORTE AUTOMATICO (umbrales = eleccion del procedimiento): deshabilita los
 *     DOS motores (EN a 0) y dice por que:
 *       a) |error de posicion| > 180 grados: el lazo no sujeta (sentido o cero
 *          mal = realimentacion positiva = el motor se EMBALA);
 *       b) |velocidad| > 20 rad/s durante 100 ms seguidos;
 *       c) 5 lecturas I2C fallidas seguidas en el encoder de ese motor;
 *       d) PASADA LARGA: una pasada del lazo de mas de 20 ms (lectura I2C
 *          bloqueada): el lazo no esta corriendo y el motor se queda con la
 *          ultima Uq.
 *     El corte quita el PAR, NO la tension: si algo huele, suena raro o
 *     acelera, QUITAR LA BATERIA.
 *   - Aviso (no corte) si el divisor lee menos de 10,5 V (umbral de aviso del
 *     plan). El corte por bateria baja es de la fase 12.
 *   - El lazo NO imprime NUNCA: escribir por consola puede bloquear decenas de
 *     ms. Ordenes por una cola, avisos por otra; imprime la tarea de informe.
 *
 *  TECLADO (en `pio device monitor`)
 *  ---------------------------------------------------------------------------
 *     i        ARMAR: inicia los dos drivers (DESHABILITADOS) y los dos encoders
 *     g        ARRANQUE DE PRODUCCION + LAZO: initFOC(cero, sentido) sin
 *              calibrar en los dos motores y lazo cerrado de los DOS a la vez
 *     a        objetivo: 0 / +20 grados (solo fuera del ensayo de 10 min)
 *     +/-      escalon del limite de Uq (2,0 / 2,8 / 4,2 V; 4,2 = pico 10 s)
 *     t        periodo del lazo: 1 -> 2 -> 3 -> 5 ms (y el informe lo dice)
 *     b        ENSAYO DE 10 MINUTOS (los dos motores + los servos en marcha)
 *     s        servos: engancharlos al neutro / soltarles el pulso
 *     v        servos: barrido LENTO (peor caso de la rampa) / parar el barrido
 *     w        servos: barrido RAPIDO (peor caso del buck) / parar el barrido
 *     z        vigilante I2C (0x36 y 0x3A) ON/OFF
 *     k        barrido I2C completo de los dos buses (motores parados)
 *     m        MARCA numerada (se apunta junto a ella la lectura del multimetro)
 *     j        resumen: tabla acumulada por periodo y contadores de todo
 *     espacio  PARAR todo: motores deshabilitados, servos sin pulsos, ensayo
 *              cancelado (la bateria sigue puesta)
 *     h / ?    ayuda
 *
 *  Lo que NO toca: el pin 3V3 (no lo conmuta), el ajuste de los bucks, el
 *  sdkconfig, ni ningun componente (`components/` y `managed_components/` se
 *  quedan como estan).
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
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
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"            /* i2c_bus_create / i2c_bus_scan (herramienta de la fase 5) */

#include "esp_simplefoc.h"      /* BLDCMotor, BLDCDriver3PWM, AS5600, Print */

extern "C" {
#include "bno08x_hal_spi.h"     /* hal SPI del BNO085 (fase 7) */
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "shtp.h"               /* SHTP_BAD_SN (6): evento de transporte */
}

/* Con menos de 1000 Hz, delay() del puerto redondea a 0 y las esperas de la
 * libreria no esperan (fases 9 y 10). Mejor que no compile a que mienta. */
static_assert(configTICK_RATE_HZ >= 1000,
              "fase 11: CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig, commit f2fc35f)");

static const char *TAG = "fase11";

/* ------------------------------- Motores --------------------------------- */
#define PARES_POLOS        11          /* GM3506: 22 polos = 11 pares */

/* Valores MEDIDOS de initFOC() (fase 10, 12/10/2026): con ellos el motor
 * arranca sin moverse. Validos con el iman y la carcasa como estan montados. */
static const float ZERO_ELECTRICO[2] = { 2.1936f, 1.1167f };
#define SENTIDO_PRODUCCION Direction::CCW   /* CCW (-1) en los dos (fase 10) */

/* Tensiones (ver la cabecera) */
#define V_ALIM_DECLARADA   12.6f        /* bateria 3S llena: la real nunca supera la ordenada */
#define UQ_MAX_V           4.2f         /* 1,5 A de pico x 2,8 ohm */
#define V_LIMITE_DRIVER    (2.0f * UQ_MAX_V)   /* 8,4 V: senoidal sin recorte hasta 4,2 V */
#define V_ALINEACION       2.0f         /* no se usa (produccion), por si acaso */
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
#define N_ESCALONES        3
#define ESCALON_ARRANQUE   1            /* 2,8 V = 1,0 A continuos */
#define ESCALON_CONTINUO   1
#define T_PICO_MS          10000        /* eleccion del procedimiento, no dato del motor */

/* Ganancias: punto de partida (ver la cabecera) */
static const float P_VEL_ESCALON[] = { 0.9f, 0.6f, 0.4f, 0.25f, 0.15f };
#define N_P_VEL            5
#define I_VEL              2.2f
#define TF_VEL_S           0.05f
#define P_ANG              15.5f
#define D_ANG              0.05f
#define VEL_LIMITE_RAD_S   10.0f

/* Corte automatico (eleccion del procedimiento) */
#define CORTE_ERR_RAD      ((float)M_PI)
#define CORTE_VEL_RAD_S    20.0f
#define CORTE_VEL_MS       100
#define CORTE_I2C_SEGUIDAS 5
#define CORTE_PASADA_US    20000        /* 20 ms: el lazo bloqueado (el tope real del I2C es 200 ms) */
#define AVISO_BAT_V        10.5f        /* umbral de aviso del plan (el corte es de la fase 12) */

/* ------------------------- Periodo del lazo ------------------------------ */
/* El trabajo principal de la fase: con que periodo CADA pasada cabe. El
 * programa recorre esta escalera con 't' y acumula, para cada valor, el peor
 * caso del desglose y cuantas pasadas no caben. */
static const int PERIODO_MS[] = { 1, 2, 3, 5 };
#define N_PERIODOS         4
#define PERIODO_INICIAL    0            /* 1 ms: el de las fases 9 y 10, para poder comparar */
#define MARGEN_CABE        0.8f         /* el criterio del plan: calc <= 0,8 * periodo */

/* -------------------------------- Servos --------------------------------- */
#define SERVO_FREQ_HZ      300          /* datasheet DS3218MG 4-6: 50-330 Hz */
#define SERVO_RES          LEDC_TIMER_14_BIT
#define SERVO_CUENTAS      16384.0f     /* 2^14 cuentas = un periodo */
#define SERVO_TIMER        LEDC_TIMER_2 /* NO el 0: es el de la ruta LEDC de esp_simplefoc */
#define SERVO_MODO         LEDC_LOW_SPEED_MODE
#define SERVO_PERIODO_US   (1000000.0f / SERVO_FREQ_HZ)
#define SERVO_NEUTRO_US    1500         /* datosheet 4-3 */
#define LIM_MIN_US         1000         /* ventana de software */
#define LIM_MAX_US         2000
#define RAMPA_US_TICK      5            /* barrido lento: 5 us por tick de 10 ms = 500 us/s */
#define CONTROL_MS         10           /* periodo de la tarea de control (servos) */
#define VAIVEN_PAUSA_S     3            /* parada en cada extremo del barrido */

/* Mapa medido de los servos (fase 8, 05/10/2026): us = base + k * theta(deg) */
static const float SERVO_BASE_US[2]       = { 1488.8f, 1494.5f };
static const float SERVO_US_POR_GRADO[2]  = { 10.21f, 10.14f };
#define SERVO_THETA_EXTREMO 40.0f       /* el recorrido calibrado (|theta| <= 40) */

/* ------------------------------- IMU BNO085 ------------------------------ */
#define IMU_SPI_HOST     SPI2_HOST
#define IMU_SCK_GPIO     GPIO_NUM_12   /* amarillo */
#define IMU_MISO_GPIO    GPIO_NUM_11   /* verde  */
#define IMU_MOSI_GPIO    GPIO_NUM_13   /* azul   */
#define IMU_CS_GPIO      GPIO_NUM_10   /* blanco */
#define IMU_INT_GPIO     GPIO_NUM_14   /* negro (H_INTN) */
#define IMU_RST_GPIO     GPIO_NUM_9    /* rojo  (NRST) */
#define IMU_SPI_CLOCK_HZ (3000 * 1000) /* el techo del componente (BNO08X_SPI_MAX_CLOCK_HZ) */
#define IMU_RV_PERIOD_US (10000)       /* vector de rotacion a 100 Hz */
#define IMU_RV_RATE_HZ   (1000000 / IMU_RV_PERIOD_US)
#define IMU_ESPERA_PRIMER_US (5000000) /* 5 s para el primer informe */

/* --------------------------- Divisor de bateria --------------------------- */
#define BAT_RATIO       4.0215f         /* (R10 + R9) / R9 medido en circuito (fase 4) */
#define BAT_CH          ADC_CHANNEL_0   /* GPIO1 = ADC1_CH0 */
#define BAT_ATTEN       ADC_ATTEN_DB_12
#define ADC_MUESTRAS    32              /* promedio por linea (como la fase 4) */
#define ADC_RAW_MAX     4095
#define ADC_TECHO_MV    3100            /* datasheet ESP32-S3, atenuacion 12 dB */
#define ADC_ERROR_MV    50

/* ------------------------------- Ritmos ---------------------------------- */
#define PERIODO_TECLADO_MS 10
#define PERIODO_INFORME_MS 1000
#define PASADAS_ENC_OTRO   10           /* fuera del lazo, los dos encoders cada 10 ms */
#define IGNORAR_TECLAS_MS  3000         /* lo que llegue antes se tira (eco del arranque) */
#define MAX_BYTES_LECTURA  2            /* mas bytes en 10 ms = rafaga de eco */
#define VIGILANTE_MS       5000         /* pruebas de 0x36 y 0x3A en los dos buses */
#define VIGILANTE_TIMEOUT_MS 20

/* --------------------------- Ensayo de 10 min ---------------------------- */
#define ENSAYO_S           600          /* 10 minutos: el criterio del plan */
#define PASO_OBJ_S         5            /* cada 5 s, los dos motores cambian de extremo */
#define OBJ_AMPLITUD_RAD   (20.0f * (float)M_PI / 180.0f)   /* +-20 grados */

#define RAD_A_GRADOS       (180.0f / (float)M_PI)

/* --------------------- Consola para los mensajes de la libreria ---------- */
/* SimpleFOCDebug escribe en un objeto Print; el Serial del puerto es la UART0,
 * que aqui no se mira (la consola es el USB nativo). */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { return fwrite(b, 1, n, stdout); }
};
static ConsolaUSB consola;

/* ------------------ AS5600 que no confunde un fallo con un angulo -------- */
/* Ademas de lo de la fase 10 (devolver el ultimo angulo bueno y contar el
 * fallo), MIDE lo que dura la lectura I2C: es el trozo que hay que desglosar
 * para saber en que se van los 1,13 ms del lazo. Solo la llama la tarea del
 * lazo (y el init, antes de arrancar las tareas). */
class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda) : AS5600(p, scl, sda) {}

    float getSensorAngle() override
    {
        const int64_t t0 = esp_timer_get_time();
        const float a = AS5600::getSensorAngle();
        const int64_t t1 = esp_timer_get_time();

        us_lectura = (uint32_t)(t1 - t0);
        lecturas   = lecturas + 1;

        if (a < 0.0f) {                    /* la clase devuelve -1 si falla el I2C */
            errores  = errores + 1;        /* sin ++: C++20 lo desaconseja en volatile */
            seguidos = seguidos + 1;
            return ultimo_angulo;          /* el ultimo bueno: no es un salto de vuelta */
        }
        seguidos = 0;
        ultimo_angulo = a;
        return a;
    }

    volatile uint32_t errores = 0;         /* fallos de I2C desde el arranque */
    volatile uint32_t seguidos = 0;        /* fallos seguidos (para el corte) */
    volatile uint32_t lecturas = 0;        /* lecturas buenas+fallidas desde el arranque */
    volatile uint32_t us_lectura = 0;      /* lo que duro LA ULTIMA lectura (us) */

private:
    float ultimo_angulo = 0.0f;
};

/* --------------------- Drivers, motores y encoders ----------------------- */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },   /* IN1 7, IN2 6, IN3 5, EN 4 (continuidad 06/10/2026) */
    { "FOC2", 18, 17, 16, 15, 1 },   /* IN1 18, IN2 17, IN3 16, EN 15 */
};

static BLDCDriver3PWM driver1(7, 6, 5, 4);       /* (IN1, IN2, IN3, EN) */
static BLDCDriver3PWM driver2(18, 17, 16, 15);
static BLDCMotor      motor1(PARES_POLOS);       /* sin R de fase: Uq = salida del PID */
static BLDCMotor      motor2(PARES_POLOS);
/* OJO: el constructor del AS5600 es (puerto, SCL, SDA) */
static AS5600Seguro   enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42);
static AS5600Seguro   enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Seguro   *const ENC[2] = { &enc1, &enc2 };

/* -------------------------------- Servos --------------------------------- */
typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};

typedef enum { SERVO_PARADO = 0, SERVO_LENTO, SERVO_RAPIDO } servo_modo_t;

typedef struct {
    bool     activo;            /* recibe pulsos */
    servo_modo_t modo;          /* que hace el barrido */
    int      objetivo_us;       /* a donde se le ha mandado ir */
    int      actual_us;         /* lo que esta saliendo (avanza con la rampa) */
    uint32_t duty;              /* cuentas LEDC que estan saliendo (0 = sin pulso) */
    uint32_t err_ledc;          /* llamadas al LEDC con error desde el arranque */
    int      extremo;           /* 0 = theta -40, 1 = theta +40 (barrido) */
    int      espera_ms;         /* ms que lleva parado en el extremo */
} servo_est_t;

static servo_est_t SERVO_EST[2];       /* lo ESCRIBE el lazo (ordenes) y lo
                                        * lee/escribe el tick de control de los
                                        * servos (tarea de informe): son
                                        * palabras de 32 bits, atomicas en el
                                        * Xtensa, y un valor viejo dura un tick
                                        * de 10 ms. */
static bool        g_ledc_ok = false;

/* ---------------------------------------------------------------- Estado -- */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_ARRANCANDO, EST_LAZO } estado_t;
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "ARRANCANDO", "LAZO" };

static volatile int  g_estado = EST_REPOSO;
static volatile int  g_escalon = ESCALON_ARRANQUE;
static volatile int  g_p_idx = 0;
static volatile int  g_periodo = PERIODO_INICIAL;   /* indice en PERIODO_MS */
static volatile int  g_obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
static volatile int  g_pico_queda_s = 0;
static volatile uint32_t g_cortes = 0;
static volatile int  g_ensayo = 0;                  /* 1 = ensayo de 10 min en marcha */
static volatile int64_t g_ensayo_t0_us = 0;
static volatile int64_t g_ensayo_fin_us = 0;

/* Datos del arranque de produccion (lo que se anota a mano) */
typedef struct {
    volatile int hecha;          /* 0 nunca, 1 bien, -1 fallo */
    volatile int ms_init;        /* lo que duro motor.init() */
    volatile int ms_initfoc;     /* lo que duro motor.initFOC() */
    volatile int sentido;        /* motor.sensor_direction aplicado */
    volatile float cero;         /* motor.zero_electric_angle aplicado */
} prod_t;
static prod_t PROD[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };

/* Posicion (rad de eje, con el sentido ya calibrado) al cerrar el lazo */
static float g_base[2] = { 0.0f, 0.0f };

/* ------------------------------ Ordenes y avisos ------------------------- */
typedef enum {
    ORD_ARMAR, ORD_ARRANCAR, ORD_OBJ, ORD_SUBIR, ORD_BAJAR, ORD_PERIODO, ORD_ENSAYO,
    ORD_SERVO_ENGANCHAR, ORD_SERVO_LENTO, ORD_SERVO_RAPIDO, ORD_VIGILANTE, ORD_ESCANEAR,
    ORD_P_BAJA, ORD_P_SUBE, ORD_PARAR
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_ARRANCANDO, AV_ARRANQUE_FIN, AV_LAZO, AV_PARA,
    AV_UQ, AV_OBJ, AV_PERIODO, AV_ENSAYO, AV_ENSAYO_FIN, AV_PICO_FIN, AV_CORTE, AV_RECHAZO,
    AV_SERVO, AV_ESCANEO, AV_VIGILANTE, AV_P
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_EN_MARCHA, RZ_YA_ARMADO, RZ_NO_LAZO, RZ_TECHO, RZ_SUELO,
    RZ_SIN_PRODUCCION, RZ_P_TECHO, RZ_P_SUELO, RZ_ENSAYO
} rechazo_t;

typedef enum { CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C, CORTE_PASADA } corte_t;

typedef struct {
    uint8_t cod;      /* aviso_cod_t */
    int8_t  motor;    /* 0 / 1 / -1 */
    uint8_t motivo;   /* rechazo_t, corte_t, o mascara de fallos */
    float   valor;
} aviso_t;

static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

/* --------------------- Desglose del tiempo de la pasada ------------------ */
/* Todo en microsegundos. Lo ESCRIBE la tarea del lazo, lo LEE la de informe
 * (siempre dentro de mux_lazo). i2c* se mide dentro de AS5600Seguro: es el
 * trozo de loopFOC() que es lectura del sensor; lf* es el loopFOC() completo
 * (calculo + lectura); mv* es el move(); resto es lo que queda de la pasada
 * (cola de ordenes, cortes, contadores). */
typedef struct {
    uint32_t n;                        /* pasadas de la ventana */
    uint32_t dt_max;                   /* mayor separacion entre dos pasadas */
    uint32_t calc_max, calc_sum;       /* pasada completa */
    uint32_t i2c_max[2], i2c_sum[2];
    uint32_t lf_max[2],  lf_sum[2];
    uint32_t mv_max[2],  mv_sum[2];
    uint32_t resto_max, resto_sum;
    uint32_t sobre_T, sobre_08T;       /* pasadas que no caben en el periodo / en 0,8T */
    uint32_t pasada_larga;             /* pasadas de mas de CORTE_PASADA_US */
} vent_t;

static portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
static vent_t VENT;                    /* ventana en curso */

/* Acumulado del peor caso POR PERIODO (el que se cita en el plan). Lo escribe
 * la tarea del lazo; lo lee la de informe dentro del mismo mux. */
typedef struct {
    int      periodo_ms;
    uint32_t n;
    uint32_t calc_max;
    uint32_t i2c_max[2], lf_max[2], mv_max[2], resto_max;
    uint32_t dt_max;
    uint32_t sobre_T, sobre_08T;
} acum_t;
static acum_t AC[N_PERIODOS] = {
    { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
};

/* ------------------------------- IMU ------------------------------------- */
typedef struct {
    uint32_t rv_total;          /* informes de rotacion desde el arranque */
    uint32_t huecos;            /* saltos del numero de secuencia */
    uint32_t bad_sn_total;      /* eventos SHTP_BAD_SN (6) del transporte */
    uint32_t bad_sn_tras_1o;    /* los mismos, contados DESPUES del 1er informe */
    bool     primer_informe;
    uint32_t sin_flancos_1s;    /* veces que H_INTN no dio un flanco en 1 s */
    uint32_t lat_max_us, lat_sum_us, lat_n;
    uint32_t lecturas;          /* llamadas a sh2_service() desde el arranque */
} imu_est_t;
static portMUX_TYPE mux_imu = portMUX_INITIALIZER_UNLOCKED;
static imu_est_t IMU;
static volatile bool g_imu_lista = false;

/* ------------------------------- Divisor --------------------------------- */
static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;      /* NULL = sin calibracion de fabrica */

typedef struct {
    float v;            /* tension de bateria en V, o NAN si saturada/error */
    int   mv_pin;
    int   raw_medio, raw_min, raw_max;
    int   n_ok;
    bool  sat_raw, sat_techo, error;
} bat_lectura_t;

/* ------------------------------- Vigilante ------------------------------- */
static volatile int      g_vigilante = 1;
static volatile uint32_t g_vig_tandas = 0;      /* rondas hechas */
static volatile uint32_t g_vig_0x36[2] = { 0, 0 };
static volatile uint32_t g_vig_0x3a[2] = { 0, 0 };
static volatile uint32_t g_vig_err[2] = { 0, 0 };
static i2c_master_bus_handle_t g_bus_master[2] = { NULL, NULL };
static i2c_bus_handle_t        g_bus_legacy[2] = { NULL, NULL };

/* ------------------------------- Teclado --------------------------------- */
static bool     g_teclado_ok = false;
static uint32_t g_teclas = 0, g_descartados = 0, g_marcas = 0;

/* ---------------------------- Contadores del banco ----------------------- */
static uint32_t g_pasadas_total = 0;
static float    g_bat_min = 99.0f, g_bat_max = 0.0f;
static int      g_pin_max_mv = 0;
static uint32_t g_bat_sat = 0, g_bat_err = 0;
static uint32_t g_aviso_bat = 0;

/* ========================= Utilidades ==================================== */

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

static const char *texto_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:     return "error de posicion de mas de media vuelta (sentido o cero mal?)";
    case CORTE_VELOCIDAD: return "velocidad por encima de 20 rad/s durante 100 ms (EMBALADO)";
    case CORTE_I2C:       return "lecturas I2C fallidas seguidas en el encoder de ese motor";
    case CORTE_PASADA:    return "PASADA LARGA: el lazo se ha quedado bloqueado (lectura I2C)";
    default:              return "?";
    }
}

static const char *texto_rechazo(uint8_t m)
{
    switch (m) {
    case RZ_NO_ARMADO:       return "no esta armado: pulsa i primero";
    case RZ_EN_MARCHA:       return "hay motores en marcha o arrancando: para con ESPACIO";
    case RZ_YA_ARMADO:       return "ya estaba armado";
    case RZ_NO_LAZO:         return "el lazo no esta cerrado: pulsa g";
    case RZ_TECHO:           return "ya esta en el escalon mas alto (4,2 V, limite de pico)";
    case RZ_SUELO:           return "ya esta en el escalon mas bajo (2,0 V)";
    case RZ_SIN_PRODUCCION:  return "el arranque de produccion no ha salido bien: trae el volcado";
    case RZ_P_TECHO:         return "la P ya esta en el valor del test oficial (0,9)";
    case RZ_P_SUELO:         return "la P ya esta en el escalon mas bajo (0,15)";
    case RZ_ENSAYO:          return "el ensayo de 10 min esta en marcha: paralo con ESPACIO";
    default:                 return "?";
    }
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

/* Limite de Uq en lazo cerrado: hay que tocar LOS DOS (trampa c de la cabecera) */
static void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;
}

static void parar_todo(void)
{
    motor1.disable();      /* PWM a 0 y EN a 0 (BLDCMotor.cpp:103-111) */
    motor2.disable();
    g_pico_queda_s = 0;
}

/* ===================== TAREA DEL LAZO (nucleo 0) ========================= */

static int g_vel_alta_ms[2] = { 0, 0 };

/* Corte automatico: deshabilita los dos, vuelve a ARMADO y lo dice. */
static void cortar(int m, corte_t motivo, float valor)
{
    parar_todo();
    g_ensayo = 0;
    g_estado = EST_ARMADO;
    g_cortes = g_cortes + 1;
    avisar(AV_CORTE, m, (uint8_t)motivo, valor);
}

/* Arranque de produccion: initFOC(cero, sentido) con lo medido en la fase 10.
 * NO se busca el sentido ni el cero: la libreria imprime "Skip" y no mueve el
 * motor. init() SI habilita el driver (trampa a), por eso se llama aqui y no
 * al armar. */
static void arrancar_produccion(void)
{
    g_estado = EST_ARRANCANDO;
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);   /* antes de init() (trampa c) */
        m->voltage_sensor_align = V_ALINEACION;

        const int64_t t0 = esp_timer_get_time();
        m->init();                                       /* 1 s de esperas + habilita el driver */
        const int64_t t1 = esp_timer_get_time();
        const int ok = m->initFOC(ZERO_ELECTRICO[i], SENTIDO_PRODUCCION);
        const int64_t t2 = esp_timer_get_time();

        PROD[i].hecha     = ok ? 1 : -1;
        PROD[i].ms_init   = (int)((t1 - t0) / 1000);
        PROD[i].ms_initfoc = (int)((t2 - t1) / 1000);
        PROD[i].sentido   = m->sensor_direction;
        PROD[i].cero      = m->zero_electric_angle;
    }
    if (PROD[0].hecha == 1 && PROD[1].hecha == 1) {
        /* Objetivo = donde esta cada eje AHORA (sin salto) y los dos habilitados */
        for (int i = 0; i < 2; i++) {
            ENC[i]->update();
            g_base[i] = MOT[i]->shaftAngle();
            MOT[i]->target = g_base[i];
            MOT[i]->PID_velocity.reset();
            MOT[i]->P_angle.reset();
            ENC[i]->seguidos = 0;
            MOT[i]->enable();                            /* EN arriba, PWM a 0 */
        }
        g_escalon = ESCALON_ARRANQUE;
        g_obj_20 = 0;
        g_vel_alta_ms[0] = g_vel_alta_ms[1] = 0;
        g_estado = EST_LAZO;
        avisar(AV_LAZO, -1, 0, 0.0f);
    } else {
        parar_todo();
        g_estado = EST_ARMADO;
        avisar(AV_ARRANQUE_FIN, -1, (uint8_t)((PROD[0].hecha != 1) | ((PROD[1].hecha != 1) << 1)), 0.0f);
    }
}

static void aplicar_orden(orden_t o, int64_t *t_pico_us)
{
    const int est = g_estado;

    switch (o) {
    case ORD_ARMAR: {
        if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_YA_ARMADO, 0); break; }
        uint8_t fallos = 0;
        for (int i = 0; i < 2; i++) {
            /* 1) latch de salida de EN a 0 ANTES de que el pin sea salida. */
            gpio_set_level((gpio_num_t)FOC[i].en, 0);
            DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
            DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
            /* 2) MCPWM en su grupo (cada motor un grupo: la S3 tiene dos). */
            if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) {
                fallos |= (uint8_t)(1u << i);
            }
            /* 3) deshabilitado: PWM a 0 y EN a 0. */
            DRV[i]->disable();
            BLDCMotor *m = MOT[i];
            m->linkDriver(DRV[i]);
            m->linkSensor(ENC[i]);                       /* ENC1 -> motor 1, ENC2 -> motor 2 */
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
            fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);
            m->useMonitoring(consola);   /* solo para los mensajes "MOT: ..." */
        }
        if (fallos == 0) {
            g_estado = EST_ARMADO;
            avisar(AV_ARMADO, -1, 0, 0);
        } else {
            avisar(AV_ARMADO_FALLO, -1, fallos, 0);
        }
        break;
    }

    case ORD_ARRANCAR:
        if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO)  { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        avisar(AV_ARRANCANDO, -1, 0, 0);
        arrancar_produccion();
        break;

    case ORD_OBJ:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_ensayo)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); break; }
        g_obj_20 = !g_obj_20;
        for (int i = 0; i < 2; i++) {
            MOT[i]->target = g_base[i] + (g_obj_20 ? OBJ_AMPLITUD_RAD : 0.0f);
        }
        avisar(AV_OBJ, -1, 0, 0);
        break;

    case ORD_SUBIR:
    case ORD_BAJAR: {
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        const int e = g_escalon + (o == ORD_SUBIR ? 1 : -1);
        if (e >= N_ESCALONES) { avisar(AV_RECHAZO, -1, RZ_TECHO, 0); break; }
        if (e < 0)            { avisar(AV_RECHAZO, -1, RZ_SUELO, 0); break; }
        g_escalon = e;
        fijar_uq_max(MOT[0], UQ_ESCALON[e]);
        fijar_uq_max(MOT[1], UQ_ESCALON[e]);
        if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
        else                      g_pico_queda_s = 0;
        avisar(AV_UQ, -1, 0, 0);
        break;
    }

    case ORD_PERIODO:
        if (est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        g_periodo = (g_periodo + 1) % N_PERIODOS;
        avisar(AV_PERIODO, -1, 0, 0);
        break;

    case ORD_ENSAYO:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_ensayo)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); break; }
        g_ensayo_t0_us  = esp_timer_get_time();
        g_ensayo_fin_us = g_ensayo_t0_us + (int64_t)ENSAYO_S * 1000000;
        g_ensayo = 1;
        g_obj_20 = 0;
        for (int i = 0; i < 2; i++) MOT[i]->target = g_base[i];
        /* Los servos, si estan enganchados, pasan a barrido lento: el ensayo es
         * "todo a la vez" y asi la carga del buck de servo tambien entra. */
        for (int i = 0; i < 2; i++) if (SERVO_EST[i].activo) SERVO_EST[i].modo = SERVO_LENTO;
        avisar(AV_ENSAYO, -1, 0, (float)ENSAYO_S);
        break;

    case ORD_SERVO_ENGANCHAR:
    case ORD_SERVO_LENTO:
    case ORD_SERVO_RAPIDO:
        if (o == ORD_SERVO_ENGANCHAR) {
            for (int i = 0; i < 2; i++) {
                SERVO_EST[i].activo   = !SERVO_EST[i].activo;
                if (SERVO_EST[i].activo) {
                    /* Enganchar es IR AL NEUTRO, no subir la rampa desde 0: un
                     * pulso por debajo de 500 us esta fuera del datasheet. El
                     * servo va al neutro a su propia velocidad (aviso del plan). */
                    SERVO_EST[i].objetivo_us = SERVO_NEUTRO_US;
                    SERVO_EST[i].actual_us   = SERVO_NEUTRO_US;
                    SERVO_EST[i].espera_ms   = 0;
                } else {
                    SERVO_EST[i].modo = SERVO_PARADO;
                }
            }
        } else {
            const servo_modo_t modo = (o == ORD_SERVO_LENTO) ? SERVO_LENTO : SERVO_RAPIDO;
            for (int i = 0; i < 2; i++) {
                if (!SERVO_EST[i].activo) {          /* encender y enganchar de una vez */
                    SERVO_EST[i].activo      = true;
                    SERVO_EST[i].objetivo_us = SERVO_NEUTRO_US;
                    SERVO_EST[i].actual_us   = SERVO_NEUTRO_US;
                }
                SERVO_EST[i].modo = (SERVO_EST[i].modo == modo) ? SERVO_PARADO : modo;
                SERVO_EST[i].espera_ms = 0;
            }
        }
        avisar(AV_SERVO, -1, 0, 0);
        break;

    case ORD_VIGILANTE:
        g_vigilante = !g_vigilante;
        avisar(AV_VIGILANTE, -1, 0, 0);
        break;

    case ORD_ESCANEAR:
        if (est != EST_ARMADO && est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        avisar(AV_ESCANEO, -1, 0, 0);     /* el barrido lo hace la tarea del informe */
        break;

    case ORD_P_BAJA:
    case ORD_P_SUBE: {
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        const int k = g_p_idx + (o == ORD_P_BAJA ? 1 : -1);
        if (k >= N_P_VEL) { avisar(AV_RECHAZO, -1, RZ_P_SUELO, 0); break; }
        if (k < 0)        { avisar(AV_RECHAZO, -1, RZ_P_TECHO, 0); break; }
        g_p_idx = k;
        motor1.PID_velocity.P = P_VEL_ESCALON[k];
        motor2.PID_velocity.P = P_VEL_ESCALON[k];
        avisar(AV_P, -1, 0, 0);
        break;
    }

    case ORD_PARAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        parar_todo();
        g_ensayo = 0;
        for (int i = 0; i < 2; i++) { SERVO_EST[i].activo = false; SERVO_EST[i].modo = SERVO_PARADO; }
        g_estado = EST_ARMADO;
        avisar(AV_PARA, -1, 0, 0);
        break;
    }
}

static void tarea_lazo(void *arg)
{
    (void)arg;
    int64_t t_prev = esp_timer_get_time();
    int64_t t_pico_us = 0;

    for (;;) {
        /* ---- Ordenes del teclado. Se mide cuanto tardan: el arranque de
         * produccion son ~2 s de esperas de la libreria y un barrido I2C ~13 ms
         * por bus, y esa pasada NO puede entrar en el desglose (falsearia el
         * peor caso y el dt). ---- */
        const int64_t t_ord0 = esp_timer_get_time();
        orden_t o;
        while (xQueueReceive(q_orden, &o, 0) == pdTRUE) {
            aplicar_orden(o, &t_pico_us);
        }
        const int64_t t0 = esp_timer_get_time();
        const bool orden_larga = (t0 - t_ord0) > 5000;
        if (orden_larga) t_prev = t0;

        /* En que estado corre ESTA pasada (los cortes pueden cambiarlo a mitad) */
        const bool en_lazo = (g_estado == EST_LAZO);
        uint32_t lf[2] = { 0, 0 }, mv[2] = { 0, 0 }, i2c[2] = { 0, 0 };
        uint32_t pasada_larga = 0;

        if (en_lazo) {
            /* Objetivo del ensayo: los dos motores cambian de extremo a la vez
             * cada PASO_OBJ_S (arranques e inversiones, que es lo que mira el
             * criterio del riel). */
            if (g_ensayo) {
                const int fase = (int)((t0 - g_ensayo_t0_us) / ((int64_t)PASO_OBJ_S * 1000000));
                const bool alto = (fase & 1) != 0;
                for (int i = 0; i < 2; i++) {
                    MOT[i]->target = g_base[i] + (alto ? OBJ_AMPLITUD_RAD : 0.0f);
                }
            }

            /* ---- EL DESGLOSE: cada trozo con sus marcas de esp_timer ---- */
            for (int i = 0; i < 2; i++) {
                const int64_t a = esp_timer_get_time();
                MOT[i]->loopFOC();                        /* lectura I2C + calculo + Uq */
                const int64_t b = esp_timer_get_time();
                MOT[i]->move();                           /* lazo de posicion y de velocidad */
                const int64_t c = esp_timer_get_time();
                lf[i]  = (uint32_t)(b - a);
                mv[i]  = (uint32_t)(c - b);
                i2c[i] = ENC[i]->us_lectura;              /* lo que duro la lectura, por dentro */
            }

            /* ---- Cortes automaticos (ver la cabecera) ---- */
            for (int i = 0; i < 2 && g_estado == EST_LAZO; i++) {
                BLDCMotor *m = MOT[i];
                const float err = m->target - m->shaft_angle;
                if (fabsf(err) > CORTE_ERR_RAD) {
                    cortar(i, CORTE_ERROR, err * RAD_A_GRADOS);
                } else if (ENC[i]->seguidos >= CORTE_I2C_SEGUIDAS) {
                    cortar(i, CORTE_I2C, (float)ENC[i]->seguidos);
                } else {
                    if (fabsf(m->shaft_velocity) > CORTE_VEL_RAD_S) g_vel_alta_ms[i]++;
                    else                                            g_vel_alta_ms[i] = 0;
                    if (g_vel_alta_ms[i] >= CORTE_VEL_MS) cortar(i, CORTE_VELOCIDAD, m->shaft_velocity);
                }
            }

            /* ---- Pico de 4,2 V: vuelve solo a 2,8 V ---- */
            if (g_estado == EST_LAZO && g_escalon == N_ESCALONES - 1) {
                const int64_t queda_us = (int64_t)T_PICO_MS * 1000 - (t0 - t_pico_us);
                if (queda_us <= 0) {
                    g_escalon = ESCALON_CONTINUO;
                    fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
                    fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
                    g_pico_queda_s = 0;
                    avisar(AV_PICO_FIN, -1, 0, 0);
                } else {
                    g_pico_queda_s = (int)((queda_us + 999999) / 1000000);
                }
            }
        } else if ((g_pasadas_total % PASADAS_ENC_OTRO) == 0) {
            /* Fuera del lazo, los dos encoders cada 10 ms: instrumento y prueba
             * de que los dos buses siguen vivos. NO se hace dentro del lazo: en
             * la fase 10 esa lectura extra era parte del pico de 1,13 ms. */
            enc1.update();
            enc2.update();
        }
        const int64_t t1 = esp_timer_get_time();

        const uint32_t calc = (uint32_t)(t1 - t0);
        const uint32_t dt   = (uint32_t)(t0 - t_prev);
        const uint32_t periodo_us = (uint32_t)PERIODO_MS[g_periodo] * 1000u;
        t_prev = t0;
        g_pasadas_total++;

        if (calc > CORTE_PASADA_US) pasada_larga = 1;

        /* ---- Contabilidad del desglose: ventana en curso y acumulado del
         * periodo. Solo cuentan las pasadas DEL LAZO (las de ARMADO no son el
         * ritmo que se cita) y no las de una orden larga. ---- */
        if (!orden_larga && en_lazo) {
            const uint32_t suma_trozos = lf[0] + mv[0] + lf[1] + mv[1];
            const uint32_t resto = (calc > suma_trozos) ? (calc - suma_trozos) : 0;
            portENTER_CRITICAL(&mux_lazo);
            VENT.n++;
            if (dt > VENT.dt_max) VENT.dt_max = dt;
            VENT.calc_sum += calc;
            if (calc > VENT.calc_max) VENT.calc_max = calc;
            VENT.resto_sum += resto;
            if (resto > VENT.resto_max) VENT.resto_max = resto;
            for (int i = 0; i < 2; i++) {
                VENT.lf_sum[i] += lf[i];
                if (lf[i] > VENT.lf_max[i]) VENT.lf_max[i] = lf[i];
                VENT.mv_sum[i] += mv[i];
                if (mv[i] > VENT.mv_max[i]) VENT.mv_max[i] = mv[i];
                VENT.i2c_sum[i] += i2c[i];
                if (i2c[i] > VENT.i2c_max[i]) VENT.i2c_max[i] = i2c[i];
            }
            if (calc > periodo_us)                           VENT.sobre_T++;
            if (calc > (uint32_t)(MARGEN_CABE * periodo_us)) VENT.sobre_08T++;
            VENT.pasada_larga += pasada_larga;

            acum_t *ac = &AC[g_periodo];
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
            portEXIT_CRITICAL(&mux_lazo);
        }

        /* La pasada larga se corta FUERA del mux y fuera de la contabilidad
         * (cortar() avisa por la cola). */
        if (pasada_larga && g_estado == EST_LAZO) {
            cortar(-1, CORTE_PASADA, (float)calc);
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS[g_periodo]));
    }
}

/* ====================== TAREA DE LA IMU (nucleo 1) ====================== */

static void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    switch (pEvent->eventId) {
    case SH2_RESET:
        ESP_LOGW(TAG, "IMU: el modulo ha anunciado su reset ('reset complete', canal 1)");
        break;
    case SH2_SHTP_EVENT:
        portENTER_CRITICAL(&mux_imu);
        if (pEvent->shtpEvent == SHTP_BAD_SN) {
            IMU.bad_sn_total++;
            if (IMU.primer_informe) IMU.bad_sn_tras_1o++;
        }
        portEXIT_CRITICAL(&mux_imu);
        ESP_LOGW(TAG, "IMU: evento de transporte SHTP %u", (unsigned)pEvent->shtpEvent);
        break;
    default:
        break;
    }
}

static void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t v;
    if (sh2_decodeSensorEvent(&v, pEvent) != SH2_OK) return;
    if (v.sensorId != SH2_ROTATION_VECTOR) return;

    static uint8_t last_seq = 0;
    static bool    seq_ok   = false;
    portENTER_CRITICAL(&mux_imu);
    if (seq_ok && (uint8_t)(v.sequence - last_seq) != 1) IMU.huecos++;
    last_seq = v.sequence;
    seq_ok   = true;
    IMU.rv_total++;
    IMU.primer_informe = true;
    portEXIT_CRITICAL(&mux_imu);
}

static void drain_pending_reports(void)
{
    /* Latencia de atencion de H_INTN: del flanco a empezar a vaciar (datasheet
     * 1.2.4.1: ~10 ms). H_INTN se libera en cuanto el modulo ve CS, asi que tras
     * una lectura puede volver a bajar: de ahi el bucle. */
    const uint32_t lat = (uint32_t)esp_timer_get_time() - bno08x_hal_spi_last_edge_us();
    if (lat < 0x7FFFFFFF) {
        portENTER_CRITICAL(&mux_imu);
        if (lat > IMU.lat_max_us) IMU.lat_max_us = lat;
        IMU.lat_sum_us += lat;
        IMU.lat_n++;
        IMU.lecturas++;
        portEXIT_CRITICAL(&mux_imu);
    }

    int guard = 0;
    while (gpio_get_level(IMU_INT_GPIO) == 0 && guard++ < 32) {
        sh2_service();
    }
    sh2_service();
}

static void tarea_imu(void *arg)
{
    (void)arg;
    bno08x_hal_spi_set_int_task(xTaskGetCurrentTaskHandle());
    drain_pending_reports();

    while (true) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) == 0) {
            portENTER_CRITICAL(&mux_imu);
            IMU.sin_flancos_1s++;
            portEXIT_CRITICAL(&mux_imu);
            ESP_LOGW(TAG, "IMU: 1 s sin flanco en H_INTN (¿sensor parado o interrupcion perdida?)");
        }
        drain_pending_reports();
    }
}

/* ======================== Ventilante (vigilante I2C) ====================== */

/* Prueba de las direcciones 0x36 (los encoders) y 0x3A (el [DATO PENDIENTE] n.
 * 10) en los DOS buses, con los motores girando: es el ensayo critico de ruido
 * de esta fase. Se hace con i2c_master_probe sobre el bus que ya abrio la clase
 * AS5600, asi que NO se crea ni se reconfigura nada. */
static void vigilante_tanda(void)
{
    for (int b = 0; b < 2; b++) {
        i2c_master_bus_handle_t h = g_bus_master[b];
        if (h == NULL) { g_vig_err[b] = g_vig_err[b] + 1; continue; }
        if (i2c_master_probe(h, 0x36, pdMS_TO_TICKS(VIGILANTE_TIMEOUT_MS)) == ESP_OK) g_vig_0x36[b] = g_vig_0x36[b] + 1;
        /* Un NACK de 0x3A es lo NORMAL (no hay nadie en esa direccion): lo que
         * se vigila es que ALGUNA VEZ conteste. */
        if (i2c_master_probe(h, 0x3A, pdMS_TO_TICKS(VIGILANTE_TIMEOUT_MS)) == ESP_OK) {
            g_vig_0x3a[b] = g_vig_0x3a[b] + 1;
            ESP_LOGE(TAG, "VIGILANTE: la direccion 0x3A HA CONTESTADO en el bus %d (ENC%d). "
                          "Total 0x3A: %" PRIu32 " en ENC1, %" PRIu32 " en ENC2. "
                          "Anota el instante y trae este volcado ([DATO PENDIENTE] n. 10)",
                     b, b + 1, g_vig_0x3a[0], g_vig_0x3a[1]);
        }
    }
    g_vig_tandas = g_vig_tandas + 1;
}

static void tarea_vigilante(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VIGILANTE_MS));
        if (g_vigilante) vigilante_tanda();
    }
}

/* Barrido completo de los dos buses (la herramienta de la fase 5): se hace con
 * los motores parados, porque ocupa el bus ~13 ms por bus. */
static void escanear_buses(const char *quien)
{
    for (int b = 0; b < 2; b++) {
        if (g_bus_legacy[b] == NULL) { ESP_LOGE(TAG, "ESCANEO %s: bus %d sin handle", quien, b + 1); continue; }
        uint8_t buf[8] = { 0 };
        const uint8_t n = i2c_bus_scan(g_bus_legacy[b], buf, sizeof(buf));
        char txt[64] = "";
        for (uint8_t k = 0; k < n && k < sizeof(buf); k++) {
            char uno[12];
            snprintf(uno, sizeof(uno), " 0x%02X", buf[k]);
            strncat(txt, uno, sizeof(txt) - strlen(txt) - 1);
        }
        ESP_LOGI(TAG, "ESCANEO %s bus %d (ENC%d): %u dispositivo(s)%s | esperado: 0x36 y nada mas",
                 quien, b, b + 1, (unsigned)n, n ? txt : " (ninguno)");
    }
}

/* ===================== TAREA DE INFORME Y TECLADO (nucleo 1) ============== */

/* ---- Servos ---- */
static uint32_t us_a_duty(int us)      { return (uint32_t)lroundf((float)us * SERVO_CUENTAS / SERVO_PERIODO_US); }
static float    duty_a_us(uint32_t d)  { return (float)d * SERVO_PERIODO_US / SERVO_CUENTAS; }

static int servo_us_para_theta(int i, float theta_grados)
{
    int us = (int)lroundf(SERVO_BASE_US[i] + SERVO_US_POR_GRADO[i] * theta_grados);
    if (us < LIM_MIN_US) us = LIM_MIN_US;
    if (us > LIM_MAX_US) us = LIM_MAX_US;
    return us;
}

static bool servo_ledc_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = SERVO_MODO;
    t.duty_resolution = SERVO_RES;
    t.timer_num       = SERVO_TIMER;
    t.freq_hz         = SERVO_FREQ_HZ;
    t.clk_cfg         = LEDC_USE_APB_CLK;
    esp_err_t r = ledc_timer_config(&t);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config ha fallado (%s): 300 Hz con 14 bits no caben", esp_err_to_name(r));
        return false;
    }
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num   = SERVO[i].gpio;
        c.speed_mode = SERVO_MODO;
        c.channel    = SERVO[i].canal;
        c.timer_sel  = SERVO_TIMER;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.duty       = 0;                    /* arranca SIN PULSOS */
        c.hpoint     = 0;
        r = ledc_channel_config(&c);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config de %s ha fallado (%s)", SERVO[i].nombre, esp_err_to_name(r));
            return false;
        }
    }
    return true;
}

static void servo_aplicar(int i)
{
    servo_est_t *e = &SERVO_EST[i];
    const uint32_t d = e->activo ? us_a_duty(e->actual_us) : 0;
    if (d == e->duty) return;
    if (ledc_set_duty(SERVO_MODO, SERVO[i].canal, d) != ESP_OK ||
        ledc_update_duty(SERVO_MODO, SERVO[i].canal) != ESP_OK) {
        e->err_ledc++;
        ESP_LOGE(TAG, "%s: el LEDC ha devuelto error al cambiar el pulso (errores %" PRIu32 ")",
                 SERVO[i].nombre, e->err_ledc);
        return;
    }
    e->duty = d;
}

/* Un tick de control de 10 ms: rampa del barrido lento, o salto directo en el
 * rapido. El LEDC sigue emitiendo a 300 Hz por su cuenta. */
static void servo_control_tick(void)
{
    for (int i = 0; i < 2; i++) {
        servo_est_t *e = &SERVO_EST[i];
        if (!e->activo) { servo_aplicar(i); continue; }

        if (e->modo != SERVO_PARADO) {
            e->espera_ms += CONTROL_MS;
            if (e->espera_ms >= VAIVEN_PAUSA_S * 1000) {
                e->espera_ms = 0;
                e->extremo = !e->extremo;
                e->objetivo_us = servo_us_para_theta(i, e->extremo ? SERVO_THETA_EXTREMO : -SERVO_THETA_EXTREMO);
            }
        }
        if (e->actual_us == e->objetivo_us) { servo_aplicar(i); continue; }

        if (e->modo == SERVO_RAPIDO) {
            e->actual_us = e->objetivo_us;         /* peor caso del buck */
        } else {
            const int paso = RAMPA_US_TICK;
            if (e->objetivo_us > e->actual_us) e->actual_us += (e->objetivo_us - e->actual_us > paso) ? paso : (e->objetivo_us - e->actual_us);
            else                               e->actual_us -= (e->actual_us - e->objetivo_us > paso) ? paso : (e->actual_us - e->objetivo_us);
        }
        servo_aplicar(i);
    }
}

/* ---- Divisor de bateria ---- */
static bool adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit = {};
    unit.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&unit, &s_adc) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo new_unit"); return false; }
    adc_oneshot_chan_cfg_t ch = {};
    ch.atten    = BAT_ATTEN;
    ch.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(s_adc, BAT_CH, &ch) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo config_channel"); return false; }
    adc_cali_curve_fitting_config_t cali = {};
    cali.unit_id  = ADC_UNIT_1;
    cali.chan     = BAT_CH;
    cali.atten    = BAT_ATTEN;
    cali.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali, &s_cali) != ESP_OK) {
        s_cali = NULL;      /* regla de tres aproximada; la leyenda lo dice */
        ESP_LOGW(TAG, "ADC: sin calibracion de fabrica (eFuse): la tension sale por regla de tres");
    }
    return true;
}

static float bat_volts(bat_lectura_t *l)
{
    long acc = 0;
    l->n_ok = 0; l->raw_min = ADC_RAW_MAX; l->raw_max = 0;
    l->sat_raw = l->sat_techo = l->error = false;
    l->raw_medio = 0; l->mv_pin = 0;

    for (int i = 0; i < ADC_MUESTRAS; i++) {
        int r = 0;
        if (adc_oneshot_read(s_adc, BAT_CH, &r) != ESP_OK) continue;
        acc += r; l->n_ok++;
        if (r < l->raw_min) l->raw_min = r;
        if (r > l->raw_max) l->raw_max = r;
        if (r >= ADC_RAW_MAX) l->sat_raw = true;
    }
    if (l->n_ok < ADC_MUESTRAS) { l->error = true; return NAN; }

    l->raw_medio = (int)((acc + l->n_ok / 2) / l->n_ok);
    int mv = 0;
    if (s_cali) {
        if (adc_cali_raw_to_voltage(s_cali, l->raw_medio, &mv) != ESP_OK) { l->error = true; return NAN; }
    } else {
        mv = l->raw_medio * ADC_TECHO_MV / ADC_RAW_MAX;
    }
    l->mv_pin = mv;
    if (mv >= ADC_TECHO_MV) l->sat_techo = true;
    if (l->sat_raw || l->sat_techo) return NAN;
    return (mv / 1000.0f) * BAT_RATIO;
}

/* ---- Copias de las ventanas (una sola vez por linea de informe) ---- */
static void recoger_ventana(vent_t *v, uint32_t *pasadas)
{
    portENTER_CRITICAL(&mux_lazo);
    *v = VENT;
    VENT.n = 0;
    VENT.dt_max = 0;
    VENT.calc_max = VENT.calc_sum = 0;
    VENT.resto_max = VENT.resto_sum = 0;
    VENT.sobre_T = VENT.sobre_08T = VENT.pasada_larga = 0;
    for (int i = 0; i < 2; i++) {
        VENT.i2c_max[i] = VENT.i2c_sum[i] = 0;
        VENT.lf_max[i] = VENT.lf_sum[i] = 0;
        VENT.mv_max[i] = VENT.mv_sum[i] = 0;
    }
    *pasadas = g_pasadas_total;
    portEXIT_CRITICAL(&mux_lazo);
}

static void recoger_imu(imu_est_t *d)
{
    portENTER_CRITICAL(&mux_imu);
    *d = IMU;
    IMU.lat_sum_us = 0;
    IMU.lat_n = 0;
    portEXIT_CRITICAL(&mux_imu);
}

/* ---- Resumen: la tabla por periodo y los contadores (lo que se cita) ---- */
static void resumen(const char *quien, uint32_t segundos)
{
    const esp_reset_reason_t motivo = esp_reset_reason();
    acum_t a[N_PERIODOS];
    uint32_t pasadas;
    portENTER_CRITICAL(&mux_lazo);
    memcpy(a, AC, sizeof(a));
    pasadas = g_pasadas_total;
    portEXIT_CRITICAL(&mux_lazo);

    ESP_LOGW(TAG, "================= RESUMEN %s =================", quien);
    ESP_LOGW(TAG, "duracion citada %" PRIu32 " s | pasadas del lazo desde el arranque %" PRIu32
                  " | periodo en vigor %d ms | Uq max %.1f V | P vel %.2f",
             segundos, pasadas, PERIODO_MS[g_periodo], (double)UQ_ESCALON[g_escalon],
             (double)P_VEL_ESCALON[g_p_idx]);
    ESP_LOGW(TAG, "criterio del lazo: cada pasada cabe si CALCULO <= 0,8 x periodo (0,8 = eleccion del procedimiento)");
    for (int k = 0; k < N_PERIODOS; k++) {
        const uint32_t T = (uint32_t)a[k].periodo_ms * 1000u;
        const float pct_T   = a[k].n ? (100.0f * a[k].sobre_T   / a[k].n) : 0.0f;
        const float pct_08T = a[k].n ? (100.0f * a[k].sobre_08T / a[k].n) : 0.0f;
        if (a[k].n == 0) {
            ESP_LOGW(TAG, "  periodo %d ms: sin datos (no se ha ensayado)", a[k].periodo_ms);
            continue;
        }
        ESP_LOGW(TAG, "  periodo %d ms (%u Hz): %" PRIu32 " pasadas | CALCULO max %" PRIu32 " us (%.0f %% de T) | "
                      "dt max %" PRIu32 " us | por trozos max: i2c1 %" PRIu32 " lf1 %" PRIu32 " mv1 %" PRIu32
                      " i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " resto %" PRIu32 " | "
                      "no caben: %" PRIu32 " (%.1f %%) sobre T, %" PRIu32 " (%.1f %%) sobre 0,8T",
                 a[k].periodo_ms, 1000 / a[k].periodo_ms, a[k].n, a[k].calc_max,
                 100.0f * a[k].calc_max / (float)T, a[k].dt_max, a[k].i2c_max[0], a[k].lf_max[0],
                 a[k].mv_max[0], a[k].i2c_max[1], a[k].lf_max[1], a[k].mv_max[1], a[k].resto_max,
                 a[k].sobre_T, pct_T, a[k].sobre_08T, pct_08T);
    }
    imu_est_t im;
    recoger_imu(&im);
    const uint32_t lat_med = (im.lat_n > 0) ? (im.lat_sum_us / im.lat_n) : 0;
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();
    ESP_LOGW(TAG, "IMU: %" PRIu32 " informes | huecos de secuencia %" PRIu32 " | tramas SPI %" PRIu32
                  " ok / %" PRIu32 " descartadas | BAD_SN %" PRIu32 " (%" PRIu32 " despues del 1er informe) | "
                  "latencia H_INTN max %" PRIu32 " us (media de la ultima ventana %" PRIu32 " us) | "
                  "sin flancos 1 s: %" PRIu32 " | escrituras %" PRIu32
                  " (aplazadas %" PRIu32 ", resets %" PRIu32 ")",
             im.rv_total, im.huecos, st->frames_ok, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_us, lat_med, im.sin_flancos_1s, st->writes_ok,
             st->writes_deferred, st->resets_for_write);
    ESP_LOGW(TAG, "encoders: ENC1 %" PRIu32 " lecturas, %" PRIu32 " fallos | ENC2 %" PRIu32 " lecturas, %" PRIu32
                  " fallos | barrido I2C: 0x36 visto %" PRIu32 "/%" PRIu32 " veces, 0x3A %" PRIu32 "/%" PRIu32
                  " (en %" PRIu32 " tandas de 5 s)",
             enc1.lecturas, enc1.errores, enc2.lecturas, enc2.errores,
             g_vig_0x36[0], g_vig_0x36[1], g_vig_0x3a[0], g_vig_0x3a[1], g_vig_tandas);
    ESP_LOGW(TAG, "bateria (divisor, ratio %.4f): min %.2f V, max %.2f V | pin max %d mV | lecturas saturadas %" PRIu32
                  " | errores %" PRIu32 " | avisos < %.1f V: %" PRIu32,
             (double)BAT_RATIO, (double)g_bat_min, (double)g_bat_max, g_pin_max_mv, g_bat_sat, g_bat_err,
             (double)AVISO_BAT_V, g_aviso_bat);
    ESP_LOGW(TAG, "servos: LEDC %s, f %" PRIu32 " Hz | S1 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32
                  ") | S2 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32 ") | %s",
             g_ledc_ok ? "OK" : "NO", g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             SERVO_EST[0].actual_us, SERVO_EST[0].duty, (double)duty_a_us(SERVO_EST[0].duty), SERVO_EST[0].err_ledc,
             SERVO_EST[1].actual_us, SERVO_EST[1].duty, (double)duty_a_us(SERVO_EST[1].duty), SERVO_EST[1].err_ledc,
             (SERVO_EST[0].activo || SERVO_EST[1].activo) ? "con pulsos" : "sin pulsos");
    ESP_LOGW(TAG, "cortes automaticos %" PRIu32 " | heap minimo %" PRIu32 " B | teclas %" PRIu32
                  " descartados %" PRIu32 " marcas %" PRIu32,
             g_cortes, esp_get_minimum_free_heap_size(), g_teclas, g_descartados, g_marcas);
    ESP_LOGW(TAG, "reset %d (%s) | uptime %" PRId64 " s | ESP-IDF %s",
             (int)motivo, nombre_reset(motivo), esp_timer_get_time() / 1000000, esp_get_idf_version());
    ESP_LOGW(TAG, "comprobaciones de riel (sustituyen al osciloscopio): si el campo reset de las lineas "
                  "hubiera cambiado a 9 (BROWNOUT), el riel bajo de 2,80 V +- 0,05 V (fase 3); "
                  "pulsa m y apunta el minimo que vea el multimetro en el pin 3V3 de la ESP32");
    ESP_LOGW(TAG, "===================================================");
}

/* ---- Avisos ---- */
static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(q_aviso, &a, 0) == pdTRUE) {
        const int mi = (a.motor >= 0 && a.motor < 2) ? a.motor : -1;
        const char *mot = (mi >= 0) ? FOC[mi].nombre : "-";
        switch (a.cod) {
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 en MCPWM grupo 0 con ENC1 y FOC2 en grupo 1 con ENC2, los DOS "
                          "DESHABILITADOS (EN a 0). V_alim declarada %.1f V, limite del driver %.1f V. "
                          "Los encoders ya leen. Pulsa g para el arranque de produccion y el lazo",
                     (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER);
            escanear_buses("al armar");
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO: init() del driver ha devuelto error en %s%s. Trae este volcado",
                     (a.motivo & 1) ? "FOC1 " : "", (a.motivo & 2) ? "FOC2" : "");
            break;
        case AV_ARRANCANDO:
            ESP_LOGW(TAG, "ARRANQUE DE PRODUCCION: init() + initFOC(%.4f rad, %s) y initFOC(%.4f rad, %s) "
                          "SIN CALIBRAR. El motor NO debe moverse. En el log tienen que salir 'MOT: Skip dir "
                          "calib.' y 'MOT: Skip offset calib.'; lo que NO puede salir es "
                          "'MOT: sensor_direction==...', 'MOT: PP check:' ni 'MOT: Zero elec. angle:' (esas tres "
                          "solo se imprimen cuando la libreria BUSCA, que es lo que aqui no debe pasar) ni "
                          "moverse el eje. Si pasa cualquiera de las dos cosas, NO se sigue",
                     (double)ZERO_ELECTRICO[0], nombre_sentido((int)SENTIDO_PRODUCCION),
                     (double)ZERO_ELECTRICO[1], nombre_sentido((int)SENTIDO_PRODUCCION));
            break;
        case AV_ARRANQUE_FIN:
            ESP_LOGE(TAG, "ARRANQUE DE PRODUCCION FALLIDO (mascara de motores %u): mira los mensajes MOT: de "
                          "arriba. NO se cierra el lazo", (unsigned)a.motivo);
            break;
        case AV_LAZO:
            ESP_LOGW(TAG, "LAZO CERRADO: los DOS motores sujetan la posicion actual. Arranque de produccion: "
                          "init() %d+%d ms, initFOC() %d+%d ms (esperado ~2000 ms en total, sin movimiento). "
                          "Sentido %s | cero FOC1 %.4f rad, FOC2 %.4f rad. Uq max %.1f V. "
                          "Pulsa a (+20 grados), t (periodo), b (ensayo de 10 min)",
                     PROD[0].ms_init, PROD[1].ms_init, PROD[0].ms_initfoc, PROD[1].ms_initfoc,
                     nombre_sentido(PROD[0].sentido), (double)PROD[0].cero, (double)PROD[1].cero,
                     (double)UQ_ESCALON[g_escalon]);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos a 0 (sin par), servos sin pulsos, ensayo cancelado. "
                          "La bateria SIGUE puesta");
            break;
        case AV_UQ:
            if (g_escalon == N_ESCALONES - 1) {
                ESP_LOGW(TAG, "Uq max -> %.1f V = LIMITE DE PICO en los DOS: vuelve solo a %.1f V en %d s",
                         (double)UQ_ESCALON[g_escalon], (double)UQ_ESCALON[ESCALON_CONTINUO], T_PICO_MS / 1000);
            } else {
                ESP_LOGW(TAG, "Uq max -> %.1f V en los dos motores", (double)UQ_ESCALON[g_escalon]);
            }
            break;
        case AV_PICO_FIN:
            ESP_LOGW(TAG, "FIN DEL PICO (%d s): Uq max vuelve a %.1f V", T_PICO_MS / 1000,
                     (double)UQ_ESCALON[ESCALON_CONTINUO]);
            break;
        case AV_OBJ:
            ESP_LOGW(TAG, "objetivo de los dos motores -> %s (+-20 grados)",
                     g_obj_20 ? "+20 grados" : "0 grados (posicion inicial)");
            break;
        case AV_PERIODO:
            ESP_LOGW(TAG, "periodo del lazo -> %d ms (%d Hz pedidos). La tabla acumulada de los cuatro "
                          "periodos sale con j", PERIODO_MS[g_periodo], 1000 / PERIODO_MS[g_periodo]);
            break;
        case AV_ENSAYO:
            ESP_LOGW(TAG, "ENSAYO DE %d MINUTOS EN MARCHA: los dos motores alternan extremo cada %d s y los "
                          "servos enganchados barren despacio. NO toques el banco: mira de reojo el "
                          "multimetro y el tacto. Termina solo y saca el resumen",
                     (int)a.valor / 60, PASO_OBJ_S);
            break;
        case AV_ENSAYO_FIN:
            ESP_LOGW(TAG, "ENSAYO TERMINADO: motores deshabilitados, servos sin pulsos");
            break;
        case AV_SERVO: {
            ESP_LOGW(TAG, "servos: S1 %s en %d us%s | S2 %s en %d us%s",
                     SERVO_EST[0].activo ? "enganchado" : "SUELTO", SERVO_EST[0].actual_us,
                     SERVO_EST[0].modo == SERVO_LENTO ? " (barrido lento)" :
                     (SERVO_EST[0].modo == SERVO_RAPIDO ? " (barrido rapido)" : ""),
                     SERVO_EST[1].activo ? "enganchado" : "SUELTO", SERVO_EST[1].actual_us,
                     SERVO_EST[1].modo == SERVO_LENTO ? " (barrido lento)" :
                     (SERVO_EST[1].modo == SERVO_RAPIDO ? " (barrido rapido)" : ""));
            break;
        }
        case AV_ESCANEO:
            ESP_LOGW(TAG, "barrido I2C completo de los dos buses (con los motores parados)");
            escanear_buses("a peticion");
            break;
        case AV_VIGILANTE:
            ESP_LOGW(TAG, "vigilante I2C (0x36 y 0x3A cada %d s) -> %s", VIGILANTE_MS / 1000,
                     g_vigilante ? "ON" : "OFF");
            break;
        case AV_P:
            ESP_LOGW(TAG, "P del PID de velocidad -> %.2f (I %.1f sin cambio)", (double)P_VEL_ESCALON[g_p_idx],
                     (double)I_VEL);
            break;
        case AV_CORTE:
            ESP_LOGE(TAG, "CORTE AUTOMATICO %s: %s (valor %.2f). Los dos motores deshabilitados. "
                          "Si el motor se embalo: BATERIA FUERA y trae el volcado", mot,
                     texto_corte(a.motivo), (double)a.valor);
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
    (void)i;                                  /* en esta fase los dos van siempre juntos */
    if (g_estado == EST_REPOSO) return '-';
    if ((g_estado == EST_LAZO || g_estado == EST_ARRANCANDO)) return '1';
    return '0';
}

static void marca(void)
{
    g_marcas++;
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | t %.1f s | estado %s | periodo %d ms | Uq max %.1f V | "
                  "servos %d/%d us | ensayo %s | EN1 %c EN2 %c -> apunta junto a MARCA %" PRIu32
                  " la lectura del multimetro (con su unidad y donde estaba la punta roja)",
             g_marcas, (double)(esp_timer_get_time() / 1000000.0), NOMBRE_ESTADO[g_estado],
             PERIODO_MS[g_periodo], (double)UQ_ESCALON[g_escalon],
             SERVO_EST[0].actual_us, SERVO_EST[1].actual_us,
             g_ensayo ? "en marcha" : "parado", en_mandada(0), en_mandada(1), g_marcas);
}

static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l)
{
    vent_t v;
    uint32_t pasadas;
    recoger_ventana(&v, &pasadas);
    (void)pasadas;                     /* el total de pasadas va en el resumen final */
    imu_est_t im;
    recoger_imu(&im);
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();

    /* Ritmo de la IMU de ESTA ventana: el contador de informes es acumulado, asi
     * que se calcula con la diferencia entre dos informes consecutivos. */
    static uint32_t rv_prev = 0;
    const float hz_imu = (ventana_us > 0) ? (float)(im.rv_total - rv_prev) * 1e6f / (float)ventana_us : 0.0f;
    rv_prev = im.rv_total;

    const float hz = (ventana_us > 0) ? (float)v.n * 1e6f / (float)ventana_us : 0.0f;
    const uint32_t periodo_us = (uint32_t)PERIODO_MS[g_periodo] * 1000u;
    const uint32_t calc = v.calc_max;
    const char *cabe = (calc <= (uint32_t)(MARGEN_CABE * periodo_us)) ? "CABE"
                     : (calc <= periodo_us ? "JUSTO" : "NO CABE");

    /* ---- linea A: motores, lazo y el desglose del tiempo ---- */
    ESP_LOGI(TAG, "A n %" PRIu32 " | t %.1f s | %s | lazo %d ms (%d Hz) %s%s | Uq max %.1f V%s%s | "
                  "CALCULO max %" PRIu32 " us (%.0f %% de T) | DESGLOSE max us: i2c1 %" PRIu32 " lf1 %" PRIu32
                  " mv1 %" PRIu32 " | i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " | resto %" PRIu32
                  " | dt max %" PRIu32 " | no caben (T / 0,8T): %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | lazo medio %.0f Hz | largas %" PRIu32,
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[g_estado], PERIODO_MS[g_periodo],
             1000 / PERIODO_MS[g_periodo], v.n ? "" : "SIN PASADAS DE LAZO ",
             cabe, (double)UQ_ESCALON[g_escalon],
             g_pico_queda_s > 0 ? " PICO" : "", g_ensayo ? " ENSAYO" : "",
             calc, 100.0f * (float)calc / (float)periodo_us,
             v.i2c_max[0], v.lf_max[0], v.mv_max[0], v.i2c_max[1], v.lf_max[1], v.mv_max[1],
             v.resto_max, v.dt_max, v.sobre_T, v.sobre_08T, v.n, (double)hz, v.pasada_larga);

    /* ---- linea B: sensores, servos, bateria y contadores ---- */
    ESP_LOGI(TAG, "B n %" PRIu32 " | ENC1 %+9.2f gr err %" PRIu32 " | ENC2 %+9.2f gr err %" PRIu32
                  " | IMU %.1f Hz (pedidos %d) huecos %" PRIu32 " desc %" PRIu32 " BAD_SN %" PRIu32 "(%" PRIu32
                  ") lat max %" PRIu32 " us | servos S1 %d us S2 %d us %s err LEDC %" PRIu32 "/%" PRIu32
                  " f %" PRIu32 " Hz | bat %s | bat min/max %.2f/%.2f V pin %d mV sat %" PRIu32
                  " err %" PRIu32 " | vig 0x36 %" PRIu32 "/%" PRIu32 " 0x3A %" PRIu32 "/%" PRIu32
                  " | cortes %" PRIu32 " | marcas %" PRIu32 " teclas %" PRIu32 " desc %" PRIu32
                  " | heap %" PRIu32 " | reset %d (%s)",
             n, (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores,
             (double)hz_imu, (int)IMU_RV_RATE_HZ, im.huecos, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_us,
             SERVO_EST[0].actual_us, SERVO_EST[1].actual_us,
             (SERVO_EST[0].modo == SERVO_LENTO || SERVO_EST[1].modo == SERVO_LENTO) ? "lento" :
             ((SERVO_EST[0].modo == SERVO_RAPIDO || SERVO_EST[1].modo == SERVO_RAPIDO) ? "rapido" : "parado"),
             SERVO_EST[0].err_ledc, SERVO_EST[1].err_ledc, g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             isnan(bat) ? (l->error ? "ERROR" : "SATURADA") : "",
             (double)g_bat_min, (double)g_bat_max, l->mv_pin, g_bat_sat, g_bat_err,
             g_vig_0x36[0], g_vig_0x36[1], g_vig_0x3a[0], g_vig_0x3a[1],
             g_cortes, g_marcas, g_teclas, g_descartados, esp_get_minimum_free_heap_size(),
             (int)motivo, nombre_reset(motivo));
}

static void enviar(orden_t o)
{
    if (xQueueSend(q_orden, &o, 0) != pdTRUE) {
        ESP_LOGW(TAG, "cola de ordenes llena: tecla perdida, repitela");
    }
}

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR | g ARRANQUE DE PRODUCCION + LAZO (los dos motores) | a objetivo 0/+20 grados | "
                  "+/- Uq max (2,0/2,8/4,2 V) | t periodo (1/2/3/5 ms) | b ENSAYO 10 MIN | "
                  "s servos enganchar/soltar | v barrido lento | w barrido rapido | z vigilante I2C ON/OFF | "
                  "k barrido I2C completo (motores parados) | m MARCA | j resumen | ESPACIO parar | h ayuda");
}

static void tecla(char c)
{
    g_teclas++;
    switch (c) {
    case 'i': enviar(ORD_ARMAR); break;
    case 'g': enviar(ORD_ARRANCAR); break;
    case 'a': enviar(ORD_OBJ); break;
    case '+': enviar(ORD_SUBIR); break;
    case '-': enviar(ORD_BAJAR); break;
    case 't': enviar(ORD_PERIODO); break;
    case 'b': enviar(ORD_ENSAYO); break;
    case 's': enviar(ORD_SERVO_ENGANCHAR); break;
    case 'v': enviar(ORD_SERVO_LENTO); break;
    case 'w': enviar(ORD_SERVO_RAPIDO); break;
    case 'z': enviar(ORD_VIGILANTE); break;
    case 'k': enviar(ORD_ESCANEAR); break;
    case 'p': enviar(ORD_P_BAJA); break;
    case 'o': enviar(ORD_P_SUBE); break;
    case ' ': enviar(ORD_PARAR); break;
    case 'm': marca(); break;
    case 'j': resumen("a peticion", (uint32_t)(esp_timer_get_time() / 1000000)); break;
    case 'h':
    case '?': ayuda(); break;
    case '\r':
    case '\n': g_teclas--; break;      /* el Intro no cuenta */
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?',
                 (unsigned)(uint8_t)c);
        break;
    }
}

static void leer_teclado(void)
{
    if (!g_teclado_ok) return;
    /* FILTRO DE TECLAS (el de la fase 8): el PC devuelve un trozo del texto de
     * arranque como si fueran teclas al abrir el puerto. (1) lo que llegue en
     * los primeros 3 s se tira; (2) nadie teclea mas de 2 teclas en 10 ms. */
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (r <= 0) return;
    const bool arranque = esp_timer_get_time() < (int64_t)IGNORAR_TECLAS_MS * 1000;
    if (arranque || r > MAX_BYTES_LECTURA) {
        g_descartados += (uint32_t)r;
        ESP_LOGW(TAG, "DESCARTADOS %d bytes %s: no son teclas (eco del PC); total %" PRIu32,
                 r, arranque ? "en el arranque" : "de golpe en 10 ms", g_descartados);
        return;
    }
    for (int j = 0; j < r; j++) tecla((char)buf[j]);
}

static void tarea_informe(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1;
    int64_t t_inf = esp_timer_get_time();
    float bat = NAN;
    bat_lectura_t l = {};
    TickType_t ultimo = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_TECLADO_MS));
        leer_teclado();
        imprimir_avisos();
        servo_control_tick();          /* los servos, cada 10 ms */

        const int64_t ahora = esp_timer_get_time();

        /* Fin del ensayo de 10 min: lo decide esta tarea y lo ejecuta el lazo */
        if (g_ensayo && ahora >= g_ensayo_fin_us) {
            const orden_t fin = ORD_PARAR;
            if (xQueueSend(q_orden, &fin, 0) == pdTRUE) {
                vTaskDelay(pdMS_TO_TICKS(100));      /* que el lazo lo ejecute antes del resumen */
                resumen("FIN DEL ENSAYO DE 10 MINUTOS", (uint32_t)ENSAYO_S);
                enviar(ORD_ESCANEAR);
            }
        }

        if (ahora - t_inf >= (int64_t)PERIODO_INFORME_MS * 1000) {
            /* Divisor: una lectura por segundo (32 muestras, como la fase 4) */
            bat = bat_volts(&l);
            if (l.error)         g_bat_err++;
            if (l.sat_raw || l.sat_techo) g_bat_sat++;
            if (l.mv_pin > g_pin_max_mv) g_pin_max_mv = l.mv_pin;
            if (!isnan(bat)) {
                if (bat < g_bat_min) g_bat_min = bat;
                if (bat > g_bat_max) g_bat_max = bat;
                if (bat < AVISO_BAT_V) {
                    g_aviso_bat++;
                    ESP_LOGW(TAG, "AVISO: el divisor lee %.2f V, por debajo de %.1f V", (double)bat,
                             (double)AVISO_BAT_V);
                }
            }
            informar(n, ahora - t_inf, motivo, bat, &l);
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
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
            ESP_LOGE(TAG, "no se ha podido instalar el driver del USB nativo: SIN TECLADO");
            return false;
        }
    }
    usb_serial_jtag_vfs_use_driver();
    return true;
}

/* Reabrir el bus con la API de la fase 5 para poder escanear y probar: con el
 * bus ya abierto, i2c_bus_create() devuelve el mismo handle (aviso "has been
 * inited, return handle directly"). OJO (fase 6): reutilizar un bus abierto
 * pone a 0 la cuenta de dispositivos y crea otro mutex; es inocuo mientras
 * nadie llame a deinit()/i2c_bus_delete(). */
static void preparar_escaneo(void)
{
    for (int b = 0; b < 2; b++) {
        const i2c_port_t puerto = (b == 0) ? I2C_NUM_0 : I2C_NUM_1;
        const gpio_num_t scl = (b == 0) ? GPIO_NUM_41 : GPIO_NUM_39;
        const gpio_num_t sda = (b == 0) ? GPIO_NUM_42 : GPIO_NUM_40;
        i2c_config_t conf = {};
        conf.mode = I2C_MODE_MASTER;
        conf.sda_io_num = sda;
        conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
        conf.scl_io_num = scl;
        conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
        conf.master.clk_speed = 400 * 1000;
        conf.clk_flags = 0;
        g_bus_legacy[b] = i2c_bus_create(puerto, &conf);
        if (g_bus_legacy[b] != NULL) {
            g_bus_master[b] = i2c_bus_get_internal_bus_handle(g_bus_legacy[b]);
        }
        ESP_LOGI(TAG, "bus %d (ENC%d) listo para escanear y probar: %s", b, b + 1,
                 g_bus_master[b] ? "handle del driver nuevo OK" : "SIN handle");
    }
}

/* ================================ main =================================== */

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 11: INTEGRACION COMPLETA (2 motores en lazo cerrado + 2 servos + IMU SPI 3 MHz + 2 encoders + divisor) ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s (si es 9 BROWNOUT, el riel bajo del umbral de 2,80 V +- 0,05 V)",
             (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "tick FreeRTOS %d Hz | lazo en el nucleo 0, informe+servos+IMU+vigilante en el 1", (int)configTICK_RATE_HZ);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: IN1/IN2/IN3 = GPIO %d/%d/%d, EN = GPIO%d, MCPWM grupo %d, encoder ENC%d "
                      "(I2C %s, SCL %d, SDA %d)",
                 FOC[i].nombre, FOC[i].in1, FOC[i].in2, FOC[i].in3, FOC[i].en, FOC[i].grupo_mcpwm, i + 1,
                 i == 0 ? "I2C_NUM_0" : "I2C_NUM_1", i == 0 ? 41 : 39, i == 0 ? 42 : 40);
    }
    ESP_LOGI(TAG, "produccion: initFOC(%.4f rad, %s) y initFOC(%.4f rad, %s) -- NO calibra, NO mueve el motor",
             (double)ZERO_ELECTRICO[0], nombre_sentido((int)SENTIDO_PRODUCCION),
             (double)ZERO_ELECTRICO[1], nombre_sentido((int)SENTIDO_PRODUCCION));
    ESP_LOGI(TAG, "motor: %d pares de polos | Uq max %.1f/%.1f/%.1f V (arranca en %.1f, pico %d s) | "
                  "V_alim declarada %.1f V | limite del driver %.1f V | ganancias: P vel %.2f I %.1f Tf %.2f, "
                  "P_angle %.1f D %.2f, vel limite %.0f rad/s",
             PARES_POLOS, (double)UQ_ESCALON[0], (double)UQ_ESCALON[1], (double)UQ_ESCALON[2],
             (double)UQ_ESCALON[ESCALON_ARRANQUE], T_PICO_MS / 1000, (double)V_ALIM_DECLARADA,
             (double)V_LIMITE_DRIVER, (double)P_VEL_ESCALON[0], (double)I_VEL, (double)TF_VEL_S,
             (double)P_ANG, (double)D_ANG, (double)VEL_LIMITE_RAD_S);
    ESP_LOGI(TAG, "corte: error > %.0f grados, |w| > %.0f rad/s %d ms, %d fallos I2C seguidos, pasada > %d ms",
             (double)(CORTE_ERR_RAD * RAD_A_GRADOS), (double)CORTE_VEL_RAD_S, CORTE_VEL_MS,
             CORTE_I2C_SEGUIDAS, CORTE_PASADA_US / 1000);
    ESP_LOGI(TAG, "servos: S1 GPIO47 canal 2, S2 GPIO48 canal 3, LEDC_TIMER_2 a %d Hz | mapa medido: "
                  "S1 us = %.1f + %.2f*theta, S2 us = %.1f + %.2f*theta (|theta| <= %.0f grados) | "
                  "ventana de software %d-%d us",
             SERVO_FREQ_HZ, (double)SERVO_BASE_US[0], (double)SERVO_US_POR_GRADO[0],
             (double)SERVO_BASE_US[1], (double)SERVO_US_POR_GRADO[1], (double)SERVO_THETA_EXTREMO,
             LIM_MIN_US, LIM_MAX_US);
    ESP_LOGI(TAG, "divisor de bateria: GPIO1 / ADC1_CH0, atenuacion 12 dB, ratio %.4f, techo de lectura %.2f V",
             (double)BAT_RATIO, (double)((ADC_TECHO_MV / 1000.0f) * BAT_RATIO));
    ESP_LOGI(TAG, "IMU: SPI%d a %d kHz, SCK %d MISO %d MOSI %d CS %d INT %d RST %d | vector de rotacion a %d Hz | "
                  "en el arnes, ROJO (RST) y NEGRO (INT) son SENALES",
             (int)IMU_SPI_HOST, IMU_SPI_CLOCK_HZ / 1000, (int)IMU_SCK_GPIO, (int)IMU_MISO_GPIO,
             (int)IMU_MOSI_GPIO, (int)IMU_CS_GPIO, (int)IMU_INT_GPIO, (int)IMU_RST_GPIO, (int)IMU_RV_RATE_HZ);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano");

    q_orden = xQueueCreate(8, sizeof(orden_t));
    q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (q_orden == NULL || q_aviso == NULL) {
        ESP_LOGE(TAG, "no se han podido crear las colas: el programa se queda en REPOSO");
        return;
    }

    /* 1) Encoders (los dos buses I2C) y el handle para escanear y probar */
    enc1.init();
    enc2.init();
    preparar_escaneo();

    /* 2) ADC del divisor */
    if (!adc_init()) ESP_LOGE(TAG, "ADC sin configurar: la columna de bateria de las lineas saldra vacia");

    /* 3) LEDC de los servos: se configura, pero SIN PULSOS hasta pulsar s */
    g_ledc_ok = servo_ledc_init();
    ESP_LOGI(TAG, "LEDC de los servos: %s | f %" PRIu32 " Hz (pedidos %d), %d bits, %.3f us por cuenta",
             g_ledc_ok ? "OK" : "NO", g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u, SERVO_FREQ_HZ,
             14, (double)(SERVO_PERIODO_US / SERVO_CUENTAS));

    /* 4) Teclado por el USB nativo */
    g_teclado_ok = teclado_init();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");

    /* 5) IMU: hal SPI, sh2_open, vector de rotacion y espera del primer informe
     *    (aqui, en app_main: la tarea de servicio todavia no existe). */
    bno08x_hal_spi_config_t cfg = {
        .host     = IMU_SPI_HOST,
        .sck_pin  = IMU_SCK_GPIO,
        .miso_pin = IMU_MISO_GPIO,
        .mosi_pin = IMU_MOSI_GPIO,
        .cs_pin   = IMU_CS_GPIO,
        .intn_pin = IMU_INT_GPIO,
        .rst_pin  = IMU_RST_GPIO,
        .clock_hz = IMU_SPI_CLOCK_HZ,
    };
    sh2_Hal_t *hal = bno08x_hal_spi_init(&cfg);
    if (hal == nullptr) {
        ESP_LOGE(TAG, "IMU: no se ha podido inicializar el bus SPI");
    } else if (sh2_open(hal, sh2_event_cb, nullptr) != SH2_OK) {
        ESP_LOGE(TAG, "IMU: sh2_open ha fallado: el modulo no da senales de vida");
    } else {
        sh2_setSensorCallback(on_sensor, nullptr);
        sh2_SensorConfig_t rv = {};
        rv.reportInterval_us = IMU_RV_PERIOD_US;
        if (sh2_setSensorConfig(SH2_ROTATION_VECTOR, &rv) != SH2_OK) {
            ESP_LOGE(TAG, "IMU: no se ha podido activar el vector de rotacion");
        } else {
            int64_t t0 = esp_timer_get_time();
            while (!IMU.primer_informe && (esp_timer_get_time() - t0) < IMU_ESPERA_PRIMER_US) {
                sh2_service();
                vTaskDelay(1);
            }
            if (!IMU.primer_informe) {
                ESP_LOGE(TAG, "IMU: ningun informe de rotacion en %d s: el sensor no se ha activado",
                         (int)(IMU_ESPERA_PRIMER_US / 1000000));
            } else {
                ESP_LOGI(TAG, "IMU: primer informe %lld ms despues de activar el sensor",
                         (esp_timer_get_time() - t0) / 1000);
                sh2_ProductIds_t ids;
                if (sh2_getProdIds(&ids) == SH2_OK && ids.numEntries > 0) {
                    ESP_LOGI(TAG, "IMU: SW v%u.%u.%u, parte 0x%08" PRIX32 ", causa de reset %u",
                             ids.entry[0].swVersionMajor, ids.entry[0].swVersionMinor,
                             ids.entry[0].swVersionPatch, ids.entry[0].swPartNumber, ids.entry[0].resetCause);
                }
                g_imu_lista = true;
            }
        }
    }

    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si un motor acelera solo, algo huele, "
                  "quema al tacto o suena raro: QUITA LA BATERIA");

    /* 6) Tareas: lazo en el nucleo 0 (prioridad alta), lo demas en el 1 */
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 8192, NULL, 5, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_informe, "informe", 6144, NULL, 2, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_imu, "imu", 4096, NULL, 10, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_vigilante, "vigilante", 3072, NULL, 1, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
        return;
    }
    ESP_LOGI(TAG, "app_main termina | IMU %s | dos lineas de informe por segundo (A: lazo y desglose, "
                  "B: sensores, servos y bateria); la leyenda de cada campo esta en la cabecera del programa",
             g_imu_lista ? "lista" : "NO lista");
}


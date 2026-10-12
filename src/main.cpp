/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  VARIANTE DE BANCO - MEDIDA POR CAPAS DE LA LECTURA I2C DEL AS5600
 *  (tablero 16_TABLERO.md, seccion 9, decision 7)
 * ===========================================================================
 *
 *  ESTO NO ES UNA FASE DEL PLAN NI SUSTITUYE A NINGUNA. Es una variante que se
 *  flashea, se mide y se retira: el programa de la fase 11 (integracion) sigue
 *  siendo el de HEAD (commit 825868a, codigo d9aa9dc). Para usar esta variante:
 *      git checkout <hash-de-esta-variante> -- src/main.cpp   (flashear y medir)
 *      git checkout HEAD -- src/main.cpp                      (volver a la fase 11)
 *
 *  LA PREGUNTA
 *  ---------------------------------------------------------------------------
 *  La fase 11 midio, por ventana de 1 s, el MAXIMO de la lectura I2C de cada
 *  encoder dentro del lazo: i2c1 719-785 us e i2c2 430-683 us. Leer 2 bytes a
 *  400 kHz deberia costar del orden de 110-120 us. Este programa reparte ese
 *  tiempo en capas, en el MISMO bus, al MISMO 400 kHz y con la MISMA clase.
 *
 *  LO QUE SE HA LEIDO EN EL CODIGO ANTES DE ESCRIBIR ESTO (para defenderlo)
 *  ---------------------------------------------------------------------------
 *   1) La lectura de la clase es UNA transaccion, no dos: AS5600::getSensorAngle()
 *      llama a i2c_bus_read_bytes(dev, 0x0C, 2, buf) (as5600.cpp:61), que en
 *      i2c_bus_v2.c (l. 347-377) toma un mutex y hace UN
 *      i2c_master_transmit_receive(): START, direccion+W, 0x0C, START repetido,
 *      direccion+R, 2 bytes, STOP (i2c_master.c:1238-1245). Son 7 ordenes y la
 *      ESP32-S3 tiene 8 registros de orden (SOC_I2C_CMD_REG_NUM): entran todas
 *      de una vez y el hardware las ejecuta seguidas; la tarea espera UNA
 *      interrupcion de fin (i2c_master.c:531-536, 726-731).
 *   2) Por tanto (b) y (c) solo pueden diferir en el mutex y las comprobaciones
 *      del envoltorio: el «driver antiguo» de este proyecto es la API vieja
 *      sobre el driver NUEVO (i2c_bus_v2.c). Si saliera (c) ~110 us y (b)
 *      ~700 us, habria que buscar el motivo en otra parte.
 *   3) Reloj: fuente XTAL de 40 MHz, divisor 1, nivel bajo 50 ciclos, alto 27 +
 *      espera 23 = 100 ciclos -> 400 kHz PROGRAMADOS (i2c_ll.h:93-117 y
 *      180-202). La espera del nivel alto empieza cuando el maestro VE la linea
 *      alta, asi que el tiempo de subida de SCL (pull-ups y capacidad del
 *      cable) alarga cada bit: el reloj EFECTIVO puede ser menor. Por eso el
 *      programa imprime los dos: el programado (registros) y el efectivo
 *      (pendiente entre leer 1 y 9 bytes: 8 bytes = 72 periodos de SCL).
 *   4) Datasheet del AS5600 (rev. 1-06): «Clock stretching is not included»
 *      (apartado I2C Interface): el sensor NO puede alargar una lectura. El
 *      filtro (SF/FTH) y los modos de bajo consumo cambian cuanto tarda el
 *      VALOR en seguir al iman (Figure 10: T_SETTL 0,286-2,2 ms; muestreo
 *      F_S 150 us) o cada cuanto se actualiza, no la duracion de la
 *      transaccion. El programa imprime el CONF de cada sensor (SF, FTH, WD,
 *      PM) para que el volcado diga con que configuracion se midio.
 *
 *  QUE MIDE (cada cosa 1000 veces, intercaladas, en cada bus)
 *  ---------------------------------------------------------------------------
 *   (d) un no-op entre las dos marcas de esp_timer: lo que cuesta el cronometro.
 *   (a) AS5600::getSensorAngle() de la clase: exactamente lo que la fase 11
 *       cronometraba dentro de AS5600Seguro (lectura + cuentas del angulo).
 *   (b) i2c_bus_read_bytes(0x0C, 2 B) sobre un i2c_bus_device creado por este
 *       programa (envoltorio antiguo, mismo bus).
 *   (c) i2c_master_transmit_receive(0x0C, 2 B) sobre un dispositivo anadido al
 *       bus que YA creo la clase (i2c_master_get_bus_handle + add_device).
 *   (e1)/(e9) la misma llamada que (c) leyendo 1 y 9 bytes desde 0x00 (ZMCO ..
 *       CONF, solo lectura): la diferencia da el reloj EFECTIVO del cable y,
 *       de paso, el CONF del sensor.
 *  Se intercalan (d, a, b, c, e1, e9, d, a, ...) para que todas vean las mismas
 *  condiciones. Por cada una: mediana, minimo, maximo, p90, p99, p99,9 e
 *  histograma en tramos de 100 us. El MAXIMO es lo que la fase 11 publicaba;
 *  la MEDIANA es lo que nunca se midio.
 *
 *  LAS DOS PASADAS
 *  ---------------------------------------------------------------------------
 *   Pasada 1 (tecla 1): motores PARADOS (REPOSO o ARMADO), nada mas en marcha:
 *     ni IMU, ni servos, ni vigilante, ni lineas de informe mientras mide.
 *   Pasada 2 (tecla 2): los DOS motores en lazo cerrado (arranque de produccion
 *     con 'i' y 'g', como la fase 11), lazo a 3 ms (333 Hz, el periodo
 *     decidido) y los dos ejes alternando 0 / +20 grados cada 1 s. Se recogen
 *     1000 lecturas (a) por motor DENTRO del lazo (cronometradas por dentro,
 *     como la fase 11) y 1000 lecturas (b) por bus, una por pasada del lazo
 *     alternando bus. Al acabar, los dos ejes vuelven a su posicion inicial y
 *     se quedan sujetos. La linea de resultado dice cuanto se movio cada eje
 *     y la Uq maxima: es la prueba de que los motores estaban girando.
 *
 *  LO QUE ESTE PROGRAMA NO HACE (y es a proposito)
 *  ---------------------------------------------------------------------------
 *   - No cambia el reloj del I2C (400 kHz), ni el sdkconfig, ni ningun
 *     componente, ni el periodo de 3 ms.
 *   - No crea un segundo bus en el mismo puerto (la trampa de la fase 5): todo
 *     va sobre el bus que crea la clase. i2c_bus_create() sobre un puerto ya
 *     abierto toma la rama «externally initialized bus handle»
 *     (i2c_bus_v2.c:104-113): devuelve el mismo bus, crea OTRO mutex y pone la
 *     cuenta de dispositivos a 0. Es inocuo AQUI porque este programa NO llama
 *     NUNCA a deinit() ni a i2c_bus_delete() (si lo hiciera, con la cuenta a 0
 *     borraria un bus que no es suyo).
 *   - No barre el bus (la fase 11 demostro que el barrido del bus de ENC2
 *     provoca fallos de lectura y 200 ms de bus bloqueado).
 *   - El lazo NO imprime nunca; la tarea de consola no imprime mientras una
 *     pasada esta midiendo.
 *
 *  SEGURIDAD (copiada de la fase 11)
 *  ---------------------------------------------------------------------------
 *   - REPOSO al arrancar: EN1 (GPIO4) y EN2 (GPIO15) no se tocan hasta 'i'.
 *   - Uq maxima 2,8 V (1,0 A continuos con R_fase 2,8 ohm); sin escalon de pico.
 *   - Corte automatico de los DOS motores: error > 180 grados, |w| > 20 rad/s
 *     durante 100 ms, 5 lecturas I2C fallidas seguidas, pasada > 20 ms.
 *   - ESPACIO quita el par, NO la tension: si algo huele o acelera, BATERIA FUERA.
 *
 *  TECLADO: 1 pasada 1 | i armar | g arranque de produccion + lazo |
 *           2 pasada 2 | ESPACIO parar | h ayuda
 *  Filtro de teclas: lo que llega en los 3 primeros s y las rafagas de mas de
 *  2 bytes en 10 ms se tiran (eco del PC, fase 8); y, nuevo aqui, una tecla
 *  IGUAL a la anterior con menos de 30 ms se tira (autorrepeticion, defecto
 *  apuntado en el tablero tras la fase 10).
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "sdkconfig.h"
#include "soc/i2c_struct.h"     /* lectura de los registros de reloj del I2C */

#include "esp_simplefoc.h"      /* BLDCMotor, BLDCDriver3PWM, AS5600, Print */

static_assert(configTICK_RATE_HZ >= 1000,
              "CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig, commit f2fc35f)");

static const char *TAG = "capas";

/* ------------------------------- Medida ---------------------------------- */
#define N_REP              1000         /* repeticiones de cada medida (lo pide el plan) */
#define I2C_HZ             (400 * 1000) /* el de la clase (as5600.cpp:36); NO se cambia */
#define AS5600_DIR         0x36
#define REG_RAW_ANGLE      0x0C         /* RAW ANGLE alto; 0x0D el bajo */
#define REG_ZMCO           0x00         /* inicio de la zona de configuracion */
#define REG_STATUS         0x0B
#define N_BYTES_LARGA      9            /* 0x00..0x08 = ZMCO, ZPOS, MPOS, MANG, CONF */
#define PERIODOS_EXTRA     72           /* 8 bytes de mas x 9 periodos de SCL (8 datos + ACK) */
#define PERIODOS_LECTURA_2B 48          /* 5 bytes x 9 + START, START repetido y STOP (1 c/u): estimacion */
#define N_TRAMOS           11           /* histograma: 0-99, 100-199, ..., 900-999, >= 1000 us */

/* ------------------------------- Motores --------------------------------- */
#define PARES_POLOS        11
static const float ZERO_ELECTRICO[2] = { 2.1936f, 1.1167f };   /* fase 10 */
#define SENTIDO_PRODUCCION Direction::CCW
#define V_ALIM_DECLARADA   12.6f
#define UQ_MAX_V           4.2f
#define V_LIMITE_DRIVER    (2.0f * UQ_MAX_V)
#define UQ_LAZO            2.8f         /* 1,0 A continuos; no se usa el pico de 4,2 V */
#define V_ALINEACION       2.0f
#define P_VEL              0.9f
#define I_VEL              2.2f
#define TF_VEL_S           0.05f
#define P_ANG              15.5f
#define D_ANG              0.05f
#define VEL_LIMITE_RAD_S   10.0f
#define CORTE_ERR_RAD      ((float)M_PI)
#define CORTE_VEL_RAD_S    20.0f
#define CORTE_VEL_US       100000
#define CORTE_I2C_SEGUIDAS 5
#define CORTE_PASADA_US    20000
#define PERIODO_LAZO_MS    3            /* el decidido en la fase 11 (333 Hz) */
#define PASO_OBJ_US        1000000      /* pasada 2: cambio de extremo cada 1 s */
#define OBJ_AMPLITUD_RAD   (20.0f * (float)M_PI / 180.0f)
#define RAD_A_GRADOS       (180.0f / (float)M_PI)

/* ------------------------------- Ritmos ---------------------------------- */
#define PERIODO_CONSOLA_MS 10
#define PERIODO_ESTADO_MS  2000
#define IGNORAR_TECLAS_MS  3000
#define MAX_BYTES_LECTURA  2
#define AUTOREPETICION_US  30000

/* --------------------- Consola para los mensajes de la libreria ---------- */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { return fwrite(b, 1, n, stdout); }
};
static ConsolaUSB consola;

static inline uint16_t sat16(int64_t us)
{
    if (us < 0) return 0;
    return (us > 65535) ? 65535 : (uint16_t)us;
}

/* ------------- AS5600 de la clase, con el cronometro de la fase 11 -------- */
/* Igual que AS5600Seguro (fase 11): devuelve el ultimo angulo bueno si falla y
 * cuenta el fallo. Ademas, durante la pasada 2, guarda lo que dura CADA
 * lectura en un vector (medida (a) con los motores girando). */
class AS5600Medido : public AS5600 {
public:
    AS5600Medido(i2c_port_t p, gpio_num_t scl, gpio_num_t sda) : AS5600(p, scl, sda) {}

    float getSensorAngle() override
    {
        const int64_t t0 = esp_timer_get_time();
        const float a = AS5600::getSensorAngle();
        const int64_t t1 = esp_timer_get_time();

        lecturas = lecturas + 1;
        if (captura != nullptr && n_captura < N_REP) {
            captura[n_captura] = sat16(t1 - t0);
            n_captura = n_captura + 1;
            if (a < 0.0f) err_captura = err_captura + 1;
        }
        if (a < 0.0f) {
            errores  = errores + 1;
            seguidos = seguidos + 1;
            return ultimo_angulo;
        }
        seguidos = 0;
        ultimo_angulo = a;
        return a;
    }

    volatile uint32_t errores = 0, seguidos = 0, lecturas = 0;
    uint16_t *volatile captura = nullptr;   /* != NULL solo durante la pasada 2 */
    volatile uint32_t n_captura = 0, err_captura = 0;

private:
    float ultimo_angulo = 0.0f;
};

/* --------------------- Buses, drivers, motores y encoders ---------------- */
typedef struct {
    const char *nombre;
    i2c_port_t  puerto;
    gpio_num_t  scl, sda;
} bus_def_t;

static const bus_def_t BUS[2] = {
    { "ENC1", I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42 },
    { "ENC2", I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40 },
};

typedef struct { const char *nombre; int en; int grupo_mcpwm; } foc_def_t;
static const foc_def_t FOC[2] = { { "FOC1", 4, 0 }, { "FOC2", 15, 1 } };

static BLDCDriver3PWM driver1(7, 6, 5, 4);       /* (IN1, IN2, IN3, EN), continuidad 06/10 */
static BLDCDriver3PWM driver2(18, 17, 16, 15);
static BLDCMotor      motor1(PARES_POLOS);
static BLDCMotor      motor2(PARES_POLOS);
/* OJO: el constructor del AS5600 es (puerto, SCL, SDA) */
static AS5600Medido   enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42);
static AS5600Medido   enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Medido   *const ENC[2] = { &enc1, &enc2 };

/* Lo que crea este programa sobre el bus de la clase (nunca se borra) */
static i2c_bus_handle_t        g_bus_antiguo[2] = { NULL, NULL };   /* (b) */
static i2c_bus_device_handle_t g_dev_antiguo[2] = { NULL, NULL };
static i2c_master_bus_handle_t g_bus_nuevo[2]   = { NULL, NULL };   /* (c), (e) */
static i2c_master_dev_handle_t g_dev_nuevo[2]   = { NULL, NULL };
static bool                    g_mismo_bus[2]   = { false, false };

/* ------------------------------ Resultados ------------------------------- */
enum { M_NOOP = 0, M_CLASE, M_ANTIGUO, M_NUEVO, M_N1, M_N9, N_MED };
static const char *const NOMBRE_MED[N_MED] = {
    "(d) no-op entre dos marcas de esp_timer",
    "(a) clase: AS5600::getSensorAngle()",
    "(b) envoltorio antiguo: i2c_bus_read_bytes 0x0C 2 B",
    "(c) driver nuevo: i2c_master_transmit_receive 0x0C 2 B",
    "(e1) driver nuevo: 1 B desde 0x00",
    "(e9) driver nuevo: 9 B desde 0x00",
};
static uint16_t P1[2][N_MED][N_REP];
static uint32_t P1_err[2][N_MED];
static uint8_t  P1_conf[2][N_BYTES_LARGA];
static uint8_t  P1_status[2];
static bool     P1_conf_ok[2];

enum { P2_CLASE = 0, P2_ANTIGUO = 1 };
static uint16_t P2[2][2][N_REP];
static uint32_t P2_n[2][2], P2_err[2][2];
static float    P2_ang_min[2], P2_ang_max[2], P2_vel_max[2], P2_uq_max[2];
static uint32_t P2_pasadas, P2_calc_max, P2_t_ms;

/* ---------------------------------------------------------------- Estado -- */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_ARRANCANDO, EST_LAZO } estado_t;
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "ARRANCANDO", "LAZO" };
static volatile int      g_estado = EST_REPOSO;
static volatile int      g_midiendo = 0;      /* 1 = pasada 1, 2 = pasada 2 */
static volatile uint32_t g_cortes = 0;
static float             g_base[2] = { 0.0f, 0.0f };

typedef enum { ORD_PASADA1, ORD_ARMAR, ORD_ARRANCAR, ORD_PASADA2, ORD_PARAR } orden_t;
typedef enum {
    AV_P1_LISTA, AV_P2_LISTA, AV_ARMADO, AV_ARMADO_FALLO, AV_ARRANCANDO, AV_LAZO,
    AV_ARRANQUE_FALLO, AV_PARA, AV_CORTE, AV_RECHAZO, AV_P2_EMPIEZA
} aviso_cod_t;
typedef enum { CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C, CORTE_PASADA } corte_t;

typedef struct { uint8_t cod; int8_t motor; uint8_t motivo; float valor; const char *txt; } aviso_t;
static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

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

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor, const char *txt)
{
    aviso_t a;
    a.cod = (uint8_t)cod; a.motor = (int8_t)motor; a.motivo = motivo; a.valor = valor; a.txt = txt;
    (void)xQueueSend(q_aviso, &a, 0);
}

/* Reloj PROGRAMADO del bus, leido de los registros del periferico. Formula
 * del propio driver (i2c_ll.h:180-202): bajo = scl_low_period + 1 ciclos,
 * alto = scl_high_period + scl_wait_high_period ciclos (sin restar 1), y el
 * ciclo es la fuente (XTAL 40 MHz si sclk_sel = 0) entre (sclk_div_num + 1). */
typedef struct { uint32_t fuente_hz, div, bajo, alto, espera; float khz; } reloj_t;

static void leer_reloj(int b, reloj_t *r)
{
    volatile i2c_dev_t *hw = (BUS[b].puerto == I2C_NUM_0) ? &I2C0 : &I2C1;
    r->fuente_hz = (hw->clk_conf.sclk_sel == 0) ? 40000000u : 17500000u;   /* XTAL / RC_FAST (aprox.) */
    r->div    = (uint32_t)hw->clk_conf.sclk_div_num + 1u;
    r->bajo   = (uint32_t)hw->scl_low_period.scl_low_period + 1u;
    r->alto   = (uint32_t)hw->scl_high_period.scl_high_period;
    r->espera = (uint32_t)hw->scl_high_period.scl_wait_high_period;
    const uint32_t ciclos = r->bajo + r->alto + r->espera;
    r->khz = (ciclos > 0) ? (float)r->fuente_hz / (float)r->div / (float)ciclos / 1000.0f : 0.0f;
}

static void imprimir_buses(void)
{
    for (int b = 0; b < 2; b++) {
        reloj_t r;
        leer_reloj(b, &r);
        ESP_LOGW(TAG, "BUS %s (I2C_NUM_%d, SCL %d, SDA %d) | i2c_master_get_bus_handle %s | mismo bus que el "
                      "i2c_bus de la clase: %s | dispositivo (b) %s, (c) %s | reloj PROGRAMADO: fuente %s, div %" PRIu32
                      ", bajo %" PRIu32 " + alto %" PRIu32 " + espera %" PRIu32 " ciclos -> %.1f kHz (pedidos %d) | "
                      "el reloj EFECTIVO sale en la pasada 1 (pendiente 1 -> 9 bytes)",
                 BUS[b].nombre, (int)BUS[b].puerto, (int)BUS[b].scl, (int)BUS[b].sda,
                 g_bus_nuevo[b] ? "OK" : "FALLO", g_mismo_bus[b] ? "SI" : "NO",
                 g_dev_antiguo[b] ? "OK" : "FALLO", g_dev_nuevo[b] ? "OK" : "FALLO",
                 r.fuente_hz == 40000000u ? "XTAL 40 MHz" : "RC_FAST", r.div, r.bajo, r.alto, r.espera,
                 (double)r.khz, I2C_HZ / 1000);
    }
}

/* Abre (b) y (c) sobre el bus que ya creo la clase. NO crea un bus nuevo. */
static void preparar_dispositivos(void)
{
    for (int b = 0; b < 2; b++) {
        /* (c): el handle del driver nuevo del bus que abrio la clase */
        if (i2c_master_get_bus_handle(BUS[b].puerto, &g_bus_nuevo[b]) != ESP_OK) {
            g_bus_nuevo[b] = NULL;
            ESP_LOGE(TAG, "%s: i2c_master_get_bus_handle ha fallado: la clase NO tiene el bus", BUS[b].nombre);
            continue;
        }
        i2c_device_config_t dc = {};
        dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dc.device_address  = AS5600_DIR;
        dc.scl_speed_hz    = I2C_HZ;
        if (i2c_master_bus_add_device(g_bus_nuevo[b], &dc, &g_dev_nuevo[b]) != ESP_OK) g_dev_nuevo[b] = NULL;

        /* (b): la API antigua. Con el puerto abierto, i2c_bus_create() devuelve
         * el MISMO bus (rama "externally initialized"), crea otro mutex y pone
         * la cuenta de dispositivos a 0: inocuo porque aqui nadie llama nunca
         * a deinit() ni a i2c_bus_delete(). */
        i2c_config_t conf = {};
        conf.mode = I2C_MODE_MASTER;
        conf.sda_io_num = BUS[b].sda;
        conf.sda_pullup_en = GPIO_PULLUP_ENABLE;     /* igual que la clase (as5600.cpp:33-36) */
        conf.scl_io_num = BUS[b].scl;
        conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
        conf.master.clk_speed = I2C_HZ;
        conf.clk_flags = 0;
        g_bus_antiguo[b] = i2c_bus_create(BUS[b].puerto, &conf);
        if (g_bus_antiguo[b] != NULL) {
            g_mismo_bus[b] = (i2c_bus_get_internal_bus_handle(g_bus_antiguo[b]) == g_bus_nuevo[b]);
            g_dev_antiguo[b] = i2c_bus_device_create(g_bus_antiguo[b], AS5600_DIR, 0);   /* 0 = reloj del bus */
        }
    }
}

/* ===================== TAREA DE TRABAJO (nucleo 0) ======================= */
/* Nucleo 0 y prioridad 5, como el lazo de la fase 11; la interrupcion del I2C
 * tambien esta en el nucleo 0 (la clase abre el bus desde app_main). */

static void __attribute__((noinline)) nada(void) { __asm__ __volatile__("" ::: "memory"); }

static void pasada1(void)
{
    for (int b = 0; b < 2; b++) {
        memset(P1_err[b], 0, sizeof(P1_err[b]));
        P1_conf_ok[b] = false;
        for (int i = 0; i < N_REP; i++) {
            uint8_t buf[N_BYTES_LARGA] = { 0 };
            uint8_t reg;
            int64_t t0, t1;
            esp_err_t r;

            t0 = esp_timer_get_time(); nada(); t1 = esp_timer_get_time();
            P1[b][M_NOOP][i] = sat16(t1 - t0);

            t0 = esp_timer_get_time();
            const float a = ENC[b]->AS5600::getSensorAngle();   /* la de la clase, sin el envoltorio de este programa */
            t1 = esp_timer_get_time();
            P1[b][M_CLASE][i] = sat16(t1 - t0);
            if (a < 0.0f) P1_err[b][M_CLASE]++;

            t0 = esp_timer_get_time();
            r = g_dev_antiguo[b] ? i2c_bus_read_bytes(g_dev_antiguo[b], REG_RAW_ANGLE, 2, buf) : ESP_FAIL;
            t1 = esp_timer_get_time();
            P1[b][M_ANTIGUO][i] = sat16(t1 - t0);
            if (r != ESP_OK) P1_err[b][M_ANTIGUO]++;

            reg = REG_RAW_ANGLE;
            t0 = esp_timer_get_time();
            r = g_dev_nuevo[b] ? i2c_master_transmit_receive(g_dev_nuevo[b], &reg, 1, buf, 2, CONFIG_I2C_MS_TO_WAIT) : ESP_FAIL;
            t1 = esp_timer_get_time();
            P1[b][M_NUEVO][i] = sat16(t1 - t0);
            if (r != ESP_OK) P1_err[b][M_NUEVO]++;

            reg = REG_ZMCO;
            t0 = esp_timer_get_time();
            r = g_dev_nuevo[b] ? i2c_master_transmit_receive(g_dev_nuevo[b], &reg, 1, buf, 1, CONFIG_I2C_MS_TO_WAIT) : ESP_FAIL;
            t1 = esp_timer_get_time();
            P1[b][M_N1][i] = sat16(t1 - t0);
            if (r != ESP_OK) P1_err[b][M_N1]++;

            reg = REG_ZMCO;
            t0 = esp_timer_get_time();
            r = g_dev_nuevo[b] ? i2c_master_transmit_receive(g_dev_nuevo[b], &reg, 1, buf, N_BYTES_LARGA, CONFIG_I2C_MS_TO_WAIT) : ESP_FAIL;
            t1 = esp_timer_get_time();
            P1[b][M_N9][i] = sat16(t1 - t0);
            if (r != ESP_OK) {
                P1_err[b][M_N9]++;
            } else if (!P1_conf_ok[b]) {
                memcpy(P1_conf[b], buf, sizeof(P1_conf[b]));
                P1_conf_ok[b] = true;
            }

            /* Respiro para el IDLE del nucleo 0 (vigilante de tareas, 5 s) */
            if ((i % 100) == 99) vTaskDelay(1);
        }
        /* STATUS (MD/ML/MH), fuera de lo cronometrado: dice si habia iman */
        uint8_t reg = REG_STATUS;
        P1_status[b] = 0xFF;
        if (g_dev_nuevo[b]) (void)i2c_master_transmit_receive(g_dev_nuevo[b], &reg, 1, &P1_status[b], 1, CONFIG_I2C_MS_TO_WAIT);
    }
}

static void parar_todo(void)
{
    motor1.disable();
    motor2.disable();
}

static void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;      /* hay que tocar los dos (BLDCMotor.cpp:86-90) */
}

static void fin_captura(void)
{
    for (int i = 0; i < 2; i++) {
        ENC[i]->captura = nullptr;
        MOT[i]->target = g_base[i];
    }
}

static void cortar(int m, corte_t motivo, float valor)
{
    parar_todo();
    if (g_midiendo == 2) { fin_captura(); g_midiendo = 0; }
    g_estado = EST_ARMADO;
    g_cortes = g_cortes + 1;
    avisar(AV_CORTE, m, (uint8_t)motivo, valor, NULL);
}

static void armar(void)
{
    uint8_t fallos = 0;
    for (int i = 0; i < 2; i++) {
        gpio_set_level((gpio_num_t)FOC[i].en, 0);         /* latch a 0 antes de ser salida */
        DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
        DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
        if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) fallos |= (uint8_t)(1u << i);
        DRV[i]->disable();
        BLDCMotor *m = MOT[i];
        m->linkDriver(DRV[i]);
        m->linkSensor(ENC[i]);
        m->controller        = MotionControlType::angle;
        m->torque_controller = TorqueControlType::voltage;
        m->foc_modulation    = FOCModulationType::SinePWM;
        m->PID_velocity.P    = P_VEL;
        m->PID_velocity.I    = I_VEL;
        m->PID_velocity.D    = 0.0f;
        m->LPF_velocity.Tf   = TF_VEL_S;
        m->P_angle.P         = P_ANG;
        m->P_angle.D         = D_ANG;
        m->velocity_limit    = VEL_LIMITE_RAD_S;
        m->voltage_sensor_align = V_ALINEACION;
        fijar_uq_max(m, UQ_LAZO);
        m->useMonitoring(consola);
    }
    if (fallos == 0) { g_estado = EST_ARMADO; avisar(AV_ARMADO, -1, 0, 0, NULL); }
    else             { avisar(AV_ARMADO_FALLO, -1, fallos, 0, NULL); }
}

static void arrancar_produccion(void)
{
    g_estado = EST_ARRANCANDO;
    int ok[2] = { 0, 0 };
    for (int i = 0; i < 2; i++) {
        fijar_uq_max(MOT[i], UQ_LAZO);                   /* antes de init() */
        MOT[i]->init();                                  /* 1 s de esperas + habilita el driver */
        ok[i] = MOT[i]->initFOC(ZERO_ELECTRICO[i], SENTIDO_PRODUCCION);
    }
    if (ok[0] && ok[1]) {
        for (int i = 0; i < 2; i++) {
            ENC[i]->update();
            g_base[i] = MOT[i]->shaftAngle();
            MOT[i]->target = g_base[i];
            MOT[i]->PID_velocity.reset();
            MOT[i]->P_angle.reset();
            ENC[i]->seguidos = 0;
            MOT[i]->enable();
        }
        g_estado = EST_LAZO;
        avisar(AV_LAZO, -1, 0, 0, NULL);
    } else {
        parar_todo();
        g_estado = EST_ARMADO;
        avisar(AV_ARRANQUE_FALLO, -1, (uint8_t)((!ok[0]) | ((!ok[1]) << 1)), 0, NULL);
    }
}

static int64_t g_p2_t0 = 0;
static int     g_p2_turno = 0;

static void empezar_pasada2(void)
{
    memset(P2_n, 0, sizeof(P2_n));
    memset(P2_err, 0, sizeof(P2_err));
    P2_pasadas = 0; P2_calc_max = 0;
    for (int i = 0; i < 2; i++) {
        P2_ang_min[i] = 1e9f; P2_ang_max[i] = -1e9f; P2_vel_max[i] = 0.0f; P2_uq_max[i] = 0.0f;
        ENC[i]->n_captura = 0;
        ENC[i]->err_captura = 0;
        ENC[i]->captura = P2[i][P2_CLASE];
    }
    g_p2_turno = 0;
    g_p2_t0 = esp_timer_get_time();
    g_midiendo = 2;
    avisar(AV_P2_EMPIEZA, -1, 0, 0, NULL);
}

static void aplicar_orden(orden_t o)
{
    const int est = g_estado;
    switch (o) {
    case ORD_PASADA1:
        if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, 0, 0, "la pasada 1 es con los motores PARADOS: pulsa ESPACIO"); break; }
        if (g_midiendo)                                { avisar(AV_RECHAZO, -1, 0, 0, "ya hay una pasada midiendo"); break; }
        g_midiendo = 1;
        pasada1();
        g_midiendo = 0;
        avisar(AV_P1_LISTA, -1, 0, 0, NULL);
        break;
    case ORD_ARMAR:
        if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, 0, 0, "ya estaba armado"); break; }
        armar();
        break;
    case ORD_ARRANCAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, 0, 0, "no esta armado: pulsa i primero"); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, 0, 0, "el lazo ya esta cerrado o arrancando"); break; }
        avisar(AV_ARRANCANDO, -1, 0, 0, NULL);
        arrancar_produccion();
        break;
    case ORD_PASADA2:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, 0, 0, "la pasada 2 necesita el lazo cerrado: i y luego g"); break; }
        if (g_midiendo)      { avisar(AV_RECHAZO, -1, 0, 0, "ya hay una pasada midiendo"); break; }
        empezar_pasada2();
        break;
    case ORD_PARAR:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, 0, 0, "no esta armado: no hay nada que parar"); break; }
        parar_todo();
        if (g_midiendo == 2) { fin_captura(); g_midiendo = 0; }
        g_estado = EST_ARMADO;
        avisar(AV_PARA, -1, 0, 0, NULL);
        break;
    }
}

static void tarea_trabajo(void *arg)
{
    (void)arg;
    int64_t vel_alta_us[2] = { 0, 0 };
    int64_t t_prev = esp_timer_get_time();

    for (;;) {
        orden_t o;
        bool orden = false;
        while (xQueueReceive(q_orden, &o, 0) == pdTRUE) { aplicar_orden(o); orden = true; }
        const int64_t t0 = esp_timer_get_time();
        if (orden) t_prev = t0;
        const int64_t dt = t0 - t_prev;
        t_prev = t0;

        if (g_estado == EST_LAZO) {
            const bool p2 = (g_midiendo == 2);
            if (p2) {
                const bool alto = ((((t0 - g_p2_t0) / PASO_OBJ_US) & 1) == 0);   /* empieza en +20 */
                for (int i = 0; i < 2; i++) MOT[i]->target = g_base[i] + (alto ? OBJ_AMPLITUD_RAD : 0.0f);
            }

            for (int i = 0; i < 2; i++) {
                MOT[i]->loopFOC();          /* aqui dentro va la lectura (a), cronometrada por dentro */
                MOT[i]->move();
            }

            /* (b) con los motores girando: UNA lectura por pasada, alternando bus */
            if (p2) {
                const int b = g_p2_turno;
                g_p2_turno ^= 1;
                if (P2_n[b][P2_ANTIGUO] < N_REP) {
                    uint8_t buf[2];
                    const int64_t a0 = esp_timer_get_time();
                    const esp_err_t r = g_dev_antiguo[b] ? i2c_bus_read_bytes(g_dev_antiguo[b], REG_RAW_ANGLE, 2, buf) : ESP_FAIL;
                    const int64_t a1 = esp_timer_get_time();
                    P2[b][P2_ANTIGUO][P2_n[b][P2_ANTIGUO]] = sat16(a1 - a0);
                    P2_n[b][P2_ANTIGUO]++;
                    if (r != ESP_OK) P2_err[b][P2_ANTIGUO]++;
                }
                for (int i = 0; i < 2; i++) {
                    const float ang = (MOT[i]->shaft_angle - g_base[i]) * RAD_A_GRADOS;
                    if (ang < P2_ang_min[i]) P2_ang_min[i] = ang;
                    if (ang > P2_ang_max[i]) P2_ang_max[i] = ang;
                    if (fabsf(MOT[i]->shaft_velocity) > P2_vel_max[i]) P2_vel_max[i] = fabsf(MOT[i]->shaft_velocity);
                    if (fabsf(MOT[i]->voltage.q) > P2_uq_max[i]) P2_uq_max[i] = fabsf(MOT[i]->voltage.q);
                }
                P2_pasadas++;
                const uint32_t calc = (uint32_t)(esp_timer_get_time() - t0);
                if (calc > P2_calc_max) P2_calc_max = calc;

                if (ENC[0]->n_captura >= N_REP && ENC[1]->n_captura >= N_REP &&
                    P2_n[0][P2_ANTIGUO] >= N_REP && P2_n[1][P2_ANTIGUO] >= N_REP) {
                    for (int i = 0; i < 2; i++) {
                        P2_n[i][P2_CLASE]   = ENC[i]->n_captura;
                        P2_err[i][P2_CLASE] = ENC[i]->err_captura;
                    }
                    P2_t_ms = (uint32_t)((esp_timer_get_time() - g_p2_t0) / 1000);
                    fin_captura();
                    g_midiendo = 0;
                    avisar(AV_P2_LISTA, -1, 0, 0, NULL);
                }
            }

            /* Cortes automaticos (los de la fase 11) */
            for (int i = 0; i < 2 && g_estado == EST_LAZO; i++) {
                BLDCMotor *m = MOT[i];
                const float err = m->target - m->shaft_angle;
                if (fabsf(err) > CORTE_ERR_RAD) {
                    cortar(i, CORTE_ERROR, err * RAD_A_GRADOS);
                } else if (ENC[i]->seguidos >= CORTE_I2C_SEGUIDAS) {
                    cortar(i, CORTE_I2C, (float)ENC[i]->seguidos);
                } else {
                    if (fabsf(m->shaft_velocity) > CORTE_VEL_RAD_S) vel_alta_us[i] += dt;
                    else                                            vel_alta_us[i] = 0;
                    if (vel_alta_us[i] >= CORTE_VEL_US) cortar(i, CORTE_VELOCIDAD, m->shaft_velocity);
                }
            }
            const uint32_t calc = (uint32_t)(esp_timer_get_time() - t0);
            if (calc > CORTE_PASADA_US && g_estado == EST_LAZO) cortar(-1, CORTE_PASADA, (float)calc);
        } else {
            vel_alta_us[0] = vel_alta_us[1] = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_LAZO_MS));
    }
}

/* ===================== TAREA DE CONSOLA (nucleo 1) ======================= */

typedef struct { uint32_t n, med, min, max, p90, p99, p999; uint32_t tramo[N_TRAMOS]; } est_t;
static uint16_t s_ord[N_REP];

static int cmp_u16(const void *a, const void *b)
{
    const uint16_t x = *(const uint16_t *)a, y = *(const uint16_t *)b;
    return (x > y) - (x < y);
}

static void estadistica(const uint16_t *x, uint32_t n, est_t *e)
{
    memset(e, 0, sizeof(*e));
    if (n == 0) return;
    if (n > N_REP) n = N_REP;
    memcpy(s_ord, x, n * sizeof(uint16_t));
    qsort(s_ord, n, sizeof(uint16_t), cmp_u16);
    e->n   = n;
    e->min = s_ord[0];
    e->max = s_ord[n - 1];
    e->med = (n % 2) ? s_ord[n / 2] : (uint32_t)((s_ord[n / 2 - 1] + s_ord[n / 2] + 1) / 2);
    e->p90  = s_ord[(n * 900 + 999) / 1000 - 1];     /* rango mas cercano */
    e->p99  = s_ord[(n * 990 + 999) / 1000 - 1];
    e->p999 = s_ord[(n * 999 + 999) / 1000 - 1];
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t t = s_ord[i] / 100u;
        e->tramo[t < N_TRAMOS - 1 ? t : N_TRAMOS - 1]++;
    }
}

static void imprimir_est(const char *pasada, int b, const char *nombre, const est_t *e, uint32_t err)
{
    char h[96] = "";
    for (int k = 0; k < N_TRAMOS; k++) {
        char uno[12];
        snprintf(uno, sizeof(uno), k ? "|%" PRIu32 : "%" PRIu32, e->tramo[k]);
        strncat(h, uno, sizeof(h) - strlen(h) - 1);
    }
    ESP_LOGI(TAG, "MEDIDA %s | %s | %s | n %" PRIu32 " fallos %" PRIu32 " | mediana %" PRIu32 " min %" PRIu32
                  " max %" PRIu32 " p90 %" PRIu32 " p99 %" PRIu32 " p99,9 %" PRIu32 " us | tramos de 100 us "
                  "(0-99|...|900-999|>=1000): %s",
             pasada, BUS[b].nombre, nombre, e->n, err, e->med, e->min, e->max, e->p90, e->p99, e->p999, h);
}

static void imprimir_pasada1(void)
{
    ESP_LOGW(TAG, "================= PASADA 1: motores PARADOS, %d repeticiones intercaladas por medida y bus =================", N_REP);
    imprimir_buses();
    for (int b = 0; b < 2; b++) {
        est_t e[N_MED];
        for (int m = 0; m < N_MED; m++) {
            estadistica(P1[b][m], N_REP, &e[m]);
            imprimir_est("P1", b, NOMBRE_MED[m], &e[m], P1_err[b][m]);
        }
        /* Capas, con medianas (las diferencias de maximos no son capas) */
        const int d = (int)e[M_NOOP].med;
        const int dif_ab = (int)e[M_CLASE].med - (int)e[M_ANTIGUO].med;
        const int dif_bc = (int)e[M_ANTIGUO].med - (int)e[M_NUEVO].med;
        const int c_neto = (int)e[M_NUEVO].med - d;
        const int dif_91 = (int)e[M_N9].med - (int)e[M_N1].med;
        const float t_bit = (dif_91 > 0) ? (float)dif_91 / (float)PERIODOS_EXTRA : 0.0f;
        const float khz_ef = (t_bit > 0.0f) ? 1000.0f / t_bit : 0.0f;
        const float cable = t_bit * (float)PERIODOS_LECTURA_2B;
        ESP_LOGW(TAG, "CAPAS P1 %s (medianas) | cronometro (d) %d us | clase - antiguo (a-b) %+d us | antiguo - nuevo "
                      "(b-c) %+d us | transaccion con el driver nuevo sin cronometro (c-d) %d us | reloj EFECTIVO "
                      "(e9-e1 = %d us / %d periodos) %.2f us por periodo = %.0f kHz | cable estimado para 2 B "
                      "(%d periodos) %.0f us -> sobrecoste fijo estimado (c-d-cable) %.0f us",
                 BUS[b].nombre, d, dif_ab, dif_bc, c_neto, dif_91, PERIODOS_EXTRA, (double)t_bit, (double)khz_ef,
                 PERIODOS_LECTURA_2B, (double)cable, (double)((float)c_neto - cable));
        if (P1_conf_ok[b]) {
            const uint8_t c7 = P1_conf[b][7], c8 = P1_conf[b][8];
            ESP_LOGW(TAG, "AS5600 %s (lectura de 0x00..0x08) | ZMCO %u | CONF 0x%02X%02X: WD %u, FTH %u, SF %u, PWMF %u, "
                          "OUTS %u, HYST %u, PM %u (PM 0 = modo normal, sin sondeo de bajo consumo) | STATUS 0x%02X "
                          "(MD %u ML %u MH %u)",
                     BUS[b].nombre, (unsigned)(P1_conf[b][0] & 0x03), c7, c8, (unsigned)((c7 >> 5) & 1),
                     (unsigned)((c7 >> 2) & 7), (unsigned)(c7 & 3), (unsigned)((c8 >> 6) & 3), (unsigned)((c8 >> 4) & 3),
                     (unsigned)((c8 >> 2) & 3), (unsigned)(c8 & 3), P1_status[b], (unsigned)((P1_status[b] >> 5) & 1),
                     (unsigned)((P1_status[b] >> 4) & 1), (unsigned)((P1_status[b] >> 3) & 1));
        } else {
            ESP_LOGE(TAG, "AS5600 %s: no se ha podido leer el CONF (todas las lecturas de 9 B fallaron)", BUS[b].nombre);
        }
    }
    const esp_reset_reason_t mot = esp_reset_reason();
    ESP_LOGW(TAG, "FIN PASADA 1 | tick %d Hz | CPU %d MHz (configurada) | ESP-IDF %s | reset %d (%s) | IMU, servos, "
                  "vigilante y barridos: NO arrancados por este programa",
             (int)configTICK_RATE_HZ, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, esp_get_idf_version(), (int)mot, nombre_reset(mot));
}

static void imprimir_pasada2(void)
{
    ESP_LOGW(TAG, "================= PASADA 2: los DOS motores en LAZO CERRADO, lazo %d ms (%d Hz), Uq max %.1f V, "
                  "0 / +20 grados cada %d s =================",
             PERIODO_LAZO_MS, 1000 / PERIODO_LAZO_MS, (double)UQ_LAZO, PASO_OBJ_US / 1000000);
    imprimir_buses();
    for (int b = 0; b < 2; b++) {
        est_t e;
        estadistica(P2[b][P2_CLASE], P2_n[b][P2_CLASE], &e);
        imprimir_est("P2", b, "(a) clase: AS5600::getSensorAngle() DENTRO del lazo", &e, P2_err[b][P2_CLASE]);
        estadistica(P2[b][P2_ANTIGUO], P2_n[b][P2_ANTIGUO], &e);
        imprimir_est("P2", b, "(b) envoltorio antiguo: i2c_bus_read_bytes 0x0C 2 B (en el lazo, tras los motores)", &e,
                     P2_err[b][P2_ANTIGUO]);
    }
    for (int i = 0; i < 2; i++) {
        ESP_LOGW(TAG, "MOVIMIENTO P2 %s | eje entre %+.1f y %+.1f grados respecto al inicial | |w| max %.2f rad/s | "
                      "|Uq| max %.2f V (limite %.1f V)",
                 FOC[i].nombre, (double)P2_ang_min[i], (double)P2_ang_max[i], (double)P2_vel_max[i],
                 (double)P2_uq_max[i], (double)UQ_LAZO);
    }
    const esp_reset_reason_t mot = esp_reset_reason();
    ESP_LOGW(TAG, "FIN PASADA 2 | %" PRIu32 " pasadas del lazo en %" PRIu32 " ms | pasada max %" PRIu32 " us (con la "
                  "lectura (b) extra) | errores I2C desde el arranque ENC1 %" PRIu32 " ENC2 %" PRIu32 " | cortes %" PRIu32
                  " | estado %s | reset %d (%s)",
             P2_pasadas, P2_t_ms, P2_calc_max, enc1.errores, enc2.errores, g_cortes, NOMBRE_ESTADO[g_estado],
             (int)mot, nombre_reset(mot));
}

static const char *texto_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:     return "error de posicion de mas de media vuelta";
    case CORTE_VELOCIDAD: return "velocidad > 20 rad/s durante 100 ms (EMBALADO)";
    case CORTE_I2C:       return "5 lecturas I2C fallidas seguidas";
    case CORTE_PASADA:    return "PASADA LARGA (> 20 ms): lazo bloqueado";
    default:              return "?";
    }
}

static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(q_aviso, &a, 0) == pdTRUE) {
        switch (a.cod) {
        case AV_P1_LISTA:   imprimir_pasada1(); break;
        case AV_P2_LISTA:   imprimir_pasada2(); break;
        case AV_P2_EMPIEZA:
            ESP_LOGW(TAG, "PASADA 2 EN MARCHA: los dos ejes alternan 0 / +20 grados cada 1 s mientras se recogen "
                          "1000 lecturas (a) y (b) por bus (unos 7-10 s). No toques el banco");
            break;
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 (MCPWM grupo 0, ENC1) y FOC2 (grupo 1, ENC2), DESHABILITADOS. V_alim "
                          "declarada %.1f V, limite del driver %.1f V. Pulsa g", (double)V_ALIM_DECLARADA,
                     (double)V_LIMITE_DRIVER);
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO (mascara %u): trae el volcado", (unsigned)a.motivo);
            break;
        case AV_ARRANCANDO:
            ESP_LOGW(TAG, "ARRANQUE DE PRODUCCION: init() + initFOC(%.4f, CCW) e initFOC(%.4f, CCW), ~4 s. El eje NO "
                          "debe moverse; NO pueden salir 'MOT: sensor_direction==', 'MOT: PP check:' ni 'MOT: Zero "
                          "elec. angle:' ('MOT: Align sensor.' sale siempre y es normal)",
                     (double)ZERO_ELECTRICO[0], (double)ZERO_ELECTRICO[1]);
            break;
        case AV_LAZO:
            ESP_LOGW(TAG, "LAZO CERRADO: los dos motores sujetan su posicion, lazo %d ms (%d Hz), Uq max %.1f V. "
                          "Pulsa 2 para la pasada 2", PERIODO_LAZO_MS, 1000 / PERIODO_LAZO_MS, (double)UQ_LAZO);
            break;
        case AV_ARRANQUE_FALLO:
            ESP_LOGE(TAG, "ARRANQUE DE PRODUCCION FALLIDO (mascara %u): no se cierra el lazo", (unsigned)a.motivo);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos a 0 (sin par). La bateria SIGUE puesta");
            break;
        case AV_CORTE:
            ESP_LOGE(TAG, "CORTE AUTOMATICO %s: %s (valor %.2f). Motores deshabilitados%s",
                     (a.motor >= 0 && a.motor < 2) ? FOC[a.motor].nombre : "-", texto_corte(a.motivo),
                     (double)a.valor, " (si habia una pasada 2 en curso, se ha cancelado)");
            break;
        case AV_RECHAZO:
            ESP_LOGW(TAG, "orden rechazada: %s", a.txt ? a.txt : "?");
            break;
        default:
            break;
        }
    }
}

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: 1 PASADA 1 (motores parados) | i ARMAR | g ARRANQUE DE PRODUCCION + LAZO | 2 PASADA 2 "
                  "(motores girando) | ESPACIO parar | h ayuda");
}

static void estado(void)
{
    reloj_t r0, r1;
    leer_reloj(0, &r0);
    leer_reloj(1, &r1);
    const esp_reset_reason_t mot = esp_reset_reason();
    ESP_LOGI(TAG, "ESTADO t %.0f s | %s | lazo %d ms (%d Hz) | Uq max %.1f V | ENC1 %+8.2f gr err %" PRIu32
                  " | ENC2 %+8.2f gr err %" PRIu32 " | reloj programado %.1f/%.1f kHz | mismo bus %s/%s | cortes %"
                  PRIu32 " | reset %d (%s)",
             (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[g_estado], PERIODO_LAZO_MS,
             1000 / PERIODO_LAZO_MS, (double)UQ_LAZO, (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores, (double)r0.khz, (double)r1.khz,
             g_mismo_bus[0] ? "SI" : "NO", g_mismo_bus[1] ? "SI" : "NO", g_cortes, (int)mot, nombre_reset(mot));
}

static void enviar(orden_t o)
{
    if (xQueueSend(q_orden, &o, 0) != pdTRUE) ESP_LOGW(TAG, "cola de ordenes llena: repite la tecla");
}

static void tecla(char c)
{
    switch (c) {
    case '1': ESP_LOGW(TAG, "PASADA 1 en marcha (unos segundos): no toques el banco"); enviar(ORD_PASADA1); break;
    case 'i': enviar(ORD_ARMAR); break;
    case 'g': enviar(ORD_ARRANCAR); break;
    case '2': enviar(ORD_PASADA2); break;
    case ' ': enviar(ORD_PARAR); break;
    case 'h':
    case '?': ayuda(); imprimir_buses(); break;
    case '\r':
    case '\n': break;
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?', (unsigned)(uint8_t)c);
        break;
    }
}

static bool g_teclado_ok = false;

static void leer_teclado(void)
{
    static char    ultima = 0;
    static int64_t t_ultima = 0;
    if (!g_teclado_ok) return;
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (r <= 0) return;
    const int64_t ahora = esp_timer_get_time();
    if (ahora < (int64_t)IGNORAR_TECLAS_MS * 1000 || r > MAX_BYTES_LECTURA) {
        ESP_LOGW(TAG, "DESCARTADOS %d bytes (eco del PC o rafaga): no son teclas", r);
        return;
    }
    for (int j = 0; j < r; j++) {
        const char c = (char)buf[j];
        if (c == ultima && (ahora - t_ultima) < AUTOREPETICION_US) { t_ultima = ahora; continue; }   /* autorrepeticion */
        ultima = c;
        t_ultima = ahora;
        tecla(c);
    }
}

static void tarea_consola(void *arg)
{
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    int64_t t_estado = esp_timer_get_time();
    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_CONSOLA_MS));
        leer_teclado();
        imprimir_avisos();
        const int64_t ahora = esp_timer_get_time();
        if (!g_midiendo && (ahora - t_estado) >= (int64_t)PERIODO_ESTADO_MS * 1000) {   /* nada de lineas mientras mide */
            estado();
            t_estado = ahora;
        }
    }
}

static bool teclado_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {};
        cfg.tx_buffer_size = 2048;
        cfg.rx_buffer_size = 256;
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) return false;
    }
    usb_serial_jtag_vfs_use_driver();
    return true;
}

/* ================================ main =================================== */

extern "C" void app_main(void)
{
    const esp_reset_reason_t mot = esp_reset_reason();
    ESP_LOGI(TAG, "=== MEDIDA POR CAPAS DE LA LECTURA I2C DEL AS5600 (variante de banco; HEAD = fase 11) ===");
    ESP_LOGI(TAG, "ESP-IDF %s | tick %d Hz | CPU %d MHz | reset %d (%s) | %d repeticiones por medida | I2C a %d kHz "
                  "(el de la clase; no se cambia)",
             esp_get_idf_version(), (int)configTICK_RATE_HZ, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, (int)mot,
             nombre_reset(mot), N_REP, I2C_HZ / 1000);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i");

    q_orden = xQueueCreate(8, sizeof(orden_t));
    q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (q_orden == NULL || q_aviso == NULL) { ESP_LOGE(TAG, "sin colas: el programa se queda quieto"); return; }

    /* 1) La clase abre los dos buses (desde app_main = nucleo 0, como la fase 11) */
    enc1.init();
    enc2.init();
    /* 2) (b) y (c) sobre esos mismos buses */
    preparar_dispositivos();
    imprimir_buses();

    g_teclado_ok = teclado_init();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");
    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si un motor acelera solo o algo huele: BATERIA FUERA");

    if (xTaskCreatePinnedToCore(tarea_trabajo, "trabajo", 8192, NULL, 5, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_consola, "consola", 6144, NULL, 2, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
    }
}

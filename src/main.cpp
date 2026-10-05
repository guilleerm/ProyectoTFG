/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM)
 *  Ensayo de la fase 6 - lectura de angulo de los dos encoders (2x AS5600)
 * ===========================================================================
 *
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 5 (barrido I2C), que sigue
 *  recuperable con `git show feb9113:src/main.cpp` (ejecucion que cerro la
 *  fase 5) y `git show 88a1623:src/main.cpp` (prueba de 10 min sin pull-ups
 *  internos). Los de las fases anteriores: fase 4 `git show bd0dfb3:src/main.cpp`,
 *  fase 3 `git show 7e9f231:src/main.cpp`. Las cifras de esas fases las
 *  produjeron ESOS programas, no este.
 *
 *  QUE HACE ESTE PROGRAMA (resumen para poder defenderlo)
 *  ---------------------------------------------------------------------------
 *  Lee, cada 10 ms y A LA VEZ, el angulo de los dos AS5600 con la clase
 *  `AS5600` de esp_simplefoc (la misma que usara el lazo cerrado de la fase
 *  10) y, junto a cada angulo, el registro STATUS del sensor, que dice si ve
 *  el iman. Cada segundo imprime una linea por encoder y una de resumen, todas
 *  con el mismo numero de linea `n`, para que el alumno apunte en que `n`
 *  empieza y acaba cada mitad del ensayo.
 *
 *      Bus   SDA      SCL      Puerto      Constructor (OJO: SCL antes que SDA)
 *      ENC1  GPIO42   GPIO41   I2C_NUM_0   AS5600(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42)
 *      ENC2  GPIO40   GPIO39   I2C_NUM_1   AS5600(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40)
 *
 *  TRAMPA DEL CONSTRUCTOR: la firma es AS5600(i2c_port_t, gpio_num_t scl_io,
 *  gpio_num_t sda_io) (components/esp_simplefoc/port/angle_sensor/as5600.h,
 *  linea 22). Escribirlo "natural" (SDA primero) cruza las lineas del bus: el
 *  encoder se queda mudo y la clase NO da error (su getSensorAngle() devuelve
 *  -1 y ya). Por eso el arranque imprime los dos GPIO tal como se los pasamos.
 *
 *  QUE SE COMPRUEBA (criterios del plan, §FASE 6)
 *  ---------------------------------------------------------------------------
 *   1) 0-360 grados continuos al girar a mano: el programa reparte la vuelta
 *      en 36 sectores de 10 grados y cuenta cuantos ha visitado el angulo
 *      (`cob k/36`) y cuantas vueltas acumula (`vueltas`). Una vuelta completa
 *      sin huecos da `cob 36/36` y |vueltas| >= 1.
 *   2) Sin saltos ni valores congelados: `dmax` es el mayor cambio entre dos
 *      lecturas seguidas (10 ms) y `saltos` cuenta los que pasan de
 *      UMBRAL_SALTO_DEG; `rep_max` es el rato mas largo que el angulo ha
 *      repetido exactamente el mismo valor (si se esta girando y sale grande,
 *      el valor esta congelado).
 *   3) MD = 1, ML = 0, MH = 0 en STATUS: impreso en cada linea.
 *   4) Iman centrado y a 0,5-3 mm (datasheet del AS5600, "Magnetic
 *      Requirements"): la distancia la mide el alumno; el programa da la
 *      senal electrica que la acompana, el AGC (0-128 a 3,3 V; datasheet: en
 *      el centro del rango es lo mas robusto) y la MAGNITUDE del CORDIC.
 *      AGC al tope (128) o ML = 1 -> demasiado lejos o debil; MH = 1 ->
 *      demasiado cerca.
 *
 *  "TRAMO VALIDO": racha de lecturas seguidas, todas leidas sin error y con
 *  MD = 1, ML = 0, MH = 0. Los criterios 1 y 2 se cuentan DENTRO del tramo
 *  (cobertura, vueltas, saltos) y empiezan de cero cada vez que empieza un
 *  tramo nuevo; asi, cuando el iman pasa de ENC1 a ENC2, la cuenta de ENC2
 *  arranca limpia. Al cerrarse un tramo se imprime su resumen con los `n`
 *  de inicio y fin.
 *
 *  POR QUE SE LEEN LOS DOS A LA VEZ (el control de la prueba)
 *  ---------------------------------------------------------------------------
 *  Solo hay un iman. Primera mitad: iman en ENC1 (ENC1 MD = 1; ENC2 sin iman,
 *  MD = 0, ML = 1). Segunda mitad: el mismo iman en ENC2 (ENC2 MD = 1; ENC1
 *  pasa a MD = 0, ML = 1). Mismo codigo, mismo sensor, y el bit cambia segun
 *  donde este el iman: eso demuestra que el bit MD lo pone el iman y no un
 *  fallo de lectura, en los dos sentidos.
 *
 *  COMO SE LEE STATUS SI LA CLASE NO LO EXPONE
 *  ---------------------------------------------------------------------------
 *  La clase solo lee RAW ANGLE (0x0C-0x0D) y guarda su bus y su dispositivo
 *  como miembros privados (as5600.h, lineas 50-51). Para leer STATUS (0x0B),
 *  AGC (0x1A) y MAGNITUDE (0x1B-0x1C) el programa abre, DESPUES de
 *  `init()`, un dispositivo propio en 0x36 sobre el MISMO puerto con el API
 *  de `i2c_bus`. Leido en managed_components/espressif__i2c_bus/i2c_bus_v2.c
 *  (lineas 104-113): si el puerto ya esta abierto, `i2c_bus_create()`
 *  devuelve el MISMO bus que creo la clase e imprime "I2C Bus V2 uses the
 *  externally initialized bus handle". Esa linea en el arranque es, de paso,
 *  la prueba de que la clase tomo el bus (limite 4 de la fase 5).
 *  Efectos secundarios de esa rama (leidos en el mismo codigo, no afectan al
 *  ensayo): crea un mutex nuevo para el bus y pone su cuenta de dispositivos a
 *  0. Como este programa NUNCA llama a `deinit()` ni a `i2c_bus_delete()`, la
 *  cuenta no se usa. Todas las lecturas salen de una sola tarea, una detras de
 *  otra, asi que no hay dos transacciones a la vez en el mismo bus.
 *
 *  POR QUE CADA 10 ms Y NO MAS RAPIDO
 *  ---------------------------------------------------------------------------
 *  El sdkconfig del proyecto tiene CONFIG_FREERTOS_HZ=100 (1 tick = 10 ms) y
 *  NO se cambia aqui: las medidas de la fase 7 (IMU) se hicieron con ese
 *  valor. El plan lo exige a 1000 para el motor (fase 9); se cambiara alli.
 *  Para un giro a mano sobra: una vuelta por segundo son 3,6 grados por
 *  lectura, y el umbral de salto (60 grados en 10 ms = 6000 grados/s, unas
 *  16,7 vueltas/s) queda muy por encima de cualquier giro a mano.
 *
 *  El programa solo lee: no escribe en ningun registro del AS5600, no alimenta
 *  ningun driver y no mueve ningun motor.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "as5600.h"                 /* clase AS5600 de esp_simplefoc */
#include "driver/gpio.h"
#include "driver/i2c_master.h"      /* solo para i2c_master_get_bus_handle(): consulta, no abre nada */
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "fase6";

/* ---- Registros del AS5600 (datasheet, mapa de registros) ---- */
#define AS5600_ADDR        0x36
#define AS5600_REG_STATUS  0x0B
#define AS5600_REG_AGC     0x1A
#define AS5600_REG_MAG_H   0x1B         /* MAGNITUDE(11:8) en 0x1B, (7:0) en 0x1C */
#define AS5600_MD          (1u << 5)    /* iman detectado */
#define AS5600_ML          (1u << 4)    /* ganancia al maximo: iman demasiado debil */
#define AS5600_MH          (1u << 3)    /* ganancia al minimo: iman demasiado fuerte */
#define AGC_TOPE_3V3       128          /* tope del AGC en modo 3,3 V (datasheet, "AGC Register") */

/* Mismo PI que usa la clase (as5600.cpp, linea 10), para deshacer su conversion
 * a radianes y recuperar la cuenta de 12 bits exacta. */
#define PI_CLASE           3.14159265358979f

/* ---- Parametros del ensayo (definidos por este programa, no son medidas) ---- */
#define MUESTREO_TICKS     1            /* 1 tick = 10 ms con CONFIG_FREERTOS_HZ=100 */
#define MUESTRAS_POR_LINEA 100          /* una linea por encoder cada 100 lecturas = 1 s */
#define AGC_CADA           10           /* AGC y MAGNITUDE cada 10 lecturas (100 ms) */
#define UMBRAL_SALTO_DEG   60.0f        /* cambio entre dos lecturas seguidas que se cuenta como salto */
#define N_SECTORES         36           /* sectores de 10 grados para la cobertura de la vuelta */
#define MAX_AVISOS_SALTO   5            /* avisos de salto impresos por encoder y linea (el resto solo se cuenta) */
#define TASK_STACK         6144

/* Descripcion fija de cada encoder. El constructor recibe (puerto, SCL, SDA). */
static AS5600 enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42);   /* ENC1: SCL 41, SDA 42 */
static AS5600 enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40);   /* ENC2: SCL 39, SDA 40 */
/* Nota: son objetos globales, asi que sus miembros empiezan a cero antes de que
 * corra el constructor (inicializacion estatica de C++). Si `init()` fallara
 * antes de crear su dispositivo, este quedaria a NULL y getSensorAngle()
 * devolveria -1 (i2c_bus_read_bytes rechaza un dispositivo NULL) en vez de
 * colgarse. El programa cuenta ese -1 como error. */

typedef struct {
    const char  *nombre;
    AS5600      *sensor;
    i2c_port_t   puerto;
    const char  *puerto_txt;
    gpio_num_t   scl;
    gpio_num_t   sda;
} enc_def_t;

static const enc_def_t ENC[2] = {
    { "ENC1", &enc1, I2C_NUM_0, "I2C_NUM_0", GPIO_NUM_41, GPIO_NUM_42 },
    { "ENC2", &enc2, I2C_NUM_1, "I2C_NUM_1", GPIO_NUM_39, GPIO_NUM_40 },
};

/* Estado de cada encoder a lo largo del ensayo. */
typedef struct {
    i2c_bus_device_handle_t dev;     /* dispositivo propio para STATUS/AGC/MAGNITUDE */
    bool     clase_tiene_bus;        /* el puerto quedo abierto tras init() de la clase */

    /* lectura anterior (para el cambio entre lecturas seguidas) */
    bool     ant_leida;              /* angulo y STATUS leidos sin error */
    bool     ant_valida;             /* leida y con MD=1 ML=0 MH=0 */
    float    ant_deg;
    uint32_t rep_ms;                 /* cuanto lleva el angulo repitiendo el mismo valor */

    /* acumulados de la linea en curso (se ponen a cero cada segundo) */
    uint32_t l_muestras, l_md, l_err;
    float    l_dmax, l_barrido;
    uint32_t l_rep_max_ms;
    uint8_t  l_st_primero, l_st_ultimo, l_st_cambia;
    bool     l_st_hay;
    int      l_agc_min, l_agc_max, l_mag_min, l_mag_max;
    float    l_deg_ultimo;
    bool     l_deg_hay;
    uint32_t l_avisos;

    /* tramo valido en curso */
    bool     t_activo;
    uint32_t t_n_inicio;
    uint64_t t_sectores;             /* bit k = sector k visitado (k = 0..35) */
    float    t_giro_deg;             /* giro acumulado con signo */
    uint32_t t_saltos;
    uint32_t t_muestras;

    /* acumulados desde el arranque */
    uint32_t err_ang, err_st;        /* lecturas fallidas: angulo (-1 de la clase) y STATUS */
    uint32_t saltos_tramo_total;     /* saltos dentro de tramos validos (los que cuentan) */
    uint32_t saltos_fuera;           /* cambios grandes sin iman valido (ruido esperado, informativo) */
    uint32_t tramos;                 /* tramos validos empezados */
} enc_est_t;

static enc_est_t EST[2];

/* Nombre del motivo del ultimo reset (enumerado esp_reset_reason_t de ESP-IDF). */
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

/* Lleva una diferencia de angulos a (-180, 180]: asi el paso 359,9 -> 0,1
 * cuenta como +0,2 grados (la vuelta es continua) y no como -359,8. */
static float envolver(float d)
{
    while (d > 180.0f)   d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

static int sectores_visitados(uint64_t m)
{
    int k = 0;
    for (int i = 0; i < N_SECTORES; i++) if (m & (1ULL << i)) k++;
    return k;
}

/* Resultado de un tramo: vuelta completa = 36/36 sectores, al menos una
 * vuelta acumulada y ningun salto dentro del tramo. */
static bool giro_completo(const enc_est_t *e)
{
    return sectores_visitados(e->t_sectores) == N_SECTORES &&
           fabsf(e->t_giro_deg) >= 360.0f && e->t_saltos == 0;
}

static void reset_linea(enc_est_t *e)
{
    e->l_muestras = e->l_md = e->l_err = 0;
    e->l_dmax = e->l_barrido = 0.0f;
    e->l_rep_max_ms = 0;
    e->l_st_hay = false;
    e->l_st_cambia = 0;
    e->l_agc_min = e->l_mag_min = 100000;
    e->l_agc_max = e->l_mag_max = -1;
    e->l_deg_hay = false;
    e->l_avisos = 0;
}

static void cerrar_tramo(int i, uint32_t n)
{
    enc_est_t *e = &EST[i];
    if (!e->t_activo) return;
    e->t_activo = false;
    ESP_LOGI(TAG, "%s | FIN DE TRAMO VALIDO (n %" PRIu32 " a %" PRIu32 ", %" PRIu32 " lecturas) | cob %d/%d | "
                  "vueltas %+.2f | saltos %" PRIu32 " | giro completo %s",
             ENC[i].nombre, e->t_n_inicio, n, e->t_muestras, sectores_visitados(e->t_sectores), N_SECTORES,
             e->t_giro_deg / 360.0f, e->t_saltos, giro_completo(e) ? "SI" : "NO");
}

/* Una lectura de un encoder: angulo por la clase, STATUS por el dispositivo
 * propio y, cada AGC_CADA lecturas, AGC y MAGNITUDE. */
static void leer(int i, uint32_t k, uint32_t n)
{
    enc_est_t *e = &EST[i];
    const float periodo_ms = (float)(MUESTREO_TICKS * portTICK_PERIOD_MS);

    const float rad = ENC[i].sensor->getSensorAngle();   /* la clase lee RAW ANGLE 0x0C-0x0D */
    const bool ang_ok = (rad >= 0.0f);                    /* la clase devuelve -1 si falla el I2C */
    uint8_t st = 0;
    const bool st_ok = (e->dev != NULL) && (i2c_bus_read_byte(e->dev, AS5600_REG_STATUS, &st) == ESP_OK);

    if (!ang_ok) e->err_ang++;
    if (!st_ok)  e->err_st++;

    if ((k % AGC_CADA) == 0 && e->dev != NULL) {
        uint8_t agc = 0, mag[2] = {0, 0};
        if (i2c_bus_read_byte(e->dev, AS5600_REG_AGC, &agc) == ESP_OK &&
            i2c_bus_read_bytes(e->dev, AS5600_REG_MAG_H, 2, mag) == ESP_OK) {
            const int m = ((mag[0] & 0x0F) << 8) | mag[1];
            if (agc < e->l_agc_min) e->l_agc_min = agc;
            if (agc > e->l_agc_max) e->l_agc_max = agc;
            if (m < e->l_mag_min) e->l_mag_min = m;
            if (m > e->l_mag_max) e->l_mag_max = m;
        }
    }

    e->l_muestras++;
    const bool leida = ang_ok && st_ok;
    if (!leida) {
        e->l_err++;
        e->ant_leida = false;
        e->ant_valida = false;
        e->rep_ms = 0;
        cerrar_tramo(i, n);
        return;
    }

    /* STATUS de esta linea: primero, ultimo y bits que han cambiado */
    if (!e->l_st_hay) { e->l_st_primero = st; e->l_st_hay = true; }
    e->l_st_cambia |= (uint8_t)(st ^ e->l_st_primero);
    e->l_st_ultimo = st;
    const bool md = st & AS5600_MD, ml = st & AS5600_ML, mh = st & AS5600_MH;
    if (md) e->l_md++;
    const bool valida = md && !ml && !mh;

    const float deg = rad * 180.0f / PI_CLASE;
    e->l_deg_ultimo = deg;
    e->l_deg_hay = true;

    /* Cambio respecto a la lectura anterior */
    if (e->ant_leida) {
        const float d = envolver(deg - e->ant_deg);
        const float ad = fabsf(d);
        /* Valor repetido EXACTAMENTE: misma cuenta de 12 bits -> mismo float */
        if (deg == e->ant_deg) e->rep_ms += (uint32_t)periodo_ms;
        else                   e->rep_ms = 0;
        if (e->rep_ms > e->l_rep_max_ms) e->l_rep_max_ms = e->rep_ms;

        if (valida && e->ant_valida) {
            if (ad > e->l_dmax) e->l_dmax = ad;
            e->l_barrido += ad;
            e->t_giro_deg += d;
            if (ad > UMBRAL_SALTO_DEG) {
                e->t_saltos++;
                e->saltos_tramo_total++;
                if (e->l_avisos++ < MAX_AVISOS_SALTO) {
                    ESP_LOGW(TAG, "%s | SALTO con iman valido: %.1f -> %.1f grados (%+.1f en %.0f ms, umbral %.0f)",
                             ENC[i].nombre, e->ant_deg, deg, d, periodo_ms, UMBRAL_SALTO_DEG);
                }
            }
        } else if (ad > UMBRAL_SALTO_DEG) {
            e->saltos_fuera++;          /* sin iman el angulo es ruido: se cuenta, no es criterio */
        }
    }

    /* Tramo valido: empieza en la primera lectura valida tras una no valida */
    if (valida) {
        if (!e->t_activo) {
            e->t_activo = true;
            e->t_n_inicio = n;
            e->t_sectores = 0;
            e->t_giro_deg = 0.0f;
            e->t_saltos = 0;
            e->t_muestras = 0;
            e->tramos++;
            ESP_LOGI(TAG, "%s | EMPIEZA TRAMO VALIDO %" PRIu32 " en n %" PRIu32 " (MD=1 ML=0 MH=0)",
                     ENC[i].nombre, e->tramos, n);
        }
        int s = (int)(deg / (360.0f / N_SECTORES));
        if (s < 0) s = 0;
        if (s >= N_SECTORES) s = N_SECTORES - 1;
        e->t_sectores |= (1ULL << s);
        e->t_muestras++;
    } else {
        cerrar_tramo(i, n);
    }

    e->ant_leida = true;
    e->ant_valida = valida;
    e->ant_deg = deg;
}

/* Frase final de la linea de cada encoder (de mas grave a menos). */
static const char *lectura(const enc_est_t *e)
{
    if (!e->clase_tiene_bus)  return "LA CLASE NO TIENE EL BUS (ver arranque)";
    if (!e->l_st_hay)         return "SIN LECTURAS VALIDAS EN ESTA LINEA (errores I2C)";
    const uint8_t st = e->l_st_ultimo;
    const bool md = st & AS5600_MD, ml = st & AS5600_ML, mh = st & AS5600_MH;
    if (!md && ml)            return "SIN IMAN (MD=0, ML=1): angulo NO valido; lectura esperada sin iman, no es averia";
    if (!md)                  return "MD=0 sin ML: ni ve iman ni marca ganancia al maximo; mirar con calma";
    if (ml)                   return "IMAN DEBIL (ML=1): demasiado lejos o descentrado";
    if (mh)                   return "IMAN FUERTE (MH=1): demasiado cerca";
    if (e->l_agc_max >= AGC_TOPE_3V3) return "AGC AL TOPE (128): demasiado lejos o debil";
    if (e->l_agc_max >= 0 && e->l_agc_min == 0) return "AGC A CERO: demasiado cerca o fuerte";
    if (e->l_err)             return "IMAN OK pero hubo errores I2C en esta linea";
    return "IMAN OK (MD=1 ML=0 MH=0)";
}

static void informar(int i, uint32_t n)
{
    const enc_est_t *e = &EST[i];
    const uint8_t st = e->l_st_ultimo;
    char ang[24], agc[24], mag[24], tramo[96];

    if (e->l_deg_hay) {
        snprintf(ang, sizeof(ang), "%6.1f (raw %4d)", e->l_deg_ultimo,
                 (int)lroundf(e->l_deg_ultimo * 4096.0f / 360.0f) & 0x0FFF);
    } else {
        snprintf(ang, sizeof(ang), "  ERR");
    }
    if (e->l_agc_max >= 0) {
        snprintf(agc, sizeof(agc), "%d..%d", e->l_agc_min, e->l_agc_max);
        snprintf(mag, sizeof(mag), "%d..%d", e->l_mag_min, e->l_mag_max);
    } else {
        snprintf(agc, sizeof(agc), "ERR");
        snprintf(mag, sizeof(mag), "ERR");
    }
    if (e->t_activo) {
        snprintf(tramo, sizeof(tramo), "tramo %" PRIu32 ": cob %2d/%d vueltas %+6.2f saltos %" PRIu32 " giro_completo %s",
                 e->tramos, sectores_visitados(e->t_sectores), N_SECTORES, e->t_giro_deg / 360.0f,
                 e->t_saltos, giro_completo(e) ? "SI" : "NO");
    } else {
        snprintf(tramo, sizeof(tramo), "tramo --");
    }

    ESP_LOGI(TAG, "n %" PRIu32 " | %s | ang %s | STATUS 0x%02X MD=%d ML=%d MH=%d cambia 0x%02X | MD %" PRIu32 "/%" PRIu32
                  " | AGC %s | MAG %s | barrido %6.1f dmax %5.1f rep_max %" PRIu32 " ms | %s | %s",
             n, ENC[i].nombre, ang, st, (st & AS5600_MD) != 0, (st & AS5600_ML) != 0, (st & AS5600_MH) != 0,
             e->l_st_cambia, e->l_md, e->l_muestras, agc, mag, e->l_barrido, e->l_dmax, e->l_rep_max_ms,
             tramo, lectura(e));
}

/*
 * Tarea de lectura: una lectura de cada encoder cada MUESTREO_TICKS (10 ms) y,
 * cada MUESTRAS_POR_LINEA (1 s), dos lineas (ENC1, ENC2) y un resumen, las
 * tres con el mismo `n`.
 */
static void lectura_task(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1, k = 0;
    for (int i = 0; i < 2; i++) reset_linea(&EST[i]);

    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&ultimo, MUESTREO_TICKS);
        for (int i = 0; i < 2; i++) leer(i, k, n);
        k++;

        if ((k % MUESTRAS_POR_LINEA) == 0) {
            for (int i = 0; i < 2; i++) informar(i, n);
            ESP_LOGI(TAG, "n %" PRIu32 " | resumen | t %.1f s | saltos con iman ENC1 %" PRIu32 " ENC2 %" PRIu32
                          " | saltos sin iman (info) ENC1 %" PRIu32 " ENC2 %" PRIu32
                          " | err ang/STATUS ENC1 %" PRIu32 "/%" PRIu32 " ENC2 %" PRIu32 "/%" PRIu32
                          " | tramos ENC1 %" PRIu32 " ENC2 %" PRIu32 " | reset %d (%s)",
                     n, esp_timer_get_time() / 1e6,
                     EST[0].saltos_tramo_total, EST[1].saltos_tramo_total,
                     EST[0].saltos_fuera, EST[1].saltos_fuera,
                     EST[0].err_ang, EST[0].err_st, EST[1].err_ang, EST[1].err_st,
                     EST[0].tramos, EST[1].tramos, (int)motivo, nombre_reset(motivo));
            for (int i = 0; i < 2; i++) reset_linea(&EST[i]);
            n++;
        }
    }
}

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();

    ESP_LOGI(TAG, "=== FASE 6: lectura de angulo de los dos encoders (clase AS5600 + STATUS a mano) ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s", (int)motivo, nombre_reset(motivo));

    for (int i = 0; i < 2; i++) {
        const enc_def_t *d = &ENC[i];
        enc_est_t *e = &EST[i];

        ESP_LOGI(TAG, "%s: AS5600(%s, SCL GPIO%d, SDA GPIO%d) -> init() de la clase", d->nombre, d->puerto_txt,
                 (int)d->scl, (int)d->sda);
        d->sensor->init();   /* crea el bus con i2c_bus_create() y el dispositivo 0x36 (as5600.cpp, 28-46) */

        /* La clase no dice si init() ha ido bien (es void y sus miembros son
         * privados). Se comprueba desde fuera: si tomo el bus, el puerto esta
         * abierto en el driver i2c_master. Es una consulta: no abre nada. */
        i2c_master_bus_handle_t h = NULL;
        e->clase_tiene_bus = (i2c_master_get_bus_handle(d->puerto, &h) == ESP_OK);
        const float rad = d->sensor->getSensorAngle();
        if (e->clase_tiene_bus) {
            ESP_LOGI(TAG, "%s: la clase AS5600 HA TOMADO el bus %s | primera lectura: %s %.1f grados", d->nombre,
                     d->puerto_txt, rad >= 0.0f ? "OK" : "FALLA (-1)", rad >= 0.0f ? rad * 180.0f / PI_CLASE : -1.0f);
        } else {
            ESP_LOGE(TAG, "%s: la clase AS5600 NO ha tomado el bus %s (ver la linea de error de la etiqueta AS5600 "
                          "justo encima)", d->nombre, d->puerto_txt);
        }

        /* Dispositivo propio para STATUS/AGC/MAGNITUDE, sobre el bus de la clase.
         * Se espera la linea del componente "I2C Bus V2 uses the externally
         * initialized bus handle": i2c_bus_create() devuelve el bus que ya
         * abrio la clase (i2c_bus_v2.c, lineas 104-113). Mismos parametros que
         * la clase (400 kHz, resistencias de subida internas). */
        e->dev = NULL;
        if (e->clase_tiene_bus) {
            i2c_config_t conf = {};
            conf.mode = I2C_MODE_MASTER;
            conf.sda_io_num = d->sda;
            conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
            conf.scl_io_num = d->scl;
            conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
            conf.master.clk_speed = 400 * 1000;
            conf.clk_flags = 0;
            i2c_bus_handle_t bus = i2c_bus_create(d->puerto, &conf);
            if (bus != NULL) e->dev = i2c_bus_device_create(bus, AS5600_ADDR, 0);
            if (e->dev != NULL) {
                uint8_t st = 0;
                const bool ok = (i2c_bus_read_byte(e->dev, AS5600_REG_STATUS, &st) == ESP_OK);
                ESP_LOGI(TAG, "%s: dispositivo propio para STATUS creado sobre el mismo bus | STATUS inicial %s0x%02X",
                         d->nombre, ok ? "" : "(lectura FALLA) ", st);
            } else {
                ESP_LOGE(TAG, "%s: no se ha podido crear el dispositivo para STATUS (el angulo se lee igual, "
                              "pero sin STATUS la fase no se puede cerrar)", d->nombre);
            }
        }
    }

    ESP_LOGI(TAG, "lectura cada %u ms (CONFIG_FREERTOS_HZ=%d, sin cambiar), una linea por encoder cada %d lecturas",
             (unsigned)(MUESTREO_TICKS * portTICK_PERIOD_MS), (int)configTICK_RATE_HZ, MUESTRAS_POR_LINEA);
    ESP_LOGI(TAG, "salto = cambio > %.0f grados entre dos lecturas seguidas con iman valido; cobertura en %d sectores de %d grados",
             UMBRAL_SALTO_DEG, N_SECTORES, 360 / N_SECTORES);
    ESP_LOGI(TAG, "criterio: 0-360 continuos a mano (cob 36/36, |vueltas| >= 1, saltos 0), sin valores congelados, "
                  "MD=1 ML=0 MH=0, iman centrado a 0,5-3 mm (distancia: la mide el alumno)");

    if (xTaskCreate(lectura_task, "enc", TASK_STACK, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no se ha podido crear la tarea de lectura");
        return;
    }
    ESP_LOGI(TAG, "app_main termina; las lecturas salen de la tarea 'enc'");
}

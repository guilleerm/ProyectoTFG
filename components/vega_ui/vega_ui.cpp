/* ---- (fase 21) pegamento del modulo vega_ui: includes, etiqueta, estado compartido, prototipos ---- */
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
#include "shtp.h"               /* SHTP_BAD_SN (6): evento de transporte */
}

#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_hw.h"
#include "vega_lazo.h"
#include "vega_mando.h"
#include "vega_ui.h"

static const char *TAG = "robot";   /* la misma etiqueta en todo el programa: es la de las lineas de evidencia */
static vega_estado_t *E = NULL;        /* estado compartido: lo fija vega_ui_iniciar() al principio de app_main */
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);

/* funciones privadas del modulo (definidas mas abajo) */
static const char *texto_corte(uint8_t m);
static const char *nombre_corte(uint8_t m);
static const char *texto_eq_motivo(uint8_t m);
static const char *texto_eq_rechazo(uint8_t m);
static const char *texto_rechazo(uint8_t m);
static void recoger_ventana(vent_t *v, uint32_t *pasadas);
static void recoger_imu(imu_est_t *d);
static void resumen(const char *quien, uint32_t segundos);
static void imprimir_bloqueo(bool final);
static void imprimir_pulso(void);
static void texto_pos(char *b, size_t n, int on, float kx, float kxd, int signo, int comp_on, float uf, int vel10);
static void imprimir_seg(void);
static void imprimir_avisos(void);
static char en_mandada(int i);
static void marca(void);
static void tecla_captura(void);
static void tecla_pendulo(void);
static void pend_analizar(void);
static void imu_tick(void);
static void eq_linea(void);
static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l);
static void __attribute__((noinline)) panico_de_prueba(void);
static void tecla_panico(void);
static void tecla(char c);
static void leer_teclado(void);
/* ---- fin del pegamento ---- */

static volatile float   g_bat_ultima = NAN;        /* ultima lectura del divisor (V) */
static uint32_t g_teclas = 0, g_descartados = 0, g_marcas = 0;
static uint32_t g_autorrepeticion = 0;      /* bytes tirados por autorrepeticion */
static float    g_bat_min = 99.0f, g_bat_max = 0.0f;
static int      g_pin_max_mv = 0;
static uint32_t g_bat_sat = 0, g_bat_err = 0;
static uint32_t g_aviso_bat = 0;
static volatile float g_alt_T[ALT_N] = { 0.0f, 0.0f, 0.0f };     /* periodo del pendulo (s), 0 = sin medir */

const char *nombre_sentido(int s)
{
    if (s == (int)Direction::CW)  return "CW (+1)";
    if (s == (int)Direction::CCW) return "CCW (-1)";
    return "?";
}

static const char *texto_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:     return "error de posicion de mas de 40 grados (180 durante el bloqueo): sentido o cero mal?";
    case CORTE_VELOCIDAD: return "velocidad por encima de 20 rad/s durante 100 ms (EMBALADO)";
    case CORTE_I2C:       return "lecturas I2C fallidas seguidas en el encoder de ese motor";
    case CORTE_PASADA:    return "PASADA LARGA: el lazo se ha quedado bloqueado (lectura I2C)";
    /* (fase 14) */
    case CORTE_CAIDA:      return "CORTE_CAIDA: |pitch - theta0| por encima de 20 grados durante 20 ms (valor = pitch - theta0, gr)";
    case CORTE_CAIDA_ROLL: return "CORTE_CAIDA: |roll| por encima de 30 grados (valor = roll, gr)";
    case CORTE_IMU:        return "CORTE_IMU: la foto de la IMU tiene mas de 50 ms o no es valida (valor = edad en ms; -1 = sin foto)";
    case CORTE_SATURACION: return "CORTE_SATURACION: u pegado al techo de 2,8 V durante 300 ms (falta fuerza; valor = ms)";
    case CORTE_RECORRIDO:  return "CORTE_RECORRIDO: una rueda ha avanzado mas de 720 grados (0,50 m) desde la entrada (valor = grados)";
    case CORTE_GIRO:       return "CORTE_GIRO: las dos ruedas se han separado mas de 720 grados (valor = FOC1 - FOC2, grados)";
    case CORTE_SEGUIMIENTO: return "CORTE_SEGUIMIENTO: (modo mando) el robot va mas de 25 cm por detras/delante de la referencia durante 500 ms: las ruedas no siguen al mando (valor = x - x_ref, cm)";
    case CORTE_RUMBO:      return "CORTE_RUMBO: el error de rumbo ha crecido mas de 30 gr sobre su minimo desde el ultimo cambio de referencia, 200 ms (signo del giro al reves o algo lo engancha; valor = error de rumbo, gr)";
    case CORTE_PERRO:      return "CORTE perro guardian: el lazo llevaba 50 ms sin pasada (EN ya a 0 desde la tarea del perro)";
    default:              return "?";
    }
}

/* (fase 14) Nombre corto para el campo motivo de EQ FIN */
static const char *nombre_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:      return "CORTE_ERROR";
    case CORTE_VELOCIDAD:  return "CORTE_VELOCIDAD";
    case CORTE_I2C:        return "CORTE_I2C";
    case CORTE_PASADA:     return "CORTE_PASADA";
    case CORTE_CAIDA:      return "CORTE_CAIDA";
    case CORTE_CAIDA_ROLL: return "CORTE_CAIDA (roll)";
    case CORTE_IMU:        return "CORTE_IMU";
    case CORTE_SATURACION: return "CORTE_SATURACION";
    case CORTE_RECORRIDO:  return "CORTE_RECORRIDO";
    case CORTE_GIRO:       return "CORTE_GIRO";
    case CORTE_RUMBO:      return "CORTE_RUMBO";
    case CORTE_SEGUIMIENTO: return "CORTE_SEGUIMIENTO";
    case CORTE_PERRO:      return "CORTE_PERRO (perro guardian)";
    default:               return "CORTE_?";
    }
}

static const char *texto_eq_motivo(uint8_t m)
{
    if (m == EQM_TECLA_Q) return "tecla q";
    if (m == EQM_ESPACIO) return "ESPACIO";
    return nombre_corte((uint8_t)(m - EQM_CORTE));
}

static const char *texto_eq_rechazo(uint8_t m)
{
    switch (m) {
    case EQRZ_NO_LAZO:    return "el lazo no esta cerrado: pulsa g";
    case EQRZ_ENSAYO:     return "hay un ensayo de 10 min (b) en marcha: ESPACIO primero";
    case EQRZ_BLOQUEO:    return "hay un ensayo de bloqueo en marcha";
    case EQRZ_SIN_SIGNOS: return "faltan los signos de las ruedas: ESPACIO, r en ARMADO (rodar 10 cm adelante) y g otra vez";
    case EQRZ_SENTIDO:    return "el sentido del encoder ha cambiado desde que se midio r (NVS regrabada): repite r";
    case EQRZ_SIN_TH0:    return "falta theta0 de este arranque: sujeta el robot en el punto en que no pesa y pulsa e";
    case EQRZ_IMU:        return "la IMU no tiene foto valida (sin informes)";
    case EQRZ_IMU_EDAD:   return "la foto de la IMU es vieja (valor = edad en ms, tiene que ser < 30)";
    case EQRZ_ERR:        return "el robot no esta cerca del equilibrio (valor = pitch - theta0 en gr, tiene que ser |.| < 5)";
    case EQRZ_ROLL:       return "el robot esta ladeado (valor = roll en gr, tiene que ser |.| < 10)";
    case EQRZ_PATAS:      return "las dos patas tienen que estar enganchadas (s, con el lazo abierto: ESPACIO, s, g)";
    case EQRZ_R_ESTADO:   return "r solo con los motores sin fuerza (ARMADO): pulsa i; si el lazo esta cerrado, ESPACIO primero";
    case EQRZ_R_YA:       return "ya hay una medida r en marcha (3 s)";
    case EQRZ_R_SIN_NVS:  return "no hay datos de produccion validos en la NVS (hace falta el sentido de cada encoder)";
    case EQRZ_E_ESTADO:   return "e solo en ARMADO o con el lazo cerrado, y fuera del equilibrio";
    case EQRZ_E_YA:       return "ya hay una medida e en marcha (1 s)";
    case EQRZ_IMU_TASA:   return "la tasa de la IMU pedida con H todavia no se ha aplicado: espera la linea 'IMU tasa ... OK'";
    case EQRZ_T_NO_EQ:    return "el pulso T solo va en EQUILIBRIO (q primero)";
    case EQRZ_T_YA:       return "todavia no ha acabado el registro del pulso anterior (4 s): espera a la linea EQ T";
    case EQRZ_T_ESPERA:   return "espera 2 s desde la entrada (q) antes del primer pulso (valor = s desde la entrada)";
    case EQRZ_T_ERR:      return "el robot no esta quieto: |pitch - theta0| tiene que ser < 1 gr para disparar (valor = err en gr)";
    case EQRZ_POS_OFF:    return "el escalon E solo con el termino de posicion encendido (X)";
    case EQRZ_POS_SEG:    return "todavia no ha acabado el seguimiento anterior (escalon o pulso): espera a la linea EQ POS";
    case EQRZ_ARR:        return "hay un ensayo de arranque en marcha (M): espera a la linea ARR FIN";
    case EQRZ_GIRO_OFF:   return "la sujecion de rumbo esta APAGADA: pulsa G y vuelve a pedir el rumbo";
    case EQRZ_GIRO_SEG:   return "el escalon de rumbo anterior todavia no ha cumplido sus 6 s: espera a la linea EQ GIRO";
    case EQRZ_ALT_ESTADO: return "la altura se cambia con los motores SIN par (REPOSO / ARMADO) o EN EQUILIBRIO; con el lazo en modo angulo, no (ESPACIO o q)";
    case EQRZ_ALT_PATAS:  return "las dos patas tienen que estar enganchadas y sin barrido (s; el barrido v se para con v)";
    case EQRZ_ALT_RAMPA:  return "las patas todavia se estan moviendo: espera a la linea 'ALT llega'";
    case EQRZ_ALT_SEG:    return "el cambio anterior todavia no ha dado su linea EQ ALT (5 s tras la rampa): espera";
    case EQRZ_ALT_TOPE:   return "ya esta en la postura de ese extremo (BAJA o ALTA)";
    case EQRZ_ALT_OCUPADO: return "hay un pulso T, un escalon de rumbo (6 s) o una medida e en marcha, o el equilibrio acaba de entrar (0,5 s): espera a su linea";
    case EQRZ_ALT_POSTURA: return "las patas no estan en una de las tres posturas (rampa congelada): < o > primero";
    case EQRZ_ALT_NO_EQ:  return "el quieto de 30 s (=) solo va en EQUILIBRIO (q primero)";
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
    case RZ_SIN_NVS:         return "no hay datos de produccion validos en la NVS: pulsa n (con los motores parados) para grabarlos";
    case RZ_BLOQUEO:         return "hay un ensayo de bloqueo en marcha (dura 3 s; ESPACIO lo para)";
    case RZ_PATAS_LAZO:      return "con el lazo cerrado las patas no se sueltan ni se barren (el robot puede estar de pie): ESPACIO primero";
    case RZ_SIN_RAPIDO:      return "el barrido rapido de las patas esta retirado en el robot montado (v = lento, de limite a limite)";
    case RZ_SIN_CAL:         return "no hay una calibracion buena de los DOS motores en esta sesion: pulsa c primero";
    case RZ_EQ:              return "en EQUILIBRIO no se acepta esta tecla (solo ESPACIO, q, f F d D y Y, A G, T U, < > = e * /, m, j, u, z, h): sal con q o ESPACIO";
    case RZ_R_EN_MARCHA:     return "hay una medida r en marcha (3 s): espera a la linea EQ r";
    case RZ_ARR:             return "hay un ensayo de arranque en marcha (M): solo vale ESPACIO; espera a la linea ARR FIN";
    case RZ_ARR_ESTADO:      return "el ensayo de arranque (M) va en LAZO y FUERA del equilibrio, sin ensayo ni bloqueo: i, s, g primero (o q para salir)";
    case RZ_ALT_RAMPA:       return "las patas estan en una rampa de altura: espera a la linea 'ALT llega' (o ESPACIO la congela)";
    default:                 return "?";
    }
}

/* ---- Copias de las ventanas (una sola vez por linea de informe) ---- */
static void recoger_ventana(vent_t *v, uint32_t *pasadas)
{
    portENTER_CRITICAL(&E->mux_lazo);
    *v = E->VENT;
    E->VENT.n = 0;
    E->VENT.dt_max = 0;
    E->VENT.calc_max = E->VENT.calc_sum = 0;
    E->VENT.resto_max = E->VENT.resto_sum = 0;
    E->VENT.sobre_T = E->VENT.sobre_08T = E->VENT.pasada_larga = 0;
    for (int i = 0; i < 2; i++) {
        E->VENT.i2c_max[i] = E->VENT.i2c_sum[i] = 0;
        E->VENT.lf_max[i] = E->VENT.lf_sum[i] = 0;
        E->VENT.mv_max[i] = E->VENT.mv_sum[i] = 0;
        E->VENT.pos_min[i] = E->VENT.pos_max[i] = E->VENT.pos_sum[i] = 0.0f;   /* (robot) */
        E->VENT.uq_max[i] = E->VENT.uq_sum[i] = 0.0f;
    }
    *pasadas = E->pasadas_total;
    portEXIT_CRITICAL(&E->mux_lazo);
}

static void recoger_imu(imu_est_t *d)
{
    portENTER_CRITICAL(&E->mux_imu);
    *d = E->IMU;
    E->IMU.lat_sum_us = 0;
    E->IMU.lat_n = 0;
    E->IMU.lat_max_us = 0;          /* (fase 15) CORREGIDO: maximo POR VENTANA (antes, desde el arranque) */
    E->IMU.bno_lat_n = 0;           /* (fase 15) min/max de la fusion interna, por ventana */
    portEXIT_CRITICAL(&E->mux_imu);
}

/* ---- Resumen: la tabla por periodo y los contadores (lo que se cita) ---- */
static void resumen(const char *quien, uint32_t segundos)
{
    const esp_reset_reason_t motivo = esp_reset_reason();
    acum_t a[N_PERIODOS];
    uint32_t pasadas;
    portENTER_CRITICAL(&E->mux_lazo);
    memcpy(a, E->AC, sizeof(a));
    pasadas = E->pasadas_total;
    portEXIT_CRITICAL(&E->mux_lazo);

    ESP_LOGW(TAG, "================= RESUMEN %s =================", quien);
    ESP_LOGW(TAG, "duracion citada %" PRIu32 " s | pasadas del lazo desde el arranque %" PRIu32
                  " | periodo en vigor %d ms | Uq max %.1f V | P vel %.2f",
             segundos, pasadas, PERIODO_MS[E->periodo], (double)UQ_ESCALON[E->escalon],
             (double)P_VEL_ESCALON[E->p_idx]);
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
                  "latencia H_INTN max %" PRIu32 " us desde el arranque, sin el primer vaciado (media de la ultima ventana %" PRIu32 " us) | "
                  "sin flancos 1 s: %" PRIu32 " | escrituras %" PRIu32
                  " (aplazadas %" PRIu32 ", resets %" PRIu32 ")",
             im.rv_total, im.huecos, st->frames_ok, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_arr_us, lat_med, im.sin_flancos_1s, st->writes_ok,
             st->writes_deferred, st->resets_for_write);
    ESP_LOGW(TAG, "encoders: ENC1 %" PRIu32 " lecturas, %" PRIu32 " fallos | ENC2 %" PRIu32 " lecturas, %" PRIu32
                  " fallos | vigilante: 0x36 contesto %" PRIu32 " (ENC1) y %" PRIu32 " (ENC2) de %" PRIu32
                  " tandas de 5 s | SIN barridos del bus (fase 12)",
             enc1.lecturas, enc1.errores, enc2.lecturas, enc2.errores,
             E->vig_0x36[0], E->vig_0x36[1], E->vig_tandas);
    ESP_LOGW(TAG, "bateria (divisor, ratio %.4f): min %.2f V, max %.2f V | pin max %d mV | lecturas saturadas %" PRIu32
                  " | errores %" PRIu32 " | avisos < %.1f V: %" PRIu32,
             (double)BAT_RATIO, (double)g_bat_min, (double)g_bat_max, g_pin_max_mv, g_bat_sat, g_bat_err,
             (double)AVISO_BAT_V, g_aviso_bat);
    ESP_LOGW(TAG, "servos: LEDC %s, f %" PRIu32 " Hz | S1 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32
                  ") | S2 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32 ") | %s",
             E->ledc_ok ? "OK" : "NO", E->ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             E->SERVO_EST[0].actual_us, E->SERVO_EST[0].duty, (double)duty_a_us(E->SERVO_EST[0].duty), E->SERVO_EST[0].err_ledc,
             E->SERVO_EST[1].actual_us, E->SERVO_EST[1].duty, (double)duty_a_us(E->SERVO_EST[1].duty), E->SERVO_EST[1].err_ledc,
             (E->SERVO_EST[0].activo || E->SERVO_EST[1].activo) ? "con pulsos" : "sin pulsos");
    ESP_LOGW(TAG, "cortes automaticos %" PRIu32 " | ensayos de bloqueo %" PRIu32 " | heap minimo %" PRIu32
                  " B | teclas %" PRIu32 " descartados %" PRIu32 " (autorrepeticion %" PRIu32 ") marcas %" PRIu32,
             E->cortes, E->bloqueos, esp_get_minimum_free_heap_size(), g_teclas, g_descartados,
             g_autorrepeticion, g_marcas);
    ESP_LOGW(TAG, "NVS: datos de produccion %s%s | arranque n. %" PRIu32 " | ultimo apagado (antes de este arranque): %s",
             E->prod_ok ? "" : "NO VALIDOS: ", E->prod_motivo, E->arranques,
             E->apagado_en_marcha == 1 ? "CON EL LAZO CERRADO" : (E->apagado_en_marcha == 0 ? "con los motores parados" : "desconocido"));
    ESP_LOGW(TAG, "reset %d (%s) | uptime %" PRId64 " s | ESP-IDF %s",
             (int)motivo, nombre_reset(motivo), esp_timer_get_time() / 1000000, esp_get_idf_version());
    ESP_LOGW(TAG, "comprobaciones de riel (sustituyen al osciloscopio): si el campo reset de las lineas "
                  "hubiera cambiado a 9 (BROWNOUT), el riel bajo de 2,80 V +- 0,05 V (fase 3); "
                  "pulsa m y apunta el minimo que vea el multimetro en el pin 3V3 de la ESP32");
    ESP_LOGW(TAG, "===================================================");
}

/* ---- Motor bloqueado: linea periodica y resumen ----
 * La corriente que se imprime es CALCULADA, no medida: con el rotor parado
 * no hay fuerza contraelectromotriz y la corriente de cada fase es su tension
 * respecto al neutro entre la R de fase. La tension real es la ordenada por
 * V_bat / 12,6 (el driver divide por los 12,6 V declarados). La de bateria
 * sale de la potencia en el cobre (1,5 * Uq_real^2 / R) entre V_bat. Lo que
 * MIDE es el multimetro en serie con el positivo del driver. */
static void imprimir_bloqueo(bool final)
{
    bloqueo_t b;
    portENTER_CRITICAL(&E->mux_lazo);
    b = E->BLQ;
    portEXIT_CRITICAL(&E->mux_lazo);
    const float vbat = g_bat_ultima;
    const bool  hay_v = !isnan(vbat) && vbat > 1.0f;
    const float kv = hay_v ? vbat / V_ALIM_DECLARADA : 1.0f;   /* sin V_bat: cota con 12,6 V */
    const float vb = hay_v ? vbat : V_ALIM_DECLARADA;
    const char *mot = FOC[b.motor].nombre;

    if (!final) {
        const float media = (b.ua + b.ub + b.uc) / 3.0f;
        const float ia = (b.ua - media) * kv / R_FASE_OHM;
        const float ib = (b.ub - media) * kv / R_FASE_OHM;
        const float ic = (b.uc - media) * kv / R_FASE_OHM;
        const float uqr = fabsf(b.uq) * kv;
        const float t_s = (float)(esp_timer_get_time() - b.t0_us) / 1e6f;
        ESP_LOGW(TAG, "BLOQUEO %s t %.2f s | Uq %+.2f V (saturada %" PRIu32 " de %" PRIu32 " pasadas) | eje %+.1f gr | "
                      "CALCULADO: Ifase a/b/c %+.2f/%+.2f/%+.2f A (pico %.2f A) Ibat %.2f A con V_bat %.2f V | "
                      "-> lee el multimetro",
                 mot, (double)t_s, (double)b.uq, b.n_sat, b.n, (double)(b.mov * RAD_A_GRADOS),
                 (double)ia, (double)ib, (double)ic, (double)(uqr / R_FASE_OHM),
                 (double)(1.5f * uqr * uqr / (R_FASE_OHM * vb)), (double)vb);
        return;
    }
    const float uq_med = b.n ? b.uq_sum / (float)b.n : 0.0f;
    const float uqr = b.uq_max * kv;
    ESP_LOGW(TAG, "BLOQUEO %s %s: %d ms | %" PRIu32 " pasadas, Uq saturada en %" PRIu32 " (%.0f %%) | |Uq| media %.2f V, "
                  "max %.2f V (techo %.1f V) | el eje se movio como mucho %.1f gr | CALCULADO con R_fase %.1f ohm y V_bat "
                  "%.2f V%s: pico de fase %.2f A, bateria %.2f A | -> APUNTA la lectura ESTABLE del multimetro durante el "
                  "bloqueo (A) y toca el chip del driver y el motor. Si el eje se movio mas de unos grados, NO estaba "
                  "sujeto y el ensayo no vale",
             mot, b.cancelado ? "CANCELADO" : "TERMINADO", b.ms, b.n, b.n_sat,
             b.n ? 100.0f * (float)b.n_sat / (float)b.n : 0.0f, (double)uq_med, (double)b.uq_max,
             (double)UQ_ESCALON[ESCALON_CONTINUO], (double)(b.mov_max * RAD_A_GRADOS), (double)R_FASE_OHM,
             (double)vb, hay_v ? "" : " (sin lectura del divisor: cota con 12,6 V)",
             (double)(uqr / R_FASE_OHM), (double)(1.5f * uqr * uqr / (R_FASE_OHM * vb)));
}

/* ---- Avisos ---- */
/* (fase 15) Lectura del registro de un pulso T (en la tarea de informe, con
 * PUL.estado == 2: el lazo ya no lo toca). Lo que sale, y como:
 *  - e0 = err en la primera pasada grabada (el robot estaba quieto, |e0| < 1).
 *  - lado = hacia donde se va primero: el signo de la mayor |err - e0| en los
 *    primeros 600 ms (no se supone por la fisica: se mide).
 *  - pico A = el mayor lado x err hasta el primer cruce al otro lado (con la
 *    misma histeresis de 0,3 gr que los cruces de la linea EQ n), buscado
 *    despues del extremo de los 600 ms. Es el pico de |err| del primer lobulo.
 *  - rebote B = el mayor -lado x err desde ese cruce hasta el final (4 s).
 *  - B/A, el criterio de la fase 15 (<= 0,5).
 *  - vuelve = la hora de la ultima pasada con |err| > 1 gr (desde ahi se queda
 *    dentro); si la ultima pasada sigue fuera, 'no vuelve en 4 s'.
 *  - cruces = cruces por cero con histeresis de 0,3 gr en los 4 s.
 * Al acabar, el registro queda libre (estado 0) para la siguiente T. */
static void imprimir_pulso(void)
{
    const uint32_t n = E->PUL.n;
    const char *veredicto;
    if (n < 2) {
        ESP_LOGW(TAG, "EQ T %" PRIu32 " | sin pasadas grabadas%s", E->PUL.k,
                 E->PUL.interrumpido ? " | INTERRUMPIDO por el fin de la tirada" : "");
    } else {
        const float e0 = E->PUL.err[0];
        float ext = 0.0f;
        uint32_t i_ext = 0;
        for (uint32_t i = 0; i < n && E->PUL.t_us[i] <= 600000u; i++) {
            const float d = E->PUL.err[i] - e0;
            if (fabsf(d) > fabsf(ext)) { ext = d; i_ext = i; }
        }
        const float lado = (ext >= 0.0f) ? 1.0f : -1.0f;
        float a = -1e9f, b = 0.0f;
        uint32_t i_a = 0, i_b = 0, c = n;
        for (uint32_t i = 0; i < n; i++) {
            const float v = lado * E->PUL.err[i];
            if (i >= i_ext && v < -EQ_CRUCE_HIST_GR) { c = i; break; }
            if (v > a) { a = v; i_a = i; }
        }
        for (uint32_t i = c; i < n; i++) {
            const float v = -lado * E->PUL.err[i];
            if (v > b) { b = v; i_b = i; }
        }
        int ult_fuera = -1;
        uint32_t cruces = 0;
        int lado_c = 0;
        for (uint32_t i = 0; i < n; i++) {
            if (fabsf(E->PUL.err[i]) > EQ_PULSO_VUELTA_GR) ult_fuera = (int)i;
            if (E->PUL.err[i] > EQ_CRUCE_HIST_GR)       { if (lado_c < 0) cruces++; lado_c = 1; }
            else if (E->PUL.err[i] < -EQ_CRUCE_HIST_GR) { if (lado_c > 0) cruces++; lado_c = -1; }
        }
        const bool vuelve = (ult_fuera < (int)n - 1);
        const float t_vuelta = (ult_fuera < 0) ? 0.0f : (float)E->PUL.t_us[ult_fuera] / 1e6f;
        const float ba = (a > 0.0f) ? b / a : 0.0f;
        if (E->PUL.interrumpido)          veredicto = "INTERRUMPIDO por el fin de la tirada: no cuenta";
        else if (a < EQ_PULSO_A_MIN_GR) veredicto = "A PEQUENO (< 2 gr): no cuenta para B/A, sube la amplitud con U";
        else if (ba <= EQ_PULSO_BA_MAX) veredicto = "CUMPLE B/A <= 0,5";
        else                            veredicto = "NO CUMPLE B/A <= 0,5";
        ESP_LOGW(TAG, "EQ T %" PRIu32 " | A %+.1f V %d ms | t %.1f s | e0 %+.2f gr | lado %s | pico A %.2f gr a %.2f s | "
                      "rebote B %.2f gr a %.2f s | B/A %.2f | vuelve a 1 gr %s%.2f s | cruces %" PRIu32 " | "
                      "u max %.2f V sat %" PRIu32 " | Kp %.1f Kd %.2f Kv %.2f auto-th0 %.1f th0 %+.2f | imu %d Hz | "
                      "n %" PRIu32 " en %.2f s | %s",
                 E->PUL.k, (double)E->PUL.amp, EQ_PULSO_MS, (double)E->PUL.t_entrada_s, (double)e0,
                 lado < 0.0f ? "atras (err -)" : "delante (err +)",
                 (double)a, (double)E->PUL.t_us[i_a] / 1e6, (double)b, (double)E->PUL.t_us[i_b] / 1e6, (double)ba,
                 vuelve ? "en " : "NO (sigue fuera a los ", (double)(vuelve ? t_vuelta : (float)E->PUL.t_us[n - 1] / 1e6f),
                 cruces, (double)E->PUL.u_max, E->PUL.n_sat, (double)E->PUL.kp, (double)E->PUL.kd, (double)E->PUL.kv,
                 (double)E->PUL.trim, (double)E->PUL.th0_ini, E->PUL.imu_hz, n, (double)E->PUL.t_us[n - 1] / 1e6, veredicto);
        if (E->PUL.interrumpido) {
            ESP_LOGW(TAG, "EQ T %" PRIu32 " | la tirada acabo a los %.2f s del pulso: %s", E->PUL.k,
                     (double)E->PUL.t_us[n - 1] / 1e6, texto_eq_motivo(E->PUL.motivo_fin));
        }
    }
    portENTER_CRITICAL(&E->mux_lazo);
    E->PUL.estado = 0;
    portEXIT_CRITICAL(&E->mux_lazo);
}

/* (fase 16) Texto del modo de posicion para las lineas EQ (ENTRA, n, FIN):
 * "EXPLICITO Kx .. Kxd .. signo .." o "auto-th0 .." (el theta0 automatico). */
static void texto_pos(char *b, size_t n, int on, float kx, float kxd, int signo, int comp_on, float uf, int vel10)
{
    /* (fase 17) detras, la configuracion de G2 y G3: "/ comp on Uf 0.18 V / vel 10p"
     * (sin '|', para no romper el ultimo campo que lee el filtro del monitor) */
    int l;
    if (on) l = snprintf(b, n, "EXPLICITO Kx %.2f gr/cm Kxd %.3f gr/(cm/s) signo %+d", (double)kx, (double)kxd, signo);
    else    l = snprintf(b, n, "auto-th0 %.1f (termino de posicion apagado)", (double)EQ_TRIM[E->eq_trim_idx]);
    if (l > 0 && (size_t)l < n) {
        snprintf(b + l, n - (size_t)l, " / comp %s Uf %.2f V / vel %s", comp_on ? "on" : "off", (double)uf,
                 vel10 ? "10p" : "lib");
    }
}

/* (fase 16) Linea EQ POS k: el seguimiento de la posicion tras un escalon E
 * o un pulso T. Los criterios son los del encargo de la fase 16 (constantes
 * EQ_SEG_*). Al acabar, SEG queda libre para el siguiente. */
static void imprimir_seg(void)
{
    eq_seg_t s;
    portENTER_CRITICAL(&E->mux_lazo);
    s = E->SEG;
    portEXIT_CRITICAL(&E->mux_lazo);
    char pos[144];
    texto_pos(pos, sizeof(pos), s.pos_on, s.kx, s.kxd, s.signo, E->f17_comp_on, E->f17_uf_v, E->f17_vel10);
    const char *motivo = (s.motivo_fin == 255) ? "cambio de modo o de referencia (X o R)" : texto_eq_motivo(s.motivo_fin);
    if (s.tipo == 0) {
        const char *ver;
        if (s.interrumpido)                            ver = "INTERRUMPIDO: no cuenta";
        else if (s.t_llega_s < 0.0f)                   ver = "NO CUMPLE: no llega a 1 cm";
        else if (s.t_llega_s > EQ_SEG_LLEGA_MAX_S)     ver = "NO CUMPLE: llega tarde (criterio <= 4 s)";
        else if (s.dx_tras_cm > EQ_SEG_DENTRO_CM)      ver = "NO CUMPLE: se sale de +-2 cm despues de llegar";
        else                                           ver = "CUMPLE (llega a 1 cm en <= 4 s y se queda en +-2 cm 10 s)";
        char llega[48];
        if (s.t_llega_s >= 0.0f) snprintf(llega, sizeof(llega), "en %.2f s", (double)s.t_llega_s);
        else                     snprintf(llega, sizeof(llega), "NO (en %.1f s)", (double)s.dur_s);
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | escalon %+.1f cm | t %.1f s | x %+.1f -> xref %+.1f cm | llega a 1 cm %s | "
                      "sobrepaso %.1f cm (%.0f %%) | despues max %.1f cm | max %.1f cm a %.2f s | fin dx %+.1f cm en %.1f s | "
                      "pos %s | %s",
                 s.k, (double)(s.xref_cm - s.x0_cm), (double)s.t_entrada_s, (double)s.x0_cm, (double)s.xref_cm, llega,
                 (double)s.sobrepaso_cm, (double)(100.0f * s.sobrepaso_cm / EQ_POS_ESCALON_CM), (double)s.dx_tras_cm,
                 (double)s.dx_max_cm, (double)s.t_dx_max_s, (double)s.dx_fin_cm, (double)s.dur_s, pos, ver);
    } else {
        const bool vuelve = !s.interrumpido && s.dur_s >= EQ_SEG_PULSO_S &&
                            (s.t_fuera_s < 0.0f || s.t_fuera_s <= s.dur_s - EQ_SEG_PULSO_FIN_S);
        char vuelta[48];
        if (s.t_fuera_s < 0.0f) snprintf(vuelta, sizeof(vuelta), "no sale de 2 cm");
        else                    snprintf(vuelta, sizeof(vuelta), "vuelve a 2 cm en %.2f s", (double)s.t_fuera_s);
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | tras el pulso T %" PRIu32 " | t %.1f s | x %+.1f xref %+.1f cm | max %.1f cm a %.2f s | "
                      "%s | fin dx %+.1f cm en %.1f s | pos %s | %s",
                 s.k, s.pulso_k, (double)s.t_entrada_s, (double)s.x0_cm, (double)s.xref_cm, (double)s.dx_max_cm,
                 (double)s.t_dx_max_s, vuelta, (double)s.dx_fin_cm, (double)s.dur_s, pos,
                 s.interrumpido ? "INTERRUMPIDO: no cuenta" :
                 vuelve ? "CUMPLE (los ultimos 3 s dentro de 2 cm)" : "NO CUMPLE (fuera de 2 cm en los ultimos 3 s)");
    }
    if (s.interrumpido) {
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | acabo a los %.1f s: %s", s.k, (double)s.dur_s, motivo);
    }
    portENTER_CRITICAL(&E->mux_lazo);
    E->SEG.estado = 0;
    portEXIT_CRITICAL(&E->mux_lazo);
}

static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(E->q_aviso, &a, 0) == pdTRUE) {
        const int mi = (a.motor >= 0 && a.motor < 2) ? a.motor : -1;
        const char *mot = (mi >= 0) ? FOC[mi].nombre : "-";
        switch (a.cod) {
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 en MCPWM grupo 0 con ENC1 y FOC2 en grupo 1 con ENC2, los DOS "
                          "DESHABILITADOS (EN a 0). V_alim declarada %.1f V, limite del driver %.1f V. "
                          "Los encoders ya leen (SIN barrido del bus). NVS: %s. Pulsa g para el arranque de "
                          "produccion y el lazo",
                     (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER,
                     E->prod_ok ? "datos de produccion validos" : "SIN datos validos (g no arrancara: pulsa n)");
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO: init() del driver ha devuelto error en %s%s. Trae este volcado",
                     (a.motivo & 1) ? "FOC1 " : "", (a.motivo & 2) ? "FOC2" : "");
            break;
        case AV_ARRANCANDO:
            ESP_LOGW(TAG, "ARRANQUE DE PRODUCCION con lo LEIDO DE LA NVS: init() + initFOC(%.4f rad, %s) y "
                          "initFOC(%.4f rad, %s) SIN CALIBRAR. El motor NO debe moverse. 'MOT: Align sensor.' sale "
                          "siempre. En el log tienen que salir 'MOT: Skip dir calib.' y 'MOT: Skip offset calib.'; "
                          "lo que NO puede salir es "
                          "'MOT: sensor_direction==...', 'MOT: PP check:' ni 'MOT: Zero elec. angle:' (esas tres "
                          "solo se imprimen cuando la libreria BUSCA, que es lo que aqui no debe pasar) ni "
                          "moverse el eje. Si pasa cualquiera de las dos cosas, NO se sigue",
                     (double)E->prod_nvs.cero[0], nombre_sentido((int)E->prod_nvs.sentido[0]),
                     (double)E->prod_nvs.cero[1], nombre_sentido((int)E->prod_nvs.sentido[1]));
            break;
        case AV_ARRANQUE_FIN:
            ESP_LOGE(TAG, "ARRANQUE DE PRODUCCION FALLIDO (mascara de motores %u): mira los mensajes MOT: de "
                          "arriba. NO se cierra el lazo", (unsigned)a.motivo);
            break;
        case AV_LAZO:
            ESP_LOGW(TAG, "LAZO CERRADO: los DOS motores sujetan la posicion actual. Arranque de produccion: "
                          "init() %d+%d ms, initFOC() %d+%d ms (esperado ~2000 ms en total, sin movimiento). "
                          "Aplicado (leido de la libreria tras initFOC): FOC1 %s cero %.4f rad, FOC2 %s cero %.4f "
                          "rad. Uq max %.1f V. Lazo a %d ms, P vel %.2f (en vigor). Pulsa a (+20 grados), b (ensayo), 1/2 (bloqueo)",
                     E->PROD[0].ms_init, E->PROD[1].ms_init, E->PROD[0].ms_initfoc, E->PROD[1].ms_initfoc,
                     nombre_sentido(E->PROD[0].sentido), (double)E->PROD[0].cero,
                     nombre_sentido(E->PROD[1].sentido), (double)E->PROD[1].cero,
                     (double)UQ_ESCALON[E->escalon], PERIODO_MS[E->periodo], (double)P_VEL_ESCALON[E->p_idx]);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos motores a 0 (sin par), ensayo cancelado, barridos parados. Las PATAS "
                          "SIGUEN SUJETAS (L %d us, R %d us). La bateria SIGUE puesta",
                     E->SERVO_EST[0].activo ? E->SERVO_EST[0].actual_us : 0, E->SERVO_EST[1].activo ? E->SERVO_EST[1].actual_us : 0);
            break;
        case AV_TABLA_AVISO:
            ESP_LOGW(TAG, "TABLA DEL ENCODER EN %d s: cada rueda da UNA VUELTA hacia delante y OTRA hacia atras, despacio "
                          "(~12 s por rueda, primero FOC1), en lazo abierto a %.1f V. RUEDAS EN EL AIRE Y MANOS FUERA. "
                          "El teclado no actua mientras: la parada es QUITAR LA BATERIA", (int)a.valor / 1000,
                     (double)V_ALINEACION_CAL);
            break;
        case AV_TABLA_FIN:
            if (a.motivo == 1)
                ESP_LOGW(TAG, "TABLA %s MEDIDA (activa ya, SIN grabar): error max del encoder %.1f grados de eje, "
                              "recorrido de la ida %+.1f grados (tendria que ser 360), trozos vacios %d de %d. "
                              "Comprueba con x (cada tramo ~32.7); si vale, L la graba",
                         mot, (double)(E->LUTM_MAX[mi] * RAD_A_GRADOS), (double)(E->LUTM_VUELTA[mi] * RAD_A_GRADOS),
                         E->LUTM_VACIOS[mi], LUT_N);
            else
                ESP_LOGE(TAG, "TABLA %s NO VALE: recorrido de la ida %+.1f grados (tendria que ser 360), trozos vacios "
                              "%d de %d. La rueda no ha dado la vuelta. Se sigue con la tabla anterior",
                         mot, (double)(E->LUTM_VUELTA[mi] * RAD_A_GRADOS), E->LUTM_VACIOS[mi], LUT_N);
            break;
        case AV_TABLA_NVS:
            if (a.motivo == 1)      ESP_LOGW(TAG, "NVS: TABLAS DE LOS DOS ENCODERS GRABADAS (se cargan solas al arrancar)");
            else if (a.motivo == 0) ESP_LOGE(TAG, "NVS: L rechazada: falta medir la tabla de algun encoder (pulsa l)");
            else                    ESP_LOGE(TAG, "NVS: fallo al grabar las tablas (%s)", esp_err_to_name((esp_err_t)a.valor));
            break;
        case AV_LIN_AVISO:
            ESP_LOGW(TAG, "PRUEBA DEL ENCODER EN %d s: cada rueda va a dar UNA VUELTA ENTERA sola, despacio (~12 s cada "
                          "una, primero FOC1 y luego FOC2), en lazo abierto a %.1f V. RUEDAS EN EL AIRE Y MANOS FUERA. "
                          "El teclado no actua mientras: la parada es QUITAR LA BATERIA", (int)a.valor / 1000,
                     (double)V_ALINEACION_CAL);
            break;
        case AV_LIN_FIN: {
            /* Una linea: los 11 tramos y su dispersion. Cada tramo es una vuelta
             * electrica del campo = 1/11 de vuelta de eje = 32,73 grados. */
            char txt[160];
            int pos = 0;
            float mn = 1e9f, mx = -1e9f, suma = 0.0f;
            for (int t = 0; t < LIN_TRAMOS; t++) {
                const float v = fabsf(E->LIN[mi][t]);
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                suma += E->LIN[mi][t];
                pos += snprintf(txt + pos, sizeof(txt) - pos, "%+.1f ", (double)E->LIN[mi][t]);
                if (pos >= (int)sizeof(txt)) break;
            }
            ESP_LOGW(TAG, "ENCODER %s: tramos (grados, cada uno tendria que ser 32.73): %s| min %.1f max %.1f | "
                          "vuelta entera %+.1f (tendria que ser 360)", mot, txt, (double)mn, (double)mx, (double)suma);
            break;
        }
        case AV_CAL_AVISO:
            ESP_LOGW(TAG, "CALIBRANDO FOC1 y luego FOC2 EN %d s: initFOC() va a MOVER CADA RUEDA SOLA (~1/11 de vuelta "
                          "adelante y atras, unos 5 s cada una). RUEDAS EN EL AIRE Y MANOS FUERA. Durante la calibracion "
                          "el teclado no actua: la parada es QUITAR LA BATERIA", (int)a.valor / 1000);
            break;
        case AV_CAL_FIN: {
            /* Lo medido, al lado de lo que hay en la NVS y de lo de la fase 10.
             * La diferencia va en radianes ELECTRICOS (lo que guarda la NVS),
             * envuelta a (-pi, pi], y en grados de eje (11 pares de polos). Un
             * paso del AS5600 son 2*pi/4096*11 = 0,0169 rad electricos. */
            const float ref  = E->prod_ok ? E->prod_nvs.cero[mi] : CERO_MEDIDO_FASE10[mi];
            float d = E->CAL[mi].cero - ref;
            while (d >  (float)M_PI) d -= 2.0f * (float)M_PI;
            while (d <= -(float)M_PI) d += 2.0f * (float)M_PI;
            if (a.motivo == 1) {
                ESP_LOGW(TAG, "CALIBRACION %s n. %d TERMINADA BIEN: sentido %s | cero %.4f rad | initFOC() duro %d ms | "
                              "%s: cero %.4f rad %s | DIFERENCIA %+.4f rad electricos (%+.2f grados de eje, %+.1f pasos "
                              "del AS5600) | sentido %s | -> ANOTA LOS DOS VALORES",
                         mot, E->CAL[mi].veces, nombre_sentido(E->CAL[mi].sentido), (double)E->CAL[mi].cero, E->CAL[mi].ms,
                         E->prod_ok ? "en la NVS" : "fase 10 (la NVS no tiene datos validos)", (double)ref,
                         nombre_sentido(E->prod_ok ? E->prod_nvs.sentido[mi] : SENTIDO_MEDIDO_FASE10[mi]),
                         (double)d, (double)(d / PARES_POLOS * RAD_A_GRADOS), (double)(d / (2.0f * (float)M_PI / 4096.0f * PARES_POLOS)),
                         (E->CAL[mi].sentido == (E->prod_ok ? E->prod_nvs.sentido[mi] : SENTIDO_MEDIDO_FASE10[mi])) ? "IGUAL" : "DISTINTO");
            } else if (a.motivo == 2) {
                ESP_LOGE(TAG, "CALIBRACION %s n. %d NO VALE: la comprobacion de pares de polos ha FALLADO (linea "
                              "'MOT: PP check: fail' de arriba: en el barrido el encoder no ha visto girar el eje el "
                              "1/11 de vuelta que tocaba). Sentido %s y cero %.4f rad NO son fiables. NO pulses k. "
                              "Causas a mirar: rueda que roza o se atasca, fase del motor suelta, iman/encoder",
                         mot, E->CAL[mi].veces, nombre_sentido(E->CAL[mi].sentido), (double)E->CAL[mi].cero);
            } else {
                ESP_LOGE(TAG, "CALIBRACION %s n. %d FALLIDA: initFOC() devolvio 0 (sentido %d, cero %.4f, %d ms). "
                              "Trae el volcado; NO pulses k", mot, E->CAL[mi].veces, E->CAL[mi].sentido, (double)E->CAL[mi].cero,
                         E->CAL[mi].ms);
            }
            break;
        }
        case AV_UQ:
            if (E->escalon == N_ESCALONES - 1) {
                ESP_LOGW(TAG, "Uq max -> %.1f V = LIMITE DE PICO en los DOS: vuelve solo a %.1f V en %d s",
                         (double)UQ_ESCALON[E->escalon], (double)UQ_ESCALON[ESCALON_CONTINUO], T_PICO_MS / 1000);
            } else {
                ESP_LOGW(TAG, "Uq max -> %.1f V en los dos motores", (double)UQ_ESCALON[E->escalon]);
            }
            break;
        case AV_PICO_FIN:
            ESP_LOGW(TAG, "FIN DEL PICO (%d s): Uq max vuelve a %.1f V", T_PICO_MS / 1000,
                     (double)UQ_ESCALON[ESCALON_CONTINUO]);
            break;
        case AV_OBJ:
            ESP_LOGW(TAG, "objetivo de los dos motores -> %s (+-20 grados)",
                     E->obj_20 ? "+20 grados" : "0 grados (posicion inicial)");
            break;
        case AV_PERIODO:
            ESP_LOGW(TAG, "periodo del lazo -> %d ms (%d Hz pedidos). La tabla acumulada de los cuatro "
                          "periodos sale con j", PERIODO_MS[E->periodo], 1000 / PERIODO_MS[E->periodo]);
            break;
        case AV_ENSAYO:
            ESP_LOGW(TAG, "ENSAYO DE %d MINUTOS EN MARCHA: los dos motores alternan extremo cada %d s y los "
                          "servos enganchados barren despacio. NO toques el banco: mira de reojo el "
                          "multimetro y el tacto. Termina solo y saca el resumen",
                     (int)a.valor / 60, PASO_OBJ_S);
            break;
        case AV_ENSAYO_FIN:
            ESP_LOGW(TAG, "ENSAYO TERMINADO: motores deshabilitados; las patas siguen como estaban");
            break;
        case AV_SERVO: {
            ESP_LOGW(TAG, "patas: L (S1) %s en %d us = theta %+.1f calc%s | R (S2) %s en %d us = theta %+.1f calc%s",
                     E->SERVO_EST[0].activo ? "enganchada" : "SUELTA", E->SERVO_EST[0].actual_us,
                     (double)servo_theta_de_us(0, E->SERVO_EST[0].actual_us),
                     E->SERVO_EST[0].modo == SERVO_LENTO ? " (barrido lento de limite a limite)" : "",
                     E->SERVO_EST[1].activo ? "enganchada" : "SUELTA", E->SERVO_EST[1].actual_us,
                     (double)servo_theta_de_us(1, E->SERVO_EST[1].actual_us),
                     E->SERVO_EST[1].modo == SERVO_LENTO ? " (barrido lento de limite a limite)" : "");
            break;
        }
        case AV_VIGILANTE:
            ESP_LOGW(TAG, "vigilante I2C (0x36 cada %d s) -> %s", VIGILANTE_MS / 1000,
                     E->vigilante ? "ON" : "OFF");
            break;
        case AV_BLOQUEO:
            ESP_LOGW(TAG, "BLOQUEO %s EN MARCHA durante %d s: objetivo +90 grados desde %+.1f gr con el eje SUJETO. "
                          "Uq max de los DOS a %.1f V (= %.1f A por fase con R_fase %.1f ohm; el driver no limita "
                          "corriente). LEE EL MULTIMETRO y apunta el valor estable. ESPACIO lo para",
                     mot, BLOQUEO_MS / 1000, (double)a.valor, (double)UQ_ESCALON[ESCALON_CONTINUO],
                     (double)(UQ_ESCALON[ESCALON_CONTINUO] / R_FASE_OHM), (double)R_FASE_OHM);
            break;
        case AV_BLOQUEO_FIN:
            imprimir_bloqueo(true);
            break;
        case AV_NVS:
            switch (a.motivo) {
            case NVS_GRABADO:
                ESP_LOGW(TAG, "NVS GRABADA Y RELEIDA: FOC1 cero %.4f rad %s, FOC2 cero %.4f rad %s | %s. Para la "
                              "prueba del criterio: QUITA LA BATERIA, vuelve a ponerla y mira la linea NVS del arranque",
                         (double)E->prod_nvs.cero[0], nombre_sentido(E->prod_nvs.sentido[0]),
                         (double)E->prod_nvs.cero[1], nombre_sentido(E->prod_nvs.sentido[1]), E->prod_motivo);
                break;
            case NVS_BORRADO:
                ESP_LOGW(TAG, "NVS: datos de produccion BORRADOS. g no arrancara hasta pulsar n");
                break;
            default:
                ESP_LOGE(TAG, "NVS: la orden ha FALLADO (%s). Trae este volcado",
                         esp_err_to_name((esp_err_t)a.valor));
                break;
            }
            break;
        case AV_P:
            ESP_LOGW(TAG, "P del PID de velocidad -> %.2f (I %.1f sin cambio)", (double)P_VEL_ESCALON[E->p_idx],
                     (double)I_VEL);
            break;
        case AV_EQ_R_INICIO:
            ESP_LOGW(TAG, "EQ r: midiendo %d s YA -> con el robot DE PIE y sujeto recto con las dos manos, ruedalo unos "
                          "10 cm HACIA DELANTE (motores sin fuerza) y para", EQ_RUEDAS_MS / 1000);
            break;
        case AV_EQ_R_FIN:
            /* El giro va en el sentido del eje del motor (el de target): el
             * signo de cada rueda es el que usara la ley. */
            {
                /* (commit 2) comprobacion contra los signos fijos: se mira el
                 * signo de lo girado aunque la r salga rechazada por el cociente */
                const int m0 = (E->EQR.d_gr[0] > 0.0f) ? 1 : -1, m1 = (E->EQR.d_gr[1] > 0.0f) ? 1 : -1;
                const bool giro = fabsf(E->EQR.d_gr[0]) >= EQ_RUEDAS_MIN_GR && fabsf(E->EQR.d_gr[1]) >= EQ_RUEDAS_MIN_GR;
                const char *coinc = !giro ? "sin saber (ha girado poco)"
                                  : (m0 == EQ_SIGNO_INICIAL[0] && m1 == EQ_SIGNO_INICIAL[1]) ? "si" : "NO (PARA y trae el log)";
                ESP_LOGW(TAG, "EQ r | d FOC1 %+.1f FOC2 %+.1f gr | signo adelante FOC1 %+d FOC2 %+d | %s%s | "
                              "coincide con EQ_SIGNO_INICIAL: %s | en uso FOC1 %+d FOC2 %+d",
                         (double)E->EQR.d_gr[0], (double)E->EQR.d_gr[1],
                         E->EQR.ok ? (int)E->eq_signo[0] : 0, E->EQR.ok ? (int)E->eq_signo[1] : 0,
                         E->EQR.ok ? "" : "RECHAZADO: ", E->EQR.motivo, coinc,
                         (int)E->eq_signo[0], (int)E->eq_signo[1]);
            }
            break;
        case AV_EQ_E_INICIO:
            if (a.motivo == 1) {                  /* (fase 19) toma en equilibrio */
                ESP_LOGW(TAG, "EQ e POSTURA %s: midiendo el pitch medio %d s YA (equilibrando) -> NO toques el robot; "
                              "no cambia theta0, va a la tabla", ALT_NOMBRE[E->alt_e_post >= 0 ? E->alt_e_post : 1],
                         EQ_TH0_MS / 1000);
            } else {
                ESP_LOGW(TAG, "EQ e: midiendo theta0 %d s YA -> sujeta el robot QUIETO en el punto en que no pesa",
                         EQ_TH0_MS / 1000);
            }
            break;
        case AV_EQ_E_FIN:
            if (E->EQE.en_eq) {                      /* (fase 19, cabecera A3) */
                const int pp = (E->EQE.post >= 0) ? E->EQE.post : 1;
                ESP_LOGW(TAG, "EQ e POSTURA %s | pitch medio %+.2f gr desv %.2f (n %" PRIu32 ") | th0 en vigor medio %+.2f gr "
                              "(err medio %+.2f) | roll medio %+.1f gr | patas L %d R %d us | tabla th0 %s %+.2f gr (media de %d "
                              "tomas) | %s%s",
                         ALT_NOMBRE[pp], (double)E->EQE.media, (double)E->EQE.desv, E->EQE.n, (double)E->EQE.th0_media,
                         (double)(E->EQE.media - E->EQE.th0_media), (double)E->EQE.roll_media, E->SERVO_EST[0].actual_us,
                         E->SERVO_EST[1].actual_us, ALT_NOMBRE[pp], (double)E->EQE.tabla_media, E->EQE.tabla_n,
                         E->EQE.ok ? "" : "RECHAZADO: ", E->EQE.motivo);
            } else {
                ESP_LOGW(TAG, "EQ e | th0 %+.2f gr | n %" PRIu32 " desv %.2f gr | %s%s",
                         (double)E->EQE.media, E->EQE.n, (double)E->EQE.desv, E->EQE.ok ? "" : "RECHAZADO: ", E->EQE.motivo);
            }
            break;
        case AV_EQ_ENTRA: {
            char pos[144];
            texto_pos(pos, sizeof(pos), E->pos_pedido, EQ_KX[E->pos_kx_idx], pos_kxd_actual(), E->pos_signo,
                      E->f17_comp_on, E->f17_uf_v, E->f17_vel10);
            ESP_LOGW(TAG, "EQ ENTRA | Kp %.1f V/rad Kd %.2f Kv %.2f V/(rad/s) | th0 %+.2f gr | signos FOC1 %+d FOC2 %+d | "
                          "techo %.1f V con rampa de %d ms | auto-th0 %.1f | rumbo %s (fuente %s Kpsi %.1f Kr %.2f signo %+d) | "
                          "ESPACIO para, q sale | imu %d Hz | pulso T %+.1f V %d ms | altura %s Kd %s tabla %s | "
                          "x 0 cm xref 0 cm | pos %s",
                     (double)EQ_KP[E->eq_kp_idx],
                     (double)E->eq_kd_v, (double)EQ_KV[E->eq_kv_idx], (double)E->eq_th0_gr,
                     (int)E->eq_signo[0], (int)E->eq_signo[1], (double)EQ_TECHO_V, EQ_RAMPA_MS,
                     (double)EQ_TRIM[E->eq_trim_idx], E->eq_giro_on ? "si" : "no",
                     GIRO_FUENTE_TXT[E->giro_fuente], (double)EQ_GIRO_KPSI[E->giro_kpsi_idx],   /* (fase 18) */
                     (double)EQ_GIRO_KR[E->giro_kr_idx], (int)EQ_GIRO_SIGNO,
                     IMU_HZ_ESC[E->imu_hz_aplicada], (double)EQ_PULSO_V[E->pulso_idx], EQ_PULSO_MS,
                     E->alt_post >= 0 ? ALT_NOMBRE[E->alt_post] : "INTERMEDIA",       /* (fase 19) */
                     (E->alt_tabla_modo != ALT_TABLA_OFF && E->alt_post >= 0 && E->alt_kd_ok[E->alt_post]) ? "de la tabla" : "de la escalera",
                     ALT_TABLA_TXT[E->alt_tabla_modo], pos);
            break;
        }
        case AV_EQ_FIN: {
            eqfin_t f;
            portENTER_CRITICAL(&E->mux_lazo);
            f = E->EQF;
            portEXIT_CRITICAL(&E->mux_lazo);
            const eqv_t &s = f.s;
            const float nn = s.n ? (float)s.n : 1.0f;
            const float err_max = fmaxf(fabsf(s.err_min), fabsf(s.err_max));
            const float u_max   = fmaxf(fabsf(s.u_min), fabsf(s.u_max));
            const float vbat = g_bat_ultima;
            char pos[144];
            texto_pos(pos, sizeof(pos), f.pos_on, f.pos_kx, f.pos_kxd, f.pos_signo, f.comp_on, f.uf, f.vel10);
            ESP_LOGW(TAG, "EQ FIN | motivo %s | dur %.1f s | Kp %.1f Kd %.2f Kv %.2f | th0 %+.2f | err rms %.2f max %.2f gr | "
                          "cruces/s %.1f | u rms %.2f max %.2f V | sat %.1f %% | ws media %+.1f rad/s | "
                          "av max FOC1 %.0f FOC2 %.0f gr | imu edad max %" PRIu32 " ms | dt max %" PRIu32 " us | "
                          "calc max %" PRIu32 " us | bat %.2f V | pasadas %" PRIu32
                          " | imu %d Hz | muestra max %.1f ms | lat max %" PRIu32 " us | auto-th0 %.1f"
                          " | comp act %.0f %% cambios/s %.2f uc media %+.3f V"
                          " | dx max %.1f rms %.1f cm | x fin %+.1f xref %+.1f cm | th0 tope %" PRIu32 " | pos %s"
                          " | rumbo %s fuente %s Kpsi %.1f Kr %.2f | e rumbo rms %.2f max %.1f gr | ug rms %.2f V | "
                          "giro tope %.1f %% presu %.1f %% | altura %s tabla %s",
                     texto_eq_motivo(f.motivo), (double)f.dur_s, (double)f.kp, (double)f.kd, (double)f.kv,
                     (double)f.th0, (double)sqrtf(s.err_sum2 / nn), (double)(s.n ? err_max : 0.0f),
                     (double)(f.dur_s > 0.0f ? (float)s.cruces / f.dur_s : 0.0f),
                     (double)sqrtf(s.u_sum2 / nn), (double)(s.n ? u_max : 0.0f),
                     (double)(100.0f * (float)s.n_sat / nn), (double)(s.ws_sum / nn),
                     (double)s.av_max[0], (double)s.av_max[1], s.edad_max_us / 1000u, s.dt_max, s.calc_max,
                     (double)vbat, s.n, IMU_HZ_ESC[E->imu_hz_aplicada], (double)s.muestra_max_us / 1000.0,
                     s.lat_max_us, (double)EQ_TRIM[E->eq_trim_idx],
                     (double)(100.0f * (float)s.n_comp / nn),
                     (double)(f.dur_s > 0.0f ? (float)s.comp_cambios / f.dur_s : 0.0f),
                     (double)(s.uc_sum / nn),
                     (double)s.dx_max_cm, (double)sqrtf(s.dx_sum2 / nn), (double)s.x_cm, (double)s.xref_cm,
                     s.n_th0_tope, pos,
                     f.giro_on ? "si" : "no", GIRO_FUENTE_TXT[f.giro_fuente], (double)f.kpsi, (double)f.kr,   /* (fase 18) */
                     (double)sqrtf(s.e_psi_sum2 / nn), (double)s.e_psi_max, (double)sqrtf(s.ug_sum2 / nn),
                     (double)(100.0f * (float)s.n_gtope / nn), (double)(100.0f * (float)s.n_gpresu / nn),
                     E->alt_post >= 0 ? ALT_NOMBRE[E->alt_post] : "INTERMEDIA", ALT_TABLA_TXT[E->alt_tabla_modo]);   /* (fase 19) */
            break;
        }
        case AV_EQ_RECHAZO:
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s (valor %.1f)", (char)a.motor, texto_eq_rechazo(a.motivo),
                     (double)a.valor);
            break;
        case AV_EQ_PULSO_INI:
            ESP_LOGW(TAG, "EQ T %" PRIu32 " INICIO | %+.1f V a las dos ruedas durante %d ms | t %.1f s desde la entrada | "
                          "imu %d Hz | grabando %d s: NO toques el robot (solo la mano cerca) | comp %s Uf %.2f V / vel %s",
                     E->PUL.k, (double)E->PUL.amp, EQ_PULSO_MS, (double)a.valor, E->PUL.imu_hz, EQ_PULSO_VENTANA_MS / 1000,
                     E->f17_comp_on ? "on" : "off", (double)E->f17_uf_v, E->f17_vel10 ? "10p" : "lib");
            break;
        case AV_EQ_PULSO_FIN:
            imprimir_pulso();
            break;
        case AV_EQ_POS_MODO:
            /* (fase 16) lo escribe el lazo al aplicar X (o al entrar con X pedido) */
            if (a.motivo) {
                ESP_LOGW(TAG, "EQ pos | termino de posicion ENCENDIDO (th0 automatico parado) | th0 base %+.2f gr | "
                              "xref %+.1f cm (x %+.1f) | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (= +%.2f V/(rad/s) sobre Kv) | "
                              "signo %+d | tope th0 +-%.0f gr",
                         (double)E->pos_th0_base, (double)E->pos_xref_cm, (double)E->pos_aviso_x_cm,
                         (double)EQ_KX[E->pos_kx_idx], (double)pos_kxd_actual(), (double)pos_kxd_como_kv(),
                         (int)E->pos_signo, (double)EQ_POS_TH0_MAX_GR);
            } else {
                ESP_LOGW(TAG, "EQ pos | termino de posicion APAGADO: vuelve el th0 automatico %.1f desde th0 %+.2f gr | x %+.1f cm",
                         (double)EQ_TRIM[E->eq_trim_idx], (double)E->pos_th0_base, (double)E->pos_aviso_x_cm);
            }
            break;
        case AV_EQ_POS_REF:
            if (a.motivo == 1) {
                ESP_LOGW(TAG, "EQ pos xref | ESCALON: xref %+.1f cm (x %+.1f, +%.1f cm adelante) | seguimiento EQ POS %" PRIu32
                              " empezado: NO toques el robot (la mano cerca)",
                         (double)a.valor, (double)E->pos_aviso_x_cm, (double)EQ_POS_ESCALON_CM, E->SEG.k);
            } else {
                ESP_LOGW(TAG, "EQ pos xref | AQUI: xref %+.1f cm", (double)a.valor);
            }
            break;
        case AV_EQ_POS_FIN:
            imprimir_seg();
            break;
        case AV_EQ_GIRO_REF:
            /* (fase 18) lo escribe el lazo al aplicar una tecla de rumbo */
            ESP_LOGW(TAG, "EQ giro ref | desfase %+d gr (antes %+d) | rumbo de entrada %+.1f gr -> referencia %+.1f gr | "
                          "escalon %+d gr | fuente %s Kpsi %.1f Kr %.2f | seguimiento EQ GIRO %" PRIu32
                          " empezado: NO toques el robot (la mano cerca)",
                     (int)a.valor, (int)E->giro_off_de, (double)E->giro_psi0_gr, (double)E->giro_ref_gr,
                     (int)a.valor - (int)E->giro_off_de, GIRO_FUENTE_TXT[E->s_giro_fuente],
                     (double)EQ_GIRO_KPSI[E->giro_kpsi_idx], (double)EQ_GIRO_KR[E->giro_kr_idx], E->GIR.k);
            break;
        case AV_EQ_GIRO_ESC: {
            /* (fase 18, cabecera R7) la linea del escalon, a los 6 s */
            gir_t g;
            portENTER_CRITICAL(&E->mux_lazo);
            g = E->GIR_ESC;
            portEXIT_CRITICAL(&E->mux_lazo);
            const float n1 = g.n1 ? (float)g.n1 : 1.0f;
            const float esc = fabsf(g.escalon_gr);
            const float sob_pc = (esc > 0.5f) ? 100.0f * g.sobrepaso_gr / esc : 0.0f;
            char llega[40], asienta[48], fin[48];
            if (g.t_llega_s >= 0.0f) snprintf(llega, sizeof(llega), "en %.2f s", (double)g.t_llega_s);
            else                     snprintf(llega, sizeof(llega), "NO LLEGA");
            if (fabsf(g.e_fin) <= EQ_GIRO_LLEGA_GR) snprintf(asienta, sizeof(asienta), "a %.2f s", (double)g.t_fuera_s);
            else                                     snprintf(asienta, sizeof(asienta), "NO (fuera al final)");
            const bool cumple = g.t_llega_s >= 0.0f && g.t_llega_s <= 3.0f && (esc < 0.5f || sob_pc <= 10.0f);
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO a %.1f s (%s)", (double)g.dur_s,
                                         g.motivo_fin == 254 ? "otra referencia" : texto_eq_motivo(g.motivo_fin));
            else                snprintf(fin, sizeof(fin), "%s", cumple ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ GIRO %" PRIu32 " | escalon %+.0f gr (desfase %+d -> %+d) | t %.1f s | fuente %s Kpsi %.1f Kr %.2f | "
                          "llega a 2 gr %s | asentado en 2 gr %s | sobrepaso %.1f gr (%.0f %%) | cruza 180 %s | e fin %+.1f gr | "
                          "pitch rms %.2f max %.2f gr | u max %.2f V ug max %.2f V | sat %.1f %% tope %.1f %% presu %.1f %% | "
                          "dx max %.1f cm | %s (llega <= 3 s y sobrepaso <= 10 %%)",
                     g.k, (double)g.escalon_gr, g.off_de, g.off_a, (double)g.t_entrada_s, GIRO_FUENTE_TXT[g.fuente],
                     (double)g.kpsi, (double)g.kr, llega, asienta, (double)g.sobrepaso_gr, (double)sob_pc,
                     g.cruza180 ? "si" : "no", (double)g.e_fin, (double)sqrtf(g.p2_1 / n1), (double)g.pmax_1,
                     (double)g.umax_1, (double)g.ugmax_1, (double)(100.0f * (float)g.sat1 / n1),
                     (double)(100.0f * (float)g.tope1 / n1), (double)(100.0f * (float)g.presu1 / n1),
                     (double)g.dx_max_1, fin);
            break;
        }
        case AV_EQ_GIRO_SOS: {
            /* (fase 18, cabecera R7) la linea del sostenido, a los 36 s */
            gir_t g;
            portENTER_CRITICAL(&E->mux_lazo);
            g = E->GIR_SOS;
            portEXIT_CRITICAL(&E->mux_lazo);
            const float n2 = g.n2 ? (float)g.n2 : 1.0f;
            const float sost = g.dur_s - EQ_GIRO_FASE1_S;
            char fin[64];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO (%s)",
                                         g.motivo_fin == 254 ? "otra referencia" : texto_eq_motivo(g.motivo_fin));
            else                snprintf(fin, sizeof(fin), "%s", g.e2_max <= 3.0f ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ GIRO %" PRIu32 " SOSTENIDO | %.1f s de %.0f | desfase %+d gr | fuente %s Kpsi %.1f Kr %.2f | "
                          "e max %.1f rms %.2f media %+.2f gr | cruza 180 %s | pitch rms %.2f gr | sat %.1f %% presu %.1f %% | "
                          "dx max %.1f cm | %s (|e| <= 3 gr)",
                     g.k, (double)sost, (double)(EQ_GIRO_FASE2_S - EQ_GIRO_FASE1_S), g.off_a, GIRO_FUENTE_TXT[g.fuente],
                     (double)g.kpsi, (double)g.kr, (double)g.e2_max, (double)sqrtf(g.e2_sum2 / n2),
                     (double)(g.e2_sum / n2), g.cruza180 ? "si" : "no", (double)sqrtf(g.p2_2 / n2),
                     (double)(100.0f * (float)g.sat2 / n2), (double)(100.0f * (float)g.presu2 / n2),
                     (double)g.dx_max_2, fin);
            break;
        }
        case AV_EQ_GANANCIAS:
            ESP_LOGW(TAG, "EQ ganancias | Kp %.1f V/rad Kd %.2f Kv %.2f V/(rad/s) | tabla Kd: BAJA %s%.2f NOMINAL %s%.2f ALTA %s%.2f",
                     (double)EQ_KP[E->eq_kp_idx], (double)E->eq_kd_v, (double)EQ_KV[E->eq_kv_idx],
                     E->alt_kd_ok[0] ? "" : "(sin) ", (double)E->alt_kd[0], E->alt_kd_ok[1] ? "" : "(sin) ", (double)E->alt_kd[1],
                     E->alt_kd_ok[2] ? "" : "(sin) ", (double)E->alt_kd[2]);
            break;
        case AV_ARR_INI:
            /* (fase 17, G1) */
            ESP_LOGW(TAG, "ARR INICIO | %s | %s | %d rampas (+ - + - + -) de 0 a %.2f V a %.0f mV cada %d ms, con %d ms a 0 V "
                          "antes de cada una | arranca = %.0f gr de giro, se para = < %.0f gr en medio escalon | corte de "
                          "recorrido %.0f gr | ESPACIO lo corta",
                     ARR_NOMBRE[(a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0],
                     a.motor == ARR_OBJ_LAS_DOS ? "EN EL SUELO, la mano encima y nada delante" : "EN EL AIRE, rueda libre",
                     ARR_N, (double)ARR_UQ_MAX_V, (double)(ARR_PASO_V * 1000.0f), ARR_PASO_MS, ARR_REPOSO_MS,
                     (double)ARR_GIRA_GR, (double)ARR_QUIETO_GR, (double)ARR_RECORRIDO_GR);
            break;
        case AV_ARR_RAMPA: {
            arr_rampa_t r;
            const int k = (a.motivo < ARR_N) ? a.motivo : 0;
            portENTER_CRITICAL(&E->mux_lazo);
            r = E->ARR.r[k];
            portEXIT_CRITICAL(&E->mux_lazo);
            const char *nom = ARR_NOMBRE[(a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0];
            if (r.u_arr < 0.0f) {
                ESP_LOGW(TAG, "ARR %d | %s | sentido %+d | NO ARRANCA hasta %.2f V | ruido w reposo %.3f rad/s | giro %+.1f gr",
                         k + 1, nom, (int)r.sentido, (double)ARR_UQ_MAX_V, (double)r.ruido_w, (double)r.giro_gr);
            } else {
                ESP_LOGW(TAG, "ARR %d | %s | sentido %+d | arranca %.3f V a %.2f s | para %.3f V%s | histeresis %.3f V | "
                              "ruido w reposo %.3f rad/s | giro %+.1f gr",
                         k + 1, nom, (int)r.sentido, (double)r.u_arr, (double)r.t_arr_s, (double)r.u_par,
                         r.u_par <= 0.0f ? " (siguio girando hasta 0 V: inercia)" : "",
                         (double)(r.u_arr - r.u_par), (double)r.ruido_w, (double)r.giro_gr);
            }
            break;
        }
        case AV_ARR_FIN: {
            arr_t c;
            portENTER_CRITICAL(&E->mux_lazo);
            memcpy(&c, (const void *)&E->ARR, sizeof(c));
            portEXIT_CRITICAL(&E->mux_lazo);
            const int ob = (a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0;
            char ua[96], up[96];
            int la = 0, lp = 0;
            float sa[2] = { 0, 0 }, sp[2] = { 0, 0 }, ruido = 0.0f;
            int na[2] = { 0, 0 }, np[2] = { 0, 0 }, hechas = 0;
            for (int k = 0; k < ARR_N && k < c.k; k++) {
                const arr_rampa_t &r = c.r[k];
                const int d = (r.sentido > 0) ? 0 : 1;
                hechas++;
                if (r.ruido_w > ruido) ruido = r.ruido_w;
                if (r.u_arr >= 0.0f) { sa[d] += r.u_arr; na[d]++; la += snprintf(ua + la, sizeof(ua) - la, " %+.3f", (double)(r.sentido * r.u_arr)); }
                else                 { la += snprintf(ua + la, sizeof(ua) - la, " %cNO", r.sentido > 0 ? '+' : '-'); }
                if (r.u_par >= 0.0f) { sp[d] += r.u_par; np[d]++; lp += snprintf(up + lp, sizeof(up) - lp, " %+.3f", (double)(r.sentido * r.u_par)); }
                else                 { lp += snprintf(up + lp, sizeof(up) - lp, " %c-", r.sentido > 0 ? '+' : '-'); }
                if (la >= (int)sizeof(ua)) la = sizeof(ua) - 1;
                if (lp >= (int)sizeof(up)) lp = sizeof(up) - 1;
            }
            if (la == 0) snprintf(ua, sizeof(ua), " -");
            if (lp == 0) snprintf(up, sizeof(up), " -");
            const char *fin = (c.motivo_fin == 0) ? "completa" :
                              (c.motivo_fin == 2) ? "CORTADA por el recorrido de 720 gr" : "CORTADA (ESPACIO o corte)";
            ESP_LOGW(TAG, "ARR FIN | %s | %s | rampas %d de %d | arranca [%s ] V | para [%s ] V | "
                          "media arranca + %.3f - %.3f V | media para + %.3f - %.3f V | ruido w max %.3f rad/s | "
                          "giro serie %+.0f gr | bat %.2f V",
                     ARR_NOMBRE[ob], fin, hechas, ARR_N, ua, up,
                     (double)(na[0] ? sa[0] / na[0] : -1.0f), (double)(na[1] ? sa[1] / na[1] : -1.0f),
                     (double)(np[0] ? sp[0] / np[0] : -1.0f), (double)(np[1] ? sp[1] / np[1] : -1.0f),
                     (double)ruido, (double)c.giro_serie_gr, (double)g_bat_ultima);
            if (ob == ARR_OBJ_LAS_DOS && c.motivo_fin == 0) {
                ESP_LOGW(TAG, "F17 comp | U_f %.3f V = media de las paradas de esta serie (8 / 9 lo cambian; O enciende "
                              "la compensacion, ahora %s)", (double)E->f17_uf_v, E->f17_comp_on ? "ENCENDIDA" : "APAGADA");
            }
            break;
        }
        /* ---- (fase 19, cabecera A2-A5) la altura ---- */
        case AV_ALT_EMPIEZA: {
            const int aa = (int)a.motivo;
            ESP_LOGW(TAG, "ALT rampa %" PRIu32 " | %s -> %s | L %d -> %d us, R %d -> %d us (theta calc L %+.1f -> %+.1f gr) | "
                          "%.2f s (%.0f s para todo baja <-> alta) | %s | tabla %s",
                     E->ALR.k, E->ALR.de >= 0 ? ALT_NOMBRE[E->ALR.de] : "INTERMEDIA", ALT_NOMBRE[aa], E->ALR.us0[0], E->ALR.us1[0],
                     E->ALR.us0[1], E->ALR.us1[1], (double)alt_theta_L(E->ALR.us0[0]), (double)alt_theta_L(E->ALR.us1[0]),
                     (double)a.valor, (double)ALT_RAMPA_S[E->alt_rampa_idx],
                     E->ALR.en_eq ? "EQUILIBRANDO: la mano encima la primera vez; seguimiento EQ ALT abierto"
                               : "motores SIN par (patas solo)",
                     ALT_TABLA_TXT[E->alt_tabla_modo]);
            break;
        }
        case AV_ALT_LLEGA:
            ESP_LOGW(TAG, "ALT llega %" PRIu32 " | postura %s | L %d us R %d us (theta calc L %+.1f R %+.1f gr) | rampa %.2f s",
                     E->ALR.k, ALT_NOMBRE[(int)a.motivo], E->SERVO_EST[0].actual_us, E->SERVO_EST[1].actual_us,
                     (double)servo_theta_de_us(0, E->SERVO_EST[0].actual_us), (double)servo_theta_de_us(1, E->SERVO_EST[1].actual_us),
                     (double)a.valor);
            break;
        case AV_ALT_PARADA:
            ESP_LOGW(TAG, "ALT PARADA %" PRIu32 " | rampa congelada al %.0f %% (%s) | L %d us R %d us: las patas se quedan "
                          "sujetas AHI (postura %s); < o > sale de ahi",
                     E->ALR.k, (double)(100.0f * a.valor), texto_eq_motivo(a.motivo), E->SERVO_EST[0].actual_us,
                     E->SERVO_EST[1].actual_us, E->alt_post >= 0 ? ALT_NOMBRE[E->alt_post] : "INTERMEDIA");
            break;
        case AV_ALT_TABLA:
            ESP_LOGW(TAG, "EQ ALT tabla | %s | postura %s | th0 base %+.2f -> %+.2f gr (%s) | Kd %.2f -> %.2f (%s)",
                     ALT_TABLA_TXT[a.motivo < 3 ? a.motivo : 0], ALT_NOMBRE[E->alt_av_post >= 0 ? E->alt_av_post : 1],
                     (double)E->alt_av_th0_de, (double)E->alt_av_th0_a,
                     E->alt_av_th0_ok ? "de la tabla" : "SIN theta0 medido en esa postura: no se toca",
                     (double)E->alt_av_kd_de, (double)E->alt_av_kd_a,
                     E->alt_av_kd_ok ? "de la tabla" : "SIN Kd en esa postura: no se toca");
            break;
        case AV_ALT_QUIETO_INI:
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " QUIETO empezado | postura %s | %.0f s: SUELTA el robot (la mano cerca) | "
                          "criterio pitch rms <= %.1f gr, dx max <= %.2f cm, sin cortes",
                     E->ALS.k, E->alt_post >= 0 ? ALT_NOMBRE[E->alt_post] : "INTERMEDIA", (double)ALT_QUIETO_S,
                     (double)ALT_QUIETO_RMS_GR, (double)ALT_QUIETO_DX_CM);
            break;
        case AV_ALT_CAMBIO: {
            alt_seg_t g;
            portENTER_CRITICAL(&E->mux_lazo);
            g = E->ALS_CAMBIO;
            portEXIT_CRITICAL(&E->mux_lazo);
            const float n1 = g.n1 ? (float)g.n1 : 1.0f;
            const float err_max = fmaxf(g.err_max_r, g.err_max_t);
            const float asienta = (g.t_fuera_s < 0.0f) ? 0.0f : g.t_fuera_s;
            char fin[72];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO (%s)",
                                         g.motivo_fin == 253 ? "otra postura" : texto_eq_motivo(g.motivo_fin));
            else snprintf(fin, sizeof(fin), "%s", (err_max <= ALT_ERR_MAX_GR && asienta <= ALT_ASIENTA_MAX_S) ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " | %s -> %s | rampa %.2f s | t %.1f s | tabla %s | err max rampa %.2f despues %.2f gr | "
                          "asentado en %.0f gr a %.2f s | pitch %+.2f -> %+.2f gr | th0 base %+.2f -> %+.2f gr (salto %+.2f) | "
                          "Kd %.2f -> %.2f | roll %+.1f [%+.1f %+.1f] cambio max %.1f fin %+.1f gr | u max %.2f V sat %.1f %% | "
                          "dx max %.1f fin %+.1f cm | %s (|err| <= %.0f gr y asentado <= %.0f s)",
                     g.k, g.de >= 0 ? ALT_NOMBRE[g.de] : "INTERMEDIA", g.a >= 0 ? ALT_NOMBRE[g.a] : "?",
                     (double)g.dur_rampa_s, (double)g.t_entrada_s, ALT_TABLA_TXT[g.modo_tabla],
                     (double)g.err_max_r, (double)g.err_max_t, (double)ALT_ASIENTA_GR, (double)asienta,
                     (double)g.pitch_ini, (double)g.pitch_fin, (double)g.th0_antes, (double)g.th0_desp,
                     (double)(g.salto ? g.salto_gr : 0.0f), (double)g.kd_antes, (double)g.kd_desp,
                     (double)g.roll_ini, (double)g.roll_min, (double)g.roll_max, (double)g.droll_max, (double)g.roll_fin,
                     (double)g.u_max, (double)(100.0f * (float)g.sat1 / n1), (double)g.dx_max_1, (double)g.dx_fin,
                     fin, (double)ALT_ERR_MAX_GR, (double)ALT_ASIENTA_MAX_S);
            break;
        }
        case AV_ALT_QUIETO: {
            alt_seg_t g;
            portENTER_CRITICAL(&E->mux_lazo);
            g = E->ALS_QUIETO;
            portEXIT_CRITICAL(&E->mux_lazo);
            const float n3 = g.n3 ? (float)g.n3 : 1.0f;
            const float rms = sqrtf(g.e3_sum2 / n3);
            char fin[72];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO a %.1f s (%s)", (double)g.dur_q_s,
                                         g.motivo_fin == 253 ? "otra postura" : texto_eq_motivo(g.motivo_fin));
            else snprintf(fin, sizeof(fin), "%s", (rms <= ALT_QUIETO_RMS_GR && g.dx3_max <= ALT_QUIETO_DX_CM) ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " QUIETO | %.1f s de %.0f | postura %s (%s) | Kd %.2f | pitch rms %.2f max %.2f gr | "
                          "dx max %.2f rms %.2f cm | roll medio %+.1f gr | sat %.1f %% | %s (rms <= %.1f gr y dx max <= %.2f cm)",
                     g.k, (double)g.dur_q_s, (double)ALT_QUIETO_S, g.a >= 0 ? ALT_NOMBRE[g.a] : "INTERMEDIA",
                     g.tipo == 1 ? "tecla =" : "tras el cambio", (double)g.kd_desp, (double)rms, (double)g.e3_max,
                     (double)g.dx3_max, (double)sqrtf(g.dx3_sum2 / n3), (double)(g.roll3_sum / n3),
                     (double)(100.0f * (float)g.sat3 / n3), fin, (double)ALT_QUIETO_RMS_GR, (double)ALT_QUIETO_DX_CM);
            break;
        }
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
    if (E->estado == EST_REPOSO) return '-';
    if ((E->estado == EST_LAZO || E->estado == EST_ARRANCANDO || E->estado == EST_CALIBRANDO)) return '1';
    return '0';
}

static void marca(void)
{
    g_marcas++;
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | t %.1f s | estado %s | periodo %d ms | Uq max %.1f V | "
                  "servos %d/%d us | ensayo %s | EN1 %c EN2 %c -> apunta junto a MARCA %" PRIu32
                  " la lectura del multimetro (con su unidad y donde estaba la punta roja)",
             g_marcas, (double)(esp_timer_get_time() / 1000000.0), NOMBRE_ESTADO[E->estado],
             PERIODO_MS[E->periodo], (double)UQ_ESCALON[E->escalon],
             E->SERVO_EST[0].actual_us, E->SERVO_EST[1].actual_us,
             E->ensayo ? "en marcha" : "parado", en_mandada(0), en_mandada(1), g_marcas);
}

/* ---- (robot) R2: pitch minimo/maximo de la ventana y prueba de signos 'u' ----
 * Todo esto lo usa SOLO la tarea de informe (imu_tick() cada 10 ms, la tecla
 * y la linea I), asi que no necesita mux propio. */
static float       g_pitch_min = 999.0f, g_pitch_max = -999.0f;
static bool        g_cap_activa = false;
static int64_t     g_cap_fin_us = 0;
static uint32_t    g_cap_n = 0;
static bool        g_cap_ini_ok = false;
static imu_robot_t g_cap_ini;
static float       g_cap_pico[3];      /* gx, gy, gz: el valor de mayor |.| de la ventana, CON su signo */

static void tecla_captura(void)
{
    if (g_cap_activa) { ESP_LOGW(TAG, "PRUEBA DE SIGNOS: ya hay una en marcha"); return; }
    g_cap_ini_ok = imu_robot(&g_cap_ini);
    g_cap_pico[0] = g_cap_pico[1] = g_cap_pico[2] = 0.0f;
    g_cap_fin_us = esp_timer_get_time() + (int64_t)IMU_CAPTURA_MS * 1000;
    g_cap_n++;
    g_cap_activa = true;
    ESP_LOGW(TAG, "PRUEBA DE SIGNOS u %" PRIu32 ": %d s de captura YA. Inclina el robot a la postura y quedate quieto "
                  "en ella hasta que salga la linea 'IMU u %" PRIu32 "'", g_cap_n, IMU_CAPTURA_MS / 1000, g_cap_n);
}

/* ---- (fase 19, cabecera A4) El pendulo colgado: tecla 7 ----
 * Toda de la tarea de informe (como la prueba u). Graba gy con la hora de la
 * MUESTRA que da el BNO085 (t_gyro_m_us) y, al acabar, cuenta los pasos por
 * cero. */
static int64_t  g_pend_t0_us = 0, g_pend_fin_us = 0, g_pend_ult_us = 0;
static uint32_t g_pend_k = 0, g_pend_n = 0;
static int      g_pend_post = -1;
static float    g_pend_t[PEND_N];             /* s desde la tecla */
static float    g_pend_gy[PEND_N];            /* rad/s */
static float    g_pend_pitch_s = 0.0f;

static void tecla_pendulo(void)
{
    const int est = E->estado;
    if (E->pend_activa) { ESP_LOGW(TAG, "PEND 7 RECHAZADO: ya hay una captura en marcha (12 s)"); return; }
    if (est != EST_REPOSO && est != EST_ARMADO) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: el pendulo va con los motores SIN par (REPOSO o ARMADO): ESPACIO primero");
        return;
    }
    if (E->alt_rampa_activa || E->alt_post < 0 || !E->SERVO_EST[0].activo || !E->SERVO_EST[1].activo) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: las patas tienen que estar enganchadas y quietas en una postura (s, y < o >)");
        return;
    }
    g_pend_k++;
    g_pend_post = E->alt_post;
    g_pend_n = 0;
    g_pend_pitch_s = 0.0f;
    g_pend_ult_us = 0;
    g_pend_t0_us = esp_timer_get_time();
    g_pend_fin_us = g_pend_t0_us + (int64_t)PEND_MS * 1000;
    E->pend_activa = true;
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s (L %d R %d us) | %d s de captura YA: robot boca abajo cogido por las DOS "
                  "ruedas, empuja el cuerpo unos 10 gr, SUELTALO y no lo toques hasta la linea 'PEND %" PRIu32 " |'",
             g_pend_k, ALT_NOMBRE[g_pend_post], E->SERVO_EST[0].actual_us, E->SERVO_EST[1].actual_us, PEND_MS / 1000, g_pend_k);
}

/* Cuenta los pasos por cero de gy y saca T. Una media oscilacion es el tramo
 * entre dos pasos por cero confirmados (histeresis de PEND_HIST_RAD_S) y vale
 * si su pico pasa de PEND_PICO_MIN_RAD_S; se usa la tanda mas larga de medias
 * oscilaciones validas seguidas. El paso por cero se interpola entre las dos
 * muestras en que gy cambia de signo. */
static void pend_analizar(void)
{
    const uint32_t n = g_pend_n;
    static float tc[96];                 /* hora de cada paso por cero confirmado (s); static: fuera de la pila */
    static float pk[96];                 /* pico |gy| de la media oscilacion que ACABA en ese paso */
    int nc = 0, lado = 0;
    float t_z = -1.0f, pico = 0.0f;
    for (uint32_t j = 1; j < n && nc < 96; j++) {
        const float g0 = g_pend_gy[j - 1], g1 = g_pend_gy[j];
        if (((g0 < 0.0f) != (g1 < 0.0f)) && g1 != g0) {
            t_z = g_pend_t[j - 1] + (0.0f - g0) * (g_pend_t[j] - g_pend_t[j - 1]) / (g1 - g0);
        }
        if (fabsf(g1) > pico) pico = fabsf(g1);
        int nuevo = lado;
        if (g1 > PEND_HIST_RAD_S)       nuevo = +1;
        else if (g1 < -PEND_HIST_RAD_S) nuevo = -1;
        if (nuevo != lado) {
            if (lado != 0 && t_z >= 0.0f) {
                tc[nc] = t_z;
                pk[nc] = pico;
                nc++;
                pico = 0.0f;
            } else if (lado == 0) {
                pico = fabsf(g1);        /* el primer lado: el pico empieza a contar aqui */
            }
            lado = nuevo;
        }
    }
    /* media oscilacion i (de tc[i-1] a tc[i]) valida si pk[i] >= minimo; la
     * tanda mas larga de validas seguidas */
    int mejor_i0 = -1, mejor_len = 0, i0 = -1, len = 0;
    for (int i = 1; i < nc; i++) {
        if (pk[i] >= PEND_PICO_MIN_RAD_S) {
            if (len == 0) i0 = i;
            len++;
            if (len > mejor_len) { mejor_len = len; mejor_i0 = i0; }
        } else {
            len = 0;
        }
    }
    const int p = g_pend_post;
    const float hz = (n > 1) ? (float)(n - 1) / (g_pend_t[n - 1] - g_pend_t[0] + 1e-6f) : 0.0f;
    const float pitch_m = n ? g_pend_pitch_s / (float)n : 0.0f;
    /* la primera media oscilacion de la tanda puede llevar todavia el empujon
     * de la mano: se descarta si sobran */
    if (mejor_len > PEND_MIN_MEDIAS) { mejor_i0++; mejor_len--; }
    if (mejor_len < PEND_MIN_MEDIAS) {
        ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | NO VALE: %d medias oscilaciones con pico >= %.2f rad/s seguidas "
                      "(hacen falta %d; pasos por cero %d) | muestras %" PRIu32 " (%.0f Hz) | empujalo algo mas (~10 gr), "
                      "sueltalo y repite 7",
                 g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, (double)PEND_PICO_MIN_RAD_S, PEND_MIN_MEDIAS, nc, n,
                 (double)hz);
        return;
    }
    const int a = mejor_i0 - 1, b = mejor_i0 + mejor_len - 1;   /* pasos por cero de los extremos */
    const float T = 2.0f * (tc[b] - tc[a]) / (float)mejor_len;
    float hmin = 1e9f, hmax = 0.0f;
    for (int i = mejor_i0; i <= b; i++) {
        const float h = tc[i] - tc[i - 1];
        if (h < hmin) hmin = h;
        if (h > hmax) hmax = h;
    }
    const float w0 = 2.0f * (float)M_PI / T;
    const float l = EQ_G_MS2 / (w0 * w0);
    if (p >= 0) g_alt_T[p] = T;
    /* Kd de cada postura = 3,0 x T / T_nominal (cabecera A3), si las dos estan
     * medidas en este arranque y no lo ha puesto d/D a mano */
    char kdtxt[120];
    if (g_alt_T[ALT_NOMINAL] > 0.0f) {
        for (int q = 0; q < ALT_N; q++) {
            if (q == ALT_NOMINAL || g_alt_T[q] <= 0.0f || E->alt_kd_mano[q]) continue;
            float kd = ALT_KD_REF * g_alt_T[q] / g_alt_T[ALT_NOMINAL];
            if (kd < ALT_KD_MIN) kd = ALT_KD_MIN;
            if (kd > ALT_KD_MAX) kd = ALT_KD_MAX;
            E->alt_kd[q] = kd;
            E->alt_kd_ok[q] = 1;
        }
        if (p == ALT_NOMINAL) snprintf(kdtxt, sizeof(kdtxt), "NOMINAL: Kd %.2f de referencia", (double)ALT_KD_REF);
        else if (E->alt_kd_mano[p]) snprintf(kdtxt, sizeof(kdtxt), "Kd %s %.2f puesto a mano con d/D: no se cambia", ALT_NOMBRE[p], (double)E->alt_kd[p]);
        else snprintf(kdtxt, sizeof(kdtxt), "Kd %s = %.2f x T / T_nominal = %.2f x %.3f / %.3f = %.2f", ALT_NOMBRE[p],
                      (double)ALT_KD_REF, (double)ALT_KD_REF, (double)T, (double)g_alt_T[ALT_NOMINAL], (double)E->alt_kd[p]);
    } else {
        snprintf(kdtxt, sizeof(kdtxt), "falta T de la NOMINAL en este arranque para el Kd de %s", ALT_NOMBRE[p]);
    }
    /* la formula del diseno, para el registro (26 par. 4: Kp_min 7,7-12,9 V/rad, CALCULO) */
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | medias oscilaciones %d (pasos por cero %d) | T %.3f s (media oscilacion "
                  "%.3f..%.3f s) | omega0 %.2f rad/s | l = g/omega0^2 %.3f m | pico gy %.2f -> %.2f rad/s | pitch medio %+.1f gr "
                  "| muestras %" PRIu32 " (%.0f Hz) | %s | diseno 1,4 Kp_min/omega0 = %.2f..%.2f (calculo)",
             g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, nc, (double)T, (double)hmin, (double)hmax, (double)w0,
             (double)l, (double)pk[mejor_i0], (double)pk[b], (double)pitch_m, n, (double)hz, kdtxt,
             (double)(1.4f * 7.7f / w0), (double)(1.4f * 12.9f / w0));
}

static void imu_tick(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    if (r.pitch < g_pitch_min) g_pitch_min = r.pitch;
    if (r.pitch > g_pitch_max) g_pitch_max = r.pitch;
    /* (fase 19) pendulo: una muestra por informe NUEVO del giroscopo */
    if (E->pend_activa) {
        if (r.t_gyro_m_us != g_pend_ult_us && g_pend_n < PEND_N) {
            g_pend_ult_us = r.t_gyro_m_us;
            g_pend_t[g_pend_n]  = (float)(r.t_gyro_m_us - g_pend_t0_us) / 1e6f;
            g_pend_gy[g_pend_n] = r.gy;
            g_pend_pitch_s += r.pitch;
            g_pend_n++;
        }
        if (esp_timer_get_time() >= g_pend_fin_us) {
            E->pend_activa = false;
            pend_analizar();
        }
    }
    if (!g_cap_activa) return;

    const float g[3] = { r.gx, r.gy, r.gz };
    for (int k = 0; k < 3; k++) if (fabsf(g[k]) > fabsf(g_cap_pico[k])) g_cap_pico[k] = g[k];
    if (esp_timer_get_time() < g_cap_fin_us) return;

    g_cap_activa = false;
    const imu_robot_t &a = g_cap_ini;
    /* UNA linea: los tres angulos de la postura final, lo que han cambiado
     * desde que se pulso u, y las tres velocidades (el pico con signo de la
     * ventana: en una postura quieta el giroscopo da ~0, el signo se ve
     * mientras se inclina). */
    /* (fase 18) el cambio de yaw por el camino corto (puede cruzar +-180) */
    float dyaw = g_cap_ini_ok ? (r.yaw - a.yaw) : 0.0f;
    while (dyaw > 180.0f) dyaw -= 360.0f;
    while (dyaw < -180.0f) dyaw += 360.0f;
    ESP_LOGW(TAG, "IMU u %" PRIu32 " | FINAL pitch %+.1f roll %+.1f yaw %+.1f gr | CAMBIO pitch %+.1f roll %+.1f gr"
                  " | PICO gx %+.3f gy %+.3f gz %+.3f rad/s | montaje IMU %d gr | esperado: morro abajo -> pitch + y gy +;"
                  " ladeado a la izquierda -> roll - y gx - | CAMBIO yaw %+.1f gr yaw_g %+.1f gr | esperado (fase 18):"
                  " girado a SU izquierda (antihorario visto desde arriba) -> yaw + y gz +",
             g_cap_n, (double)r.pitch, (double)r.roll, (double)r.yaw,
             g_cap_ini_ok ? (double)(r.pitch - a.pitch) : 0.0, g_cap_ini_ok ? (double)(r.roll - a.roll) : 0.0,
             (double)g_cap_pico[0], (double)g_cap_pico[1], (double)g_cap_pico[2], (int)IMU_GIRO_MONTAJE_GRADOS,
             (double)dyaw, g_cap_ini_ok ? (double)(r.yaw_g - a.yaw_g) : 0.0);
}

/* (fase 14) Linea EQ: cada 100 ms mientras la ley manda. Copia y vacia la
 * ventana EQV bajo mux_lazo (como recoger_ventana con VENT). */
static void eq_linea(void)
{
    static uint32_t n_linea = 0;
    static int64_t  t0_visto = -1;
    eqv_t v;
    portENTER_CRITICAL(&E->mux_lazo);
    v = E->EQV;
    memset(&E->EQV, 0, sizeof(E->EQV));
    portEXIT_CRITICAL(&E->mux_lazo);
    if (v.n == 0) return;
    const int64_t t0 = E->eq_t0_us;
    if (t0 != t0_visto) { t0_visto = t0; n_linea = 0; }   /* la cuenta empieza en cada entrada */
    n_linea++;
    const float nn = (float)v.n;
    ESP_LOGI(TAG, "EQ n %" PRIu32 " | t %.1f s | Kp %.1f Kd %.2f Kv %.2f | th0 %+.2f | err %+.2f [%+.2f %+.2f] gr | "
                  "gy %+.3f rad/s | u %+.2f [%+.2f %+.2f] V techo %.2f sat %" PRIu32 " | ws %+.1f rad/s | "
                  "av FOC1 %+.0f FOC2 %+.0f gr | cruces %" PRIu32 " | imu edad max %" PRIu32 " ms | "
                  "dt max %" PRIu32 " us calc max %" PRIu32 " us | bat %.2f V | imu %d Hz muestra max %.1f ms | "
                  "x %+.1f xref %+.1f cm dx max %.1f | pos %s %.2f int %+5.2f th0 tope %" PRIu32 " | seg %" PRIu32 " | v %+5.1f cm/s | "
                  "comp %s Uf %.2f V uc %+.3f act %.0f %% | vel %s | rumbo %s psi %+.1f ref %+.1f e %+.1f max %.1f gr | "
                  "ug rms %.2f [%+.2f %+.2f] V tope %" PRIu32 " presu %" PRIu32 " | Kpsi %.1f Kr %.2f | "
                  "ALT %s lam %.2f th0b %+.2f seg %" PRIu32 " | GIRO %" PRIu32 " | T %" PRIu32,
             n_linea, (double)((esp_timer_get_time() - t0) / 1e6), (double)EQ_KP[E->eq_kp_idx],
             (double)E->eq_kd_v, (double)EQ_KV[E->eq_kv_idx], (double)E->eq_th0_gr,
             (double)(v.err_sum / nn), (double)v.err_min, (double)v.err_max, (double)(v.gy_sum / nn),
             (double)(v.u_sum / nn), (double)v.u_min, (double)v.u_max, (double)v.techo, v.n_sat,
             (double)(v.ws_sum / nn), (double)v.av[0], (double)v.av[1], v.cruces, v.edad_max_us / 1000u,
             v.dt_max, v.calc_max, (double)g_bat_ultima, IMU_HZ_ESC[E->imu_hz_aplicada],
             (double)v.muestra_max_us / 1000.0,
             (double)v.x_cm, (double)v.xref_cm, (double)v.dx_max_cm,
             E->pos_on ? "Kx" : "auto", (double)(E->pos_on ? EQ_KX[E->pos_kx_idx] : EQ_TRIM[E->eq_trim_idx]),
             (double)E->s_pos_int_gr, v.n_th0_tope,
             (E->SEG.estado == 1) ? E->SEG.k : (uint32_t)0, (double)E->s_pos_v_filt_cms,
             E->f17_comp_on ? "on" : "off", (double)E->f17_uf_v, (double)(v.uc_sum / nn),
             (double)(100.0f * (float)v.n_comp / nn), E->f17_vel10 ? "10p" : "lib",
             E->eq_giro_on ? GIRO_FUENTE_TXT[E->s_giro_fuente] : "off",          /* (fase 18) */
             (double)v.psi, (double)v.ref, (double)v.e_psi, (double)v.e_psi_max,
             (double)sqrtf(v.ug_sum2 / nn), (double)v.ug_min, (double)v.ug_max, v.n_gtope, v.n_gpresu,
             (double)EQ_GIRO_KPSI[E->giro_kpsi_idx], (double)EQ_GIRO_KR[E->giro_kr_idx],
             E->alt_rampa_activa ? "RAMPA" : (E->alt_post >= 0 ? ALT_NOMBRE[E->alt_post] : "INTERMEDIA"),   /* (fase 19) */
             (double)E->alt_lambda, (double)(E->pos_on ? E->pos_th0_base : E->eq_th0_ref),
             (E->ALS.estado != 0) ? E->ALS.k : (uint32_t)0,
             (E->GIR.estado != 0) ? E->GIR.k : (uint32_t)0,
             (E->PUL.estado == 1) ? E->PUL.k : (uint32_t)0);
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
    const uint32_t periodo_us = (uint32_t)PERIODO_MS[E->periodo] * 1000u;
    const uint32_t calc = v.calc_max;
    const char *cabe = (calc <= (uint32_t)(MARGEN_CABE * periodo_us)) ? "CABE"
                     : (calc <= periodo_us ? "JUSTO" : "NO CABE");

    /* ---- linea A: motores, lazo y el desglose del tiempo ---- */
    ESP_LOGI(TAG, "A n %" PRIu32 " | t %.1f s | %s | lazo %d ms (%d Hz) %s%s | Uq max %.1f V%s%s%s"
                  "| CALCULO max %" PRIu32 " us (%.0f %% de T) | DESGLOSE max us: i2c1 %" PRIu32 " lf1 %" PRIu32
                  " mv1 %" PRIu32 " | i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " | resto %" PRIu32
                  " | dt max %" PRIu32 " | no caben (T / 0,8T): %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | lazo medio %.0f Hz | largas %" PRIu32 " | EQ %s",
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[E->estado], PERIODO_MS[E->periodo],
             1000 / PERIODO_MS[E->periodo], v.n ? "" : "SIN PASADAS DE LAZO ",
             cabe, (double)UQ_ESCALON[E->escalon],
             E->pico_queda_s > 0 ? " PICO" : "", E->ensayo ? " ENSAYO" : "", E->bloqueo ? " BLOQUEO " : " ",
             calc, 100.0f * (float)calc / (float)periodo_us,
             v.i2c_max[0], v.lf_max[0], v.mv_max[0], v.i2c_max[1], v.lf_max[1], v.mv_max[1],
             v.resto_max, v.dt_max, v.sobre_T, v.sobre_08T, v.n, (double)hz, v.pasada_larga,
             E->eq ? "si" : "no");

    /* ---- (robot) linea M: lo que hacen los motores en la ventana (R4). pos =
     * giro del eje respecto a donde estaba al pulsar g (grados de eje, con el
     * sentido calibrado): media [min max] del segundo. |Uq| = la tension que
     * el lazo ha tenido que poner (media y maxima del segundo). P y periodo
     * en vigor van en la misma linea: un registro tiene que decir con que
     * configuracion se tomo. ---- */
    if (v.n > 0) {
        const float k = RAD_A_GRADOS;
        ESP_LOGI(TAG, "M n %" PRIu32 " | lazo %d ms P %.2f Uq max %.1f V | M1 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V"
                      " | M2 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V | patas L %d R %d us",
                 n, PERIODO_MS[E->periodo], (double)P_VEL_ESCALON[E->p_idx], (double)UQ_ESCALON[E->escalon],
                 (double)(v.pos_sum[0] / v.n * k), (double)(v.pos_min[0] * k), (double)(v.pos_max[0] * k),
                 (double)(v.uq_sum[0] / v.n), (double)v.uq_max[0],
                 (double)(v.pos_sum[1] / v.n * k), (double)(v.pos_min[1] * k), (double)(v.pos_max[1] * k),
                 (double)(v.uq_sum[1] / v.n), (double)v.uq_max[1],
                 E->SERVO_EST[0].activo ? E->SERVO_EST[0].actual_us : 0, E->SERVO_EST[1].activo ? E->SERVO_EST[1].actual_us : 0);
    }

    /* ---- linea B: sensores, servos, bateria y contadores ---- */
    /* (fase 12) el campo bat imprime la tension; en la fase 11 iba vacio si la
     * lectura era buena y habia que reconstruirla desde el pin */
    char bat_txt[16];
    if (isnan(bat)) snprintf(bat_txt, sizeof(bat_txt), "%s", l->error ? "ERROR" : "SATURADA");
    else            snprintf(bat_txt, sizeof(bat_txt), "%.2f V", (double)bat);

    /* (robot) linea I: la IMU en los ejes del robot (R2), con el pitch
     * minimo y maximo de la ventana (muestreado cada 10 ms por imu_tick()). */
    imu_robot_t ir;
    static uint32_t gyro_prev = 0;
    const float hz_gyro = (ventana_us > 0) ? (float)(im.gyro_total - gyro_prev) * 1e6f / (float)ventana_us : 0.0f;
    gyro_prev = im.gyro_total;
    if (imu_robot(&ir)) {
        ESP_LOGI(TAG, "I n %" PRIu32 " | pitch %+.2f [%+.2f %+.2f] roll %+.2f yaw %+.1f gr | gx %+.3f gy %+.3f gz %+.3f rad/s"
                      " | giro %.1f Hz | montaje IMU %d gr | yaw_g %+.2f gr | rv acc %.1f gr cal %d",
                 n, (double)ir.pitch, (double)g_pitch_min, (double)g_pitch_max, (double)ir.roll, (double)ir.yaw,
                 (double)ir.gx, (double)ir.gy, (double)ir.gz, (double)hz_gyro, (int)IMU_GIRO_MONTAJE_GRADOS,
                 (double)ir.yaw_g, (double)ir.rv_acc, ir.rv_cal);   /* (fase 18) deriva del yaw: R1 de la cabecera */
    } else {
        ESP_LOGI(TAG, "I n %" PRIu32 " | IMU SIN DATOS | montaje IMU %d gr", n, (int)IMU_GIRO_MONTAJE_GRADOS);
    }
    g_pitch_min = 999.0f;
    g_pitch_max = -999.0f;
    ESP_LOGI(TAG, "B n %" PRIu32 " | ENC1 %+9.2f gr err %" PRIu32 " | ENC2 %+9.2f gr err %" PRIu32
                  " | IMU %.1f Hz (pedidos %d) huecos %" PRIu32 " desc %" PRIu32 " BAD_SN %" PRIu32 "(%" PRIu32
                  ") lat max %" PRIu32 " us (1 s) arr %" PRIu32 " us bno lat %" PRId32 "..%" PRId32 " us inval %" PRIu32
                  " | servos S1 %d us S2 %d us %s err LEDC %" PRIu32 "/%" PRIu32
                  " f %" PRIu32 " Hz | bat %s | bat min/max %.2f/%.2f V pin %d mV sat %" PRIu32
                  " err %" PRIu32 " | vig 0x36 %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | cortes %" PRIu32 " | marcas %" PRIu32 " teclas %" PRIu32 " desc %" PRIu32
                  " | heap %" PRIu32 " | nvs %s arr %" PRIu32 " apag %s | reset %d (%s)",
             n, (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores,
             (double)hz_imu, IMU_HZ_ESC[E->imu_hz_aplicada], im.huecos, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_us, im.lat_max_arr_us,
             im.bno_lat_n ? im.bno_lat_min_us : (int32_t)0, im.bno_lat_n ? im.bno_lat_max_us : (int32_t)0,
             im.muestra_invalida,
             E->SERVO_EST[0].actual_us, E->SERVO_EST[1].actual_us,
             (E->SERVO_EST[0].modo == SERVO_LENTO || E->SERVO_EST[1].modo == SERVO_LENTO) ? "lento" :
             ((E->SERVO_EST[0].modo == SERVO_RAPIDO || E->SERVO_EST[1].modo == SERVO_RAPIDO) ? "rapido" : "parado"),
             E->SERVO_EST[0].err_ledc, E->SERVO_EST[1].err_ledc, E->ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             bat_txt,
             (double)g_bat_min, (double)g_bat_max, l->mv_pin, g_bat_sat, g_bat_err,
             E->vig_0x36[0], E->vig_0x36[1], E->vig_tandas,
             E->cortes, g_marcas, g_teclas, g_descartados, esp_get_minimum_free_heap_size(),
             E->prod_ok ? "OK" : "NO", E->arranques,
             E->apagado_en_marcha == 1 ? "LAZO" : (E->apagado_en_marcha == 0 ? "parado" : "?"),
             (int)motivo, nombre_reset(motivo));
}

void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR | c CALIBRAR initFOC los dos (RUEDAS EN EL AIRE) | k grabar en la NVS lo medido con c | "
                  "n grabar NVS fase 10 / N borrar NVS (motores parados) | g ARRANQUE DE PRODUCCION (con "
                  "la NVS) + LAZO | t periodo (arranca en 3 ms; 3/5/1/2 ms) | a objetivo 0/+20 grados | "
                  "+/- Uq max (2,0/2,8/4,2 V) | b ENSAYO 10 MIN | 1 / 2 BLOQUEO de FOC1 / FOC2 (3 s, 2,8 V) | "
                  "s patas enganchar (nominal L 1424 / R 1571 us) / soltar | v barrido lento de limite a limite | "
                  "u PRUEBA DE SIGNOS DE LA IMU | x PRUEBA DEL ENCODER (una vuelta de cada rueda) | l MEDIR TABLA DEL ENCODER / L grabarla | z vigilante I2C ON/OFF | "
                  "m MARCA | j resumen | P P panico de prueba (motores parados) | ESPACIO parar motores (las patas siguen "
                  "sujetas) | h ayuda");
    ESP_LOGI(TAG, "TECLAS EQUILIBRIO (fase 14): r SIGNOS DE LAS RUEDAS (en ARMADO: rodar el robot 10 cm adelante en 3 s) | "
                  "e THETA0 (1 s quieto en el punto en que no pesa) | q ENTRAR / SALIR del equilibrio | f/F Kp sube/baja | "
                  "d/D Kd sube/baja | y/Y Kv sube/baja | A theta0 automatico 0/0,2/0,4/0,8 | G sujecion de rumbo si/no | orden: i, s, g, e, q (los signos de las ruedas ya van fijos: r solo los comprueba) | en equilibrio solo valen ESPACIO, q, "
                  "f F d D y Y, m, j, u, z, h | ESPACIO baja los EN de los drivers desde el teclado");
    ESP_LOGI(TAG, "TECLAS FASE 19 (la altura) | < baja una postura, > sube una (BAJA / NOMINAL / ALTA; con las patas "
                  "enganchadas: en REPOSO/ARMADO o EN EQUILIBRIO) | * tiempo de la rampa 1/2/3/4 s de baja a alta (arranca en "
                  "2) | / tabla de theta0 y Kd APAGADA / SALTO / INTERPOLA (arranca en SALTO) y la imprime | e EN EQUILIBRIO: "
                  "mide el theta0 de la postura (1 s, no cambia nada) | = quieto de 30 s en la postura (en equilibrio) | 7 "
                  "pendulo colgado 12 s (motores sin par, robot boca abajo) | ESPACIO congela la rampa");
    ESP_LOGI(TAG, "TECLAS FASE 18 (rumbo mandado) | en equilibrio: 0 rumbo de entrada | 3 +15 gr (a SU izquierda) | "
                  "4 -15 gr (derecha) | 5 +45 gr (izquierda) | 6 -45 gr (derecha): un escalon es la diferencia entre dos "
                  "(30 gr = 4 y luego 3; 90 gr = 6 y luego 5) | C/V Kpsi sube/baja | . / , Kr sube/baja | G sujecion "
                  "si/no | fuera: I fuente del rumbo (IMU / GIROSCOPO / RUEDAS) | Z hasta GIRO y M: signo del giro EN EL AIRE");
    ESP_LOGI(TAG, "TECLAS FASE 15 (el rebote): H tasa de la IMU 100/200/400 Hz (FUERA del equilibrio; la linea B dice "
                  "la real) | T PULSO de par en equilibrio (+A V a las dos ruedas 150 ms, registro de 4 s, linea EQ T) | "
                  "U amplitud del pulso 0,5/1,0/1,5/2,0 V (arranca en 0,5) | Kd ya sube hasta 6,0 con d");
    ESP_LOGI(TAG, "TECLAS FASE 16 (quedarse quieto): X termino de posicion si/no (apaga / devuelve el theta0 automatico) | "
                  "K/J Kx sube/baja (0,01..0,4 gr/cm, arranca en 0,02) | B factor de Kxd 1/0/0,5 del critico | "
                  "S signo del termino (solo FUERA del equilibrio) | R xref = aqui | E escalon: xref = x + 5 cm "
                  "(con el termino encendido; linea EQ POS) | el pulso T tambien abre un seguimiento EQ POS de 10 s");
    ESP_LOGI(TAG, "TECLAS FASE 17 (friccion y estimador): Z rueda del ensayo de arranque FOC1 / FOC2 / LAS DOS | "
                  "M ensayo de arranque (en LAZO, fuera del equilibrio; lineas ARR) | O compensacion de friccion si/no | "
                  "8 / 9 U_f baja / sube 20 mV | W estimador de wrel: libreria (0,05 s) / dx/dt 10 pasadas");
}

/* Fallo DELIBERADO para el ensayo de la red de seguridad (fase 12, criterio
 * 4 sustituido). Escribe en la direccion 0, que en el ESP32-S3 no es memoria
 * escribible: la CPU salta con una excepcion y entra el manejador de panico de
 * ESP-IDF. La direccion se lee de una variable volatil para que el compilador
 * no pueda sustituir la escritura por otra cosa al ver un puntero nulo, y la
 * funcion es noinline para que salga CON SU NOMBRE en el backtrace. */
static volatile uintptr_t s_dir_panico = 0;

static void __attribute__((noinline)) panico_de_prueba(void)
{
    volatile uint32_t *const p = (volatile uint32_t *)s_dir_panico;
    *p = 0xDEADBEEFu;                         /* <- AQUI tiene que senalar el backtrace */
}

static void tecla_panico(void)
{
    static int64_t t_primera = 0;
    const int est = E->estado;
    if (est == EST_LAZO || est == EST_ARRANCANDO) {
        ESP_LOGW(TAG, "PANICO DE PRUEBA rechazado: solo con los motores DESHABILITADOS (ESPACIO primero). "
                      "En un panico el MCPWM seguiria sacando la ultima Uq hasta el reinicio");
        t_primera = 0;
        return;
    }
    const int64_t ahora = esp_timer_get_time();
    const int64_t dt = ahora - t_primera;
    if (t_primera == 0 || dt < (int64_t)PANICO_SEPARACION_MS * 1000 || dt > (int64_t)PANICO_VENTANA_MS * 1000) {
        t_primera = ahora;
        ESP_LOGW(TAG, "PANICO DE PRUEBA: pulsa P OTRA VEZ antes de %d s para provocarlo (la placa se reiniciara)",
                 PANICO_VENTANA_MS / 1000);
        return;
    }
    /* Servos sin pulso antes de caer (los motores ya estan deshabilitados) */
    for (int i = 0; i < 2; i++) { E->SERVO_EST[i].activo = false; E->SERVO_EST[i].modo = SERVO_PARADO; servo_aplicar(i); }
    ESP_LOGE(TAG, "PANICO DE PRUEBA EN 1 s: escritura deliberada en la direccion 0 desde panico_de_prueba(). "
                  "Tiene que salir 'Guru Meditation Error', los registros y un Backtrace que el monitor traduce a "
                  "funcion y linea; despues, reinicio y 'reset 4 (PANIC)' en cada linea. Arranque n. %" PRIu32,
             E->arranques);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));          /* que el texto salga entero por el USB */
    panico_de_prueba();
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
    case '1': enviar(ORD_BLOQUEO1); break;
    case '2': enviar(ORD_BLOQUEO2); break;
    case 'n': enviar(ORD_GRABAR_NVS); break;
    case 'N': enviar(ORD_BORRAR_NVS); break;
    case 'c': enviar(ORD_CALIBRAR); break;       /* (robot) */
    case 'k': enviar(ORD_GRABAR_CAL); break;     /* (robot) */
    case 'u': tecla_captura(); break;            /* (robot) */
    case 'x': enviar(ORD_LINEALIDAD); break;     /* (robot) */
    case 'l': enviar(ORD_MEDIR_TABLA); break;    /* (robot) */
    case 'L': enviar(ORD_GRABAR_TABLA); break;   /* (robot) */
    case 'P': tecla_panico(); break;
    case 'p': enviar(ORD_P_BAJA); break;
    case 'o': enviar(ORD_P_SUBE); break;
    /* (fase 14) modo equilibrio: por la cola de ordenes, como las demas */
    case 'r': enviar(ORD_EQ_SIGNOS); break;
    case 'e': enviar(ORD_EQ_TH0); break;
    case 'q': enviar(ORD_EQ_Q); break;
    case 'f': enviar(ORD_EQ_KP_SUBE); break;
    case 'F': enviar(ORD_EQ_KP_BAJA); break;
    case 'd': enviar(ORD_EQ_KD_SUBE); break;
    case 'D': enviar(ORD_EQ_KD_BAJA); break;
    case 'y': enviar(ORD_EQ_KV_SUBE); break;
    case 'Y': enviar(ORD_EQ_KV_BAJA); break;
    case 'A':
        /* (27/10/2026) theta0 automatico: 0 -> 0,2 -> 0,4 -> 0,8 -> 0. Solo
         * cambia un indice que el lazo lee (un int: escritura atomica). */
        E->eq_trim_idx = (E->eq_trim_idx + 1) % EQ_N_TRIM;
        ESP_LOGW(TAG, "EQ auto-th0 | %.1f gr/s por rad/s%s", (double)EQ_TRIM[E->eq_trim_idx],
                 EQ_TRIM[E->eq_trim_idx] > 0.0f ? "" : " (APAGADO)");
        break;
    case 'T': enviar(ORD_EQ_PULSO); break;       /* (fase 15) pulso de par (en equilibrio) */
    case 'U':
        /* (fase 15) amplitud del pulso T: 0,5 -> 1,0 -> 1,5 -> 2,0 -> 0,5 V.
         * Solo cambia un indice (escritura atomica); un pulso en marcha
         * conserva la suya. */
        E->pulso_idx = (E->pulso_idx + 1) % EQ_N_PULSO;
        ESP_LOGW(TAG, "EQ pulso | amplitud %+.1f V durante %d ms (T lo dispara, solo en equilibrio)",
                 (double)EQ_PULSO_V[E->pulso_idx], EQ_PULSO_MS);
        break;
    case 'H':
        /* (fase 15) tasa de la IMU: 100 -> 200 -> 400 -> 100 Hz. Fuera del
         * equilibrio: la reconfiguracion para los informes unos ms y la ley
         * cortaria por IMU vieja. La aplica la tarea de la IMU. */
        if (E->eq) {
            ESP_LOGW(TAG, "IMU tasa RECHAZADO: no se cambia en equilibrio; sal con q, pulsa H y vuelve a entrar");
        } else {
            const int sig = (E->imu_hz_aplicada + 1) % IMU_N_HZ;
            E->imu_hz_pedida = sig;
            ESP_LOGW(TAG, "IMU tasa | pedida %d Hz (ahora %d); la aplica la tarea de la IMU, espera la linea 'IMU tasa ... OK'",
                     IMU_HZ_ESC[sig], IMU_HZ_ESC[E->imu_hz_aplicada]);
        }
        break;
    case 'G':
        E->eq_giro_on = !E->eq_giro_on;
        ESP_LOGW(TAG, "EQ rumbo | sujecion de rumbo %s", E->eq_giro_on ? "ENCENDIDA" : "APAGADA");
        break;
    /* (fase 16) termino de posicion. El teclado solo cambia indices, el
     * estado pedido o un contador; lo que depende de la x lo aplica el lazo. */
    case 'X':
        E->pos_pedido = !E->pos_pedido;
        if (E->eq) {
            ESP_LOGW(TAG, "EQ pos | pedido %s (lo aplica el lazo: espera la linea 'EQ pos | termino de posicion ...')",
                     E->pos_pedido ? "ENCENDER el termino de posicion" : "APAGAR el termino de posicion");
        } else {
            ESP_LOGW(TAG, "EQ pos | %s al entrar con q (xref = donde entra, th0 base = el th0 de ese momento)",
                     E->pos_pedido ? "termino de posicion ENCENDIDO" : "termino de posicion APAGADO (th0 automatico)");
        }
        break;
    case 'K':
    case 'J': {
        const int k = E->pos_kx_idx + (c == 'K' ? 1 : -1);
        if (k >= 0 && k < EQ_N_KX) E->pos_kx_idx = k;
        /* (fase 16) si el termino esta apagado, Kx no hace nada: decirlo, que
         * una sesion entera se ha perdido cambiando Kx con el th0 automatico */
        if (!E->pos_pedido) {
            ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO (la linea viva dice "
                          "'th0 auto'): Kx no hace nada hasta que pulses X");
        }
        ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                      "sobre Kv) | signo %+d%s",
                 (double)EQ_KX[E->pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos_kxd_idx],
                 (double)pos_kxd_como_kv(), (int)E->pos_signo,
                 (k < 0 || k >= EQ_N_KX) ? (c == 'K' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case 'B':
        E->pos_kxd_idx = (E->pos_kxd_idx + 1) % EQ_N_KXD;
        if (!E->pos_pedido) {
            ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO: Kxd no hace nada hasta que pulses X");
        }
        ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                      "sobre Kv) | signo %+d",
                 (double)EQ_KX[E->pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos_kxd_idx],
                 (double)pos_kxd_como_kv(), (int)E->pos_signo);
        break;
    case 'S':
        if (E->eq) {
            ESP_LOGW(TAG, "EQ S RECHAZADO: el signo del termino de posicion solo se cambia fuera del equilibrio "
                          "(sal con q o ESPACIO)");
        } else {
            E->pos_signo = -E->pos_signo;
            ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                          "sobre Kv) | signo %+d (CAMBIADO)",
                     (double)EQ_KX[E->pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[E->pos_kxd_idx],
                     (double)pos_kxd_como_kv(), (int)E->pos_signo);
        }
        break;
    case 'R':
        if (!E->eq) ESP_LOGW(TAG, "EQ R RECHAZADO: x_ref solo se fija en equilibrio (al entrar ya se fija sola)");
        else if (E->SEG.estado != 0) ESP_LOGW(TAG, "EQ R RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
        else E->pos_ref_pide = E->pos_ref_pide + 1;
        break;
    case 'E':
        if (!E->eq)                ESP_LOGW(TAG, "EQ E RECHAZADO: el escalon solo va en equilibrio (q primero)");
        else if (!E->pos_on)       ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_OFF));
        else if (E->SEG.estado != 0) ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
        else E->pos_esc_pide = E->pos_esc_pide + 1;
        break;
    /* (fase 17) friccion y estimador. Z y M: ensayo de arranque (M va por la
     * cola de ordenes: lo arranca el lazo). O, 8, 9 y W solo cambian un valor
     * que el lazo lee (int / float: escritura atomica) y valen dentro y fuera
     * del equilibrio; cada linea EQ dice la configuracion en vigor. */
    case 'Z':
        if (E->ARR.activo) {
            ESP_LOGW(TAG, "ARR rueda RECHAZADO: hay un ensayo de arranque en marcha (espera a ARR FIN o ESPACIO)");
        } else {
            E->arr_obj = (E->arr_obj + 1) % ARR_N_OBJ;
            ESP_LOGW(TAG, "ARR rueda | %s (%s) | M lanza la serie", ARR_NOMBRE[E->arr_obj],
                     E->arr_obj == ARR_OBJ_LAS_DOS ? "EN EL SUELO: robot de pie, la mano encima, nada delante"
                     : E->arr_obj == ARR_OBJ_GIRO  ? "EN EL AIRE: robot sobre los libros, las dos ruedas libres; rampa 1 = "
                                                    "u_giro + (FOC1 adelante, FOC2 atras): mira que rueda va ADELANTE"
                                                  : "EN EL AIRE: robot sobre los libros, rueda libre");
        }
        break;
    case 'M': enviar(ORD_ARR); break;
    case 'O':
        E->f17_comp_on = !E->f17_comp_on;
        ESP_LOGW(TAG, "F17 comp | compensacion de friccion %s | U_f %.3f V%s | zona muerta %.3f / %.3f rad/s",
                 E->f17_comp_on ? "ENCENDIDA" : "APAGADA", (double)E->f17_uf_v,
                 E->f17_uf_auto ? " (de la serie ARR en el suelo)" : " (a mano)",
                 (double)F17_ZM_ENTRA_RAD_S, (double)F17_ZM_SALE_RAD_S);
        break;
    case '8':
    case '9': {
        float uf = E->f17_uf_v + (c == '9' ? F17_UF_PASO_V : -F17_UF_PASO_V);
        if (uf < 0.0f) uf = 0.0f;
        if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
        uf = roundf(uf / F17_UF_PASO_V) * F17_UF_PASO_V;   /* sin arrastrar el error de las sumas */
        E->f17_uf_v = uf;
        E->f17_uf_auto = 0;
        ESP_LOGW(TAG, "F17 comp | U_f %.3f V (a mano) | compensacion %s", (double)uf,
                 E->f17_comp_on ? "ENCENDIDA" : "APAGADA (O la enciende)");
        break;
    }
    case 'W':
        E->f17_vel10 = !E->f17_vel10;
        ESP_LOGW(TAG, "F17 vel | estimador de wrel del termino Kv: %s",
                 E->f17_vel10 ? "dx/dt sobre 10 pasadas (~36 ms)" : "libreria (filtro 0,05 s)");
        break;
    case ' ':
        /* (fase 14) PARADA QUE NO DEPENDE DEL LAZO (26 par. 5): los EN de los
         * dos drivers a 0 AQUI, desde la tarea de teclado, antes de mandar la
         * orden. Sin EN el driver deja las tres fases al aire (sin par) aunque
         * el lazo siga calculando o se haya quedado colgado. Despues ORD_PARAR
         * hace lo de siempre (parar_todo) y cierra el equilibrio. En REPOSO
         * los EN no son salidas todavia y no se tocan (REPOSO de la cabecera). */
        if (E->estado != EST_REPOSO) {
            gpio_set_level((gpio_num_t)FOC[0].en, 0);
            gpio_set_level((gpio_num_t)FOC[1].en, 0);
        }
        enviar(ORD_PARAR);
        break;
    /* (fase 18, cabecera R3) RUMBO MANDADO. El teclado solo comprueba y deja
     * el desfase pedido y un contador; el lazo lo aplica en su pasada. */
    case '0':
    case '3':
    case '4':
    case '5':
    case '6': {
        const int off = (c == '3') ? 15 : (c == '4') ? -15 : (c == '5') ? 45 : (c == '6') ? -45 : 0;
        E->giro_tecla = c;
        if (!E->eq) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: el rumbo solo se manda en equilibrio (q primero); al entrar, la referencia "
                          "es el rumbo de entrada", c);
        } else if (!E->eq_giro_on) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_OFF));
        } else if (E->GIR.estado == 1) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_SEG));
        } else {
            E->giro_off_pedido = off;
            E->giro_off_pide = E->giro_off_pide + 1;
            ESP_LOGW(TAG, "EQ giro pedido | desfase %+d gr respecto al rumbo de entrada (%s); lo aplica el lazo: espera "
                          "la linea 'EQ giro ref'", off,
                     off > 0 ? "a SU izquierda" : (off < 0 ? "a SU derecha" : "volver al de entrada"));
        }
        break;
    }
    case 'C':
    case 'V': {
        const int k = E->giro_kpsi_idx + (c == 'C' ? 1 : -1);
        const bool fuera = (k < 0 || k >= EQ_N_KPSI);
        if (!fuera) E->giro_kpsi_idx = k;
        ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                      "tope %.1f V%s", (double)EQ_GIRO_KPSI[E->giro_kpsi_idx],
                 (double)(EQ_GIRO_KPSI[E->giro_kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[E->giro_kr_idx],
                 GIRO_FUENTE_TXT[E->giro_fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
                 fuera ? (c == 'C' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case '.':
    case ',': {
        const int k = E->giro_kr_idx + (c == '.' ? 1 : -1);
        const bool fuera = (k < 0 || k >= EQ_N_KR);
        if (!fuera) E->giro_kr_idx = k;
        ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                      "tope %.1f V%s", (double)EQ_GIRO_KPSI[E->giro_kpsi_idx],
                 (double)(EQ_GIRO_KPSI[E->giro_kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[E->giro_kr_idx],
                 GIRO_FUENTE_TXT[E->giro_fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
                 fuera ? (c == '.' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case 'I':
        if (E->eq) {
            ESP_LOGW(TAG, "EQ I RECHAZADO: la fuente del rumbo solo se cambia fuera del equilibrio (sal con q o ESPACIO)");
        } else {
            E->giro_fuente = (E->giro_fuente + 1) % GIRO_N_FUENTES;
            ESP_LOGW(TAG, "EQ giro fuente | %s (%s) | se aplica al entrar con q", GIRO_FUENTE_TXT[E->giro_fuente],
                     E->giro_fuente == GIRO_FUENTE_RV ? "yaw del vector de rotacion, con magnetometro"
                     : E->giro_fuente == GIRO_FUENTE_GIRO ? "gz integrado, solo giroscopo"
                                                          : "a_d de las ruedas x 0,323 (inferencia)");
        }
        break;
    /* (fase 19, cabecera A2-A5) LA ALTURA. < > = van por la cola de ordenes
     * (los aplica el lazo, dueno de la rampa); * / solo cambian un indice
     * (int: escritura atomica), y no con las patas moviendose; 7 es de esta
     * tarea, como u. */
    case '<': enviar(ORD_ALT_BAJA); break;
    case '>': enviar(ORD_ALT_SUBE); break;
    case '=': enviar(ORD_ALT_QUIETO); break;
    case '7': tecla_pendulo(); break;
    case '*':
        if (E->alt_rampa_activa) {
            ESP_LOGW(TAG, "ALT * RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
        } else {
            E->alt_rampa_idx = (E->alt_rampa_idx + 1) % ALT_N_RAMPA;
            ESP_LOGW(TAG, "ALT rampa | %.0f s para todo el recorrido baja <-> alta (%.1f s de una postura a la de al lado)",
                     (double)ALT_RAMPA_S[E->alt_rampa_idx], (double)(0.5f * ALT_RAMPA_S[E->alt_rampa_idx]));
        }
        break;
    case '/':
        if (E->alt_rampa_activa) {
            ESP_LOGW(TAG, "ALT / RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
        } else {
            E->alt_tabla_modo = (E->alt_tabla_modo + 1) % 3;
            ESP_LOGW(TAG, "ALT tabla | modo %s | th0: BAJA %+.2f (%d tomas) NOMINAL %+.2f (%d) ALTA %+.2f (%d) gr | "
                          "T: BAJA %.3f NOMINAL %.3f ALTA %.3f s | Kd: BAJA %s%.2f NOMINAL %s%.2f ALTA %s%.2f",
                     ALT_TABLA_TXT[E->alt_tabla_modo], (double)E->alt_th0[0], E->alt_th0_n[0], (double)E->alt_th0[1],
                     E->alt_th0_n[1], (double)E->alt_th0[2], E->alt_th0_n[2], (double)g_alt_T[0], (double)g_alt_T[1],
                     (double)g_alt_T[2], E->alt_kd_ok[0] ? "" : "(sin) ", (double)E->alt_kd[0],
                     E->alt_kd_ok[1] ? "" : "(sin) ", (double)E->alt_kd[1], E->alt_kd_ok[2] ? "" : "(sin) ", (double)E->alt_kd[2]);
        }
        break;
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
    if (!E->teclado_ok) return;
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
    /* (3) AUTORREPETICION (fase 12): el mismo byte otra vez antes de 60 ms es
     * una tecla mantenida, no otra pulsacion. Se mide desde el ultimo byte
     * igual (aceptado o tirado), asi que una rafaga entera se queda en uno. */
    static uint8_t ultimo = 0;
    static int64_t t_ultimo = 0;
    const int64_t ahora = esp_timer_get_time();
    for (int j = 0; j < r; j++) {
        if (buf[j] == ultimo && (ahora - t_ultimo) < (int64_t)AUTOREPETICION_MS * 1000) {
            g_descartados++;
            g_autorrepeticion++;
            t_ultimo = ahora;
            continue;
        }
        ultimo = buf[j];
        t_ultimo = ahora;
        if (!mando_filtrar_tecla((char)buf[j], ahora)) continue;   /* (fase 20) modo mando / teclas # $ ! Q */
        tecla((char)buf[j]);
    }
}

void tarea_informe(void *arg)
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
        imu_tick();                    /* (robot) pitch min/max y prueba de signos */
        mando_tick(esp_timer_get_time());   /* (fase 20) mando y arranque autonomo */

        const int64_t ahora = esp_timer_get_time();

        /* (fase 14) El perro guardian no imprime: la linea sale aqui */
        static uint32_t perro_visto = 0;
        if (E->perro_disparos != perro_visto) {
            perro_visto = E->perro_disparos;
            ESP_LOGE(TAG, "CORTE perro guardian: el lazo lleva %d ms sin pasada. EN de FOC1 y FOC2 a 0 desde la tarea "
                          "del perro; equilibrio fuera. Trae el log", EQ_PERRO_MS);
        }
        /* (fase 14) Linea EQ cada 100 ms mientras la ley manda */
        static int64_t t_eq = 0;
        if (E->eq && (ahora - t_eq) >= (int64_t)EQ_LINEA_MS * 1000) {
            eq_linea();
            t_eq = ahora;
        }

        /* Motor bloqueado: una linea cada 250 ms mientras dura */
        static int64_t t_blq = 0;
        if (E->bloqueo && (ahora - t_blq) >= (int64_t)BLOQUEO_INFORME_MS * 1000) {
            imprimir_bloqueo(false);
            t_blq = ahora;
        }

        /* Fin del ensayo de 10 min: lo decide esta tarea y lo ejecuta el lazo */
        if (E->ensayo && ahora >= E->ensayo_fin_us) {
            const orden_t fin = ORD_PARAR;
            if (xQueueSend(E->q_orden, &fin, 0) == pdTRUE) {
                vTaskDelay(pdMS_TO_TICKS(100));      /* que el lazo lo ejecute antes del resumen */
                resumen("FIN DEL ENSAYO DE 10 MINUTOS", (uint32_t)ENSAYO_S);
                /* (fase 12) sin barrido del bus al acabar: ver la cabecera, punto 5 */
            }
        }

        if (ahora - t_inf >= (int64_t)PERIODO_INFORME_MS * 1000) {
            /* Divisor: una lectura por segundo (32 muestras, como la fase 4) */
            bat = bat_volts(&l);
            g_bat_ultima = bat;                       /* para la corriente calculada del bloqueo */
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
            md_linea_c(n, motivo);                    /* (fase 20) */
            t_inf = ahora;
            n++;
        }
    }
}

bool teclado_init(void)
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

/* (fase 21) el modulo recibe el estado compartido una vez, al principio de app_main */
void vega_ui_iniciar(vega_estado_t *e)
{
    E = e;
}

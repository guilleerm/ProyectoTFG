/* VEGA: arranque del programa (app_main) y creacion de las tareas. */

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
#include "esp_attr.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "esp_simplefoc.h"

extern "C" {
#include "bno08x_hal_spi.h"
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "mando_bp32.h"
#include "shtp.h"
}

static_assert(configTICK_RATE_HZ >= 1000,
              "CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig.defaults)");

static const char *TAG = "robot";
#include "vega_config.h"
#include "vega_tipos.h"
#include "vega_estado.h"
#include "vega_ui.h"
#include "vega_mando.h"
#include "vega_lazo.h"
#include "vega_calibracion.h"
#include "vega_ensayos.h"
#include "vega_hw.h"
static vega_estado_t s_estado;
static vega_estado_t *const E = &s_estado;
static AS5600Seguro &enc1 = *vega_hw_encoder(0);
static AS5600Seguro &enc2 = *vega_hw_encoder(1);
static RTC_NOINIT_ATTR uint32_t s_rtc_magia;
static RTC_NOINIT_ATTR uint32_t s_rtc_anomalos;

/* Arranque: NVS, servos, ADC, encoders, IMU, mando y tareas */
extern "C" void app_main(void)
{
    vega_hw_iniciar(&s_estado);
    vega_lazo_iniciar(&s_estado);
    vega_calibracion_iniciar(&s_estado);
    vega_ensayos_iniciar(&s_estado);
    vega_mando_iniciar(&s_estado);
    vega_ui_iniciar(&s_estado);

    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();
    {
        if (s_rtc_magia != RTC_MAGIA_MANDO) { s_rtc_magia = RTC_MAGIA_MANDO; s_rtc_anomalos = 0; }
        const bool anomalo = (motivo == ESP_RST_PANIC || motivo == ESP_RST_INT_WDT || motivo == ESP_RST_TASK_WDT ||
                              motivo == ESP_RST_WDT || motivo == ESP_RST_BROWNOUT);
        s_rtc_anomalos = anomalo ? s_rtc_anomalos + 1u : 0u;
        E->mando.anomalos = s_rtc_anomalos;
    }

    ESP_LOGI(TAG, "=== (FASE 20: mando Bluetooth y arranque autonomo) ROBOT MONTADO (FASE 14): primer lazo de EQUILIBRIO (Uq directo, teclas r e q) sobre la fase 13 ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s (si es 9 BROWNOUT, el riel bajo del umbral de 2,80 V +- 0,05 V)",
             (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "tick FreeRTOS %d Hz | lazo en el nucleo 0, informe+servos+IMU+vigilante en el 1", (int)configTICK_RATE_HZ);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: IN1/IN2/IN3 = GPIO %d/%d/%d, EN = GPIO%d, MCPWM grupo %d, encoder ENC%d "
                      "(I2C %s, SCL %d, SDA %d)",
                 FOC[i].nombre, FOC[i].in1, FOC[i].in2, FOC[i].in3, FOC[i].en, FOC[i].grupo_mcpwm, i + 1,
                 i == 0 ? "I2C_NUM_0" : "I2C_NUM_1", (int)ENC_PINES[i].scl, (int)ENC_PINES[i].sda);
    }
    nvs_arranque();
    ESP_LOGW(TAG, "NVS: arranque n. %" PRIu32 " | datos de produccion: %s%s | ultimo apagado: %s",
             E->prod.arranques, E->prod.ok ? "" : "NO VALIDOS -> ", E->prod.motivo,
             E->prod.apagado_en_marcha == 1 ? "CON EL LAZO CERRADO (corte de alimentacion en marcha)" :
             (E->prod.apagado_en_marcha == 0 ? "con los motores parados" : "desconocido (primera vez)"));
    if (E->prod.ok) {
        ESP_LOGW(TAG, "NVS: RECUPERADO al arrancar -> FOC1 cero %.4f rad %s | FOC2 cero %.4f rad %s "
                      "(es lo que usara g; NO calibra, NO mueve el motor)",
                 (double)E->prod.nvs.cero[0], nombre_sentido(E->prod.nvs.sentido[0]),
                 (double)E->prod.nvs.cero[1], nombre_sentido(E->prod.nvs.sentido[1]));
    }
    ESP_LOGI(TAG, "motor: %d pares de polos | Uq max %.1f/%.1f/%.1f V (arranca en %.1f, pico %d s) | "
                  "V_alim declarada %.1f V | limite del driver %.1f V | ganancias: P vel %.2f I %.1f Tf %.2f, "
                  "P_angle %.1f D %.2f, vel limite %.0f rad/s",
             PARES_POLOS, (double)UQ_ESCALON[0], (double)UQ_ESCALON[1], (double)UQ_ESCALON[2],
             (double)UQ_ESCALON[ESCALON_ARRANQUE], T_PICO_MS / 1000, (double)V_ALIM_DECLARADA,
             (double)V_LIMITE_DRIVER, (double)P_VEL_ESCALON[P_VEL_INICIAL], (double)I_VEL, (double)TF_VEL_S,
             (double)P_ANG, (double)D_ANG, (double)VEL_LIMITE_RAD_S);
    ESP_LOGI(TAG, "corte: error > %.0f grados (%.0f durante el bloqueo; no en equilibrio), |w| > %.0f rad/s %d pasadas, "
                  "%d fallos I2C seguidos, pasada > %d ms",
             (double)(CORTE_ERR_RAD * RAD_A_GRADOS), (double)(CORTE_ERR_BLOQUEO_RAD * RAD_A_GRADOS),
             (double)CORTE_VEL_RAD_S, CORTE_VEL_MS, CORTE_I2C_SEGUIDAS, CORTE_PASADA_US / 1000);
    ESP_LOGI(TAG, "EQUILIBRIO (fase 14, 26_DISEÑO_EQUILIBRIO.md): u = Kp e + Kd gy + Kv ws, techo %.1f V (rampa %d ms) | "
                  "arranque Kp %.1f Kd %.2f Kv %.2f | cortes: caida %.0f gr %d ms o roll %.0f gr, IMU > %d ms, saturacion "
                  "%d ms, recorrido %.0f gr, giro %.0f gr, perro %d ms",
             (double)EQ_TECHO_V, EQ_RAMPA_MS, (double)EQ_KP[EQ_KP_INICIAL], (double)EQ_KD[EQ_KD_INICIAL],
             (double)EQ_KV[EQ_KV_INICIAL], (double)EQ_CAIDA_GR, EQ_CAIDA_MS, (double)EQ_ROLL_GR, EQ_IMU_EDAD_MAX_MS,
             EQ_SAT_MS, (double)EQ_RECORRIDO_GR, (double)EQ_DIFERENCIA_GR, EQ_PERRO_MS);
    ESP_LOGI(TAG, "QUEDARSE QUIETO (fase 16): x = r 1/2 (s1 av1 + s2 av2), r %.3f m (posicion MUERTA, 0 al entrar) | "
                  "termino de posicion %s al arrancar (X), Kx %.2f gr/cm, Kxd %.1f x critico, signo %+d, tope th0 %.0f gr, "
                  "escalon E %+.1f cm",
             (double)EQ_RUEDA_R_M, E->pos.pedido ? "ENCENDIDO" : "APAGADO", (double)EQ_KX[EQ_KX_INICIAL],
             (double)EQ_KXD_FACTOR[EQ_POS_KXD_INICIAL], EQ_POS_SIGNO_INICIAL, (double)EQ_POS_TH0_MAX_GR,
             (double)EQ_POS_ESCALON_CM);
    ESP_LOGI(TAG, "FRICCION Y ESTIMADOR (fase 17): ensayo de arranque Z / M a %.0f mV cada %d ms hasta %.2f V | "
                  "compensacion O APAGADA, U_f %.2f V, zona muerta %.3f / %.3f rad/s | estimador W libreria | "
                  "x con r x d(pitch)",
             (double)(ARR_PASO_V * 1000.0f), ARR_PASO_MS, (double)ARR_UQ_MAX_V, (double)E->fric.uf_v,
             (double)F17_ZM_ENTRA_RAD_S, (double)F17_ZM_SALE_RAD_S);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "pata %s: %s GPIO%d canal %d | limites %d..%d us (theta calc %+.1f..%+.1f) | nominal %d us "
                      "(theta calc %+.1f) | subir us %s | ancla 1500 us = -55 grados, %.2f us/grado",
                 SERVO_PATA[i], SERVO[i].nombre, SERVO[i].gpio, (int)SERVO[i].canal, SERVO_MIN_US[i], SERVO_MAX_US[i],
                 (double)servo_theta_de_us(i, SERVO_MIN_US[i]), (double)servo_theta_de_us(i, SERVO_MAX_US[i]),
                 SERVO_NOMINAL_US[i], (double)servo_theta_de_us(i, SERVO_NOMINAL_US[i]),
                 SERVO_SIGNO[i] < 0 ? "EXTIENDE" : "RECOGE", (double)SERVO_US_POR_GRADO[i]);
    }
    ESP_LOGI(TAG, "servos: LEDC_TIMER_2 a %d Hz, SIN PULSOS hasta pulsar s | montaje IMU %d gr alrededor de Z "
                  "(-90: delante = -Y del sensor, izquierda = +X; medido en el banco el 26/10/2026)",
             SERVO_FREQ_HZ, (int)IMU_GIRO_MONTAJE_GRADOS);
    ESP_LOGI(TAG, "divisor de bateria: GPIO1 / ADC1_CH0, atenuacion 12 dB, ratio %.4f, techo de lectura %.2f V",
             (double)BAT_RATIO, (double)((ADC_TECHO_MV / 1000.0f) * BAT_RATIO));
    ESP_LOGI(TAG, "IMU: SPI%d a %d kHz, SCK %d MISO %d MOSI %d CS %d INT %d RST %d | vector de rotacion a %d Hz | "
                  "en el arnes, ROJO (RST) y NEGRO (INT) son SENALES",
             (int)IMU_SPI_HOST, IMU_SPI_CLOCK_HZ / 1000, (int)IMU_SCK_GPIO, (int)IMU_MISO_GPIO,
             (int)IMU_MOSI_GPIO, (int)IMU_CS_GPIO, (int)IMU_INT_GPIO, (int)IMU_RST_GPIO, IMU_HZ_ESC[IMU_HZ_INICIAL]);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano");

    E->sync.q_orden = xQueueCreate(8, sizeof(orden_t));
    E->sync.q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (E->sync.q_orden == NULL || E->sync.q_aviso == NULL) {
        ESP_LOGE(TAG, "no se han podido crear las colas: el programa se queda en REPOSO");
        return;
    }

    enc1.init();
    enc2.init();
    preparar_vigilante();

    if (!adc_init()) ESP_LOGE(TAG, "ADC sin configurar: la columna de bateria de las lineas saldra vacia");

    E->servo.ledc_ok = servo_ledc_init();
    ESP_LOGI(TAG, "LEDC de los servos: %s | f %" PRIu32 " Hz (pedidos %d), %d bits, %.3f us por cuenta",
             E->servo.ledc_ok ? "OK" : "NO", E->servo.ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u, SERVO_FREQ_HZ,
             14, (double)(SERVO_PERIODO_US / SERVO_CUENTAS));

    E->hw.teclado_ok = teclado_init();
    {
        gpio_config_t bc = {};
        bc.pin_bit_mask = 1ULL << BOOT_GPIO;
        bc.mode = GPIO_MODE_INPUT;
        bc.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&bc);
    }
    md_nvs_leer_mac();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", E->hw.teclado_ok ? "OK" : "NO");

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
            sh2_SensorConfig_t gy = {};
            gy.reportInterval_us = IMU_GYRO_PERIOD_US;
            if (sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &gy) != SH2_OK) {
                ESP_LOGE(TAG, "IMU: no se ha podido activar el giroscopo calibrado (las velocidades saldran a 0)");
            }
            int64_t t0 = esp_timer_get_time();
            while (!E->imu.est.primer_informe && (esp_timer_get_time() - t0) < IMU_ESPERA_PRIMER_US) {
                sh2_service();
                vTaskDelay(1);
            }
            if (!E->imu.est.primer_informe) {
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
                E->imu.lista = true;
            }
        }
    }

    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si un motor acelera solo, algo huele, "
                  "quema al tacto o suena raro: QUITA LA BATERIA");

    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", TAREA_LAZO_STACK, NULL, TAREA_LAZO_PRIO, NULL, TAREA_LAZO_NUCLEO) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_informe, "informe", TAREA_INFORME_STACK, NULL, TAREA_INFORME_PRIO, NULL, TAREA_INFORME_NUCLEO) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_imu, "imu", TAREA_IMU_STACK, NULL, TAREA_IMU_PRIO, NULL, TAREA_IMU_NUCLEO) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_perro, "perro", TAREA_PERRO_STACK, NULL, TAREA_PERRO_PRIO, NULL, TAREA_PERRO_NUCLEO) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_vigilante, "vigilante", TAREA_VIGILANTE_STACK, NULL, TAREA_VIGILANTE_PRIO, NULL, TAREA_VIGILANTE_NUCLEO) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
        return;
    }
    if (E->mando.anomalos >= 3) {
        ESP_LOGE(TAG, "MANDO DESACTIVADO: %" PRIu32 " reinicios anomalos seguidos (apaga y enciende para borrar la cuenta)", E->mando.anomalos);
    } else {
        mando_bp32_arrancar();
        E->mando.ble_on = true;
    }
    ESP_LOGW(TAG, "FASE 19 ALTURA | posturas (DECIDIDO 29/10/2026, opcion b): BAJA L %d R %d us (theta calc %+.1f / %+.1f) | "
                  "NOMINAL L %d R %d us (%+.1f / %+.1f)%s | ALTA L %d R %d us (%+.1f / %+.1f) | rampa %.0f s de baja a alta | "
                  "tabla %s | Kd NOMINAL %.2f (BAJA y ALTA: con la tecla 7)",
             ALT_US[0][0], ALT_US[0][1], (double)servo_theta_de_us(0, ALT_US[0][0]), (double)servo_theta_de_us(1, ALT_US[0][1]),
             ALT_US[1][0], ALT_US[1][1], (double)servo_theta_de_us(0, ALT_US[1][0]), (double)servo_theta_de_us(1, ALT_US[1][1]),
             (ALT_US[1][0] == SERVO_NOMINAL_US[0] && ALT_US[1][1] == SERVO_NOMINAL_US[1]) ? "" : " OJO: NO ES LA NOMINAL DE LA FASE 13",
             ALT_US[2][0], ALT_US[2][1], (double)servo_theta_de_us(0, ALT_US[2][0]), (double)servo_theta_de_us(1, ALT_US[2][1]),
             (double)ALT_RAMPA_S[ALT_RAMPA_INICIAL], ALT_TABLA_TXT[ALT_TABLA_INICIAL], (double)ALT_KD_REF);
    ESP_LOGW(TAG, "FASE 18 RUMBO MANDADO | arranque: compensacion %s U_f %.2f V, termino de posicion %s Kx %.2f gr/cm "
                  "(DECIDIDO 28/10/2026) | rumbo: fuente %s, Kpsi %.1f V/rad, Kr %.2f V/(rad/s), signo %+d (inferencia, se "
                  "comprueba), tope %.1f V dentro del presupuesto |u|+|u_giro| <= techo | CORTE_GIRO %.0f gr de ruedas, "
                  "CORTE_RUMBO +%.0f gr durante %d ms",
             E->fric.comp_on ? "ENCENDIDA" : "APAGADA", (double)E->fric.uf_v, E->pos.pedido ? "ENCENDIDO" : "APAGADO",
             (double)EQ_KX[EQ_KX_INICIAL], GIRO_FUENTE_TXT[E->giro.fuente], (double)EQ_GIRO_KPSI[EQ_KPSI_INICIAL],
             (double)EQ_GIRO_KR[EQ_KR_INICIAL], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V, (double)EQ_DIFERENCIA_GR,
             (double)EQ_GIRO_CORTE_GR, EQ_GIRO_CORTE_MS);
    ESP_LOGW(TAG, "FASE 20 MANDO | Xbox 1914 por BLE (Bluepad32 5.0.0-beta0), BLE %s, reinicios anomalos seguidos %" PRIu32
                  " | BOOT %s | ventana %d s (tecla o BOOT = MANUAL), luego i s g q solos | tope %.2f m/s, %.0f gr/s, "
                  "acel %.2f frena %.2f m/s2, zona muerta %.0f %% | LB+RB matar, A 1 s re-armar, X/Y/B altura | "
                  "teclas # emparejar, $ olvidar, ! tramos, Q Q manual | enlace = conexion BLE (supervision 500 ms pedida)",
             E->mando.ble_on ? "on" : "OFF", E->mando.anomalos, gpio_get_level(BOOT_GPIO) ? "suelto" : "PULSADO", AUTO_VENTANA_MS / 1000,
             (double)MANDO_V_MAX_M_S, (double)MANDO_W_MAX_GRS, (double)MANDO_ACEL_M_S2,
             (double)MANDO_FRENA_M_S2, (double)(MANDO_ZONA_MUERTA * 100.0f));
    ESP_LOGI(TAG, "app_main termina | IMU %s | dos lineas de informe por segundo (A: lazo y desglose, "
                  "B: sensores, servos y bateria); la leyenda de cada campo esta en la cabecera del programa",
             E->imu.lista ? "lista" : "NO lista");
    E->mando.t_app_fin = esp_timer_get_time();       /* empieza la ventana de 8 s */
}


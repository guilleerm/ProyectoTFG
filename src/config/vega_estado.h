#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "vega_config.h"
#include "vega_tipos.h"

/* EL ESTADO COMPARTIDO entre modulos */
typedef struct vega_estado {
    float         lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
    volatile bool lut_on[2] = { false, false };
    volatile bool lut_crudo = false;

    servo_est_t SERVO_EST[2];       /* lo ESCRIBE el lazo (ordenes) y lo lee/escribe el tick de control */
    bool        ledc_ok = false;

    volatile int  estado = EST_REPOSO;
    volatile int  escalon = ESCALON_ARRANQUE;
    volatile int  p_idx = P_VEL_INICIAL;
    volatile int  periodo = PERIODO_INICIAL;
    volatile int  obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
    volatile int  pico_queda_s = 0;
    volatile uint32_t cortes = 0;
    volatile int  ensayo = 0;
    volatile int64_t ensayo_fin_us = 0;
    prod_t PROD[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };
    cal_t CAL[2] = { { 0, 0, 0, 0.0f, 0 }, { 0, 0, 0, 0.0f, 0 } };
    float LIN[2][LIN_TRAMOS];        /* grados de eje medidos en cada tramo (con signo) */

    nvs_prod_t        prod_nvs;
    volatile bool     prod_ok = false;
    const char       *prod_motivo = "sin leer";
    uint32_t          arranques = 0;
    int               apagado_en_marcha = -1;
    bloqueo_t        BLQ;
    volatile int     bloqueo = 0;
    uint32_t         bloqueos = 0;

    QueueHandle_t q_orden = NULL;
    QueueHandle_t q_aviso = NULL;

    portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
    vent_t VENT;
    acum_t AC[N_PERIODOS] = {
        { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    };
    portMUX_TYPE mux_imu = portMUX_INITIALIZER_UNLOCKED;
    imu_est_t IMU;
    volatile bool imu_lista = false;
    volatile int imu_hz_pedida = IMU_HZ_INICIAL;
    volatile int imu_hz_aplicada = IMU_HZ_INICIAL;

    volatile int      vigilante = 1;
    volatile uint32_t vig_tandas = 0;
    volatile uint32_t vig_0x36[2] = { 0, 0 };

    bool     teclado_ok = false;

    uint32_t pasadas_total = 0;

    volatile bool  md_modo = false;
    volatile float md_v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
    volatile float md_w_obj = 0.0f;     /* gr/s que pide el stick */
    volatile float md_v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
    volatile float md_w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
    volatile float md_dx_cm = 0.0f;
    volatile float md_epsi_gr = 0.0f;
    volatile float md_u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */

    volatile int   eq = 0;
    volatile int   eq_kp_idx = EQ_KP_INICIAL;
    volatile int   eq_kv_idx = EQ_KV_INICIAL;
    volatile float eq_th0_gr = 0.0f;           /* theta0 = punto de equilibrio (tecla e), grados */
    volatile float eq_th0_ref = 0.0f;          /* el theta0 de la ultima e aceptada */
    volatile int   eq_trim_idx = EQ_TRIM_INICIAL;  /* theta0 automatico (tecla A) */
    volatile bool  eq_giro_on = true;
    volatile int   giro_kpsi_idx = EQ_KPSI_INICIAL;
    volatile int   giro_kr_idx = EQ_KR_INICIAL;
    volatile int   giro_fuente = GIRO_FUENTE_GIRO;   /* arranca en el GIROSCOPO */
    volatile int   giro_off_pedido = 0;        /* gr respecto al rumbo de entrada: 0, +-15, +-45 */
    volatile uint32_t giro_off_pide = 0;
    int            s_giro_fuente = GIRO_FUENTE_GIRO;
    volatile float giro_psi0_gr = 0.0f;
    volatile float giro_ref_gr = 0.0f;
    volatile int   giro_off_de = 0;
    volatile char  giro_tecla = '0';
    gir_t GIR;
    gir_t GIR_ESC;
    gir_t GIR_SOS;
    alt_rampa_t ALR;
    volatile int   ensayos_ok = 0;      /* 1 desde que la consola pasa a MANUAL: solo entonces valen los ensayos y calibraciones */
    volatile int   alt_rampa_activa = 0;
    volatile float alt_lambda = 0.0f;
    volatile int   alt_post = -1;
    volatile int   alt_rampa_idx = ALT_RAMPA_INICIAL;
    volatile int   alt_tabla_modo = ALT_TABLA_INICIAL;
    volatile float alt_th0[ALT_N] = { 8.62f, 6.77f, 6.60f };  /* theta0 medido en equilibrio (gr): media de las tomas */
    volatile int   alt_th0_n[ALT_N] = { 3, 3, 2 };
    volatile float alt_kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
    volatile int   alt_kd_ok[ALT_N] = { 1, 1, 1 };
    volatile int   alt_kd_mano[ALT_N] = { 1, 0, 1 };
    volatile float eq_kd_v = ALT_KD_REF;        /* Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
    volatile int   alt_e_post = -1;
    volatile bool  pend_activa = false;
    alt_seg_t ALS;
    alt_seg_t ALS_CAMBIO;
    alt_seg_t ALS_QUIETO;
    volatile float alt_av_th0_de = 0.0f, alt_av_th0_a = 0.0f, alt_av_kd_de = 0.0f, alt_av_kd_a = 0.0f;
    volatile int   alt_av_post = -1, alt_av_th0_ok = 0, alt_av_kd_ok = 0;
    volatile int   pos_pedido = 1;
    volatile int   pos_on = 0;
    volatile int   pos_kx_idx = EQ_KX_INICIAL;
    volatile int   pos_kxd_idx = EQ_POS_KXD_INICIAL;
    volatile int   pos_signo = EQ_POS_SIGNO_INICIAL;
    volatile uint32_t pos_ref_pide = 0;
    volatile uint32_t pos_esc_pide = 0;
    volatile float pos_th0_base = 0.0f;        /* theta0_base (gr) */
    volatile float pos_xref_cm = 0.0f;         /* x_ref (cm) */
    volatile float pos_x_cm = 0.0f;            /* x de la ultima pasada (cm) */
    float          s_pos_v_filt_cms;
    float          s_pos_int_gr;
    volatile float pos_aviso_x_cm = 0.0f;
    volatile bool  eq_th0_ok = false;
    volatile int   eq_signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };
    volatile int64_t eq_t0_us = 0;

    volatile int   f17_comp_on = 1;
    volatile float f17_uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
    volatile int   f17_vel10 = 0;
    volatile int   f17_uf_auto = 0;
    arr_t ARR;
    volatile int arr_obj = ARR_OBJ_FOC1;
    volatile uint32_t perro_disparos = 0;
    eqv_t EQV;
    eqfin_t EQF;
    eq_r_t EQR;
    eq_e_t EQE;
    eq_pulso_t PUL;
    volatile int pulso_idx = EQ_PULSO_INICIAL;
    eq_seg_t SEG;
    float LUTM_MAX[2] = { 0, 0 };    /* error maximo medido (rad) */
    int   LUTM_VACIOS[2] = { 0, 0 };
    float LUTM_VUELTA[2] = { 0, 0 }; /* recorrido del encoder en la ida (rad) */

    volatile int64_t md_t_app_fin = 0;
    volatile bool    md_ble_on = false;
    uint32_t md_anomalos = 0;

} vega_estado_t;

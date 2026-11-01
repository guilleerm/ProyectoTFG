#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "vega_config.h"
#include "vega_tipos.h"

/* Sincronizacion entre tareas: colas de ordenes y avisos y el cerrojo del lazo */
struct vega_sync_t {
    QueueHandle_t q_orden = NULL;
    QueueHandle_t q_aviso = NULL;

    portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
};

/* Estado de los motores: modo, escalon de tension, periodo del lazo, ganancia P, cortes */
struct vega_robot_t {
    volatile int  estado = EST_REPOSO;
    volatile int  escalon = ESCALON_ARRANQUE;
    volatile int  p_idx = P_VEL_INICIAL;
    volatile int  periodo = PERIODO_INICIAL;
    volatile int  obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
    volatile int  pico_queda_s = 0;
    volatile uint32_t cortes = 0;
    volatile uint32_t perro_disparos = 0;
};

/* Ley de equilibrio: si manda, ganancias en vigor, theta0, signos de las ruedas */
struct vega_eq_t {
    volatile int   on = 0;
    volatile int   kp_idx = EQ_KP_INICIAL;
    volatile int   kv_idx = EQ_KV_INICIAL;
    volatile float th0_gr = 0.0f;           /* theta0 = punto de equilibrio (tecla e), grados */
    volatile float th0_ref = 0.0f;          /* el theta0 de la ultima e aceptada */
    volatile int   trim_idx = EQ_TRIM_INICIAL;  /* theta0 automatico (tecla A) */
    volatile float kd_v = ALT_KD_REF;        /* Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
    volatile bool  th0_ok = false;
    volatile int   signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };
    volatile int64_t t0_us = 0;
};

/* Compensacion de friccion de las ruedas */
struct vega_fric_t {
    volatile int   comp_on = 1;
    volatile float uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
    volatile int   vel10 = 0;
    volatile int   uf_auto = 0;
};

/* Termino de posicion (quedarse quieto) y su seguimiento EQ POS */
struct vega_pos_t {
    volatile int   pedido = 1;
    volatile int   on = 0;
    volatile int   kx_idx = EQ_KX_INICIAL;
    volatile int   kxd_idx = EQ_POS_KXD_INICIAL;
    volatile int   signo = EQ_POS_SIGNO_INICIAL;
    volatile uint32_t ref_pide = 0;
    volatile uint32_t esc_pide = 0;
    volatile float th0_base = 0.0f;        /* theta0_base (gr) */
    volatile float xref_cm = 0.0f;         /* x_ref (cm) */
    volatile float x_cm = 0.0f;            /* x de la ultima pasada (cm) */
    float          v_filt_cms;
    float          int_gr;
    volatile float aviso_x_cm = 0.0f;
    eq_seg_t seg;
};

/* Seguidor de rumbo y sus seguimientos EQ GIRO */
struct vega_giro_t {
    volatile bool  on = true;
    volatile int   kpsi_idx = EQ_KPSI_INICIAL;
    volatile int   kr_idx = EQ_KR_INICIAL;
    volatile int   fuente = GIRO_FUENTE_GIRO;   /* arranca en el GIROSCOPO */
    volatile int   off_pedido = 0;        /* gr respecto al rumbo de entrada: 0, +-15, +-45 */
    volatile uint32_t off_pide = 0;
    int            fuente_vigor = GIRO_FUENTE_GIRO;
    volatile float psi0_gr = 0.0f;
    volatile float ref_gr = 0.0f;
    volatile int   off_de = 0;
    volatile char  tecla = '0';
    gir_t seg;
    gir_t seg_esc;
    gir_t seg_sos;
};

/* Altura: rampa de las patas, postura, theta0 y Kd por postura, seguimiento EQ ALT */
struct vega_alt_t {
    alt_rampa_t rampa;
    volatile int   rampa_activa = 0;
    volatile float lambda = 0.0f;
    volatile int   post = -1;
    volatile int   rampa_idx = ALT_RAMPA_INICIAL;
    volatile int   tabla_modo = ALT_TABLA_INICIAL;
    volatile float th0[ALT_N] = { 8.62f, 6.77f, 6.60f };  /* theta0 medido en equilibrio (gr): media de las tomas */
    volatile int   th0_n[ALT_N] = { 3, 3, 2 };
    volatile float kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
    volatile int   kd_ok[ALT_N] = { 1, 1, 1 };
    volatile int   kd_mano[ALT_N] = { 1, 0, 1 };
    volatile int   e_post = -1;
    alt_seg_t seg;
    alt_seg_t seg_cambio;
    alt_seg_t seg_quieto;
    volatile float av_th0_de = 0.0f;
    volatile float av_th0_a = 0.0f;
    volatile float av_kd_de = 0.0f;
    volatile float av_kd_a = 0.0f;
    volatile int   av_post = -1;
    volatile int av_th0_ok = 0;
    volatile int av_kd_ok = 0;
};

/* Los dos servos de las patas */
struct vega_servo_t {
    servo_est_t pata[2];       /* lo ESCRIBE el lazo (ordenes) y lo lee/escribe el tick de control */
    bool        ledc_ok = false;
};

/* IMU: ultima lectura, tasa y vigilante I2C */
struct vega_imu_t {
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    imu_est_t est;
    volatile bool lista = false;
    volatile int hz_pedida = IMU_HZ_INICIAL;
    volatile int hz_aplicada = IMU_HZ_INICIAL;

    volatile int      vigilante = 1;
    volatile uint32_t vig_tandas = 0;
    volatile uint32_t vig_0x36[2] = { 0, 0 };
};

/* Tabla de correccion de los encoders y teclado USB */
struct vega_hw_t {
    float         lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
    volatile bool lut_on[2] = { false, false };
    volatile bool lut_crudo = false;

    bool     teclado_ok = false;
};

/* Lo que pide el mando (velocidad, giro) y lo que aplica el lazo */
struct vega_mando_t {
    volatile bool  modo = false;
    volatile float v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
    volatile float w_obj = 0.0f;     /* gr/s que pide el stick */
    volatile float v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
    volatile float w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
    volatile float dx_cm = 0.0f;
    volatile float epsi_gr = 0.0f;
    volatile float u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */

    volatile int64_t t_app_fin = 0;
    volatile bool    ble_on = false;
    uint32_t anomalos = 0;
};

/* Datos de produccion: ceros de initFOC en RAM y en la NVS, contadores de arranque */
struct vega_prod_t {
    prod_t datos[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };

    nvs_prod_t        nvs;
    volatile bool     ok = false;
    const char       *motivo = "sin leer";
    uint32_t          arranques = 0;
    int               apagado_en_marcha = -1;
};

/* Calibraciones (teclas c, x, l, r, e, 7): lo que miden */
struct vega_cal_t {
    volatile int dir_r[2] = { EQ_SIGNO_DIR_INICIAL[0], EQ_SIGNO_DIR_INICIAL[1] };  /* sentido de cada encoder visto en la medida r */
    cal_t initfoc[2] = { { 0, 0, 0, 0.0f, 0 }, { 0, 0, 0, 0.0f, 0 } };
    float lin[2][LIN_TRAMOS];        /* grados de eje medidos en cada tramo (con signo) */
    volatile bool  pend_activa = false;
    eq_r_t signos;
    eq_e_t th0_med;
    float LUTM_MAX[2] = { 0, 0 };    /* error maximo medido (rad) */
    int   LUTM_VACIOS[2] = { 0, 0 };
    float LUTM_VUELTA[2] = { 0, 0 }; /* recorrido del encoder en la ida (rad) */
};

/* Ensayos de banco: arranque Z/M, pulso T, bloqueo, ensayo de 10 min; ok = modo MANUAL */
struct vega_ensayos_t {
    volatile int  en_marcha = 0;
    volatile int64_t fin_us = 0;
    bloqueo_t        bloqueo_med;
    volatile int     bloqueo = 0;
    uint32_t         bloqueos = 0;
    volatile int   ok = 0;      /* 1 desde que la consola pasa a MANUAL: solo entonces valen los ensayos y calibraciones */
    arr_t arr;
    volatile int arr_obj = ARR_OBJ_FOC1;
    eq_pulso_t pulso;
    volatile int pulso_idx = EQ_PULSO_INICIAL;
};

/* Medidas de carga y de las sesiones de equilibrio (lineas A, EQ, EQ FIN) */
struct vega_medida_t {
    vent_t vent;
    acum_t periodos[N_PERIODOS] = {
        { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    };

    uint32_t pasadas_total = 0;
    eqv_t eq_vent;
    eqfin_t eq_fin;
};

/* EL ESTADO COMPARTIDO entre modulos: una instancia (s_estado, en main.cpp), un grupo por subsistema */
typedef struct vega_estado {
    vega_sync_t sync;
    vega_robot_t robot;
    vega_eq_t eq;
    vega_fric_t fric;
    vega_pos_t pos;
    vega_giro_t giro;
    vega_alt_t alt;
    vega_servo_t servo;
    vega_imu_t imu;
    vega_hw_t hw;
    vega_mando_t mando;
    vega_prod_t prod;
    vega_cal_t cal;
    vega_ensayos_t ensayos;
    vega_medida_t medida;
} vega_estado_t;

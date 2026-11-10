#pragma once
/*
 * VEGA · vega_estado.h — el estado compartido del robot
 *
 * Todo lo que un modulo escribe y otro lee vive aqui, en una sola estructura (vega_estado_t)
 * con un grupo por subsistema: E->eq.on, E->alt.post, E->mando.v_ref... Hay una unica
 * instancia (s_estado, en main.cpp) y cada modulo recibe un puntero a ella al arrancar.
 *
 * Como leer cada grupo:
 *   - Propietario: el modulo que lo mantiene; Tambien: quien mas lo escribe y desde que tarea.
 *     El lazo corre en el nucleo 0 y todo lo demas en el 1, asi que un campo escrito desde dos
 *     tareas puede cambiar mientras otra lo lee (la lista completa, en la revision 43, R1).
 *   - volatile: el compilador vuelve a leer el valor cada vez (lo puede cambiar otra tarea).
 *     No protege de lecturas a medias: para eso estan los cerrojos (mux_lazo, imu.mux).
 *   - Los valores despues del = son los del arranque.
 */

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "vega_config.h"
#include "vega_tipos.h"

/* Sincronizacion entre tareas: las dos colas y el cerrojo del lazo.
   Escribe: main (al arrancar). mux_lazo protege las medidas que el lazo escribe y la consola lee. */
struct vega_sync_t {
    QueueHandle_t q_orden = NULL;
    QueueHandle_t q_aviso = NULL;

    portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
};

/* Estado de los motores: estado (REPOSO, ARMADO, LAZO...), techo de tension, periodo, ganancia P, cortes.
   Propietario: lazo (tarea lazo, con calibracion y ensayos). Tambien: perro (perro_disparos). */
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

/* Ley de equilibrio: si esta mandando, ganancias en vigor, theta0 y signos de las ruedas.
   Propietario: lazo. Tambien: calibracion (r, e; tarea lazo), mando (theta0 de la tabla en PREPARAR,
   con los motores sin par; tarea informe), ui (trim_idx, tecla A; tarea informe), perro (on = 0). */
struct vega_eq_t {
    volatile int   on = 0;                 /* 1 mientras la ley de equilibrio manda en los motores */
    volatile int   kp_idx = EQ_KP_INICIAL;  /* indices en las escalas EQ_KP, EQ_KD y EQ_KV */
    volatile int   kd_idx = EQ_KD_INICIAL;
    volatile int   kv_idx = EQ_KV_INICIAL;
    volatile float th0_gr = 0.0f;           /* theta0 = punto de equilibrio (tecla e), grados */
    volatile float th0_ref = 0.0f;          /* el theta0 de la ultima e aceptada */
    volatile int   trim_idx = EQ_TRIM_INICIAL;  /* theta0 automatico (tecla A) */
    volatile float kd_v = ALT_KD_REF;        /* Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
    volatile bool  th0_ok = false;
    volatile int   signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };   /* signo adelante de cada rueda */
    volatile int64_t t0_us = 0;             /* hora de entrada en equilibrio */
};

/* Compensacion de friccion: se suma U_f con el signo de la velocidad de la rueda para vencer el roce.
   La lee el lazo. La escriben ui (O, 8/9, W; tarea informe) y ensayos (U_f de una serie ARR; tarea lazo). */
struct vega_fric_t {
    volatile int   comp_on = 1;              /* tecla O */
    volatile float uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
    volatile int   vel10 = 0;                /* estimador de velocidad: 0 libreria, 1 dx/dt de 10 pasadas (W) */
    volatile int   uf_auto = 0;              /* 1 si U_f la ha puesto un ensayo ARR */
};

/* Termino de posicion (quedarse quieto) y su seguimiento EQ POS.
   Propietario: lazo. Tambien: ui pide con teclas (X K J B S R E: pedido, kx_idx, kxd_idx, signo,
   ref_pide, esc_pide; tarea informe). Los *_pide son contadores: la ui los sube y el lazo atiende. */
struct vega_pos_t {
    volatile int   pedido = 1;             /* la tecla X lo pide; on = el lazo lo esta aplicando */
    volatile int   on = 0;
    volatile int   kx_idx = EQ_KX_INICIAL;
    volatile int   kxd_idx = EQ_POS_KXD_INICIAL;
    volatile int   signo = EQ_POS_SIGNO_INICIAL;
    volatile uint32_t ref_pide = 0;
    volatile uint32_t esc_pide = 0;
    volatile float th0_base = 0.0f;        /* theta0_base (gr) */
    volatile float xref_cm = 0.0f;         /* x_ref (cm) */
    volatile float x_cm = 0.0f;            /* x de la ultima pasada (cm) */
    float          v_filt_cms;             /* velocidad filtrada (cm/s) */
    float          int_gr;                 /* parte integral (gr de theta0) */
    volatile float aviso_x_cm = 0.0f;
    eq_seg_t seg;
};

/* Seguidor de rumbo y sus seguimientos EQ GIRO.
   Propietario: lazo. Tambien: ui pide con teclas (G C V . , I 0-6: on, kpsi_idx, kr_idx, fuente,
   off_pedido, off_pide, tecla; tarea informe). */
struct vega_giro_t {
    volatile bool  on = true;
    volatile int   kpsi_idx = EQ_KPSI_INICIAL;
    volatile int   kr_idx = EQ_KR_INICIAL;
    volatile int   fuente = GIRO_FUENTE_GIRO;   /* arranca en el GIROSCOPO */
    volatile int   off_pedido = 0;        /* gr respecto al rumbo de entrada: 0, +-15, +-45 */
    volatile uint32_t off_pide = 0;
    int            fuente_vigor = GIRO_FUENTE_GIRO;   /* la fuente que usa el lazo ahora (cambia al entrar) */
    volatile float psi0_gr = 0.0f;         /* rumbo al entrar en equilibrio */
    volatile float ref_gr = 0.0f;          /* rumbo que se pide */
    volatile int   off_de = 0;
    volatile char  tecla = '0';
    gir_t seg;                            /* el seguimiento en marcha */
    gir_t seg_esc;                        /* copias para imprimir: fase escalon y fase sostenido */
    gir_t seg_sos;
};

/* Altura: rampa de las patas, postura actual, theta0 y Kd de cada postura, seguimiento EQ ALT.
   Propietario: lazo. Tambien: ui (* y /: rampa_idx, tabla_modo; tarea informe),
   calibracion (7: kd, kd_ok; e: e_post). */
struct vega_alt_t {
    alt_rampa_t rampa;
    volatile int   rampa_activa = 0;
    volatile float lambda = 0.0f;          /* por donde va la rampa: 0 salida, 1 llegada */
    volatile int   post = -1;              /* postura actual (ALT_BAJA..ALT_ALTA); -1 = en medio de una rampa o patas sin enganchar */
    volatile int   rampa_idx = ALT_RAMPA_INICIAL;
    volatile int   tabla_modo = ALT_TABLA_INICIAL;
    volatile float th0[ALT_N] = { 8.62f, 6.77f, 6.60f };  /* theta0 medido en equilibrio (gr): media de las tomas */
    volatile int   th0_n[ALT_N] = { 3, 3, 2 };
    volatile float kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
    volatile int   kd_ok[ALT_N] = { 1, 1, 1 };
    volatile int   kd_mano[ALT_N] = { 1, 0, 1 };   /* 1 = puesto a mano con d/D: el pendulo no lo cambia */
    volatile int   e_post = -1;
    alt_seg_t seg;
    alt_seg_t seg_cambio;
    alt_seg_t seg_quieto;
    /* Lo que el lazo deja para el aviso de cambio de postura (theta0 y Kd de antes y de despues) */
    volatile float av_th0_de = 0.0f;
    volatile float av_th0_a = 0.0f;
    volatile float av_kd_de = 0.0f;
    volatile float av_kd_a = 0.0f;
    volatile int   av_post = -1;
    volatile int av_th0_ok = 0;
    volatile int av_kd_ok = 0;
};

/* Los dos servos de las patas.
   Propietario: hw (tick de 10 ms; tarea informe). Tambien: lazo (s, v, w, rampa de altura),
   ensayos (panico P), main (ledc_ok). Sin cerrojo: ver revision 43, H16. */
struct vega_servo_t {
    servo_est_t pata[2];       /* lo ESCRIBE el lazo (ordenes) y lo lee/escribe el tick de control */
    bool        ledc_ok = false;
};

/* IMU: ultima lectura y tasa de informes.
   Propietario: hw (tarea imu, bajo imu.mux). Tambien: ui (H: hz_pedida; reinicia las latencias
   bajo imu.mux), main (lista). */
struct vega_imu_t {
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    imu_est_t est;
    volatile bool lista = false;           /* ya llego el primer informe */
    volatile int hz_pedida = IMU_HZ_INICIAL;   /* indices en IMU_HZ_ESC: la que pide H y la que va */
    volatile int hz_aplicada = IMU_HZ_INICIAL;
};

/* Vigilante I2C de los encoders (tecla z): si esta encendido y cuantas veces contesto cada uno.
   Propietario: hw (tarea vigilante). Tambien: ensayos (z: on). */
struct vega_vig_t {
    volatile int      on = 1;
    volatile uint32_t tandas = 0;
    volatile uint32_t resp_0x36[2] = { 0, 0 };
};

/* Tabla de correccion de los encoders (error medido con l, que se resta a la lectura) y teclado USB.
   Escriben: hw (NVS al arrancar), calibracion (l; tarea lazo), main (teclado_ok). */
struct vega_hw_t {
    float         lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
    volatile bool lut_on[2] = { false, false };   /* tabla cargada y en uso para cada encoder */
    volatile bool lut_crudo = false;              /* 1 = leer sin corregir (para medir) */

    bool     teclado_ok = false;
};

/* Lo que pide el mando (velocidad, giro) y lo que aplica el lazo.
   Propietario: mando (tarea informe). Tambien: lazo (v_ref, w_ref, dx_cm, epsi_gr, u_abs),
   main (anomalos, ble_on, t_app_fin). obj = lo que pide el stick; ref = lo que aplica el lazo con rampa. */
struct vega_mando_t {
    volatile bool  modo = false;     /* true = modo mando (arranque autonomo), false = manual o ventana */
    volatile float v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
    volatile float w_obj = 0.0f;     /* gr/s que pide el stick */
    volatile float v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
    volatile float w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
    volatile float dx_cm = 0.0f;     /* distancia del robot a su referencia de posicion (cm) */
    volatile float epsi_gr = 0.0f;   /* error de rumbo (gr) */
    volatile float u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */

    volatile int64_t t_app_fin = 0;  /* hora en que acabo app_main: empieza la ventana de 8 s */
    volatile bool    ble_on = false;
    uint32_t anomalos = 0;           /* reinicios anomalos seguidos (ver main.cpp) */
};

/* Datos de produccion: ceros de initFOC leidos de la NVS, contador de arranques, resultado de g.
   Propietario: hw (NVS). Tambien: lazo (datos[], al arrancar con g). */
struct vega_prod_t {
    prod_t datos[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };

    nvs_prod_t        nvs;                /* lo leido de la NVS */
    volatile bool     ok = false;         /* la NVS es valida (version y CRC) */
    const char       *motivo = "sin leer";
    uint32_t          arranques = 0;
    int               apagado_en_marcha = -1;   /* 1 = la ultima vez se apago con el lazo cerrado; -1 = no se sabe */
};

/* Calibraciones (teclas c, x, l, r, e, 7): lo que miden.
   Propietario: calibracion (tarea lazo; la 7 corre en la tarea de informe). */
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

/* Ensayos de banco: arranque Z/M, pulso T, bloqueo, ensayo de 10 min.
   Propietario: ensayos (tarea lazo). Tambien: lazo (los cortes cierran pulso y bloqueo),
   mando (ok), ui (U: pulso_idx, Z: arr_obj). */
struct vega_ensayos_t {
    volatile int  en_marcha = 0;     /* ensayo de 10 min (b) */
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

/* Medidas de carga del lazo y de las sesiones de equilibrio (lineas A, EQ y EQ FIN).
   Propietario: lazo. Tambien: ui (pone a cero las ventanas al leerlas, bajo mux_lazo). */
struct vega_medida_t {
    vent_t vent;
    acum_t periodos[N_PERIODOS] = {
        { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    };

    uint32_t pasadas_total = 0;      /* vueltas del lazo desde el arranque (el perro mira que suba) */
    eqv_t eq_vent;
    eqfin_t eq_fin;
};

/* EL ESTADO COMPARTIDO entre modulos: una instancia (s_estado, en main.cpp), un grupo por subsistema.
   Quien escribe cada campo: _NOTAS_ASISTENTE/auditoria_revision43/R1. */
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
    vega_vig_t vig;
    vega_hw_t hw;
    vega_mando_t mando;
    vega_prod_t prod;
    vega_cal_t cal;
    vega_ensayos_t ensayos;
    vega_medida_t medida;
} vega_estado_t;

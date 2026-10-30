#pragma once

typedef enum { SERVO_PARADO = 0, SERVO_LENTO, SERVO_RAPIDO } servo_modo_t;

typedef struct {
    bool     activo;
    servo_modo_t modo;
    int      objetivo_us;
    int      actual_us;
    uint32_t duty;
    uint32_t err_ledc;
    int      extremo;
    int      espera_ms;         /* ms que lleva parado en el extremo */
} servo_est_t;

/* Estado */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_ARRANCANDO, EST_LAZO, EST_CALIBRANDO } estado_t;

/* Datos del arranque de produccion (lo que se anota a mano) */
typedef struct {
    volatile int hecha;
    volatile int ms_init;
    volatile int ms_initfoc;
    volatile int sentido;
    volatile float cero;
} prod_t;

/* R3: lo que mide 'c' (la busqueda de la repetida en el robot) */
typedef struct {
    volatile int   hecha;
    volatile int   veces;
    volatile int   sentido;
    volatile float cero;         /* motor.zero_electric_angle encontrado (rad electricos) */
    volatile int   ms;
} cal_t;

/* NVS */
typedef struct {
    uint32_t version;
    float    cero[2];             /* zero_electric_angle (rad) */
    int8_t   sentido[2];
    uint8_t  relleno[2];
    uint32_t crc;                 /* esp_rom_crc32_le de los bytes anteriores */
} nvs_prod_t;

/* Motor bloqueado */
typedef struct {
    int      activo;
    int      motor;
    int      cancelado;
    int64_t  t0_us;
    int      ms;
    float    base;                /* shaft_angle al empezar (rad) */
    uint32_t n, n_sat;
    float    uq_max, uq_sum;
    float    mov_max;             /* |shaft_angle - base| maximo (rad) */
    float    uq, ua, ub, uc, mov;
} bloqueo_t;

/* Ordenes y avisos */
typedef enum {
    ORD_ARMAR, ORD_ARRANCAR, ORD_OBJ, ORD_SUBIR, ORD_BAJAR, ORD_PERIODO, ORD_ENSAYO,
    ORD_SERVO_ENGANCHAR, ORD_SERVO_LENTO, ORD_SERVO_RAPIDO, ORD_VIGILANTE,
    ORD_P_BAJA, ORD_P_SUBE, ORD_PARAR, ORD_BLOQUEO1, ORD_BLOQUEO2, ORD_GRABAR_NVS, ORD_BORRAR_NVS,
    ORD_CALIBRAR, ORD_GRABAR_CAL,
    ORD_LINEALIDAD,
    ORD_MEDIR_TABLA, ORD_GRABAR_TABLA,
    ORD_EQ_SIGNOS, ORD_EQ_TH0, ORD_EQ_Q,
    ORD_EQ_KP_SUBE, ORD_EQ_KP_BAJA, ORD_EQ_KD_SUBE,
    ORD_EQ_KD_BAJA, ORD_EQ_KV_SUBE, ORD_EQ_KV_BAJA,
    ORD_EQ_PULSO,
    ORD_ARR,
    ORD_ALT_BAJA, ORD_ALT_SUBE, ORD_ALT_QUIETO,
    ORD_ALT_IR_BAJA, ORD_ALT_IR_NOMINAL, ORD_ALT_IR_ALTA   /* botones X Y B del mando */
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_ARRANCANDO, AV_ARRANQUE_FIN, AV_LAZO, AV_PARA,
    AV_UQ, AV_OBJ, AV_PERIODO, AV_ENSAYO, AV_ENSAYO_FIN, AV_PICO_FIN, AV_CORTE, AV_RECHAZO,
    AV_SERVO, AV_VIGILANTE, AV_P, AV_BLOQUEO, AV_BLOQUEO_FIN, AV_NVS,
    AV_CAL_AVISO, AV_CAL_FIN,
    AV_LIN_AVISO, AV_LIN_FIN,
    AV_TABLA_AVISO, AV_TABLA_FIN, AV_TABLA_NVS,
    AV_EQ_R_INICIO, AV_EQ_R_FIN, AV_EQ_E_INICIO,
    AV_EQ_E_FIN, AV_EQ_ENTRA, AV_EQ_FIN, AV_EQ_RECHAZO, AV_EQ_GANANCIAS,
    AV_EQ_PULSO_INI, AV_EQ_PULSO_FIN,
    AV_EQ_POS_MODO, AV_EQ_POS_REF, AV_EQ_POS_FIN,
    AV_ARR_INI, AV_ARR_RAMPA, AV_ARR_FIN,
    AV_EQ_GIRO_REF, AV_EQ_GIRO_ESC, AV_EQ_GIRO_SOS,
    AV_ALT_EMPIEZA, AV_ALT_LLEGA, AV_ALT_PARADA,
    AV_ALT_CAMBIO, AV_ALT_QUIETO, AV_ALT_TABLA,
    AV_ALT_QUIETO_INI
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_EN_MARCHA, RZ_YA_ARMADO, RZ_NO_LAZO, RZ_TECHO, RZ_SUELO,
    RZ_SIN_PRODUCCION, RZ_P_TECHO, RZ_P_SUELO, RZ_ENSAYO, RZ_SIN_NVS, RZ_BLOQUEO,
    RZ_PATAS_LAZO, RZ_SIN_RAPIDO, RZ_SIN_CAL,
    RZ_EQ, RZ_R_EN_MARCHA,
    RZ_ARR, RZ_ARR_ESTADO,
    RZ_ALT_RAMPA
} rechazo_t;

/* Motivos de rechazo de las teclas r, e y q */
typedef enum {
    EQRZ_NO_LAZO = 1, EQRZ_ENSAYO, EQRZ_BLOQUEO, EQRZ_SIN_SIGNOS, EQRZ_SENTIDO, EQRZ_SIN_TH0,
    EQRZ_IMU, EQRZ_IMU_EDAD, EQRZ_ERR, EQRZ_ROLL, EQRZ_PATAS,
    EQRZ_R_ESTADO, EQRZ_R_YA, EQRZ_R_SIN_NVS, EQRZ_E_ESTADO, EQRZ_E_YA,
    EQRZ_T_NO_EQ, EQRZ_T_YA, EQRZ_T_ESPERA, EQRZ_T_ERR,
    EQRZ_IMU_TASA,
    EQRZ_POS_OFF, EQRZ_POS_SEG,
    EQRZ_ARR,
    EQRZ_GIRO_OFF, EQRZ_GIRO_SEG,                    /* rumbo sin sujecion (G) / escalon de rumbo en sus 6 s */
    EQRZ_ALT_ESTADO, EQRZ_ALT_PATAS, EQRZ_ALT_RAMPA,
    EQRZ_ALT_SEG, EQRZ_ALT_TOPE, EQRZ_ALT_OCUPADO,
    EQRZ_ALT_POSTURA,
    EQRZ_ALT_NO_EQ
} eq_rechazo_t;

/* Resultado de las ordenes de la NVS (campo motivo del aviso AV_NVS) */
typedef enum { NVS_GRABADO = 1, NVS_GRABADO_FALLO, NVS_BORRADO, NVS_BORRADO_FALLO } nvs_res_t;

typedef enum {
    CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C, CORTE_PASADA,
    CORTE_CAIDA, CORTE_CAIDA_ROLL, CORTE_IMU, CORTE_SATURACION, CORTE_RECORRIDO, CORTE_GIRO, CORTE_PERRO,
    CORTE_RUMBO,
    CORTE_SEGUIMIENTO                                /* modo mando: |x - x_ref| > 25 cm 500 ms */
} corte_t;

typedef struct {
    uint8_t cod;
    int8_t  motor;
    uint8_t motivo;
    float   valor;
} aviso_t;

/* Desglose del tiempo de la pasada */
typedef struct {
    uint32_t n;
    uint32_t dt_max;
    uint32_t calc_max, calc_sum;
    uint32_t i2c_max[2], i2c_sum[2];
    uint32_t lf_max[2],  lf_sum[2];
    uint32_t mv_max[2],  mv_sum[2];
    uint32_t resto_max, resto_sum;
    uint32_t sobre_T, sobre_08T;
    uint32_t pasada_larga;
    float    pos_min[2], pos_max[2], pos_sum[2];
    float    uq_max[2], uq_sum[2];
} vent_t;

/* Acumulado del peor caso POR PERIODO (el que se cita en el plan) */
typedef struct {
    int      periodo_ms;
    uint32_t n;
    uint32_t calc_max;
    uint32_t i2c_max[2], lf_max[2], mv_max[2], resto_max;
    uint32_t dt_max;
    uint32_t sobre_T, sobre_08T;
} acum_t;

/* IMU */
typedef struct {
    uint32_t rv_total;
    uint32_t huecos;
    uint32_t bad_sn_total;
    uint32_t bad_sn_tras_1o;
    bool     primer_informe;
    uint32_t sin_flancos_1s;    /* veces que H_INTN no dio un flanco en 1 s */
    uint32_t lat_max_us, lat_sum_us, lat_n;
    uint32_t lecturas;
    float    qw, qi, qj, qk;
    float    gx, gy, gz;        /* giroscopo calibrado, rad/s */
    uint32_t gyro_total;
    bool     hay_gyro;
    int64_t  t_rv_us;
    int64_t  t_gyro_us;
    int64_t  t_rv_m_us;
    int64_t  t_gyro_m_us;
    int32_t  bno_lat_min_us, bno_lat_max_us;
    uint32_t bno_lat_n;
    uint32_t muestra_invalida;
    uint32_t lat_max_arr_us;
} imu_est_t;

typedef struct {
    float v;            /* tension de bateria en V, o NAN si saturada/error */
    int   mv_pin;
    int   raw_medio, raw_min, raw_max;
    int   n_ok;
    bool  sat_raw, sat_techo, error;
} bat_lectura_t;

/* Foto de la IMU para el lazo */
typedef struct {
    float   pitch_gr, roll_gr;
    float   gy;                 /* rad/s, + mientras el morro baja */
    int64_t t_rv_us, t_gyro_us;
    bool    valida;
    int64_t t_rv_m_us, t_gyro_m_us;
    uint32_t lat_us;
    float   yaw_gr;             /* yaw del vector de rotacion en ejes del robot */
    float   yaw_g_gr;           /* gz integrado desde el arranque */
    float   gz;                 /* rad/s, + mientras gira a su izquierda */
} eq_imu_t;
/* Seguimiento de un cambio de rumbo */
typedef struct {
    volatile int estado;          /* 0 nada */
    uint32_t k;
    int64_t  t0_us;
    float    t_entrada_s;
    int      off_de, off_a;       /* desfases (gr) antes y despues */
    float    escalon_gr;
    float    dir;
    float    t_llega_s;           /* primera vez |e| <= 2 gr (-1 = no llego) */
    float    t_fuera_s;           /* ultima vez |e| > 2 gr en la (asentamiento) */
    float    sobrepaso_gr;
    bool     cruza180;
    float    psi_ant;
    float    e_fin;
    uint32_t n1, sat1, tope1, presu1;
    float    p2_1, pmax_1, umax_1, ugmax_1, dx_max_1;
    uint32_t n2, sat2, presu2;
    float    e2_sum, e2_sum2, e2_max, p2_2, dx_max_2;
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;
    float    kpsi, kr;
    int      fuente;
} gir_t;
/* La altura */
typedef struct {
    int      activo;
    uint32_t k;
    int64_t  t0_us;
    float    dur_s;
    int      us0[2], us1[2];      /* us de salida y de llegada de cada pata */
    int      de, a;
    float    lambda;
    int      llego;
    int      en_eq;
} alt_rampa_t;
/* Seguimiento de un cambio (o de un quieto con =) */
typedef struct {
    volatile int estado;          /* 0 nada */
    uint32_t k;
    int      tipo;
    int      de, a;
    int      modo_tabla;
    float    dur_rampa_s;
    int64_t  t0_us, t_fin_us, t_q0_us;
    float    t_entrada_s;
    float    th0_antes, th0_desp, kd_antes, kd_desp;
    float    salto_gr;
    bool     salto;
    float    err_max_r, err_max_t;   /* |err| maximo en la rampa y despues (gr) */
    float    t_fuera_s;           /* ultima vez |err| > 2 gr, desde el final de la rampa (-1 = nunca) */
    float    pitch_ini, pitch_fin;
    float    roll_ini, roll_min, roll_max, droll_max, roll_fin;
    float    u_max, dx_max_1, dx_fin;
    uint32_t n1, sat1;
    uint32_t n3, sat3;
    float    e3_sum2, e3_max, dx3_max, dx3_sum2, roll3_sum;
    float    dur_q_s;
    bool     interrumpido;
    uint8_t  motivo_fin;
} alt_seg_t;

/* ensayo de arranque */
typedef struct {
    int8_t  sentido;
    float   u_arr;                /* V a la que arranco (-1 = no arranco hasta ARR_UQ_MAX_V) */
    float   t_arr_s;              /* s desde el principio de la rampa hasta que arranco */
    float   u_par;                /* V a la que se paro al bajar (-1 = no aplica) */
    float   ruido_w;              /* |wrel| maximo en el segundo a 0 V de antes (rad/s) */
    float   giro_gr;              /* giro total de la rampa (grados, + adelante) */
} arr_rampa_t;
typedef struct {
    volatile int activo;
    int      objetivo;
    int      k;
    int      fase;                /* 0 reposo a 0 V, 1 sube, 2 baja */
    int      pasos;
    int64_t  t_fase_us, t_paso_us, t_rampa_us;
    float    a_serie, a_rampa, a_mitad;   /* angulos (rad, + adelante) */
    bool     mitad_ok;
    float    ruido;
    uint8_t  motivo_fin;
    float    giro_serie_gr;       /* recorrido al acabar (grados) */
    arr_rampa_t r[ARR_N];
} arr_t;

/* Ventana de las lineas EQ (cada 100 ms, como VENT pero propia) y acumulado de la sesion (para EQ FIN) */
typedef struct {
    uint32_t n;
    float    err_min, err_max, err_sum, err_sum2;  /* pitch - theta0 (grados) */
    float    gy_min, gy_max, gy_sum, gy_sum2;      /* rad/s */
    float    u_min, u_max, u_sum, u_sum2;          /* u ya recortado (V) */
    uint32_t n_sat;                                /* pasadas con |u_avance| >= 0,98 x 2,8 V */
    float    ws_sum;                               /* rueda respecto al suelo (rad/s) */
    float    av[2];                                /* avance de cada rueda en la ULTIMA pasada (grados, + adelante) */
    float    av_max[2];                            /* |avance| maximo (grados) */
    uint32_t cruces;
    uint32_t edad_max_us;
    uint32_t dt_max, calc_max;                     /* us */
    float    techo;                                /* techo en la ULTIMA pasada (V) */
    uint32_t muestra_max_us;
    uint32_t lat_max_us;
    float    x_cm, xref_cm;
    float    dx_max_cm, dx_sum2;
    uint32_t n_th0_tope;                           /* pasadas con theta0 en su tope de 8 gr */
    float    uc_sum;                               /* suma de u_comp (V) */
    uint32_t n_comp;
    uint32_t comp_cambios;
    float    psi, ref, e_psi;                      /* rumbo, referencia y error en la ULTIMA pasada (gr) */
    float    e_psi_max, e_psi_sum2;
    float    ug_min, ug_max, ug_sum2;              /* u_giro (V) */
    uint32_t n_gtope, n_gpresu;
} eqv_t;

/* Lo que imprime EQ FIN: copia de EQS al cerrar, con el motivo y las ganancias en vigor */
typedef struct {
    eqv_t   s;
    uint8_t motivo;
    float   dur_s;
    float   kp, kd, kv, th0;
    int     pos_on, pos_signo;
    float   pos_kx, pos_kxd, pos_th0_base;
    int     comp_on, vel10;
    float   uf;
    int     giro_on, giro_fuente;
    float   kpsi, kr;
} eqfin_t;

/* Teclas r y e: las mide el lazo */
typedef struct {
    int      activo;
    int64_t  t0_us;
    float    a0[2];               /* angulo del encoder al pulsar r (rad, sin el sentido) */
    int      dir[2];
    float    d_gr[2];             /* giro de cada rueda en el sentido del eje del motor (grados) */
    int      ok;
    float    cociente;
    const char *motivo;
} eq_r_t;

typedef struct {
    int      activo;
    int64_t  t0_us;
    int64_t  ult_t_rv;
    uint32_t n;
    float    ref, s, s2;
    float    media, desv;
    int      ok;
    const char *motivo;
    int      en_eq;
    int      post;
    float    th0_s, roll_s;
    uint32_t n_lazo;
    float    th0_media, roll_media, tabla_media;
    int      tabla_n;
} eq_e_t;

/* Pulso de par (tecla T) */
typedef struct {
    volatile int estado;
    uint32_t k;
    int64_t  t0_us;
    float    amp;                 /* V sumados a u (con su signo) */
    float    t_entrada_s;         /* s desde la entrada (el campo t de las lineas EQ n) */
    uint32_t n;
    uint32_t t_us[EQ_PULSO_N];    /* us desde el disparo */
    float    err[EQ_PULSO_N];     /* pitch - theta0 (gr) en cada pasada */
    float    u_max;               /* |u| maximo ya recortado (V) */
    uint32_t n_sat;
    float    th0_ini;
    bool     interrumpido;        /* la tirada acabo (q, ESPACIO o corte) antes de los 4 s */
    uint8_t  motivo_fin;
    float    kp, kd, kv, trim;
    int      imu_hz;
} eq_pulso_t;

/* Seguimiento de la posicion tras un escalon E o un pulso T */
typedef struct {
    volatile int estado;
    uint32_t k;
    int      tipo;
    uint32_t pulso_k;
    int64_t  t0_us;
    float    t_entrada_s;         /* s desde la entrada (el campo t de EQ n) */
    float    x0_cm, xref_cm;
    float    dir;
    float    t_llega_s;           /* escalon: primera vez con |x - x_ref| <= 1 cm (-1 = aun no) */
    float    sobrepaso_cm;
    float    dx_max_cm;
    float    t_dx_max_s;
    float    dx_tras_cm;
    float    t_fuera_s;           /* ultima vez con |x - x_ref| > 2 cm (-1 = nunca) */
    float    dx_fin_cm;
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;
    float    kx, kxd;
    int      signo, pos_on;
} eq_seg_t;

/* Suma una pasada a una ventana (EQV o EQS) */
typedef struct {
    bool     hecha;
    float    err_gr, gy, u, ws, techo;
    float    av_gr[2];
    bool     sat, cruce;
    uint32_t edad_us;
    uint32_t muestra_us;
    uint32_t lat_us;
    float    x_cm, xref_cm;
    bool     th0_tope;            /* theta0 en su tope de 8 gr */
    float    ucomp;               /* u_comp de esta pasada (V) */
    bool     comp_activa;
    bool     comp_cambio;
    float    psi, ref, e_psi, gz, ug;   /* rumbo, referencia, error (gr), gz (rad/s), u_giro (V) */
    bool     g_tope, g_presu;     /* giro en su tope de 0,8 V / recortado por el presupuesto */
} eq_pasada_t;

/* Angulos y velocidades EN LOS EJES DEL ROBOT */
typedef struct { float pitch, roll, yaw, gx, gy, gz; int64_t t_rv_us, t_gyro_us, t_rv_m_us, t_gyro_m_us;
                 float yaw_g, rv_acc; int rv_cal; } imu_robot_t;   /* yaw_g (gr), rv_acc (gr), rv_cal (0-3) */

typedef enum { MD_VENTANA, MD_COMPROBAR, MD_PREPARAR, MD_ESPERA, MD_MOTORES, MD_ENTRAR, MD_QUIETO,
               MD_CONDUCE, MD_ALTURA, MD_CORTADO, MD_ABORTADO, MD_MANUAL, MD_N } md_est_t;

typedef struct {
    float t0_s, dur_s, tope, v_media, x_cm, psi_gr, u_media, u_max, dx_max;
    uint32_t n, n_v, n_sat;
    float v_suma, u_suma, x0;
} md_tramo_t;

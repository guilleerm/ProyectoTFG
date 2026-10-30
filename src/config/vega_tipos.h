#pragma once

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

/* ---------------------------------------------------------------- Estado -- */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_ARRANCANDO, EST_LAZO, EST_CALIBRANDO } estado_t;

/* Datos del arranque de produccion (lo que se anota a mano) */
typedef struct {
    volatile int hecha;          /* 0 nunca, 1 bien, -1 fallo */
    volatile int ms_init;        /* lo que duro motor.init() */
    volatile int ms_initfoc;     /* lo que duro motor.initFOC() */
    volatile int sentido;        /* motor.sensor_direction aplicado */
    volatile float cero;         /* motor.zero_electric_angle aplicado */
} prod_t;

/* (robot) R3: lo que mide 'c' (la busqueda de la fase 10, repetida en el
 * robot). Solo vive en la RAM: no llega a la NVS hasta pulsar 'k'. */
typedef struct {
    volatile int   hecha;        /* 0 nunca, 1 bien, -1 fallo (la ULTIMA 'c') */
    volatile int   veces;        /* 'c' hechas en este arranque */
    volatile int   sentido;      /* motor.sensor_direction encontrado */
    volatile float cero;         /* motor.zero_electric_angle encontrado (rad electricos) */
    volatile int   ms;           /* lo que duro initFOC() */
} cal_t;

/* ---------------------------- NVS (fase 12) ------------------------------ */
/* Lo que se guarda: version, cero y sentido de los dos motores y un CRC32 de
 * todo lo anterior. Al leer se exige version, CRC, sentido = +-1 y cero en
 * [0, 2*pi): un dato que no cumpla todo eso NO arranca el motor. */
typedef struct {
    uint32_t version;
    float    cero[2];             /* zero_electric_angle (rad) */
    int8_t   sentido[2];          /* sensor_direction: +1 CW, -1 CCW */
    uint8_t  relleno[2];
    uint32_t crc;                 /* esp_rom_crc32_le de los bytes anteriores */
} nvs_prod_t;

/* ----------------------- Motor bloqueado (fase 12) ----------------------- */
/* Lo ESCRIBE la tarea del lazo y lo LEE la de informe, dentro de mux_lazo. */
typedef struct {
    int      activo;              /* 1 mientras dura el bloqueo */
    int      motor;               /* 0 = FOC1, 1 = FOC2 */
    int      cancelado;           /* 1 si lo paro ESPACIO o un corte */
    int64_t  t0_us;
    int      ms;                  /* duracion real al terminar */
    float    base;                /* shaft_angle al empezar (rad) */
    uint32_t n, n_sat;            /* pasadas y pasadas con Uq saturada */
    float    uq_max, uq_sum;      /* |Uq| maxima y suma (para la media) */
    float    mov_max;             /* |shaft_angle - base| maximo (rad) */
    float    uq, ua, ub, uc, mov; /* la ultima pasada */
} bloqueo_t;

/* ------------------------------ Ordenes y avisos ------------------------- */
typedef enum {
    ORD_ARMAR, ORD_ARRANCAR, ORD_OBJ, ORD_SUBIR, ORD_BAJAR, ORD_PERIODO, ORD_ENSAYO,
    ORD_SERVO_ENGANCHAR, ORD_SERVO_LENTO, ORD_SERVO_RAPIDO, ORD_VIGILANTE,
    ORD_P_BAJA, ORD_P_SUBE, ORD_PARAR, ORD_BLOQUEO1, ORD_BLOQUEO2, ORD_GRABAR_NVS, ORD_BORRAR_NVS,
    ORD_CALIBRAR, ORD_GRABAR_CAL,                    /* (robot) R3 */
    ORD_LINEALIDAD,                                  /* (robot) prueba del encoder */
    ORD_MEDIR_TABLA, ORD_GRABAR_TABLA,               /* (robot) tabla de correccion */
    ORD_EQ_SIGNOS, ORD_EQ_TH0, ORD_EQ_Q,             /* (fase 14) teclas r, e, q */
    ORD_EQ_KP_SUBE, ORD_EQ_KP_BAJA, ORD_EQ_KD_SUBE,  /* (fase 14) f F d D y Y */
    ORD_EQ_KD_BAJA, ORD_EQ_KV_SUBE, ORD_EQ_KV_BAJA,
    ORD_EQ_PULSO,                                    /* (fase 15) tecla T */
    ORD_ARR,                                         /* (fase 17) tecla M: ensayo de arranque */
    ORD_ALT_BAJA, ORD_ALT_SUBE, ORD_ALT_QUIETO,      /* (fase 19) teclas < > = */
    ORD_ALT_IR_BAJA, ORD_ALT_IR_NOMINAL, ORD_ALT_IR_ALTA   /* (fase 20) botones X Y B del mando */
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_ARRANCANDO, AV_ARRANQUE_FIN, AV_LAZO, AV_PARA,
    AV_UQ, AV_OBJ, AV_PERIODO, AV_ENSAYO, AV_ENSAYO_FIN, AV_PICO_FIN, AV_CORTE, AV_RECHAZO,
    AV_SERVO, AV_VIGILANTE, AV_P, AV_BLOQUEO, AV_BLOQUEO_FIN, AV_NVS,
    AV_CAL_AVISO, AV_CAL_FIN,                        /* (robot) R3 */
    AV_LIN_AVISO, AV_LIN_FIN,                        /* (robot) prueba del encoder */
    AV_TABLA_AVISO, AV_TABLA_FIN, AV_TABLA_NVS,      /* (robot) tabla de correccion */
    AV_EQ_R_INICIO, AV_EQ_R_FIN, AV_EQ_E_INICIO,     /* (fase 14) */
    AV_EQ_E_FIN, AV_EQ_ENTRA, AV_EQ_FIN, AV_EQ_RECHAZO, AV_EQ_GANANCIAS,
    AV_EQ_PULSO_INI, AV_EQ_PULSO_FIN,                /* (fase 15) */
    AV_EQ_POS_MODO, AV_EQ_POS_REF, AV_EQ_POS_FIN,    /* (fase 16) */
    AV_ARR_INI, AV_ARR_RAMPA, AV_ARR_FIN,            /* (fase 17) ensayo de arranque */
    AV_EQ_GIRO_REF, AV_EQ_GIRO_ESC, AV_EQ_GIRO_SOS,  /* (fase 18) cambio de rumbo y las dos lineas EQ GIRO */
    AV_ALT_EMPIEZA, AV_ALT_LLEGA, AV_ALT_PARADA,     /* (fase 19) rampa de las patas: empieza, llega, se congela */
    AV_ALT_CAMBIO, AV_ALT_QUIETO, AV_ALT_TABLA,      /* (fase 19) lineas EQ ALT k / QUIETO y la tabla aplicada */
    AV_ALT_QUIETO_INI                                /* (fase 19) tecla = */
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_EN_MARCHA, RZ_YA_ARMADO, RZ_NO_LAZO, RZ_TECHO, RZ_SUELO,
    RZ_SIN_PRODUCCION, RZ_P_TECHO, RZ_P_SUELO, RZ_ENSAYO, RZ_SIN_NVS, RZ_BLOQUEO,
    RZ_PATAS_LAZO, RZ_SIN_RAPIDO, RZ_SIN_CAL,        /* (robot) */
    RZ_EQ, RZ_R_EN_MARCHA,                           /* (fase 14) */
    RZ_ARR, RZ_ARR_ESTADO,                           /* (fase 17) ensayo de arranque en marcha / fuera de LAZO */
    RZ_ALT_RAMPA                                     /* (fase 19) las patas estan en una rampa de altura */
} rechazo_t;

/* (fase 14) Motivos de rechazo de las teclas r, e y q (aviso AV_EQ_RECHAZO;
 * la tecla va en el campo motor del aviso). Cada uno dice QUE falta. */
typedef enum {
    EQRZ_NO_LAZO = 1, EQRZ_ENSAYO, EQRZ_BLOQUEO, EQRZ_SIN_SIGNOS, EQRZ_SENTIDO, EQRZ_SIN_TH0,
    EQRZ_IMU, EQRZ_IMU_EDAD, EQRZ_ERR, EQRZ_ROLL, EQRZ_PATAS,
    EQRZ_R_ESTADO, EQRZ_R_YA, EQRZ_R_SIN_NVS, EQRZ_E_ESTADO, EQRZ_E_YA,
    EQRZ_T_NO_EQ, EQRZ_T_YA, EQRZ_T_ESPERA, EQRZ_T_ERR,   /* (fase 15) tecla T */
    EQRZ_IMU_TASA,                                   /* (fase 15) cambio de tasa (H) sin aplicar todavia */
    EQRZ_POS_OFF, EQRZ_POS_SEG,                      /* (fase 16) escalon E sin termino de posicion / con seguimiento abierto */
    EQRZ_ARR,                                        /* (fase 17) ensayo de arranque en marcha */
    EQRZ_GIRO_OFF, EQRZ_GIRO_SEG,                    /* (fase 18) rumbo sin sujecion (G) / escalon de rumbo en sus 6 s */
    EQRZ_ALT_ESTADO, EQRZ_ALT_PATAS, EQRZ_ALT_RAMPA, /* (fase 19) teclas < > = e 7: estado, patas, rampa en marcha */
    EQRZ_ALT_SEG, EQRZ_ALT_TOPE, EQRZ_ALT_OCUPADO,   /* (fase 19) seguimiento abierto / ya en el extremo / pulso o giro */
    EQRZ_ALT_POSTURA,                                /* (fase 19) las patas no estan en una de las tres posturas */
    EQRZ_ALT_NO_EQ                                   /* (fase 19) tecla = fuera del equilibrio */
} eq_rechazo_t;

/* Resultado de las ordenes de la NVS (campo motivo del aviso AV_NVS) */
typedef enum { NVS_GRABADO = 1, NVS_GRABADO_FALLO, NVS_BORRADO, NVS_BORRADO_FALLO } nvs_res_t;

typedef enum {
    CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C, CORTE_PASADA,
    /* (fase 14) cortes del modo equilibrio (26 par. 5) */
    CORTE_CAIDA, CORTE_CAIDA_ROLL, CORTE_IMU, CORTE_SATURACION, CORTE_RECORRIDO, CORTE_GIRO, CORTE_PERRO,
    CORTE_RUMBO,                                     /* (fase 18) el rumbo se aleja de la referencia */
    CORTE_SEGUIMIENTO                                /* (fase 20) modo mando: |x - x_ref| > 25 cm 500 ms */
} corte_t;

typedef struct {
    uint8_t cod;      /* aviso_cod_t */
    int8_t  motor;    /* 0 / 1 / -1 */
    uint8_t motivo;   /* rechazo_t, corte_t, o mascara de fallos */
    float   valor;
} aviso_t;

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
    /* (robot) R4: lo que hacen los motores en la ventana (rad de eje respecto
     * a g_base, y |Uq| en V). pos_min > pos_max = ventana sin pasadas. */
    float    pos_min[2], pos_max[2], pos_sum[2];
    float    uq_max[2], uq_sum[2];
} vent_t;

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
    /* (robot) lo ultimo que ha llegado, en los ejes DEL SENSOR (sin corregir) */
    float    qw, qi, qj, qk;    /* vector de rotacion (cuaternion) */
    float    gx, gy, gz;        /* giroscopo calibrado, rad/s */
    uint32_t gyro_total;        /* informes del giroscopo desde el arranque */
    bool     hay_gyro;
    /* (fase 14) hora (esp_timer, us) a la que llego el ULTIMO informe de cada
     * tipo. Es la hora a la que on_sensor() lo decodifica, no la de la
     * muestra: la latencia de H_INTN y la de la fusion del BNO085 (no medida,
     * 26 par. 2) no estan dentro, asi que la edad que sale es una cota baja. */
    int64_t  t_rv_us;
    int64_t  t_gyro_us;
    /* (fase 15) hora de la MUESTRA de cada informe (la que da el propio
     * BNO085, pasada al reloj esp_timer): hora de llegada - lo que tardo
     * desde la muestra hasta que se decodifico. Incluye la fusion interna. */
    int64_t  t_rv_m_us;
    int64_t  t_gyro_m_us;
    /* (fase 15) lo que tarda el BNO085 de la muestra al aviso H_INTN
     * (-delay_uS del SH-2), min y max de la ventana de 1 s, y cuantos
     * informes traian una edad no creible (se usan con la hora de llegada) */
    int32_t  bno_lat_min_us, bno_lat_max_us;
    uint32_t bno_lat_n;
    uint32_t muestra_invalida;
    uint32_t lat_max_arr_us;    /* (fase 15) el maximo de lat desde el arranque (solo flancos nuevos) */
} imu_est_t;

typedef struct {
    float v;            /* tension de bateria en V, o NAN si saturada/error */
    int   mv_pin;
    int   raw_medio, raw_min, raw_max;
    int   n_ok;
    bool  sat_raw, sat_techo, error;
} bat_lectura_t;

/* =================== (FASE 14) Estado del modo equilibrio ================== */
/* Quien escribe cada cosa (para que nadie pise a nadie):
 *  - la tarea del LAZO (nucleo 0) es la duena de todo lo del equilibrio: entra,
 *    sale, cambia ganancias, mide r y e, calcula la ley y los cortes;
 *  - la tarea de la IMU (nucleo 1) solo escribe g_eq_imu (bajo mux_imu);
 *  - el PERRO GUARDIAN (nucleo 1) solo puede poner g_eq a 0 y levantar
 *    g_perro_pend (y bajar los EN);
 *  - la tarea de informe solo LEE (y vacia EQV bajo mux_lazo). */

/* Foto de la IMU para el lazo (26 par. 2). La IMU NO se lee dentro del lazo:
 * el SH-2 no es reentrante (solo lo atiende la tarea de la IMU) y una
 * transaccion SPI se comeria parte de los ~50 us de margen que quedan a 3 ms
 * (CALCULO max 2350 de 2400 us). La tarea de la IMU deja aqui, tras cada
 * vaciado, los angulos y gy YA en ejes del robot y la hora de cada informe;
 * el lazo la copia bajo mux_imu y calcula la edad = ahora - la mas vieja de
 * las dos horas. */
typedef struct {
    float   pitch_gr, roll_gr;  /* ejes del robot (R2): pitch + = morro abajo */
    float   gy;                 /* rad/s, + mientras el morro baja */
    int64_t t_rv_us, t_gyro_us; /* hora de llegada del vector de rotacion y del giroscopo */
    bool    valida;             /* ya ha llegado al menos un vector de rotacion */
    int64_t t_rv_m_us, t_gyro_m_us; /* (fase 15) hora de la MUESTRA de cada uno (la del BNO085) */
    uint32_t lat_us;            /* (fase 15) despertar de la tarea en el vaciado que trajo esta foto */
    float   yaw_gr;             /* (fase 18) yaw del vector de rotacion en ejes del robot (gr, +-180, + = a la izquierda) */
    float   yaw_g_gr;           /* (fase 18) gz integrado desde el arranque (gr, sin envolver; solo giroscopo) */
    float   gz;                 /* (fase 18) rad/s, + mientras gira a su izquierda (visto desde arriba, antihorario) */
} eq_imu_t;
/* Seguimiento de un cambio de rumbo (cabecera R7). Lo escribe SOLO el lazo;
 * al cerrar cada fase copia el registro en GIR_ESC / GIR_SOS (mux_lazo) para
 * la tarea de informe. */
typedef struct {
    volatile int estado;          /* 0 nada; 1 escalon (0-6 s); 2 sostenido (6-36 s) */
    uint32_t k;
    int64_t  t0_us;
    float    t_entrada_s;
    int      off_de, off_a;       /* desfases (gr) antes y despues */
    float    escalon_gr;          /* off_a - off_de */
    float    dir;                 /* sentido del escalon (+1 si es 0) */
    float    t_llega_s;           /* primera vez |e| <= 2 gr (-1 = no llego) */
    float    t_fuera_s;           /* ultima vez |e| > 2 gr en la fase 1 (asentamiento) */
    float    sobrepaso_gr;        /* maximo de dir x e: pasarse de la referencia */
    bool     cruza180;            /* el rumbo ha pasado por +-180 durante el seguimiento */
    float    psi_ant;
    float    e_fin;
    uint32_t n1, sat1, tope1, presu1;          /* fase 1 */
    float    p2_1, pmax_1, umax_1, ugmax_1, dx_max_1;
    uint32_t n2, sat2, presu2;                 /* fase 2 */
    float    e2_sum, e2_sum2, e2_max, p2_2, dx_max_2;
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;
    float    kpsi, kr;
    int      fuente;
} gir_t;
/* (fase 19, cabecera A2-A5) La altura. Quien escribe que:
 *  - teclado: el indice del tiempo de rampa (*) y el modo de la tabla (/),
 *    que son ints (escritura atomica), y la captura del pendulo (7), que es
 *    toda de la tarea de informe (como la prueba u);
 *  - lazo: la rampa (ALR), la postura en vigor, la tabla de theta0, el Kd en
 *    vigor y el seguimiento (ALS); al cerrar cada fase copia ALS en
 *    ALS_CAMBIO / ALS_QUIETO (mux_lazo) para la tarea de informe;
 *  - informe: T y el Kd calculado de cada postura al acabar una captura 7
 *    (floats y flags: escrituras atomicas; el lazo solo los lee al llegar). */
typedef struct {
    int      activo;              /* 1 = las patas se estan moviendo */
    uint32_t k;                   /* rampas desde el arranque */
    int64_t  t0_us;
    float    dur_s;
    int      us0[2], us1[2];      /* us de salida y de llegada de cada pata */
    int      de, a;               /* postura de salida (-1 = intermedia) y de llegada */
    float    lambda;              /* 0..1 */
    int      llego;               /* 1 SOLO en la pasada en que acaba (la consume la ley) */
    int      en_eq;               /* empezo con el equilibrio mandando */
} alt_rampa_t;
/* Seguimiento de un cambio (o de un quieto con =). Lo escribe SOLO el lazo. */
typedef struct {
    volatile int estado;          /* 0 nada; 1 rampa; 2 tras la rampa (5 s); 3 quieto (30 s) */
    uint32_t k;
    int      tipo;                /* 0 cambio de postura; 1 quieto sin cambio (tecla =) */
    int      de, a;               /* posturas (-1 = intermedia) */
    int      modo_tabla;
    float    dur_rampa_s;
    int64_t  t0_us, t_fin_us, t_q0_us;
    float    t_entrada_s;
    float    th0_antes, th0_desp, kd_antes, kd_desp;   /* base de theta0 (con el integrador) y Kd */
    float    salto_gr;            /* escalon de theta0 aplicado al llegar (SALTO) */
    bool     salto;
    float    err_max_r, err_max_t;   /* |err| maximo en la rampa y despues (gr) */
    float    t_fuera_s;           /* ultima vez |err| > 2 gr, desde el final de la rampa (-1 = nunca) */
    float    pitch_ini, pitch_fin;
    float    roll_ini, roll_min, roll_max, droll_max, roll_fin;
    float    u_max, dx_max_1, dx_fin;
    uint32_t n1, sat1;
    uint32_t n3, sat3;            /* quieto */
    float    e3_sum2, e3_max, dx3_max, dx3_sum2, roll3_sum;
    float    dur_q_s;
    bool     interrumpido;
    uint8_t  motivo_fin;          /* EQM_* o 253 = otra postura */
} alt_seg_t;

/* ---- (fase 17, G1) ensayo de arranque. Lo arranca aplicar_orden (tarea del
 * lazo) y lo lleva arr_pasada() en la misma tarea; la de informe lee los
 * resultados al llegar cada aviso, dentro de mux_lazo. ---- */
typedef struct {
    int8_t  sentido;              /* +1 adelante, -1 atras */
    float   u_arr;                /* V a la que arranco (-1 = no arranco hasta ARR_UQ_MAX_V) */
    float   t_arr_s;              /* s desde el principio de la rampa hasta que arranco */
    float   u_par;                /* V a la que se paro al bajar (-1 = no aplica) */
    float   ruido_w;              /* |wrel| maximo en el segundo a 0 V de antes (rad/s) */
    float   giro_gr;              /* giro total de la rampa (grados, + adelante) */
} arr_rampa_t;
typedef struct {
    volatile int activo;          /* 1 = serie en marcha */
    int      objetivo;            /* ARR_OBJ_FOC1 / FOC2 / LAS_DOS */
    int      k;                   /* rampa en curso (0..ARR_N-1) */
    int      fase;                /* 0 reposo a 0 V, 1 sube, 2 baja */
    int      pasos;               /* escalones: u = pasos x ARR_PASO_V */
    int64_t  t_fase_us, t_paso_us, t_rampa_us;
    float    a_serie, a_rampa, a_mitad;   /* angulos (rad, + adelante) */
    bool     mitad_ok;
    float    ruido;
    uint8_t  motivo_fin;          /* 0 completa, 1 ESPACIO o corte, 2 recorrido */
    float    giro_serie_gr;       /* recorrido al acabar (grados) */
    arr_rampa_t r[ARR_N];
} arr_t;

/* Ventana de las lineas EQ (cada 100 ms, como VENT pero propia) y acumulado
 * de la sesion (para EQ FIN). Las escribe el lazo al final de cada pasada en
 * equilibrio, dentro de mux_lazo; la de informe copia y vacia EQV. */
typedef struct {
    uint32_t n;                                    /* pasadas en equilibrio */
    float    err_min, err_max, err_sum, err_sum2;  /* pitch - theta0 (grados) */
    float    gy_min, gy_max, gy_sum, gy_sum2;      /* rad/s */
    float    u_min, u_max, u_sum, u_sum2;          /* u ya recortado (V) */
    uint32_t n_sat;                                /* pasadas con |u_avance| >= 0,98 x 2,8 V */
    float    ws_sum;                               /* rueda respecto al suelo (rad/s) */
    float    av[2];                                /* avance de cada rueda en la ULTIMA pasada (grados, + adelante) */
    float    av_max[2];                            /* |avance| maximo (grados) */
    uint32_t cruces;                               /* cruces por cero del error con histeresis */
    uint32_t edad_max_us;                          /* edad maxima de la foto de la IMU */
    uint32_t dt_max, calc_max;                     /* us */
    float    techo;                                /* techo en la ULTIMA pasada (V) */
    uint32_t muestra_max_us;                       /* (fase 15) edad maxima de la MUESTRA (fusion incluida) */
    uint32_t lat_max_us;                           /* (fase 15) despertar maximo de la tarea de la IMU */
    float    x_cm, xref_cm;                        /* (fase 16) posicion y referencia en la ULTIMA pasada */
    float    dx_max_cm, dx_sum2;                   /* (fase 16) |x - x_ref| maximo y suma de cuadrados */
    uint32_t n_th0_tope;                           /* (fase 16) pasadas con theta0 en su tope de 8 gr */
    float    uc_sum;                               /* (fase 17) suma de u_comp (V) */
    uint32_t n_comp;                               /* (fase 17) pasadas con la compensacion empujando (signo != 0) */
    uint32_t comp_cambios;                         /* (fase 17) cambios del signo de la compensacion (0 -> +-1, +1 <-> -1) */
    float    psi, ref, e_psi;                      /* (fase 18) rumbo, referencia y error en la ULTIMA pasada (gr) */
    float    e_psi_max, e_psi_sum2;                /* (fase 18) |error de rumbo| maximo y suma de cuadrados */
    float    ug_min, ug_max, ug_sum2;              /* (fase 18) u_giro (V) */
    uint32_t n_gtope, n_gpresu;                    /* (fase 18) pasadas con el giro en su tope / recortado por el presupuesto */
} eqv_t;

/* Lo que imprime EQ FIN: copia de EQS al cerrar, con el motivo y las
 * ganancias en vigor. La escribe el lazo (mux_lazo) y la lee el informe. */
typedef struct {
    eqv_t   s;
    uint8_t motivo;
    float   dur_s;
    float   kp, kd, kv, th0;
    int     pos_on, pos_signo;    /* (fase 16) termino de posicion al cerrar */
    float   pos_kx, pos_kxd, pos_th0_base;
    int     comp_on, vel10;       /* (fase 17) configuracion al cerrar */
    float   uf;
    int     giro_on, giro_fuente; /* (fase 18) rumbo al cerrar */
    float   kpsi, kr;
} eqfin_t;

/* Teclas r y e: las mide el lazo (sin bloquearse) y la de informe imprime el
 * resultado al llegar el aviso. Entre el aviso y otra pulsacion de la misma
 * tecla nadie las cambia. */
typedef struct {
    int      activo;
    int64_t  t0_us;
    float    a0[2];               /* angulo del encoder al pulsar r (rad, sin el sentido) */
    int      dir[2];              /* sentido del encoder de la NVS (+1 / -1) */
    float    d_gr[2];             /* giro de cada rueda en el sentido del eje del motor (grados) */
    int      ok;
    float    cociente;            /* |d1| / |d2| */
    const char *motivo;
} eq_r_t;

typedef struct {
    int      activo;
    int64_t  t0_us;
    int64_t  ult_t_rv;            /* hora del ultimo informe contado (solo cuenta los NUEVOS) */
    uint32_t n;
    float    ref, s, s2;          /* sumas respecto a la primera muestra (precision en float) */
    float    media, desv;
    int      ok;
    const char *motivo;
    /* (fase 19, cabecera A3) toma de theta0 EN EQUILIBRIO: no cambia nada, mide */
    int      en_eq;               /* 1 = toma en equilibrio (va a la tabla de la postura) */
    int      post;                /* la postura de la toma */
    float    th0_s, roll_s;       /* sumas del theta0 en vigor (base + termino) y del roll */
    uint32_t n_lazo;              /* pasadas sumadas para th0_s / roll_s */
    float    th0_media, roll_media, tabla_media;
    int      tabla_n;
} eq_e_t;

/* (fase 15) Pulso de par (tecla T). Quien escribe que:
 *  - estado 0 = libre: el lazo puede empezar un pulso (ORD_EQ_PULSO);
 *  - estado 1 = grabando: SOLO el lazo escribe (suma el pulso los primeros
 *    150 ms y graba t y err de cada pasada durante 4 s);
 *  - estado 2 = listo: el lazo ya no toca nada; la tarea de informe lo
 *    analiza, imprime la linea EQ T y lo devuelve a 0.
 * Los cambios de estado van bajo mux_lazo (hacen de barrera entre nucleos). */
typedef struct {
    volatile int estado;
    uint32_t k;                   /* numero de pulso desde el arranque */
    int64_t  t0_us;               /* hora del disparo */
    float    amp;                 /* V sumados a u (con su signo) */
    float    t_entrada_s;         /* s desde la entrada (el campo t de las lineas EQ n) */
    uint32_t n;                   /* pasadas grabadas */
    uint32_t t_us[EQ_PULSO_N];    /* us desde el disparo */
    float    err[EQ_PULSO_N];     /* pitch - theta0 (gr) en cada pasada */
    float    u_max;               /* |u| maximo ya recortado (V) */
    uint32_t n_sat;               /* pasadas con u en el techo */
    float    th0_ini;             /* theta0 al disparar (el automatico lo mueve) */
    bool     interrumpido;        /* la tirada acabo (q, ESPACIO o corte) antes de los 4 s */
    uint8_t  motivo_fin;          /* EQM_* si se interrumpio */
    float    kp, kd, kv, trim;    /* ganancias en vigor al disparar */
    int      imu_hz;              /* tasa de la IMU en vigor */
} eq_pulso_t;

/* (fase 16) Seguimiento de la posicion tras un escalon E o un pulso T. Mismo
 * reparto que PUL: estado 0 libre, 1 midiendo (SOLO el lazo escribe), 2 listo
 * (la tarea de informe imprime la linea EQ POS y lo devuelve a 0). No graba
 * muestras: el lazo va llevando los maximos y los tiempos en cada pasada. */
typedef struct {
    volatile int estado;
    uint32_t k;                   /* numero de seguimiento desde el arranque */
    int      tipo;                /* 0 escalon E, 1 pulso T */
    uint32_t pulso_k;             /* el numero del pulso T (tipo 1) */
    int64_t  t0_us;
    float    t_entrada_s;         /* s desde la entrada (el campo t de EQ n) */
    float    x0_cm, xref_cm;      /* x al empezar y la referencia que se sigue */
    float    dir;                 /* signo de (x_ref - x0) en un escalon (+1 / -1) */
    float    t_llega_s;           /* escalon: primera vez con |x - x_ref| <= 1 cm (-1 = aun no) */
    float    sobrepaso_cm;        /* escalon: lo que se pasa de x_ref en el sentido del escalon (>= 0) */
    float    dx_max_cm;           /* |x - x_ref| maximo en toda la ventana */
    float    t_dx_max_s;
    float    dx_tras_cm;          /* escalon: |x - x_ref| maximo desde que llega */
    float    t_fuera_s;           /* ultima vez con |x - x_ref| > 2 cm (-1 = nunca) */
    float    dx_fin_cm;           /* x - x_ref en la ultima pasada */
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;          /* EQM_* o 255 = cambio de modo / de referencia */
    float    kx, kxd;             /* en vigor al empezar */
    int      signo, pos_on;
} eq_seg_t;

/* Suma una pasada a una ventana (EQV o EQS). Dentro de mux_lazo. */
typedef struct {
    bool     hecha;               /* la ley ha corrido en esta pasada */
    float    err_gr, gy, u, ws, techo;
    float    av_gr[2];
    bool     sat, cruce;
    uint32_t edad_us;
    uint32_t muestra_us;          /* (fase 15) edad de la muestra (la mas vieja de pitch y gy) */
    uint32_t lat_us;              /* (fase 15) despertar de la tarea de la IMU */
    float    x_cm, xref_cm;       /* (fase 16) posicion y referencia */
    bool     th0_tope;            /* (fase 16) theta0 en su tope de 8 gr */
    float    ucomp;               /* (fase 17) u_comp de esta pasada (V) */
    bool     comp_activa;         /* (fase 17) la compensacion empuja (O encendida y signo != 0) */
    bool     comp_cambio;         /* (fase 17) el signo de la compensacion ha cambiado a +-1 */
    float    psi, ref, e_psi, gz, ug;   /* (fase 18) rumbo, referencia, error (gr), gz (rad/s), u_giro (V) */
    bool     g_tope, g_presu;     /* (fase 18) giro en su tope de 0,8 V / recortado por el presupuesto */
} eq_pasada_t;

/* (robot) Angulos y velocidades EN LOS EJES DEL ROBOT (x delante, y izquierda,
 * z arriba; R2 de la cabecera), en grados y rad/s.
 *
 * 1) Angulos de Euler Z-Y-X del cuaternion, en los ejes del sensor (formula
 *    estandar, escrita aqui y NO con q_to_ypr() del componente: su prototipo
 *    en euler.h:31 declara (pRoll, pPitch, pYaw), su euler.c:61 escribe
 *    (pYaw, pPitch, pRoll), y su "pitch" (euler.c:68-71) es asin(2(j k + r i)),
 *    un giro alrededor de X, no de Y):
 *      roll_s  = atan2(2(w i + j k), 1 - 2(i^2 + j^2))   giro alrededor de X
 *      pitch_s = asin (2(w j - k i))                      giro alrededor de Y
 *      yaw_s   = atan2(2(w k + i j), 1 - 2(j^2 + k^2))   giro alrededor de Z
 * 2) Giro del montaje alrededor de Z, IMU_GIRO_MONTAJE_GRADOS = a: los ejes
 *    del robot son los del sensor girados a grados (R_mundo_robot =
 *    R_mundo_sensor * Rz(a)). Se aplica EXACTO sobre el cuaternion antes de
 *    sacar los angulos: q_robot = q_sensor (x) (cos(a/2), 0, 0, sin(a/2)).
 *    Un vector medido por el sensor pasa al robot como v_r = Rz(a)^T v_s:
 *      gx_r =  cos(a) gx_s + sin(a) gy_s
 *      gy_r = -sin(a) gx_s + cos(a) gy_s,   gz_r = gz_s
 *    Con a = 180 esto es exactamente lo de la cabecera vieja (pitch = -pitch,
 *    roll = -roll, gx e gy con el signo cambiado, yaw + 180). Con a = -90
 *    (lo MEDIDO, ver la definicion): delante = -Y del sensor, izquierda = +X,
 *    gx_r = -gy_s, gy_r = +gx_s. Comprobado con un modelo en Python antes de
 *    escribirlo: con a = 180 el modelo reproduce lo que salio en el banco
 *    (morro abajo -> roll; ladeado -> pitch) y con a = -90 da los signos del
 *    convenio.
 * Con estos ejes: morro abajo = pitch positivo; ladeado a la izquierda (lado
 * izquierdo abajo) = roll negativo. Devuelve false si aun no hay datos. */
typedef struct { float pitch, roll, yaw, gx, gy, gz; int64_t t_rv_us, t_gyro_us, t_rv_m_us, t_gyro_m_us;
                 float yaw_g, rv_acc; int rv_cal; } imu_robot_t;   /* (fase 18) yaw_g (gr), rv_acc (gr), rv_cal (0-3) */

typedef enum { MD_VENTANA, MD_COMPROBAR, MD_PREPARAR, MD_ESPERA, MD_MOTORES, MD_ENTRAR, MD_QUIETO,
               MD_CONDUCE, MD_ALTURA, MD_CORTADO, MD_ABORTADO, MD_MANUAL, MD_N } md_est_t;

typedef struct {
    float t0_s, dur_s, tope, v_media, x_cm, psi_gr, u_media, u_max, dx_max;
    uint32_t n, n_v, n_sat;
    float v_suma, u_suma, x0;
} md_tramo_t;

#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "vega_config.h"
#include "vega_tipos.h"


/* (fase 21) EL ESTADO COMPARTIDO entre modulos: las variables que antes eran globales de
 * main.cpp y que leen o escriben DOS o mas modulos. Cada campo es la declaracion original
 * (mismo tipo, mismo volatile, mismo valor inicial, mismo comentario) sin 'static' y sin el
 * prefijo g_; en el codigo, g_x pasa a ser E->x. Hay UNA sola instancia (s_estado, en
 * main.cpp) y cada modulo recibe su direccion en vega_X_iniciar(). Las variables que usa un
 * solo modulo siguen siendo 'static' dentro de ese modulo. Los comentarios de los campos
 * conservan los nombres viejos (g_...): se revisan en la fase 22. */
typedef struct vega_estado {
    float         lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
    volatile bool lut_on[2] = { false, false };
    volatile bool lut_crudo = false;    /* true = leer SIN corregir (mientras se mide) */

    servo_est_t SERVO_EST[2];       /* lo ESCRIBE el lazo (ordenes) y lo
                                            * lee/escribe el tick de control de los
                                            * servos (tarea de informe): son
                                            * palabras de 32 bits, atomicas en el
                                            * Xtensa, y un valor viejo dura un tick
                                            * de 10 ms. */
    bool        ledc_ok = false;

    volatile int  estado = EST_REPOSO;
    volatile int  escalon = ESCALON_ARRANQUE;
    volatile int  p_idx = P_VEL_INICIAL;
    volatile int  periodo = PERIODO_INICIAL;   /* indice en PERIODO_MS */
    volatile int  obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
    volatile int  pico_queda_s = 0;
    volatile uint32_t cortes = 0;
    volatile int  ensayo = 0;                  /* 1 = ensayo de 10 min en marcha */
    volatile int64_t ensayo_fin_us = 0;
    prod_t PROD[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };
    cal_t CAL[2] = { { 0, 0, 0, 0.0f, 0 }, { 0, 0, 0, 0.0f, 0 } };
    float LIN[2][LIN_TRAMOS];        /* grados de eje medidos en cada tramo (con signo) */

    nvs_prod_t        prod_nvs;               /* lo leido (o recien grabado y releido) */
    volatile bool     prod_ok = false;        /* hay datos de produccion validos */
    const char       *prod_motivo = "sin leer";
    uint32_t          arranques = 0;          /* contador de arranques (este incluido) */
    int               apagado_en_marcha = -1; /* como acabo el arranque anterior: -1 ?, 0 parado, 1 en marcha */
    bloqueo_t        BLQ;
    volatile int     bloqueo = 0;             /* copia rapida de BLQ.activo */
    uint32_t         bloqueos = 0;            /* ensayos de bloqueo hechos */

    QueueHandle_t q_orden = NULL;
    QueueHandle_t q_aviso = NULL;

    portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
    vent_t VENT;                    /* ventana en curso */
    acum_t AC[N_PERIODOS] = {
        { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
        { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    };
    portMUX_TYPE mux_imu = portMUX_INITIALIZER_UNLOCKED;
    imu_est_t IMU;
    volatile bool imu_lista = false;
    /* (fase 15) tasa de la IMU: la tecla H escribe la PEDIDA (indice en
     * IMU_HZ_ESC) y despierta a la tarea de la IMU, que es la unica que habla con
     * el SH-2; cuando la ha aplicado, escribe la APLICADA. Las lineas imprimen la
     * aplicada. */
    volatile int imu_hz_pedida = IMU_HZ_INICIAL;
    volatile int imu_hz_aplicada = IMU_HZ_INICIAL;

    /* ------------------------------- Vigilante ------------------------------- */
    volatile int      vigilante = 1;
    volatile uint32_t vig_tandas = 0;      /* rondas hechas */
    volatile uint32_t vig_0x36[2] = { 0, 0 };

    /* ------------------------------- Teclado --------------------------------- */
    bool     teclado_ok = false;

    /* ---------------------------- Contadores del banco ----------------------- */
    uint32_t pasadas_total = 0;

    volatile bool  md_modo = false;     /* true = modo mando (fuera de MANUAL y de la ventana) */
    volatile float md_v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
    volatile float md_w_obj = 0.0f;     /* gr/s que pide el stick */
    volatile float md_v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
    volatile float md_w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
    volatile float md_dx_cm = 0.0f;     /* x - x_ref de la ultima pasada */
    volatile float md_epsi_gr = 0.0f;   /* error de rumbo de la ultima pasada */
    volatile float md_u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */

    volatile int   eq = 0;                     /* 1 = la ley de equilibrio manda los motores */
    volatile int   eq_kp_idx = EQ_KP_INICIAL;  /* indices en las escaleras (26 par. 4) */
    volatile int   eq_kv_idx = EQ_KV_INICIAL;
    volatile float eq_th0_gr = 0.0f;           /* theta0 = punto de equilibrio (tecla e), grados;
                                                         * en equilibrio lo corrige el theta0 automatico */
    volatile float eq_th0_ref = 0.0f;          /* el theta0 de la ultima e aceptada (el automatico no se aleja mas de 5 gr) */
    volatile int   eq_trim_idx = EQ_TRIM_INICIAL;  /* theta0 automatico (tecla A) */
    volatile bool  eq_giro_on = true;          /* sujecion de rumbo (tecla G) */
    /* (fase 18, cabecera R3-R7) Rumbo mandado. Quien escribe que:
     *  - teclado: los indices de Kpsi / Kr, la fuente (fuera del equilibrio), el
     *    desfase pedido y el CONTADOR de peticiones (no pierde pulsaciones);
     *  - lazo: todo lo demas (rumbo de entrada, desfase en vigor, seguimiento). */
    volatile int   giro_kpsi_idx = EQ_KPSI_INICIAL;
    volatile int   giro_kr_idx = EQ_KR_INICIAL;
    volatile int   giro_fuente = GIRO_FUENTE_GIRO;   /* (29/10/2026) arranca en el GIROSCOPO: Bloques 1-2 del
                                                         * log 261029-111158, el yaw con magnetometro se movio 39 gr
                                                         * solo tras un giro de 90 (calidad 0 -> 3) */
    volatile int   giro_off_pedido = 0;        /* gr respecto al rumbo de entrada: 0, +-15, +-45 */
    volatile uint32_t giro_off_pide = 0;       /* pulsaciones de 0 3 4 5 6 */
    int            s_giro_fuente = GIRO_FUENTE_GIRO; /* SOLO el lazo: la de esta sesion (se fija al entrar) */
    volatile float giro_psi0_gr = 0.0f;        /* copias para las lineas */
    volatile float giro_ref_gr = 0.0f;
    volatile int   giro_off_de = 0;            /* desfase anterior (linea del cambio) */
    volatile char  giro_tecla = '0';          /* la ultima tecla de rumbo (para el texto de un rechazo) */
    gir_t GIR;
    gir_t GIR_ESC;
    gir_t GIR_SOS;
    alt_rampa_t ALR;                              /* SOLO el lazo */
    volatile int   alt_rampa_activa = 0;        /* copia de ALR.activo para las otras tareas */
    volatile float alt_lambda = 0.0f;           /* copia de ALR.lambda (lineas) */
    volatile int   alt_post = -1;               /* postura en la que estan las patas (-1 = intermedia o sueltas) */
    volatile int   alt_rampa_idx = ALT_RAMPA_INICIAL;   /* tecla * */
    volatile int   alt_tabla_modo = ALT_TABLA_INICIAL;  /* tecla / */
    /* Tabla de arranque = la MEDIDA del banco del 29/10/2026 (volcados 261029-195227 / -200020):
     * theta0 = media de las tomas e en equilibrio aceptadas (3 / 3 / 2) y Kd = el que paso los
     * 30 s y los cambios (BAJA 2,76 = 3,0 x 0,675/0,735 de la ultima captura; ALTA 3,00 tras D,
     * la vibracion no bajo con el). Las tomas e nuevas se promedian con estas. */
    volatile float alt_th0[ALT_N] = { 8.62f, 6.77f, 6.60f };  /* theta0 medido en equilibrio (gr): media de las tomas */
    volatile int   alt_th0_n[ALT_N] = { 3, 3, 2 };          /* tomas e (las del banco + las de este arranque) */
    volatile float alt_kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
    volatile int   alt_kd_ok[ALT_N] = { 1, 1, 1 };          /* las tres medidas en el banco */
    volatile int   alt_kd_mano[ALT_N] = { 1, 0, 1 };        /* 1 = fijo (banco o d/D): la tecla 7 no lo pisa */
    volatile float eq_kd_v = ALT_KD_REF;        /* (fase 19) Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
    volatile int   alt_e_post = -1;             /* postura de la toma e en equilibrio en curso */
    volatile bool  pend_activa = false;         /* captura del pendulo (tecla 7) en marcha: la escribe la tarea de informe */
    alt_seg_t ALS;
    alt_seg_t ALS_CAMBIO;
    alt_seg_t ALS_QUIETO;
    /* La ultima tabla aplicada (aviso AV_ALT_TABLA): lo escribe el lazo */
    volatile float alt_av_th0_de = 0.0f, alt_av_th0_a = 0.0f, alt_av_kd_de = 0.0f, alt_av_kd_a = 0.0f;
    volatile int   alt_av_post = -1, alt_av_th0_ok = 0, alt_av_kd_ok = 0;
    /* (fase 16) Termino de posicion. Quien escribe que:
     *  - teclado: g_pos_pedido (el estado que se quiere, tecla X), los indices de
     *    Kx / Kxd y el signo (S, solo fuera del equilibrio), y los CONTADORES de
     *    peticiones de R y E (un contador no pierde pulsaciones);
     *  - lazo: todo lo demas (g_pos_on, theta0_base, x_ref, la x de cada pasada).
     *    El lazo aplica las peticiones al principio de su pasada en equilibrio,
     *    que es donde sabe la x. */
    volatile int   pos_pedido = 1;             /* 1 = el alumno quiere el termino explicito (tecla X). (fase 18) arranca
                                                         * ENCENDIDO con Kx 0,40: DECIDIDO 28/10/2026 (alumno) */
    volatile int   pos_on = 0;                 /* 1 = el termino manda en esta sesion (lo pone el lazo) */
    volatile int   pos_kx_idx = EQ_KX_INICIAL;
    volatile int   pos_kxd_idx = EQ_KXD_INICIAL;
    volatile int   pos_signo = EQ_POS_SIGNO_INICIAL;
    volatile uint32_t pos_ref_pide = 0;        /* pulsaciones de R */
    volatile uint32_t pos_esc_pide = 0;        /* pulsaciones de E */
    volatile float pos_th0_base = 0.0f;        /* theta0_base (gr) */
    volatile float pos_xref_cm = 0.0f;         /* x_ref (cm) */
    volatile float pos_x_cm = 0.0f;            /* x de la ultima pasada (cm) */
    float          s_pos_v_filt_cms;             /* SOLO el lazo: v filtrada (EQ_POS_TAU_V_S) */
    float          s_pos_int_gr;                 /* SOLO el lazo: integrador lento sobre theta0_base */
    volatile float pos_aviso_x_cm = 0.0f;      /* x en el momento del ultimo aviso AV_EQ_POS_* */
    volatile bool  eq_th0_ok = false;          /* theta0 aceptado EN ESTE ARRANQUE (no se guarda) */
    volatile int   eq_signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };  /* signo "adelante" de cada rueda: los medidos (commit 2); una r aceptada los sustituye */
    volatile int64_t eq_t0_us = 0;             /* hora de la entrada (la rampa y el campo t) */

    /* ---- (fase 17) compensacion de la friccion (G2), estimador (G3) y x con
     * el giro del cuerpo (G4). El teclado solo cambia estos tres valores (int y
     * float alineado: escritura atomica); el resto es SOLO del lazo. ---- */
    volatile int   f17_comp_on = 1;            /* tecla O: compensacion. (fase 18) arranca ENCENDIDA: DECIDIDO 28/10/2026 (alumno) */
    volatile float f17_uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
    volatile int   f17_vel10 = 0;              /* tecla W: 1 = wrel del termino Kv por dx/dt de 10 pasadas */
    volatile int   f17_uf_auto = 0;            /* 1 = U_f la ha puesto una serie ARR (para la linea) */
    arr_t ARR;
    volatile int arr_obj = ARR_OBJ_FOC1;       /* tecla Z: lo que ensayara la siguiente M */
    volatile uint32_t perro_disparos = 0;      /* cortes del perro desde el arranque (lo imprime el informe) */
    eqv_t EQV;                                  /* ventana de la linea EQ (mux_lazo) */
    eqfin_t EQF;
    eq_r_t EQR;
    eq_e_t EQE;
    eq_pulso_t PUL;
    volatile int pulso_idx = EQ_PULSO_INICIAL;  /* tecla U */
    eq_seg_t SEG;
    float LUTM_MAX[2] = { 0, 0 };    /* error maximo medido (rad) */
    int   LUTM_VACIOS[2] = { 0, 0 }; /* trozos sin muestras (tendria que ser 0) */
    float LUTM_VUELTA[2] = { 0, 0 }; /* recorrido del encoder en la ida (rad) */

    volatile int64_t md_t_app_fin = 0;   /* hora de 'app_main termina' (empieza la ventana) */
    volatile bool    md_ble_on = false;  /* se ha creado la tarea BLE */
    uint32_t md_anomalos = 0;            /* reinicios anomalos seguidos (guardian de la RTC) */

} vega_estado_t;

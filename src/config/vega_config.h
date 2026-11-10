#pragma once
/*
 * VEGA · vega_config.h — los numeros del programa
 *
 * Todas las constantes que deciden como se comporta el robot: tensiones, ganancias, posturas,
 * cortes de seguridad, tiempos y tareas. Cambiar un numero aqui cambia el robot; por eso cada
 * uno dice de donde sale (medido, datasheet, decision) cuando no es evidente.
 * Los pines y perifericos de la placa estan aparte, en vega_pines.h.
 *
 * Convenio de nombres:
 *   - el sufijo es la unidad: _MS milisegundos, _US microsegundos, _S segundos, _V voltios,
 *     _GR grados, _RAD radianes, _RAD_S rad/s, _CM centimetros, _M metros, _HZ hercios;
 *   - un array de valores (EQ_KP[], UQ_ESCALON[]...) es una escala que se recorre con teclas;
 *     su _INICIAL es el indice con el que arranca y su N_ cuantos valores tiene;
 *   - los prefijos dicen a que parte pertenecen: EQ_ equilibrio, ALT_ altura, ARR_ ensayo de
 *     arranque, F17_ friccion, MANDO_ mando, AUTO_ arranque autonomo, PEND_ pendulo.
 *
 * Indice:
 *    1. Unidades y conversiones          11. Rumbo (giro mandado)
 *    2. Motores y drivers                12. Patas: servos
 *    3. Cortes de seguridad de motores   13. Altura: posturas y rampas
 *    4. Lazo de control (periodo)        14. Mando
 *    5. IMU                              15. Arranque autonomo
 *    6. Bateria                          16. Consola, teclado e informes
 *    7. Encoders                         17. NVS (datos guardados en la flash)
 *    8. Equilibrio: ley y ganancias      18. Calibraciones
 *    9. Equilibrio: entrada y cortes     19. Ensayos de banco
 *   10. Quedarse quieto (posicion)       20. Tareas y colas
 */
#include <math.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"


/* ======================================================================================
 * 1. Unidades y conversiones
 * ====================================================================================== */

static constexpr auto US_POR_S        = 1e6f;  /* microsegundos en un segundo */
static constexpr auto US_POR_S_ENTERO       = 1000000;  /* us en un segundo, para cuentas enteras (US_POR_S es float) */
static constexpr auto CM_POR_M        = 100.0f;  /* centimetros en un metro */
static constexpr auto RAD_A_GRADOS       = (180.0f / (float)M_PI);
static constexpr auto MEDIA_VUELTA_GR = 180.0f;  /* grados */
static constexpr auto VUELTA_GR       = 360.0f;  /* grados */
static constexpr auto EDAD_TOPE_US    = 0x7FFFFFFF;  /* tope de una edad en us (cabe en uint32) */


/* ======================================================================================
 * 2. Motores y drivers
 *    Motores gimbal de 11 pares de polos, controlados por tension (Uq) con SimpleFOC.
 *    Uq es la amplitud de la tension que se le pone al motor: mas Uq, mas par.
 * ====================================================================================== */

static constexpr auto PARES_POLOS        = 11;
static constexpr auto V_ALIM_DECLARADA   = 12.6f;
static constexpr auto UQ_MAX_V           = 4.2f;         /* 1,5 A de pico x 2,8 ohm */
static constexpr auto V_LIMITE_DRIVER    = (2.0f * UQ_MAX_V);   /* 8,4 V: senoidal sin recorte hasta 4,2 V */
static constexpr auto R_FASE_OHM         = 2.8f;         /* 5,6 ohm fase-fase / 2 */
static constexpr auto POTENCIA_FACTOR_DQ      = 1.5f;  /* P = 3/2 Uq^2 / R */

/* Tension para alinear el sensor en initFOC (normal y durante la calibracion c) */
static constexpr auto V_ALINEACION       = 2.0f;
static constexpr auto V_ALINEACION_CAL   = 2.8f;

/* Techo de Uq seleccionable con + / -: 2,0 / 2,8 / 4,2 V. El de 4,2 V es de pico: solo T_PICO_MS */
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
static constexpr auto N_ESCALONES        = 3;
static constexpr auto ESCALON_ARRANQUE   = 1;            /* 2,8 V = 1,0 A continuos */
static constexpr auto ESCALON_CONTINUO   = 1;
static constexpr auto T_PICO_MS          = 10000;

/* Ganancias de los lazos de velocidad y angulo de la libreria (fuera del equilibrio) */
static const float P_VEL_ESCALON[] = { 0.9f, 0.6f, 0.4f, 0.25f, 0.15f };
static constexpr auto N_P_VEL            = 5;
static constexpr auto P_VEL_INICIAL      = 4;
static constexpr auto I_VEL              = 2.2f;
static constexpr auto TF_VEL_S           = 0.05f;
static constexpr auto P_ANG              = 15.5f;
static constexpr auto D_ANG              = 0.05f;
static constexpr auto VEL_LIMITE_RAD_S   = 10.0f;

/* Cero electrico y sentido medidos con initFOC en la fase 10 (solo los usa la tecla n para grabarlos) */
static const float  CERO_MEDIDO_FASE10[2]    = { 2.1936f, 1.1167f };
static const int8_t SENTIDO_MEDIDO_FASE10[2] = { -1, -1 };


/* ======================================================================================
 * 3. Cortes de seguridad de los motores (fuera del equilibrio; los del equilibrio, en 9)
 * ====================================================================================== */

static constexpr auto CORTE_ERR_RAD      = (40.0f * (float)M_PI / 180.0f);
static constexpr auto CORTE_ERR_BLOQUEO_RAD = ((float)M_PI);
static constexpr auto CORTE_VEL_RAD_S    = 20.0f;
static constexpr auto CORTE_VEL_MS       = 100;
static constexpr auto CORTE_I2C_SEGUIDAS = 5;
static constexpr auto CORTE_PASADA_US    = 20000;        /* 20 ms: el lazo bloqueado (el tope real del I2C es 200 ms) */


/* ======================================================================================
 * 4. Lazo de control: periodo de la vuelta
 * ====================================================================================== */

/* Periodos seleccionables con t (ms); arranca en 3 ms */
static const int PERIODO_MS[] = { 1, 2, 3, 5 };
static constexpr auto N_PERIODOS         = 4;
static constexpr auto PERIODO_INICIAL    = 2;            /* 3 ms: decision */
/* Las vueltas cuyo calculo pasa del 80 % del periodo se cuentan aparte (porcentaje en el resumen) */
static constexpr auto MARGEN_CABE        = 0.8f;
/* Una orden que tarda mas que esto reinicia la medida del periodo */
static constexpr auto ORDEN_LARGA_US          = 5000;  /* una orden que tarda mas reinicia la medida del periodo */


/* ======================================================================================
 * 5. IMU (BNO085)
 * ====================================================================================== */

/* Giro de la IMU sobre el eje Z respecto al robot (medido en el banco: delante = -Y del sensor) */
static constexpr auto IMU_GIRO_MONTAJE_GRADOS  = (-90);
static constexpr auto IMU_GYRO_PERIOD_US = (10000);     /* giroscopo calibrado a 100 Hz */
static constexpr auto IMU_RV_PERIOD_US = (10000);       /* vector de rotacion a 100 Hz */
/* Tasas seleccionables con H (Hz) */
static const int IMU_HZ_ESC[] = { 100, 200, 400 };
static constexpr auto IMU_N_HZ           = 3;
static constexpr auto IMU_HZ_INICIAL     = 0;            /* 100 Hz al encender */
/* Si la hora que trae una muestra es mas vieja que esto, no se cree: se usa la de llegada (muestra invalida) */
static constexpr auto IMU_EDAD_MUESTRA_MAX_US = 200000;
static constexpr auto IMU_ESPERA_PRIMER_US = (5000000); /* 5 s para el primer informe */
/* Duracion de la prueba de signos (tecla u) */
static constexpr auto IMU_CAPTURA_MS   = 3000;
static constexpr auto PITCH_CENTINELA_GR      = 999.0f;  /* valor inicial de los minimos/maximos */


/* ======================================================================================
 * 6. Bateria (divisor de tension al ADC)
 * ====================================================================================== */

/* Tension de bateria = tension del pin x BAT_RATIO (relacion del divisor, ajustada en la fase 4) */
static constexpr auto BAT_RATIO       = 4.0215f;
static constexpr auto ADC_MUESTRAS    = 32;
static constexpr auto ADC_RAW_MAX     = 4095;
/* Por encima de 3100 mV en el pin el ADC no es fiable (datasheet del ESP32-S3): 12,5 V de bateria */
static constexpr auto ADC_TECHO_MV    = 3100;
static constexpr auto AVISO_BAT_V        = 10.5f;        /* umbral de aviso del plan */


/* ======================================================================================
 * 7. Encoders (AS5600) y vigilante I2C
 * ====================================================================================== */

static constexpr auto AS5600_PASOS_VUELTA     = 4096.0f;  /* cuentas del AS5600 por vuelta */
static constexpr auto I2C_CLK_HZ              = 400 * 1000;  /* reloj del bus I2C de los encoders */
/* Trozos de la tabla de correccion del encoder (una vuelta mecanica) */
static constexpr auto LUT_N              = 64;
/* Fuera del lazo, los encoders se leen cada 10 pasadas */
static constexpr auto PASADAS_ENC_OTRO   = 10;           /* fuera del lazo, los dos encoders cada 10 ms */
/* Vigilante (tecla z): cada cuanto pregunta a los dos encoders y cuanto espera la respuesta */
static constexpr auto VIGILANTE_MS       = 5000;
static constexpr auto VIGILANTE_TIMEOUT_MS = 20;


/* ======================================================================================
 * 8. Equilibrio: la ley y sus ganancias
 *    u = Kp (pitch - theta0) + Kd gy + Kv (w_ruedas - w_ref), recortada a EQ_TECHO_V.
 *    Kp corrige la inclinacion, Kd frena el giro del cuerpo y Kv frena las ruedas.
 * ====================================================================================== */

/* Escalas de ganancias que se recorren con teclas (f F, d D, y Y) */
static const float EQ_KP[] = { 3.0f, 5.0f, 8.0f, 12.0f, 18.0f, 27.0f, 40.0f };        /* V/rad */
static const float EQ_KD[] = { 0.0f, 0.1f, 0.2f, 0.35f, 0.5f, 0.8f, 1.2f, 2.0f, 3.0f,
                               4.0f, 5.0f, 6.0f };                                       /* V/(rad/s) */
static const float EQ_KV[] = { 0.0f, 0.05f, 0.10f, 0.15f, 0.20f, 0.30f };             /* V/(rad/s) */
static constexpr auto EQ_N_KP            = ((int)(sizeof(EQ_KP) / sizeof(EQ_KP[0])));
static constexpr auto EQ_N_KD            = ((int)(sizeof(EQ_KD) / sizeof(EQ_KD[0])));
static constexpr auto EQ_N_KV            = ((int)(sizeof(EQ_KV) / sizeof(EQ_KV[0])));
static constexpr auto EQ_KP_INICIAL      = 5;
static constexpr auto EQ_KD_INICIAL      = 8;
static constexpr auto EQ_KV_INICIAL      = 5;

/* Tension maxima del equilibrio y rampa de entrada (el techo sube de 0 al entrar) */
static constexpr auto EQ_TECHO_V         = 2.8f;
static constexpr auto EQ_RAMPA_MS        = 500;
static constexpr auto EQ_RUEDA_R_M       = 0.040f;
static constexpr auto EQ_G_MS2           = 9.81f;

/* theta0 automatico (tecla A): corrige el punto de equilibrio segun hacia donde ruedan las ruedas */
static const float EQ_TRIM[] = { 0.0f, 0.2f, 0.4f, 0.8f };   /* gr/s)/(rad/s) = gr por rad de rueda */
static constexpr auto EQ_N_TRIM          = 4;
static constexpr auto EQ_TRIM_INICIAL    = 2;
static constexpr auto EQ_TRIM_MAX_GR     = 5.0f;         /* theta0 no se aleja mas de 5 gr del de la e */

/* Signo adelante de cada rueda (medido con r) y sentido que tiene que tener la NVS */
static const int EQ_SIGNO_INICIAL[2]     = { -1, +1 };
static const int EQ_SIGNO_DIR_INICIAL[2] = { -1, -1 };

/* Histeresis para contar cruces del pitch por theta0 (cruces/s en EQ FIN) */
static constexpr auto EQ_CRUCE_HIST_GR   = 0.3f;
/* Tope del dt de los integradores del mando y del theta0 automatico */
static constexpr auto DT_TOPE_S               = 0.01f;  /* tope del dt de los integradores del mando y del theta0 automatico */


/* ======================================================================================
 * 9. Equilibrio: condiciones para entrar y cortes
 * ====================================================================================== */

/* Para entrar con q: el robot cerca de theta0, sin ladear y con la IMU fresca */
static constexpr auto EQ_ENTRAR_ERR_GR   = 5.0f;         /* |pitch - theta0| < 5 gr */
static constexpr auto EQ_ENTRAR_ROLL_GR  = 10.0f;        /* |roll| < 10 gr */
static constexpr auto EQ_IMU_EDAD_ENTRAR_MS = 30;

/* Cortes (cualquiera saca del equilibrio y quita el par) */
static constexpr auto EQ_CAIDA_GR        = 20.0f;        /* |pitch - theta0| > 20 gr */
static constexpr auto EQ_CAIDA_MS        = 20;           /* durante 20 ms seguidos */
static constexpr auto EQ_ROLL_GR         = 30.0f;        /* |roll| > 30 gr */
static constexpr auto EQ_IMU_EDAD_MAX_MS = 50;
static constexpr auto EQ_SAT_FRAC        = 0.98f;        /* "saturada" = |u_avance| >= 98 % del techo de 2,8 V */
static constexpr auto EQ_SAT_MS          = 300;          /* saturada 300 ms seguidos */
static constexpr auto EQ_RECORRIDO_GR    = 720.0f;       /* una rueda > 720 gr desde la entrada (0,50 m con r 0,040 m) */
static constexpr auto EQ_DIFERENCIA_GR   = 720.0f;       /* |avance FOC1 - avance FOC2| > 720 gr */

/* Perro: otra tarea comprueba que el lazo sigue dando vueltas; si no, quita EN */
static constexpr auto EQ_PERRO_MS        = 50;           /* el lazo lleva 50 ms sin pasada */
static constexpr auto EQ_PERRO_TICK_MS   = 10;           /* el perro mira cada 10 ms */


/* ======================================================================================
 * 10. Quedarse quieto: termino de posicion  (x = cuanto ha rodado desde que entro)
 *     Mueve theta0 segun lo lejos que este de su referencia, para que no se escape rodando.
 * ====================================================================================== */

/* Kx (tecla K / J): grados de theta0 por cm de error */
static const float EQ_KX[] = { 0.01f, 0.02f, 0.05f, 0.10f, 0.20f, 0.30f, 0.40f };   /* gr / cm */
static constexpr auto EQ_N_KX            = ((int)(sizeof(EQ_KX) / sizeof(EQ_KX[0])));
static constexpr auto EQ_KX_INICIAL      = 6;            /* 0,40 gr/cm */
/* Kxd (tecla B): amortiguacion, como fraccion de la critica */
static const float EQ_KXD_FACTOR[] = { 0.0f, 0.1f, 0.25f, 0.5f, 1.0f };   /* x el critico */
static constexpr auto EQ_N_KXD           = 5;
static constexpr auto EQ_POS_KXD_INICIAL = 0;
static constexpr auto EQ_POS_SIGNO_INICIAL = (+1);
/* Filtro de la velocidad, integrador y topes */
static constexpr auto EQ_POS_TAU_V_S     = 0.4f;
static constexpr auto EQ_POS_TI_S        = 20.0f;
static constexpr auto EQ_POS_INT_MAX_GR  = 3.0f;
static constexpr auto EQ_POS_TH0_MAX_GR  = 8.0f;
static constexpr auto POS_DT_TOPE_S           = 0.05f;  /* tope del dt del termino de posicion */

/* Escalon E y seguimiento EQ POS: cuando cuenta como que ha llegado y se queda */
static constexpr auto EQ_POS_ESCALON_CM  = 5.0f;
static constexpr auto EQ_SEG_LLEGA_CM    = 1.0f;         /* escalon: "llega" = |x - x_ref| <= 1 cm */
static constexpr auto EQ_SEG_LLEGA_MAX_S = 4.0f;         /* en <= 4 s */
static constexpr auto EQ_SEG_DENTRO_CM   = 2.0f;         /* y despues dentro de +-2 cm (pulso: vuelve a <= 2 cm) */
static constexpr auto EQ_SEG_QUEDA_S     = 10.0f;        /* durante 10 s */
static constexpr auto EQ_SEG_NO_LLEGA_S  = 14.0f;        /* escalon sin llegar en 14 s: se cierra el seguimiento */
static constexpr auto EQ_SEG_PULSO_S     = 10.0f;        /* pulso: ventana de 10 s */
static constexpr auto EQ_SEG_PULSO_FIN_S = 3.0f;         /* y "vuelve" = los ultimos 3 s dentro de 2 cm */


/* ======================================================================================
 * 11. Rumbo: el robot sigue una direccion mandada
 *     u_giro = Kpsi (rumbo - referencia) + Kr gz, sumado en una rueda y restado en la otra.
 * ====================================================================================== */

static constexpr auto EQ_GIRO_MAX_V      = 0.8f;
static constexpr auto EQ_GIRO_SIGNO      = (+1);
/* Kpsi (teclas C / V) y Kr (teclas . / ,) */
static const float EQ_GIRO_KPSI[] = { 1.0f, 2.0f, 3.0f, 4.5f, 6.0f, 8.0f, 10.0f };   /* V/rad de rumbo */
static constexpr auto EQ_N_KPSI          = ((int)(sizeof(EQ_GIRO_KPSI) / sizeof(EQ_GIRO_KPSI[0])));
static constexpr auto EQ_KPSI_INICIAL    = 3;            /* 4,5 V/rad: elegida por la escalera del Bloque 5 */
static const float EQ_GIRO_KR[] = { 0.0f, 0.2f, 0.4f, 0.6f, 0.9f, 1.2f, 1.6f };      /* V/(rad/s) de gz */
static constexpr auto EQ_N_KR            = ((int)(sizeof(EQ_GIRO_KR) / sizeof(EQ_GIRO_KR[0])));
static constexpr auto EQ_KR_INICIAL      = 3;            /* 0,6 V/(rad/s) ~ 0,2 / 0,323 (inferencia) */
/* Grados de rumbo por grado de diferencia entre ruedas (fuente RUEDAS) */
static constexpr auto EQ_GIRO_K_ODO      = 0.323f;
/* De donde sale el rumbo (tecla I) */
static constexpr auto GIRO_FUENTE_RV     = 0;
static constexpr auto GIRO_FUENTE_GIRO   = 1;
static constexpr auto GIRO_FUENTE_RUEDAS = 2;
static constexpr auto GIRO_N_FUENTES     = 3;
static const char *const GIRO_FUENTE_TXT[GIRO_N_FUENTES] = { "IMU", "GIROSCOPO", "RUEDAS" };
/* Escalones de rumbo de las teclas 3/4 y 5/6 */
static constexpr auto GIRO_PASO_CORTO_GR    = 15;  /* teclas 3 / 4: rumbo +-15 gr */
static constexpr auto GIRO_PASO_LARGO_GR    = 45;  /* teclas 5 / 6: rumbo +-45 gr */
/* Seguimiento EQ GIRO y CORTE_RUMBO */
static constexpr auto EQ_GIRO_LLEGA_GR   = 2.0f;         /* criterio (a): llegar a +-2 gr */
static constexpr auto EQ_GIRO_FASE1_S    = 6.0f;         /* la linea del escalon sale a los 6 s */
static constexpr auto EQ_GIRO_FASE2_S    = 36.0f;        /* la del sostenido, a los 36 s (30 s de sostener) */
static constexpr auto EQ_GIRO_CORTE_GR   = 30.0f;        /* CORTE_RUMBO: |e| > minimo desde el cambio + 30 gr */
static constexpr auto EQ_GIRO_CORTE_MS   = 200;          /* durante 200 ms */


/* ======================================================================================
 * 12. Patas: servos DS3218MG
 *     Cada servo se manda con un pulso en microsegundos (us); de ahi sale el angulo theta
 *     de la pata. Ancla: 1500 us = -55 grados en el convenio del CAD.
 * ====================================================================================== */

static constexpr auto SERVO_FREQ_HZ      = 300;          /* datasheet DS3218MG 4-6: 50-330 Hz */
static constexpr auto SERVO_CUENTAS      = 16384.0f;
static constexpr auto SERVO_PERIODO_US   = (1000000.0f / SERVO_FREQ_HZ);
static constexpr auto SERVO_ANCLA_US      = 1500.0f;
static constexpr auto SERVO_ANCLA_THETA   = (-55.0f);    /* = -55 grados en el convenio del CAD */
/* Mapeo us <-> grados de cada pata, medido con transportador (fase 8) */
static const float SERVO_US_POR_GRADO[2] = { 10.21f, 10.14f };
static const int   SERVO_SIGNO[2]        = { -1, +1 };           /* signo de d(us)/d(theta) */
/* Limites mecanicos y posicion nominal de cada pata (us) */
static const int   SERVO_MIN_US[2]       = { 1265, 1408 };
static const int   SERVO_MAX_US[2]       = { 1582, 1733 };
static const int   SERVO_NOMINAL_US[2]   = { 1424, 1571 };
static const char *const SERVO_PATA[2]   = { "L (pIZQ)", "R (pDER)" };
/* Control de los servos: tick, barrido lento y pausa del vaiven */
static constexpr auto CONTROL_MS         = 10;
static constexpr auto RAMPA_US_TICK      = 5;            /* barrido lento: 5 us por tick de 10 ms = 500 us/s */
static constexpr auto VAIVEN_PAUSA_S     = 3;


/* ======================================================================================
 * 13. Altura: tres posturas, rampa entre ellas y Kd de cada una
 * ====================================================================================== */

static constexpr auto ALT_N              = 3;
static constexpr auto ALT_BAJA           = 0;
static constexpr auto ALT_NOMINAL        = 1;
static constexpr auto ALT_ALTA           = 2;
static const char *const ALT_NOMBRE[ALT_N] = { "BAJA", "NOMINAL", "ALTA" };
static const int ALT_US[ALT_N][2] = { { 1291, 1708 }, { 1424, 1571 }, { 1556, 1444 } };
/* Duracion de la rampa (tecla *) */
static const float ALT_RAMPA_S[] = { 1.0f, 2.0f, 3.0f, 4.0f };   /* s para TODO el recorrido baja <-> alta (tecla *) */
static constexpr auto ALT_N_RAMPA        = 4;
static constexpr auto ALT_RAMPA_INICIAL  = 1;            /* 2 s: el del encargo ("empieza en 2 s y ajustala") */
static constexpr auto ALT_RECORRIDO_GR   = 26.0f;
static constexpr auto ALT_RAMPA_MIN_S    = 0.2f;         /* una rampa nunca mas corta que esto (un resto de pocos us) */
static constexpr auto ALT_MARGEN_POSTURA_GR   = 0.3f;  /* margen para elegir la postura siguiente */
/* Tabla de theta0 por postura (tecla /): APAGADA, SALTO o INTERPOLA durante la rampa */
static constexpr auto ALT_TABLA_OFF      = 0;
static constexpr auto ALT_TABLA_SALTO    = 1;
static constexpr auto ALT_TABLA_INTERP   = 2;
static constexpr auto ALT_TABLA_INICIAL  = ALT_TABLA_INTERP;  /* MEDIDO */
static constexpr auto ALT_N_TABLA        = 3;  /* modos de la tabla: APAGADA, SALTO, INTERPOLA */
static const char *const ALT_TABLA_TXT[ALT_N_TABLA] = { "APAGADA", "SALTO", "INTERPOLA" };
/* Kd de referencia (NOMINAL) y limites del Kd escalado con el pendulo */
static constexpr auto ALT_KD_REF         = 3.0f;
static constexpr auto ALT_KD_MIN         = 1.0f;
static constexpr auto ALT_KD_MAX         = 6.0f;
/* Seguimiento EQ ALT y criterios del cambio de postura y de quieto */
static constexpr auto ALT_ERR_MAX_GR     = 5.0f;         /* criterio del cambio: |pitch - theta0| <= 5 gr */
static constexpr auto ALT_ASIENTA_GR     = 2.0f;         /* "asentado" = |err| <= 2 gr */
static constexpr auto ALT_ASIENTA_MAX_S  = 2.0f;         /* criterio: asentado en <= 2 s desde el final de la rampa */
static constexpr auto ALT_FASE1_S        = 5.0f;         /* la linea EQ ALT k sale 5 s despues del final de la rampa */
static constexpr auto ALT_QUIETO_S       = 30.0f;        /* y la de QUIETO, 30 s despues de esa (o de la tecla =) */
static constexpr auto ALT_QUIETO_RMS_GR  = 1.0f;         /* criterio: pitch rms <= 1 gr */
static constexpr auto ALT_QUIETO_DX_CM   = 1.60f;


/* ======================================================================================
 * 14. Mando (Xbox por BLE)
 * ====================================================================================== */

/* Velocidad y giro maximos, y aceleraciones de la rampa */
static constexpr auto MANDO_V_MAX_M_S       = 0.10f;
static constexpr auto MANDO_W_MAX_GRS       = 30.0f;    /* los escalones de 30 gr llegan en 0,95-1,28 s */
static constexpr auto MANDO_ACEL_M_S2       = 0.10f;    /* inclinacion atan(a/g) = 0,6 gr */
static constexpr auto MANDO_FRENA_M_S2      = 0.20f;    /* 1,2 gr */
static constexpr auto MANDO_ACEL_W_GRS2     = 60.0f;
static constexpr auto MANDO_FRENA_W_GRS2    = 120.0f;
/* Stick: escala de Bluepad32, zona muerta y centrado (fraccion del fondo) */
static constexpr auto MANDO_STICK_ESCALA      = 512.0f;  /* fondo de escala del stick de Bluepad32 */
static constexpr auto MANDO_ZONA_MUERTA     = 0.15f;
static constexpr auto MANDO_CENTRADO        = 0.15f;
static constexpr auto MANDO_CENTRADO_MS      = 1000;
static constexpr auto MANDO_SIGNO_V         = (+1);
static constexpr auto MANDO_SIGNO_W         = (+1);
/* Si el robot se queda atras de la referencia, la referencia espera; si es demasiado, CORTE */
static constexpr auto MANDO_SEG_CONGELA_CM  = 5.0f;
static constexpr auto MANDO_SEG_CORTE_CM    = 25.0f;
static constexpr auto MANDO_SEG_CORTE_MS    = 500;      /* durante 500 ms */
static constexpr auto MANDO_PSI_CONGELA_GR  = 10.0f;
/* Botones */
static constexpr auto MANDO_A_MANTENER_MS    = 1000;
static constexpr auto MANDO_BOOT_EMPAREJAR_MS = 5000;
static constexpr auto MANDO_QQ_MS            = 1000;
static constexpr auto MANDO_ALTURA_REF0_US  = 1000000;  /* X/Y/B solo con el stick suelto y la referencia a 0 este tiempo */
/* Lineas de la consola: stick y tramos de conduccion (tecla !) */
static constexpr auto MANDO_STICK_LINEA_MS   = 500;
static constexpr auto MANDO_TRAMO_FIN_MS     = 2000;
static constexpr auto MANDO_N_TRAMOS         = 16;
static constexpr auto MANDO_TRAMO_TOPE_FRAC = 0.95f;  /* v_ref a tope en un tramo: >= esta fraccion del tope */
static constexpr auto MANDO_TRAMO_SAT_FRAC  = 0.9f;   /* |u| saturado en un tramo: >= esta fraccion del techo */


/* ======================================================================================
 * 15. Arranque autonomo: ventana, preparar, esperar erguido, motores, entrar
 * ====================================================================================== */

static constexpr auto AUTO_VENTANA_MS        = 8000;
static constexpr auto AUTO_PREPARAR_MAX_MS   = 6000;
static constexpr auto AUTO_ARMAR_MAX_US       = 2000000;  /* tiempo maximo para que arme */
static constexpr auto AUTO_ESPERA_PATAS_MS   = 1500;
/* Erguido = pitch cerca de theta0, sin ladear y quieto, durante AUTO_ERGUIDO_MS */
static constexpr auto AUTO_ERG_PITCH_GR      = 3.0f;
static constexpr auto AUTO_ERG_ROLL_GR       = 10.0f;
static constexpr auto AUTO_ERG_GY_GRS        = 20.0f;
static constexpr auto AUTO_ERGUIDO_MS        = 2000;
static constexpr auto AUTO_IMU_EDAD_MS       = 30;
static constexpr auto AUTO_G_MAX_MS          = 6000;
static constexpr auto AUTO_RECHEQUEO_MS      = 500;
static constexpr auto AUTO_PIERDE_ERGUIDO_MS = 1000;
static constexpr auto AUTO_Q_ESPERA_MS       = 300;
static constexpr auto AUTO_RECHAZOS_MAX      = 3;
static constexpr auto AUTO_PARAR_ESPERA_US    = 200000;  /* en CORTADO, espera antes de parar el lazo */
static constexpr auto AUTO_ABORTADO_REPITE_US = 2000000;  /* cada cuanto se repite la linea AUTO ABORTADO */
static constexpr auto AUTO_LINEA_CADA_US    = 1000000;  /* lineas AUTO de cada segundo */
/* Marca de la memoria RTC: el contador de reinicios anomalos es valido (VEGA en ASCII) */
static constexpr auto RTC_MAGIA_MANDO = 0x56454741u;


/* ======================================================================================
 * 16. Consola, teclado e informes
 * ====================================================================================== */

static constexpr auto PERIODO_TECLADO_MS = 10;
static constexpr auto PERIODO_INFORME_MS = 1000;
/* Los primeros 3 s se ignoran los bytes del teclado (eco del PC al conectar) */
static constexpr auto IGNORAR_TECLAS_MS  = 3000;
static constexpr auto MAX_BYTES_LECTURA  = 2;            /* mas bytes en 10 ms = rafaga de eco */
static constexpr auto AUTOREPETICION_MS  = 60;           /* el mismo byte antes de 60 ms = tecla mantenida */
static constexpr auto EQ_LINEA_MS        = 100;          /* una linea EQ cada 100 ms en equilibrio */
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "ARRANCANDO", "LAZO", "CALIBRANDO" };
/* Motivo de fin de una sesion de equilibrio (linea EQ FIN); EQM_CORTE + n = corte n */
static constexpr auto EQM_TECLA_Q        = 0;
static constexpr auto EQM_ESPACIO        = 1;
static constexpr auto EQM_CORTE          = 16;
static constexpr auto EQM_POS_CAMBIO     = 255;  /* fin de EQ POS: cambio de modo o de referencia (X o R) */
static constexpr auto EQM_GIRO_OTRA_REF  = 254;  /* fin de EQ GIRO: otra referencia de rumbo */
static constexpr auto EQM_ALT_OTRA_POSTURA = 253;  /* fin de EQ ALT: otra postura */


/* ======================================================================================
 * 17. NVS: espacio y claves de lo que se guarda en la flash
 * ====================================================================================== */

static constexpr auto NVS_ESPACIO        = "tfg_foc";
static constexpr auto NVS_CLAVE_PROD     = "prod";
static constexpr auto NVS_CLAVE_ARR      = "arranques";
static constexpr auto NVS_CLAVE_MARCHA   = "en_marcha";
static constexpr auto NVS_CLAVE_MANDO        = "mando_mac";  /* direccion del mando emparejado (6 bytes) */
static constexpr auto NVS_VERSION        = 1u;


/* ======================================================================================
 * 18. Calibraciones
 * ====================================================================================== */

/* e: toma de theta0 (1 s quieto) */
static constexpr auto EQ_TH0_MS          = 1000;
static constexpr auto EQ_TH0_MAX_GR      = 15.0f;        /* |media| <= 15 gr */
static constexpr auto EQ_TH0_DESV_MAX_GR = 0.5f;         /* desviacion <= 0,5 gr (si no, no estaba quieto) */
static constexpr auto ALT_E_DESV_MAX_GR  = 1.5f;         /* toma de theta0 en equilibrio: mas desviacion en 1 s = se movia */
/* r: signos de las ruedas (rodarlo a mano unos 10 cm hacia delante) */
static constexpr auto EQ_RUEDAS_MS       = 3000;         /* ventana para rodarlo unos 10 cm hacia delante */
static constexpr auto EQ_RUEDAS_MIN_GR   = 60.0f;
static constexpr auto EQ_RUEDAS_COC_MIN  = 0.8f;
static constexpr auto EQ_RUEDAS_COC_MAX  = 1.25f;
/* c: calibracion de initFOC (espera con las ruedas en el aire) */
static constexpr auto ESPERA_CAL_MS      = 3000;
/* x: prueba de linealidad del encoder (una vuelta electrica por tramo) */
static constexpr auto LIN_TRAMOS         = PARES_POLOS;
static constexpr auto LIN_PASOS_TRAMO    = 250;
static constexpr auto LIN_PASO_MS        = 4;            /* 250 x 4 ms = 1 s por tramo, 11 s por motor */
static constexpr auto LIN_ASIENTO_PASOS       = 125;  /* pasos de asiento antes de la prueba de linealidad */
/* l: medida de la tabla de correccion del encoder */
static constexpr auto LUTM_PASOS        = 1100;
static constexpr auto LUTM_PASO_MS      = 5;
static constexpr auto LUTM_ASIENTO_PASOS      = 150;  /* pasos de asiento antes de medir la tabla */
/* 7: pendulo (periodo de oscilacion colgado, para escalar el Kd de cada postura) */
static constexpr auto PEND_MS            = 12000;        /* tecla 7: 12 s de captura del giroscopo */
static constexpr auto PEND_N             = 1400;         /* muestras (12 s a 100 Hz, con margen) */
static constexpr auto PEND_HIST_RAD_S    = 0.05f;
static constexpr auto PEND_PICO_MIN_RAD_S = 0.15f;
static constexpr auto PEND_MIN_MEDIAS    = 4;
static constexpr auto PEND_MAX_CRUCES         = 96;  /* pasos por cero que guarda el pendulo */


/* ======================================================================================
 * 19. Ensayos de banco
 * ====================================================================================== */

/* 1 / 2: bloqueo de un motor (eje sujeto, 3 s a +90 grados) */
static constexpr auto BLOQUEO_MS         = 3000;         /* el criterio del plan: 3 s */
static constexpr auto BLOQUEO_OBJ_RAD    = ((float)M_PI / 2.0f);   /* +90 grados: con el eje sujeto, el lazo satura */
static constexpr auto BLOQUEO_INFORME_MS = 250;          /* una linea BLOQUEO cada 250 ms (la imprime la tarea de informe) */
static constexpr auto BLOQUEO_SAT        = 0.98f;        /* "saturada" = |Uq| >= 98 % del techo */
/* b: ensayo de 10 minutos con los motores yendo de un extremo al otro */
static constexpr auto ENSAYO_S           = 600;
static constexpr auto PASO_OBJ_S         = 5;            /* cada 5 s, los dos motores cambian de extremo */
static constexpr auto OBJ_AMPLITUD_RAD   = (20.0f * (float)M_PI / 180.0f);   /* +-20 grados */
/* Z / M: ensayo de arranque (rampa de tension hasta que la rueda se mueve) */
static constexpr auto ARR_PASO_V         = 0.020f;       /* escalon de 20 mV (el del encargo) */
static constexpr auto ARR_PASO_MS        = 250;          /* cada escalon dura 250 ms */
static constexpr auto ARR_UQ_MAX_V       = 1.50f;        /* tope de la rampa: si no arranca aqui, NO ARRANCA */
static constexpr auto ARR_GIRA_GR        = 10.0f;        /* "arranca" = 10 gr desde el principio de la rampa */
static constexpr auto ARR_QUIETO_GR      = 1.0f;         /* "se para" = menos de 1 gr en la segunda mitad de un escalon */
static constexpr auto ARR_REPOSO_MS      = 1000;         /* 1 s a 0 V antes de cada rampa: mide el ruido de wrel en reposo */
static constexpr auto ARR_POR_SENTIDO    = 3;
static constexpr auto ARR_N              = (2 * ARR_POR_SENTIDO);
static constexpr auto ARR_RECORRIDO_GR   = 720.0f;       /* corte de la serie: el mismo 720 gr (0,50 m) del equilibrio */
static constexpr auto ARR_OBJ_FOC1       = 0;
static constexpr auto ARR_OBJ_FOC2       = 1;
static constexpr auto ARR_OBJ_LAS_DOS    = 2;
static constexpr auto ARR_OBJ_GIRO       = 3;
static constexpr auto ARR_N_OBJ          = 4;
static const char *const ARR_NOMBRE[ARR_N_OBJ] = { "FOC1", "FOC2", "LAS DOS", "GIRO" };
/* O, 8 / 9, W: compensacion de friccion U_f y estimador de velocidad de 10 pasadas */
static constexpr auto F17_UF_PASO_V      = 0.020f;
static constexpr auto F17_UF_MAX_V       = 1.00f;
static constexpr auto F17_UF_INICIAL_V   = 0.30f;
static constexpr auto F17_ZM_ENTRA_RAD_S = 0.15f;
static constexpr auto F17_ZM_SALE_RAD_S  = 0.075f;
static constexpr auto F17_VEL_PASADAS    = 10;
/* T: pulso de par en equilibrio (mide cuanto rebota: B/A) */
static const float EQ_PULSO_V[] = { 0.5f, 1.0f, 1.5f, 2.0f };
static constexpr auto EQ_N_PULSO         = 4;
static constexpr auto EQ_PULSO_INICIAL   = 0;            /* 0,5 V */
static constexpr auto EQ_PULSO_MS        = 150;
static constexpr auto EQ_PULSO_VENTANA_MS = 4000;
static constexpr auto EQ_PULSO_N         = 1600;         /* pasadas grabadas: 4 s a 400/s de sobra (el lazo va a ~275/s) */
static constexpr auto EQ_PULSO_ESPERA_MS = 2000;         /* desde la entrada (rampa de 500 ms + asentarse) */
static constexpr auto EQ_PULSO_ERR_INI_GR = 1.0f;        /* para disparar, |err| < 1 gr: que salga de quieto */
static constexpr auto EQ_PULSO_VUELTA_GR = 1.0f;         /* 'vuelve' = |err| <= 1 gr hasta el final del registro */
static constexpr auto EQ_PULSO_A_MIN_GR  = 2.0f;         /* un pico A menor que esto es poca perturbacion para un B/A fiable */
static constexpr auto EQ_PULSO_BA_MAX    = 0.5f;         /* criterio de la B/A <= 0,5 */
static constexpr auto PULSO_PICO_VENTANA_US   = 600000u;  /* ventana del pico tras un pulso de par */
/* P P: panico de prueba (la segunda P entre 0,2 y 3 s despues de la primera) */
static constexpr auto PANICO_SEPARACION_MS = 200;
static constexpr auto PANICO_VENTANA_MS    = 3000;


/* ======================================================================================
 * 20. Tareas (pila en bytes, prioridad: mas alta = mas urgente, nucleo) y colas
 * ====================================================================================== */

static constexpr uint32_t    TAREA_LAZO_STACK      = 8192;
static constexpr UBaseType_t TAREA_LAZO_PRIO       = 5;
static constexpr BaseType_t  TAREA_LAZO_NUCLEO     = 0;
static constexpr uint32_t    TAREA_INFORME_STACK   = 6144;
static constexpr UBaseType_t TAREA_INFORME_PRIO    = 2;
static constexpr BaseType_t  TAREA_INFORME_NUCLEO  = 1;
static constexpr uint32_t    TAREA_IMU_STACK       = 4096;
static constexpr UBaseType_t TAREA_IMU_PRIO        = 10;
static constexpr BaseType_t  TAREA_IMU_NUCLEO      = 1;
static constexpr uint32_t    TAREA_PERRO_STACK     = 2048;
static constexpr UBaseType_t TAREA_PERRO_PRIO      = 11;
static constexpr BaseType_t  TAREA_PERRO_NUCLEO    = 1;
static constexpr uint32_t    TAREA_VIGILANTE_STACK = 3072;
static constexpr UBaseType_t TAREA_VIGILANTE_PRIO  = 1;
static constexpr BaseType_t  TAREA_VIGILANTE_NUCLEO = 1;
static constexpr auto COLA_ORDENES_N        = 8;   /* huecos de la cola de ordenes (teclado y mando -> lazo) */
static constexpr auto COLA_AVISOS_N         = 16;  /* huecos de la cola de avisos (lazo -> informe) */

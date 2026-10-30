#pragma once
/* (fase 21) los valores se evaluan aqui (constexpr): estas cabeceras dan M_PI, GPIO_NUM_x, LEDC_x,
 * SPI2_HOST y ADC_x */
#include <math.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_common.h"
#include "hal/adc_types.h"
#include "freertos/FreeRTOS.h"

/* ------------------------------- Motores --------------------------------- */
static constexpr auto PARES_POLOS        = 11;          /* GM3506: 22 polos = 11 pares */

/* Valores MEDIDOS de initFOC() (fase 10, 12/10/2026). En la fase 12 el
 * arranque YA NO los usa: solo los usa grabar_nvs_produccion() (tecla n) para
 * escribirlos en la NVS. 'g' arranca con lo que LEE de la NVS, y si no hay
 * datos validos se niega. Validos con el iman y la carcasa como estan. */
static const float  CERO_MEDIDO_FASE10[2]    = { 2.1936f, 1.1167f };
static const int8_t SENTIDO_MEDIDO_FASE10[2] = { -1, -1 };   /* Direction::CCW en los dos */

/* Tensiones (ver la cabecera) */
static constexpr auto V_ALIM_DECLARADA   = 12.6f;        /* bateria 3S llena: la real nunca supera la ordenada */
static constexpr auto UQ_MAX_V           = 4.2f;         /* 1,5 A de pico x 2,8 ohm */
static constexpr auto V_LIMITE_DRIVER    = (2.0f * UQ_MAX_V);   /* 8,4 V: senoidal sin recorte hasta 4,2 V */
static constexpr auto V_ALINEACION       = 2.0f;         /* no se usa (produccion), por si acaso */
/* (robot) Tension de alineacion de la calibracion 'c' en el robot: 2,8 V, no
 * los 2,0 V de la fase 10. Motivo (banco, 26/10/2026, logs/device-monitor-
 * 261026-163412.log): con la rueda y el neumatico montados, a 2,0 V ordenados
 * y la bateria a 11,67 V (~1,85 V reales, ~0,66 A) el barrido de initFOC() se
 * queda corto -- el encoder ve 26,1 grados (FOC1) y 29,4 (FOC2) de los 32,7
 * que tocan -- y la comprobacion de pares de polos falla en los dos. 2,8 V es
 * el mismo techo continuo del lazo (1,0 A con R_fase 2,8 ohm, bateria llena):
 * no pasa de ningun limite medido, solo dura los ~4 s del barrido. */
static constexpr auto V_ALINEACION_CAL   = 2.8f;
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
static constexpr auto N_ESCALONES        = 3;
static constexpr auto ESCALON_ARRANQUE   = 1;            /* 2,8 V = 1,0 A continuos */
static constexpr auto ESCALON_CONTINUO   = 1;
static constexpr auto T_PICO_MS          = 10000;        /* eleccion del procedimiento, no dato del motor */

/* Ganancias: punto de partida (ver la cabecera) */
static const float P_VEL_ESCALON[] = { 0.9f, 0.6f, 0.4f, 0.25f, 0.15f };
static constexpr auto N_P_VEL            = 5;
static constexpr auto P_VEL_INICIAL      = 4;            /* indice de 0,15: decision del alumno (fase 12, 13/10/2026) */
static constexpr auto I_VEL              = 2.2f;
static constexpr auto TF_VEL_S           = 0.05f;
static constexpr auto P_ANG              = 15.5f;
static constexpr auto D_ANG              = 0.05f;
static constexpr auto VEL_LIMITE_RAD_S   = 10.0f;

/* Corte automatico (eleccion del procedimiento)
 * (fase 14) CORTE_ERR_RAD baja de 180 a 40 grados: con el cero electrico malo
 * FOC1 giro 95 grados sin cortar (tablero, par. 4), y con 180 el corte no
 * servia de nada. 26 par. 5. El ensayo de bloqueo de la fase 12 manda un
 * objetivo de +90 grados con el eje sujeto: mientras g_bloqueo != 0 rige
 * CORTE_ERR_BLOQUEO_RAD (180). En equilibrio NO se evalua (target son
 * voltios, no angulos). */
static constexpr auto CORTE_ERR_RAD      = (40.0f * (float)M_PI / 180.0f);
static constexpr auto CORTE_ERR_BLOQUEO_RAD = ((float)M_PI);
static constexpr auto CORTE_VEL_RAD_S    = 20.0f;
static constexpr auto CORTE_VEL_MS       = 100;
static constexpr auto CORTE_I2C_SEGUIDAS = 5;
static constexpr auto CORTE_PASADA_US    = 20000;        /* 20 ms: el lazo bloqueado (el tope real del I2C es 200 ms) */
static constexpr auto AVISO_BAT_V        = 10.5f;        /* umbral de aviso del plan; el corte a 9,6 V se DESCARTO (alumno, 13/10/2026) */

/* Ensayo de motor bloqueado (fase 12, criterio 1) */
static constexpr auto BLOQUEO_MS         = 3000;         /* el criterio del plan: 3 s */
static constexpr auto BLOQUEO_OBJ_RAD    = ((float)M_PI / 2.0f);   /* +90 grados: con el eje sujeto, el lazo satura */
static constexpr auto BLOQUEO_INFORME_MS = 250;          /* una linea BLOQUEO cada 250 ms (la imprime la tarea de informe) */
static constexpr auto BLOQUEO_SAT        = 0.98f;        /* "saturada" = |Uq| >= 98 % del techo */
static constexpr auto R_FASE_OHM         = 2.8f;         /* 5,6 ohm fase-fase / 2 (23/09/2026, [DATO PENDIENTE] n. 5) */

/* NVS (fase 12, criterios 3 y 5) */
static constexpr auto NVS_ESPACIO        = "tfg_foc";
static constexpr auto NVS_CLAVE_PROD     = "prod";       /* cero y sentido de los dos motores (blob con CRC) */
static constexpr auto NVS_CLAVE_ARR      = "arranques";  /* contador de arranques (u32) */
static constexpr auto NVS_CLAVE_MARCHA   = "en_marcha";  /* 1 = los motores estaban habilitados (u8) */
static constexpr auto NVS_VERSION        = 1u;

/* Panico de prueba (fase 12, criterio 4 sustituido) */
static constexpr auto PANICO_SEPARACION_MS = 200;        /* dos P mas juntas que esto = eco, no persona */
static constexpr auto PANICO_VENTANA_MS    = 3000;

/* ------------------------- Periodo del lazo ------------------------------ */
/* El trabajo principal de la fase: con que periodo CADA pasada cabe. El
 * programa recorre esta escalera con 't' y acumula, para cada valor, el peor
 * caso del desglose y cuantas pasadas no caben. */
static const int PERIODO_MS[] = { 1, 2, 3, 5 };
static constexpr auto N_PERIODOS         = 4;
static constexpr auto PERIODO_INICIAL    = 2;            /* 3 ms: decision de la fase 11; de arranque desde el 13/10/2026 */
static constexpr auto MARGEN_CABE        = 0.8f;         /* el criterio del plan: calc <= 0,8 * periodo */

/* -------------------------------- Servos --------------------------------- */
static constexpr auto SERVO_FREQ_HZ      = 300;          /* datasheet DS3218MG 4-6: 50-330 Hz */
static constexpr auto SERVO_RES          = LEDC_TIMER_14_BIT;
static constexpr auto SERVO_CUENTAS      = 16384.0f;     /* 2^14 cuentas = un periodo */
static constexpr auto SERVO_TIMER        = LEDC_TIMER_2; /* NO el 0: es el de la ruta LEDC de esp_simplefoc */
static constexpr auto SERVO_MODO         = LEDC_LOW_SPEED_MODE;
static constexpr auto SERVO_PERIODO_US   = (1000000.0f / SERVO_FREQ_HZ);
static constexpr auto RAMPA_US_TICK      = 5;            /* barrido lento: 5 us por tick de 10 ms = 500 us/s */
static constexpr auto CONTROL_MS         = 10;           /* periodo de la tarea de control (servos) */
static constexpr auto VAIVEN_PAUSA_S     = 3;            /* parada en cada extremo del barrido */

/* Geometria real de las patas en el robot (R1 de la cabecera).
 * DECIDIDO 26/10/2026 (alumno): limites del barrido del robot montado con 2
 * grados de margen antes del contacto tibia-base, nominal en el punto medio.
 * Convenio unico: theta del femur del CAD, negativo hacia abajo, anclado en
 * 1500 us = -55 grados. us(theta) = ANCLA_US + SIGNO*k*(theta - ANCLA_THETA):
 *   S1 (pata L): SIGNO -1 -> subir us baja theta = EXTIENDE
 *   S2 (pata R): SIGNO +1 -> subir us sube theta = RECOGE
 * Las ordenadas del ajuste de la fase 8 (1488,8 / 1494,5) NO entran aqui. */
static constexpr auto SERVO_ANCLA_US      = 1500.0f;     /* par medido con transportador (24/10/2026) */
static constexpr auto SERVO_ANCLA_THETA   = (-55.0f);    /* ... = -55 grados en el convenio del CAD */
static const float SERVO_US_POR_GRADO[2] = { 10.21f, 10.14f };   /* pendientes de la fase 8 */
static const int   SERVO_SIGNO[2]        = { -1, +1 };           /* signo de d(us)/d(theta) */
static const int   SERVO_MIN_US[2]       = { 1265, 1408 };       /* L: recoger; R: extender */
static const int   SERVO_MAX_US[2]       = { 1582, 1733 };       /* L: extender; R: recoger */
static const int   SERVO_NOMINAL_US[2]   = { 1424, 1571 };       /* punto medio de [min, max] */
static const char *const SERVO_PATA[2]   = { "L (pIZQ)", "R (pDER)" };

/* ------------------------------- IMU BNO085 ------------------------------ */
/* R2 de la cabecera. Cuanto esta girada la GY-BNO08X alrededor de la vertical
 * respecto a los ejes del robot (R_mundo_robot = R_mundo_sensor * Rz(a)); se
 * corrige aqui, al leer el sensor, sin tocar el montaje.
 *   ~~180: flecha X hacia atras (registro del CAD, par. 5)~~ -> la prueba de
 *   signos del banco lo REFUTA (26/10/2026, dos repeticiones, volcados
 *   logs/device-monitor-261026-154206.log y -154745.log): con 180, morro abajo
 *   salio como roll (-26,6 / -31,6 grados) y ladeado a la izquierda como
 *   pitch (-18,1 / -24,0): los ejes estaban girados 90 grados, no 180.
 *   -90: lo que dicen esas medidas -> delante = -Y del sensor, izquierda = +X.
 * Valores posibles: 0, 90, -90, 180. */
static constexpr auto IMU_GIRO_MONTAJE_GRADOS  = (-90);
static constexpr auto IMU_GYRO_PERIOD_US = (10000);     /* giroscopo calibrado a 100 Hz */
static constexpr auto IMU_CAPTURA_MS   = 3000;          /* tecla u: ventana de la prueba de signos */
static constexpr auto IMU_SPI_HOST     = SPI2_HOST;
static constexpr auto IMU_SCK_GPIO     = GPIO_NUM_12;   /* amarillo */
static constexpr auto IMU_MISO_GPIO    = GPIO_NUM_11;   /* verde  */
static constexpr auto IMU_MOSI_GPIO    = GPIO_NUM_13;   /* azul   */
static constexpr auto IMU_CS_GPIO      = GPIO_NUM_10;   /* blanco */
static constexpr auto IMU_INT_GPIO     = GPIO_NUM_14;   /* negro (H_INTN) */
static constexpr auto IMU_RST_GPIO     = GPIO_NUM_9;    /* rojo  (NRST) */
static constexpr auto IMU_SPI_CLOCK_HZ = (3000 * 1000); /* el techo del componente (BNO08X_SPI_MAX_CLOCK_HZ) */
static constexpr auto IMU_RV_PERIOD_US = (10000);       /* vector de rotacion a 100 Hz (el ARRANQUE; la tecla H lo cambia) */
/* (fase 15) Tasas que admite la tecla H, para el vector de rotacion y el
 * giroscopo a la vez. Techo del datasheet (BNO08X, Fig. 6-16): 400 Hz para
 * los dos; el mismo apartado avisa de que no todos los sensores pueden ir a
 * la vez a su maximo, por eso la linea B y la I imprimen la tasa REAL de cada
 * uno (el modulo puede dar entre 0,9 y 2,1 veces lo pedido, 6.9). Latencia
 * tipica del datasheet (Fig. 6-15): 6,6 ms a 100 Hz, 3,7 ms a 200 Hz. */
static const int IMU_HZ_ESC[] = { 100, 200, 400 };
static constexpr auto IMU_N_HZ           = 3;
static constexpr auto IMU_HZ_INICIAL     = 0;            /* 100 Hz al encender, como hasta la fase 14 */
static constexpr auto IMU_EDAD_MUESTRA_MAX_US = 200000;  /* una edad de muestra mayor que esto no es creible: se cuenta como invalida */
static constexpr auto IMU_ESPERA_PRIMER_US = (5000000); /* 5 s para el primer informe */

/* --------------------------- Divisor de bateria --------------------------- */
static constexpr auto BAT_RATIO       = 4.0215f;         /* (R10 + R9) / R9 medido en circuito (fase 4) */
static constexpr auto BAT_CH          = ADC_CHANNEL_0;   /* GPIO1 = ADC1_CH0 */
static constexpr auto BAT_ATTEN       = ADC_ATTEN_DB_12;
static constexpr auto ADC_MUESTRAS    = 32;              /* promedio por linea (como la fase 4) */
static constexpr auto ADC_RAW_MAX     = 4095;
static constexpr auto ADC_TECHO_MV    = 3100;            /* datasheet ESP32-S3, atenuacion 12 dB */

/* ------------------------------- Ritmos ---------------------------------- */
static constexpr auto PERIODO_TECLADO_MS = 10;
static constexpr auto PERIODO_INFORME_MS = 1000;
static constexpr auto PASADAS_ENC_OTRO   = 10;           /* fuera del lazo, los dos encoders cada 10 ms */
static constexpr auto IGNORAR_TECLAS_MS  = 3000;         /* lo que llegue antes se tira (eco del arranque) */
static constexpr auto MAX_BYTES_LECTURA  = 2;            /* mas bytes en 10 ms = rafaga de eco */
static constexpr auto AUTOREPETICION_MS  = 60;           /* el mismo byte antes de 60 ms = tecla mantenida (fase 10: ~41 ms) */
static constexpr auto VIGILANTE_MS       = 5000;         /* prueba de 0x36 en los dos buses */
static constexpr auto VIGILANTE_TIMEOUT_MS = 20;

/* --------------------------- Ensayo de 10 min ---------------------------- */
static constexpr auto ENSAYO_S           = 600;          /* 10 minutos: el criterio del plan */
static constexpr auto PASO_OBJ_S         = 5;            /* cada 5 s, los dos motores cambian de extremo */
static constexpr auto OBJ_AMPLITUD_RAD   = (20.0f * (float)M_PI / 180.0f);   /* +-20 grados */

static constexpr auto RAD_A_GRADOS       = (180.0f / (float)M_PI);

/* ---------------------- (FASE 14) Modo equilibrio ------------------------ */
/* Todos estos numeros salen de _NOTAS_ASISTENTE/26_DISEÑO_EQUILIBRIO.md («26»);
 * entre parentesis, el parrafo. Son eleccion del procedimiento salvo lo que
 * se dice MEDIDO o CALCULADO.
 *
 * Escaleras de ganancias (26 par. 4). Una pulsacion = un escalon; en los
 * topes la tecla no hace nada. Arranque 3 / 0 / 0 en CADA encendido: nada
 * se guarda en la NVS. CALCULADO por el arquitecto (no medido): Kp_min =
 * m g r / Ktau = 7,7-12,9 V/rad (m 1,380 kg y r 0,040 m MEDIDOS; Ktau
 * 0,042-0,070 N m/V del datasheet y R_fase 2,8 ohm), Kp de trabajo esperado
 * 15-26 (escalones 18 y 27); Kd de partida 1,4 Kp_min / w0 = 1,5-2,6
 * V/(rad/s) con w0 = 7,0 rad/s MEDIDO (pendulo colgado, 26/10/2026); por eso
 * la escalera de Kd llega a 3,0. */
static const float EQ_KP[] = { 3.0f, 5.0f, 8.0f, 12.0f, 18.0f, 27.0f, 40.0f };        /* V/rad */
/* (fase 15) Kd sigue mas alla de 3,0 (4, 5, 6): el rebote tras un empujon
 * pide mas amortiguamiento y 3,0 era el tope. Se arranca en 3,0 igual. */
static const float EQ_KD[] = { 0.0f, 0.1f, 0.2f, 0.35f, 0.5f, 0.8f, 1.2f, 2.0f, 3.0f,
                               4.0f, 5.0f, 6.0f };                                       /* V/(rad/s) */
static const float EQ_KV[] = { 0.0f, 0.05f, 0.10f, 0.15f, 0.20f, 0.30f };             /* V/(rad/s) */
static constexpr auto EQ_N_KP            = ((int)(sizeof(EQ_KP) / sizeof(EQ_KP[0])));
static constexpr auto EQ_N_KD            = ((int)(sizeof(EQ_KD) / sizeof(EQ_KD[0])));
static constexpr auto EQ_N_KV            = ((int)(sizeof(EQ_KV) / sizeof(EQ_KV[0])));
/* DECIDIDO 27/10/2026 (alumno): las ganancias con las que el robot se
 * sostuvo 155 s sin caerse (log 261027-205857: err rms 0,54 gr, max 1,48 gr,
 * 0 % saturado, recorrido -9..+5 cm, rumbo FOC1 130 / FOC2 133 gr; la mano lo
 * rozo al principio y despues nada, segun el alumno) pasan a ser las de
 * arranque, con el theta0 automatico a 0,4 y la sujecion de rumbo encendida.
 * Antes: indices 0/0/0 (Kp 3, Kd 0, Kv 0), la escalera de 26 par. 4. Las
 * teclas f/F d/D y/Y A G siguen cambiandolas en marcha; nada se guarda en
 * la NVS. */
static constexpr auto EQ_KP_INICIAL      = 5;            /* Kp 27 */
static constexpr auto EQ_KD_INICIAL      = 8;            /* Kd 3,0 */
static constexpr auto EQ_KV_INICIAL      = 5;            /* Kv 0,30 */

/* Techo de Uq (26 par. 5): 2,8 V = 1,0 A continuos con R_fase 2,8 ohm. El
 * pico de 4,2 V NO se usa en esta fase. La rampa lleva el techo de 0 a 2,8 V
 * en 500 ms al entrar, para que la primera pasada no de un golpe. */
static constexpr auto EQ_TECHO_V         = 2.8f;
static constexpr auto EQ_RAMPA_MS        = 500;
/* Cortes en equilibrio (26 par. 5) */
static constexpr auto EQ_CAIDA_GR        = 20.0f;        /* |pitch - theta0| > 20 gr ... */
static constexpr auto EQ_CAIDA_MS        = 20;           /* ... durante 20 ms seguidos: CORTE_CAIDA */
static constexpr auto EQ_ROLL_GR         = 30.0f;        /* |roll| > 30 gr: CORTE_CAIDA inmediato */
static constexpr auto EQ_IMU_EDAD_MAX_MS = 50;           /* foto de la IMU mas vieja que esto: CORTE_IMU */
static constexpr auto EQ_IMU_EDAD_ENTRAR_MS = 30;        /* para ENTRAR, la foto tiene que ser mas nueva que esto */
static constexpr auto EQ_SAT_FRAC        = 0.98f;        /* "saturada" = |u_avance| >= 98 % del techo de 2,8 V */
static constexpr auto EQ_SAT_MS          = 300;          /* saturada 300 ms seguidos: CORTE_SATURACION */
static constexpr auto EQ_RECORRIDO_GR    = 720.0f;       /* una rueda > 720 gr desde la entrada (0,50 m con r 0,040 m): CORTE_RECORRIDO */
static constexpr auto EQ_DIFERENCIA_GR   = 720.0f;       /* |avance FOC1 - avance FOC2| > 720 gr: CORTE_GIRO.
                                         * CORREGIDO 28/10/2026 (fase 18, cabecera R6): era 360, que con
                                         * la inferencia rumbo = 0,323 a_d son ~58 gr de rumbo; un giro
                                         * mandado de +-45 gr lo rozaba. 720 = ~116 gr de rumbo.
                                         * CORREGIDO 27/10/2026: era 180. Sin control de giro el robot
                                         * gira libre hacia cualquier lado (FOC1 74/FOC2 254 y FOC1 198/
                                         * FOC2 18 en el mismo log 261027-204521) y el corte acababa la
                                         * mitad de las tiradas; ahora hay sujecion de rumbo (abajo) y
                                         * el corte queda solo para un giro de verdad (~media vuelta). */
/* (27/10/2026) THETA0 AUTOMATICO. Con Kp 27, Kd 3 y Kv 0,30 el pitch ya se
 * sujeta (err rms 0,39-0,73 gr) pero el robot se va rodando a velocidad
 * casi constante (ws 1-2,7 rad/s, log 261027-204521): el theta0 de la tecla
 * e no es el punto de equilibrio de verdad (una diferencia de decimas de
 * grado basta) y, sin termino de posicion, la ley lo compensa rodando. La
 * correccion: mientras equilibra, theta0 se mueve despacio en contra del
 * rodar: theta0 -= K_trim x ws x dt (si rueda adelante, theta0 baja, el error
 * sube y la ley empuja mas adelante para echar el cuerpo atras y frenar).
 * Es lo mismo que un termino de POSICION de la rueda con el mismo signo que
 * Kp (Kx = Kp x K_trim, en rad: con Kp 27 y K_trim 0,4 gr/rad, 0,19 V por
 * radian de rueda). Se limita a +-5 gr del theta0 de la e, y el valor
 * corregido se queda para la tirada siguiente (no hace falta repetir e).
 * Tecla A: 0 -> 0,2 -> 0,4 -> 0,8 -> 0 (gr/s por rad/s). */
static const float EQ_TRIM[] = { 0.0f, 0.2f, 0.4f, 0.8f };   /* (gr/s)/(rad/s) = gr por rad de rueda */
static constexpr auto EQ_N_TRIM          = 4;
static constexpr auto EQ_TRIM_INICIAL    = 2;            /* 0,4 */
static constexpr auto EQ_TRIM_MAX_GR     = 5.0f;         /* theta0 no se aleja mas de 5 gr del de la e */
/* (fase 16) QUEDARSE QUIETO: termino de posicion explicito (cabecera, P1-P3).
 *  - Radio de rueda: 0,040 m (rueda de 80 mm con neumatico, medida con regla
 *    por el alumno el 26/10/2026; 26_DISENO_EQUILIBRIO.md par. 4).
 *  - Kx en gr de theta0 por cm de posicion. Referencia: el theta0 automatico
 *    a 0,4 gr por rad de rueda = 0,4 gr / 4 cm = 0,1 gr/cm. La escalera
 *    arranca en 0,02 (el 20 %, como pide el encargo) y sube hasta 0,4: un
 *    lazo de posicion LENTO (periodo de 3-5 s) puede pedir mas Kx que el del
 *    theta0 automatico, que se mecia con ~7 s; el banco decide hasta donde.
 *    Si el robot empieza a mecerse adelante y atras, J (bajar) ANTES de nada.
 *  - Kxd: factor x 2 raiz(Kx / g) en SI (critico del modelo de masa puntual,
 *    inferencia). Factor 1 al encender, tecla B: 1 -> 0 -> 0,5 -> 1.
 *  - Tope de theta0: 8 gr alrededor de theta0_base (el encargo pide 8-10;
 *    con Kx 0,4 gr/cm eso son 20 cm, y el corte de recorrido esta a 50 cm).
 *  - Escalon de la tecla E: +5 cm (adelante) desde donde esta el robot.
 *  - Criterios de la linea EQ POS (los del encargo de la fase 16): escalon,
 *    llegar a |x - x_ref| <= 1 cm en <= 4 s y quedarse dentro de +-2 cm los
 *    10 s siguientes; pulso T, volver a <= 2 cm (se mira que los ultimos 3 s
 *    de una ventana de 10 s esten dentro). */
static constexpr auto EQ_RUEDA_R_M       = 0.040f;
static const float EQ_KX[] = { 0.01f, 0.02f, 0.05f, 0.10f, 0.20f, 0.30f, 0.40f };   /* gr / cm */
static constexpr auto EQ_N_KX            = ((int)(sizeof(EQ_KX) / sizeof(EQ_KX[0])));
static constexpr auto EQ_KX_INICIAL      = 6;            /* 0,40 gr/cm: DECIDIDO 28/10/2026 (alumno), fase 18. Era 1 (0,02) */
/* (28/10/2026, banco) El critico del modelo es DEMASIADO para este robot: con
 * factor 1,0 y Kx 0,30 se cae (theta0 salta 12 gr en 0,6 s). La escalera de la
 * tecla B baja hasta 0,1 para poder meter amortiguamiento sin tumbar el lazo. */
static const float EQ_KXD_FACTOR[] = { 0.0f, 0.1f, 0.25f, 0.5f, 1.0f };   /* x el critico; tecla B cicla en este orden */
static constexpr auto EQ_N_KXD           = 5;
#define EQ_KXD_INICIAL     EQ_POS_KXD_INICIAL   /* indice 0 = factor 0,0: medido que con 1,0 el robot se cae */
static constexpr auto EQ_POS_SIGNO_INICIAL = (+1);       /* el del theta0 automatico; se comprueba en el banco (tecla S) */
/* Filtro de la velocidad para el amortiguamiento Kxd (28/10/2026, banco de la
 * fase 16): la velocidad de la rueda que sale del encoder es ruidosa (+-1 rad/s
 * pasada a pasada) y con Kxd sin filtrar metia en theta0 saltos de ~1 gr cada
 * 100 ms; con Kx 0,30 aquello toco el tope de 8 gr y tumbo el robot. Se
 * amortigua con un pasa-bajos de primer orden de 0,4 s: a 1 Hz quita el 63 %
 * del ruido y al periodo del lazo de posicion (~3,4 s medido) solo cuesta 36
 * grados de fase, que la derivada (90) sigue dejando en amortiguamiento. */
static constexpr auto EQ_POS_TAU_V_S     = 0.4f;

/* (28/10/2026, banco de la fase 16) EL AMORTIGUAMIENTO Kxd NO VALE AQUI, y se
 * deja apagado de arranque: con Kx 0,30 el lazo oscila con un periodo de 3,4 s
 * y +-2,5 cm SIN Kxd (31 s y 98 s sin caerse), y con Kxd al critico se cae a
 * los 5-7 s (logs 261028-123527 y -130844: theta0 pasaba de +12,7 a -0,9 gr en
 * 0,6 s, porque 15-20 cm/s de velocidad dan 4-5 gr de theta0 y el lazo de
 * pitch no llega). La regla 2 raiz(Kx/g) supone un cuerpo rigido sobre las
 * ruedas; este robot ya lleva el amortiguamiento en Kv + Kd. Tecla B lo puede
 * volver a encender para comparar.
 *
 * LO QUE QUEDA: un integrador LENTO sobre theta0_base quita el desfase que
 * deja parado el robot a delta/Kx de la referencia (0,48 gr -> 2,4 cm con
 * Kx 0,20). Tiempo integral 20 s (cinco veces el periodo del lazo, para que no
 * anime la oscilacion) y tope de +-3 gr, con el mismo signo que la P. Se pone
 * a cero al entrar y cada vez que se mueve x_ref. */
static constexpr auto EQ_POS_KXD_INICIAL = 0;            /* indice 0 de EQ_KXD_FACTOR = factor 0,0: Kxd apagado (medido) */
static constexpr auto EQ_POS_TI_S        = 20.0f;
static constexpr auto EQ_POS_INT_MAX_GR  = 3.0f;
static constexpr auto EQ_POS_TH0_MAX_GR  = 8.0f;
static constexpr auto EQ_POS_ESCALON_CM  = 5.0f;
static constexpr auto EQ_G_MS2           = 9.81f;
static constexpr auto EQ_SEG_LLEGA_CM    = 1.0f;         /* escalon: "llega" = |x - x_ref| <= 1 cm */
static constexpr auto EQ_SEG_LLEGA_MAX_S = 4.0f;         /* ... en <= 4 s */
static constexpr auto EQ_SEG_DENTRO_CM   = 2.0f;         /* y despues dentro de +-2 cm (pulso: vuelve a <= 2 cm) */
static constexpr auto EQ_SEG_QUEDA_S     = 10.0f;        /* ... durante 10 s */
static constexpr auto EQ_SEG_NO_LLEGA_S  = 14.0f;        /* escalon sin llegar en 14 s: se cierra el seguimiento */
static constexpr auto EQ_SEG_PULSO_S     = 10.0f;        /* pulso: ventana de 10 s */
static constexpr auto EQ_SEG_PULSO_FIN_S = 3.0f;         /* ... y "vuelve" = los ultimos 3 s dentro de 2 cm */

/* (fase 17, cabecera G1) Ensayo de arranque: rampa de Uq a escalones */
static constexpr auto ARR_PASO_V         = 0.020f;       /* escalon de 20 mV (el del encargo) */
static constexpr auto ARR_PASO_MS        = 250;          /* cada escalon dura 250 ms */
static constexpr auto ARR_UQ_MAX_V       = 1.50f;        /* tope de la rampa: si no arranca aqui, NO ARRANCA (1,5 V / 2,8 ohm = 0,54 A) */
static constexpr auto ARR_GIRA_GR        = 10.0f;        /* "arranca" = 10 gr desde el principio de la rampa (> 2 periodos de 4,3 gr del par de retencion) */
static constexpr auto ARR_QUIETO_GR      = 1.0f;         /* "se para" = menos de 1 gr en la segunda mitad de un escalon */
static constexpr auto ARR_REPOSO_MS      = 1000;         /* 1 s a 0 V antes de cada rampa: mide el ruido de wrel en reposo */
static constexpr auto ARR_POR_SENTIDO    = 3;            /* repeticiones por sentido (el encargo pide 3) */
static constexpr auto ARR_N              = (2 * ARR_POR_SENTIDO);   /* rampas por serie: + - + - + - */
static constexpr auto ARR_RECORRIDO_GR   = 720.0f;       /* corte de la serie: el mismo 720 gr (0,50 m) del equilibrio */
static constexpr auto ARR_OBJ_FOC1       = 0;
static constexpr auto ARR_OBJ_FOC2       = 1;
static constexpr auto ARR_OBJ_LAS_DOS    = 2;
static constexpr auto ARR_OBJ_GIRO       = 3;            /* (fase 18) las dos ruedas en sentidos opuestos: el signo de u_giro, EN EL AIRE */
static constexpr auto ARR_N_OBJ          = 4;
/* (fase 17, cabecera G2) Compensacion de la friccion */
static constexpr auto F17_UF_PASO_V      = 0.020f;       /* teclas 8 / 9 */
static constexpr auto F17_UF_MAX_V       = 1.00f;        /* tope de seguridad de U_f (elegido, no medido) */
/* U_f de arranque (28/10/2026, Bloque 2, log 261028-160441): tension de PARADA de las dos ruedas en el
 * suelo, media de las 8 rampas no descartadas = 0,30 V (sin las 2 dudosas, 0,37). Se toma la
 * baja: quedarse corto es seguro, pasarse puede crear un ciclo limite. La compensacion sigue APAGADA al
 * arrancar (tecla O): esto solo ahorra 15 pulsaciones de 9 tras cada apagado. */
static constexpr auto F17_UF_INICIAL_V   = 0.30f;
static constexpr auto F17_ZM_ENTRA_RAD_S = 0.15f;        /* |wrel| por encima: la compensacion toma el signo */
static constexpr auto F17_ZM_SALE_RAD_S  = 0.075f;       /* |wrel| por debajo: vuelve a 0 (histeresis: no castanetea en reposo) */
/* (fase 17, cabecera G3) Estimador dx/dt sobre 10 pasadas */
static constexpr auto F17_VEL_PASADAS    = 10;
/* (27/10/2026) SUJECION DE RUMBO (el u_giro reservado en 26 par. 8). Lleva
 * las dos ruedas a avanzar lo mismo: u_giro = -(KP x a_d + KD x w_d), con
 * a_d = (avance FOC1 - avance FOC2)/2 en rad y w_d igual con las velocidades
 * (las dos en el sentido "adelante" de cada rueda). Si FOC1 va por delante,
 * u_giro < 0: FOC1 empuja menos y FOC2 mas. Tope de 0,8 V, con la misma rampa
 * de entrada. Tecla G: encender / apagar. */
static constexpr auto EQ_GIRO_MAX_V      = 0.8f;
/* (fase 18, cabecera R3-R7) RUMBO MANDADO. La sujecion de arriba (a_d de las
 * ruedas) se sustituye por un seguidor del rumbo con la IMU. */
static constexpr auto EQ_GIRO_SIGNO      = (+1);         /* +1: u_giro positivo (FOC1 adelante, FOC2 atras) gira el robot a su
                                         * IZQUIERDA (yaw +). INFERENCIA del log 261028-133858 (yaw / a_d =
                                         * +0,323, r2 0,99): FOC1 es la rueda derecha. Se comprueba en el banco. */
static const float EQ_GIRO_KPSI[] = { 1.0f, 2.0f, 3.0f, 4.5f, 6.0f, 8.0f, 10.0f };   /* V/rad de rumbo */
static constexpr auto EQ_N_KPSI          = ((int)(sizeof(EQ_GIRO_KPSI) / sizeof(EQ_GIRO_KPSI[0])));
static constexpr auto EQ_KPSI_INICIAL    = 3;            /* 4,5 V/rad: elegida por la escalera del Bloque 5 (log 261029-120352: 90 gr en 1,03-1,07 s, 1 %; con 3,0 el de +90 tardaba 3,43 s y se quedaba 2,3 gr pasado, log 261029-115619). Era 2 (3,0) */
static const float EQ_GIRO_KR[] = { 0.0f, 0.2f, 0.4f, 0.6f, 0.9f, 1.2f, 1.6f };      /* V/(rad/s) de gz */
static constexpr auto EQ_N_KR            = ((int)(sizeof(EQ_GIRO_KR) / sizeof(EQ_GIRO_KR[0])));
static constexpr auto EQ_KR_INICIAL      = 3;            /* 0,6 V/(rad/s) ~ 0,2 / 0,323 (inferencia) */
static constexpr auto EQ_GIRO_K_ODO      = 0.323f;       /* rumbo = SIGNO x 0,323 x a_d (fuente RUEDAS): INFERENCIA, cabecera R2 */
static constexpr auto GIRO_FUENTE_RV     = 0;            /* yaw del vector de rotacion (con magnetometro) */
static constexpr auto GIRO_FUENTE_GIRO   = 1;            /* gz integrado (solo giroscopo): el de ARRANQUE desde el 29/10/2026 */
static constexpr auto GIRO_FUENTE_RUEDAS = 2;            /* a_d de los encoders x 0,323 */
static constexpr auto GIRO_N_FUENTES     = 3;
static const char *const GIRO_FUENTE_TXT[GIRO_N_FUENTES] = { "IMU", "GIROSCOPO", "RUEDAS" };
static constexpr auto EQ_GIRO_LLEGA_GR   = 2.0f;         /* criterio (a): llegar a +-2 gr */
static constexpr auto EQ_GIRO_FASE1_S    = 6.0f;         /* la linea del escalon sale a los 6 s */
static constexpr auto EQ_GIRO_FASE2_S    = 36.0f;        /* la del sostenido, a los 36 s (30 s de sostener) */
static constexpr auto EQ_GIRO_CORTE_GR   = 30.0f;        /* CORTE_RUMBO: |e| > minimo desde el cambio + 30 gr ... */
static constexpr auto EQ_GIRO_CORTE_MS   = 200;          /* ... durante 200 ms */

/* (fase 19, cabecera A1-A5) La altura: tres posturas de las patas */
static constexpr auto ALT_N              = 3;
static constexpr auto ALT_BAJA           = 0;
static constexpr auto ALT_NOMINAL        = 1;
static constexpr auto ALT_ALTA           = 2;
static const char *const ALT_NOMBRE[ALT_N] = { "BAJA", "NOMINAL", "ALTA" };
/* us de [postura][pata L (S1), pata R (S2)]. DECIDIDO 29/10/2026 (alumno), opcion (b):
 * 2,5 gr dentro de los limites en vigor (L 1265..1582, R 1408..1733), las dos al mismo
 * theta calculado: BAJA -34,5 gr, ALTA -60,5 gr. La NOMINAL es SERVO_NOMINAL_US (fase 13). */
static const int ALT_US[ALT_N][2] = { { 1291, 1708 }, { 1424, 1571 }, { 1556, 1444 } };
static const float ALT_RAMPA_S[] = { 1.0f, 2.0f, 3.0f, 4.0f };   /* s para TODO el recorrido baja <-> alta (tecla *) */
static constexpr auto ALT_N_RAMPA        = 4;
static constexpr auto ALT_RAMPA_INICIAL  = 1;            /* 2 s: el del encargo ("empieza en 2 s y ajustala") */
static constexpr auto ALT_RECORRIDO_GR   = 26.0f;        /* theta calc de BAJA (-34,5) a ALTA (-60,5) */
static constexpr auto ALT_RAMPA_MIN_S    = 0.2f;         /* una rampa nunca mas corta que esto (un resto de pocos us) */
static constexpr auto ALT_TABLA_OFF      = 0;            /* tecla /: la tabla no se aplica (control) */
static constexpr auto ALT_TABLA_SALTO    = 1;            /* al llegar, theta0 y Kd de la tabla de golpe */
static constexpr auto ALT_TABLA_INTERP   = 2;            /* durante la rampa, con el mismo lambda que las patas */
static constexpr auto ALT_TABLA_INICIAL  = ALT_TABLA_INTERP;  /* MEDIDO 29/10/2026: SALTO da golpe en los cambios con la BAJA
                                                (dx 3,7-4,3 cm, err 2,19 gr tras la rampa); INTERPOLA no
                                                (dx 0,9-1,4 cm, err <= 1,34 gr). Volcados 261029-200545 / -200916 */
static const char *const ALT_TABLA_TXT[3] = { "APAGADA", "SALTO", "INTERPOLA" };
static constexpr auto ALT_KD_REF         = 3.0f;         /* Kd de la nominal (escalera de la fase 14, 4273b87) */
static constexpr auto ALT_KD_MIN         = 1.0f;         /* recorte del Kd calculado por postura (seguridad, no medido) */
static constexpr auto ALT_KD_MAX         = 6.0f;         /* = el tope de la escalera de Kd */
static constexpr auto ALT_ERR_MAX_GR     = 5.0f;         /* criterio del cambio: |pitch - theta0| <= 5 gr */
static constexpr auto ALT_ASIENTA_GR     = 2.0f;         /* "asentado" = |err| <= 2 gr (el maximo de una tirada quieta buena,
                                         * criterio 'bien' de 26 par. 4; quieto se han medido 1,4-1,7 gr) */
static constexpr auto ALT_ASIENTA_MAX_S  = 2.0f;         /* criterio: asentado en <= 2 s desde el final de la rampa */
static constexpr auto ALT_FASE1_S        = 5.0f;         /* la linea EQ ALT k sale 5 s despues del final de la rampa */
static constexpr auto ALT_QUIETO_S       = 30.0f;        /* y la de QUIETO, 30 s despues de esa (o de la tecla =) */
static constexpr auto ALT_QUIETO_RMS_GR  = 1.0f;         /* criterio: pitch rms <= 1 gr ... */
static constexpr auto ALT_QUIETO_DX_CM   = 1.60f;        /* ... y vaiven <= el de la nominal (fase 17, 1,60 cm) */
static constexpr auto ALT_E_DESV_MAX_GR  = 1.5f;         /* toma de theta0 en equilibrio: mas desviacion en 1 s = se movia.
                                           Era 1,0: en la ALTA el robot vibra (desv 0,95-1,19 gr) y 5 de 7
                                           tomas se rechazaban con la media dentro de 6,37-6,74 gr. SIN PROBAR */
static constexpr auto PEND_MS            = 12000;        /* tecla 7: 12 s de captura del giroscopo */
static constexpr auto PEND_N             = 1400;         /* muestras (12 s a 100 Hz, con margen) */
static constexpr auto PEND_HIST_RAD_S    = 0.05f;        /* histeresis del paso por cero */
static constexpr auto PEND_PICO_MIN_RAD_S = 0.15f;       /* una media oscilacion vale si su pico pasa de esto */
static constexpr auto PEND_MIN_MEDIAS    = 4;            /* menos medias oscilaciones validas = no se da T */
/* Condiciones para entrar con q (26 par. 5) */
static constexpr auto EQ_ENTRAR_ERR_GR   = 5.0f;         /* |pitch - theta0| < 5 gr */
static constexpr auto EQ_ENTRAR_ROLL_GR  = 10.0f;        /* |roll| < 10 gr */
/* Tecla e: theta0 = media del pitch durante 1 s (26 par. 3) */
static constexpr auto EQ_TH0_MAX_GR      = 15.0f;        /* |media| <= 15 gr */
static constexpr auto EQ_TH0_DESV_MAX_GR = 0.5f;         /* desviacion <= 0,5 gr (si no, no estaba quieto) */
static constexpr auto EQ_TH0_MS          = 1000;
/* Tecla r: signos de las ruedas rodando el robot a mano (26 par. 3) */
static constexpr auto EQ_RUEDAS_MS       = 3000;         /* ventana para rodarlo unos 10 cm hacia delante */
static constexpr auto EQ_RUEDAS_MIN_GR   = 60.0f;        /* cada rueda tiene que girar al menos esto */
static constexpr auto EQ_RUEDAS_COC_MIN  = 0.8f;         /* 0,8 <= |d1|/|d2| <= 1,25: las dos ruedas giran lo mismo */
static constexpr auto EQ_RUEDAS_COC_MAX  = 1.25f;
/* (fase 14, commit 2) SIGNOS "ADELANTE" DE LAS RUEDAS, MEDIDOS: ya no hace
 * falta la tecla r en cada arranque. Medidos con r tres veces con el mismo
 * resultado (FOC1 hacia atras = -1, FOC2 hacia delante = +1, por el espejo):
 * logs device-monitor-261027-185623 (Bloque 0, d -174,4 / +191,8 gr),
 * 261027-191141 (-194,2 / +212,4) y 261027-191733 (-202,5 / +238,4), y el
 * Bloque 1 (inclinar morro abajo) llevo las dos ruedas hacia delante con
 * ellos (261027-191141 y -191733). Valen con el sentido del encoder de la
 * NVS con el que se midieron: CCW (-1) en los dos; si la NVS se regraba con
 * otro sentido, q lo rechaza (EQRZ_SENTIDO) y hay que volver a medir con r.
 * La tecla r queda como COMPROBACION: dice si lo medido coincide con esto.
 * Nota (26/10-27/10/2026): en las seis r, FOC2 giro siempre un 10-30 % mas
 * que FOC1 (|d1|/|d2| 0,68-0,91): el robot se curva hacia FOC1 al rodarlo o
 * las ruedas no son iguales; sin explicar, se vigila en el equilibrio. */
static const int EQ_SIGNO_INICIAL[2]     = { -1, +1 };
static const int EQ_SIGNO_DIR_INICIAL[2] = { -1, -1 };   /* sentido de la NVS al medirlos (CCW) */
/* Registro y vigilancia */
static constexpr auto EQ_LINEA_MS        = 100;          /* una linea EQ cada 100 ms en equilibrio */
static constexpr auto EQ_PERRO_MS        = 50;           /* el lazo lleva 50 ms sin pasada: EN a 0 */
static constexpr auto EQ_PERRO_TICK_MS   = 10;           /* el perro mira cada 10 ms */
static constexpr auto EQ_CRUCE_HIST_GR   = 0.3f;         /* histeresis de los cruces por cero del error (que el ruido no cuente) */
/* (fase 15) PULSO DE PAR REPETIBLE (tecla T, solo en equilibrio). Suma +A
 * voltios a la u comun de las dos ruedas durante EQ_PULSO_MS y graba el error
 * de cada pasada durante EQ_PULSO_VENTANA_MS; luego la tarea de informe saca
 * de ese registro el pico A, el rebote B y B/A (linea EQ T).
 *  - Amplitudes (tecla U): 0,5 / 1,0 / 1,5 / 2,0 V, empezando por la mas
 *    pequena (seguridad: no se sube hasta que la pequena se recupere limpia).
 *    Escala: con Kp 27 V/rad, 1 V es lo que la ley pone ante un error de
 *    1/27 rad = 2,1 gr, o sea del orden de los empujones de la fase 14
 *    (2,8-6,2 gr). En reposo la u llega a 1,14-1,31 V (EQ FIN, logs del
 *    27-28/10): con 1,5 V el total roza el techo de 2,8 V y con 2,0 V lo pasa
 *    (se recorta: el pulso real es menor; la linea lo dice con 'sat').
 *  - 150 ms: un sexto del periodo del pendulo colgado (0,90 s, MEDIDO), corto
 *    frente a la recuperacion (~2 s): actua como un golpe, no como un empuje
 *    sostenido; y por debajo de los 300 ms del CORTE_SATURACION, asi que el
 *    pulso por si solo no puede disparar ese corte (ni con 2,0 V).
 *  - 4 s de registro: el doble de los 2 s del criterio de vuelta.
 *  - Signo: siempre +A (empuja las ruedas adelante); con eso el cuerpo se va
 *    primero hacia atras. Un solo sentido = una sola entrada, repetible; el
 *    otro sentido queda sin medir (limite declarado). */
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
static constexpr auto EQ_PULSO_BA_MAX    = 0.5f;         /* criterio de la fase 15: B/A <= 0,5 */

/* ------------------ AS5600 que no confunde un fallo con un angulo -------- */
/* Ademas de lo de la fase 10 (devolver el ultimo angulo bueno y contar el
 * fallo), MIDE lo que dura la lectura I2C: es el trozo que hay que desglosar
 * para saber en que se van los 1,13 ms del lazo. Solo la llama la tarea del
 * lazo (y el init, antes de arrancar las tareas). */
/* ---------- (robot) Tabla de correccion del encoder (decision del alumno) ----------
 * DECIDIDO 26/10/2026 (alumno): los imanes pegados quedaron algo descentrados y
 * el angulo del AS5600 no es lineal a lo largo de la vuelta (prueba 'x', log
 * 261026-165657: tramos de 1/11 de vuelta entre 26,5 y 39,4 grados en FOC1 y
 * entre 28,4 y 38,4 en FOC2, cuando todos tendrian que medir 32,73). No se
 * desmonta nada: se corrige por programa. La tabla guarda, para LUT_N trozos
 * de la vuelta del encoder, el error medido (rad de eje); al leer se resta
 * interpolando entre trozos. Se mide con 'l' (lazo abierto, ida y vuelta para
 * cancelar el retraso del rotor) y se graba en la NVS con 'L'. */
static constexpr auto LUT_N              = 64;

/* --------------------- Drivers, motores y encoders ----------------------- */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },   /* IN1 7, IN2 6, IN3 5, EN 4 (continuidad 06/10/2026) */
    { "FOC2", 18, 17, 16, 15, 1 },   /* IN1 18, IN2 17, IN3 16, EN 15 */
};

/* -------------------------------- Servos --------------------------------- */
typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "ARRANCANDO", "LAZO", "CALIBRANDO" };
static constexpr auto ESPERA_CAL_MS      = 3000;        /* aviso -> manos fuera -> initFOC() (como la fase 10) */

/* (robot) Prueba de linealidad del encoder ('x'): el campo da UNA vuelta de
 * eje entera en lazo abierto (11 vueltas electricas) y se apunta lo que mide
 * el encoder al final de cada vuelta electrica. Cada tramo tendria que medir
 * 360/11 = 32,73 grados; si los tramos varian mucho alrededor de la vuelta,
 * el encoder no es lineal (iman descentrado o inclinado), que es lo que haria
 * fallar la comprobacion de pares de polos aunque la vuelta entera mida 360. */
static constexpr auto LIN_TRAMOS         = PARES_POLOS;
static constexpr auto LIN_PASOS_TRAMO    = 250;          /* pasos del campo por vuelta electrica */
static constexpr auto LIN_PASO_MS        = 4;            /* 250 x 4 ms = 1 s por tramo, 11 s por motor */

/* (fase 14) Motivo de la linea EQ FIN: 0 tecla q, 1 ESPACIO, EQM_CORTE + corte_t */
static constexpr auto EQM_TECLA_Q        = 0;
static constexpr auto EQM_ESPACIO        = 1;
static constexpr auto EQM_CORTE          = 16;

/* ===================== (FASE 20) MANDO: constantes y lo compartido ==========
 * Diseno: _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md (§2 estados, §4 velocidad).
 * La tarea de informe (nucleo 1) deja los objetivos del stick (g_md_v_obj,
 * g_md_w_obj); el LAZO (nucleo 0) decide si el enlace vale mirando la hora de
 * la foto del mando, hace las rampas, mueve x_ref y el rumbo de referencia, y
 * deja sus valores para la linea C. En MANUAL nada de esto actua: la ley es la
 * de la fase 19 al pie de la letra. */
/* (B4, 30/10/2026) El enlace lo decide la CONEXION BLE, no la edad del informe:
 * el mando de Xbox solo informa cuando algo cambia (huecos de hasta 80 s con el
 * stick quieto, log 261030-122105). La perdida sin aviso la detecta el
 * supervision timeout pedido al mando (500 ms, ver mando_bp32.c). */
/* Velocidad maxima unica (DECIDIDO 30/10/2026, alumno: sin cruceta, controles mas simples).
 * Medida en el banco: 0,111 m/s reales a tope (+11 %). */
static constexpr auto MANDO_V_MAX_M_S       = 0.10f;
static constexpr auto MANDO_W_MAX_GRS       = 30.0f;    /* los escalones de 30 gr llegan en 0,95-1,28 s */
static constexpr auto MANDO_ACEL_M_S2       = 0.10f;    /* inclinacion atan(a/g) = 0,6 gr */
static constexpr auto MANDO_FRENA_M_S2      = 0.20f;    /* 1,2 gr; de 0,10 a 0 en 0,5 s y 2,5 cm */
static constexpr auto MANDO_ACEL_W_GRS2     = 60.0f;
static constexpr auto MANDO_FRENA_W_GRS2    = 120.0f;
static constexpr auto MANDO_ZONA_MUERTA     = 0.15f;    /* por eje, reescalada */
static constexpr auto MANDO_CENTRADO        = 0.15f;    /* "centrado" = los dos ejes por debajo (B4: el mando reposa en 0,07-0,09; era 0,10) */
static constexpr auto MANDO_SIGNO_V         = (+1);     /* stick adelante (axis_y < 0) = avance +; se comprueba en B4 */
static constexpr auto MANDO_SIGNO_W         = (+1);     /* stick a la izquierda (axis_x < 0) = giro a la izquierda (psi +) */
static constexpr auto MANDO_SEG_CONGELA_CM  = 5.0f;     /* |x - x_ref| mayor: x_ref deja de avanzar */
static constexpr auto MANDO_SEG_CORTE_CM    = 25.0f;    /* CORTE_SEGUIMIENTO ... */
static constexpr auto MANDO_SEG_CORTE_MS    = 500;      /* ... durante 500 ms */
static constexpr auto MANDO_PSI_CONGELA_GR  = 10.0f;    /* |e_psi| mayor: el rumbo de referencia deja de avanzar */
static const char *const ARR_NOMBRE[ARR_N_OBJ] = { "FOC1", "FOC2", "LAS DOS", "GIRO" };

/* (robot) Medida de la tabla de correccion del encoder del motor m ('l').
 * Lazo ABIERTO a V_ALINEACION_CAL: el campo da una vuelta de eje entera hacia
 * delante y otra hacia atras, despacio. En cada paso se compara el angulo
 * crudo del encoder con el que manda el campo (angulo electrico / 11). El
 * rotor va algo retrasado respecto al campo por el rozamiento, pero el retraso
 * cambia de signo al volver: promediando ida y vuelta se cancela y queda solo
 * el error del encoder. Se agrupa en LUT_N trozos del angulo CRUDO y se quita
 * la media (el desfase constante lo absorbe la calibracion 'c').
 * Mueve la rueda DOS VUELTAS (ida y vuelta): ruedas en el aire. */
static constexpr auto LUTM_PASOS        = 1100;          /* pasos por vuelta de eje (100 por vuelta electrica) */
static constexpr auto LUTM_PASO_MS      = 5;

/* ===================== (FASE 20) MANDO Y ARRANQUE AUTONOMO ====================
 * Diseno: _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md. Corre en la tarea de informe
 * (nucleo 1, cada 10 ms) con mando_tick(). Los pasos de la cadena i s g q se
 * piden con enviar(ORD_...) como si fueran teclas, y el avance se decide
 * mirando el estado global (g_estado, g_eq, las patas), no los avisos.
 *
 *  VENTANA 8 s (tecla o BOOT = MANUAL) -> COMPROBAR -> PREPARAR (i, s, NOMINAL,
 *  theta0 de la tabla) -> ESPERA_ERGUIDO (sin par, 2 s erguido) -> MOTORES (g)
 *  -> ENTRAR (0,5 s erguido + q) -> QUIETO <-> CONDUCE, ALTURA -> CORTADO (A 1 s
 *  re-arma) ; ABORTADO (patas sueltas, solo se sale apagando) ; MANUAL.
 * ========================================================================== */
static constexpr auto AUTO_VENTANA_MS        = 8000;
static constexpr auto AUTO_ESPERA_PATAS_MS   = 1500;
static constexpr auto AUTO_PREPARAR_MAX_MS   = 6000;
static constexpr auto AUTO_ERGUIDO_MS        = 2000;
static constexpr auto AUTO_RECHEQUEO_MS      = 500;
static constexpr auto AUTO_G_MAX_MS          = 6000;
static constexpr auto AUTO_PIERDE_ERGUIDO_MS = 1000;
static constexpr auto AUTO_RECHAZOS_MAX      = 3;
static constexpr auto AUTO_Q_ESPERA_MS       = 300;      /* lo que se espera a que la q abra la sesion */
static constexpr auto AUTO_ERG_PITCH_GR      = 3.0f;
static constexpr auto AUTO_ERG_ROLL_GR       = 10.0f;
static constexpr auto AUTO_ERG_GY_GRS        = 20.0f;
static constexpr auto AUTO_IMU_EDAD_MS       = 30;
static constexpr auto MANDO_CENTRADO_MS      = 1000;
static constexpr auto MANDO_A_MANTENER_MS    = 1000;
static constexpr auto MANDO_BOOT_EMPAREJAR_MS = 5000;
static constexpr auto MANDO_QQ_MS            = 1000;
static constexpr auto MANDO_STICK_LINEA_MS   = 500;
static constexpr auto MANDO_TRAMO_FIN_MS     = 2000;
static constexpr auto MANDO_N_TRAMOS         = 16;
static constexpr auto BOOT_GPIO              = GPIO_NUM_0;   /* boton BOOT de la DevKitM-1 (0 = pulsado) */
static constexpr auto NVS_CLAVE_MANDO        = "mando_mac";  /* direccion del mando emparejado (6 bytes) */

/* ================================ main =================================== */

/* (fase 20) GUARDIAN DE REINICIOS: sobrevive a los reinicios por software (no
 * a un apagado). Panico, perro guardian o brownout seguidos: el arranque
 * autonomo no se hace (ABORTADO) y con 3 seguidos no se arranca el BLE, que es
 * lo nuevo y lo primero de lo que sospechar. Un encendido normal lo pone a 0. */
static constexpr auto RTC_MAGIA_MANDO = 0x56454741u;   /* "VEGA" */

/* ---------------------------------------------------------------------------------------------
 * (fase 21) LAS TAREAS, EN UN SOLO SITIO. Los numeros son los de siempre (app_main y
 * mando_bp32.c); aqui solo se les pone nombre. Nucleo 0 = solo el lazo; nucleo 1 = el resto.
 *   tarea      stack  prio  nucleo  por que
 *   lazo        8192     5     0    la vuelta de equilibrio (3 ms nominal): ordenes, ley, FOC,
 *                                   cortes. Sola en su nucleo para que nada le robe tiempo
 *   perro       2048    11     1    vigila que el lazo pase; si no pasa en EQ_PERRO_MS corta.
 *                                   La prioridad mas alta: tiene que poder interrumpir a todos
 *   imu         4096    10     1    vacia la IMU (SH2) al bajar H_INTN; alta para que la foto
 *                                   de la IMU llegue al lazo con poca edad
 *   bt          8192     3     1    Bluepad32/BTstack (mando_bp32.c; el numero esta alli)
 *   informe     6144     2     1    lineas de 1 s, teclado, tick de los servos (10 ms) y la
 *                                   maquina del mando/arranque autonomo
 *   vigilante   3072     1     1    sondeo del 0x36 en los dos buses I2C (tecla z)
 * ------------------------------------------------------------------------------------------- */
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

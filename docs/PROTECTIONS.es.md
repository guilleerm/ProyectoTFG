# Protecciones y cortes

[English](PROTECTIONS.md) · **Español**

Todos los cortes automáticos, paradas manuales y enclavamientos de seguridad presentes en `src/`, con su umbral y el lugar donde se definen. Las constantes están en `src/config/vega_config.h` (abreviado `config.h:N` más abajo) y la lógica en `src/lazo/vega_lazo.cpp` (abreviado `lazo.cpp:N`).

**Qué hace un corte.** Todos los cortes automáticos pasan por `cortar()` (`lazo.cpp:445-453`): cierra la sesión de equilibrio si hay una abierta (`eq_cerrar`, que devuelve los motores a modo ángulo a 2,8 V, `lazo.cpp:367-420`), quita el par de los dos motores (`parar_todo` → `motor.disable()`, `lazo.cpp:423-439`), detiene el ensayo de 10 minutos, pone el estado en `ARMADO`, incrementa el contador de cortes y envía un aviso `AV_CORTE` con el motivo y el valor medido. Las patas mantienen su posición (`lazo.cpp:422`). Los motivos son la enumeración `corte_t` (`src/config/vega_tipos.h:170-175`) y sus textos de consola están en `src/ui/vega_avisos.cpp:58-70`.

- [1. Cortes de equilibrio](#1-cortes-de-equilibrio)
- [2. Cortes de motor (cualquier estado en lazo cerrado)](#2-cortes-de-motor-cualquier-estado-en-lazo-cerrado)
- [3. Perro guardián y parada manual](#3-perro-guardián-y-parada-manual)
- [4. Enclavamientos: condiciones para entrar en equilibrio](#4-enclavamientos-condiciones-para-entrar-en-equilibrio)
- [5. Límites de tensión](#5-límites-de-tensión)
- [6. Salvaguardas del arranque y del mando](#6-salvaguardas-del-arranque-y-del-mando)
- [7. Otras protecciones](#7-otras-protecciones)

---

## 1. Cortes de equilibrio

Se evalúan en cada pasada al final de `eq_ley()`, después de fijar las tensiones de las ruedas de esa pasada (`lazo.cpp:854-855`); la comprobación de la IMU se hace antes, previa a la ley (`lazo.cpp:739-742`). Implementación: `ley_cortes`, `lazo.cpp:667-707`.

| Corte | Condición | Umbral | Persistencia | Definido en | Comprobado en |
|---|---|---|---|---|---|
| `CORTE_IMU` (IMU sin datos) | foto no válida o antigüedad > límite; antigüedad = ahora − llegada más antigua entre el vector de rotación y el giroscopio (`src/hw/vega_imu.cpp:382-389`) | 50 ms | inmediato | `EQ_IMU_EDAD_MAX_MS`, `config.h:214` | `lazo.cpp:739-742` |
| `CORTE_CAIDA` (alabeo) | \|roll\| > límite | 30° | inmediato | `EQ_ROLL_GR`, `config.h:213` | `lazo.cpp:669` |
| `CORTE_CAIDA` (caída) | \|pitch − θ₀\| > límite | 20° | 20 ms seguidos | `EQ_CAIDA_GR`, `EQ_CAIDA_MS`, `config.h:211-212` | `lazo.cpp:670-678` |
| `CORTE_SATURACION` | tensión de avance pedida \|u_av + u_c\| ≥ 98 % de 2,8 V (antes del recorte; usa el techo completo, no el de la rampa) | 2,744 V | 300 ms seguidos | `EQ_SAT_FRAC`, `EQ_SAT_MS`, `config.h:215-216` | indicador `lazo.cpp:814`; corte `679-687` |
| `CORTE_RECORRIDO` (recorrido) | cualquiera de las ruedas ha avanzado más que el límite desde la entrada | 720° (*"0,50 m con r 0,040 m"*) | inmediato | `EQ_RECORRIDO_GR`, `config.h:217` | `lazo.cpp:689-691` — **solo fuera del modo mando** (`688`) |
| `CORTE_GIRO` (giro) | \|a₀ − a₁\| > límite (las ruedas han divergido) | 720° | inmediato | `EQ_DIFERENCIA_GR`, `config.h:218` | `lazo.cpp:692` — solo fuera del modo mando |
| `CORTE_RUMBO` (error de rumbo) | seguidor de rumbo activado, rampa de entrada terminada y \|e_ψ\| > (mínimo de \|e_ψ\| desde el último cambio de referencia) + límite | +30° | 200 ms seguidos | `EQ_GIRO_CORTE_GR`, `EQ_GIRO_CORTE_MS`, `config.h:286-287` | `lazo.cpp:694-706` |
| `CORTE_SEGUIMIENTO` (seguimiento) | modo mando y \|x − x_ref\| > límite | 25 cm | 500 ms seguidos | `MANDO_SEG_CORTE_CM`, `MANDO_SEG_CORTE_MS`, `config.h:373-374` | `ley_mando`, `lazo.cpp:549-557` |

En modo mando, los cortes de recorrido y de giro se sustituyen por el corte de seguimiento, ya que se espera que el robot se aleje de su punto de entrada.

---

## 2. Cortes de motor (cualquier estado en lazo cerrado)

`lazo_cortes_motor()` (`lazo.cpp:1319-1335`) se ejecuta en cada pasada mientras el estado es `LAZO`, para cada motor; la comprobación de pasada larga se hace al final de cada pasada (`lazo.cpp:1459`, `1471-1473`).

| Corte | Condición | Umbral | Definido en | Notas |
|---|---|---|---|---|
| `CORTE_ERROR` | \|objetivo − ángulo del eje\| > límite | 40° (180° durante el ensayo de bloqueo) | `CORTE_ERR_RAD`, `CORTE_ERR_BLOQUEO_RAD`, `config.h:91-92` | No se aplica durante una sesión de equilibrio (ahí el objetivo es una tensión) ni a las ruedas en el ensayo de arranque (`lazo.cpp:1325`). Pista en la consola: *"sentido o cero mal?"* (`src/ui/vega_avisos.cpp:58`). |
| `CORTE_I2C` (fallo del encoder) | lecturas fallidas consecutivas del AS5600 ≥ límite | 5 | `CORTE_I2C_SEGUIDAS`, `config.h:95` | Los fallos se cuentan en `AS5600Seguro::getSensorAngle()`, que mientras tanto devuelve el último ángulo válido (`src/hw/vega_hw.cpp:142-147`). |
| `CORTE_VELOCIDAD` | \|velocidad del eje\| > límite | 20 rad/s | `CORTE_VEL_RAD_S`, `config.h:93` | Se cuenta en **pasadas consecutivas** (`g_vel_alta_ms[i]++` por pasada, comentario *"Pasadas seguidas"*, `lazo.cpp:441-442`, `1330-1332`) frente a `CORTE_VEL_MS` = 100 (`config.h:94`). El nombre de la constante y el texto de la consola dicen «100 ms», pero con el periodo de 3 ms la ventana es de 100 pasadas, es decir, más de 100 ms. |
| `CORTE_PASADA` (pasada larga) | tiempo de cálculo de una pasada > límite | 20 ms | `CORTE_PASADA_US`, `config.h:96` (*"el lazo bloqueado (el tope real del I2C es 200 ms)"*) | Solo actúa en `LAZO`. |

---

## 3. Perro guardián y parada manual

Estos mecanismos actúan **directamente sobre los pines EN** de los drivers, sin esperar al lazo.

| Mecanismo | Disparo | Acción | Dónde |
|---|---|---|---|
| Tarea del perro guardián `perro` (núcleo 1, prioridad 11) | ley de equilibrio activa y `pasadas_total` sin cambios durante 50 ms, comprobado cada 10 ms | `hw_quitar_en()` (EN de FOC1 y FOC2 a 0), `eq.on = 0`, avisa al lazo; cuando el lazo vuelve a ejecutarse corta con `CORTE_PERRO` | `EQ_PERRO_MS`, `EQ_PERRO_TICK_MS`, `config.h:221-222`; `tarea_perro`, `lazo.cpp:1485-1504`; atendido en `lazo_perro_pendiente`, `lazo.cpp:1294-1301` |
| Tecla ESPACIO | pulsación | `hw_quitar_en()` de inmediato en la tarea de informe y después `ORD_PARAR` al lazo (cierra el equilibrio, `motor.disable()`, → `ARMADO`) | `tecla_parar`, `src/ui/vega_ui.cpp:605-611`; `orden_parar`, `lazo.cpp:1188-1205` |
| LB + RB en el mando | los dos botones superiores pulsados | `mando_matar()` desde el hilo de BLE: `hw_quitar_en()` y `ORD_PARAR`; la máquina de estados pasa a `CORTADO` | `src/mando/mando_bp32.c:305`; `src/mando/vega_mando.cpp:239-247`, `389-397` |
| ESPACIO durante el arranque autónomo | `PREPARAR` … `ENTRAR` | máquina de estados → `CORTADO` | `src/mando/vega_mando.cpp:353-356` |

`hw_quitar_en()`: `src/hw/vega_hw.cpp:105-109`. El mensaje de arranque advierte de que ESPACIO quita el par, no la tensión de alimentación (`src/main.cpp:405-406`).

---

## 4. Enclavamientos: condiciones para entrar en equilibrio

`eq_entrar()` (`lazo.cpp:864-886`) rechaza `q` salvo que se cumplan todas estas condiciones:

| Condición | Umbral | Definida en |
|---|---|---|
| motores en `LAZO` (lazo cerrado), sin ensayo de 10 min, de bloqueo ni de arranque en curso | — | `lazo.cpp:867-870` |
| signos de las ruedas medidos (`r`) y sentido del encoder igual al observado durante `r` | — | `lazo.cpp:871-874` |
| θ₀ tomado (`e`) | — | `lazo.cpp:875` |
| frecuencia de la IMU pedida = frecuencia aplicada | — | `lazo.cpp:876` |
| foto de la IMU válida y reciente | antigüedad < 30 ms | `EQ_IMU_EDAD_ENTRAR_MS`, `config.h:208` |
| cerca de la consigna | \|pitch − θ₀\| < 5° | `EQ_ENTRAR_ERR_GR`, `config.h:206` |
| sin inclinación lateral | \|roll\| < 10° | `EQ_ENTRAR_ROLL_GR`, `config.h:207` |
| las dos patas enganchadas, sin rampa de altura en curso | — | `lazo.cpp:885-886` |

Filtrado de órdenes en `aplicar_orden()` (`lazo.cpp:1212-1245`): fuera de MANUAL solo se aceptan las órdenes del programa final (`orden_del_final`, `994-1003`); durante el equilibrio se rechazan los ensayos, las calibraciones, las escrituras en la NVS y las órdenes de los servos; mientras se ejecuta el ensayo de arranque solo se aceptan la parada y la conmutación de la vigilancia del I²C.

---

## 5. Límites de tensión

| Límite | Valor | Dónde |
|---|---|---|
| Techo de equilibrio, en rampa de 0 al valor completo en 500 ms al entrar | 2,8 V | `EQ_TECHO_V`, `EQ_RAMPA_MS`, `config.h:180-181`; `lazo.cpp:745-791` |
| Límite de la biblioteca fijado al entrar (segundo recorte) | 2,8 V | `lazo.cpp:898` |
| Parte de la tensión de giro | ±0,8 V y ≤ techo − \|u\| | `EQ_GIRO_MAX_V`, `config.h:262`; `lazo.cpp:656-662` |
| Escalones de U_q seleccionables fuera del equilibrio (`+`/`-`) | 2,0 / 2,8 / 4,2 V, arranque en 2,8 V | `UQ_ESCALON`, `config.h:66-69` |
| Escalón de pico de 4,2 V, vuelve solo a 2,8 V al cabo de | 10 s | `T_PICO_MS`, `config.h:70`; `lazo_pico`, `lazo.cpp:1338-1352` |
| Límite de tensión del driver (senoide sin recorte hasta 4,2 V) | 8,4 V | `V_LIMITE_DRIVER`, `config.h:57` |

---

## 6. Salvaguardas del arranque y del mando

| Salvaguarda | Regla | Dónde |
|---|---|---|
| Contador de reinicios anómalos (memoria RTC) | lo incrementan un pánico, un perro guardián de interrupción/tarea/otro o una caída de tensión; cualquier otro reinicio lo pone a cero | `src/main.cpp:119-127` |
| BLE desactivado | tras ≥ 3 reinicios anómalos consecutivos (el teclado sigue funcionando) | `src/main.cpp:331-339` |
| Arranque autónomo abortado | ≥ 1 reinicio anómalo, IMU no lista o sin datos recientes (≥ 30 ms), ceros de motor de la NVS no válidos, sentido de la NVS ≠ signos medidos, tabla de alturas distinta de `INTERPOLA`, errores I²C de los encoders durante la ventana de 8 s | `md_comprobar`, `src/mando/vega_mando.cpp:542-567` |
| Erguido antes de arrancar los motores | \|pitch − θ₀\| < 3°, \|roll\| < 10°, \|gy\| < 20 °/s, IMU < 30 ms, durante 2 s | `config.h:398-402`; `src/mando/vega_mando.cpp:178-190`, `639-643` |
| Cae antes de entrar en equilibrio | no erguido durante 1 s estando en `ENTRAR` → parada, `CORTADO` | `AUTO_PIERDE_ERGUIDO_MS`, `config.h:405`; `src/mando/vega_mando.cpp:670-676` |
| `q` rechazada 3 veces | → `ABORTADO` | `AUTO_RECHAZOS_MAX`, `config.h:407`; `src/mando/vega_mando.cpp:687-692` |
| Equilibrio perdido en modo mando | → parada, `CORTADO`; solo se rearma manteniendo A durante 1 s con los motores apagados | `src/mando/vega_mando.cpp:703-709`, `719-739` |
| Stick no centrado al (re)conectar | se ignora hasta que esté centrado durante 1 s | `MANDO_CENTRADO_MS`, `config.h:368`; `src/mando/vega_mando.cpp:418-433` |
| Cambio de altura desde el mando | solo parado, con el stick suelto y las referencias a 0 durante 1 s | `MANDO_ALTURA_REF0_US`, `config.h:380`; `src/mando/vega_mando.cpp:471-483` |
| Emparejar / olvidar el mando (escrituras en flash) | solo con los motores sin par | `src/mando/vega_mando.cpp:220-236`, `325-333` |

---

## 7. Otras protecciones

| Protección | Regla | Dónde |
|---|---|---|
| Recorte del pulso de los servos | cada pulso se limita al recorrido mecánico de la pata: izq. `[1265, 1582]` µs, der. `[1408, 1733]` µs | `SERVO_MIN_US`, `SERVO_MAX_US`, `config.h:305-306`; `servo_us_limitado`, `src/hw/vega_hw.cpp:229-234` |
| Servos en silencio al arrancar | LEDC configurado con ciclo de trabajo 0 hasta `s` | `src/hw/vega_hw.cpp:242-272` |
| Coherencia de la marca de tiempo de la IMU | muestra con más de 200 ms de antigüedad → se usa el tiempo de llegada y se cuenta como no válida | `IMU_EDAD_MUESTRA_MAX_US`, `config.h:126`; `src/hw/vega_imu.cpp:169-173` |
| Cambio de frecuencia de la IMU | solo se aplica fuera del equilibrio | `src/hw/vega_imu.cpp:322` |
| Batería baja | aviso en la consola por debajo de 10,5 V (solo aviso, sin corte) | `AVISO_BAT_V`, `config.h:143`; `src/ui/vega_ui.cpp:891-906` |
| Techo del ADC de la batería | pin ≥ 3100 mV se trata como saturado (sin valor) | `ADC_TECHO_MV`, `config.h:142`; `src/hw/vega_hw.cpp:382-383` |
| Filtro de eco del teclado | se ignoran los 3 primeros segundos, se descartan > 2 bytes en 10 ms y el mismo byte repetido en menos de 60 ms | `config.h:422-424`; `src/ui/vega_ui.cpp:804-806` |
| Ensayo de pánico `P P` | se rechaza con los motores habilitados | `src/ensayos/vega_ensayos.cpp:550-556` |
| Indicador `en_marcha` de la NVS | se pone a 1 mientras los motores tienen par, de modo que una pérdida de alimentación en marcha se notifica en el siguiente arranque | `src/hw/vega_nvs.cpp:9`; `src/main.cpp:162-165`; `lazo.cpp:438`, `947` |

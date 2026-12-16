# Ley de control de equilibrio

[English](CONTROL.md) · **Español**

La ley exactamente como está implementada en `eq_ley()` (`src/lazo/vega_lazo.cpp:716-856`), con todas las constantes tomadas de `src/config/vega_config.h` salvo que se indique otra cosa. Se ejecuta una vez por pasada del lazo (véase [ARCHITECTURE.es.md §4](ARCHITECTURE.es.md#4-la-pasada-del-lazo-de-control)), antes de `loopFOC()`/`move()`.

Los motores se gobiernan en **modo par por tensión**: al entrar en equilibrio cada motor pasa a `MotionControlType::torque` con `TorqueControlType::voltage`, de modo que `target` es la tensión del eje q $U_q$ en voltios (`src/lazo/vega_lazo.cpp:896-902`, `1062`).

- [1. Señales](#1-señales)
- [2. Término de equilibrio](#2-término-de-equilibrio)
- [3. Compensación de fricción](#3-compensación-de-fricción)
- [4. Techo de tensión y rampa de entrada](#4-techo-de-tensión-y-rampa-de-entrada)
- [5. Término de rumbo (guiñada)](#5-término-de-rumbo-guiñada)
- [6. Tensiones de las ruedas](#6-tensiones-de-las-ruedas)
- [7. Consigna theta0: mantenimiento de posición, autoajuste y tabla de alturas](#7-consigna-theta0-mantenimiento-de-posición-autoajuste-y-tabla-de-alturas)
- [8. Referencias del mando](#8-referencias-del-mando)
- [9. Ganancias en el arranque](#9-ganancias-en-el-arranque)

---

## 1. Señales

| Símbolo | Significado | Unidad | Origen |
|---|---|---|---|
| $\theta$ | cabeceo (pitch), en el sistema de referencia del robot | ° | foto de la IMU `f.pitch_gr` |
| $g_y$ | velocidad de cabeceo (giroscopio calibrado, rotado al sistema del robot); *"+ mientras el morro baja"* | rad/s | `f.gy` (`src/config/vega_tipos.h:256`) |
| $g_z$ | velocidad de guiñada; *"+ mientras gira a su izquierda"* | rad/s | `f.gz` (`src/config/vega_tipos.h:263`) |
| $s_i$ | signo de avance de la rueda $i$, medido con la calibración `r` | ±1 | `E->eq.signo[i]`; por defecto `{-1, +1}` (`src/config/vega_config.h:192`) |
| $a_i$ | avance de la rueda $i$ desde la entrada | ° | $a_i = s_i(\phi_i - \phi_{i,0})\cdot\frac{180}{\pi}$ (`src/lazo/vega_lazo.cpp:734-737`) |
| $r$ | radio de la rueda | m | `EQ_RUEDA_R_M` = 0,040 (`:182`) |

Velocidad de las ruedas respecto al cuerpo, a partir de la estimación de la biblioteca (`src/lazo/vega_lazo.cpp:750`):

$$\omega_{rel} = \tfrac12\left(s_0\,\dot\phi_0 + s_1\,\dot\phi_1\right)$$

Con la tecla `W` se usa en su lugar una diferencia finita de 10 pasadas del ángulo medio de las ruedas (`ley_vel10`, `460-473`; `F17_VEL_PASADAS` = 10, `:517`). La velocidad de las ruedas **respecto al suelo** suma la rotación del cuerpo (`754`):

$$\omega_s = \omega_{rel} + g_y$$

Posición del robot, en cm, contada desde la entrada y corregida con la inclinación del cuerpo desde la entrada (`756`):

$$x = 100\, r\,\frac{\tfrac12(a_0+a_1) + (\theta - \theta_{entry})}{180/\pi}, \qquad v = 100\, r\,\omega_{rel}$$

---

## 2. Término de equilibrio

Error de inclinación respecto a la consigna $\theta_0$ (`769-770`):

$$e = \theta - \theta_0 \;[°], \qquad e_{rad} = e\cdot\frac{\pi}{180}$$

Tensión de avance (`771-775`), con la referencia de velocidad del mando convertida a velocidad de rueda $\omega_{ref} = v_{ref}/r$:

$$u_{av} = K_p\, e_{rad} + K_d\, g_y + K_v\left(\omega_s - \frac{v_{ref}}{r}\right)$$

- $K_p$ = `EQ_KP[kp_idx]` (V/rad), $K_v$ = `EQ_KV[kv_idx]` (V/(rad/s)).
- $K_d$ es **`E->eq.kd_v`, el Kd vigente**, no `EQ_KD[kd_idx]` directamente (`772`; comentario en `src/config/vega_estado.h:56`). Al entrar se toma de la entrada de la tabla correspondiente a la postura actual si la tabla de alturas no está `APAGADA`, y si lo está, de `EQ_KD[kd_idx]` (`src/lazo/vega_lazo.cpp:888-893`); las teclas `d`/`D` lo mueven por la escala `EQ_KD` (`1020-1036`).
- Durante el ensayo de pulso de par `T` se suma la amplitud del pulso durante 150 ms (`776`; véase [TESTING.es.md](TESTING.es.md)).

La cabecera de la sección 8 de la configuración enuncia la misma ley: *"u = Kp (pitch - theta0) + Kd gy + Kv (w_ruedas - w_ref), recortada a EQ_TECHO_V. Kp corrige la inclinacion, Kd frena el giro del cuerpo y Kv frena las ruedas."* (`src/config/vega_config.h:162-164`).

---

## 3. Compensación de fricción

Se suma una tensión constante $U_f$ con el signo de la velocidad de las ruedas, usando un «lado» con histéresis $\ell \in \{-1,0,+1\}$ calculado a partir de $\omega_{rel}$ (estimación de la biblioteca) (`src/lazo/vega_lazo.cpp:777-785`):

$$\ell = \begin{cases} +1 & \omega_{rel} > 0.15 \text{ rad/s} \\ -1 & \omega_{rel} < -0.15 \text{ rad/s} \\ 0 & |\omega_{rel}| < 0.075 \text{ rad/s} \\ \ell_{prev} & \text{en otro caso} \end{cases} \qquad u_c = U_f\,\ell\,\lambda$$

| Parámetro | Valor | Dónde |
|---|---|---|
| $U_f$ en el arranque | 0,30 V | `F17_UF_INICIAL_V`, `src/config/vega_config.h:514` |
| umbrales de entrada / salida | 0,15 / 0,075 rad/s | `F17_ZM_ENTRA_RAD_S`, `F17_ZM_SALE_RAD_S`, `:515-516` |
| paso de las teclas `8`/`9`, máximo | 0,020 V, 1,00 V | `F17_UF_PASO_V`, `F17_UF_MAX_V`, `:512-513` |
| activada en el arranque | sí (`comp_on = 1`) | `src/config/vega_estado.h:65` |

$\lambda$ es la fracción de la rampa de entrada del [§4](#4-techo-de-tensión-y-rampa-de-entrada). La tecla `O` activa y desactiva la compensación. El ensayo de arranque de rueda `Z`/`M` puede fijar $U_f$ a partir de su media medida ([TESTING.es.md](TESTING.es.md)).

---

## 4. Techo de tensión y rampa de entrada

Al entrar, el techo sube en rampa de 0 a su valor completo en `EQ_RAMPA_MS` = 500 ms (`src/config/vega_config.h:181`; `src/lazo/vega_lazo.cpp:745-747`):

$$\lambda = \mathrm{clamp}\!\left(\frac{t - t_{entry}}{0.5\ \text{s}},\,0,\,1\right), \qquad U_{max} = 2.8\ \text{V}\cdot\lambda$$

$$u = \mathrm{sat}_{\pm U_{max}}\!\left(u_{av} + u_c\right)$$

(`787-791`). `EQ_TECHO_V` = 2,8 V (`src/config/vega_config.h:180`). Los mismos 2,8 V se escriben también en los límites propios de la biblioteca al entrar (`fijar_uq_max(m, EQ_TECHO_V)`, *"segundo recorte, el de la libreria"*, `src/lazo/vega_lazo.cpp:898`); `fijar_uq_max` fija tanto `voltage_limit` como `PID_velocity.limit` (`src/hw/vega_hw.cpp:97-101`).

Contexto de la sección de motores de la configuración: 2,8 V es el escalón continuo (*"2,8 V = 1,0 A continuos"*), 4,2 V es un valor de pico (`UQ_MAX_V`, *"1,5 A de pico x 2,8 ohm"*) y el límite del driver es 8,4 V (`src/config/vega_config.h:56-69`).

---

## 5. Término de rumbo (guiñada)

El rumbo medido $\psi$ procede de una de tres fuentes, seleccionada con la tecla `I` y congelada al entrar (`ley_psi`, `src/lazo/vega_lazo.cpp:609-617`; `917`):

| Fuente | $\psi$ | Por defecto |
|---|---|---|
| `GIROSCOPO` | giroscopio calibrado $z$ integrado (`src/hw/vega_imu.cpp:194-202`) | **sí** (`src/config/vega_estado.h:98`) |
| `IMU` | guiñada del vector de rotación | |
| `RUEDAS` | $\psi = s_g\,k_{odo}\,\tfrac12(a_0 - a_1)$, $k_{odo}$ = 0,323 ° de rumbo por ° de diferencia entre ruedas (`EQ_GIRO_K_ODO`, `src/config/vega_config.h:272`) | |

Referencia y error, siempre por el camino más corto (`796-798`):

$$\psi_{ref} = \mathrm{wrap}_{180}\left(\psi_{entry} + \psi_{off} + \psi_{md}\right), \qquad e_\psi = \mathrm{wrap}_{180}(\psi - \psi_{ref})$$

donde $\psi_{off}\in\{0,\pm15,\pm45\}$° procede de las teclas `0 3 4 5 6` (`src/config/vega_config.h:280-281`) y $\psi_{md}$ es la velocidad de giro integrada del mando ([§8](#8-referencias-del-mando)).

Tensión de giro (`ley_u_giro`, `src/lazo/vega_lazo.cpp:651-664`):

$$u_g = -s_g\left(K_\psi\, \frac{e_\psi\,\pi}{180} + K_r\left(g_z - \frac{\dot\psi_{ref}\,\pi}{180}\right)\right)$$

que después se limita dos veces: a $\pm 0.8\,\text{V}\cdot\lambda$ (`EQ_GIRO_MAX_V`, `src/config/vega_config.h:262`) y al margen que deja el término de avance, $\pm\max(0,\,U_{max}-|u|)$ (`659-662`). $s_g$ = `EQ_GIRO_SIGNO` = +1 (`:263`); $\dot\psi_{ref}$ = `E->mando.w_ref` en °/s.

| Ganancia | Escala | Valor de arranque | Dónde |
|---|---|---|---|
| $K_\psi$ (V/rad) | 1,0; 2,0; 3,0; 4,5; 6,0; 8,0; 10,0 | índice 3 = **4,5** (*"elegida por la escalera del Bloque 5"*) | `src/config/vega_config.h:265-267` |
| $K_r$ (V/(rad/s)) | 0,0; 0,2; 0,4; 0,6; 0,9; 1,2; 1,6 | índice 3 = **0,6** (*"~ 0,2 / 0,323 (inferencia)"*) | `:268-270` |

El término solo se calcula cuando el seguidor está activado (`803`); lo está en el arranque (`src/config/vega_estado.h:95`) y se conmuta con `G`.

---

## 6. Tensiones de las ruedas

La tensión de giro se suma en una rueda y se resta en la otra, cada resultado se recorta de nuevo al techo y se aplica el signo de avance de cada rueda (`src/lazo/vega_lazo.cpp:805-811`):

$$c_0 = \mathrm{sat}_{\pm U_{max}}(u + u_g), \qquad c_1 = \mathrm{sat}_{\pm U_{max}}(u - u_g)$$

$$U_{q,0} = s_0\,c_0, \qquad U_{q,1} = s_1\,c_1$$

Los cortes de equilibrio se evalúan **después** de escribir estos objetivos (`855`); véase [PROTECTIONS.es.md](PROTECTIONS.es.md).

---

## 7. Consigna theta0: mantenimiento de posición, autoajuste y tabla de alturas

$\theta_0$ (`E->eq.th0_gr`) se actualiza en cada pasada antes de la ley, en este orden (`760-767`):

### 7.1 Tabla de alturas

Durante una rampa de altura en equilibrio, θ₀ y Kd siguen la tabla de la postura de destino. En modo `INTERPOLA` (el modo de arranque, `ALT_TABLA_INICIAL`, `src/config/vega_config.h:336`) ambos se interpolan con la fracción de la rampa; en `SALTO` saltan al llegar (`alt_aplicar_tabla`, `src/lazo/vega_lazo.cpp:326-359`). Tablas de arranque (`src/config/vega_estado.h:121-123`):

| Postura | Pulsos de los servos izq. / der. (µs) | θ₀ (°) | Kd (V/(rad/s)) |
|---|---|---|---|
| BAJA | 1291 / 1708 | 8,62 | 2,76 |
| NOMINAL | 1424 / 1571 | 6,77 | 3,0 (`ALT_KD_REF`) |
| ALTA | 1556 / 1444 | 6,60 | 3,00 |

Pulsos tomados de `ALT_US` (`src/config/vega_config.h:324`). La calibración `7` (péndulo) reescala Kd por postura así (`src/calibracion/vega_calibracion.cpp:587-589`):

$$K_{d,q} = \mathrm{clamp}\!\left(K_{d,ref}\,\frac{T_q}{T_{NOMINAL}},\;1.0,\;6.0\right)$$

con $K_{d,ref}$ = 3,0 y límites 1,0 y 6,0 (`ALT_KD_REF`, `ALT_KD_MIN`, `ALT_KD_MAX`, `src/config/vega_config.h:340-342`), saltándose las posturas cuyo Kd se fijó a mano.

### 7.2 Ajuste automático de θ₀ (solo con el término de posición desactivado)

Una vez alcanzado el techo completo ($\lambda \ge 1$) y con una ganancia de ajuste no nula, θ₀ se desplaza en contra de la velocidad respecto al suelo (`ley_th0_auto`, `src/lazo/vega_lazo.cpp:567-581`):

$$\theta_0 \leftarrow \mathrm{clamp}\!\left(\theta_0 - k_{trim}\,\omega_s\,\Delta t,\;\theta_{0,ref}\pm 5°\right)$$

Escala de $k_{trim}$ `{0, 0.2, 0.4, 0.8}`, índice de arranque 2 = 0,4 (`EQ_TRIM`, `src/config/vega_config.h:186-189`), $\Delta t$ limitado a 0,01 s (`DT_TOPE_S`, `:198`). La tecla `A` lo cambia.

### 7.3 Término de mantenimiento de posición

Cuando está activado, θ₀ es la base más una corrección PD+I sobre el error de posición (`ley_pos_termino`, `src/lazo/vega_lazo.cpp:584-606`):

$$v_f \leftarrow v_f + (v - v_f)\,\frac{\Delta t}{\tau_v + \Delta t}, \qquad \tau_v = 0.4\ \text{s}$$

$$I \leftarrow \mathrm{clamp}_{\pm 3°}\!\left(I - s_x\,K_x\,(x - x_{ref})\,\frac{\Delta t}{T_i}\right), \qquad T_i = 20\ \text{s}$$

$$\theta_0 = \theta_{0,base} + \mathrm{clamp}_{\pm 8°}\!\Big(-s_x\big[K_x(x-x_{ref}) + K_{xd}\,v_f\big] + I\Big)$$

| Parámetro | Valor | Dónde |
|---|---|---|
| Escala de $K_x$ (°/cm) | 0,01; 0,02; 0,05; 0,10; 0,20; 0,30; 0,40 | `EQ_KX`, `src/config/vega_config.h:231` |
| $K_x$ en el arranque | índice 6 = **0,40 °/cm** | `EQ_KX_INICIAL`, `:233` |
| $K_{xd}$ | factor × crítico; factores `{0, 0.1, 0.25, 0.5, 1.0}`, índice de arranque 0 = **0** | `:235-237` |
| $s_x$ | +1 | `EQ_POS_SIGNO_INICIAL`, `:238` |
| $\tau_v$, $T_i$, tope de la integral, tope de θ₀ | 0,4 s, 20 s, 3°, 8° | `:240-243` |
| tope de $\Delta t$ | 0,05 s | `POS_DT_TOPE_S`, `:244` |

El $K_{xd}$ crítico sale de un modelo de masa puntual, calculado en unidades del SI y convertido de nuevo a °/(cm/s) (`pos_kxd_critico`, `src/lazo/vega_lazo.cpp:178-183`):

$$K_{xd,crit} = 2\sqrt{\frac{K_x}{g}}, \qquad g = 9.81\ \text{m/s}^2$$

El término se pide en el arranque (`pedido = 1`, `src/config/vega_estado.h:75`). Al entrar se pone `pos.on` a cero (`src/lazo/vega_lazo.cpp:908`) y la primera pasada de `ley_pos_peticiones` lo activa, tomando el θ₀ actual como base y la $x$ actual como $x_{ref}$ (`476-489`). Teclas: `X` activar/desactivar, `K`/`J` Kx, `B` Kxd, `S` signo, `R` nueva referencia, `E` ensayo de escalón de 5 cm.

---

## 8. Referencias del mando

Solo en modo mando (`E->mando.modo`), `ley_mando()` (`src/lazo/vega_lazo.cpp:515-564`) aplica una rampa a la petición del stick para obtener $v_{ref}$ y $\dot\psi_{ref}$, hace avanzar $x_{ref}$ y $\psi_{md}$, y congela ambas cuando el robot se queda atrás:

$$x_{ref} \leftarrow x_{ref} + 100\,v_{ref}\,\Delta t \;\;(\text{si } |x - x_{ref}| \le 5\ \text{cm}), \qquad \psi_{md} \leftarrow \mathrm{wrap}_{180}(\psi_{md} + \dot\psi_{ref}\,\Delta t)\;\;(\text{si } |e_\psi| \le 10°)$$

| Parámetro | Valor | Dónde (`src/config/vega_config.h`) |
|---|---|---|
| velocidad / velocidad de giro máximas | 0,10 m/s, 30 °/s | `:358-359` |
| aceleración / frenada de la velocidad | 0,10 / 0,20 m/s² | `:360-361` |
| aceleración / frenada del giro | 60 / 120 °/s² | `:362-363` |
| zona muerta del stick | 15 % | `:366` |
| congela $v$ si \|x − x_ref\| > | 5 cm | `:372` |
| congela el giro si \|e_ψ\| > | 10° | `:375` |
| tope de $\Delta t$ | 0,01 s | `DT_TOPE_S`, `:198` |

Fuera del modo mando, $v_{ref} = \dot\psi_{ref} = 0$ (`558-562`).

---

## 9. Ganancias en el arranque

Las escalas de ganancia se recorren con teclas; el índice `_INICIAL` es el valor de arranque.

| Ganancia | Escala (`src/config/vega_config.h`) | Arranque | Teclas |
|---|---|---|---|
| $K_p$ (V/rad) | 3; 5; 8; 12; 18; 27; 40 (`:168`) | índice 5 = **27** (`:175`) | `f` / `F` |
| $K_d$ (V/(rad/s)) | 0; 0,1; 0,2; 0,35; 0,5; 0,8; 1,2; 2,0; 3,0; 4,0; 5,0; 6,0 (`:169-170`) | índice 8 = **3,0** (`:176`); vigente `kd_v` = 3,0 (`src/config/vega_estado.h:56`) | `d` / `D` |
| $K_v$ (V/(rad/s)) | 0; 0,05; 0,10; 0,15; 0,20; 0,30 (`:171`) | índice 5 = **0,30** (`:177`) | `y` / `Y` |
| Techo | — | **2,8 V** (`:180`) | — |
| $K_x$ (°/cm) | véase el [§7.3](#73-término-de-mantenimiento-de-posición) | **0,40** | `K` / `J` |
| $K_\psi$, $K_r$ | véase el [§5](#5-término-de-rumbo-guiñada) | **4,5 V/rad**, **0,6 V/(rad/s)** | `C`/`V`, `.`/`,` |
| $U_f$ | véase el [§3](#3-compensación-de-fricción) | **0,30 V**, activada | `8`/`9`, `O` |

El filtro del monitor registra estos valores como los de arranque del programa: *"los de arranque del programa (DECIDIDO 27/10/2026)"* para Kp 27, Kd 3,0, Kv 0,30, y Kx 0,40 *"DECIDIDO 28/10/2026"* (`monitor/filter_vega.py:63-65`, `80`).

No forman parte de la ley de equilibrio: fuera del equilibrio, las ruedas se sujetan con los lazos de ángulo y de velocidad de SimpleFOC con `P_ANG` = 15,5, `D_ANG` = 0,05, PI de velocidad con P tomado de `{0.9, 0.6, 0.4, 0.25, 0.15}` (índice inicial 4 = 0,15), I = 2,2, Tf = 0,05 s y límite de velocidad de 10 rad/s (`src/config/vega_config.h:73-80`; se aplican en `orden_armar`, `src/lazo/vega_lazo.cpp:1061-1070`).

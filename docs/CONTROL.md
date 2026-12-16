# Balance control law

**English** · [Español](CONTROL.es.md)

The law exactly as implemented in `eq_ley()` (`src/lazo/vega_lazo.cpp:716-856`), with every constant taken from `src/config/vega_config.h` unless stated otherwise. It runs once per loop pass (see [ARCHITECTURE.md §4](ARCHITECTURE.md#4-the-control-loop-pass)), before `loopFOC()`/`move()`.

The motors are driven in **voltage-torque mode**: on entering balance each motor is switched to `MotionControlType::torque` with `TorqueControlType::voltage`, so `target` is the q-axis voltage $U_q$ in volts (`src/lazo/vega_lazo.cpp:896-902`, `1062`).

- [1. Signals](#1-signals)
- [2. Balance term](#2-balance-term)
- [3. Friction compensation](#3-friction-compensation)
- [4. Voltage ceiling and entry ramp](#4-voltage-ceiling-and-entry-ramp)
- [5. Heading (yaw) term](#5-heading-yaw-term)
- [6. Wheel voltages](#6-wheel-voltages)
- [7. Set-point theta0: position hold, auto-trim and height table](#7-set-point-theta0-position-hold-auto-trim-and-height-table)
- [8. Controller references](#8-controller-references)
- [9. Gains at start-up](#9-gains-at-start-up)

---

## 1. Signals

| Symbol | Meaning | Unit | Source |
|---|---|---|---|
| $\theta$ | pitch, robot frame | ° | IMU photo `f.pitch_gr` |
| $g_y$ | pitch rate (calibrated gyro, rotated to the robot frame); *"+ mientras el morro baja"* | rad/s | `f.gy` (`src/config/vega_tipos.h:256`) |
| $g_z$ | yaw rate; *"+ mientras gira a su izquierda"* | rad/s | `f.gz` (`src/config/vega_tipos.h:263`) |
| $s_i$ | forward sign of wheel $i$, measured with calibration `r` | ±1 | `E->eq.signo[i]`; default `{-1, +1}` (`src/config/vega_config.h:192`) |
| $a_i$ | advance of wheel $i$ since entry | ° | $a_i = s_i(\phi_i - \phi_{i,0})\cdot\frac{180}{\pi}$ (`src/lazo/vega_lazo.cpp:734-737`) |
| $r$ | wheel radius | m | `EQ_RUEDA_R_M` = 0.040 (`:182`) |

Wheel speed relative to the body, from the library estimate (`src/lazo/vega_lazo.cpp:750`):

$$\omega_{rel} = \tfrac12\left(s_0\,\dot\phi_0 + s_1\,\dot\phi_1\right)$$

With key `W` a 10-pass finite difference of the mean wheel angle is used instead (`ley_vel10`, `460-473`; `F17_VEL_PASADAS` = 10, `:517`). Wheel speed **relative to the ground** adds the body rotation (`754`):

$$\omega_s = \omega_{rel} + g_y$$

Robot position, in cm, counted from entry and corrected for the body tilt since entry (`756`):

$$x = 100\, r\,\frac{\tfrac12(a_0+a_1) + (\theta - \theta_{entry})}{180/\pi}, \qquad v = 100\, r\,\omega_{rel}$$

---

## 2. Balance term

Tilt error with respect to the set-point $\theta_0$ (`769-770`):

$$e = \theta - \theta_0 \;[°], \qquad e_{rad} = e\cdot\frac{\pi}{180}$$

Forward voltage (`771-775`), with the controller speed reference converted to wheel speed $\omega_{ref} = v_{ref}/r$:

$$u_{av} = K_p\, e_{rad} + K_d\, g_y + K_v\left(\omega_s - \frac{v_{ref}}{r}\right)$$

- $K_p$ = `EQ_KP[kp_idx]` (V/rad), $K_v$ = `EQ_KV[kv_idx]` (V/(rad/s)).
- $K_d$ is **`E->eq.kd_v`, the Kd in force**, not `EQ_KD[kd_idx]` directly (`772`; comment at `src/config/vega_estado.h:56`). On entry it is set from the current posture's table entry if the height table is not `APAGADA`, otherwise from `EQ_KD[kd_idx]` (`src/lazo/vega_lazo.cpp:888-893`); keys `d`/`D` move it along the `EQ_KD` scale (`1020-1036`).
- During the torque-pulse test `T` the pulse amplitude is added for 150 ms (`776`; see [TESTING.md](TESTING.md)).

The header of section 8 of the config states the same law: *"u = Kp (pitch - theta0) + Kd gy + Kv (w_ruedas - w_ref), recortada a EQ_TECHO_V. Kp corrige la inclinacion, Kd frena el giro del cuerpo y Kv frena las ruedas."* (`src/config/vega_config.h:162-164`).

---

## 3. Friction compensation

A constant voltage $U_f$ is added with the sign of the wheel speed, using a hysteresis "side" $\ell \in \{-1,0,+1\}$ computed from $\omega_{rel}$ (library estimate) (`src/lazo/vega_lazo.cpp:777-785`):

$$\ell = \begin{cases} +1 & \omega_{rel} > 0.15 \text{ rad/s} \\ -1 & \omega_{rel} < -0.15 \text{ rad/s} \\ 0 & |\omega_{rel}| < 0.075 \text{ rad/s} \\ \ell_{prev} & \text{otherwise} \end{cases} \qquad u_c = U_f\,\ell\,\lambda$$

| Parameter | Value | Where |
|---|---|---|
| $U_f$ at start-up | 0.30 V | `F17_UF_INICIAL_V`, `src/config/vega_config.h:514` |
| enter / leave thresholds | 0.15 / 0.075 rad/s | `F17_ZM_ENTRA_RAD_S`, `F17_ZM_SALE_RAD_S`, `:515-516` |
| keys `8`/`9` step, maximum | 0.020 V, 1.00 V | `F17_UF_PASO_V`, `F17_UF_MAX_V`, `:512-513` |
| on at start-up | yes (`comp_on = 1`) | `src/config/vega_estado.h:65` |

$\lambda$ is the entry-ramp fraction of [§4](#4-voltage-ceiling-and-entry-ramp). Key `O` toggles the compensation. The wheel start-up test `Z`/`M` can set $U_f$ from its measured average ([TESTING.md](TESTING.md)).

---

## 4. Voltage ceiling and entry ramp

On entry, the ceiling ramps from 0 to its full value in `EQ_RAMPA_MS` = 500 ms (`src/config/vega_config.h:181`; `src/lazo/vega_lazo.cpp:745-747`):

$$\lambda = \mathrm{clamp}\!\left(\frac{t - t_{entry}}{0.5\ \text{s}},\,0,\,1\right), \qquad U_{max} = 2.8\ \text{V}\cdot\lambda$$

$$u = \mathrm{sat}_{\pm U_{max}}\!\left(u_{av} + u_c\right)$$

(`787-791`). `EQ_TECHO_V` = 2.8 V (`src/config/vega_config.h:180`). The same 2.8 V is also written into the library's own limits on entry (`fijar_uq_max(m, EQ_TECHO_V)`, *"segundo recorte, el de la libreria"*, `src/lazo/vega_lazo.cpp:898`); `fijar_uq_max` sets both `voltage_limit` and `PID_velocity.limit` (`src/hw/vega_hw.cpp:97-101`).

Context from the motor section of the config: 2.8 V is the continuous step (*"2,8 V = 1,0 A continuos"*), 4.2 V is a peak value (`UQ_MAX_V`, *"1,5 A de pico x 2,8 ohm"*), and the driver limit is 8.4 V (`src/config/vega_config.h:56-69`).

---

## 5. Heading (yaw) term

Measured heading $\psi$ comes from one of three sources, selected with key `I` and frozen on entry (`ley_psi`, `src/lazo/vega_lazo.cpp:609-617`; `917`):

| Source | $\psi$ | Default |
|---|---|---|
| `GIROSCOPO` | integrated calibrated gyro $z$ (`src/hw/vega_imu.cpp:194-202`) | **yes** (`src/config/vega_estado.h:98`) |
| `IMU` | yaw of the rotation vector | |
| `RUEDAS` | $\psi = s_g\,k_{odo}\,\tfrac12(a_0 - a_1)$, $k_{odo}$ = 0.323 ° of heading per ° of wheel difference (`EQ_GIRO_K_ODO`, `src/config/vega_config.h:272`) | |

Reference and error, always the short way round (`796-798`):

$$\psi_{ref} = \mathrm{wrap}_{180}\left(\psi_{entry} + \psi_{off} + \psi_{md}\right), \qquad e_\psi = \mathrm{wrap}_{180}(\psi - \psi_{ref})$$

where $\psi_{off}\in\{0,\pm15,\pm45\}$° comes from keys `0 3 4 5 6` (`src/config/vega_config.h:280-281`) and $\psi_{md}$ is the controller's integrated turn rate ([§8](#8-controller-references)).

Turning voltage (`ley_u_giro`, `src/lazo/vega_lazo.cpp:651-664`):

$$u_g = -s_g\left(K_\psi\, \frac{e_\psi\,\pi}{180} + K_r\left(g_z - \frac{\dot\psi_{ref}\,\pi}{180}\right)\right)$$

then limited twice: to $\pm 0.8\,\text{V}\cdot\lambda$ (`EQ_GIRO_MAX_V`, `src/config/vega_config.h:262`), and to the budget the forward term leaves, $\pm\max(0,\,U_{max}-|u|)$ (`659-662`). $s_g$ = `EQ_GIRO_SIGNO` = +1 (`:263`); $\dot\psi_{ref}$ = `E->mando.w_ref` in °/s.

| Gain | Scale | Start-up value | Where |
|---|---|---|---|
| $K_\psi$ (V/rad) | 1.0, 2.0, 3.0, 4.5, 6.0, 8.0, 10.0 | index 3 = **4.5** (*"elegida por la escalera del Bloque 5"*) | `src/config/vega_config.h:265-267` |
| $K_r$ (V/(rad/s)) | 0.0, 0.2, 0.4, 0.6, 0.9, 1.2, 1.6 | index 3 = **0.6** (*"~ 0,2 / 0,323 (inferencia)"*) | `:268-270` |

The term is only computed when the follower is on (`803`); it is on at start-up (`src/config/vega_estado.h:95`), toggled with `G`.

---

## 6. Wheel voltages

The turning voltage is added to one wheel and subtracted from the other, each result is clamped to the ceiling again, and the forward sign of each wheel is applied (`src/lazo/vega_lazo.cpp:805-811`):

$$c_0 = \mathrm{sat}_{\pm U_{max}}(u + u_g), \qquad c_1 = \mathrm{sat}_{\pm U_{max}}(u - u_g)$$

$$U_{q,0} = s_0\,c_0, \qquad U_{q,1} = s_1\,c_1$$

The balance cuts are evaluated **after** these targets are written (`855`); see [PROTECTIONS.md](PROTECTIONS.md).

---

## 7. Set-point theta0: position hold, auto-trim and height table

$\theta_0$ (`E->eq.th0_gr`) is updated each pass before the law, in this order (`760-767`):

### 7.1 Height table

During a height ramp while balancing, θ₀ and Kd follow the destination posture's table. In `INTERPOLA` mode (the start-up mode, `ALT_TABLA_INICIAL`, `src/config/vega_config.h:336`) both are interpolated with the ramp fraction; in `SALTO` they jump on arrival (`alt_aplicar_tabla`, `src/lazo/vega_lazo.cpp:326-359`). Start-up tables (`src/config/vega_estado.h:121-123`):

| Posture | Servo pulses L / R (µs) | θ₀ (°) | Kd (V/(rad/s)) |
|---|---|---|---|
| BAJA (low) | 1291 / 1708 | 8.62 | 2.76 |
| NOMINAL | 1424 / 1571 | 6.77 | 3.0 (`ALT_KD_REF`) |
| ALTA (high) | 1556 / 1444 | 6.60 | 3.00 |

Pulses from `ALT_US` (`src/config/vega_config.h:324`). Calibration `7` (pendulum) rescales Kd per posture as (`src/calibracion/vega_calibracion.cpp:587-589`)

$$K_{d,q} = \mathrm{clamp}\!\left(K_{d,ref}\,\frac{T_q}{T_{NOMINAL}},\;1.0,\;6.0\right)$$

with $K_{d,ref}$ = 3.0, limits 1.0 and 6.0 (`ALT_KD_REF`, `ALT_KD_MIN`, `ALT_KD_MAX`, `src/config/vega_config.h:340-342`), skipping postures whose Kd was set by hand.

### 7.2 Automatic θ₀ trim (only when the position term is off)

With the full ceiling reached ($\lambda \ge 1$) and a non-zero trim gain, θ₀ moves against the ground speed (`ley_th0_auto`, `src/lazo/vega_lazo.cpp:567-581`):

$$\theta_0 \leftarrow \mathrm{clamp}\!\left(\theta_0 - k_{trim}\,\omega_s\,\Delta t,\;\theta_{0,ref}\pm 5°\right)$$

$k_{trim}$ scale `{0, 0.2, 0.4, 0.8}`, start-up index 2 = 0.4 (`EQ_TRIM`, `src/config/vega_config.h:186-189`), $\Delta t$ capped at 0.01 s (`DT_TOPE_S`, `:198`). Key `A` changes it.

### 7.3 Position-hold term

When on, θ₀ is the base plus a PD+I correction on the position error (`ley_pos_termino`, `src/lazo/vega_lazo.cpp:584-606`):

$$v_f \leftarrow v_f + (v - v_f)\,\frac{\Delta t}{\tau_v + \Delta t}, \qquad \tau_v = 0.4\ \text{s}$$

$$I \leftarrow \mathrm{clamp}_{\pm 3°}\!\left(I - s_x\,K_x\,(x - x_{ref})\,\frac{\Delta t}{T_i}\right), \qquad T_i = 20\ \text{s}$$

$$\theta_0 = \theta_{0,base} + \mathrm{clamp}_{\pm 8°}\!\Big(-s_x\big[K_x(x-x_{ref}) + K_{xd}\,v_f\big] + I\Big)$$

| Parameter | Value | Where |
|---|---|---|
| $K_x$ scale (°/cm) | 0.01, 0.02, 0.05, 0.10, 0.20, 0.30, 0.40 | `EQ_KX`, `src/config/vega_config.h:231` |
| $K_x$ at start-up | index 6 = **0.40 °/cm** | `EQ_KX_INICIAL`, `:233` |
| $K_{xd}$ | factor × critical; factors `{0, 0.1, 0.25, 0.5, 1.0}`, start-up index 0 = **0** | `:235-237` |
| $s_x$ | +1 | `EQ_POS_SIGNO_INICIAL`, `:238` |
| $\tau_v$, $T_i$, integral cap, θ₀ cap | 0.4 s, 20 s, 3°, 8° | `:240-243` |
| $\Delta t$ cap | 0.05 s | `POS_DT_TOPE_S`, `:244` |

The critical $K_{xd}$ comes from a point-mass model, computed in SI units and converted back to °/(cm/s) (`pos_kxd_critico`, `src/lazo/vega_lazo.cpp:178-183`):

$$K_{xd,crit} = 2\sqrt{\frac{K_x}{g}}, \qquad g = 9.81\ \text{m/s}^2$$

The term is requested at start-up (`pedido = 1`, `src/config/vega_estado.h:75`). On entry `pos.on` is cleared (`src/lazo/vega_lazo.cpp:908`) and the first pass of `ley_pos_peticiones` switches it on, taking the current θ₀ as base and the current $x$ as $x_{ref}$ (`476-489`). Keys: `X` on/off, `K`/`J` Kx, `B` Kxd, `S` sign, `R` new reference, `E` 5 cm step test.

---

## 8. Controller references

Only in controller mode (`E->mando.modo`), `ley_mando()` (`src/lazo/vega_lazo.cpp:515-564`) ramps the stick request into $v_{ref}$ and $\dot\psi_{ref}$, advances $x_{ref}$ and $\psi_{md}$, and holds both when the robot lags:

$$x_{ref} \leftarrow x_{ref} + 100\,v_{ref}\,\Delta t \;\;(\text{if } |x - x_{ref}| \le 5\ \text{cm}), \qquad \psi_{md} \leftarrow \mathrm{wrap}_{180}(\psi_{md} + \dot\psi_{ref}\,\Delta t)\;\;(\text{if } |e_\psi| \le 10°)$$

| Parameter | Value | Where (`src/config/vega_config.h`) |
|---|---|---|
| max speed / turn rate | 0.10 m/s, 30 °/s | `:358-359` |
| speed accel / brake | 0.10 / 0.20 m/s² | `:360-361` |
| turn accel / brake | 60 / 120 °/s² | `:362-363` |
| stick dead zone | 15 % | `:366` |
| freeze $v$ if \|x − x_ref\| > | 5 cm | `:372` |
| freeze turn if \|e_ψ\| > | 10° | `:375` |
| $\Delta t$ cap | 0.01 s | `DT_TOPE_S`, `:198` |

Without controller mode, $v_{ref} = \dot\psi_{ref} = 0$ (`558-562`).

---

## 9. Gains at start-up

Gain scales are walked with keys; the `_INICIAL` index is the start-up value.

| Gain | Scale (`src/config/vega_config.h`) | Start-up | Keys |
|---|---|---|---|
| $K_p$ (V/rad) | 3, 5, 8, 12, 18, 27, 40 (`:168`) | index 5 = **27** (`:175`) | `f` / `F` |
| $K_d$ (V/(rad/s)) | 0, 0.1, 0.2, 0.35, 0.5, 0.8, 1.2, 2.0, 3.0, 4.0, 5.0, 6.0 (`:169-170`) | index 8 = **3.0** (`:176`); in force `kd_v` = 3.0 (`src/config/vega_estado.h:56`) | `d` / `D` |
| $K_v$ (V/(rad/s)) | 0, 0.05, 0.10, 0.15, 0.20, 0.30 (`:171`) | index 5 = **0.30** (`:177`) | `y` / `Y` |
| Ceiling | — | **2.8 V** (`:180`) | — |
| $K_x$ (°/cm) | see [§7.3](#73-position-hold-term) | **0.40** | `K` / `J` |
| $K_\psi$, $K_r$ | see [§5](#5-heading-yaw-term) | **4.5 V/rad**, **0.6 V/(rad/s)** | `C`/`V`, `.`/`,` |
| $U_f$ | see [§3](#3-friction-compensation) | **0.30 V**, on | `8`/`9`, `O` |

The monitor filter records these as the program's start-up values: *"los de arranque del programa (DECIDIDO 27/10/2026)"* for Kp 27, Kd 3.0, Kv 0.30, and Kx 0.40 *"DECIDIDO 28/10/2026"* (`monitor/filter_vega.py:63-65`, `80`).

Not part of the balance law: outside balance the wheels are held by SimpleFOC's angle and velocity loops with `P_ANG` = 15.5, `D_ANG` = 0.05, velocity PI with P from `{0.9, 0.6, 0.4, 0.25, 0.15}` (start index 4 = 0.15), I = 2.2, Tf = 0.05 s, velocity limit 10 rad/s (`src/config/vega_config.h:73-80`; applied in `orden_armar`, `src/lazo/vega_lazo.cpp:1061-1070`).

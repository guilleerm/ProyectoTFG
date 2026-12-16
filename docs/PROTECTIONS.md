# Protections and cuts

**English** · [Español](PROTECTIONS.es.md)

Every automatic cut, manual kill and safety interlock found in `src/`, with its threshold and where it is defined. Constants are in `src/config/vega_config.h` (abbreviated `config.h:N` below); the logic in `src/lazo/vega_lazo.cpp` (abbreviated `lazo.cpp:N`).

**What a cut does.** All automatic cuts go through `cortar()` (`lazo.cpp:445-453`): it closes the balance session if one is open (`eq_cerrar`, which switches the motors back to angle mode at 2.8 V, `lazo.cpp:367-420`), removes torque from both motors (`parar_todo` → `motor.disable()`, `lazo.cpp:423-439`), stops the 10-minute test, sets the state to `ARMADO`, increments the cut counter and sends an `AV_CORTE` warning with the reason and the measured value. The legs keep their position (`lazo.cpp:422`). The reasons are the enum `corte_t` (`src/config/vega_tipos.h:170-175`) and their console texts are in `src/ui/vega_avisos.cpp:58-70`.

- [1. Balance cuts](#1-balance-cuts)
- [2. Motor cuts (any closed-loop state)](#2-motor-cuts-any-closed-loop-state)
- [3. Watchdog and manual kill](#3-watchdog-and-manual-kill)
- [4. Interlocks: conditions to enter balance](#4-interlocks-conditions-to-enter-balance)
- [5. Voltage limits](#5-voltage-limits)
- [6. Start-up and controller safeguards](#6-start-up-and-controller-safeguards)
- [7. Other guards](#7-other-guards)

---

## 1. Balance cuts

Evaluated every pass at the end of `eq_ley()`, after the wheel voltages of that pass are set (`lazo.cpp:854-855`); the IMU check runs first, before the law (`lazo.cpp:739-742`). Implementation: `ley_cortes`, `lazo.cpp:667-707`.

| Cut | Condition | Threshold | Persistence | Defined at | Checked at |
|---|---|---|---|---|---|
| `CORTE_IMU` (stale IMU) | photo invalid, or age > limit; age = now − oldest arrival of rotation vector and gyro (`src/hw/vega_imu.cpp:382-389`) | 50 ms | immediate | `EQ_IMU_EDAD_MAX_MS`, `config.h:214` | `lazo.cpp:739-742` |
| `CORTE_CAIDA` (roll) | \|roll\| > limit | 30° | immediate | `EQ_ROLL_GR`, `config.h:213` | `lazo.cpp:669` |
| `CORTE_CAIDA` (fall) | \|pitch − θ₀\| > limit | 20° | 20 ms continuous | `EQ_CAIDA_GR`, `EQ_CAIDA_MS`, `config.h:211-212` | `lazo.cpp:670-678` |
| `CORTE_SATURACION` | requested forward voltage \|u_av + u_c\| ≥ 98 % of 2.8 V (before clamping; uses the full ceiling, not the ramped one) | 2.744 V | 300 ms continuous | `EQ_SAT_FRAC`, `EQ_SAT_MS`, `config.h:215-216` | flag `lazo.cpp:814`; cut `679-687` |
| `CORTE_RECORRIDO` (travel) | either wheel advanced more than the limit since entry | 720° (*"0,50 m con r 0,040 m"*) | immediate | `EQ_RECORRIDO_GR`, `config.h:217` | `lazo.cpp:689-691` — **only outside controller mode** (`688`) |
| `CORTE_GIRO` (spin) | \|a₀ − a₁\| > limit (wheels diverged) | 720° | immediate | `EQ_DIFERENCIA_GR`, `config.h:218` | `lazo.cpp:692` — only outside controller mode |
| `CORTE_RUMBO` (heading error) | heading follower on, entry ramp finished, and \|e_ψ\| > (minimum \|e_ψ\| since the last reference change) + limit | +30° | 200 ms continuous | `EQ_GIRO_CORTE_GR`, `EQ_GIRO_CORTE_MS`, `config.h:286-287` | `lazo.cpp:694-706` |
| `CORTE_SEGUIMIENTO` (tracking) | controller mode and \|x − x_ref\| > limit | 25 cm | 500 ms continuous | `MANDO_SEG_CORTE_CM`, `MANDO_SEG_CORTE_MS`, `config.h:373-374` | `ley_mando`, `lazo.cpp:549-557` |

In controller mode the travel and spin cuts are replaced by the tracking cut, since the robot is expected to drive away from its entry point.

---

## 2. Motor cuts (any closed-loop state)

`lazo_cortes_motor()` (`lazo.cpp:1319-1335`) runs every pass while the state is `LAZO`, for each motor; the long-pass check runs at the end of every pass (`lazo.cpp:1459`, `1471-1473`).

| Cut | Condition | Threshold | Defined at | Notes |
|---|---|---|---|---|
| `CORTE_ERROR` | \|target − shaft angle\| > limit | 40° (180° during the stall test) | `CORTE_ERR_RAD`, `CORTE_ERR_BLOQUEO_RAD`, `config.h:91-92` | Not applied during a balance session (target is a voltage there) nor to wheels in the start-up test (`lazo.cpp:1325`). Console hint: *"sentido o cero mal?"* (`src/ui/vega_avisos.cpp:58`). |
| `CORTE_I2C` (encoder failure) | consecutive failed AS5600 reads ≥ limit | 5 | `CORTE_I2C_SEGUIDAS`, `config.h:95` | Failures counted in `AS5600Seguro::getSensorAngle()`, which returns the last good angle meanwhile (`src/hw/vega_hw.cpp:142-147`). |
| `CORTE_VELOCIDAD` | \|shaft velocity\| > limit | 20 rad/s | `CORTE_VEL_RAD_S`, `config.h:93` | Counted in **consecutive passes** (`g_vel_alta_ms[i]++` per pass, comment *"Pasadas seguidas"*, `lazo.cpp:441-442`, `1330-1332`) against `CORTE_VEL_MS` = 100 (`config.h:94`). The constant's name and the console text say "100 ms", but at the 3 ms period the window is 100 passes, i.e. longer than 100 ms. |
| `CORTE_PASADA` (long pass) | computation time of one pass > limit | 20 ms | `CORTE_PASADA_US`, `config.h:96` (*"el lazo bloqueado (el tope real del I2C es 200 ms)"*) | Only acts in `LAZO`. |

---

## 3. Watchdog and manual kill

These act on the driver **EN pins directly**, without waiting for the loop.

| Mechanism | Trigger | Action | Where |
|---|---|---|---|
| Watchdog task `perro` (core 1, priority 11) | balance law on and `pasadas_total` unchanged for 50 ms, checked every 10 ms | `hw_quitar_en()` (EN of FOC1 and FOC2 to 0), `eq.on = 0`, flags the loop; when the loop runs again it cuts with `CORTE_PERRO` | `EQ_PERRO_MS`, `EQ_PERRO_TICK_MS`, `config.h:221-222`; `tarea_perro`, `lazo.cpp:1485-1504`; served in `lazo_perro_pendiente`, `lazo.cpp:1294-1301` |
| SPACE key | key press | `hw_quitar_en()` immediately in the report task, then `ORD_PARAR` to the loop (closes balance, `motor.disable()`, → `ARMADO`) | `tecla_parar`, `src/ui/vega_ui.cpp:605-611`; `orden_parar`, `lazo.cpp:1188-1205` |
| LB + RB on the controller | both bumpers pressed | `mando_matar()` from the BLE thread: `hw_quitar_en()` and `ORD_PARAR`; the state machine goes to `CORTADO` | `src/mando/mando_bp32.c:305`; `src/mando/vega_mando.cpp:239-247`, `389-397` |
| SPACE during autonomous start | `PREPARAR` … `ENTRAR` | state machine → `CORTADO` | `src/mando/vega_mando.cpp:353-356` |

`hw_quitar_en()`: `src/hw/vega_hw.cpp:105-109`. The start-up banner warns that SPACE removes torque, not supply voltage (`src/main.cpp:405-406`).

---

## 4. Interlocks: conditions to enter balance

`eq_entrar()` (`lazo.cpp:864-886`) rejects `q` unless all of these hold:

| Condition | Threshold | Defined at |
|---|---|---|
| motors in `LAZO` (closed loop), no 10-min, stall or start-up test running | — | `lazo.cpp:867-870` |
| wheel signs measured (`r`) and encoder direction equal to the one seen during `r` | — | `lazo.cpp:871-874` |
| θ₀ taken (`e`) | — | `lazo.cpp:875` |
| IMU rate requested = rate applied | — | `lazo.cpp:876` |
| IMU photo valid and fresh | age < 30 ms | `EQ_IMU_EDAD_ENTRAR_MS`, `config.h:208` |
| close to the set-point | \|pitch − θ₀\| < 5° | `EQ_ENTRAR_ERR_GR`, `config.h:206` |
| not leaning sideways | \|roll\| < 10° | `EQ_ENTRAR_ROLL_GR`, `config.h:207` |
| both legs engaged, no height ramp running | — | `lazo.cpp:885-886` |

Command gating in `aplicar_orden()` (`lazo.cpp:1212-1245`): outside MANUAL only the final-program commands are accepted (`orden_del_final`, `994-1003`); during balance, tests, calibrations, NVS writes and servo commands are rejected; while the start-up test runs only stop and the I²C watchdog toggle are accepted.

---

## 5. Voltage limits

| Limit | Value | Where |
|---|---|---|
| Balance ceiling, ramped 0 → full in 500 ms on entry | 2.8 V | `EQ_TECHO_V`, `EQ_RAMPA_MS`, `config.h:180-181`; `lazo.cpp:745-791` |
| Library limit set on entry (second clamp) | 2.8 V | `lazo.cpp:898` |
| Turning voltage share | ±0.8 V and ≤ ceiling − \|u\| | `EQ_GIRO_MAX_V`, `config.h:262`; `lazo.cpp:656-662` |
| Selectable U_q steps outside balance (`+`/`-`) | 2.0 / 2.8 / 4.2 V, start at 2.8 V | `UQ_ESCALON`, `config.h:66-69` |
| 4.2 V peak step, returns to 2.8 V by itself after | 10 s | `T_PICO_MS`, `config.h:70`; `lazo_pico`, `lazo.cpp:1338-1352` |
| Driver voltage limit (sinusoid without clipping up to 4.2 V) | 8.4 V | `V_LIMITE_DRIVER`, `config.h:57` |

---

## 6. Start-up and controller safeguards

| Guard | Rule | Where |
|---|---|---|
| Abnormal-reset counter (RTC memory) | panic, interrupt/task/other watchdog or brownout increments it; any other reset clears it | `src/main.cpp:119-127` |
| BLE disabled | after ≥ 3 consecutive abnormal resets (keyboard still works) | `src/main.cpp:331-339` |
| Autonomous start aborted | ≥ 1 abnormal reset, IMU not ready/stale (≥ 30 ms), invalid NVS motor zeros, NVS direction ≠ measured signs, height table not `INTERPOLA`, encoder I²C errors during the 8 s window | `md_comprobar`, `src/mando/vega_mando.cpp:542-567` |
| Upright before motors start | \|pitch − θ₀\| < 3°, \|roll\| < 10°, \|gy\| < 20 °/s, IMU < 30 ms, for 2 s | `config.h:398-402`; `src/mando/vega_mando.cpp:178-190`, `639-643` |
| Falls before balancing | not upright for 1 s while in `ENTRAR` → stop, `CORTADO` | `AUTO_PIERDE_ERGUIDO_MS`, `config.h:405`; `src/mando/vega_mando.cpp:670-676` |
| `q` rejected 3 times | → `ABORTADO` | `AUTO_RECHAZOS_MAX`, `config.h:407`; `src/mando/vega_mando.cpp:687-692` |
| Balance lost in controller mode | → stop, `CORTADO`; re-arm only by holding A for 1 s with motors off | `src/mando/vega_mando.cpp:703-709`, `719-739` |
| Stick not centred on (re)connection | ignored until centred for 1 s | `MANDO_CENTRADO_MS`, `config.h:368`; `src/mando/vega_mando.cpp:418-433` |
| Height change from the controller | only standing still, stick released and references at 0 for 1 s | `MANDO_ALTURA_REF0_US`, `config.h:380`; `src/mando/vega_mando.cpp:471-483` |
| Pairing / forgetting the controller (flash writes) | only with the motors without torque | `src/mando/vega_mando.cpp:220-236`, `325-333` |

---

## 7. Other guards

| Guard | Rule | Where |
|---|---|---|
| Servo pulse clamp | every pulse limited to the leg's mechanical range: L `[1265, 1582]` µs, R `[1408, 1733]` µs | `SERVO_MIN_US`, `SERVO_MAX_US`, `config.h:305-306`; `servo_us_limitado`, `src/hw/vega_hw.cpp:229-234` |
| Servos silent at boot | LEDC configured with duty 0 until `s` | `src/hw/vega_hw.cpp:242-272` |
| IMU sample timestamp sanity | sample older than 200 ms → use arrival time, count as invalid | `IMU_EDAD_MUESTRA_MAX_US`, `config.h:126`; `src/hw/vega_imu.cpp:169-173` |
| IMU rate change | applied only outside balance | `src/hw/vega_imu.cpp:322` |
| Low battery | console warning below 10.5 V (warning only, no cut) | `AVISO_BAT_V`, `config.h:143`; `src/ui/vega_ui.cpp:891-906` |
| Battery ADC ceiling | pin ≥ 3100 mV treated as saturated (no value) | `ADC_TECHO_MV`, `config.h:142`; `src/hw/vega_hw.cpp:382-383` |
| Keyboard echo filter | first 3 s ignored, > 2 bytes in 10 ms dropped, same byte within 60 ms dropped | `config.h:422-424`; `src/ui/vega_ui.cpp:804-806` |
| Panic test `P P` | refused with the motors enabled | `src/ensayos/vega_ensayos.cpp:550-556` |
| NVS `en_marcha` flag | set to 1 while motors have torque, so a power loss in motion is reported at next boot | `src/hw/vega_nvs.cpp:9`; `src/main.cpp:162-165`; `lazo.cpp:438`, `947` |

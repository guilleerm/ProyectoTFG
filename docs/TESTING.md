# Bench tests, calibrations and monitor filter

**English** · [Español](TESTING.es.md)

The firmware carries its own test instruments. They are driven from the PC keyboard through the serial monitor and report through console lines that are saved to `logs/` (see [BUILD.md](BUILD.md#monitor)). There are no host-side unit tests in the repository.

All bench tests and calibrations are **only accepted in MANUAL mode** (a key or BOOT pressed during the 8 s start window): outside it, `aplicar_orden()` rejects every command that is not part of the final program (`RZ_NO_MANUAL`, `src/lazo/vega_lazo.cpp:1216-1219`), and the keys that run in the report task check `E->ensayos.ok` (`src/ui/vega_ui.cpp` key map: `7`, `u`, `P`).

- [Bench tests (`src/ensayos/`)](#bench-tests)
- [Tracking tests while balancing](#tracking-tests-while-balancing)
- [Calibrations (`src/calibracion/`)](#calibrations)
- [Console report lines](#console-report-lines)
- [Monitor filter](#monitor-filter)

---

## Bench tests

Source: `src/ensayos/vega_ensayos.cpp` (key list in its header, lines 4-24). *"No dejan ningun dato que use el programa final (salvo M, que puede poner U_f) y solo valen en MANUAL."* Constants in `src/config/vega_config.h` §19 (lines 482-533).

| Key | Test | What it does / measures | Parameters | Code |
|---|---|---|---|---|
| `a` | Angle step | toggles both wheels' target between the closed-loop position and +20° (angle mode) | `OBJ_AMPLITUD_RAD` = 20° (`:494`) | `orden_obj`, `vega_ensayos.cpp:317-327` |
| `+` / `-` | Voltage ceiling | U_q ceiling 2.0 / 2.8 / 4.2 V; the 4.2 V peak step returns to 2.8 V by itself | `UQ_ESCALON`, `T_PICO_MS` = 10 s (`:66-70`) | `orden_escalon_uq`, `:330-343` |
| `t` | Loop period | cycles the loop period through 1, 2, 3, 5 ms; timing per period is kept for the summary | `PERIODO_MS` (`:104`) | `orden_periodo`, `:346-351` |
| `p` / `o` | Velocity P gain | walks the library's velocity-loop P along `{0.9, 0.6, 0.4, 0.25, 0.15}` | `P_VEL_ESCALON` (`:73`) | `orden_p_vel`, `:375-385` |
| `b` | 10-minute run | both motors alternate between 0 and +20° every 5 s for 600 s; prints a summary at the end | `ENSAYO_S` = 600, `PASO_OBJ_S` = 5 (`:492-494`) | `orden_ensayo` `:354-365`, `lazo_ensayo_10min` `:392-399` |
| `1` / `2` | Stalled motor (FOC1 / FOC2) | shaft held by hand, target +90° for 3 s at the 2.8 V ceiling; records U_q (max, mean, share of passes ≥ 98 % of the ceiling) and how much the shaft moved. *"la corriente se calcula, no se mide"* | `BLOQUEO_MS` = 3000, `BLOQUEO_OBJ_RAD` = 90°, `BLOQUEO_SAT` = 0.98 (`:487-490`) | `orden_bloqueo` `:427-448`, `lazo_bloqueo` `:452-477` |
| `z` | I²C watchdog | toggles the task that probes both encoders every 5 s | `VIGILANTE_MS` (`:157`) | `orden_vigilante`, `:368-372` |
| `Z` then `M` | Wheel start-up (friction) | `Z` picks FOC1 / FOC2 / both / turn; `M` runs 3 ramps per direction: 1 s at 0 V (velocity noise), then +20 mV every 250 ms until the wheel turns 10° (start voltage, max 1.5 V), then −20 mV steps until it stops (< 1° in the second half of a step). With both wheels the mean becomes U_f. Series aborted at 720° of travel | `ARR_*` (`:496-510`) | `arr_pasada` `:90-158`, `orden_arr` `:403-424` |
| `T` (`U` sets amplitude) | Torque pulse while balancing | adds +A V to both wheels for 150 ms and records the tilt error for 4 s; reports rebound ratio B/A. Allowed 2 s after entry and with \|e\| < 1° | A ∈ {0.5, 1.0, 1.5, 2.0} V; criterion B/A ≤ 0.5; A ≥ 2° for a reliable ratio; "returns" = \|e\| ≤ 1° (`:519-530`) | `orden_eq_pulso` `:278-309`, `ley_pulso_pasada` `:258-274`; applied in `src/lazo/vega_lazo.cpp:776` |
| `u` | IMU sign check | 3 s capture while the robot is tilted by hand; prints the change of each angle and gyro peaks against what was expected | `IMU_CAPTURA_MS` = 3000 (`:129`) | `ens_captura_tecla` `:500-510`, `ens_captura_tick` `:514-535` |
| `P` `P` | Test panic | deliberate write to address 0 to check the backtrace decoder and the reset path; second `P` must come 0.2–3 s after the first; refused with motors enabled | `PANICO_SEPARACION_MS`, `PANICO_VENTANA_MS` (`:532-533`) | `ens_panico_tecla`, `:547-573` |

## Tracking tests while balancing

These run inside a balance session and print a pass/fail line with their criteria (`src/lazo/vega_lazo_medida.cpp`).

| Key | Tracking | Criterion (constants in `src/config/vega_config.h`) |
|---|---|---|
| `E` | 5 cm position step (`EQ POS`) | reaches \|x − x_ref\| ≤ 1 cm in ≤ 4 s, then stays within ±2 cm for 10 s; closed if not reached in 14 s (`:247-252`) |
| `T` | position after a torque pulse | back within 2 cm during the last 3 s of a 10 s window (`:253-254`) |
| `3 4 5 6` | heading step ±15° / ±45° (`EQ GIRO`) | reach ±2°; step line at 6 s, hold line at 36 s (30 s holding) (`:280-285`) |
| `< >` (or X/Y/B) | height change (`EQ ALT`) | \|pitch − θ₀\| ≤ 5° during the change; settled (\|e\| ≤ 2°) within 2 s of the end of the ramp; line 5 s after the ramp (`:344-347`) |
| `=` | 30 s standing still (`QUIETO`) | pitch rms ≤ 1° (`:348-350`) |

## Calibrations

Source: `src/calibracion/vega_calibracion.cpp` (header lines 6-20). Unlike the bench tests, these leave data the final program uses.

| Key | Calibration | Result | Code |
|---|---|---|---|
| `c` | initFOC with wheels in the air: electrical zero and direction of each motor (3 s wait first; alignment at 2.8 V) | `k` stores it in NVS; `g` then starts without moving the wheels | `orden_calibrar` `:279-289`, `calibrar` `:425-451` |
| `n` / `N` | store / erase the zeros written in `vega_config.h` (`CERO_MEDIDO_FASE10`) | NVS | `orden_nvs`, `:458-465` |
| `x` | encoder linearity: one electrical turn per segment, 11 segments, 250 steps × 4 ms | console | `linealidad`, `:396-421` |
| `l` / `L` | encoder correction table: one wheel turn forward and back, error in 64 segments; `L` stores it | used in every encoder read (`src/hw/vega_hw.cpp:149-154`) | `medir_tabla` `:314-392`, `orden_grabar_tabla` `:255-263` |
| `r` | wheel forward signs: roll the robot ~10 cm forward within 3 s (≥ 60°, wheel ratio 0.8–1.25) | `E->eq.signo` (`q` refuses without it) | `orden_eq_signos` `:193-206`, `eq_r_revisar` `:159-184` |
| `e` | θ₀: 1 s still at the balance point (\|mean\| ≤ 15°, deviation ≤ 0.5°); while balancing, stores θ₀ for the current posture | `E->eq.th0_gr` / height table | `orden_eq_th0` `:209-239`, `eq_e_muestrear` `:89-154` |
| `7` | pendulum: robot hung upside down for 12 s, motors off; oscillation period per posture rescales Kd ([CONTROL.md §7.1](CONTROL.md#71-height-table)) | `E->alt.kd` | `cal_pendulo_tecla` `:488-511`, `pend_analizar` `:522-606` |

## Console report lines

The report task prints, once per second, lines `A`, `B`, `I`, `M` and `C`, and while balancing an `EQ` line every 100 ms (`src/ui/vega_ui.cpp:870-874`, `891-910`). Their field legend is printed by the program itself at start-up (`src/main.cpp:377-379`). Other useful keys: `m` drops a mark in the log, `j` prints a summary, `h`/`?` the key list.

## Monitor filter

`monitor/filter_vega.py` is a PlatformIO monitor filter (class `VegaBanco`, `NAME = "vega"`). It is listed last in `monitor_filters`, after `log2file`, so **the log file keeps the full console and the filter only changes what is shown on screen** (`platformio.ini`; docstring at `monitor/filter_vega.py:9-28`). It does not change the firmware.

What it shows (`monitor/filter_vega.py:19-26`):

- warnings that decide something (armed, legs, loop closed, balance enter/exit, gains, cuts, rejections, marks, errors, panics) translated into one short line;
- while balancing, two lines per second with the tilt and a bar;
- outside balance, a `ESTADO` line with the next key to press, when it changes or every 10 s;
- after each balance run, an automatic reading and the suggested next key (`_fin`, `monitor/filter_vega.py:806-858`):

| Reading | Rule (in order) | Suggested key |
|---|---|---|
| heading escapes | run ended by `CORTE_RUMBO` | stop and report |
| spins | run ended by `CORTE_GIRO` | repeat |
| `ZUMBA` (buzzes) | ≥ 10 zero crossings/s | `D` (less damping) |
| `VAIVEN` (rocks) | ≥ 1 crossing/s and max error ≥ 2° | `d` (more damping) |
| `SE VA RODANDO` (drifts) | Kd ≥ 1.2, < 1 crossing/s and travel/saturation cut or mean wheel speed ≥ 1 rad/s | `y` (more Kv) |
| `LENTO` (falls) | max error > 5° or any cut | `f` (more Kp) |
| `BIEN` (good) | rms ≤ 1°, max ≤ 2°, saturated ≤ 5 %, duration ≥ 10 s | none |

It also tracks per-phase statistics (`_fase15` … `_fase20`). Bypass it with `pio device monitor -f default -f esp32_exception_decoder -f log2file`.

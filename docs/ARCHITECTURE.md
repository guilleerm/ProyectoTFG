# Architecture

**English** · [Español](ARCHITECTURE.es.md)

This document maps the VEGA firmware as it is in `src/`. Every claim cites the file and line where it can be checked. Identifiers and comments in the code are in Spanish; they are quoted verbatim.

- [1. Module map](#1-module-map)
- [2. Startup (`app_main`)](#2-startup-app_main)
- [3. FreeRTOS tasks, cores and priorities](#3-freertos-tasks-cores-and-priorities)
- [4. The control loop pass](#4-the-control-loop-pass)
- [5. Shared state: `vega_estado_t`](#5-shared-state-vega_estado_t)
- [6. Data flow: IMU → loop → motors](#6-data-flow-imu--loop--motors)
- [7. Autonomous start state machine](#7-autonomous-start-state-machine)

---

## 1. Module map

`src/CMakeLists.txt` compiles every `.c`/`.cpp` under `src/` and adds each folder as an include directory (`config hw lazo calibracion ensayos mando ui`).

| Folder | Files | Responsibility |
|---|---|---|
| `src/` | `main.cpp` | `app_main()`: the boot sequence and the creation of the tasks; owns the single instance of the shared state (`static vega_estado_t s_estado;`, `src/main.cpp:81`). |
| `config/` | `vega_config.h` | Every tuning constant: voltages, gains, cut thresholds, periods, task priorities (20 numbered sections, index at `src/config/vega_config.h:18-28`). |
| | `vega_pines.h` | Pins and peripherals (see [HARDWARE.md](HARDWARE.md)). |
| | `vega_tipos.h` | Enums and structs: commands `orden_t`, warnings `aviso_cod_t`, rejections, cut reasons `corte_t` (`src/config/vega_tipos.h:170-175`). |
| | `vega_estado.h` | The shared state `vega_estado_t` (`src/config/vega_estado.h:255-272`). |
| `hw/` | `vega_hw.cpp` | Motors, drivers and AS5600 encoders (SimpleFOC objects, `src/hw/vega_hw.cpp:66-75`), torque cut `hw_quitar_en()`, I²C watchdog task, leg servos (LEDC), battery ADC. |
| | `vega_imu.cpp` | BNO085 over SPI (SH2): `tarea_imu`, axis rotation into the robot frame and the "photo" the loop reads. |
| | `vega_nvs.cpp` | Flash storage (namespace `tfg_foc`): motor zero/direction, encoder tables, boot counter, `en_marcha` flag, paired controller (`src/hw/vega_nvs.cpp:5-10`). |
| `lazo/` | `vega_lazo.cpp` | The control task (`tarea_lazo`), the balance law `eq_ley`, command dispatch, cuts, height ramps and the watchdog task `tarea_perro`. |
| | `vega_lazo_medida.cpp` | Bookkeeping the loop leaves for the console (EQ POS / EQ GIRO / EQ ALT tracking, EQ windows). |
| | `vega_lazo_interno.h` | Internal interface shared only with `calibracion/` and `ensayos/`, which run inside the loop task. |
| `mando/` | `vega_mando.cpp` | Xbox controller and autonomous-start state machine (`mando_tick`), run from the report task. |
| | `mando_bp32.c` | Bluepad32/BTstack bridge in C; its own task `bt`. |
| `calibracion/` | `vega_calibracion.cpp` | Calibrations that leave data for the final program: `c k n N x l L r e 7` (`src/calibracion/vega_calibracion.cpp:6-20`). |
| `ensayos/` | `vega_ensayos.cpp` | Bench tests, valid only in MANUAL mode (see [TESTING.md](TESTING.md)). |
| `ui/` | `vega_ui.cpp` | Console: key reading and dispatch, the 1 Hz report lines, and `tarea_informe`. |
| | `vega_avisos.cpp` | Turns the loop's warnings (queue `q_aviso`) into console lines. |

Third-party code lives in `components/` (`esp_simplefoc`, `sh2_bno08x`), in `managed_components/` (downloaded from `dependencies.lock`) and in `external/bluepad32` (fetched by a script, see [BUILD.md](BUILD.md)).

Design rule stated in the code: each module receives a pointer to the shared state at start-up and there are no `extern` variables between modules (`src/main.cpp:98-109`).

---

## 2. Startup (`app_main`)

`app_main()` (`src/main.cpp:387-413`) runs once and returns; from then on the robot lives in the tasks it creates. The steps, as numbered in the code (`src/main.cpp:4-17`):

| # | Call | What it does |
|---|---|---|
| 1 | `iniciar_modulos()` | Hands `&s_estado` to every module (`src/main.cpp:99-109`). |
| 2 | `contar_reinicios_anomalos()` | Counts consecutive abnormal resets (panic, watchdogs, brownout) in RTC memory that survives a reset (`src/main.cpp:90-91`, `119-127`). |
| 3 | `imprimir_cabecera()` | Chip, reset reason, pins. |
| 4 | `cargar_nvs()` | Reads motor zeros and boot counter from flash (`src/main.cpp:159-172`). |
| 5 | `imprimir_configuracion()` | Prints the start-up configuration (`src/main.cpp:179-242`). |
| 6 | `crear_colas()` | `q_orden` (8 slots) and `q_aviso` (16 slots) (`src/main.cpp:253-262`; sizes at `src/config/vega_config.h:555-556`). If it fails the program stays in REPOSO. |
| 7 | `iniciar_perifericos()` | Encoders + I²C watchdog, battery ADC, servo LEDC **without pulses**, USB keyboard, BOOT button, paired controller address (`src/main.cpp:279-300`). |
| 8 | `vega_imu_arrancar()` | SPI + SH2, rotation vector and calibrated gyroscope at 100 Hz, waits up to 5 s for the first report (`src/hw/vega_imu.cpp:76-126`). |
| 9 | `crear_tareas()` | Creates the five tasks of [§3](#3-freertos-tasks-cores-and-priorities) (`src/main.cpp:311-322`). |
| 10 | `arrancar_mando()` | Starts BLE unless there were ≥ 3 consecutive abnormal resets (`src/main.cpp:331-339`). |
| 11 | `imprimir_resumen()` | Heights, heading, controller summary; stores `t_app_fin`, which opens the 8 s autonomous-start window (`src/main.cpp:412`). |

A compile-time check forces a 1 ms FreeRTOS tick: `static_assert(configTICK_RATE_HZ >= 1000, ...)` (`src/main.cpp:61-62`), backed by `CONFIG_FREERTOS_HZ=1000` (`sdkconfig.defaults:49`).

At power-on the drivers are not enabled and the wheels turn freely; the servos receive no pulse until they are engaged (`src/main.cpp:241`, `src/hw/vega_hw.cpp:242-272`).

---

## 3. FreeRTOS tasks, cores and priorities

Core 0 runs only the control loop; everything else is on core 1 (`src/main.cpp:303-308`). Higher number = higher priority.

| Task | Function | Core | Priority | Stack (bytes) | Rhythm | Defined at |
|---|---|---|---|---|---|---|
| `lazo` | `tarea_lazo` | **0** | 5 | 8192 | one pass, then `vTaskDelay` of the selected period (3 ms) | `src/config/vega_config.h:540-542`, `src/lazo/vega_lazo.cpp:1403-1477` |
| `informe` | `tarea_informe` | 1 | 2 | 6144 | every 10 ms (`vTaskDelayUntil`, `PERIODO_TECLADO_MS`) | `src/config/vega_config.h:543-545`, `419`; `src/ui/vega_ui.cpp:842-913` |
| `imu` | `tarea_imu` | 1 | 10 | 4096 | woken by the IMU INT edge (task notification), 1 s timeout | `src/config/vega_config.h:546-548`; `src/hw/vega_imu.cpp:304-324` |
| `perro` | `tarea_perro` | 1 | 11 | 2048 | every 10 ms (`EQ_PERRO_TICK_MS`) | `src/config/vega_config.h:549-551`, `222`; `src/lazo/vega_lazo.cpp:1485-1504` |
| `vigilante` | `tarea_vigilante` | 1 | 1 | 3072 | every 5 s (`VIGILANTE_MS`) | `src/config/vega_config.h:552-554`, `157`; `src/hw/vega_hw.cpp:206-213` |
| `bt` | `tarea_bt` (BTstack run loop) | 1 | 3 | 8192 | event loop | `src/mando/mando_bp32.c:335-349` |

The BLE controller itself is pinned to core 1 by `CONFIG_BT_CTRL_PINNED_TO_CORE_1=y` (`sdkconfig.defaults:58-59`: *"El controlador BLE en el nucleo 1: el 0 es del lazo de equilibrio (3 ms)"*).

What the core-1 tasks do:

- **`informe`** (`src/ui/vega_ui.cpp:852-912`): reads keys, prints the loop's warnings, runs the servo control tick (`servo_control_tick`, 10 ms), the IMU captures, the controller state machine `mando_tick`, an `EQ` line every 100 ms while balancing, and once per second the battery reading and the `A`, `B`, `I`, `M`, `C` report lines.
- **`imu`**: drains the SH2 reports and publishes a new photo for the loop (see [§6](#6-data-flow-imu--loop--motors)).
- **`perro`** (watchdog): if the balance law is active and the loop pass counter has not moved for 50 ms, it pulls both driver EN pins low itself and flags the loop to cut (see [PROTECTIONS.md](PROTECTIONS.md#3-watchdog-and-manual-kill)).
- **`vigilante`**: probes address `0x36` on both encoder I²C buses (`src/hw/vega_hw.cpp:195-203`); toggled with key `z`.
- **`bt`**: Bluepad32 on BTstack. LB+RB is handled directly in this thread (`mando_matar()`, `src/mando/mando_bp32.c:305`).

### Inter-task communication

| Mechanism | Direction | Where |
|---|---|---|
| Queue `q_orden` (`orden_t`, 8 slots) | keyboard and controller → loop | created `src/main.cpp:255`; sent by `enviar()` `src/lazo/vega_lazo.cpp:1507-1512`; drained at the start of each pass `src/lazo/vega_lazo.cpp:1413-1415` |
| Queue `q_aviso` (`aviso_t`: code, motor, reason, value; 16 slots) | loop → report task | created `src/main.cpp:256`; `avisar()` `src/lazo/vega_lazo.cpp:167-175`; struct `src/config/vega_tipos.h:177-183` |
| Spinlock `mux_lazo` | loop measurements read by the console | `src/config/vega_estado.h:29` |
| Spinlock `imu.mux` | IMU task ↔ readers | `src/config/vega_estado.h:152` |
| "Request counters" (`*_pide`) | UI bumps a counter, the loop serves it when it sees a change | `src/config/vega_estado.h:72-73`, `src/lazo/vega_lazo.cpp:77-79` |

The loop never prints: *"El lazo NUNCA imprime: cuenta lo que pasa con avisar() y la tarea de informe lo escribe."* (`src/lazo/vega_lazo.cpp:26`). If `q_aviso` is full a warning is dropped (`src/lazo/vega_lazo.cpp:166`).

---

## 4. The control loop pass

`tarea_lazo` (`src/lazo/vega_lazo.cpp:1403-1477`) repeats this sequence (also listed in the file header, `src/lazo/vega_lazo.cpp:5-18`):

1. **Commands**: drain `q_orden` and run each through `aplicar_orden()` (`1411-1418`). A pass whose commands took more than `ORDEN_LARGA_US` = 5 ms is excluded from the timing statistics (`src/config/vega_config.h:110`).
2. **Watchdog**: if `tarea_perro` fired, cut (`lazo_perro_pendiente`, `1294-1301`).
3. **Calibration `e`** sampling and **leg height ramp** in any state (`1422-1423`).
4. **With the motors in `EST_LAZO`** (`1432-1449`):
   - a. 10-minute test step, if running;
   - b. **balance law `eq_ley()`** if a balance session is open — computes each wheel's voltage;
   - c. wheel start-up test step (`arr_pasada`);
   - d. **FOC of both motors**: `loopFOC()` + `move()` per motor, each timed (`lazo_foc`, `1304-1316`);
   - e. stall test, per-motor cuts (`lazo_cortes_motor`, `1319-1335`), end of the 4.2 V peak step (`lazo_pico`, `1338-1352`).

   Without `EST_LAZO`, the encoders are read every 10 passes (`PASADAS_ENC_OTRO`, `src/config/vega_config.h:155`).
5. **Measurements**: `calc` = time spent in this pass, `dt` = time since the previous one; passes whose `calc` exceeds 80 % of the period are counted separately (`MARGEN_CABE`, `src/config/vega_config.h:108`; `1383-1384`).
6. **Long-pass cut** if `calc` > 20 ms (`1459`, `1471-1473`), then `vTaskDelay(pdMS_TO_TICKS(PERIODO_MS[...]))` (`1475`).

**Period.** The selectable periods are 1, 2, 3, 5 ms and the program starts at index 2 = **3 ms** (`src/config/vega_config.h:104-106`; key `t` cycles them). The delay is taken *after* the work of the pass (`vTaskDelay`, not `vTaskDelayUntil`), so the real pass interval is the 3 ms rest plus the computation time. The code's own sizing comment puts the balance loop at about 275 passes per second: *"4 s a 400/s de sobra (el lazo va a ~275/s)"* (`src/config/vega_config.h:524`). The measured `dt` per pass is printed in the `A` line.

Robot states (`NOMBRE_ESTADO`, `src/config/vega_config.h:426`): `REPOSO` (drivers off) → `i` → `ARMADO` (drivers configured, no torque) → `g` → `ARRANCANDO` → `LAZO` (motors closed in angle mode) → `q` → balance session (motors switched to torque/voltage mode, `src/lazo/vega_lazo.cpp:896-902`). Any cut returns to `ARMADO` (`cortar()`, `src/lazo/vega_lazo.cpp:445-453`).

---

## 5. Shared state: `vega_estado_t`

One struct, one instance, one group per subsystem (`src/config/vega_estado.h:1-16`, `255-272`). Each group's comment names its owner module and who else writes it.

| Field | Type | Owner (and other writers) | Content |
|---|---|---|---|
| `sync` | `vega_sync_t` | main | the two queues and `mux_lazo` |
| `robot` | `vega_robot_t` | lazo (also perro) | state, voltage step, period, P gain, cut and watchdog counters |
| `eq` | `vega_eq_t` | lazo (also calibracion, mando, ui, perro) | `on`, gain indices, `th0_gr` (θ₀), `kd_v` (Kd in force), wheel signs |
| `fric` | `vega_fric_t` | ui, ensayos (read by lazo) | friction compensation on/off and `U_f`, velocity estimator |
| `pos` | `vega_pos_t` | lazo (ui requests) | position-hold term: `pedido/on`, Kx/Kxd indices, `x_cm`, `xref_cm`, integral |
| `giro` | `vega_giro_t` | lazo (ui requests) | heading follower: on, Kψ/Kr indices, source, reference |
| `alt` | `vega_alt_t` | lazo (also ui, calibracion) | height ramp, current posture, θ₀ and Kd per posture |
| `servo` | `vega_servo_t` | hw (also lazo, ensayos, main) | both legs' pulse state |
| `imu` | `vega_imu_t` | hw/imu (also ui, main) | latest IMU state under `imu.mux`, requested/applied rate |
| `vig` | `vega_vig_t` | hw (also ensayos) | I²C watchdog counters |
| `hw` | `vega_hw_t` | hw, calibracion, main | encoder correction tables, keyboard OK |
| `mando` | `vega_mando_t` | mando (also lazo, main) | stick request `v_obj/w_obj`, ramped `v_ref/w_ref` (written only by the loop), `dx_cm`, `epsi_gr` |
| `prod` | `vega_prod_t` | hw (also lazo) | initFOC zeros from NVS, boot counter |
| `cal` | `vega_cal_t` | calibracion | calibration results |
| `ensayos` | `vega_ensayos_t` | ensayos (also lazo, mando, ui) | bench test state; `ok` = MANUAL mode reached |
| `medida` | `vega_medida_t` | lazo (ui resets windows) | per-pass timing windows, `pasadas_total` (watched by the watchdog), EQ statistics |

Concurrency rules written in the header (`src/config/vega_estado.h:10-14`): the loop runs on core 0 and everything else on core 1; `volatile` only forces re-reads, and torn reads are prevented by the spinlocks `mux_lazo` and `imu.mux`.

Start-up values worth knowing (all in `src/config/vega_estado.h`): position term requested (`pedido = 1`, line 75), heading follower on with the gyroscope as source (lines 95-98), friction compensation on at `F17_UF_INICIAL_V` = 0.30 V (lines 65-66), Kd in force = `ALT_KD_REF` = 3.0 (line 56), per-posture θ₀ table `{8.62, 6.77, 6.60}` ° and Kd table `{2.76, 3.0, 3.00}` for LOW/NOMINAL/HIGH (lines 121-123).

---

## 6. Data flow: IMU → loop → motors

```mermaid
flowchart LR
    subgraph C1["Core 1"]
        BNO["BNO085<br/>SPI2, INT GPIO14"] -- "INT edge" --> IMU["tarea_imu (prio 10)<br/>drain SH2 reports<br/>rotate -90 deg about Z"]
        IMU -- "eq_foto_publicar()<br/>under imu.mux" --> PHOTO[("g_eq_imu<br/>pitch, roll, gy, gz, yaw<br/>arrival + sample times")]
        KEYS["USB keyboard /<br/>Xbox BLE (bt task)"] --> INF["tarea_informe (prio 2)<br/>keys, mando_tick, servos 10 ms"]
        INF -- "q_orden" --> Q1[("queue")]
        DOG["tarea_perro (prio 11)"]
    end
    subgraph C0["Core 0"]
        LOOP["tarea_lazo (prio 5)<br/>every 3 ms + pass time"]
        LAW["eq_ley()<br/>u = Kp e + Kd gy + Kv(ws - wref)<br/>+ friction, ceiling 2.8 V<br/>+/- u_giro"]
        FOC["lazo_foc()<br/>loopFOC + move x2"]
    end
    Q1 --> LOOP
    PHOTO -- "eq_foto()" --> LAW
    LOOP --> LAW --> |"MOT[i]->target"| FOC
    ENC["AS5600 x2<br/>I2C0 / I2C1"] -- "getSensorAngle()" --> FOC
    FOC -- "3PWM, MCPWM groups 0/1" --> DRV["Drivers FOC1 / FOC2<br/>GM3506 motors"]
    LOOP -- "q_aviso" --> INF
    DOG -. "EN = 0 if no pass for 50 ms" .-> DRV
```

Step by step:

1. **Acquisition (core 1).** The BNO085 lowers INT; the SPI HAL notifies `tarea_imu`, which calls `sh2_service()` while INT stays low, up to 32 times (`src/hw/vega_imu.cpp:235-258`). The callback stores the calibrated gyroscope and integrates a gyro heading, or stores the rotation-vector quaternion (`src/hw/vega_imu.cpp:179-226`). Each sample gets two timestamps: arrival, and sample time = arrival minus the sensor's reported delay, rejected if older than 200 ms (`IMU_EDAD_MUESTRA_MAX_US`, `src/hw/vega_imu.cpp:159-175`).
2. **Robot frame.** `imu_robot()` rotates the quaternion and the gyro by `IMU_GIRO_MONTAJE_GRADOS` = −90° about Z (sensor mounted with forward = −Y, `src/config/vega_config.h:117-118`) and computes roll, pitch and yaw (`src/hw/vega_imu.cpp:334-371`).
3. **Publication.** `eq_foto_publicar()` copies the result into the photo `g_eq_imu` under `imu.mux` (`src/hw/vega_imu.cpp:261-279`).
4. **Use (core 0).** Each pass, `eq_ley()` takes a copy with `eq_foto()` and computes its age as *now − oldest arrival of the two reports* (`src/hw/vega_imu.cpp:374-389`); an invalid or > 50 ms photo cuts (`src/lazo/vega_lazo.cpp:739-742`).
5. **Encoders.** Wheel angles come from SimpleFOC's `shaft_angle`/`shaft_velocity`, fed by `AS5600Seguro::getSensorAngle()` inside `loopFOC()`: it counts read failures, returns the last good angle on failure and subtracts the calibrated correction table (`src/hw/vega_hw.cpp:133-157`).
6. **Law.** `eq_ley()` (`src/lazo/vega_lazo.cpp:716-856`) builds the wheel voltages; see [CONTROL.md](CONTROL.md). It writes `MOT[0]->target` and `MOT[1]->target` (`810-811`) and ends with the balance cuts (`855`).
7. **Actuation.** In the same pass `lazo_foc()` runs `loopFOC()` + `move()` on both motors (`1304-1316`); in torque mode the target is the q-axis voltage, applied by the 3-PWM drivers on MCPWM groups 0 and 1.

---

## 7. Autonomous start state machine

`mando_tick()` runs once per report-task pass (core 1) and drives the robot by sending the same commands as the keyboard (`src/mando/vega_mando.cpp:1-27`, `757-800`).

| State | Function | Leaves when |
|---|---|---|
| `VENTANA` | `md_ventana` (`525-539`) | 8 s (`AUTO_VENTANA_MS`, `src/config/vega_config.h:393`) → `COMPROBAR`; any key or BOOT → `MANUAL` |
| `COMPROBAR` | `md_comprobar` (`542-567`) | aborts on: ≥ 1 abnormal reset, IMU not ready or stale (≥ 30 ms), invalid NVS zeros, NVS direction ≠ measured signs, height table not `INTERPOLA`, any encoder I²C error during the window; else → `PREPARAR` |
| `PREPARAR` | `md_preparar` (`570-606`) | arms (`i`), engages legs at NOMINAL, takes θ₀ from the NOMINAL table entry → `ESPERA_ERGUIDO` |
| `ESPERA_ERGUIDO` | `md_espera` (`609-644`) | upright for 2 s: \|pitch − θ₀\| < 3°, \|roll\| < 10°, \|gy\| < 20 °/s, IMU < 30 ms, stick centred (`md_erguido`, `178-190`; thresholds `src/config/vega_config.h:398-402`) → sends `g` → `MOTORES` |
| `MOTORES` | `md_motores` (`647-661`) | loop closed → `ENTRAR`; no `LAZO` in 6 s → `ABORTADO` |
| `ENTRAR` | `md_entrar` (`664-694`) | sends `q` → `QUIETO`; rejected `q` → back to wait (3 rejections → `ABORTADO`) |
| `QUIETO` / `CONDUCE` / `ALTURA` | `md_equilibrando` (`697-716`) | balance lost → `CORTADO` |
| `CORTADO` | `md_cortado` (`719-739`) | hold A for 1 s → `PREPARAR` |
| `ABORTADO` | `md_abortado` (`742-749`) | repeats the reason; power cycle or PC |
| `MANUAL` | — | keyboard in charge; bench tests enabled (`E->ensayos.ok = 1`, `154-161`) |

# Arquitectura

[English](ARCHITECTURE.md) · **Español**

Este documento describe el firmware de VEGA tal como está en `src/`. Cada afirmación cita el fichero y la línea donde puede comprobarse. Los identificadores y los comentarios del código están en español y se citan tal cual.

- [1. Mapa de módulos](#1-mapa-de-módulos)
- [2. Arranque (`app_main`)](#2-arranque-app_main)
- [3. Tareas de FreeRTOS, núcleos y prioridades](#3-tareas-de-freertos-núcleos-y-prioridades)
- [4. La pasada del lazo de control](#4-la-pasada-del-lazo-de-control)
- [5. Estado compartido: `vega_estado_t`](#5-estado-compartido-vega_estado_t)
- [6. Flujo de datos: IMU → lazo → motores](#6-flujo-de-datos-imu--lazo--motores)
- [7. Máquina de estados del arranque autónomo](#7-máquina-de-estados-del-arranque-autónomo)

---

## 1. Mapa de módulos

`src/CMakeLists.txt` compila todos los `.c`/`.cpp` de `src/` y añade cada carpeta como directorio de inclusión (`config hw lazo calibracion ensayos mando ui`).

| Carpeta | Ficheros | Responsabilidad |
|---|---|---|
| `src/` | `main.cpp` | `app_main()`: la secuencia de arranque y la creación de las tareas; contiene la única instancia del estado compartido (`static vega_estado_t s_estado;`, `src/main.cpp:81`). |
| `config/` | `vega_config.h` | Todas las constantes de ajuste: tensiones, ganancias, umbrales de corte, periodos, prioridades de las tareas (20 secciones numeradas, índice en `src/config/vega_config.h:18-28`). |
| | `vega_pines.h` | Pines y periféricos (véase [HARDWARE.es.md](HARDWARE.es.md)). |
| | `vega_tipos.h` | Enumeraciones y estructuras: órdenes `orden_t`, avisos `aviso_cod_t`, rechazos, motivos de corte `corte_t` (`src/config/vega_tipos.h:170-175`). |
| | `vega_estado.h` | El estado compartido `vega_estado_t` (`src/config/vega_estado.h:255-272`). |
| `hw/` | `vega_hw.cpp` | Motores, drivers y encoders AS5600 (objetos de SimpleFOC, `src/hw/vega_hw.cpp:66-75`), corte de par `hw_quitar_en()`, tarea de vigilancia del I²C, servos de las patas (LEDC), ADC de la batería. |
| | `vega_imu.cpp` | BNO085 por SPI (SH2): `tarea_imu`, rotación de ejes al sistema de referencia del robot y la «foto» que lee el lazo. |
| | `vega_nvs.cpp` | Almacenamiento en flash (espacio de nombres `tfg_foc`): cero y sentido de los motores, tablas de los encoders, contador de arranques, indicador `en_marcha`, mando emparejado (`src/hw/vega_nvs.cpp:5-10`). |
| `lazo/` | `vega_lazo.cpp` | La tarea de control (`tarea_lazo`), la ley de equilibrio `eq_ley`, el despacho de órdenes, los cortes, las rampas de altura y la tarea del perro guardián `tarea_perro`. |
| | `vega_lazo_medida.cpp` | Registro de medidas que el lazo deja para la consola (seguimiento EQ POS / EQ GIRO / EQ ALT, ventanas EQ). |
| | `vega_lazo_interno.h` | Interfaz interna compartida solo con `calibracion/` y `ensayos/`, que se ejecutan dentro de la tarea del lazo. |
| `mando/` | `vega_mando.cpp` | Mando de Xbox y máquina de estados del arranque autónomo (`mando_tick`), ejecutada desde la tarea de informe. |
| | `mando_bp32.c` | Puente en C con Bluepad32/BTstack; tiene su propia tarea `bt`. |
| `calibracion/` | `vega_calibracion.cpp` | Calibraciones que dejan datos para el programa final: `c k n N x l L r e 7` (`src/calibracion/vega_calibracion.cpp:6-20`). |
| `ensayos/` | `vega_ensayos.cpp` | Ensayos de banco, válidos solo en modo MANUAL (véase [TESTING.es.md](TESTING.es.md)). |
| `ui/` | `vega_ui.cpp` | Consola: lectura y despacho de teclas, las líneas de informe de 1 Hz y `tarea_informe`. |
| | `vega_avisos.cpp` | Convierte los avisos del lazo (cola `q_aviso`) en líneas de la consola. |

El código de terceros está en `components/` (`esp_simplefoc`, `sh2_bno08x`), en `managed_components/` (descargado a partir de `dependencies.lock`) y en `external/bluepad32` (traído con un script, véase [BUILD.es.md](BUILD.es.md)).

Regla de diseño expresada en el código: cada módulo recibe un puntero al estado compartido al arrancar y no hay variables `extern` entre módulos (`src/main.cpp:98-109`).

---

## 2. Arranque (`app_main`)

`app_main()` (`src/main.cpp:387-413`) se ejecuta una vez y retorna; a partir de ahí el robot vive en las tareas que crea. Los pasos, con la numeración del código (`src/main.cpp:4-17`):

| # | Llamada | Qué hace |
|---|---|---|
| 1 | `iniciar_modulos()` | Entrega `&s_estado` a todos los módulos (`src/main.cpp:99-109`). |
| 2 | `contar_reinicios_anomalos()` | Cuenta los reinicios anómalos consecutivos (pánico, perros guardianes, caída de tensión) en memoria RTC, que sobrevive a un reinicio (`src/main.cpp:90-91`, `119-127`). |
| 3 | `imprimir_cabecera()` | Chip, motivo del reinicio, pines. |
| 4 | `cargar_nvs()` | Lee de la flash los ceros de los motores y el contador de arranques (`src/main.cpp:159-172`). |
| 5 | `imprimir_configuracion()` | Imprime la configuración de arranque (`src/main.cpp:179-242`). |
| 6 | `crear_colas()` | `q_orden` (8 huecos) y `q_aviso` (16 huecos) (`src/main.cpp:253-262`; tamaños en `src/config/vega_config.h:555-556`). Si falla, el programa se queda en REPOSO. |
| 7 | `iniciar_perifericos()` | Encoders + vigilancia del I²C, ADC de la batería, LEDC de los servos **sin pulsos**, teclado USB, botón BOOT, dirección del mando emparejado (`src/main.cpp:279-300`). |
| 8 | `vega_imu_arrancar()` | SPI + SH2, vector de rotación y giroscopio calibrado a 100 Hz; espera hasta 5 s al primer informe (`src/hw/vega_imu.cpp:76-126`). |
| 9 | `crear_tareas()` | Crea las cinco tareas del [§3](#3-tareas-de-freertos-núcleos-y-prioridades) (`src/main.cpp:311-322`). |
| 10 | `arrancar_mando()` | Arranca el BLE salvo que haya habido ≥ 3 reinicios anómalos consecutivos (`src/main.cpp:331-339`). |
| 11 | `imprimir_resumen()` | Alturas, rumbo, resumen del mando; guarda `t_app_fin`, que abre la ventana de 8 s del arranque autónomo (`src/main.cpp:412`). |

Una comprobación en tiempo de compilación obliga a un tick de FreeRTOS de 1 ms: `static_assert(configTICK_RATE_HZ >= 1000, ...)` (`src/main.cpp:61-62`), respaldada por `CONFIG_FREERTOS_HZ=1000` (`sdkconfig.defaults:49`).

Al encender, los drivers no están habilitados y las ruedas giran libres; los servos no reciben ningún pulso hasta que se enganchan (`src/main.cpp:241`, `src/hw/vega_hw.cpp:242-272`).

---

## 3. Tareas de FreeRTOS, núcleos y prioridades

El núcleo 0 ejecuta solo el lazo de control; todo lo demás está en el núcleo 1 (`src/main.cpp:303-308`). Un número mayor indica una prioridad mayor.

| Tarea | Función | Núcleo | Prioridad | Pila (bytes) | Ritmo | Definida en |
|---|---|---|---|---|---|---|
| `lazo` | `tarea_lazo` | **0** | 5 | 8192 | una pasada y después `vTaskDelay` del periodo seleccionado (3 ms) | `src/config/vega_config.h:540-542`, `src/lazo/vega_lazo.cpp:1403-1477` |
| `informe` | `tarea_informe` | 1 | 2 | 6144 | cada 10 ms (`vTaskDelayUntil`, `PERIODO_TECLADO_MS`) | `src/config/vega_config.h:543-545`, `419`; `src/ui/vega_ui.cpp:842-913` |
| `imu` | `tarea_imu` | 1 | 10 | 4096 | la despierta el flanco de INT de la IMU (notificación de tarea), con tiempo de espera de 1 s | `src/config/vega_config.h:546-548`; `src/hw/vega_imu.cpp:304-324` |
| `perro` | `tarea_perro` | 1 | 11 | 2048 | cada 10 ms (`EQ_PERRO_TICK_MS`) | `src/config/vega_config.h:549-551`, `222`; `src/lazo/vega_lazo.cpp:1485-1504` |
| `vigilante` | `tarea_vigilante` | 1 | 1 | 3072 | cada 5 s (`VIGILANTE_MS`) | `src/config/vega_config.h:552-554`, `157`; `src/hw/vega_hw.cpp:206-213` |
| `bt` | `tarea_bt` (bucle de ejecución de BTstack) | 1 | 3 | 8192 | bucle de eventos | `src/mando/mando_bp32.c:335-349` |

El propio controlador BLE queda fijado al núcleo 1 mediante `CONFIG_BT_CTRL_PINNED_TO_CORE_1=y` (`sdkconfig.defaults:58-59`: *"El controlador BLE en el nucleo 1: el 0 es del lazo de equilibrio (3 ms)"*).

Qué hacen las tareas del núcleo 1:

- **`informe`** (`src/ui/vega_ui.cpp:852-912`): lee las teclas, imprime los avisos del lazo, ejecuta el tick de control de los servos (`servo_control_tick`, 10 ms), las capturas de la IMU, la máquina de estados del mando `mando_tick`, una línea `EQ` cada 100 ms durante el equilibrio y, una vez por segundo, la lectura de la batería y las líneas de informe `A`, `B`, `I`, `M`, `C`.
- **`imu`**: vacía los informes SH2 y publica una foto nueva para el lazo (véase el [§6](#6-flujo-de-datos-imu--lazo--motores)).
- **`perro`** (perro guardián): si la ley de equilibrio está activa y el contador de pasadas del lazo no ha cambiado en 50 ms, pone a nivel bajo por sí misma los pines EN de los dos drivers e indica al lazo que corte (véase [PROTECTIONS.es.md](PROTECTIONS.es.md#3-perro-guardián-y-parada-manual)).
- **`vigilante`**: sondea la dirección `0x36` en los dos buses I²C de los encoders (`src/hw/vega_hw.cpp:195-203`); se activa y desactiva con la tecla `z`.
- **`bt`**: Bluepad32 sobre BTstack. LB+RB se atiende directamente en este hilo (`mando_matar()`, `src/mando/mando_bp32.c:305`).

### Comunicación entre tareas

| Mecanismo | Sentido | Dónde |
|---|---|---|
| Cola `q_orden` (`orden_t`, 8 huecos) | teclado y mando → lazo | creada en `src/main.cpp:255`; enviada por `enviar()` `src/lazo/vega_lazo.cpp:1507-1512`; vaciada al inicio de cada pasada `src/lazo/vega_lazo.cpp:1413-1415` |
| Cola `q_aviso` (`aviso_t`: código, motor, motivo, valor; 16 huecos) | lazo → tarea de informe | creada en `src/main.cpp:256`; `avisar()` `src/lazo/vega_lazo.cpp:167-175`; estructura `src/config/vega_tipos.h:177-183` |
| Spinlock `mux_lazo` | medidas del lazo leídas por la consola | `src/config/vega_estado.h:29` |
| Spinlock `imu.mux` | tarea de la IMU ↔ lectores | `src/config/vega_estado.h:152` |
| «Contadores de petición» (`*_pide`) | la interfaz incrementa un contador y el lazo lo atiende cuando ve el cambio | `src/config/vega_estado.h:72-73`, `src/lazo/vega_lazo.cpp:77-79` |

El lazo nunca imprime: *"El lazo NUNCA imprime: cuenta lo que pasa con avisar() y la tarea de informe lo escribe."* (`src/lazo/vega_lazo.cpp:26`). Si `q_aviso` está llena, el aviso se descarta (`src/lazo/vega_lazo.cpp:166`).

---

## 4. La pasada del lazo de control

`tarea_lazo` (`src/lazo/vega_lazo.cpp:1403-1477`) repite esta secuencia (enumerada también en la cabecera del fichero, `src/lazo/vega_lazo.cpp:5-18`):

1. **Órdenes**: vacía `q_orden` y ejecuta cada una con `aplicar_orden()` (`1411-1418`). Una pasada cuyas órdenes tardaron más de `ORDEN_LARGA_US` = 5 ms se excluye de las estadísticas de tiempo (`src/config/vega_config.h:110`).
2. **Perro guardián**: si `tarea_perro` ha saltado, corta (`lazo_perro_pendiente`, `1294-1301`).
3. Muestreo de la **calibración `e`** y **rampa de altura de las patas** en cualquier estado (`1422-1423`).
4. **Con los motores en `EST_LAZO`** (`1432-1449`):
   - a. paso del ensayo de 10 minutos, si está en curso;
   - b. **ley de equilibrio `eq_ley()`** si hay una sesión de equilibrio abierta: calcula la tensión de cada rueda;
   - c. paso del ensayo de arranque de rueda (`arr_pasada`);
   - d. **FOC de los dos motores**: `loopFOC()` + `move()` por motor, cada uno cronometrado (`lazo_foc`, `1304-1316`);
   - e. ensayo de bloqueo, cortes por motor (`lazo_cortes_motor`, `1319-1335`), fin del escalón de pico de 4,2 V (`lazo_pico`, `1338-1352`).

   Sin `EST_LAZO`, los encoders se leen cada 10 pasadas (`PASADAS_ENC_OTRO`, `src/config/vega_config.h:155`).
5. **Medidas**: `calc` = tiempo empleado en esta pasada, `dt` = tiempo desde la anterior; las pasadas cuyo `calc` supera el 80 % del periodo se cuentan aparte (`MARGEN_CABE`, `src/config/vega_config.h:108`; `1383-1384`).
6. **Corte por pasada larga** si `calc` > 20 ms (`1459`, `1471-1473`) y, a continuación, `vTaskDelay(pdMS_TO_TICKS(PERIODO_MS[...]))` (`1475`).

**Periodo.** Los periodos seleccionables son 1, 2, 3 y 5 ms, y el programa arranca en el índice 2 = **3 ms** (`src/config/vega_config.h:104-106`; la tecla `t` los recorre). La espera se hace *después* del trabajo de la pasada (`vTaskDelay`, no `vTaskDelayUntil`), de modo que el intervalo real entre pasadas es el descanso de 3 ms más el tiempo de cálculo. El propio comentario de dimensionado del código sitúa el lazo de equilibrio en unas 275 pasadas por segundo: *"4 s a 400/s de sobra (el lazo va a ~275/s)"* (`src/config/vega_config.h:524`). El `dt` medido por pasada se imprime en la línea `A`.

Estados del robot (`NOMBRE_ESTADO`, `src/config/vega_config.h:426`): `REPOSO` (drivers apagados) → `i` → `ARMADO` (drivers configurados, sin par) → `g` → `ARRANCANDO` → `LAZO` (motores en lazo cerrado en modo ángulo) → `q` → sesión de equilibrio (motores pasados a modo par/tensión, `src/lazo/vega_lazo.cpp:896-902`). Cualquier corte vuelve a `ARMADO` (`cortar()`, `src/lazo/vega_lazo.cpp:445-453`).

---

## 5. Estado compartido: `vega_estado_t`

Una estructura, una instancia, un grupo por subsistema (`src/config/vega_estado.h:1-16`, `255-272`). El comentario de cada grupo indica su módulo propietario y quién más lo escribe.

| Campo | Tipo | Propietario (y otros escritores) | Contenido |
|---|---|---|---|
| `sync` | `vega_sync_t` | main | las dos colas y `mux_lazo` |
| `robot` | `vega_robot_t` | lazo (también perro) | estado, escalón de tensión, periodo, ganancia P, contadores de cortes y del perro guardián |
| `eq` | `vega_eq_t` | lazo (también calibracion, mando, ui, perro) | `on`, índices de ganancia, `th0_gr` (θ₀), `kd_v` (Kd vigente), signos de las ruedas |
| `fric` | `vega_fric_t` | ui, ensayos (lo lee lazo) | compensación de fricción activada/desactivada y `U_f`, estimador de velocidad |
| `pos` | `vega_pos_t` | lazo (peticiones de ui) | término de mantenimiento de posición: `pedido/on`, índices de Kx/Kxd, `x_cm`, `xref_cm`, integral |
| `giro` | `vega_giro_t` | lazo (peticiones de ui) | seguidor de rumbo: activación, índices de Kψ/Kr, fuente, referencia |
| `alt` | `vega_alt_t` | lazo (también ui, calibracion) | rampa de altura, postura actual, θ₀ y Kd por postura |
| `servo` | `vega_servo_t` | hw (también lazo, ensayos, main) | estado de los pulsos de las dos patas |
| `imu` | `vega_imu_t` | hw/imu (también ui, main) | último estado de la IMU bajo `imu.mux`, frecuencia pedida/aplicada |
| `vig` | `vega_vig_t` | hw (también ensayos) | contadores de la vigilancia del I²C |
| `hw` | `vega_hw_t` | hw, calibracion, main | tablas de corrección de los encoders, teclado correcto |
| `mando` | `vega_mando_t` | mando (también lazo, main) | petición del stick `v_obj/w_obj`, `v_ref/w_ref` con rampa (escritas solo por el lazo), `dx_cm`, `epsi_gr` |
| `prod` | `vega_prod_t` | hw (también lazo) | ceros de initFOC leídos de la NVS, contador de arranques |
| `cal` | `vega_cal_t` | calibracion | resultados de las calibraciones |
| `ensayos` | `vega_ensayos_t` | ensayos (también lazo, mando, ui) | estado de los ensayos de banco; `ok` = modo MANUAL alcanzado |
| `medida` | `vega_medida_t` | lazo (ui reinicia las ventanas) | ventanas de tiempos por pasada, `pasadas_total` (vigilado por el perro guardián), estadísticas EQ |

Reglas de concurrencia escritas en la cabecera (`src/config/vega_estado.h:10-14`): el lazo corre en el núcleo 0 y todo lo demás en el núcleo 1; `volatile` solo obliga a releer, y las lecturas a medias se evitan con los spinlocks `mux_lazo` e `imu.mux`.

Valores de arranque que conviene conocer (todos en `src/config/vega_estado.h`): término de posición pedido (`pedido = 1`, línea 75), seguidor de rumbo activado con el giroscopio como fuente (líneas 95-98), compensación de fricción activada a `F17_UF_INICIAL_V` = 0,30 V (líneas 65-66), Kd vigente = `ALT_KD_REF` = 3,0 (línea 56), tabla de θ₀ por postura `{8.62, 6.77, 6.60}` ° y tabla de Kd `{2.76, 3.0, 3.00}` para BAJA/NOMINAL/ALTA (líneas 121-123).

---

## 6. Flujo de datos: IMU → lazo → motores

```mermaid
flowchart LR
    subgraph C1["Núcleo 1"]
        BNO["BNO085<br/>SPI2, INT GPIO14"] -- "flanco de INT" --> IMU["tarea_imu (prio 10)<br/>vacía los informes SH2<br/>rota -90 grados sobre Z"]
        IMU -- "eq_foto_publicar()<br/>bajo imu.mux" --> PHOTO[("g_eq_imu<br/>pitch, roll, gy, gz, yaw<br/>tiempos de llegada y de muestra")]
        KEYS["Teclado USB /<br/>Xbox BLE (tarea bt)"] --> INF["tarea_informe (prio 2)<br/>teclas, mando_tick, servos 10 ms"]
        INF -- "q_orden" --> Q1[("cola")]
        DOG["tarea_perro (prio 11)"]
    end
    subgraph C0["Núcleo 0"]
        LOOP["tarea_lazo (prio 5)<br/>cada 3 ms + tiempo de pasada"]
        LAW["eq_ley()<br/>u = Kp e + Kd gy + Kv(ws - wref)<br/>+ fricción, techo 2,8 V<br/>+/- u_giro"]
        FOC["lazo_foc()<br/>loopFOC + move x2"]
    end
    Q1 --> LOOP
    PHOTO -- "eq_foto()" --> LAW
    LOOP --> LAW --> |"MOT[i]->target"| FOC
    ENC["AS5600 x2<br/>I2C0 / I2C1"] -- "getSensorAngle()" --> FOC
    FOC -- "3PWM, grupos MCPWM 0/1" --> DRV["Drivers FOC1 / FOC2<br/>motores GM3506"]
    LOOP -- "q_aviso" --> INF
    DOG -. "EN = 0 si 50 ms sin pasada" .-> DRV
```

Paso a paso:

1. **Adquisición (núcleo 1).** El BNO085 baja INT; la HAL de SPI notifica a `tarea_imu`, que llama a `sh2_service()` mientras INT siga a nivel bajo, hasta 32 veces (`src/hw/vega_imu.cpp:235-258`). La función de retorno guarda el giroscopio calibrado e integra un rumbo giroscópico, o guarda el cuaternión del vector de rotación (`src/hw/vega_imu.cpp:179-226`). Cada muestra recibe dos marcas de tiempo: la de llegada y la de muestra = llegada menos el retardo que indica el sensor, que se rechaza si tiene más de 200 ms de antigüedad (`IMU_EDAD_MUESTRA_MAX_US`, `src/hw/vega_imu.cpp:159-175`).
2. **Sistema de referencia del robot.** `imu_robot()` rota el cuaternión y el giroscopio `IMU_GIRO_MONTAJE_GRADOS` = −90° sobre Z (sensor montado con el frente = −Y, `src/config/vega_config.h:117-118`) y calcula el alabeo, el cabeceo y la guiñada (`src/hw/vega_imu.cpp:334-371`).
3. **Publicación.** `eq_foto_publicar()` copia el resultado en la foto `g_eq_imu` bajo `imu.mux` (`src/hw/vega_imu.cpp:261-279`).
4. **Uso (núcleo 0).** En cada pasada, `eq_ley()` toma una copia con `eq_foto()` y calcula su antigüedad como *ahora − llegada más antigua de los dos informes* (`src/hw/vega_imu.cpp:374-389`); una foto no válida o de más de 50 ms provoca un corte (`src/lazo/vega_lazo.cpp:739-742`).
5. **Encoders.** Los ángulos de las ruedas salen de `shaft_angle`/`shaft_velocity` de SimpleFOC, alimentados por `AS5600Seguro::getSensorAngle()` dentro de `loopFOC()`: cuenta los fallos de lectura, devuelve el último ángulo válido cuando falla y resta la tabla de corrección calibrada (`src/hw/vega_hw.cpp:133-157`).
6. **Ley.** `eq_ley()` (`src/lazo/vega_lazo.cpp:716-856`) construye las tensiones de las ruedas; véase [CONTROL.es.md](CONTROL.es.md). Escribe `MOT[0]->target` y `MOT[1]->target` (`810-811`) y termina con los cortes de equilibrio (`855`).
7. **Actuación.** En la misma pasada, `lazo_foc()` ejecuta `loopFOC()` + `move()` en los dos motores (`1304-1316`); en modo par, el objetivo es la tensión del eje q, aplicada por los drivers de 3 PWM en los grupos MCPWM 0 y 1.

---

## 7. Máquina de estados del arranque autónomo

`mando_tick()` se ejecuta una vez por pasada de la tarea de informe (núcleo 1) y gobierna el robot enviando las mismas órdenes que el teclado (`src/mando/vega_mando.cpp:1-27`, `757-800`).

| Estado | Función | Sale cuando |
|---|---|---|
| `VENTANA` | `md_ventana` (`525-539`) | 8 s (`AUTO_VENTANA_MS`, `src/config/vega_config.h:393`) → `COMPROBAR`; cualquier tecla o BOOT → `MANUAL` |
| `COMPROBAR` | `md_comprobar` (`542-567`) | aborta si: ≥ 1 reinicio anómalo, IMU no lista o sin datos recientes (≥ 30 ms), ceros de la NVS no válidos, sentido de la NVS ≠ signos medidos, tabla de alturas distinta de `INTERPOLA`, cualquier error I²C de un encoder durante la ventana; si no → `PREPARAR` |
| `PREPARAR` | `md_preparar` (`570-606`) | arma (`i`), engancha las patas en NOMINAL, toma θ₀ de la entrada NOMINAL de la tabla → `ESPERA_ERGUIDO` |
| `ESPERA_ERGUIDO` | `md_espera` (`609-644`) | erguido durante 2 s: \|pitch − θ₀\| < 3°, \|roll\| < 10°, \|gy\| < 20 °/s, IMU < 30 ms, stick centrado (`md_erguido`, `178-190`; umbrales `src/config/vega_config.h:398-402`) → envía `g` → `MOTORES` |
| `MOTORES` | `md_motores` (`647-661`) | lazo cerrado → `ENTRAR`; sin `LAZO` en 6 s → `ABORTADO` |
| `ENTRAR` | `md_entrar` (`664-694`) | envía `q` → `QUIETO`; `q` rechazada → vuelve a esperar (3 rechazos → `ABORTADO`) |
| `QUIETO` / `CONDUCE` / `ALTURA` | `md_equilibrando` (`697-716`) | equilibrio perdido → `CORTADO` |
| `CORTADO` | `md_cortado` (`719-739`) | A mantenido 1 s → `PREPARAR` |
| `ABORTADO` | `md_abortado` (`742-749`) | repite el motivo; apagar y encender o PC |
| `MANUAL` | — | manda el teclado; ensayos de banco habilitados (`E->ensayos.ok = 1`, `154-161`) |

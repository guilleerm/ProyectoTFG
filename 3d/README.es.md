# Modelos 3D y CAD

[English](README.md) · **Español**

Diseño mecánico de VEGA: los STL que se imprimieron de verdad para el robot y el proyecto de FreeCAD
del que salen. Los nombres de ficheros y piezas están en español, igual que el código.

```
3d/
  stl/      piezas impresas, un STL por pieza (exportados del proyecto de FreeCAD)
  step/     las piezas diseñadas para el robot como sólidos STEP (exportados del proyecto de FreeCAD)
  cad/      CuerpoRobot.FCStd — el proyecto de FreeCAD con el ensamblaje del robot
            CuerpoRobot_ensamblado.FCStd — copia con la pata izquierda en postura nominal
  scripts/  scripts que generan los planos acotados de la memoria (ver scripts/README.es.md)
```

## `stl/` — piezas impresas

Son los STL de las piezas que se imprimieron y se montaron en el robot; no hay figuras, renders ni
pruebas. Se conservan tal cual se exportaron (mismos nombres, mismos bytes). `L` / `R` en el nombre
indica pata izquierda / derecha; la pata derecha es la simétrica de la izquierda en el CAD.

| Pieza | Izquierda | Derecha | Qué es |
|---|---|---|---|
| Fémur | `CuerpoRobot-FemurL.stl` | `CuerpoRobot-FemurR.stl` | eslabón del muslo |
| Tibia | `CuerpoRobot-TibiaL.stl` | `CuerpoRobot-TibiaR.stl` | parte inferior de la pata; hace también de tapa trasera del motor de la rueda |
| Biela | `CuerpoRobot-BielaL.stl` | `CuerpoRobot-BielaR.stl` | biela del cuadrilátero articulado |
| Anclaje de la biela | `CuerpoRobot-AnclajeBielaL.stl` | `CuerpoRobot-AnclajeBielaR.stl` | anclaje de la biela al cuerpo |
| Travesaño de la biela | `CuerpoRobot-BielaTransversalL.stl` | `CuerpoRobot-BielaTransversalR.stl` | travesaño de la biela |
| Travesaño de la tibia 1 | `CuerpoRobot-TibiaTransversal1L.stl` | `CuerpoRobot-TibiaTransversal1R.stl` | travesaño de la tibia |
| Travesaño de la tibia 2 | `CuerpoRobot-TibiaTransversal2L.stl` | `CuerpoRobot-TibiaTransversal2R.stl` | travesaño de la tibia |

Rueda (un fichero por pieza, impreso dos veces):

| Fichero | Qué es |
|---|---|
| `piernaRobotPrueba-rueda.stl` | neumático, Ø80 mm, con ranuras de rodadura |
| `piernaRobotPrueba-ruedaChasis.stl` | llanta / buje de la rueda |
| `piernaRobotPrueba-ruedaFijacion.stl` | pieza de fijación de la rueda |
| `piernaRobotPrueba-tapaEncoder.stl` | tapa del encoder |

Cuerpo (una de cada):

| Fichero | Qué es |
|---|---|
| `CuerpoRobot-SoportePlacaPrincipal.stl` | soporte de la placa principal |
| `CuerpoRobot-SoportePlacaSecundaria.stl` | soporte de la placa secundaria (distribución de alimentación e IMU) |
| `CuerpoRobot-SujecionBateria.stl` | sujeción de la batería |

> [!NOTE]
> Los paneles de la caja del cuerpo (base, laterales, frontal, trasera y tapa) no están en `stl/`.
> Están en el proyecto de FreeCAD y se pueden exportar desde él como se explica más abajo.

### Parámetros de impresión (de la memoria del TFG)

La memoria del TFG (capítulo 5, tabla 5.3) da estos parámetros para las piezas impresas:

| Grupo | Material | Relleno | Altura de capa |
|---|---|---|---|
| Cuerpo y soportes de placa | PLA+ (blanco) | 25 % giroide | 0,28 mm |
| Patas (fémur, biela, tibia, anclaje de la biela, pasadores) ×2 | PETG (naranja) | 25 % giroide | 0,28 mm |
| Neumático ×2 | TPU | 25 % giroide | 0,28 mm |
| Llanta, fijación y tapa del encoder ×2 | PETG (naranja) | 25 % giroide | 0,28 mm |

Impreso en una Ender 3 modificada con Klipper y laminado con OrcaSlicer 2.4.2. La memoria no indica
el diámetro de la boquilla. Las piezas se unen con insertos térmicos M3 y tornillos M2/M2,5/M3/M4; la
lista completa está en la memoria.

## `step/` — modelos STEP

Las 27 piezas diseñadas por el autor, un sólido por fichero (STEP AP214), para abrirlas o modificarlas
en cualquier programa de CAD. Se exportaron con FreeCAD 26.3 desde `cad/CuerpoRobot.FCStd`, cada una
en su sitio del ensamblaje (las mismas coordenadas que el proyecto), y se comprobaron leyendo de nuevo
cada fichero: un sólido válido con el volumen de la pieza en el modelo. No incluyen los componentes
comprados (servos, motores, placas, batería, encoder).

| Grupo | Ficheros |
|---|---|
| Caja del cuerpo | `CuerpoRobot-Base.step`, `CuerpoRobot-pIZQ.step`, `CuerpoRobot-pDER.step` (laterales), `CuerpoRobot-pFRONTAL.step`, `CuerpoRobot-pTRASERA.step`, `CuerpoRobot-Tapa.step` |
| Soportes del cuerpo | `CuerpoRobot-SoportePlacaPrincipal.step`, `CuerpoRobot-SoportePlacaSecundaria.step`, `CuerpoRobot-SujecionBateria.step` |
| Patas (`L` y `R` de cada una) | `CuerpoRobot-Femur*.step`, `CuerpoRobot-Biela*.step`, `CuerpoRobot-AnclajeBiela*.step`, `CuerpoRobot-BielaTransversal*.step`, `CuerpoRobot-Tibia*.step`, `CuerpoRobot-TibiaTransversal1*.step`, `CuerpoRobot-TibiaTransversal2*.step` |
| Rueda (la izquierda; se imprime dos veces) | `CuerpoRobot-RuedaL.step` (neumático), `CuerpoRobot-RuedaChasisL.step` (llanta), `CuerpoRobot-RuedaFijacionL.step` (fijación), `CuerpoRobot-TapaEncoderL.step` (tapa del encoder) |

## `cad/` — proyecto de FreeCAD

`CuerpoRobot.FCStd` es el proyecto de FreeCAD del robot: el cuerpo, las dos patas, las ruedas y la
electrónica montada, ensamblados en la postura de diseño. Se abre con [FreeCAD](https://www.freecad.org/)
(se guardó con una versión de desarrollo de FreeCAD 26.3; puede que las versiones anteriores no lo
abran bien). Se modela la pata izquierda; la derecha se obtiene de ella por simetría y se actualiza
sola.

`CuerpoRobot_ensamblado.FCStd` es una copia del proyecto con la pata izquierda llevada a su postura
nominal; es el modelo que leen los scripts de los planos de [`scripts/`](scripts/README.es.md).

### Exportar un STL

1. Abre `CuerpoRobot.FCStd` en FreeCAD.
2. En el árbol del modelo, selecciona el cuerpo de la pieza (por ejemplo, `FemurL`).
3. **Archivo → Exportar…**, elige *STL Mesh (\*.stl)* y guárdalo como `CuerpoRobot-<Pieza>.stl`.

La resolución de la malla se puede ajustar antes de exportar en **Editar → Preferencias →
Importar-Exportar → Mesh Formats** (desviación máxima).

## Licencia

Las piezas diseñadas por el autor (los STL y los modelos del proyecto de FreeCAD) se publican con la
licencia MIT del repositorio; ver [`../LICENSE`](../LICENSE). El proyecto de FreeCAD contiene además
modelos de referencia de componentes comprados (motores, servos, placas, rodamiento…) importados de
sus fabricantes o de terceros; esos mantienen sus propias condiciones, ver
[`../THIRD_PARTY.es.md`](../THIRD_PARTY.es.md).

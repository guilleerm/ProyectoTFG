# Scripts de la fase 21 (refactor sin cambio de comportamiento)

Se guardan como registro de COMO se genero cada commit de la rama `refactor`, para poder revisarlo.
No estan pensados para volver a ejecutarse: trabajaron sobre el `src/main.cpp` de `pre-refactor-21`
(`bdd742f`) y algunas rutas apuntan a la carpeta temporal donde se ejecutaron.

| Script | Commit | Que hace |
|---|---|---|
| `inv.py`, `mapa.py` -> `funcs.json`, `func_mod.json` | (auditoria) | trozos de nivel superior, llamadas entre funciones y el modulo asignado a cada funcion |
| `gen_s1.py` | `b90bfb7` | reparte main.cpp por modulos; comprueba que cada linea original esta exactamente una vez |
| `gen_estado.py` -> `estado_nombres.json` | `57f94b3` | las variables compartidas a `vega_estado_t`; g_x -> E->x solo en el codigo |
| `paso_bp32.sh` | `45348a7` | `git mv` de mando_bp32 a su componente + CMakeLists |
| `gen_mod.py <raiz> <hw/lazo/mando/ui>` | `ae8cd64` `9377780` `1c3037e` `5c5e207` | un modulo -> su componente (cabecera, static, E, iniciar) |
| `higiene.py` | `1c6ea7a` | #define -> static constexpr, constantes muertas, tareas con nombre |
| `literales.py`, `elfnm.sh`, `elfcmp.py`, `vegalib.py` | (comprobaciones) | mismas cadenas de consola; mismos simbolos y tamanos en firmware.elf |

## Comentarios al minimo (DECIDIDO 30/10/2026)

`comentarios.py --ovr comentarios_funciones.json <ficheros>`: deja una cabecera por fichero, una linea por funcion/tipo (la del JSON o la primera frase del comentario original), las unidades detras del codigo y las notas de seguridad. Comprueba que el codigo sin comentarios queda identico. El texto completo de los comentarios anteriores esta en el tag `fase-21-banco`.

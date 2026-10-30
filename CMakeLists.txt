cmake_minimum_required(VERSION 3.16.0)
# (fase 20, mando Bluetooth) Bluepad32 5.0.0-beta0 + BTstack, traidos a external/ con
# herramientas/traer_bluepad32.sh (fuera del repositorio). Mismo orden que el ejemplo
# examples/esp32/CMakeLists.txt de esa etiqueta: las variables ANTES de project.cmake,
# el cmake de BTstack (que anade su componente) DESPUES, y project() al final.
set(ENV{BTSTACK_ROOT} ${CMAKE_CURRENT_SOURCE_DIR}/external/bluepad32/external/btstack)
list(APPEND EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/external/bluepad32/src/components)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
include($ENV{BTSTACK_ROOT}/port/esp32/components/btstack/cmake/BTstack_project.cmake)
project(ProyectoTFG_v1)

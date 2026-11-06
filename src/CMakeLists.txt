# Programa del robot: main.cpp + un subdirectorio por modulo (config, hw, lazo, mando, ui).
FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.c ${CMAKE_SOURCE_DIR}/src/*.cpp)

idf_component_register(SRCS ${app_sources}
                       INCLUDE_DIRS "config" "hw" "lazo" "calibracion" "ensayos" "mando" "ui")

cmake_minimum_required(VERSION 3.20.0)

# bindings próprios (robo,*)
list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(eu_zephyr)

target_sources(app PRIVATE
	src/main.c
	src/imu.c
	src/giro.c
	src/motores.c
	src/tof.c
	src/mapa.c
	src/mapeamento.c
	src/controle.c
	src/shell_robo.c
	src/vl53l0x/vl53l0x_platform.c
)

# API do VL53L0X da ST (vem no módulo hal_st do Zephyr) + a nossa camada de plataforma
set(VL53_API ${ZEPHYR_HAL_ST_MODULE_DIR}/sensor/vl53l0x/api/core)
set(VL53_SRC
	${VL53_API}/src/vl53l0x_api.c
	${VL53_API}/src/vl53l0x_api_core.c
	${VL53_API}/src/vl53l0x_api_calibration.c
	${VL53_API}/src/vl53l0x_api_ranging.c
	${VL53_API}/src/vl53l0x_api_strings.c
)
target_sources(app PRIVATE ${VL53_SRC})
set_source_files_properties(${VL53_SRC} PROPERTIES COMPILE_OPTIONS "-w")   # código da ST, sem avisos
target_include_directories(app PRIVATE src ${VL53_API}/inc src/vl53l0x)

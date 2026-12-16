# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pmsm_demos_test)

# The applications of samples/motor_demo (plain C, integers).
set(DEMO_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../../samples/motor_demo/src)
FILE(GLOB app_sources src/*.c)
target_sources(app PRIVATE ${app_sources} ${DEMO_SRC}/demos.c)
target_include_directories(app PRIVATE ${DEMO_SRC})

# UBSan only reports and continues by default; make every finding abort the test.
if(CONFIG_UBSAN)
  zephyr_compile_options(-fno-sanitize-recover=all)
endif()

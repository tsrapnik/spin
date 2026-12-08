# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motor_demo)

target_sources(app PRIVATE src/main.c src/demos.c src/touch.c ../common/sound/sound.c)
target_include_directories(app PRIVATE ../common/sound)
# "sim load" etc. on native_sim: a load torque stands in for the hand.
target_sources_ifdef(CONFIG_PMSM_POWER_STAGE_SIM app PRIVATE ../motor_basic/src/sim_shell.c)

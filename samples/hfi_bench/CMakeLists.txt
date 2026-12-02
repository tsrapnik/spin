# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(hfi_bench)

target_sources(app PRIVATE src/main.c src/drive.c src/hfi.c src/zs.c src/cm.c)
# The AS5600 on the hardware, the plant angle in the simulation.
target_sources_ifdef(CONFIG_AMS_AS5600 app PRIVATE src/enc.c)
target_sources_ifdef(CONFIG_PMSM_POWER_STAGE_SIM app PRIVATE src/sim_rotor.c)

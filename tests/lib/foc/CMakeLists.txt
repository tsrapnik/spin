# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pmsm_foc_test)

target_include_directories(app PRIVATE include)

if(CONFIG_PMSM_FOC_FIXED)
  # Shared bodies only (include/foc_test_core.h); fixed-only tests are in tests/lib/foc_fixed.
  target_sources(app PRIVATE
    src/test_transforms.c
    src/test_svpwm.c
    src/test_pi.c
    src/test_current.c
    src/test_observer.c
    src/test_pll.c
    src/test_split.c
  )
else()
  FILE(GLOB app_sources src/*.c)
  target_sources(app PRIVATE ${app_sources})
endif()

# UBSan only reports and continues by default; make every finding abort the test.
if(CONFIG_UBSAN)
  zephyr_compile_options(-fno-sanitize-recover=all)
endif()

# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pmsm_sim_test)

# The drive (drive.h) runs on either core; sim.c and the tests built on it use
# the float core's building blocks directly and run in the float build only.
target_sources(app PRIVATE
  src/drive.c
  src/test_faults.c
  src/test_hfi_cycle.c
  src/test_hfi_robust.c
  src/test_hfi_start.c
  src/test_low_speed.c
  src/test_position.c
  src/test_speed_noise.c
  src/test_startup.c
)
if(CONFIG_PMSM_FOC_FIXED)
  target_sources(app PRIVATE src/drive_fixed.c)
else()
  target_sources(app PRIVATE
    src/sim.c
    src/test_current_loop.c
    src/test_hot_motor.c
    src/test_inverter.c
    src/test_observer.c
    src/test_plant.c
    src/test_saliency.c
    src/test_speed_loop.c
  )
endif()

# v5 estimators through the SI adapter est.h (either core). The estimator suites only in the unsplit
# scenarios (the split ones run near the timeout, and the estimators do not depend on the split);
# test_temp.c in all, for the split cycle's recorder.
if(CONFIG_PMSM_FOC_FIXED)
  target_sources(app PRIVATE src/est_fixed.c)
else()
  target_sources(app PRIVATE src/est_float.c)
endif()
target_sources(app PRIVATE src/test_temp.c)
if(CONFIG_TEST_DRIVE_DIV EQUAL 1)
  target_sources(app PRIVATE src/test_bridge.c src/test_resist.c src/test_thermal.c)
endif()

# UBSan only reports and continues by default; make every finding abort the test.
if(CONFIG_UBSAN)
  zephyr_compile_options(-fno-sanitize-recover=all)
endif()

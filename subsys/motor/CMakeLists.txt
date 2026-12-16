# SPDX-License-Identifier: MIT

zephyr_library()
# Kernel glue, the same in both builds; the numeric part follows the FOC core (motor_num.h).
zephyr_library_sources(motor.c)
zephyr_library_sources_ifdef(CONFIG_PMSM_FOC_FLOAT motor_float.c)
zephyr_library_sources_ifdef(CONFIG_PMSM_FOC_FIXED motor_fixed.c)
if(CONFIG_PMSM_MOTOR_SHELL)
  zephyr_library_sources(motor_shell.c)
  zephyr_library_sources_ifdef(CONFIG_PMSM_FOC_FLOAT motor_shell_float.c)
  zephyr_library_sources_ifdef(CONFIG_PMSM_FOC_FIXED motor_shell_fixed.c)
endif()

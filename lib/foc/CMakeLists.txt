# SPDX-License-Identifier: MIT

zephyr_library()
zephyr_library_sources(
  transforms.c
  svpwm.c
  pi.c
  gains.c
  foc.c
  observer.c
  pll.c
  hfi.c
  cycle.c
  seq.c
  speed.c
  harm.c
  bridge.c
  resist.c
  thermal.c
  temp.c
)

# Per-PWM-cycle parts into SRAM; seq.c (1 kHz), gains.c and hfi.c (init) stay in flash.
# The split cycle's functions only with CONFIG_PMSM_FOC_SPLIT, the deferred one's only with
# CONFIG_PMSM_FOC_SPLIT_DEFERRED (relocated code is kept even unused).
if(NOT CONFIG_PMSM_FOC_SPLIT)
  zephyr_library_compile_definitions(FOC_NO_SPLIT)
endif()
if(NOT CONFIG_PMSM_FOC_SPLIT_DEFERRED)
  zephyr_library_compile_definitions(FOC_NO_DEFERRED)
endif()

if(CONFIG_PMSM_RAM_TEXT)
  zephyr_code_relocate(
    FILES transforms.c svpwm.c pi.c foc.c observer.c pll.c cycle.c
    LOCATION RAM_TEXT
  )
endif()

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
)

# Per-PWM-cycle parts into SRAM; seq.c (1 kHz), gains.c and hfi.c (init) stay in flash.
if(CONFIG_PMSM_RAM_TEXT)
  zephyr_code_relocate(
    FILES transforms.c svpwm.c pi.c foc.c observer.c pll.c cycle.c
    LOCATION RAM_TEXT
  )
endif()

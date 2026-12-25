# SPDX-License-Identifier: MIT
#
# Fixed-point FOC core (CONFIG_PMSM_FOC_FIXED).

zephyr_library()
zephyr_library_sources(
  q.c
  tables.c
  transforms.c
  svpwm.c
  pi.c
  gains.c
  foc.c
  observer.c
  pll.c
  hfi.c
  cycle.c
  harm.c
  seq.c
  speed.c
  bridge.c
  resist.c
  thermal.c
  temp.c
)

# Per-PWM-cycle parts into SRAM, as lib/foc; gains.c, hfi.c (init) and the sequencer stay in flash.
# The split cycle's functions only with CONFIG_PMSM_FOC_SPLIT, the deferred one's only with
# CONFIG_PMSM_FOC_SPLIT_DEFERRED (relocated code is kept even unused).
# Global: the fast arithmetic is inline in foc_fixed.h, which applications include too.
if(CONFIG_PMSM_FOC_FIXED_FAST)
  zephyr_compile_definitions(FOC_Q_FAST)
endif()

if(NOT CONFIG_PMSM_FOC_SPLIT)
  zephyr_library_compile_definitions(FOC_NO_SPLIT)
endif()
if(NOT CONFIG_PMSM_FOC_SPLIT_DEFERRED)
  zephyr_library_compile_definitions(FOC_NO_DEFERRED)
endif()

if(CONFIG_PMSM_RAM_TEXT)
  zephyr_code_relocate(
    FILES q.c tables.c transforms.c svpwm.c pi.c foc.c observer.c pll.c cycle.c
    LOCATION RAM_TEXT
  )
endif()

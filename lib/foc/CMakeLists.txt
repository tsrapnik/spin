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
)

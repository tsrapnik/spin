/*
 * SPDX-License-Identifier: MIT
 *
 * Test adapter for the FOC core under test: float32 (pmsm/foc.h) or fixed
 * point (pmsm/foc_fixed.h), chosen by CONFIG_PMSM_FOC_FIXED. Shared test
 * bodies state values in SI units as float and convert them with the
 * ft_*() helpers; FT_TOL() picks the tolerance of the core under test.
 */

#ifndef PMSM_TEST_FOC_TEST_CORE_H_
#define PMSM_TEST_FOC_TEST_CORE_H_

#ifdef CONFIG_PMSM_FOC_FIXED
#include "foc_test_fixed.h"
#else
#include "foc_test_float.h"
#endif

#endif /* PMSM_TEST_FOC_TEST_CORE_H_ */

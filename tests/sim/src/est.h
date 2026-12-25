/*
 * SPDX-License-Identifier: MIT
 *
 * SI view of the v5 estimators (bridge model, resistance estimator,
 * thermal model) of the core under test, so one test body runs on both:
 * est_float.c passes the values through, est_fixed.c converts them to per
 * unit on the drive's test bases (drive.h), milli-degrees and Q16 duties.
 * Tests that include this header use no core type but est_*_t.
 */

#ifndef PMSM_SIM_EST_H_
#define PMSM_SIM_EST_H_

#include <stdbool.h>
#include <stdint.h>

#if defined(CONFIG_PMSM_FOC_FIXED)
#include <pmsm/foc_fixed.h>
#define EST_FIXED 1
#else
#include <pmsm/foc.h>
#define EST_FIXED 0
#endif

/** \brief Tolerance: \p f with the float core, \p x with the fixed one. */
#define EST_TOL(f, x) (EST_FIXED ? (x) : (f))

typedef struct foc_bridge est_bridge_t;

/** \brief Bridge parameters in SI units: the fields of the float foc_bridge_params. */
struct est_bridge_si {
	float t_dead[3], i_dead, r_hs[3], r_ls[3], r_shunt[3], alpha, t_ref, ld, lq, rs, ts;
};

/** \brief One PWM period in SI units. */
struct est_period_si {
	float duty[3];
	float i0[2], i1[2]; /* alpha, beta */
	float theta;        /* rotor d axis, rad electrical */
	float vbus;
};

bool est_bridge_init(est_bridge_t *b, const struct est_bridge_si *p);

/** \brief Round duties to what the core takes (Q16 in the fixed build), in place. */
void est_duty(float d[3]);

void est_bridge_dead_time(const est_bridge_t *b, const struct est_period_si *in, float v[2]);
void est_bridge_drop(const est_bridge_t *b, const float i[2], const float d[3], float t_pcb,
		     float v[2]);

typedef struct foc_resist est_resist_t;
typedef struct foc_thermal est_thermal_t;

/** \brief Estimator parameters in SI units: the fields of the float foc_resist_params. */
struct est_resist_si {
	float r0, psi0, r_sigma0, psi_sigma0, r_rate, psi_rate, v_floor, i_min, di_max, dw_max;
	float t_block;
	unsigned int n_block;
	float ld, lq, ts;
};

bool est_resist_init(est_resist_t *e, const struct est_resist_si *p, const est_bridge_t *b);
/** \brief One period; returns the enum foc_resist_gate value (the same in both cores). */
int est_resist_period(est_resist_t *e, const struct est_period_si *b, float omega, float t_pcb,
		      unsigned char use);
double est_r(const est_resist_t *e);          /**< ohm */
double est_r_var(const est_resist_t *e);      /**< ohm^2 */
double est_psi(const est_resist_t *e);        /**< Wb */
double est_psi_var(const est_resist_t *e);    /**< Wb^2 */
double est_r_meas(const est_resist_t *e);     /**< ohm */
double est_r_meas_var(const est_resist_t *e); /**< ohm^2; 0 = none */
uint32_t est_resist_updates(const est_resist_t *e);

/** \brief Thermal parameters in SI units: the fields of the float foc_thermal_params. */
struct est_thermal_si {
	float r_ref, t_ref, alpha, c_th, r_th, p_w1, p_w2, t0, t_sigma0, w_rate, amb_rate;
};

bool est_thermal_init(est_thermal_t *t, const struct est_thermal_si *p);
void est_thermal_predict(est_thermal_t *t, float dt, float i2, float omega);
bool est_thermal_update(est_thermal_t *t, double r, double r_var);
double est_tw(const est_thermal_t *t);       /**< deg C */
double est_tamb(const est_thermal_t *t);     /**< deg C */
double est_tw_var(const est_thermal_t *t);   /**< K^2 */
double est_tamb_var(const est_thermal_t *t); /**< K^2 */
double est_loss(const est_thermal_t *t);     /**< W */
uint32_t est_thermal_updates(const est_thermal_t *t);

typedef struct foc_temp est_temp_t;
struct drive;

/** \brief foc_temp_init() from the SI parameters of its parts. */
bool est_temp_init(est_temp_t *t, const struct est_bridge_si *b, const struct est_resist_si *r,
		   const struct est_thermal_si *th, float t_pcb, float t_limit, float t_band);
/**
 * \brief One thread step of \p dt on drive \p d, as the motor thread does it:
 *        the record if the controller answered, then a new request; without
 *        one the loss from the status current.
 * \return true if a record was taken.
 */
bool est_temp_step(est_temp_t *t, struct drive *d, float dt);
const est_resist_t *est_temp_resist(const est_temp_t *t);
const est_thermal_t *est_temp_thermal(const est_temp_t *t);
double est_temp_derate(const est_temp_t *t); /**< 0..1 */
uint32_t est_temp_recs(const est_temp_t *t);

#endif /* PMSM_SIM_EST_H_ */

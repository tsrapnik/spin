/*
 * SPDX-License-Identifier: MIT
 *
 * The drive of drive.h on the fixed-point core: SI settings to per unit on
 * the test bases, phase currents and bus voltage as ADC counts (rounded and
 * saturated as the sim power stage does), Q16 duties to the plant, and the
 * SI views of the core state after every cycle and command.
 */

#include <math.h>
#include <zephyr/ztest.h>

#include "drive.h"

#define TWO_PI   (2.0 * 3.14159265358979323846)
#define Q_ONE    268435456.0
#define TURN     4294967296.0
#define R_BASE   (DRIVE_V_BASE / DRIVE_I_BASE)
#define L_BASE   (R_BASE / DRIVE_W_BASE)
#define PSI_BASE (DRIVE_V_BASE / DRIVE_W_BASE)

/* The settings the drive was built with (for the API conversions). */
static unsigned int pp_of(const struct drive *d)
{
	return d->fs.pp;
}

/* Per unit (double) to Q3.28, rounded and saturated; NaN gives 0. */
static foc_q q_of(double x)
{
	double r = round(x * Q_ONE);

	if (!(r < 2147483647.0)) {
		return (r == r) ? INT32_MAX : 0;
	}
	return (r <= -2147483648.0) ? INT32_MIN : (foc_q)r;
}

static double d_of(foc_q x)
{
	return (double)x / Q_ONE;
}

static struct foc_q_gain gain_of(double x)
{
	return foc_q_gain_ratio(llround(x * 1099511627776.0), (int64_t)1 << 40);
}

/* rad to an angle, wrapped. */
static foc_ang ang_of(double rad)
{
	double t = rad / TWO_PI;

	return (foc_ang)(uint32_t)(int64_t)llround((t - floor(t)) * TURN);
}

static foc_q bw_of(float hz)
{
	return q_of(TWO_PI * (double)hz / DRIVE_W_BASE);
}

static foc_q i_of(float a)
{
	return q_of((double)a / DRIVE_I_BASE);
}

static float i_si(foc_q x)
{
	return (float)(d_of(x) * DRIVE_I_BASE);
}

/* Mechanical rad/s to electrical per unit, and back. */
static foc_q wm_of(const struct drive *d, float w)
{
	return q_of((double)w * pp_of(d) / DRIVE_W_BASE);
}

static float wm_si(const struct drive *d, foc_q w)
{
	return (float)(d_of(w) * DRIVE_W_BASE / pp_of(d));
}

/* Mechanical rad to an electrical position, and back. */
static foc_pos pos_of(const struct drive *d, double x)
{
	return (foc_pos)llround(x * pp_of(d) / TWO_PI * TURN);
}

static double pos_si(const struct drive *d, int64_t p)
{
	return (double)p / TURN * TWO_PI / pp_of(d);
}

static uint32_t steps_of(float t, float ts)
{
	return (t > 0.0f) ? (uint32_t)lround((double)t / (double)ts) : 0U;
}

static void harm_i_of(struct foc_harm *dst, const drive_harm_t *src, unsigned int n)
{
	for (unsigned int k = 0; k < n; k++) {
		dst[k] = (struct foc_harm){.n = src[k].n, .a = i_of(src[k].a), .b = i_of(src[k].b)};
	}
}

static void harm_i_si(drive_harm_t *dst, const struct foc_harm *src, unsigned int n)
{
	for (unsigned int k = 0; k < n; k++) {
		dst[k] = (drive_harm_t){.n = src[k].n, .a = i_si(src[k].a), .b = i_si(src[k].b)};
	}
}

static void cycle_cfg_of(struct foc_cycle_cfg *c, const drive_cc_t *s)
{
	*c = (struct foc_cycle_cfg){
		.ts = q_of((double)s->ts * DRIVE_W_BASE),
		.rs = q_of((double)s->rs / R_BASE),
		.ls = q_of((double)s->ls / L_BASE),
		.max_duty = (uint16_t)lround((double)s->max_duty * 65536.0),
		.t_adv = q_of((double)s->t_adv * DRIVE_W_BASE),
		.delay = s->delay,
		.div = s->div,
		.bw_current = bw_of(s->bw_current_hz),
		.bw_obs = bw_of(s->bw_obs_hz),
		.bw_pll = bw_of(s->bw_pll_hz),
		.bw_omega = bw_of(s->bw_omega_hz),
		.omega_avg_angle = ang_of((double)s->omega_avg_angle),
		/* 6.4 ms as motor_fixed.c, at most FOC_OMEGA_AVG_MAX cycles. */
		.omega_avg_n_max =
			MIN((unsigned int)lround(6.4e-3 / (double)s->ts), FOC_OMEGA_AVG_MAX),
		.w_max = q_of((double)s->w_max / DRIVE_W_BASE),
		.e_min = q_of((double)s->e_min / DRIVE_V_BASE),
		.i_trip = i_of(s->i_trip),
		.vbus_min = q_of((double)s->vbus_min / DRIVE_V_BASE),
		.vbus_max = q_of((double)s->vbus_max / DRIVE_V_BASE),
		.hfi_vh = q_of((double)s->hfi_vh / DRIVE_V_BASE),
		.hfi_ks = q_of((double)s->hfi_ks),
		.hfi_w_lo = q_of((double)s->hfi_w_lo / DRIVE_W_BASE),
		.hfi_w_hi = q_of((double)s->hfi_w_hi / DRIVE_W_BASE),
		.hfi_w_off = q_of((double)s->hfi_w_off / DRIVE_W_BASE),
		.hfi_fade_cycles = steps_of(s->hfi_t_fade, s->ts),
		.hfi_psi = q_of((double)s->hfi_psi / PSI_BASE),
		/* rad/A to rad per unit of i_q. */
		.hfi_k_cross = q_of((double)s->hfi_k_cross * DRIVE_I_BASE),
		.hfi_offset = ang_of((double)s->hfi_offset),
	};
	for (unsigned int k = 0; k < FOC_HFI_MAP_MAX; k++) {
		c->hfi_map[k] = (struct foc_harm){.n = s->hfi_map[k].n,
						  .a = q_of((double)s->hfi_map[k].a),
						  .b = q_of((double)s->hfi_map[k].b)};
	}
}

static void seq_cfg_of(struct foc_seq_cfg *c, const drive_sc_t *s)
{
	const double ts = (double)s->ts;
	const double pp = (double)s->pole_pairs;
	/* Mechanical rad/s (per step) to electrical per unit. */
	const double w = pp / DRIVE_W_BASE;
	const double kt = 1.5 * pp * (double)s->psi;

	*c = (struct foc_seq_cfg){
		.ts = gain_of(ts * DRIVE_W_BASE),
		.ts_us = (uint32_t)lround(ts * 1e6),
		.pole_pairs = s->pole_pairs,
		/* pp K_t I_base ts / (J speed_base). */
		.k_acc = (s->j > 0.0f) ? gain_of(pp * kt * DRIVE_I_BASE * ts /
						 ((double)s->j * DRIVE_W_BASE))
				       : FOC_Q_GAIN_ZERO,
		.bw_speed = bw_of(s->bw_speed_hz),
		.i_max = i_of(s->i_max),
		.i_start = i_of(s->i_start),
		.t_align = steps_of(s->t_align, s->ts),
		.accel_start = q_of((double)s->accel_start * ts * w),
		.w_handover = q_of((double)s->w_handover * w),
		.accel = q_of((double)s->accel * ts * w),
		.w_max = q_of((double)s->w_max * w),
		.hfi = s->hfi,
		.t_lock = steps_of(s->t_lock, s->ts),
		.i_pol = i_of(s->i_pol),
		.t_pol_ramp = steps_of(s->t_pol_ramp, s->ts),
		.t_pol_meas = steps_of(s->t_pol_meas, s->ts),
		.bw_pos = bw_of(s->bw_pos_hz),
		.lag = (foc_pos)llround((double)s->lag * pp / TWO_PI * TURN),
		.bw_wfb = bw_of(s->bw_wfb_hz),
		.bw_obs = bw_of(s->bw_obs_hz),
		.bw_obs_loop = bw_of(s->bw_obs_loop_hz),
	};
	harm_i_of(c->detent, s->detent, FOC_HARM_MAX);
	harm_i_of(c->detent_m, s->detent_m, FOC_SEQ_MECH_MAX);
}

static drive_cmd_t cmd_si(const struct drive *d, const struct foc_cmd *c)
{
	return (drive_cmd_t){
		.state = c->state,
		.i_ref = {.d = i_si(c->i_ref.d), .q = i_si(c->i_ref.q)},
		.w_forced = (float)(d_of(c->w_forced) * DRIVE_W_BASE),
		.pll_hold = c->pll_hold,
		.hf_meas = c->hf_meas,
		.flip = c->flip,
	};
}

static struct foc_cmd cmd_of(const drive_cmd_t *c)
{
	return (struct foc_cmd){
		.state = c->state,
		.i_ref = {.d = i_of(c->i_ref.d), .q = i_of(c->i_ref.q)},
		.w_forced = q_of((double)c->w_forced / DRIVE_W_BASE),
		.pll_hold = c->pll_hold,
		.hf_meas = c->hf_meas,
		.flip = c->flip,
	};
}

static float ang_si(int32_t a)
{
	return (float)((double)a * (TWO_PI / TURN));
}

/* Refresh the SI views. */
static void views(struct drive *d)
{
	const struct foc_seq *s = &d->fs;
	const struct foc_status *st = &d->fst;

	d->c = (struct drive_c_view){
		.hfi_level = (float)d_of(d->fc.hfi_level),
		.hfi_w = (float)d_of(d->fc.hfi_w),
	};
	d->s = (struct drive_s_view){
		.state = s->state,
		.faults = s->faults,
		.pol_ratio = (float)d_of(s->pol_ratio),
		.pol_flipped = s->pol_flipped,
		.origin_set = s->origin_set,
		.w_ref = wm_si(d, s->w_ref),
		.w_obs = wm_si(d, s->w_obs),
		.w_meas = wm_si(d, s->w_meas),
		.pos = (float)pos_si(d, s->pos),
		.pos_ref = (float)pos_si(d, s->pos_ref),
		.i_det = i_si(s->i_det),
		.mech_off = drive_wrap_pi((float)pos_si(d, s->mech_off)),
		.speed = {.integ = i_si(s->speed.integ)},
		.cmd = cmd_si(d, &s->cmd),
	};
	d->st = (struct drive_st_view){
		.state = st->state,
		.faults = st->faults,
		.theta = ang_si((int32_t)st->theta),
		.omega = (float)(d_of(st->omega) * DRIVE_W_BASE),
		.omega_f = (float)(d_of(st->omega_f) * DRIVE_W_BASE),
		.delta = ang_si(st->delta),
		.i = {.d = i_si(st->i.d), .q = i_si(st->i.q)},
	};
}

float drive_torque_constant(float psi, unsigned int pole_pairs)
{
	return 1.5f * (float)pole_pairs * psi;
}

float drive_wrap_pi(float x)
{
	double r = (double)x - TWO_PI * round((double)x / TWO_PI);

	return (float)r;
}

void drive_init(struct drive *d, const struct plant_params *prm, const drive_cc_t *cc,
		const drive_sc_t *sc)
{
	struct foc_cycle_cfg c;
	struct foc_seq_cfg s;
	struct plant_params pp = *prm;
	drive_cc_t cs = *cc;

	if (DRIVE_SPLIT > 1) {
		pp.ts = prm->ts / (float)DRIVE_SPLIT;
		cs.div = DRIVE_SPLIT;
		cs.t_adv = (1.5f * (float)DRIVE_SPLIT + (float)cs.delay) * pp.ts;
	}
	*d = (struct drive){.rng = 0x12345678U};
	zassert_equal(plant_init(&d->p, &pp), 0);
	cycle_cfg_of(&c, &cs);
	seq_cfg_of(&s, sc);
	foc_cycle_init(&d->fc, &c);
	foc_fast_init(&d->ff, &d->fc);
	foc_speed_init(&d->fsp, &c);
	foc_seq_init(&d->fs, &s);
	d->div = (unsigned int)(sc->ts / pp.ts + 0.5f);
	d->fcmd = d->fs.cmd;
	d->fst.state = FOC_STATE_STOP;
	views(d);
	d->cmd = d->s.cmd;
}

/* A sample as ADC counts (rounded, saturated; NaN gives the lowest count, as the sim stage). */
static int32_t counts(float x, double lsb, int32_t lo, int32_t hi)
{
	double n = round((double)x / lsb);

	if (!(n >= (double)lo)) {
		return lo;
	}
	return (n <= (double)hi) ? (int32_t)n : hi;
}

/*
 * Counts to per unit: the current base is 2048 counts (a multiply by 2^17).
 * Full scale is +-16 bases: saturated to the Q3.28 range (as motor_fixed.c).
 */
static foc_q i_counts(float x)
{
	return foc_q_sat((int64_t)counts(x, DRIVE_I_LSB, INT16_MIN, INT16_MAX) * (1 << 17));
}

void drive_cycle(struct drive *d)
{
	if (d->k % d->div == 0U) {
		/* As the motor thread: the speed average, then the sequencer. */
		d->fst.omega_f = foc_speed_step(&d->fsp, &d->fc);
	}
	if (d->manual) {
		d->fcmd = cmd_of(&d->cmd);
		d->fcmd.omega_f = d->fst.omega_f;
	} else if (d->k % d->div == 0U) {
		d->fcmd = *foc_seq_step(&d->fs, &d->fst);
		d->cmd = cmd_si(d, &d->fcmd);
	}

	struct plant_sample smp = plant_sample(&d->p);
	float ia = smp.ia + d->i_add.a;
	float ib = smp.ib + d->i_add.b;
	float ic = smp.ic + d->i_add.c;

	if (d->i_noise > 0.0f) {
		ia += d->i_noise * drive_gauss(&d->rng);
		ib += d->i_noise * drive_gauss(&d->rng);
		ic += d->i_noise * drive_gauss(&d->rng);
	}

	/* The angle the status refers to: with the split cycle the window's last sample. */
	double theta = d->p.theta_e;

	if (DRIVE_SPLIT == 1) {
		d->theta_smp = theta;
	}

	static const foc_q v_lsb = (foc_q)(DRIVE_V_LSB / DRIVE_V_BASE * Q_ONE + 0.5);
	struct foc_abc i = {.a = i_counts(ia), .b = i_counts(ib), .c = i_counts(ic)};
	foc_q vbus = foc_q_sat((int64_t)counts(smp.vbus, DRIVE_V_LSB, 0, UINT16_MAX) * v_lsb);
	struct foc_duty_q16 q;

	if (DRIVE_SPLIT > 1) {
		struct foc_fast_out o = foc_cycle_fast(&d->ff, &d->fpair, i, vbus);

		if (o.done != 0U) {
			foc_cycle_slow(&d->fc, &d->fcmd, &d->ff.win, &d->fst, &d->fpair);
			d->theta_smp = theta;
		}
		d->pwm = o.on != 0U;
		q = o.duty;
	} else {
		q = foc_cycle_step(&d->fc, &d->fcmd, i, vbus, &d->fst);
		d->pwm = d->fst.state != FOC_STATE_STOP && d->fst.state != FOC_STATE_FAULT;
	}
	if (d->pwm) {
		plant_step(&d->p, (struct plant_abc){.a = (float)q.a * (1.0f / 65536.0f),
						     .b = (float)q.b * (1.0f / 65536.0f),
						     .c = (float)q.c * (1.0f / 65536.0f)});
	} else {
		plant_coast(&d->p);
	}
	d->k++;
	views(d);
}

double drive_angle_err(const struct drive *d)
{
	double e = (double)(int32_t)d->fst.theta * (TWO_PI / TURN) - d->theta_smp;

	return e - TWO_PI * round(e / TWO_PI);
}

void drive_trip(struct drive *d, unsigned int bits)
{
	if (DRIVE_SPLIT > 1) {
		foc_fast_trip(&d->ff, bits);
	} else {
		foc_cycle_trip(&d->fc, bits);
	}
}

void drive_start(struct drive *d, float w)
{
	foc_seq_start(&d->fs, wm_of(d, w));
	views(d);
}

void drive_set_speed(struct drive *d, float w)
{
	foc_seq_set_speed(&d->fs, wm_of(d, w));
	views(d);
}

void drive_stop(struct drive *d)
{
	foc_seq_stop(&d->fs);
	views(d);
}

bool drive_set_position(struct drive *d, float pos, float w)
{
	bool r = foc_seq_set_position(&d->fs, pos_of(d, (double)pos), wm_of(d, w));

	views(d);
	return r;
}

bool drive_set_current(struct drive *d, float iq)
{
	bool r = foc_seq_set_current(&d->fs, i_of(iq));

	views(d);
	return r;
}

void drive_set_detent(struct drive *d, const drive_harm_t *h)
{
	struct foc_harm x[FOC_HARM_MAX];

	harm_i_of(x, h, FOC_HARM_MAX);
	foc_seq_set_detent(&d->fs, x);
}

void drive_set_detent_mech(struct drive *d, const drive_harm_t *h)
{
	struct foc_harm x[FOC_SEQ_MECH_MAX];

	harm_i_of(x, h, FOC_SEQ_MECH_MAX);
	foc_seq_set_detent_mech(&d->fs, x);
}

void drive_fit_start(struct drive *d, const unsigned int *n)
{
	foc_seq_fit_start(&d->fs, n);
}

void drive_fit_stop(struct drive *d, drive_harm_t *h, unsigned int *count)
{
	struct foc_harm x[FOC_HARM_MAX];

	foc_seq_fit_stop(&d->fs, x, count);
	harm_i_si(h, x, FOC_HARM_MAX);
}

void drive_fit_start_mech(struct drive *d, const unsigned int *n)
{
	foc_seq_fit_start_mech(&d->fs, n);
}

void drive_fit_stop_mech(struct drive *d, drive_harm_t *h, unsigned int *count)
{
	struct foc_harm x[FOC_SEQ_MECH_MAX];

	foc_seq_fit_stop_mech(&d->fs, x, count);
	harm_i_si(h, x, FOC_SEQ_MECH_MAX);
}

void drive_mech_align_start(struct drive *d, const drive_harm_t *h)
{
	struct foc_harm x[FOC_SEQ_MECH_MAX];

	harm_i_of(x, h, FOC_SEQ_MECH_MAX);
	foc_seq_mech_align_start(&d->fs, x);
}

int drive_mech_align_stop(struct drive *d, float *corr)
{
	foc_q c = 0;
	int k = foc_seq_mech_align_stop(&d->fs, &c);

	if (corr != NULL) {
		*corr = (float)d_of(c);
	}
	views(d);
	return k;
}

void drive_set_observer(struct drive *d, float hz)
{
	foc_seq_set_observer(&d->fs, bw_of(hz));
}

void drive_set_observer_feedback(struct drive *d, float hz)
{
	foc_seq_set_observer_feedback(&d->fs, bw_of(hz));
}

void drive_set_gains(struct drive *d, float bw_speed_hz, float bw_pos_hz)
{
	foc_seq_set_gains(&d->fs, bw_of(bw_speed_hz), bw_of(bw_pos_hz));
}

void drive_mech_shift(struct drive *d, unsigned int k)
{
	d->fs.mech_off -= (foc_pos)k << 32;
	views(d);
}

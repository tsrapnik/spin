/*
 * SPDX-License-Identifier: MIT
 */

#include <math.h>
#include <zephyr/ztest.h>
#include <pmsm/motors/fit1036.h>

#include "drive.h"

const struct plant_params sim_motor = {
	.rs = FIT1036_RS,
	.ls = FIT1036_LS,
	.psi = FIT1036_PSI,
	.pole_pairs = FIT1036_PP,
	.j = FIT1036_J,
	.b = 1e-6f,
	.vbus = 24.0f,
	.ts = 50e-6f,
	.duty_delay = 1U,
	.substeps = 8U,
};

const drive_cc_t drive_cycle_cfg = {
	.ts = 50e-6f,
	.rs = FIT1036_RS,
	.ls = FIT1036_LS,
	.max_duty = 0.95f,
	.t_adv = DRIVE_ADV * 50e-6f,
	.delay = 1U,
	.bw_current_hz = 500.0f,
	.bw_obs_hz = 2000.0f,
	.bw_pll_hz = 150.0f,
	.bw_omega_hz = 0.0f,
	.omega_avg_angle = DRIVE_PI_F / 3.0f,
	.w_max = 3000.0f,
	.e_min = 0.1f,
	.i_trip = 3.0f,
	.vbus_min = 10.0f,
	.vbus_max = 30.0f,
};

const drive_sc_t drive_seq_cfg = {
	.ts = 1e-3f,
	.pole_pairs = FIT1036_PP,
	.j = FIT1036_J,
	.psi = FIT1036_PSI,
	.bw_speed_hz = 50.0f,
	.i_max = 1.4f,
	.i_start = 1.0f,
	.t_align = 0.1f,
	.accel_start = 300.0f,
	.w_handover = 30.0f,
	.accel = 500.0f,
	.w_max = 100.0f,
};

/* Approximately standard normal: sum of 12 uniforms minus 6 (xorshift32). */
float drive_gauss(uint32_t *s)
{
	float sum = 0.0f;

	for (int k = 0; k < 12; k++) {
		*s ^= *s << 13;
		*s ^= *s >> 17;
		*s ^= *s << 5;
		sum += (float)(*s >> 8) * (1.0f / 16777216.0f);
	}
	return sum - 6.0f;
}

void drive_run(struct drive *d, float t)
{
	unsigned int n = (unsigned int)(t / (float)d->p.ts + 0.5f);

	for (unsigned int i = 0; i < n; i++) {
		drive_cycle(d);
	}
}

double drive_until(struct drive *d, enum foc_state st, float t_max)
{
	double t0 = d->p.t;

	while (d->p.t - t0 < (double)t_max) {
		drive_cycle(d);
		if (d->s.state == st) {
			return d->p.t - t0;
		}
	}
	return -1.0;
}

#if !DRIVE_FIXED

void drive_init(struct drive *d, const struct plant_params *prm, const struct foc_cycle_cfg *cc,
		const struct foc_seq_cfg *sc)
{
	*d = (struct drive){.rng = 0x12345678U};
	zassert_equal(plant_init(&d->p, prm), 0);
	foc_cycle_init(&d->c, cc);
	foc_speed_init(&d->sp, cc);
	foc_seq_init(&d->s, sc);
	d->div = (unsigned int)(sc->ts / cc->ts + 0.5f);
	d->cmd = d->s.cmd;
	d->st.state = FOC_STATE_STOP;
}

/* The duty as the power stage applies it: rounded to Q16 (as motor.c sends it). */
static struct foc_abc q16(struct foc_abc d)
{
	struct foc_duty_q16 q = foc_duty_q16(d);

	return (struct foc_abc){.a = foc_duty_from_q16(q.a),
				.b = foc_duty_from_q16(q.b),
				.c = foc_duty_from_q16(q.c)};
}

void drive_cycle(struct drive *d)
{
	if (d->k % d->div == 0U) {
		/* As the motor thread: speed average, then sequencer (or manual command). */
		d->st.omega_f = foc_speed_step(&d->sp, &d->c);
		if (d->manual) {
			d->cmd.omega_f = d->st.omega_f;
		} else {
			d->cmd = *foc_seq_step(&d->s, &d->st);
		}
	}

	struct plant_sample smp = plant_sample(&d->p);
	struct foc_abc i = {
		.a = smp.ia + d->i_add.a, .b = smp.ib + d->i_add.b, .c = smp.ic + d->i_add.c};

	if (d->i_noise > 0.0f) {
		i.a += d->i_noise * drive_gauss(&d->rng);
		i.b += d->i_noise * drive_gauss(&d->rng);
		i.c += d->i_noise * drive_gauss(&d->rng);
	}

	d->theta_smp = d->p.theta_e;

	struct foc_abc duty = foc_cycle_step(&d->c, &d->cmd, i, smp.vbus, &d->st);

	d->pwm = d->st.state != FOC_STATE_STOP && d->st.state != FOC_STATE_FAULT;
	if (d->pwm) {
		plant_step(&d->p, PLANT_ABC(q16(duty)));
	} else {
		plant_coast(&d->p);
	}
	d->k++;
}

double drive_angle_err(const struct drive *d)
{
	double e = (double)d->st.theta - d->theta_smp;

	return e - 2.0 * PLANT_PI * round(e / (2.0 * PLANT_PI));
}

#endif /* !DRIVE_FIXED */

/*
 * SPDX-License-Identifier: MIT
 *
 * HF response measurements (Z1.2): square-wave injection along a commanded
 * axis (drive.c), demodulated sample differences, fits for the incremental
 * inductances.
 *
 * Model: injection +-V_h at the angle phi from the rotor d axis gives, per
 * PWM period T_s, a current step along the injection axis
 *   par  = V_h T_s (S + D cos 2(phi - delta))
 * and across it
 *   perp = -V_h T_s D sin 2(phi - delta),
 * S = (1/L_d + 1/L_q) / 2, D = (1/L_d - 1/L_q) / 2, delta the angle of the
 * low-inductance axis from the encoder's d axis. Saliency ratio
 * k_s = (L_q - L_d) / (L_q + L_d) = D / S. A term in cos(phi) on top is
 * the polarity signal (saturation along +d).
 *
 * "hfi sweep" keeps the rotor still and steps the injection axis through
 * one electrical turn, holding each axis for many periods: a measurement
 * of the motor, not a position estimator.
 */

#include <math.h>
#include <stdarg.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <pmsm/foc.h>
#include <pmsm/motors/fit1036.h>

#include "bench.h"

#define SWEEP_MAX     72U
#define SETTLE_MS     5
#define POL_SETTLE_MS 50
#define POL_MS        200U
#define RAD_TO_DEG    (180.0f / FOC_PI_F)

struct hfi_point {
	float th_h;      /* Injection axis, rad el. */
	float th_r;      /* Rotor angle, rad el. */
	float par, perp; /* Mean HF step along and across the axis, A. */
	float var_perp;  /* Variance of perp per period, A^2. */
	float var_par;   /* Variance of par per period, A^2. */
	float id, iq;    /* Mean fundamental current, A. */
};

static struct hfi_point pts[SWEEP_MAX];

/* Project the sums onto the injection axis. */
static void project(const struct drive_hf *hf, float th_h, struct hfi_point *p)
{
	struct foc_sincos sc = foc_sincos(foc_wrap_pi(th_h));
	float n = (float)MAX(hf->n, 1U);
	float ma = hf->sa / n;
	float mb = hf->sb / n;
	float caa = hf->saa / n - ma * ma;
	float cbb = hf->sbb / n - mb * mb;
	float cab = hf->sab / n - ma * mb;
	float c = sc.cos;
	float s = sc.sin;

	p->par = ma * c + mb * s;
	p->perp = -ma * s + mb * c;
	p->var_par = c * c * caa + 2.0f * c * s * cab + s * s * cbb;
	p->var_perp = s * s * caa - 2.0f * c * s * cab + c * c * cbb;
	p->id = hf->id / n;
	p->iq = hf->iq / n;
}

/* Fourier coefficient 2/K sum x e^{-i n phi}: re = cos part, im = sin part. */
struct cplx {
	float re, im;
};

static struct cplx coef(const float *x, const float *phi, unsigned int k, unsigned int n)
{
	struct cplx z = {0};

	for (unsigned int j = 0; j < k; j++) {
		struct foc_sincos sc = foc_sincos(foc_wrap_pi((float)n * phi[j]));

		z.re += x[j] * sc.cos;
		z.im += x[j] * sc.sin;
	}
	z.re *= 2.0f / (float)k;
	z.im *= 2.0f / (float)k;
	return z;
}

static float cabs_(struct cplx z)
{
	return sqrtf(z.re * z.re + z.im * z.im);
}

static void out(const struct shell *sh, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	if (sh != NULL) {
		shell_vfprintf(sh, SHELL_NORMAL, fmt, ap);
	} else {
		vprintk(fmt, ap);
	}
	va_end(ap);
}

int hfi_sweep(const struct hfi_sweep_cfg *cfg, const struct shell *sh, struct hfi_fit *fit)
{
	static float x[SWEEP_MAX];
	static float phi[SWEEP_MAX];
	unsigned int steps = CLAMP(cfg->steps, 8U, SWEEP_MAX);
	float ts = drive_ts();
	unsigned int periods = MAX((unsigned int)((float)cfg->ms * 1e-3f / ts), 1U);
	float vts = cfg->vh * ts;
	float th0;
	int ret = bench_rotor_theta(&th0);

	if (ret != 0) {
		return ret;
	}
	if (!cfg->quiet) {
		out(sh, "hfi,th_h_deg,th_r_deg,par_mA,perp_mA,sd_par_mA,sd_perp_mA,id_mA,iq_mA\n");
	}
	for (unsigned int k = 0; k < steps && ret == 0; k++) {
		struct drive_cmd c = {
			.theta = th0,
			.id = cfg->id,
			.iq = cfg->iq,
			.theta_h = th0 + FOC_2PI_F * (float)k / (float)steps,
			.vh = cfg->vh,
		};
		struct drive_hf hf;
		struct hfi_point *p = &pts[k];

		ret = drive_set(&c);
		if (ret == 0) {
			k_msleep(k == 0U ? 100 : SETTLE_MS);
			ret = drive_hf_measure(periods, &hf);
		}
		if (ret == 0) {
			ret = bench_rotor_theta(&p->th_r);
		}
		if (ret != 0) {
			break;
		}
		project(&hf, c.theta_h, p);
		p->th_h = c.theta_h;
		if (cfg->quiet) {
			continue;
		}
		out(sh, "hfi,%.1f,%.2f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f\n",
		    (double)(foc_wrap_pi(p->th_h) * RAD_TO_DEG), (double)(p->th_r * RAD_TO_DEG),
		    (double)(p->par * 1e3f), (double)(p->perp * 1e3f),
		    (double)(sqrtf(fmaxf(p->var_par, 0.0f)) * 1e3f),
		    (double)(sqrtf(fmaxf(p->var_perp, 0.0f)) * 1e3f), (double)(p->id * 1e3f),
		    (double)(p->iq * 1e3f));
	}
	if (cfg->off_after || ret != 0) {
		drive_off();
	}
	if (ret != 0) {
		return ret;
	}

	/* Fit over phi = injection axis - rotor angle (as measured at each point). */
	float var_perp = 0.0f;
	float th_r_dev = 0.0f;

	for (unsigned int k = 0; k < steps; k++) {
		x[k] = pts[k].par;
		phi[k] = foc_wrap_pi(pts[k].th_h - pts[k].th_r);
		var_perp += pts[k].var_perp;
		th_r_dev = fmaxf(th_r_dev, fabsf(foc_wrap_pi(pts[k].th_r - th0)));
	}
	var_perp /= (float)steps;

	struct cplx p1 = coef(x, phi, steps, 1U);
	struct cplx p2 = coef(x, phi, steps, 2U);
	struct cplx p6 = coef(x, phi, steps, 6U);
	float p0 = 0.0f;

	for (unsigned int k = 0; k < steps; k++) {
		p0 += x[k];
	}
	p0 /= (float)steps;

	float s_inv = p0 / vts;
	float d_inv = cabs_(p2) / vts;

	fit->ld = 1.0f / (s_inv + d_inv);
	fit->lq = 1.0f / (s_inv - d_inv);
	fit->ks = d_inv / s_inv;
	fit->delta = 0.5f * atan2f(p2.im, p2.re);
	fit->step = p0;
	fit->pol = p1.re;
	fit->pol_q = p1.im;
	fit->h6 = cabs_(p6);
	fit->sd_perp = sqrtf(fmaxf(var_perp, 0.0f));
	/* perp = -2 V_h T_s D theta~ for small errors; 1 ms of periods averaged. */
	fit->ang_sd_1ms = fit->sd_perp / (2.0f * vts * d_inv) / sqrtf(1e-3f / ts);
	fit->th_r = th0;
	fit->th_r_dev = th_r_dev;

	if (cfg->quiet) {
		return 0;
	}
	out(sh, "fit: V_h %.2f V, i_d %.0f mA, i_q %.0f mA, rotor %.1f deg el (moved %.2f)\n",
	    (double)cfg->vh, (double)(cfg->id * 1e3f), (double)(cfg->iq * 1e3f),
	    (double)(th0 * RAD_TO_DEG), (double)(th_r_dev * RAD_TO_DEG));
	out(sh, "  mean step %.2f mA (V_h T_s / L_s %.2f mA)\n", (double)(p0 * 1e3f),
	    (double)(vts / (FIT1036_LS) * 1e3f));
	out(sh,
	    "  L_d %.1f uH, L_q %.1f uH, k_s %.2f %%, low-L axis at %.1f deg el from encoder d\n",
	    (double)(fit->ld * 1e6f), (double)(fit->lq * 1e6f), (double)(fit->ks * 100.0f),
	    (double)(fit->delta * RAD_TO_DEG));
	out(sh, "  polarity term %.3f mA along d, %.3f mA along q; 6th %.3f mA\n",
	    (double)(fit->pol * 1e3f), (double)(fit->pol_q * 1e3f), (double)(fit->h6 * 1e3f));
	out(sh, "  sd perp %.2f mA per period -> angle sd %.2f deg el from 1 ms\n",
	    (double)(fit->sd_perp * 1e3f), (double)(fit->ang_sd_1ms * RAD_TO_DEG));
	return 0;
}

/* hfi sweep <Vh mV> [id mA] [iq mA] [ms per axis] [steps] */
static int cmd_sweep(const struct shell *sh, size_t argc, char **argv)
{
	struct hfi_sweep_cfg cfg = {
		.vh = strtof(argv[1], NULL) * 1e-3f,
		.id = argc > 2 ? strtof(argv[2], NULL) * 1e-3f : 0.0f,
		.iq = argc > 3 ? strtof(argv[3], NULL) * 1e-3f : 0.0f,
		.ms = argc > 4 ? (unsigned int)strtoul(argv[4], NULL, 0) : 100U,
		.steps = argc > 5 ? (unsigned int)strtoul(argv[5], NULL, 0) : 36U,
		.off_after = true,
	};
	struct hfi_fit fit;
	int ret;

	if (!(cfg.vh > 0.0f)) {
		shell_error(sh, "V_h must be > 0");
		return -EINVAL;
	}
	ret = hfi_sweep(&cfg, sh, &fit);
	if (ret != 0) {
		shell_error(sh, "sweep failed (%d), see drive status", ret);
	}
	return ret;
}

/* One HF measurement with the injection along the rotor d axis. */
static int pol_point(float th, float vh, float id, float *par)
{
	struct drive_cmd c = {.theta = th, .id = id, .theta_h = th, .vh = vh};
	struct drive_hf hf;
	struct hfi_point p;
	int ret = drive_set(&c);

	if (ret == 0) {
		k_msleep(POL_SETTLE_MS);
		ret = drive_hf_measure((unsigned int)((float)POL_MS * 1e-3f / drive_ts()), &hf);
	}
	if (ret == 0) {
		project(&hf, th, &p);
		*par = p.par;
	}
	return ret;
}

/* hfi pol <Vh mV> <Ip mA> [Ip mA ...] */
static int cmd_pol(const struct shell *sh, size_t argc, char **argv)
{
	float vh = strtof(argv[1], NULL) * 1e-3f;
	float vts = vh * drive_ts();
	float th;
	float p0;
	int ret = bench_rotor_theta(&th);

	if (ret == 0) {
		ret = pol_point(th, vh, 0.0f, &p0);
	}
	if (ret == 0) {
		shell_print(sh, "rotor %.1f deg el, injection on d, V_h %.2f V",
			    (double)(th * RAD_TO_DEG), (double)vh);
		shell_print(sh, "I_p 0: step %.2f mA, L_d,incr %.1f uH", (double)(p0 * 1e3f),
			    (double)(vts / p0 * 1e6f));
	}
	for (size_t a = 2; a < argc && ret == 0; a++) {
		float ip = strtof(argv[a], NULL) * 1e-3f;
		float pp;
		float pn;

		ret = pol_point(th, vh, ip, &pp);
		if (ret == 0) {
			ret = pol_point(th, vh, -ip, &pn);
		}
		if (ret == 0) {
			shell_print(sh,
				    "I_p %.0f mA: step +%.2f / -%.2f mA, L_d,incr %.1f / %.1f uH, "
				    "ratio %.4f, contrast %.2f %%",
				    (double)(ip * 1e3f), (double)(pp * 1e3f), (double)(pn * 1e3f),
				    (double)(vts / pp * 1e6f), (double)(vts / pn * 1e6f),
				    (double)(pp / pn), (double)((pp - pn) / (pp + pn) * 100.0f));
		}
	}
	drive_off();
	if (ret != 0) {
		shell_error(sh, "pol failed (%d), see drive status", ret);
	}
	return ret;
}

/*
 * hfi turn [n [Vh mV]]: n rotor positions over one mechanical turn. At each
 * one the rotor is moved there by a ramped 1 A hold, released into the
 * nearest detent, and swept with i = 0.
 */
static int cmd_turn(const struct shell *sh, size_t argc, char **argv)
{
	unsigned int n = argc > 1 ? (unsigned int)strtoul(argv[1], NULL, 0) : 12U;
	struct hfi_sweep_cfg cfg = {
		.vh = argc > 2 ? strtof(argv[2], NULL) * 1e-3f : 2.0f,
		.ms = 50U,
		.steps = 36U,
		.off_after = true,
		.quiet = true,
	};
	float step;
	float theta;
	float ks_min = 1.0f;
	float ks_max = -1.0f;
	float dl_min = FOC_PI_F;
	float dl_max = -FOC_PI_F;
	int ret = bench_rotor_theta(&theta);

	n = CLAMP(n, 1U, 72U);
	step = (float)FIT1036_PP * FOC_2PI_F / (float)n;
	shell_print(sh,
		    "turn,k,mech_deg,rotor_deg_el,L_d_uH,L_q_uH,k_s_pct,axis_deg_el,sd_1ms_deg_el");
	for (unsigned int k = 0; k < n && ret == 0; k++) {
		struct hfi_fit fit;

		if (k > 0U) {
			ret = drive_hold(theta, 1.0f);
			if (ret == 0) {
				k_msleep(100);
				ret = drive_ramp(&theta, theta + step, 1.0f);
			}
			if (ret == 0) {
				k_msleep(200);
				drive_off();
				k_msleep(200);
			}
		}
		if (ret == 0) {
			ret = hfi_sweep(&cfg, sh, &fit);
		}
		if (ret != 0) {
			break;
		}
		ks_min = fminf(ks_min, fit.ks);
		ks_max = fmaxf(ks_max, fit.ks);
		dl_min = fminf(dl_min, fit.delta);
		dl_max = fmaxf(dl_max, fit.delta);
		shell_print(sh, "turn,%u,%.0f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f", k,
			    (double)(360.0f * (float)k / (float)n), (double)(fit.th_r * RAD_TO_DEG),
			    (double)(fit.ld * 1e6f), (double)(fit.lq * 1e6f),
			    (double)(fit.ks * 100.0f), (double)(fit.delta * RAD_TO_DEG),
			    (double)(fit.ang_sd_1ms * RAD_TO_DEG));
	}
	drive_off();
	if (ret != 0) {
		shell_error(sh, "turn failed (%d), see drive status", ret);
		return ret;
	}
	shell_print(sh, "k_s %.2f..%.2f %%, low-L axis %.1f..%.1f deg el from encoder d",
		    (double)(ks_min * 100.0f), (double)(ks_max * 100.0f),
		    (double)(dl_min * RAD_TO_DEG), (double)(dl_max * RAD_TO_DEG));
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	hfi_cmds,
	SHELL_CMD_ARG(turn, NULL, "Sweeps at n rotor positions over one turn: [n [Vh mV]]",
		      cmd_turn, 1, 2),
	SHELL_CMD_ARG(sweep, NULL,
		      "Injection axis through one electrical turn: <Vh mV> [id mA] [iq mA] [ms] "
		      "[steps]",
		      cmd_sweep, 2, 4),
	SHELL_CMD_ARG(pol, NULL, "Polarity contrast on d: <Vh mV> <Ip mA> [Ip mA ...]", cmd_pol, 3,
		      8),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(hfi, &hfi_cmds, "HF injection measurements", NULL);

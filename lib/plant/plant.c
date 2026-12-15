/*
 * SPDX-License-Identifier: MIT
 */

#include <math.h>
#include <stdbool.h>

#include <pmsm/plant.h>

#define SQRT3_D   1.73205080756887729353
#define ZERO_DUTY ((struct plant_abc){.a = 0.5f, .b = 0.5f, .c = 0.5f})

/*
 * Time derivative of the state vector x = (md, mq, wm, theta_e), md and mq
 * the current-dependent flux linkages (lambda minus the PM part).
 */
struct plant_dx {
	double md, mq, wm, theta_e;
};

/* Newton iterations of plant_current(): converges in 2..4 for any sane state. */
#define CURRENT_ITER_MAX 20
#define CURRENT_TOL      1e-13

int plant_init(struct plant *p, const struct plant_params *prm)
{
	if (!(prm->rs > 0.0f && prm->ls > 0.0f && prm->j > 0.0f && prm->ts > 0.0f &&
	      prm->psi >= 0.0f && isfinite(prm->psi5) && isfinite(prm->psi7) && prm->b >= 0.0f &&
	      prm->ld >= 0.0f && prm->lq >= 0.0f && isfinite(prm->ld) && isfinite(prm->lq) &&
	      isfinite(prm->dsat) && isfinite(prm->cross) && prm->pole_pairs > 0U &&
	      prm->duty_delay <= PLANT_DUTY_DELAY_MAX)) {
		return -1;
	}
	if (!(prm->r_bridge >= 0.0f && isfinite(prm->r_bridge) && prm->t_dead >= 0.0f &&
	      prm->t_dead <= 0.1f * prm->ts && prm->i_dead >= 0.0f && isfinite(prm->i_dead) &&
	      prm->alpha >= 0.0f && isfinite(prm->alpha) && prm->c_th >= 0.0f &&
	      isfinite(prm->c_th) && prm->r_th >= 0.0f && isfinite(prm->r_th) &&
	      isfinite(prm->t_ref) && isfinite(prm->t_amb))) {
		return -1;
	}
	for (unsigned int i = 0; i < PLANT_DETENT_MAX; i++) {
		if (!(isfinite(prm->detent[i].t) && isfinite(prm->detent[i].phase))) {
			return -1;
		}
	}

	*p = (struct plant){
		.rs = (double)prm->rs,
		.ls = (double)prm->ls,
		.ld = (double)(prm->ld > 0.0f ? prm->ld : prm->ls),
		.lq = (double)(prm->lq > 0.0f ? prm->lq : prm->ls),
		.dsat = (double)prm->dsat,
		.cross = (double)prm->cross,
		.psi = (double)prm->psi,
		.psi5 = (double)prm->psi5,
		.psi7 = (double)prm->psi7,
		.j = (double)prm->j,
		.b = (double)prm->b,
		.ts = (double)prm->ts,
		.pp = (double)prm->pole_pairs,
		.duty_delay = prm->duty_delay,
		.substeps = (prm->substeps > 0U) ? prm->substeps : 1U,
		.vbus = (double)prm->vbus,
		.r_bridge = (double)prm->r_bridge,
		.t_dead = (double)prm->t_dead,
		.i_dead = (double)prm->i_dead,
		.alpha = (double)prm->alpha,
		.t_ref = (double)prm->t_ref,
		.t_amb = (double)prm->t_amb,
		.tw = (double)prm->t_amb,
		.c_th = (double)prm->c_th,
		.r_th = (double)prm->r_th,
		.applied = ZERO_DUTY,
		.fric_w_eps = PLANT_FRIC_W_EPS,
	};
	for (unsigned int i = 0; i < PLANT_DETENT_MAX; i++) {
		p->det[i].n = (double)prm->detent[i].n;
		p->det[i].t = (double)prm->detent[i].t;
		p->det[i].phase = (double)prm->detent[i].phase;
		p->det[i].per_turn = prm->detent[i].per_turn;
	}
	for (unsigned int i = 0; i <= PLANT_DUTY_DELAY_MAX; i++) {
		p->hist[i] = ZERO_DUTY;
	}

	return 0;
}

/*
 * Back-EMF over the electrical speed in the rotor frame (d, q), from the PM
 * flux with 5th and 7th harmonics: e = d(lambda)/dt + we J lambda.
 */
static void emf_per_w(const struct plant *p, double th, double *kd, double *kq)
{
	double s6 = sin(6.0 * th);
	double c6 = cos(6.0 * th);

	*kd = -(5.0 * p->psi5 + 7.0 * p->psi7) * s6;
	*kq = p->psi + (7.0 * p->psi7 - 5.0 * p->psi5) * c6;
}

/* (1 - exp(-c i)) / c, i for c = 0: the d flux per L_d0. */
static double fsat(double c, double i)
{
	return (c == 0.0) ? i : -expm1(-c * i) / c;
}

/* q inductance at id, kept positive for absurd id (fault tests). */
static double lq_at(const struct plant *p, double id)
{
	return fmax(p->lq - p->cross * id, 0.1 * p->lq);
}

void plant_flux(const struct plant *p, double id, double iq, double *md, double *mq)
{
	*md = p->ld * fsat(p->dsat, id) - 0.5 * p->cross * iq * iq;
	*mq = lq_at(p, id) * iq;
}

void plant_current(const struct plant *p, double md, double mq, double *id, double *iq)
{
	double x = *id;

	/* g(id) = md(id, iq(id)) - md = 0 with iq = mq / lq(id). */
	for (int n = 0; n < CURRENT_ITER_MAX; n++) {
		double l = lq_at(p, x);
		double q = mq / l;
		double g = p->ld * fsat(p->dsat, x) - 0.5 * p->cross * q * q - md;
		double dg = p->ld * exp(-p->dsat * x) - p->cross * p->cross * mq * mq / (l * l * l);
		double dx = g / dg;

		x -= dx;
		if (!(fabs(dx) > CURRENT_TOL * (1.0 + fabs(x)))) {
			break;
		}
	}
	*id = x;
	*iq = mq / lq_at(p, x);
}

/*
 * Electromagnetic torque from the co-energy: saliency part md iq - mq id
 * plus the PM part (power e . i over the speed).
 */
static double torque(const struct plant *p, double id, double iq, double th)
{
	double kd, kq, md, mq;

	emf_per_w(p, th, &kd, &kq);
	plant_flux(p, id, iq, &md, &mq);
	return 1.5 * p->pp * (md * iq - mq * id + kd * id + kq * iq);
}

double plant_rw(const struct plant *p)
{
	return p->rs * (1.0 + p->alpha * (p->tw - p->t_ref));
}

double plant_torque(const struct plant *p)
{
	return torque(p, p->id, p->iq, p->theta_e);
}

double plant_detent(const struct plant *p, double theta_e)
{
	double t = 0.0;

	double th_m = p->theta_m + remainder(theta_e - p->theta_e, 2.0 * PLANT_PI) / p->pp;

	for (unsigned int i = 0; i < PLANT_DETENT_MAX; i++) {
		if (p->det[i].n > 0.0 && p->det[i].t != 0.0) {
			double th = (p->det[i].per_turn != 0U) ? th_m : theta_e;

			t += p->det[i].t * sin(p->det[i].n * th + p->det[i].phase);
		}
	}
	return t;
}

struct plant_sample plant_sample(const struct plant *p)
{
	double s = sin(p->theta_e);
	double c = cos(p->theta_e);
	double ia = p->id * c - p->iq * s; /* alpha */
	double ib = p->id * s + p->iq * c; /* beta */
	double h = -0.5 * ia;
	double k = 0.5 * SQRT3_D * ib;

	return (struct plant_sample){
		.ia = (float)ia,
		.ib = (float)(h + k),
		.ic = (float)(h - k),
		.vbus = (float)p->vbus,
	};
}

static double clamp01(float x)
{
	double d = (double)x;

	return (d > 1.0) ? 1.0 : ((d >= 0.0) ? d : 0.0); /* NaN -> 0 */
}

/*
 * Viscous + Coulomb (smoothed over fric_w_eps) + active load torque, minus
 * the detent torque at th: everything but Te that decelerates the rotor.
 */
static double load(const struct plant *p, double wm, double th)
{
	double eps = (p->fric_w_eps > 0.0) ? p->fric_w_eps : PLANT_FRIC_W_EPS;

	return p->b * wm + p->t_fric * tanh(wm / eps) + p->t_load - plant_detent(p, th);
}

/*
 * Derivative at the state (md, mq, wm, th). *id, *iq: the currents of this
 * state, found from the fluxes starting at the values passed in.
 */
static struct plant_dx deriv(const struct plant *p, double rs, double md, double mq, double wm,
			     double th, double valpha, double vbeta, double *id, double *iq)
{
	double s = sin(th);
	double c = cos(th);
	double vd = valpha * c + vbeta * s;
	double vq = vbeta * c - valpha * s;
	double we = p->pp * wm;
	double kd, kq;

	plant_current(p, md, mq, id, iq);
	emf_per_w(p, th, &kd, &kq);
	return (struct plant_dx){
		.md = vd - rs * *id + we * mq - we * kd,
		.mq = vq - rs * *iq - we * md - we * kq,
		.wm = (torque(p, *id, *iq, th) - load(p, wm, th)) / p->j,
		.theta_e = we,
	};
}

/* Integration state of one PWM period. */
struct period {
	double x0, x1; /* Current-dependent flux linkages, the integrated state. */
	double rs;     /* Winding plus bridge resistance, constant over the period. */
	double i2t;    /* Integral of id^2 + iq^2, for the copper loss. */
};

/* One RK4 step of length h; the currents (the public state) follow from the fluxes. */
static void rk4(struct plant *p, struct period *s, double valpha, double vbeta, double h)
{
	double x0 = s->x0, x1 = s->x1, x2 = p->wm, x3 = p->theta_e;
	double id = p->id, iq = p->iq;
	double i2 = id * id + iq * iq;
	struct plant_dx k1 = deriv(p, s->rs, x0, x1, x2, x3, valpha, vbeta, &id, &iq);
	struct plant_dx k2 =
		deriv(p, s->rs, x0 + 0.5 * h * k1.md, x1 + 0.5 * h * k1.mq, x2 + 0.5 * h * k1.wm,
		      x3 + 0.5 * h * k1.theta_e, valpha, vbeta, &id, &iq);
	struct plant_dx k3 =
		deriv(p, s->rs, x0 + 0.5 * h * k2.md, x1 + 0.5 * h * k2.mq, x2 + 0.5 * h * k2.wm,
		      x3 + 0.5 * h * k2.theta_e, valpha, vbeta, &id, &iq);
	struct plant_dx k4 = deriv(p, s->rs, x0 + h * k3.md, x1 + h * k3.mq, x2 + h * k3.wm,
				   x3 + h * k3.theta_e, valpha, vbeta, &id, &iq);

	s->x0 += h / 6.0 * (k1.md + 2.0 * k2.md + 2.0 * k3.md + k4.md);
	s->x1 += h / 6.0 * (k1.mq + 2.0 * k2.mq + 2.0 * k3.mq + k4.mq);
	plant_current(p, s->x0, s->x1, &p->id, &p->iq);
	p->wm = x2 + h / 6.0 * (k1.wm + 2.0 * k2.wm + 2.0 * k3.wm + k4.wm);
	p->theta_e = x3 + h / 6.0 * (k1.theta_e + 2.0 * k2.theta_e + 2.0 * k3.theta_e + k4.theta_e);
	p->theta_m += (p->theta_e - x3) / p->pp;
	s->i2t += 0.5 * h * (i2 + p->id * p->id + p->iq * p->iq);
}

/* Clarke of the phase voltages x vbus; the common mode drops out. */
static void clarke(const struct plant *p, const double x[3], double *valpha, double *vbeta)
{
	*valpha = (2.0 * x[0] - x[1] - x[2]) / 3.0 * p->vbus;
	*vbeta = (x[1] - x[2]) / SQRT3_D * p->vbus;
}

/* Sign of the current of leg x (out of the leg positive), linear within +-i_dead. */
static double leg_sign(const struct plant *p, unsigned int x)
{
	static const double cs[3] = {1.0, -0.5, -0.5};
	static const double sn[3] = {0.0, 0.5 * SQRT3_D, -0.5 * SQRT3_D};
	double s = sin(p->theta_e);
	double c = cos(p->theta_e);
	double i = cs[x] * (p->id * c - p->iq * s) + sn[x] * (p->id * s + p->iq * c);

	if (p->i_dead > 0.0) {
		return fmax(-1.0, fmin(1.0, i / p->i_dead));
	}
	return (i > 0.0) ? 1.0 : ((i < 0.0) ? -1.0 : 0.0);
}

/* What a leg does next: the commanded edges, and the node following them. */
enum leg_next {
	LEG_CMD_RISE,
	LEG_RISE,
	LEG_CMD_FALL,
	LEG_FALL,
	LEG_DONE,
};

/* One PWM period with the legs switching and dead time (see plant.h). */
static void step_switched(struct plant *p, struct period *s, const double d[3])
{
	const double h = p->ts / (double)p->substeps;
	enum leg_next next[3];
	double at[3];   /* Time of the next event of each leg. */
	double node[3]; /* 1: output at vbus. */
	double sum_a = 0.0, sum_b = 0.0;
	double t = 0.0;

	for (unsigned int x = 0; x < 3U; x++) {
		bool edges = d[x] > 0.0 && d[x] < 1.0;

		node[x] = (d[x] >= 1.0) ? 1.0 : 0.0;
		next[x] = edges ? LEG_CMD_RISE : LEG_DONE;
		at[x] = edges ? 0.5 * (1.0 - d[x]) * p->ts : p->ts;
	}

	for (;;) {
		double end = fmin(p->ts, fmin(at[0], fmin(at[1], at[2])));

		if (end > t) {
			unsigned int n = (unsigned int)ceil((end - t) / h - 1e-9);
			double dt = (end - t) / (double)(n > 0U ? n : 1U);
			double va, vb;

			clarke(p, node, &va, &vb);
			for (unsigned int i = 0; i < (n > 0U ? n : 1U); i++) {
				rk4(p, s, va, vb, dt);
			}
			sum_a += va * (end - t);
			sum_b += vb * (end - t);
			t = end;
		}
		if (t >= p->ts) {
			break;
		}

		for (unsigned int x = 0; x < 3U; x++) {
			double fall = 0.5 * (1.0 + d[x]) * p->ts;

			if (at[x] > t) {
				continue;
			}
			switch (next[x]) {
			case LEG_CMD_RISE:
				at[x] = t + 0.5 * (1.0 + leg_sign(p, x)) * p->t_dead;
				next[x] = LEG_RISE;
				if (at[x] >= fall) { /* Pulse shorter than the dead time. */
					at[x] = p->ts;
					next[x] = LEG_DONE;
				}
				break;
			case LEG_RISE:
				node[x] = 1.0;
				at[x] = fall;
				next[x] = LEG_CMD_FALL;
				break;
			case LEG_CMD_FALL:
				at[x] = t + 0.5 * (1.0 - leg_sign(p, x)) * p->t_dead;
				next[x] = LEG_FALL;
				break;
			case LEG_FALL:
				node[x] = 0.0;
				at[x] = p->ts;
				next[x] = LEG_DONE;
				break;
			case LEG_DONE:
			default:
				break;
			}
		}
	}
	p->va = (struct plant_ab){.alpha = (float)(sum_a / p->ts), .beta = (float)(sum_b / p->ts)};
}

/* Winding temperature after one period with the copper loss energy e, J. */
static void heat(struct plant *p, double e)
{
	if (p->c_th > 0.0) {
		double out = (p->r_th > 0.0) ? (p->tw - p->t_amb) / p->r_th : 0.0;

		p->tw += (e - out * p->ts) / p->c_th;
	}
}

void plant_step(struct plant *p, struct plant_abc duty)
{
	unsigned int n = p->duty_delay;

	p->hist[n] = duty;
	p->applied = p->hist[0];
	for (unsigned int i = 0; i < n; i++) {
		p->hist[i] = p->hist[i + 1U];
	}

	const double d[3] = {clamp01(p->applied.a), clamp01(p->applied.b), clamp01(p->applied.c)};
	double rw = plant_rw(p);
	struct period s = {.rs = rw + p->r_bridge};

	plant_flux(p, p->id, p->iq, &s.x0, &s.x1);
	if (p->t_dead > 0.0) {
		step_switched(p, &s, d);
	} else {
		double valpha, vbeta;

		clarke(p, d, &valpha, &vbeta);
		p->va = (struct plant_ab){.alpha = (float)valpha, .beta = (float)vbeta};
		for (unsigned int i = 0; i < p->substeps; i++) {
			rk4(p, &s, valpha, vbeta, p->ts / (double)p->substeps);
		}
	}

	heat(p, 1.5 * rw * s.i2t);
	p->theta_e = remainder(p->theta_e, 2.0 * PLANT_PI);
	p->t += p->ts;
}

void plant_coast(struct plant *p)
{
	double h = p->ts / (double)p->substeps;

	p->id = 0.0;
	p->iq = 0.0;
	p->va = (struct plant_ab){0};
	p->applied = ZERO_DUTY;
	for (unsigned int i = 0; i <= PLANT_DUTY_DELAY_MAX; i++) {
		p->hist[i] = ZERO_DUTY;
	}
	/* RK4 on (wm, theta_e): the detent torque depends on the angle. */
	for (unsigned int i = 0; i < p->substeps; i++) {
		double w = p->wm, th = p->theta_e, pp = p->pp;
		double a1 = -load(p, w, th) / p->j;
		double w2 = w + 0.5 * h * a1;
		double a2 = -load(p, w2, th + 0.5 * h * pp * w) / p->j;
		double w3 = w + 0.5 * h * a2;
		double a3 = -load(p, w3, th + 0.5 * h * pp * w2) / p->j;
		double w4 = w + h * a3;
		double a4 = -load(p, w4, th + h * pp * w3) / p->j;

		p->wm = w + h / 6.0 * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
		p->theta_e = th + h / 6.0 * pp * (w + 2.0 * w2 + 2.0 * w3 + w4);
		p->theta_m += (p->theta_e - th) / pp;
	}
	heat(p, 0.0);
	p->theta_e = remainder(p->theta_e, 2.0 * PLANT_PI);
	p->t += p->ts;
}

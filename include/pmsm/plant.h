/*
 * SPDX-License-Identifier: MIT
 *
 * Discrete PMSM plant with a three-phase inverter, for the
 * closed-loop simulation. Plain C99, no Zephyr dependencies, deterministic.
 *
 * Model (rotor dq frame, same conventions as pmsm/foc.h: amplitude-invariant
 * Clarke, d at theta_e, q leads by 90 degrees, SI units). The states are the
 * flux linkages, so saturation keeps incremental and apparent inductances
 * consistent:
 *
 *   dlambda_d/dt = vd - Rs id + we lambda_q
 *   dlambda_q/dt = vq - Rs iq - we lambda_d
 *   J dwm/dt = Te + T_det(theta_e) - B wm - t_fric sgn(wm) - t_load
 *   dtheta_e/dt = we = p wm
 *
 * with the flux linkages (PM part psi_d, psi_q including the 5th/7th
 * harmonics, see #plant_params.psi5)
 *
 *   lambda_d = psi_d(theta) + (L_d0 / c) (1 - exp(-c id)) - k iq^2 / 2
 *   lambda_q = psi_q(theta) + (L_q0 - k id) iq
 *
 * Saturation saliency (docs/LOG.md, Z1.2 HF response): the incremental d
 * inductance L_d0 exp(-c id) falls with id (the magnet flux saturates the
 * d path; c = 0 is linear), L_d0 < L_q0, and the cross term k moves the
 * low-inductance axis with iq by about atan(2 k iq / (L_q0 - L_d0)) / 2.
 * Both follow from one co-energy, so the torque
 *
 *   Te = 1.5 p (lambda_d iq - lambda_q id + id dpsi_d/dtheta + iq dpsi_q/dtheta)
 *
 * does no work over a closed current cycle. L_d0 = L_q0 = L, c = k = 0 is
 * the round surface PMSM: L did/dt = vd - Rs id + we L iq - we e_d/we, ...
 *
 * T_det is the detent (cogging) torque with zero current, a sum of
 * harmonics of the electrical angle, see #plant_params.detent.
 *
 * Resistance: Rs = rs (1 + alpha (tw - t_ref)) + r_bridge, the winding at its
 * temperature plus the bridge leg in series. One thermal node for the winding:
 *
 *   c_th dtw/dt = 1.5 Rw |i|^2 - (tw - t_amb) / r_th,   Rw = Rs - r_bridge
 *
 * Inverter, ideal (t_dead = 0): v_x = (d_x - mean(d)) * vbus, held constant
 * in the stationary frame for one PWM period (cycle-averaged, no ripple).
 *
 * Inverter with dead time (t_dead > 0): the legs switch within the period,
 * which starts at the sample in the middle of the all-low time. Leg x rises
 * at (1 - d_x) / 2 and falls at (1 + d_x) / 2 of the period. While both its
 * switches are off the current decides the node: a current out of the leg
 * (into the motor) delays the rise by t_dead, a current into the leg delays
 * the fall. Each loaded leg so loses sgn(i_x) vbus t_dead / ts, and nothing
 * on average when the current changes sign between its two edges. The
 * currents carry the PWM and injection ripple.
 *
 * The duty passed to plant_step() is applied #plant_params.duty_delay
 * periods later, as on the real hardware where a duty written in the ISR is
 * latched at the next update event.
 *
 * The state is integrated in double precision with RK4, so the plant is an
 * accurate reference for the float32 controller under test.
 *
 * Per PWM cycle the caller does:
 *
 *   struct plant_sample s = plant_sample(&p);   (ADC sample)
 *   duty = controller(s);
 *   plant_step(&p, duty);                       (one PWM period)
 */

#ifndef PMSM_PLANT_H_
#define PMSM_PLANT_H_

#include <stdint.h>

/*
 * Own vector types (float), so the plant serves both FOC cores: pmsm/foc.h
 * and pmsm/foc_fixed.h use the same names and are never included together.
 */

/** \brief Three-phase quantity of the plant (duties). */
struct plant_abc {
	float a;
	float b;
	float c;
};

/** \brief Stationary-frame vector of the plant. */
struct plant_ab {
	float alpha;
	float beta;
};

/** \brief Any struct with members a, b, c (such as a float struct plant_abc) as struct plant_abc.
 */
#define PLANT_ABC(x) ((struct plant_abc){.a = (x).a, .b = (x).b, .c = (x).c})

#ifdef __cplusplus
extern "C" {
#endif

/** \brief pi in double precision (M_PI is not standard C). */
#define PLANT_PI 3.14159265358979323846

/**
 * \brief Longest supported duty delay, in PWM periods.
 *
 * The hardware has 1 (duty latched at the next update event); 2 covers a
 * latch that misses one update and allows robustness tests at twice the
 * expected delay.
 */
#define PLANT_DUTY_DELAY_MAX 2U

/** \brief Default of plant.fric_w_eps, rad/s. */
#define PLANT_FRIC_W_EPS 0.5

/** \brief Number of detent-torque harmonics, see #plant_params.detent. */
#define PLANT_DETENT_MAX 6U

/**
 * \brief One harmonic of the detent torque: t sin(n theta_e + phase), Nm.
 *
 * A function of the angle only with zero mean over a turn, so it stores
 * and returns energy and does no net work. n = 0 or t = 0: unused.
 */
struct plant_detent {
	unsigned int n; /**< Periods per electrical period (per turn with per_turn). */
	float t;        /**< Amplitude, Nm. */
	float phase;    /**< Phase, rad. */
	/**
	 * Nonzero: n periods per mechanical turn of theta_m (from plant_init(),
	 * where theta_m = 0): the part of the cogging that is not periodic in
	 * the electrical angle (24 slots against 22 poles, eccentricity).
	 */
	unsigned char per_turn;
};

/** \brief Plant and inverter parameters. */
struct plant_params {
	/**
	 * Phase resistance, ohm: of the winding at t_ref, or of winding and
	 * bridge together when r_bridge is 0.
	 */
	float rs;
	float ls; /**< Phase inductance, henry; L_d0 and L_q0 when these are 0. */
	float ld; /**< Incremental d inductance at id = 0, henry; 0 = ls. */
	float lq; /**< Incremental q inductance at id = 0, henry; 0 = ls. */
	/**
	 * d-axis saturation c, 1/A: incremental L_d = ld exp(-c id). 0 =
	 * linear.
	 */
	float dsat;
	/** Cross-saturation k, H/A: mutual incremental inductance -k iq. 0 = none. */
	float cross;
	float psi; /**< PM flux linkage (peak, per phase), Wb. */
	/**
	 * 5th and 7th harmonic of the PM flux linkage per phase, Wb (0 for a
	 * sinusoidal back-EMF). In the rotor frame they add
	 * (psi5 + psi7) cos(6 theta) to the d flux and (psi7 - psi5) sin(6 theta)
	 * to the q flux: back-EMF and torque ripple at six times the electrical
	 * frequency, as from concentrated windings.
	 */
	float psi5, psi7;
	unsigned int pole_pairs; /**< Number of pole pairs. */
	float j;                 /**< Rotor plus load inertia, kg*m^2. */
	float b;                 /**< Viscous friction, Nm*s/rad. */
	/** Detent torque with zero current, acting on the rotor (adds to Te). */
	struct plant_detent detent[PLANT_DETENT_MAX];
	float vbus; /**< DC-bus voltage, V. */
	/** Bridge leg resistance in series with each phase, ohm; not heated. */
	float r_bridge;
	/** Dead time per switching edge, s; 0 = ideal cycle-averaged inverter. */
	float t_dead;
	/**
	 * Leg current up to which the node only partly follows the current
	 * during the dead time (node capacitance), A: the delays go linearly
	 * from one edge to the other within +-i_dead. 0 = hard sign.
	 */
	float i_dead;
	float alpha;             /**< Winding temperature coefficient, 1/K; 0 = constant rs. */
	float t_ref;             /**< Winding temperature at which rs holds, deg C. */
	float t_amb;             /**< Ambient and initial winding temperature, deg C. */
	float c_th;              /**< Winding heat capacity, J/K; 0 = tw stays as set. */
	float r_th;              /**< Winding to ambient, K/W; 0 = no heat flow. */
	float ts;                /**< PWM period, s. */
	unsigned int duty_delay; /**< PWM periods from plant_step() to applied duty. */
	/**
	 * RK4 steps per PWM period; 0 counts as 1. With dead time the longest
	 * step is ts / substeps, with a step boundary at every edge.
	 */
	unsigned int substeps;
};

/**
 * \brief Plant state. The state fields may be read, and set between steps
 *        (initial conditions, load and bus-voltage steps).
 */
struct plant {
	/* Parameters, converted once by plant_init(). */
	double rs, ls, psi, j, b, ts;
	double ld, lq, dsat, cross;
	double t_dead, i_dead;
	double alpha, t_ref, c_th, r_th;
	double psi5, psi7;
	double pp;
	struct {
		double n, t, phase;
		unsigned char per_turn;
	} det[PLANT_DETENT_MAX];
	unsigned int duty_delay;
	unsigned int substeps;

	/* Inputs. */
	double t_load; /**< Active load torque, Nm; positive opposes positive speed. */
	/**
	 * Coulomb friction, Nm: a passive load that always opposes the motion.
	 * The sign is smoothed by tanh(wm / fric_w_eps), so at rest it acts as
	 * a stiff viscous term instead of a true stiction.
	 */
	double t_fric;
	/**
	 * Speed over which the Coulomb friction sign is smoothed, rad/s
	 * mechanical; #PLANT_FRIC_W_EPS after plant_init(). Smaller is closer
	 * to stiction (a rotor that sticks below t_fric) and stiffer to
	 * integrate.
	 */
	double fric_w_eps;
	double vbus;     /**< DC-bus voltage, V. */
	double r_bridge; /**< Bridge leg resistance, ohm (drifts with the board). */
	double t_amb;    /**< Ambient temperature, deg C. */

	/* State. */
	double id, iq;  /**< Rotor-frame currents, A. */
	double wm;      /**< Mechanical speed, rad/s. */
	double theta_e; /**< Electrical angle, rad, kept in [-pi, pi]. */
	/** Mechanical angle, rad, not wrapped: 0 at plant_init(), follows theta_e. */
	double theta_m;
	double tw;          /**< Winding temperature, deg C. */
	double t;           /**< Simulated time, s. */
	struct plant_ab va; /**< Mean stationary-frame voltage during the last step. */

	/* Duties waiting to be applied; hist[0] is applied next. */
	struct plant_abc hist[PLANT_DUTY_DELAY_MAX + 1U];
	struct plant_abc applied; /**< Duty applied during the last step. */
};

/** \brief Current and bus-voltage sample, as the power-stage driver delivers it. */
struct plant_sample {
	float ia, ib, ic;
	float vbus;
};

/**
 * \brief Initialise the plant at standstill, zero current, theta_e = 0.
 *
 * Pending duties start at 0.5 (zero voltage).
 *
 * \pre \p prm has positive rs, ls, j, ts and pole_pairs, non-negative psi,
 *      b, ld, lq, r_bridge, i_dead, alpha, c_th and r_th, finite dsat,
 *      cross, t_ref, t_amb and detent terms, 0 <= t_dead <= ts / 10, and
 *      duty_delay <= #PLANT_DUTY_DELAY_MAX
 * \return 0, or -1 if a precondition does not hold.
 */
int plant_init(struct plant *p, const struct plant_params *prm);

/** \brief Phase currents and bus voltage at the current instant. */
struct plant_sample plant_sample(const struct plant *p);

/**
 * \brief Queue \p duty and advance the plant by one PWM period.
 *
 * The duty applied during this period is the one passed
 * #plant_params.duty_delay calls earlier (or \p duty itself for delay 0).
 * Duties are clamped to [0, 1].
 */
void plant_step(struct plant *p, struct plant_abc duty);

/**
 * \brief Advance one PWM period with the inverter off (all switches open).
 *
 * The currents are 0 and the pending duties are dropped. Valid while the
 * line-to-line back-EMF peak stays below the bus voltage, so the body diodes
 * do not conduct (below the voltage-limited top speed).
 */
void plant_coast(struct plant *p);

/** \brief Winding resistance at the present temperature, without the bridge, ohm. */
double plant_rw(const struct plant *p);

/** \brief Electromagnetic torque at the current instant, Nm. */
double plant_torque(const struct plant *p);

/**
 * \brief Detent torque at the electrical angle \p theta_e, Nm; the
 *        per-turn terms at the mechanical angle that goes with it (theta_m
 *        moved by the difference to the state's theta_e).
 */
double plant_detent(const struct plant *p, double theta_e);

/**
 * \brief Current-dependent flux linkages (without the PM part) for given
 *        currents, Wb.
 */
void plant_flux(const struct plant *p, double id, double iq, double *ld, double *lq);

/**
 * \brief Currents for given current-dependent flux linkages (inverse of
 *        plant_flux()), by Newton iteration from \p id, \p iq.
 */
void plant_current(const struct plant *p, double ld, double lq, double *id, double *iq);

#ifdef __cplusplus
}
#endif

#endif /* PMSM_PLANT_H_ */

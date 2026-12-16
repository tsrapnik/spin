/*
 * SPDX-License-Identifier: MIT
 *
 * Arcade-style sound effects played through the stopped motor (sound.h): a square-wave
 * synthesiser runs once per PWM cycle as the motor's excitation source
 * (motor_excite_start()) and returns the d-current reference. The motor
 * library only drives the current; everything audible is made here.
 *
 *   sound list
 *   sound play <name> [mA] [deg]
 *   sound axis [deg]
 *   sound stop
 *
 * Each note has a short attack and release: no clicks, and no net kick to
 * the rotor where the excitation axis is off the magnet axis (see
 * motor_excite_start()).
 */

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <pmsm/motor.h>

#include "sound.h"

#define AMP_MAX_MA 2000

/* Attack and release of each note, ns (at most a third of the note). */
#define EDGE_NS 3000000U

/* Amplitude decay time constant within a note, ns: a plucked rather than an organ tone. */
#define DECAY_NS 250000000U

/* Phase: one period of the tone is 2^32 (wraps for free); the envelope: 1 = 2^30. */
#define ENV_ONE (1U << 30)

/* One note: frequency gliding from hz to hz_end over ms; hz = 0 is a rest. */
struct note {
	uint16_t hz;
	uint16_t hz_end;
	uint16_t ms;
};

struct tune {
	const char *name;
	const char *help;
	const struct note *notes;
	size_t n;
};

#define NOTE(f, t)       {.hz = (f), .hz_end = (f), .ms = (t)}
#define GLIDE(f0, f1, t) {.hz = (f0), .hz_end = (f1), .ms = (t)}
#define REST(t)          {.hz = 0U, .hz_end = 0U, .ms = (t)}

/* Pickup: a short low note jumping up a fifth. */
static const struct note coin[] = {NOTE(1047, 60), NOTE(1568, 280)};

/* Upgrade: fast rising G major arpeggio over two octaves, the top held. */
static const struct note powerup[] = {
	NOTE(392, 45), NOTE(494, 45),  NOTE(587, 45),   NOTE(784, 45),
	NOTE(988, 45), NOTE(1175, 45), NOTE(1568, 160),
};

/* Jump: upward glide. */
static const struct note jump[] = {GLIDE(300, 900, 150)};

/* Menu blip. */
static const struct note blip[] = {NOTE(1200, 35)};

/* Two-tone doorbell, down a major third. */
static const struct note chime[] = {NOTE(1319, 160), REST(20), NOTE(1047, 300)};

/* Something went wrong: three falling notes, then a low buzz gliding down. */
static const struct note error[] = {
	NOTE(494, 110),
	NOTE(415, 110),
	NOTE(349, 110),
	GLIDE(262, 196, 300),
};

/* Lose a life: a descending glide with a stutter. */
static const struct note fall[] = {
	GLIDE(1200, 800, 120), REST(30), GLIDE(900, 500, 160), REST(30), GLIDE(600, 200, 300),
};

/*
 * The motor_demo applications, one each: what the demo does, as a sound
 * (samples/motor_demo/doc).
 */

/* Speed: an engine revving twice, the second time higher. */
static const struct note speed[] = {GLIDE(150, 500, 180), REST(40), GLIDE(200, 900, 380)};

/* Position: target lock, two pings and a long higher one. */
static const struct note position[] = {
	NOTE(1397, 50), REST(70), NOTE(1397, 50), REST(70), NOTE(1865, 260),
};

/* Multiturn: winding up, five whoops each a step higher. */
static const struct note multiturn[] = {
	GLIDE(300, 600, 90),  GLIDE(400, 800, 90),   GLIDE(500, 1000, 90),
	GLIDE(600, 1200, 90), GLIDE(700, 1400, 160),
};

/* Knob: three detent clicks, then the thud of the end stop. */
static const struct note knob[] = {
	NOTE(1500, 15), REST(120), NOTE(1500, 15), REST(120),
	NOTE(1500, 15), REST(150), NOTE(220, 90),
};

/* Zero friction: a long weightless swoop up and gliding down. */
static const struct note freewheel[] = {GLIDE(500, 1300, 200), GLIDE(1300, 350, 550)};

#define TUNE(x, h) {.name = #x, .help = (h), .notes = (x), .n = ARRAY_SIZE(x)}

static const struct tune tunes[] = {
	TUNE(coin, "pickup"),
	TUNE(powerup, "upgrade"),
	TUNE(jump, "upward glide"),
	TUNE(blip, "menu blip"),
	TUNE(chime, "doorbell"),
	TUNE(error, "something failed"),
	TUNE(fall, "lose a life"),
	TUNE(speed, "demo: speed (revving)"),
	TUNE(position, "demo: position (target lock)"),
	TUNE(multiturn, "demo: multiturn (winding up)"),
	TUNE(knob, "demo: knob (detent clicks, end stop)"),
	TUNE(freewheel, "demo: zero friction (gliding)"),
};

/* Synthesiser state, set up by the thread before the excitation starts, then ISR-only. */
struct synth {
	const struct tune *t;
	size_t idx;       /* Next note. */
	uint32_t len;     /* Cycles of the current note. */
	uint32_t k;       /* Cycle within it. */
	uint32_t edge;    /* Attack/release cycles. */
	uint32_t ph;      /* Phase, 2^32 = one period. */
	int64_t dph;      /* Its step per cycle, 2^-16 of a phase LSB. */
	int64_t ddph;     /* Glide: step change per cycle, same unit. */
	uint32_t env;     /* Decay envelope, ENV_ONE = 1. */
	uint32_t k_decay; /* Per-cycle factor, ENV_ONE = 1. */
	bool rest;
	uint32_t ts_ns;  /* PWM period. */
	uint32_t amp_ua; /* Amplitude, uA. */
};

static struct synth syn;
static atomic_t playing;
static struct k_work_delayable end_work;

/* Phase step of \p hz per PWM cycle, 2^-16 phase LSB (2^48 = one period). */
static int64_t phase_step(uint32_t hz, uint32_t ts_ns)
{
	return (int64_t)(((uint64_t)hz * ts_ns << 24) / 1000000000U) << 24;
}

static void next_note(struct synth *s)
{
	const struct note *n = &s->t->notes[s->idx++];
	uint32_t len = (uint32_t)((uint64_t)n->ms * 1000000U / s->ts_ns);
	int64_t d0 = phase_step(n->hz, s->ts_ns);

	s->len = MAX(len, 1U);
	s->k = 0U;
	s->edge = MIN(EDGE_NS / s->ts_ns, s->len / 3U);
	s->rest = n->hz == 0U;
	s->dph = d0;
	s->ddph = (phase_step(n->hz_end, s->ts_ns) - d0) / (int64_t)s->len;
	s->env = ENV_ONE;
}

/* The source's result: \p ua microamps as a motor_value (A, or mA in the fixed build). */
static motor_value from_ua(int32_t ua)
{
#if defined(CONFIG_PMSM_FOC_FIXED)
	return ua / 1000;
#else
	return (float)ua * 1e-6f;
#endif
}

/* Excitation source: once per PWM cycle in the motor interrupt. */
static motor_value synth_step(void *user)
{
	struct synth *s = user;

	if (s->k >= s->len) {
		if (s->idx >= s->t->n) {
			return 0; /* Done; end_work ends the excitation. */
		}
		next_note(s);
	}

	uint32_t k = s->k++;

	if (s->rest) {
		return 0;
	}

	/* Linear attack and release (gain num / edge): zero at both ends of the note. */
	uint32_t num = 1U;
	uint32_t den = 1U;

	if (k < s->edge) {
		num = k;
		den = s->edge;
	} else if (s->len - k <= s->edge) {
		num = s->len - k - 1U;
		den = s->edge;
	}

	s->ph += (uint32_t)(s->dph >> 16);
	s->dph += s->ddph;
	s->env = (uint32_t)(((uint64_t)s->env * s->k_decay) >> 30);

	int32_t a = (int32_t)((((uint64_t)s->amp_ua * s->env) >> 30) * num / den);

	return from_ua((s->ph < 0x80000000U) ? a : -a);
}

static const struct device *syn_motor;

static void end_handler(struct k_work *w)
{
	ARG_UNUSED(w);
	if (syn_motor != NULL) {
		(void)motor_excite_stop(syn_motor);
	}
	atomic_set(&playing, 0);
}

static uint32_t tune_ms(const struct tune *t)
{
	uint32_t ms = 0U;

	for (size_t k = 0; k < t->n; k++) {
		ms += t->notes[k].ms;
	}
	return ms;
}

static const struct tune *find_tune(const char *name)
{
	for (size_t k = 0; k < ARRAY_SIZE(tunes); k++) {
		if (strcmp(tunes[k].name, name) == 0) {
			return &tunes[k];
		}
	}
	return NULL;
}

/* Axis of sound_play(), degrees electrical from the estimated d axis. */
static int32_t axis_deg = SOUND_AXIS_DEG_DEFAULT;

/* \p deg electrical degrees as a motor_value (rad, or mrad in the fixed build). */
static motor_value from_deg(int32_t deg)
{
#if defined(CONFIG_PMSM_FOC_FIXED)
	/* 1000 pi / 180 mrad per degree, rounded half away from zero. */
	int64_t x = (int64_t)deg * 3141593;

	return (int32_t)((x + ((x < 0) ? -90000 : 90000)) / 180000);
#else
	return (float)deg * (3.14159265f / 180.0f);
#endif
}

/* The PWM period of \p motor, ns. */
static uint32_t cycle_ns(const struct device *motor)
{
#if defined(CONFIG_PMSM_FOC_FIXED)
	return (uint32_t)motor_cycle_period(motor);
#else
	return (uint32_t)(motor_cycle_period(motor) * 1e9f + 0.5f);
#endif
}

void sound_axis_set(int32_t deg)
{
	axis_deg = CLAMP(deg, -360, 360);
}

int32_t sound_axis_get(void)
{
	return axis_deg;
}

int sound_play(const struct device *motor, const char *name, uint32_t amp_ma)
{
	return sound_play_at(motor, name, amp_ma, axis_deg);
}

int sound_play_at(const struct device *motor, const char *name, uint32_t amp_ma,
		  int32_t offset_deg)
{
	const struct tune *t = find_tune(name);

	if (offset_deg < -360 || offset_deg > 360) {
		return -EINVAL;
	}
	if (t == NULL) {
		return -ENOENT;
	}
	if (!atomic_cas(&playing, 0, 1)) {
		return -EALREADY;
	}

	uint32_t ts_ns = MAX(cycle_ns(motor), 1U);

	syn_motor = motor;

	syn = (struct synth){
		.t = t,
		.ts_ns = ts_ns,
		.amp_ua = MIN(amp_ma, (uint32_t)AMP_MAX_MA) * 1000U,
		/* exp(-ts / DECAY_S) to first order: the error is ~(ts / DECAY_S)^2 / 2 < 1e-8. */
		.k_decay = ENV_ONE - (uint32_t)(((uint64_t)ts_ns << 30) / DECAY_NS),
	};

	int ret = motor_excite_start_at(motor, synth_step, &syn, from_deg(offset_deg));

	if (ret != 0) {
		atomic_set(&playing, 0);
		return ret;
	}
	/* A little after the last note (the synth returns 0 by then). */
	k_work_schedule(&end_work, K_MSEC(tune_ms(t) + 5U));
	return 0;
}

bool sound_playing(void)
{
	return atomic_get(&playing) != 0;
}

void sound_stop(void)
{
	struct k_work_sync sync;

	(void)k_work_cancel_delayable_sync(&end_work, &sync);
	end_handler(NULL);
}

uint32_t sound_duration_ms(const char *name)
{
	const struct tune *t = find_tune(name);

	return (t != NULL) ? tune_ms(t) : 0U;
}

#if defined(CONFIG_SHELL)
static const struct device *const shell_motor = DEVICE_DT_GET(DT_NODELABEL(motor0));

static int cmd_list(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	for (size_t k = 0; k < ARRAY_SIZE(tunes); k++) {
		shell_print(sh, "  %-10s %4u ms  %s", tunes[k].name, tune_ms(&tunes[k]),
			    tunes[k].help);
	}
	return 0;
}

/* Electrical degrees, -360..360. */
static int parse_deg(const struct shell *sh, const char *arg, long *deg)
{
	char *end;

	*deg = strtol(arg, &end, 10);
	if (*end != '\0' || *deg < -360 || *deg > 360) {
		shell_error(sh, "axis: -360..360 deg el from the d axis");
		return -EINVAL;
	}
	return 0;
}

static int cmd_play(const struct shell *sh, size_t argc, char **argv)
{
	long ma = SOUND_AMP_MA_DEFAULT;
	long deg = sound_axis_get();

	if (argc > 2) {
		char *end;

		ma = strtol(argv[2], &end, 10);
		if (*end != '\0' || ma <= 0 || ma > AMP_MAX_MA) {
			shell_error(sh, "amplitude: 1..%d mA", AMP_MAX_MA);
			return -EINVAL;
		}
	}

	if (argc > 3 && parse_deg(sh, argv[3], &deg) != 0) {
		return -EINVAL;
	}

	int ret = sound_play_at(shell_motor, argv[1], (uint32_t)ma, (int32_t)deg);

	switch (ret) {
	case 0:
		break;
	case -ENOENT:
		shell_error(sh, "unknown sound '%s' (sound list)", argv[1]);
		break;
	case -EALREADY:
		shell_error(sh, "a sound is playing");
		break;
	case -EBUSY:
		shell_error(sh, "motor not stopped (motor stop)");
		break;
	case -EAGAIN:
		shell_error(sh, "rotor may still be coasting, try again in a few seconds");
		break;
	case -EIO:
		shell_error(sh, "motor in FAULT (motor stop clears it)");
		break;
	default:
		shell_error(sh, "cannot play (%d)", ret);
		break;
	}
	return ret;
}

static int cmd_axis(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1) {
		long deg;

		if (parse_deg(sh, argv[1], &deg) != 0) {
			return -EINVAL;
		}
		sound_axis_set((int32_t)deg);
	}
	shell_print(sh, "sound axis %d deg el from the d axis", (int)sound_axis_get());
	return 0;
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	sound_stop();
	return 0;
}

static void tune_name_get(size_t idx, struct shell_static_entry *entry)
{
	entry->syntax = (idx < ARRAY_SIZE(tunes)) ? tunes[idx].name : NULL;
	entry->handler = NULL;
	entry->help = (idx < ARRAY_SIZE(tunes)) ? tunes[idx].help : NULL;
	entry->subcmd = NULL;
}

SHELL_DYNAMIC_CMD_CREATE(dsub_tune_name, tune_name_get);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_sound, SHELL_CMD(list, NULL, "List the sounds", cmd_list),
			       SHELL_CMD_ARG(play, &dsub_tune_name,
					     "Play a sound, motor stopped: play <name> [mA] [deg]",
					     cmd_play, 2, 2),
			       SHELL_CMD_ARG(axis, NULL,
					     "Show or set the sound axis, deg el from the d axis: "
					     "axis [deg]",
					     cmd_axis, 1, 1),
			       SHELL_CMD(stop, NULL, "Stop the sound", cmd_stop),
			       SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(sound, &sub_sound, "Sounds through the stopped motor", NULL);
#endif /* CONFIG_SHELL */

static int sound_init(void)
{
	k_work_init_delayable(&end_work, end_handler);
	return 0;
}

SYS_INIT(sound_init, APPLICATION, 0);

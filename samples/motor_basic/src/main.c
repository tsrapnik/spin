/*
 * SPDX-License-Identifier: MIT
 *
 * Motor shell sample: the motor device and its shell commands do all the
 * work (see README.rst).
 */

#include <zephyr/device.h>
#include <pmsm/power_stage.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
#include <zephyr/shell/shell.h>
#include <pmsm/power_stage_stm32.h>
#endif

static const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor0));

#if defined(CONFIG_PMSM_POWER_STAGE_STM32_TIMING)
/* \p part_ns in percent of \p whole_ns, rounded. */
static unsigned int pct(unsigned int part_ns, uint32_t whole_ns)
{
	return (unsigned int)(((uint64_t)part_ns * 100U + whole_ns / 2U) / whole_ns);
}

/* ps timing: ADC interrupt timing since the previous call. */
static int cmd_ps_timing(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	const struct device *ps = DEVICE_DT_GET(DT_PHANDLE(DT_NODELABEL(motor0), power_stage));
	const struct power_stage_info *info = power_stage_get_info(ps);
	struct power_stage_stm32_timing t;
	int ret = power_stage_stm32_timing(ps, &t, true);

	if (ret != 0) {
		shell_error(sh, "no timing (%d)", ret);
		return ret;
	}
	shell_print(sh,
		    "%u interrupts since the last call, times in ns after the counter peak:", t.n);
	shell_print(sh, "  entry   %u..%u", t.entry_min_ns, t.entry_max_ns);
	shell_print(sh, "  run     mean %u, max %u (%u %% of the period)", t.run_mean_ns,
		    t.run_max_ns, pct(t.run_max_ns, info->ts_ns));
	shell_print(sh, "  end     max %u (%u %% of the period)", t.end_max_ns,
		    pct(t.end_max_ns, info->ts_ns));
	if (info->control_div > 1U) {
		/* Inline split: the controller step may end after the next peak. */
		shell_print(sh, "  late    %u (ended after the next peak; up to 1 per %u)", t.late,
			    info->control_div);
	} else {
		shell_print(sh, "  late    %u (ended after the next peak; must be 0)", t.late);
	}
	shell_print(sh, "  late2   %u (two in a row: a duty missed its peak; must be 0)", t.late2);
	shell_print(sh, "  lost    %u (ended after the second peak; must be 0)", t.lost);
	if ((info->control_div <= 1U && t.late != 0U) || t.late2 != 0U || t.lost != 0U) {
		shell_warn(sh, "ADC interrupt overran: late %u, late2 %u, lost %u", t.late, t.late2,
			   t.lost);
	}
	if (info->control_div > 1U && t.def_n > 0U) {
		uint32_t tc = info->control_div * info->ts_ns;

		shell_print(sh, "deferred (controller, every %u periods): %u runs",
			    info->control_div, t.def_n);
		shell_print(sh, "  run     mean %u, max %u (%u %% of its %u periods)",
			    t.def_mean_ns, t.def_max_ns, pct(t.def_max_ns, tc), info->control_div);
		shell_print(sh, "  end     max %u after its pend (%u %%)", t.def_end_max_ns,
			    pct(t.def_end_max_ns, tc));
		shell_print(sh, "  over    %u (pended while still pending or running; must be 0)",
			    t.def_over);
		if (t.def_over != 0U) {
			shell_warn(sh, "controller overran its window %u times", t.def_over);
		}
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(ps_cmds,
			       SHELL_CMD(timing, NULL, "ADC interrupt timing since the last call",
					 cmd_ps_timing),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ps, &ps_cmds, "Power stage", NULL);
#endif

int main(void)
{
	if (!device_is_ready(motor)) {
		printk("%s: not ready\n", motor->name);
		return 0;
	}
	printk("%s ready: try 'motor start 500', 'motor status', 'motor stop'\n", motor->name);
	if (IS_ENABLED(CONFIG_PMSM_MOTOR_EXCITE)) {
		printk("sounds with the motor stopped: 'sound list', 'sound play coin'\n");
	}
	if (IS_ENABLED(CONFIG_PMSM_POWER_STAGE_SIM)) {
		printk("simulated motor: 'sim show', 'sim load <mNm>', 'sim vbus <mV>'\n");
	}
	return 0;
}

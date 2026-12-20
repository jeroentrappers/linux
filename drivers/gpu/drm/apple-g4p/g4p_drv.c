// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A8 (T7000) GPU "G4P" (PowerVR Rogue, GX6450 class): power layer and
 * core ID.
 *
 * Milestones M0-M2 of the bring-up (linux-on-iphone6 re/GPU-DRIVER.md): bind
 * without touching the hardware, power the GPU up on request (PMGR ps_gfx
 * through genpd, fabric bridges 10/11, the Fender power controller), and read
 * the Rogue core ID.
 *
 * Any Rogue register read hangs the SoC while PMGR MiscACG (auto clock gating,
 * 0x20e032000) is 0. iBoot clears it before hand-off and XNU's
 * ApplePMGR::enableACG sets it again; nothing on the Linux boot path does
 * (re/GPU-BRINGUP.md 8.19, 8.20). Until PMGR/SoC init owns it, this driver sets
 * it before the first RGX access, and refuses RGX access when the "misc-acg"
 * range is missing. So:
 *  - nothing is written at probe; power-up only through debugfs, and only with
 *    experimental=1;
 *  - at power-up: MiscACG on, ps_gfx, bridges, Fender wake, then CORE_REVISION
 *    / CORE_ID as AGX probe;
 *  - a power-up that fails is always undone.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/thermal.h>
#include <linux/vmalloc.h>

#include "g4p.h"

#define G4P_FW_NAME		"apple/agx-g4p-b0.ldr"

static bool experimental;
module_param(experimental, bool, 0444);
MODULE_PARM_DESC(experimental,
		 "allow GPU power-up through debugfs (the sequence is not complete yet)");

static unsigned int fw_irq;
module_param(fw_irq, uint, 0444);
MODULE_PARM_DESC(fw_irq,
		 "AIC IRQ number of the firmware interrupt when the DT has none (bring-up; 0x86 on T7000)");

/*
 * bring-up fallback for images whose GPU node has no interrupts property: map
 * AIC_IRQ fw_irq ourselves
 */
static int g4p_irq_from_param(struct device *dev, unsigned int fw_irq)
{
	struct of_phandle_args spec = { .args_count = 3,
					.args = { 0 /* AIC_IRQ */, fw_irq,
						  IRQ_TYPE_LEVEL_HIGH } };
	int irq;

	spec.np = of_find_compatible_node(NULL, NULL, "apple,aic");
	if (!spec.np)
		return -ENODEV;
	irq = irq_create_of_mapping(&spec);
	of_node_put(spec.np);
	if (!irq)
		return -EINVAL;
	dev_info(dev,
		 "no interrupt in the DT: using AIC IRQ 0x%x (module parameter) as virq %d\n",
		fw_irq, irq);
	return irq;
}

static unsigned int cpu_boost_khz = 1128000;
module_param(cpu_boost_khz, uint, 0644);
MODULE_PARM_DESC(cpu_boost_khz,
		 "CPU minimum clock while GPU work is submitted, kHz (0 = off; cpufreq clamps to its range)");
static unsigned int cpu_boost_ms = 50;
module_param(cpu_boost_ms, uint, 0644);
MODULE_PARM_DESC(cpu_boost_ms, "how long the CPU boost outlives the last GPU submission, ms");

/*
 * A frame here is CPU and GPU work in series: the submitting thread builds
 * the commands, copies texture data on the CPU, then sleeps until the render
 * is done. To schedutil that thread is only partly busy, so it settles at a
 * middle clock and the CPU steps of every frame run slowly (iPhone 6, 1024²
 * draws: 4700 per second under schedutil, 5900 with the clock at the top,
 * at the same current under load). Like the CPU performance controller on
 * iOS, ask cpufreq for a minimum clock while GPU work keeps coming and drop
 * the request cpu_boost_ms after the last submission, so an idle phone keeps
 * its low clocks. 1128 MHz, not the top 1392: at the top the CPU reaches its
 * ~70 C trip within a minute and is throttled to 840 MHz; 1128 MHz kept
 * 120 s of 1024² draws at 6050 -> 5250 per second (no boost: 5700 -> 4900)
 * at a lower current.
 */
static void g4p_cpu_unboost_work(struct work_struct *work)
{
	struct g4p *g = container_of(to_delayed_work(work), struct g4p, cpu_unboost);

	mutex_lock(&g->cpu_qos_lock);
	if (g->cpu_boost_cur) {
		freq_qos_update_request(&g->cpu_qos, FREQ_QOS_MIN_DEFAULT_VALUE);
		g->cpu_boost_cur = 0;
	}
	mutex_unlock(&g->cpu_qos_lock);
}

void g4p_cpu_boost(struct g4p *g)
{
	unsigned int khz = READ_ONCE(cpu_boost_khz);

	if (!g->cpu_policy || !khz)
		return;
	mutex_lock(&g->cpu_qos_lock);
	if (g->cpu_boost_cur != khz) {
		freq_qos_update_request(&g->cpu_qos, khz);
		g->cpu_boost_cur = khz;
	}
	mod_delayed_work(system_wq, &g->cpu_unboost,
			 msecs_to_jiffies(READ_ONCE(cpu_boost_ms)));
	mutex_unlock(&g->cpu_qos_lock);
}

static void g4p_cpu_boost_init(struct g4p *g)
{
	int ret;

	mutex_init(&g->cpu_qos_lock);
	INIT_DELAYED_WORK(&g->cpu_unboost, g4p_cpu_unboost_work);
	g->cpu_policy = cpufreq_cpu_get(0);
	if (!g->cpu_policy)
		return;
	ret = freq_qos_add_request(&g->cpu_policy->constraints, &g->cpu_qos,
				   FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE);
	if (ret < 0) {
		dev_warn(g->dev, "no CPU clock request: %d\n", ret);
		cpufreq_cpu_put(g->cpu_policy);
		g->cpu_policy = NULL;
	}
}

static void g4p_cpu_boost_fini(struct g4p *g)
{
	if (!g->cpu_policy)
		return;
	cancel_delayed_work_sync(&g->cpu_unboost);
	freq_qos_remove_request(&g->cpu_qos);
	cpufreq_cpu_put(g->cpu_policy);
	g->cpu_policy = NULL;
}

static bool iowait_boost = true;
module_param(iowait_boost, bool, 0644);
MODULE_PARM_DESC(iowait_boost,
		 "count the sleeps of a render / job wait as I/O wait (schedutil raises the CPU clock for the waiter)");

/*
 * The thread that waits for a render or a job sleeps in short steps; its
 * utilisation looks low to schedutil, which then keeps the CPU at a low
 * clock, and the CPU side of every frame (command building, the CPU
 * transfers, the copies of a read-back) runs slowly. As I/O wait, each
 * wake-up gets schedutil's iowait boost, as a block I/O waiter does.
 * iPhone 6, glperf 1024 x 1024: draws 5180 -> 5490 per second, read-back
 * 280 -> 325 MB/s (with the clock pinned at the top: 5950, 385). The boost
 * decays during the CPU work between waits, hence also cpu_boost_khz.
 */
void g4p_wait_usleep(unsigned long min_us, unsigned long max_us)
{
	int old;

	if (!READ_ONCE(iowait_boost)) {
		usleep_range(min_us, max_us);
		return;
	}
	old = current->in_iowait;
	current->in_iowait = 1;
	usleep_range(min_us, max_us);
	current->in_iowait = old;
}

static unsigned int sw_irq;
module_param(sw_irq, uint, 0444);
MODULE_PARM_DESC(sw_irq,
		 "AIC IRQ number of the firmware's software interrupt when the DT has none (bring-up; 0x8a on T7000, SW_CLR at AIC + 0x4090)");

static bool read_id = true;
module_param(read_id, bool, 0644);
MODULE_PARM_DESC(read_id, "read the Rogue core ID at power-up (needs the misc-acg range)");

/* re/GPU-RECOVERY.md */
static bool recovery = true;
module_param(recovery, bool, 0644);
MODULE_PARM_DESC(recovery,
		 "hardened hang / fault recovery (default 1): IRQ off, Fender stop checked, GPU memory kept if the core does not stop; 0 = the old unconditional power-off");

static unsigned int off_ms = 10;
module_param(off_ms, uint, 0644);
MODULE_PARM_DESC(off_ms,
		 "minimum time the GPU stays powered off before the next power-up, in ms (default 10)");

static unsigned int max_boot_failures = 3;
module_param(max_boot_failures, uint, 0644);
MODULE_PARM_DESC(max_boot_failures,
		 "firmware boots without an alive event in a row before the GPU is given up (until debugfs recover; default 3)");

/*
 * GPU clock (2026-12-03): the Fender perf state is the GFX DVFM table index
 * (re/GPU-BRINGUP.md 8.4 / 8.12: c200 [23:16] mirrors the Fender request); ADT
 * perf-states 1..3 = 365 / 450 / 500 MHz at the fused 872 / 897 / 913 mV, which
 * PMGR's DVFM hardware sets over DWI by itself (8.11 test B: BUCK1 0x57 at
 * state 1). iOS's kernel requests only 1 (firmware boot) and 0 (off); run-time
 * changes on iOS are the firmware's own DVFS, which never left state 1 under
 * our load. perf_state picks the state every wake requests (default 3 since
 * 2026-12-03: full GLES3 / 3.1 samples at 500 MHz showed no regression); a
 * thermal zone caps it (cooling device).
 */
#define G4P_PERF_MAX	3
static unsigned int perf_state = 3;
module_param(perf_state, uint, 0644);
MODULE_PARM_DESC(perf_state,
		 "GPU clock: Fender perf state each power-up requests, 1 = 365 MHz, 2 = 450, 3 = 500 (default); capped by thermal zones (GPU cooling device)");

u32 g4p_perf_target(struct g4p *g)
{
	u32 s = clamp(READ_ONCE(perf_state), 1U, (u32)G4P_PERF_MAX);

	return min(s, g->perf_cap ?: (u32)G4P_PERF_MAX);
}

bool g4p_recovery_on(void)
{
	return READ_ONCE(recovery);
}

/*
 * ------------------------------------------------------------------------------------------------
 */
/* power layer */

static void g4p_bridges(struct g4p *g)
{
	/*
	 * ApplePMGR::_configureBridge on every GFX power-on: bridge 10, then
	 * bridge 11 (ADT bridge-settings)
	 */
	writel(g->bridge10_cfg[1], g->bridge10 + g->bridge10_cfg[0]);
	for (int i = 0; i < G4P_BRIDGE11_WORDS; i++)
		writel(g->bridge11_cfg[i], g->bridge11 + 4 * i);
}

static int g4p_fender_perf(struct g4p *g, u32 val)
{
	u32 v;

	writel(val, g->fender + FNDR_PERF_CTL);
	return readl_poll_timeout(g->fender + FNDR_PERF_CTL, v,
				  !(v & FNDR_PERF_CTL_BUSY), 10,
				  FNDR_TIMEOUT_US);
}

/*
 * Apple's setGPCPerformanceState(s) (8.11): wait for no request pending (the
 * firmware's own may be), request s, wait for the acknowledge and check the
 * state. Fender only. For the GPC boot (g4p_boot.c): 0, then the target state,
 * makes the Fender replay its script.
 */
int g4p_fender_request(struct g4p *g, u32 state)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(g->fender + FNDR_PERF_CTL, v,
				 !(v & FNDR_PERF_CTL_BUSY), 10,
				 FNDR_TIMEOUT_US);
	if (!ret)
		ret = g4p_fender_perf(g, FNDR_PERF_CTL_BUSY | state);
	if (!ret && (readl(g->fender + FNDR_PERF_CTL) & 0xf) != state)
		ret = -EIO;
	if (!ret && state)
		g->perf_cur = state;
	return ret;
}

/*
 * ProbeConfig::powerOn: empty script, sleep timer control, perf state 1, wait
 * for the request to clear
 */
static int g4p_fender_wake(struct g4p *g)
{
	int ret;

	writel(0xffff0000, g->fender + FNDR_SLEEP_TIMER);
	writel(0x40000000, g->fender + FNDR_CTRL);
	g->perf_cur = g4p_perf_target(g);
	ret = g4p_fender_perf(g, FNDR_PERF_CTL_BUSY | g->perf_cur);
	udelay(10);
	return ret;
}

/*
 * XNU ApplePMGR::enableACG(true), PMGR part: the Rogue register bus needs it
 * (re/GPU-BRINGUP.md 8.20)
 */
static void g4p_misc_acg(struct g4p *g)
{
	u32 v = readl(g->misc_acg);

	if (v & PMGR_MISC_ACG_EN)
		return;
	writel(v | PMGR_MISC_ACG_EN, g->misc_acg);
	dev_info(g->dev, "PMGR MiscACG was off (0x%08x), enabled (0x%08x)\n", v,
		 readl(g->misc_acg));
}

static void g4p_read_id(struct g4p *g)
{
	unsigned long major, minor;

	/*
	 * as AGX readChipInfo: 32-bit reads, CORE_REVISION then CORE_ID,
	 * straight after the wake
	 */
	g->core_rev = readl(g->rgx + RGX_CR_CORE_REVISION);
	g->core_id = readl(g->rgx + RGX_CR_CORE_ID);
	g->have_id = true;
	major = FIELD_GET(GENMASK(23, 16), g->core_rev);
	minor = FIELD_GET(GENMASK(15, 8), g->core_rev);
	dev_info(g->dev, "core revision 0x%08x (major %lu minor %lu maint %lu) id 0x%08x (%lu)\n",
		 g->core_rev, major, minor, FIELD_GET(GENMASK(7, 0), g->core_rev), g->core_id,
		 FIELD_GET(GENMASK(15, 8), g->core_id));
	/* AGX G4P_B0 readChipInfo accepts 3.8 and 3.10 */
	if (major != 3 || (minor != 8 && minor != 10))
		dev_warn(g->dev, "unexpected core revision\n");
}

/*
 * The core to Fender state 0 (Apple's setGPCPerformanceState(0), 8.11): no
 * request may be pending first (Apple waits up to 30 s; brkosebay 100 ms), then
 * the request, then its acknowledge, and state 0 read back. One more try 10 ms
 * later. Fender registers only: no RGX access, so a hung or crashed core stops
 * the same way.
 */
static int g4p_fender_stop(struct g4p *g)
{
	int ret = -ETIMEDOUT;
	u32 v;

	for (unsigned int i = 0; i < 2 && ret; i++) {
		if (i)
			usleep_range(10000, 11000);
		if (readl_poll_timeout(g->fender + FNDR_PERF_CTL, v,
				       !(v & FNDR_PERF_CTL_BUSY), 10,
				       FNDR_TIMEOUT_US))
			/*
			 * an earlier request (the firmware's own) is still
			 * pending
			 */
			continue;
		ret = g4p_fender_perf(g, FNDR_PERF_CTL_BUSY | 0);
		v = readl(g->fender + FNDR_PERF_CTL);
		if (!ret && (v & 0xf))
			ret = -EIO;	/* acknowledged, but not in state 0 */
	}
	if (ret)
		dev_err(g->dev,
			"Fender: state 0 not reached (perf ctl 0x%08x next 0x%08x ctrl 0x%08x)\n",
			readl(g->fender + FNDR_PERF_CTL),
			readl(g->fender + FNDR_PERF_NEXT),
			readl(g->fender + FNDR_CTRL));
	return ret;
}

/*
 * re/GPU-RECOVERY.md: the core did not stop. As Apple (it panics: "GPC state
 * transition is stuck") and brkosebay's t7000_stuck(): leave the GPU as it is.
 * The META may still run and DMA into its page tables, image and job memory, so
 * none of it is freed; ps_gfx keeps its reference (a pending transition left
 * behind crashed the phone, 8.9); no kick reaches the firmware. Only debugfs
 * "recover" (a new Fender stop) or a reboot ends it.
 */
static void g4p_wedge_locked(struct g4p *g, const char *why)
{
	if (g->wedged)
		return;
	g->wedged = true;
	g4p_boot_quiesce(g);	/* the boot's alive flag off: every kick path refuses */
	dev_err(g->dev,
		"%s: GPU left powered with its memory until debugfs recover or a reboot\n",
		why);
}

static void g4p_power_off_locked(struct g4p *g)
{
	if (!g->powered || g->wedged)
		return;
	if (READ_ONCE(recovery)) {
		/*
		 * the handler reads RGX: off before the core goes, and wait for
		 * one that runs
		 */
		g4p_boot_irq_off(g);
		if (g4p_fender_stop(g)) {
			g4p_wedge_locked(g, "power-off");
			return;
		}
	} else {
		if (g4p_fender_perf(g, FNDR_PERF_CTL_BUSY | 0))
			dev_warn(g->dev, "Fender: power-down request not acknowledged\n");
		g4p_boot_irq_off(g);	/* before the power goes: the handler reads RGX */
	}
	/*
	 * TODO (8.12): turn GFX DVFM off as gpuprobe "off" does; a stuck
	 * transition left on crashes the SoC
	 */
	pm_runtime_put_sync(g->dev);
	g->powered = false;
	g->off_at = jiffies;
	g4p_boot_free(g);	/* the GPU is off: its memory can go */
	g->gpc = false;
	dev_info(g->dev, "powered down\n");
}

static int g4p_power_on_locked(struct g4p *g)
{
	int ret;

	if (g->powered)
		return 0;
	if (g->wedged)
		return -EIO;
	/* brkosebay: the domain stays off a while (gate_off_ms = 10) */
	if (g->off_at && READ_ONCE(off_ms)) {
		unsigned long until = g->off_at + msecs_to_jiffies(min(READ_ONCE(off_ms), 1000U));

		if (time_before(jiffies, until))
			msleep(jiffies_to_msecs(until - jiffies) + 1);
	}
	/* ps_gfx: target 0xf, wait for actual (genpd) */
	ret = pm_runtime_resume_and_get(g->dev);
	if (ret)
		return ret;
	g->powered = true;
	if (g->misc_acg)
		g4p_misc_acg(g);
	g4p_bridges(g);
	ret = g4p_fender_wake(g);
	if (!ret && read_id && g->misc_acg)
		g4p_read_id(g);
	else if (!ret && read_id)
		dev_warn(g->dev,
			 "no misc-acg range: not reading RGX (it hangs the SoC with MiscACG off)\n");
	if (ret) {
		dev_err(g->dev, "Fender: wake request not acknowledged (perf ctl 0x%08x)\n",
			readl(g->fender + FNDR_PERF_CTL));
		g4p_power_off_locked(g);
		return ret;
	}
	dev_info(g->dev,
		 "powered up: Fender ctrl 0x%08x perf 0x%08x next 0x%08x\n",
		 readl(g->fender + FNDR_CTRL), readl(g->fender + FNDR_PERF_CTL),
		 readl(g->fender + FNDR_PERF_NEXT));
	return 0;
}

/*
 * GPC boot: the firmware's AIC software interrupt (GPU-BRINGUP 1.7, 9.70). Its
 * SW_SET bit stays until the host clears it in SW_CLR (the AIC driver does
 * not). Memory only after that: the core may be off.
 */
static irqreturn_t g4p_sw_irq_handler(int irq, void *data)
{
	struct g4p *g = data;

	writel(G4P_AIC_SW_BIT, g->aic_sw_clr);
	if (!READ_ONCE(g->sw_irq_on))
		return IRQ_HANDLED;
	atomic_inc(&g->irq_count);
	if (g->boot)
		g4p_boot_irq_rings(g);
	g4p_drm_irq(g);
	wake_up(&g->irq_wq);
	return IRQ_HANDLED;
}

/*
 * firmware -> host: META slave-port trigger 2 on AIC 0x86 (GPU-BRINGUP 8.28);
 * only enabled while booted
 */
static irqreturn_t g4p_irq(int irq, void *data)
{
	struct g4p *g = data;
	u32 st;

	if (!READ_ONCE(g->irq_on) || READ_ONCE(g->wedged))
		return IRQ_NONE;	/* re/GPU-RECOVERY.md: no RGX read outside a running boot */
	/*
	 * GPC boot: the firmware powers the core off by itself; an interrupt
	 * that arrives with it off (META off, so its line has dropped) is not
	 * read or cleared. The stamps in memory are checked all the same.
	 */
	if (g->gpc && !g4p_rgx_running(g)) {
		if (g->boot)
			g4p_drm_irq(g);
		return IRQ_NONE;
	}
	st = readl(g->rgx + 0x0ac8);

	if (!(st & BIT(2)))
		return IRQ_NONE;
	writel(0, g->rgx + 0x0ac8);	/* AGXMetaFirmware::clearOutstandingFirmwareInterrupts */
	atomic_inc(&g->irq_count);
	/*
	 * memory only: the firmware blocks once the trace/statistics rings are
	 * full
	 */
	if (g->boot)
		g4p_boot_irq_rings(g);
	g4p_drm_irq(g);	/* 8.68: signal the async job's fence if its stamp is there */
	wake_up(&g->irq_wq);
	return IRQ_HANDLED;
}

/*
 * ------------------------------------------------------------------------------------------------
 */
/* debugfs */

static int g4p_power_get(void *data, u64 *val)
{
	struct g4p *g = data;

	*val = g->powered;
	return 0;
}

static int g4p_power_set(void *data, u64 val)
{
	struct g4p *g = data;
	int ret = 0;

	if (val && !experimental)
		return -EPERM;
	mutex_lock(&g->lock);
	if (val)
		ret = g4p_power_on_locked(g);
	else
		g4p_power_off_locked(g);
	mutex_unlock(&g->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(g4p_power_fops, g4p_power_get, g4p_power_set, "%llu\n");

static int g4p_status_show(struct seq_file *s, void *unused)
{
	struct g4p *g = s->private;

	mutex_lock(&g->lock);
	seq_printf(s, "powered %d experimental %d read_id %d\n", g->powered, experimental, read_id);
	seq_printf(s, "perf state %u (perf_state %u, thermal cap %u)%s\n",
		   g->perf_cur, READ_ONCE(perf_state), g->perf_cap,
		   g->gpc ? ", GPC boot: the firmware's DVFS and idle power-off own the Fender"
			  : "");
	seq_printf(s,
		   "recovery %d: %u recoveries (last: %s), wedged %d lost %d, boot failures %u, gpu-pll %s\n",
		   READ_ONCE(recovery), g->recoveries,
		   g->recoveries ? g->last_hang : "none", g->wedged, g->lost,
		   g->boot_failures, g->gpu_pll ? "gated" : "not described");
	if (g->misc_acg)
		seq_printf(s, "pmgr misc-acg 0x%08x\n", readl(g->misc_acg));
	if (g->powered) {	/* the Fender reads fine while ps_gfx is on (re/GPU-IOS-READS.md) */
		seq_printf(s,
			   "fender ctrl 0x%08x perf 0x%08x next 0x%08x power int 0x%x\n",
			readl(g->fender + FNDR_CTRL),
			readl(g->fender + FNDR_PERF_CTL),
			readl(g->fender + FNDR_PERF_NEXT),
			readl(g->fender + FNDR_PWR_INT));
	}
	/*
	 * never read RGX here, only the values taken at power-up (AGX accepts
	 * 3.8 and 3.10)
	 */
	if (g->have_id)
		seq_printf(s,
			   "core revision 0x%08x id 0x%08x (read at power-up)\n",
			g->core_rev, g->core_id);
	else
		seq_puts(s, "core id: not read yet\n");
	g4p_boot_show(s, g);
	mutex_unlock(&g->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(g4p_status);

/* load, parse and lay out the firmware on the host (no hardware access) */
static int g4p_fw_load_locked(struct g4p *g)
{
	int ret;

	if (g->fw.blob)
		return 0;
	ret = g4p_fw_request(g->dev, G4P_FW_NAME, &g->fw);
	if (ret)
		return ret;
	g->fw_image = vmalloc(g->fw.image_size);
	ret = g->fw_image ? g4p_fw_build_image(&g->fw, g->fw_image, g->fw.image_size) : -ENOMEM;
	if (ret) {
		vfree(g->fw_image);
		g->fw_image = NULL;
		g4p_fw_release(&g->fw);
	}
	return ret;
}

static int g4p_firmware_show(struct seq_file *s, void *unused)
{
	struct g4p *g = s->private;
	int ret;

	mutex_lock(&g->lock);
	ret = g4p_fw_load_locked(g);
	if (!ret)
		g4p_fw_show(s, &g->fw, g->fw_image);
	mutex_unlock(&g->lock);
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(g4p_firmware);

/*
 * M3: power up (if needed) and boot META with the firmware image only
 * (g4p_boot.c)
 */
static int g4p_boot_set(void *data, u64 val)
{
	struct g4p *g = data;
	int ret;

	if (!experimental)
		return -EPERM;
	if (val != 1)
		return -EINVAL;
	mutex_lock(&g->lock);
	ret = g4p_fw_load_locked(g);
	if (!ret)
		ret = g4p_power_on_locked(g);
	if (!ret && !g->have_id)
		/*
		 * never boot without the core ID read (MiscACG and the wake
		 * checked)
		 */
		ret = -ENODEV;
	if (!ret)
		ret = g4p_boot_start(g);
	mutex_unlock(&g->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(g4p_boot_fops, NULL, g4p_boot_set, "%llu\n");

/*
 * RGX access gates (re/GPU-RECOVERY.md). running: a boot's core in a non-zero
 * Fender state with no request pending (kicks and the job paths, as before).
 * diag: that, and the GPU PLL locked when the "gpu-pll" range is described
 * (brkosebay: a read with PLL5 unlocked hung the SoC; Apple kicks without that
 * check, so kicks do not take it).
 */
bool g4p_rgx_running(struct g4p *g)
{
	u32 perf;

	if (!g->powered || g->wedged)
		return false;
	perf = readl(g->fender + FNDR_PERF_CTL);
	return (perf & 0xf) && !(perf & FNDR_PERF_CTL_BUSY);
}

bool g4p_rgx_diag_ok(struct g4p *g)
{
	/*
	 * GPC boot: the firmware powers the core off microseconds after its
	 * last job, so a state read just before a register read does not make
	 * it safe (a post-job dump hung the SoC). Diagnostic reads are off.
	 */
	if (g->gpc)
		return false;
	if (!g4p_rgx_running(g))
		return false;
	/* 32-bit PMGR load only */
	return !g->gpu_pll || (readl(g->gpu_pll) & PMGR_GPU_PLL_LOCKED);
}

/*
 * 8.67: the DRM path's idle power-off (only a boot the DRM path started;
 * debugfs boots stay up)
 */
void g4p_idle_off_locked(struct g4p *g)
{
	if (g->boot && g->drm_booted && READ_ONCE(g->fq_head) == READ_ONCE(g->fq_tail))
		g4p_power_off_locked(g);
}

/*
 * 8.65, re/GPU-RECOVERY.md: after a job that did not complete (fault, hang).
 * Callers fail the job and anything still in flight after this returns (not
 * before: their buffers are in use until the core has stopped). Order: one
 * gated register snapshot, firmware IRQ off, Fender state 0 (checked; else the
 * GPU is wedged and kept), ps_gfx off, the boot's memory freed; the next submit
 * boots the firmware again, after off_ms.
 */
void g4p_recover_locked(struct g4p *g, const char *why)
{
	if (g->wedged) {	/* nothing more to stop; jobs are refused */
		dev_warn_ratelimited(g->dev, "%s: GPU wedged, no recovery\n", why);
		return;
	}
	g->recoveries++;
	strscpy(g->last_hang, why, sizeof(g->last_hang));
	if (!READ_ONCE(recovery)) {
		dev_warn(g->dev,
			 "job did not complete (%s): powering the GPU off for recovery\n",
			why);
		g4p_power_off_locked(g);
		return;
	}
	dev_warn(g->dev, "GPU recovery %u (%s)\n", g->recoveries, why);
	if (g->powered && !g->wedged)
		g4p_boot_hang_report(g);	/* once, gated; before the core stops */
	g4p_power_off_locked(g);
	if (g->wedged)
		dev_err(g->dev, "GPU recovery %u failed: the GPU is wedged\n", g->recoveries);
	else
		dev_info(g->dev,
			 "GPU recovery %u done: GPU off, the next job boots the firmware again\n",
			g->recoveries);
}

/*
 * 8.64: for the DRM path. Power up and boot the firmware with the DRM pool
 * mapped, unless a boot that maps it is already running. A boot started through
 * debugfs without the pool is refused (power it off first).
 */
int g4p_ensure_booted_locked(struct g4p *g)
{
	int ret;

	if (!experimental)
		return -EPERM;
	if (g->wedged || g->lost)
		return -EIO;	/* re/GPU-RECOVERY.md: until debugfs recover */
	if (g->boot)
		return g4p_boot_uses_pool(g) ? 0 : -EBUSY;
	ret = g4p_fw_load_locked(g);
	if (!ret)
		ret = g4p_power_on_locked(g);
	if (!ret && !g->have_id)
		ret = -ENODEV;
	if (!ret)
		ret = g4p_boot_start(g);
	g->drm_booted = !ret;
	if (!ret && READ_ONCE(recovery) && !g4p_boot_fw_alive(g)) {
		/*
		 * no alive event (Apple panics here): stop it now instead of at
		 * the idle power-off
		 */
		g->boot_failures++;
		dev_err(g->dev,
			"firmware boot without an alive event (%u in a row)\n",
			g->boot_failures);
		g4p_power_off_locked(g);
		if (!g->wedged && g->boot_failures >= READ_ONCE(max_boot_failures)) {
			g->lost = true;
			dev_err(g->dev,
				"GPU given up after %u failed boots (debugfs recover to retry)\n",
				g->boot_failures);
		}
		return -EIO;
	}
	if (!ret)
		g->boot_failures = 0;
	return ret;
}

/*
 * re/GPU-RECOVERY.md: echo 1 > recover. Wedged: try the Fender stop again; if
 * the core stops now, power off and free as usual. Lost: allow boots again.
 * Otherwise: run a recovery now (a test of the path; jobs in flight are
 * cancelled).
 */
static int g4p_recover_set(void *data, u64 val)
{
	struct g4p *g = data;

	if (val != 1)
		return -EINVAL;
	mutex_lock(&g->lock);
	if (g->wedged) {
		if (g4p_fender_stop(g)) {
			mutex_unlock(&g->lock);
			return -EIO;
		}
		dev_warn(g->dev, "recover: the core stopped now; powering off\n");
		g->wedged = false;
		g4p_power_off_locked(g);
		g4p_drm_cancel_inflight(g, -ECANCELED);
	} else if (g->powered) {
		g4p_recover_locked(g, "debugfs recover");
	}
	g->lost = false;
	g->boot_failures = 0;
	mutex_unlock(&g->lock);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(g4p_recover_fops, NULL, g4p_recover_set, "%llu\n");

/*
 * M5: echo 9 > devctl queues a device-control no-op (types 9..11 only) and
 * waits for the firmware
 */
static int g4p_devctl_set(void *data, u64 val)
{
	struct g4p *g = data;
	int ret;

	if (!experimental)
		return -EPERM;
	mutex_lock(&g->lock);
	ret = g4p_boot_devctl_nop(g, val);
	mutex_unlock(&g->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(g4p_devctl_fops, NULL, g4p_devctl_set, "%llu\n");

/*
 * M5 checkpoints (re/GPU-FIRST-JOB.md 7): echo 1..5 > cl: C1 (empty channel),
 * C2, C3 (empty job), C4 (+ resume stream, PDS), C5 (PDS-only kernel), C6/C7
 * (USC), C8 (job image)
 */
static int g4p_cl_set(void *data, u64 val)
{
	struct g4p *g = data;
	int ret;

	if (!experimental)
		return -EPERM;
	if (val < 1 || val > 8)
		return -EINVAL;
	mutex_lock(&g->lock);
	ret = val == 1 ? g4p_boot_cl_c1(g) : g4p_boot_cl_job(g, val);
	mutex_unlock(&g->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(g4p_cl_fops, NULL, g4p_cl_set, "%llu\n");

/*
 * C8 readback (g4p_boot.c): command, misc, streams and the code-heap window, as
 * host memory
 */
static ssize_t g4p_c8mem_read(struct file *f, char __user *ubuf, size_t len, loff_t *pos)
{
	struct g4p *g = f->private_data;
	void *buf = NULL;
	ssize_t size, ret;

	mutex_lock(&g->lock);
	size = g4p_boot_c8mem(g, &buf);
	mutex_unlock(&g->lock);
	if (size < 0)
		return size;
	ret = simple_read_from_buffer(ubuf, len, pos, buf, size);
	vfree(buf);
	return ret;
}

/*
 * 8.88: C9 graphics harness: any write runs /lib/firmware/agx-g4p-gfx.bin;
 * gfxout reads its READ records
 */
static ssize_t g4p_gfx_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct g4p *g = f->private_data;
	int ret;

	if (!experimental)
		return -EPERM;
	mutex_lock(&g->lock);
	ret = g4p_gfx_run(g);
	mutex_unlock(&g->lock);
	return ret ? ret : len;
}

static ssize_t g4p_gfxout_read(struct file *f, char __user *ubuf, size_t len, loff_t *pos)
{
	struct g4p *g = f->private_data;
	ssize_t ret;

	mutex_lock(&g->lock);
	ret = g4p_gfx_out(g, ubuf, len, pos);
	mutex_unlock(&g->lock);
	return ret;
}

static const struct file_operations g4p_gfx_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = g4p_gfx_write,
};

static const struct file_operations g4p_gfxout_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = g4p_gfxout_read,
};

static const struct file_operations g4p_c8mem_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = g4p_c8mem_read,
	.llseek = default_llseek,
};

/*
 * ------------------------------------------------------------------------------------------------
 */
/* probe: map and parse only, no register access */

static void __iomem *g4p_map(struct platform_device *pdev, const char *name)
{
	return devm_platform_ioremap_resource_byname(pdev, name);
}

/*
 * Project safety rules (re/GPU-RECOVERY.md): never read 0x20e01c300 or the fuse
 * registers, never set "prep" (0x20e023000 [11:8], ps_debug). None of them may
 * be inside a range this driver maps. PMGR registers are only read with 32-bit
 * loads (readl) here.
 */
static const struct { phys_addr_t start, size; const char *what; } g4p_forbidden[] = {
	{ 0x20e01c300, 0x4, "PMGR 0x20e01c300" },
	{ 0x20e02a000, 0x1000, "the fuse registers" },
	{ 0x20e023000, 0x4, "the prep / ps_debug register" },
};

static int g4p_check_ranges(struct platform_device *pdev)
{
	for (unsigned int i = 0; i < pdev->num_resources; i++) {
		const struct resource *r = &pdev->resource[i];

		if (resource_type(r) != IORESOURCE_MEM)
			continue;
		for (unsigned int k = 0; k < ARRAY_SIZE(g4p_forbidden); k++)
			if (r->start < g4p_forbidden[k].start + g4p_forbidden[k].size &&
			    g4p_forbidden[k].start <= r->end)
				return dev_err_probe(&pdev->dev, -EINVAL,
						     "range %pR covers %s: refused\n", r,
					g4p_forbidden[k].what);
	}
	return 0;
}

/*
 * thermal cooling device: state k caps the GPU at Fender state G4P_PERF_MAX - k
 * (k = 0: no cap)
 */
static int g4p_cool_get_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = G4P_PERF_MAX - 1;
	return 0;
}

static int g4p_cool_get_cur(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct g4p *g = cdev->devdata;

	*state = G4P_PERF_MAX - (READ_ONCE(g->perf_cap) ?: G4P_PERF_MAX);
	return 0;
}

static int g4p_cool_set_cur(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct g4p *g = cdev->devdata;
	int ret = 0;
	u32 want;

	if (state > G4P_PERF_MAX - 1)
		return -EINVAL;
	mutex_lock(&g->lock);
	WRITE_ONCE(g->perf_cap, G4P_PERF_MAX - state);
	want = g4p_perf_target(g);
	/*
	 * GPC boot: the firmware's DVFS owns the perf state; the cap goes to it
	 * as CLTMPerfMax. Otherwise a running core changes state at once (the
	 * same request as the wake's); an off one at its next wake.
	 */
	if (g->gpc && g->boot) {
		g4p_boot_perf_limit(g, want);
	} else if (g->powered && !g->wedged && want != g->perf_cur) {
		ret = g4p_fender_perf(g, FNDR_PERF_CTL_BUSY | want);
		if (ret)
			dev_warn(g->dev, "Fender: perf state %u not acknowledged\n", want);
		else
			g->perf_cur = want;
	}
	mutex_unlock(&g->lock);
	return ret;
}

static const struct thermal_cooling_device_ops g4p_cool_ops = {
	.get_max_state = g4p_cool_get_max,
	.get_cur_state = g4p_cool_get_cur,
	.set_cur_state = g4p_cool_set_cur,
};

static int g4p_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct g4p *g;
	int ret;

	ret = g4p_check_ranges(pdev);
	if (ret)
		return ret;
	g = g4p_drm_alloc(dev);
	if (IS_ERR(g))
		return PTR_ERR(g);
	g->dev = dev;
	mutex_init(&g->lock);

	g->rgx = g4p_map(pdev, "rgx");
	g->fender = g4p_map(pdev, "fender");
	g->bridge10 = g4p_map(pdev, "bridge10");
	g->bridge11 = g4p_map(pdev, "bridge11");
	if (IS_ERR(g->rgx) || IS_ERR(g->fender) || IS_ERR(g->bridge10) || IS_ERR(g->bridge11))
		return dev_err_probe(dev, -ENODEV, "missing register range\n");
	/*
	 * inside the PMGR block, which the PMGR drivers own: map without
	 * claiming it
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "misc-acg");
	if (res) {
		g->misc_acg = devm_ioremap(dev, res->start, resource_size(res));
		if (!g->misc_acg)
			return -ENOMEM;
	}
	/*
	 * optional (re/GPU-RECOVERY.md): PMGR PLL5 control, 0x20e005004, one
	 * word; gates diagnostic RGX reads
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "gpu-pll");
	if (res) {
		if (resource_size(res) != 4)
			return dev_err_probe(dev, -EINVAL, "gpu-pll range must be one word\n");
		g->gpu_pll = devm_ioremap(dev, res->start, 4);
		if (!g->gpu_pll)
			return -ENOMEM;
	}

	ret = of_property_read_u32_array(dev->of_node, "apple,bridge10-settings",
					 g->bridge10_cfg, 2);
	if (!ret)
		ret = of_property_read_u32_array(dev->of_node,
						 "apple,bridge11-settings",
						 g->bridge11_cfg,
						 G4P_BRIDGE11_WORDS);
	if (ret)
		return dev_err_probe(dev, ret, "missing bridge settings\n");
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "bridge10");
	if (g->bridge10_cfg[0] & 3 || g->bridge10_cfg[0] >= resource_size(res))
		return dev_err_probe(dev, -EINVAL, "bad bridge10 offset\n");

	/*
	 * no IOMMU in front of the GPU (re/GPU-META-BOOT.md 5): its MMU walks
	 * 40-bit physical addresses
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;

	init_waitqueue_head(&g->irq_wq);
	g->irq = platform_get_irq_optional(pdev, 0);
	if (g->irq == -ENXIO && fw_irq)
		g->irq = g4p_irq_from_param(dev, fw_irq);
	if (g->irq >= 0) {
		ret = devm_request_irq(dev, g->irq, g4p_irq, IRQF_NO_AUTOEN, dev_name(dev), g);
		if (ret)
			return dev_err_probe(dev, ret, "irq\n");
	} else if (g->irq != -ENXIO) {
		return dev_err_probe(dev, g->irq, "irq\n");
	}

	/*
	 * GPC boot's interrupt: DT interrupt 1 and reg "aic-sw" (the SW_CLR
	 * word), or the sw_irq bring-up fallback
	 */
	g->sw_irq = platform_get_irq_optional(pdev, 1);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aic-sw");
	if (g->sw_irq == -ENXIO && sw_irq) {
		struct device_node *aic = of_find_compatible_node(NULL, NULL, "apple,aic");
		struct resource ar;

		g->sw_irq = g4p_irq_from_param(dev, sw_irq);
		if (aic && !of_address_to_resource(aic, 0, &ar) && !res)
			g->aic_sw_clr = devm_ioremap(dev, ar.start + 0x4080 + 4 * (sw_irq / 32), 4);
		of_node_put(aic);
	}
	/* inside the AIC's range, which the irqchip owns: map, do not claim */
	if (res && resource_size(res) == 4)
		g->aic_sw_clr = devm_ioremap(dev, res->start, 4);
	if (g->sw_irq >= 0 && g->aic_sw_clr) {
		ret = devm_request_irq(dev, g->sw_irq, g4p_sw_irq_handler,
				       IRQF_NO_AUTOEN, "apple-g4p-fw", g);
		if (ret)
			return dev_err_probe(dev, ret, "software irq\n");
	} else {
		g->sw_irq = -ENXIO;
	}

	platform_set_drvdata(pdev, g);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	g->debugfs = debugfs_create_dir("apple-g4p", NULL);
	debugfs_create_file("power", 0600, g->debugfs, g, &g4p_power_fops);
	debugfs_create_file("status", 0400, g->debugfs, g, &g4p_status_fops);
	debugfs_create_file("firmware", 0400, g->debugfs, g, &g4p_firmware_fops);
	debugfs_create_file("boot", 0200, g->debugfs, g, &g4p_boot_fops);
	debugfs_create_file("devctl", 0200, g->debugfs, g, &g4p_devctl_fops);
	debugfs_create_file("cl", 0200, g->debugfs, g, &g4p_cl_fops);
	debugfs_create_file("c8mem", 0400, g->debugfs, g, &g4p_c8mem_fops);
	debugfs_create_file("gfx", 0200, g->debugfs, g, &g4p_gfx_fops);
	debugfs_create_file("gfxout", 0400, g->debugfs, g, &g4p_gfxout_fops);
	debugfs_create_file("recover", 0200, g->debugfs, g, &g4p_recover_fops);
	if (of_property_present(dev->of_node, "#cooling-cells")) {
		struct thermal_cooling_device *cdev;

		cdev = devm_thermal_of_cooling_device_register(dev, 0, "apple-g4p",
							       g, &g4p_cool_ops);
		if (IS_ERR(cdev))
			dev_warn(dev, "GPU is not a cooling device: %pe\n", cdev);
	}
	g4p_cpu_boost_init(g);
	ret = g4p_drm_register(g);
	if (ret)
		dev_warn(dev, "DRM device not registered: %d\n", ret);
	dev_info(dev, "bound; GPU left off (power-up: experimental=1, debugfs apple-g4p/power)\n");
	return 0;
}

static void g4p_remove(struct platform_device *pdev)
{
	struct g4p *g = platform_get_drvdata(pdev);

	g4p_drm_unregister(g);
	g4p_cpu_boost_fini(g);
	debugfs_remove_recursive(g->debugfs);
	mutex_lock(&g->lock);
	g4p_power_off_locked(g);
	if (g->wedged)	/* its memory stays (the core may still use it): leaked until a reboot */
		dev_err(g->dev, "unbound with the GPU wedged: its memory is left allocated\n");
	g4p_drm_pool_free(g);
	vfree(g->fw_image);
	g4p_fw_release(&g->fw);
	mutex_unlock(&g->lock);
}

static const struct of_device_id g4p_of_match[] = {
	{ .compatible = "apple,t7000-g4p" },
	{ }
};
MODULE_DEVICE_TABLE(of, g4p_of_match);

static struct platform_driver g4p_driver = {
	.probe = g4p_probe,
	.remove = g4p_remove,
	.driver = {
		.name = "apple-g4p",
		.of_match_table = g4p_of_match,
	},
};
module_platform_driver(g4p_driver);

MODULE_DESCRIPTION("Apple A8 GPU (G4P) power layer and core ID (bring-up)");
MODULE_LICENSE("Dual MIT/GPL");

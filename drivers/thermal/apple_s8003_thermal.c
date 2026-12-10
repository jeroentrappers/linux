// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S8003 (A9) on-die temperature sensors.
 *
 * The register interface follows iOS's AppleT700XTempSensor ("tempsensor,
 * s8000"): AppleT700XTempSensor_start at 0xfffffff005f1a424 and
 * AppleT700XTempSensor_readQ6 at 0xfffffff005f1b938 in the J71t 20H350
 * kernelcache. The hardware converts with the calibration the boot chain
 * programs; this driver never writes the trim parameters or CTL1/CTL2.
 *
 * Each sensor accumulates samples between a "start" (CTL0 set, bit 3) and a
 * "freeze" (CTL0 clear, bit 3). A read freezes the accumulator, reads the
 * result word (BK: bit 31 valid, signed Q6 degrees Celsius in the low bits)
 * and the sample count, and starts the next interval, as iOS's timer
 * callback does.
 *
 * Each sensor also compares its reading with four alarm thresholds, in
 * whole degrees Celsius. Status bits 8-11 show "at or above alarm N" live;
 * while CTL0 bit 24 is set, reaching alarm 0 latches status bit 24 (write
 * one to clear) and raises the sensor's interrupt. iOS's setAlarm
 * (0xfffffff005c7e710) and its interrupt handler (0xfffffff005c83624) use
 * alarm 0 to wake the die-temperature loop; here it is the thermal zone's
 * upper trip, so a zone reacts at once instead of at its next poll.
 *
 * Two SoCHOT blocks back the sensors up in hardware: sochot0 in the PMGR
 * ("PMGR sochot", its own page) and sochot1 in the CPU complex ("ACC
 * sochot", in the TCC page). iOS's AppleSocHot (AppleSocHot::start at
 * 0xfffffff005c87c44, its interrupt handler at 0xfffffff005c88cdc in the
 * N71m 15.8.8 kernelcache) programs their trip temperatures and assert
 * counts and panics when sochot0 interrupts. The boot chain leaves both
 * unarmed. Like iOS, this driver arms sochot1 at 120 and 125 C, the ADT
 * values; sochot0 gets no trip from iOS either, and stays as it is. Its
 * interrupt is logged and, if asked for, starts an emergency shutdown.
 */

#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define S8003_CTL0_ENABLE	BIT(0)
#define S8003_CTL0_ACCUMULATE	BIT(3)
#define S8003_BK_VALID		BIT(31)
#define S8003_COUNT_OVERFLOW	BIT(31)
#define S8003_CTL0_ALARM0_IRQ	BIT(24)
#define S8003_STATUS_ALARM0	BIT(24)
#define S8003_ALARM_OFF		127
#define S8003_ALARM_MAX		126
/* Shorter intervals may not have accumulated a sample yet. */
#define S8003_MIN_INTERVAL_MS	100

enum s8003_page {
	S8003_PAGE_SOC,		/* PMGR sensors */
	S8003_PAGE_TCC,		/* ACC sensors and sochot1 */
	S8003_PAGE_SOCHOT,	/* PMGR sochot0, optional */
	S8003_PAGES,
};

static bool sochot_shutdown;
module_param(sochot_shutdown, bool, 0644);
MODULE_PARM_DESC(sochot_shutdown,
		 "Start an emergency shutdown when the PMGR SoCHOT interrupts");

static bool sochot_arm = true;
module_param(sochot_arm, bool, 0444);
MODULE_PARM_DESC(sochot_arm, "Arm the CPU complex SoCHOT at 120/125 C (default: on)");

/* The ADT sochot1 values, as AppleSocHot::start writes them */
#define S8003_SOCHOT_TRIP0	120
#define S8003_SOCHOT_TRIP1	125
#define S8003_SOCHOT_ASSERT	0x124f80	/* 50 ms at 24 MHz */
#define S8003_SOCHOT_FAILSAFE	0xc3f

static const char * const s8003_names[] = {
	"soc0", "soc1", "soc2", "tcc0", "tcc1", "tcc2",
};

/**
 * struct s8003_sensor_desc - one sensor channel
 * @page: register page
 * @ctl_set: CTL0 set register
 * @ctl_clear: CTL0 clear register
 * @bk: result register
 * @count: accumulated sample count
 * @sign_bit: sign bit of the Q6 value (14 for sensor-accuracy 2, else 15)
 */
struct s8003_sensor_desc {
	enum s8003_page page;
	u16 ctl_set;
	u16 ctl_clear;
	u16 bk;
	u16 count;
	u8 sign_bit;
};

/*
 * Sensor IDs are the hardware channels: SOC0..SOC2, then TCC0..TCC2.
 * Only SOC0, SOC1 and TCC2 have been checked against live readings on
 * J71t; the other three are not exposed until their mapping is.
 */
static const struct s8003_sensor_desc s8003_sensors[] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x018, 0x024, 14 },
	[1] = { S8003_PAGE_SOC, 0x100, 0x104, 0x118, 0x124, 14 },
	[5] = { S8003_PAGE_TCC, 0x200, 0x468, 0x220, 0x238, 15 },
};

/**
 * struct s8003_alarm_desc - status and alarm registers of a sensor channel
 * @page: register page
 * @ctl: CTL0 (read through its set alias)
 * @status: status; bits 24 and 25 latch alarm 0 and 1 (write one to clear)
 * @alarm: alarm thresholds, whole degrees Celsius (127 disables)
 *
 * The offsets are the ADT sensor-offset-* values.
 */
struct s8003_alarm_desc {
	enum s8003_page page;
	u16 ctl;
	u16 status;
	u16 alarm[4];
};

static const struct s8003_alarm_desc s8003_alarms[] = {
	{ S8003_PAGE_SOC, 0x000, 0x010, { 0x034, 0x038, 0x03c, 0x040 } },
	{ S8003_PAGE_SOC, 0x100, 0x110, { 0x134, 0x138, 0x13c, 0x140 } },
	{ S8003_PAGE_SOC, 0x200, 0x210, { 0x234, 0x238, 0x23c, 0x240 } },
	{ S8003_PAGE_TCC, 0x000, 0x400, { 0x410, 0x418, 0x420, 0x428 } },
	{ S8003_PAGE_TCC, 0x040, 0x430, { 0x440, 0x448, 0x450, 0x458 } },
	{ S8003_PAGE_TCC, 0x200, 0x460, { 0x470, 0x478, 0x480, 0x488 } },
};

/**
 * struct s8003_sochot_desc - one SoCHOT block, from the ADT sochot0/1 nodes
 * @name: ADT location-name
 * @page: register page
 * @ctl: sochot_ctl (iOS ORs in failsafe_ctrl, its interrupt handler bit 24)
 * @trip: trip_temp_0/1, whole degrees Celsius; 0 if the ADT has none
 * @assert_count: assert_count_0/1
 * @deassert_count: deassert_count_0/1
 */
struct s8003_sochot_desc {
	const char *name;
	enum s8003_page page;
	u16 ctl;
	u16 trip[2];
	u16 assert_count[2];
	u16 deassert_count[2];
};

static const struct s8003_sochot_desc s8003_sochots[] = {
	{ "pmgr", S8003_PAGE_SOCHOT, 0x00, { 0, 0 }, { 0x20, 0x28 },
	  { 0x24, 0x2c } },
	{ "acc", S8003_PAGE_TCC, 0x80, { 0x90, 0x98 }, { 0xa0, 0xa8 },
	  { 0xb0, 0xb8 } },
};

struct s8003_thermal;

struct s8003_sensor {
	struct s8003_thermal *priv;
	const struct s8003_sensor_desc *desc;
	const struct s8003_alarm_desc *alarm;
	struct thermal_zone_device *tz;
	int irq;		/* alarm interrupt, 0 if none */
	struct mutex lock;	/* serializes freeze, read and restart */
	unsigned long sampled;	/* jiffies of the last valid sample */
	int temp;		/* millidegrees Celsius */
	bool valid;
};

struct s8003_thermal {
	struct device *dev;
	void __iomem *page[S8003_PAGES];
	struct s8003_sensor sensor[ARRAY_SIZE(s8003_sensors)];
};

static int s8003_sample(struct s8003_sensor *s)
{
	const struct s8003_sensor_desc *d = s->desc;
	void __iomem *base = s->priv->page[d->page];
	u32 ctl, bk, count;
	int temp;

	writel(S8003_CTL0_ACCUMULATE, base + d->ctl_clear);
	ctl = readl(base + d->ctl_set);
	bk = readl(base + d->bk);
	count = readl(base + d->count);
	writel(S8003_CTL0_ACCUMULATE, base + d->ctl_set);

	if (!(ctl & S8003_CTL0_ENABLE) || !(bk & S8003_BK_VALID) ||
	    !count || (count & S8003_COUNT_OVERFLOW))
		return -EAGAIN;

	temp = sign_extend32(bk, d->sign_bit) * 1000 / 64;
	/* Reject impossible codes; iOS substitutes 30 C instead. */
	if (temp < -40000 || temp > 150000)
		return -ERANGE;

	s->temp = temp;
	s->sampled = jiffies;
	s->valid = true;
	return 0;
}

static int s8003_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct s8003_sensor *s = thermal_zone_device_priv(tz);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->valid ||
	    time_after_eq(jiffies, s->sampled +
			  msecs_to_jiffies(S8003_MIN_INTERVAL_MS)))
		ret = s8003_sample(s);
	/* A too-short interval keeps the previous sample if there is one. */
	if (ret == -EAGAIN && s->valid &&
	    time_before(jiffies, s->sampled +
			2 * msecs_to_jiffies(S8003_MIN_INTERVAL_MS)))
		ret = 0;
	if (!ret)
		*temp = s->temp;
	mutex_unlock(&s->lock);

	return ret;
}

/*
 * Alarm 0 follows the upper trip. There is no lower one: cooling down is
 * left to the zone's polling. The interrupt is disabled when it fires and
 * enabled again here only, when the thermal core moves the trips, so a
 * reading that hovers at the threshold cannot storm.
 */
static int s8003_set_trips(struct thermal_zone_device *tz, int low, int high)
{
	struct s8003_sensor *s = thermal_zone_device_priv(tz);
	void __iomem *base = s->priv->page[s->desc->page];
	u32 alarm = S8003_ALARM_OFF;

	if (!s->irq)
		return 0;

	writel(S8003_CTL0_ALARM0_IRQ, base + s->desc->ctl_clear);
	if (high != INT_MAX)
		alarm = clamp(DIV_ROUND_UP(high, 1000), 1, S8003_ALARM_MAX);
	writel(alarm, base + s->alarm->alarm[0]);
	writel(S8003_STATUS_ALARM0, base + s->alarm->status);
	if (alarm != S8003_ALARM_OFF)
		writel(S8003_CTL0_ALARM0_IRQ, base + s->desc->ctl_set);

	return 0;
}

static const struct thermal_zone_device_ops s8003_thermal_ops = {
	.get_temp = s8003_get_temp,
	.set_trips = s8003_set_trips,
};

static irqreturn_t s8003_alarm_irq(int irq, void *data)
{
	struct s8003_sensor *s = data;
	void __iomem *base = s->priv->page[s->desc->page];

	if (!(readl(base + s->alarm->status) & S8003_STATUS_ALARM0))
		return IRQ_NONE;

	writel(S8003_CTL0_ALARM0_IRQ, base + s->desc->ctl_clear);
	writel(S8003_STATUS_ALARM0, base + s->alarm->status);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t s8003_alarm_thread(int irq, void *data)
{
	struct s8003_sensor *s = data;
	struct thermal_zone_device *tz = READ_ONCE(s->tz);

	if (tz)
		thermal_zone_device_update(tz, THERMAL_TRIP_VIOLATED);

	return IRQ_HANDLED;
}

static void s8003_alarm_off(struct s8003_sensor *s)
{
	void __iomem *base = s->priv->page[s->desc->page];

	writel(S8003_CTL0_ALARM0_IRQ, base + s->desc->ctl_clear);
	writel(S8003_ALARM_OFF, base + s->alarm->alarm[0]);
	writel(S8003_STATUS_ALARM0, base + s->alarm->status);
}

static void s8003_alarm_remove(void *data)
{
	struct s8003_sensor *s = data;

	s8003_alarm_off(s);
	if (s->irq)
		synchronize_irq(s->irq);
	WRITE_ONCE(s->tz, NULL);
}

static int s8003_alarm_init(struct platform_device *pdev, struct s8003_sensor *s,
			    unsigned int i)
{
	struct device *dev = &pdev->dev;
	const char *name;
	int irq, ret;

	s->alarm = &s8003_alarms[i];
	s8003_alarm_off(s);

	irq = platform_get_irq_byname_optional(pdev, s8003_names[i]);
	if (irq == -ENXIO)
		return 0;
	if (irq < 0)
		return irq;

	name = devm_kasprintf(dev, GFP_KERNEL, "s8003-%s", s8003_names[i]);
	if (!name)
		return -ENOMEM;

	ret = devm_request_threaded_irq(dev, irq, s8003_alarm_irq,
					s8003_alarm_thread, IRQF_ONESHOT, name, s);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the %s alarm IRQ\n",
				     s8003_names[i]);
	s->irq = irq;

	return 0;
}

static void s8003_show_sochot(struct seq_file *m, struct s8003_thermal *priv,
			      const struct s8003_sochot_desc *d)
{
	void __iomem *base = priv->page[d->page];
	unsigned int i;

	if (!base) {
		seq_printf(m, "sochot-%s: not mapped\n", d->name);
		return;
	}

	seq_printf(m, "sochot-%s: ctl %08x", d->name, readl(base + d->ctl));
	for (i = 0; i < 2; i++) {
		if (d->trip[i])
			seq_printf(m, " trip%u %08x", i,
				   readl(base + d->trip[i]));
		seq_printf(m, " assert%u %08x deassert%u %08x", i,
			   readl(base + d->assert_count[i]), i,
			   readl(base + d->deassert_count[i]));
	}
	seq_putc(m, '\n');
}

static int s8003_regs_show(struct seq_file *m, void *data)
{
	struct s8003_thermal *priv = m->private;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(s8003_alarms); i++) {
		const struct s8003_alarm_desc *d = &s8003_alarms[i];
		void __iomem *base = priv->page[d->page];

		seq_printf(m, "%s: ctl0 %08x status %08x alarm", s8003_names[i],
			   readl(base + d->ctl), readl(base + d->status));
		for (j = 0; j < ARRAY_SIZE(d->alarm); j++)
			seq_printf(m, " %u", readl(base + d->alarm[j]));
		seq_putc(m, '\n');
	}

	for (i = 0; i < ARRAY_SIZE(s8003_sochots); i++)
		s8003_show_sochot(m, priv, &s8003_sochots[i]);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s8003_regs);

static void s8003_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void s8003_debugfs_init(struct s8003_thermal *priv)
{
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(priv->dev), NULL);
	debugfs_create_file("regs", 0400, dir, priv, &s8003_regs_fops);
	if (devm_add_action_or_reset(priv->dev, s8003_debugfs_remove, dir))
		dev_warn(priv->dev, "failed to register debugfs cleanup\n");
}

/*
 * The PMGR SoCHOT has asserted: the hardware is already mitigating, and
 * iOS panics here. The interrupt is not acknowledged (that needs a write
 * to sochot_ctl), so it is disabled after the first report.
 */
static irqreturn_t s8003_sochot_irq(int irq, void *data)
{
	struct s8003_thermal *priv = data;
	const struct s8003_sochot_desc *d = &s8003_sochots[0];

	disable_irq_nosync(irq);
	dev_crit(priv->dev, "PMGR SoCHOT asserted (ctl %08x, acc ctl %08x)\n",
		 readl(priv->page[d->page] + d->ctl),
		 readl(priv->page[S8003_PAGE_TCC] + s8003_sochots[1].ctl));
	if (sochot_shutdown)
		hw_protection_trigger("SoC hot", 5000);

	return IRQ_HANDLED;
}

static int s8003_sochot_init(struct platform_device *pdev,
			     struct s8003_thermal *priv)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	int irq, ret;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sochot");
	if (!res)
		return 0;

	priv->page[S8003_PAGE_SOCHOT] = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->page[S8003_PAGE_SOCHOT]))
		return PTR_ERR(priv->page[S8003_PAGE_SOCHOT]);

	irq = platform_get_irq_byname_optional(pdev, "sochot");
	if (irq == -ENXIO)
		return 0;
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, s8003_sochot_irq, 0, "s8003-sochot",
			       priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request SoCHOT IRQ\n");

	return 0;
}

/* Arm sochot1 as AppleSocHot::start does: trips, assert counts, then the enables. */
static void s8003_sochot_arm(struct s8003_thermal *priv)
{
	const struct s8003_sochot_desc *d = &s8003_sochots[1];
	void __iomem *base = priv->page[d->page];
	unsigned int i;

	writel(S8003_SOCHOT_TRIP0, base + d->trip[0]);
	writel(S8003_SOCHOT_TRIP1, base + d->trip[1]);
	for (i = 0; i < 2; i++)
		writel(readl(base + d->assert_count[i]) | S8003_SOCHOT_ASSERT,
		       base + d->assert_count[i]);
	writel(readl(base + d->ctl) | S8003_SOCHOT_FAILSAFE, base + d->ctl);

	dev_info(priv->dev, "CPU complex SoCHOT armed at %u/%u C\n",
		 S8003_SOCHOT_TRIP0, S8003_SOCHOT_TRIP1);
}

static int s8003_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s8003_thermal *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	priv->page[S8003_PAGE_SOC] = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(priv->page[S8003_PAGE_SOC]))
		return PTR_ERR(priv->page[S8003_PAGE_SOC]);
	priv->page[S8003_PAGE_TCC] = devm_platform_ioremap_resource_byname(pdev, "tcc");
	if (IS_ERR(priv->page[S8003_PAGE_TCC]))
		return PTR_ERR(priv->page[S8003_PAGE_TCC]);

	for (i = 0; i < ARRAY_SIZE(s8003_sensors); i++) {
		const struct s8003_sensor_desc *d = &s8003_sensors[i];
		struct s8003_sensor *s = &priv->sensor[i];
		struct thermal_zone_device *tz;

		if (!d->bk)
			continue;

		s->priv = priv;
		s->desc = d;
		ret = devm_mutex_init(dev, &s->lock);
		if (ret)
			return ret;

		/* Enable conversion and start accumulating, as iOS does. */
		writel(S8003_CTL0_ENABLE | S8003_CTL0_ACCUMULATE,
		       priv->page[d->page] + d->ctl_set);

		ret = s8003_alarm_init(pdev, s, i);
		if (ret)
			return ret;

		tz = devm_thermal_of_zone_register(dev, i, s, &s8003_thermal_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
		}
		WRITE_ONCE(s->tz, tz);
		ret = devm_add_action_or_reset(dev, s8003_alarm_remove, s);
		if (ret)
			return ret;

		ret = devm_thermal_add_hwmon_sysfs(dev, tz);
		if (ret)
			dev_warn(dev, "failed to add hwmon for sensor %u: %d\n",
				 i, ret);
	}

	ret = s8003_sochot_init(pdev, priv);
	if (ret)
		return ret;

	if (sochot_arm)
		s8003_sochot_arm(priv);

	s8003_debugfs_init(priv);

	return 0;
}

static const struct of_device_id s8003_thermal_of_match[] = {
	{ .compatible = "apple,s8003-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, s8003_thermal_of_match);

static struct platform_driver s8003_thermal_driver = {
	.probe = s8003_thermal_probe,
	.driver = {
		.name = "apple-s8003-thermal",
		.of_match_table = s8003_thermal_of_match,
	},
};
module_platform_driver(s8003_thermal_driver);

MODULE_DESCRIPTION("Apple S8003 on-die temperature sensors");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");

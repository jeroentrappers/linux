// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple T7000 (A8) on-die temperature sensors.
 *
 * The register interface is iOS's AppleT700XTempSensor ("tempsensor,t7000"),
 * the same family as the S8003 driver (apple_s8003_thermal.c, Berkay
 * Kösebay); the per-sensor offsets come from the iPhone 6 device tree.
 * The hardware converts with the calibration the boot chain programs: this
 * driver never writes the trim parameters, CTL1/CTL2, the alarm registers or
 * the SoCHOT thresholds, and it never sets the enable bit itself (a sensor
 * the boot chain left disabled is skipped).
 *
 * Each sensor accumulates samples between a "start" (CTL0 set, bit 3) and a
 * "freeze" (CTL0 clear, bit 3). A read freezes the accumulator, reads the
 * result word (BK: bit 31 valid, signed Q6 degrees Celsius in the low bits)
 * and the sample count, and starts the next interval, as iOS's timer
 * callback does. Only 32-bit accesses are made.
 *
 * Sensors 0 and 1 are the PMGR "SOC Die Temp" sensors (page "soc"); sensor 2
 * is TCC sensor 2 (page "tcc", optional: without it sensor 2 is not
 * registered).
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define T7000_CTL0_ENABLE	BIT(0)
#define T7000_CTL0_ACCUMULATE	BIT(3)
#define T7000_BK_VALID		BIT(31)
#define T7000_COUNT_OVERFLOW	BIT(31)
/* Shorter intervals may not have accumulated a sample yet (about 400 a second). */
#define T7000_MIN_INTERVAL_MS	100

enum t7000_page {
	T7000_PAGE_SOC,
	T7000_PAGE_TCC,
	T7000_PAGES,
};

/**
 * struct t7000_sensor_desc - one sensor channel
 * @page: register page
 * @ctl_set: CTL0 set register
 * @ctl_clear: CTL0 clear register
 * @bk: result register
 * @count: accumulated sample count
 * @sign_bit: sign bit of the Q6 value (14 for sensor-accuracy 2, else 15)
 */
struct t7000_sensor_desc {
	enum t7000_page page;
	u16 ctl_set;
	u16 ctl_clear;
	u16 bk;
	u16 count;
	u8 sign_bit;
};

/* From the iPhone 6 ADT: tempsensor0 / 1 (accuracy 2), tempsensor4 = TCC2 (accuracy 1). */
static const struct t7000_sensor_desc t7000_sensors[] = {
	[0] = { T7000_PAGE_SOC, 0x000, 0x004, 0x018, 0x024, 14 },
	[1] = { T7000_PAGE_SOC, 0x044, 0x048, 0x05c, 0x068, 14 },
	[2] = { T7000_PAGE_TCC, 0x200, 0x468, 0x220, 0x238, 15 },
};

struct t7000_thermal;

struct t7000_sensor {
	struct t7000_thermal *priv;
	const struct t7000_sensor_desc *desc;
	struct mutex lock;	/* serializes freeze, read and restart */
	unsigned long sampled;	/* jiffies of the last valid sample */
	int temp;		/* millidegrees Celsius */
	bool valid;
};

struct t7000_thermal {
	void __iomem *page[T7000_PAGES];
	struct t7000_sensor sensor[ARRAY_SIZE(t7000_sensors)];
};

static int t7000_sample(struct t7000_sensor *s)
{
	const struct t7000_sensor_desc *d = s->desc;
	void __iomem *base = s->priv->page[d->page];
	u32 ctl, bk, count;
	int temp;

	writel(T7000_CTL0_ACCUMULATE, base + d->ctl_clear);
	ctl = readl(base + d->ctl_set);
	bk = readl(base + d->bk);
	count = readl(base + d->count);
	writel(T7000_CTL0_ACCUMULATE, base + d->ctl_set);

	if (!(ctl & T7000_CTL0_ENABLE) || !(bk & T7000_BK_VALID) ||
	    !count || (count & T7000_COUNT_OVERFLOW))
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

static int t7000_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct t7000_sensor *s = thermal_zone_device_priv(tz);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->valid ||
	    time_after_eq(jiffies, s->sampled +
			  msecs_to_jiffies(T7000_MIN_INTERVAL_MS)))
		ret = t7000_sample(s);
	/* A too-short interval keeps the previous sample if there is one. */
	if (ret == -EAGAIN && s->valid &&
	    time_before(jiffies, s->sampled +
			2 * msecs_to_jiffies(T7000_MIN_INTERVAL_MS)))
		ret = 0;
	if (!ret)
		*temp = s->temp;
	mutex_unlock(&s->lock);

	return ret;
}

static const struct thermal_zone_device_ops t7000_thermal_ops = {
	.get_temp = t7000_get_temp,
};

static int t7000_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t7000_thermal *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->page[T7000_PAGE_SOC] = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(priv->page[T7000_PAGE_SOC]))
		return PTR_ERR(priv->page[T7000_PAGE_SOC]);
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "tcc")) {
		priv->page[T7000_PAGE_TCC] = devm_platform_ioremap_resource_byname(pdev, "tcc");
		if (IS_ERR(priv->page[T7000_PAGE_TCC]))
			return PTR_ERR(priv->page[T7000_PAGE_TCC]);
	}

	for (i = 0; i < ARRAY_SIZE(t7000_sensors); i++) {
		const struct t7000_sensor_desc *d = &t7000_sensors[i];
		struct t7000_sensor *s = &priv->sensor[i];
		void __iomem *base = priv->page[d->page];
		struct thermal_zone_device *tz;

		if (!base)
			continue;
		if (!(readl(base + d->ctl_set) & T7000_CTL0_ENABLE)) {
			dev_info(dev, "sensor %u not enabled by the boot chain\n", i);
			continue;
		}

		s->priv = priv;
		s->desc = d;
		ret = devm_mutex_init(dev, &s->lock);
		if (ret)
			return ret;

		/* Start accumulating, as iOS does. */
		writel(T7000_CTL0_ACCUMULATE, base + d->ctl_set);

		tz = devm_thermal_of_zone_register(dev, i, s, &t7000_thermal_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
		}

		ret = devm_thermal_add_hwmon_sysfs(dev, tz);
		if (ret)
			dev_warn(dev, "failed to add hwmon for sensor %u: %d\n",
				 i, ret);
	}

	return 0;
}

static const struct of_device_id t7000_thermal_of_match[] = {
	{ .compatible = "apple,t7000-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, t7000_thermal_of_match);

static struct platform_driver t7000_thermal_driver = {
	.probe = t7000_thermal_probe,
	.driver = {
		.name = "apple-t7000-thermal",
		.of_match_table = t7000_thermal_of_match,
	},
};
module_platform_driver(t7000_thermal_driver);

MODULE_DESCRIPTION("Apple T7000 on-die temperature sensors");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* H918 USBC04: basic Type-C DRP, legacy DWC3 extcon, 5V source.
 * LG anx7688_core.c/mi1.h hardware reference; no PD contracts or EEPROM writes.
 */
#include <linux/bitops.h>
#include <linux/extcon-provider.h>
#include <linux/extcon.h>
#include <linux/interrupt.h>
#include <linux/usb/typec.h>
#include <linux/workqueue.h>
#include <linux/pm.h>
#include <linux/delay.h>
#include <linux/string.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

struct h918_anx {
	struct i2c_client *client;
	struct gpio_desc *enable, *reset, *cdet, *alert;
	struct regulator *avdd10, *avdd33;
	struct mutex lock, control;
	bool on10, on33;
	struct regulator *vbus;
	struct gpio_desc *vconn;
	struct extcon_dev *extcon;
	struct typec_port *port;
	struct typec_partner *partner;
	struct delayed_work work;
	int mode, attached, orient, candidate, stable, lost_rd;
	int cdet_irq, alert_irq;
	int policy, last_intf, last_cdet, last_cc, fresh_cc;
	int candidate_orient;
	unsigned long stable_since, detach_since;
	unsigned int source_debounce_ms, source_attempts;
	int vbus_delay;
	bool source_attempted, source_failed, detach_pending, irq_unmask;
	bool rearm_on_detach, link_seen;
	bool boost, host, vconn_allowed, fault, vconn_on;
	unsigned int events, errors;
	int intf, cc, analog, rd, rp, irq, ext;
	bool stopping;
};

static int anx_off(struct h918_anx *a)
{
	int ret = 0, err;

	gpiod_set_value_cansleep(a->enable, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(a->reset, 1);
	usleep_range(2000, 3000);
	if (a->on33) {
		err = regulator_disable(a->avdd33);
		if (!err)
			a->on33 = false;
		else
			ret = err;
	}
	if (a->on10 && !a->on33) {
		err = regulator_disable(a->avdd10);
		if (!err)
			a->on10 = false;
		else if (!ret)
			ret = err;
	}
	return ret;
}

static int anx_on(struct h918_anx *a)
{
	int ret;

	if (a->on10 || a->on33)
		return -EBUSY;
	/* LG's failed-boot recovery uses a 100 ms power/reset-off interval.
	 * Also enforce it for a rapid sysfs stop/start. */
	msleep(150);
	ret = regulator_enable(a->avdd10);
	if (ret)
		return ret;
	a->on10 = true;
	ret = regulator_enable(a->avdd33);
	if (ret)
		return ret;
	a->on33 = true;
	msleep(10);
	gpiod_set_value_cansleep(a->enable, 1);
	msleep(10);
	gpiod_set_value_cansleep(a->reset, 0);
	msleep(10);
	return 0;
}


static const unsigned int h918_cables[] = { EXTCON_USB, EXTCON_USB_HOST, EXTCON_NONE };

static int anx_write(struct h918_anx *a, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(a->client, reg, val);
	if (ret < 0)
		dev_err(&a->client->dev, "USBC04 write %02x=%02x failed %d\n", reg, val, ret);
	return ret;
}
static int anx_mask(struct h918_anx *a, u8 reg, u8 mask, u8 val)
{
	int ret = i2c_smbus_read_byte_data(a->client, reg);
	return ret < 0 ? ret : anx_write(a, reg, (ret & ~mask) | (val & mask));
}

/* Profiles: 0 = untouched FW defaults (USBC03A hardware baseline),
 * 1 = reproduce USBC04 policy for observation only, 2 = LG timing/masks
 * without forcing Try.SNK or Safe0V. No profile enables AUTO_PD. */
static void anx_policy_dump(struct h918_anx *a, const char *phase)
{
	static const u8 regs[] = { 0x17, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x3d, 0x47 };
	int i, v;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		v = i2c_smbus_read_byte_data(a->client, regs[i]);
		if (v < 0)
			dev_warn(&a->client->dev, "USBC04B %s reg %02x read error %d\n", phase, regs[i], v);
		else
			dev_info(&a->client->dev, "USBC04B %s reg %02x=%02x\n", phase, regs[i], v);
	}
}

static int anx_init(struct h918_anx *a)
{
	int i, ret, hi, lo, ready, auto_pd, rp_cfg;
	ret = anx_on(a);
	if (ret) return ret;
	for (i = 0; i < 20; i++) {
		ready = i2c_smbus_read_byte_data(a->client, 0x12);
		hi = i2c_smbus_read_byte_data(a->client, 0x15);
		lo = i2c_smbus_read_byte_data(a->client, 0x16);
		if (ready >= 0 && (ready & 1) && hi == 0x20 && lo == 0x8b) break;
		msleep(50);
	}
	if (i == 20) return -ETIMEDOUT;
	ret = i2c_smbus_read_word_data(a->client, 2);
	if (ret != 0x7688) return ret < 0 ? ret : -ENODEV;
	anx_policy_dump(a, "boot");
#define DO(x) do { ret = (x); if (ret < 0) return ret; } while (0)
	if (a->policy == 1) {
		DO(anx_mask(a, 0x27, BIT(0)|BIT(1)|BIT(2)|BIT(3)|GENMASK(7,6), BIT(3)|GENMASK(7,6)));
	}
	if (a->policy) {
		DO(anx_mask(a, 0x26, 7, 2));
		DO(anx_mask(a, 0x25, 7, 3));
		DO(anx_mask(a, 0x24, 15, 15));
		DO(anx_write(a, 0x3d, 0xff));
		DO(anx_write(a, 0x3d, 0xfb));
		DO(anx_write(a, 0x4f, BIT(2)));
		DO(anx_write(a, 0x23, 0x96));
		DO(anx_write(a, 0x22, 0x19));
		DO(anx_write(a, 0x17, 0xc3)); /* unmask only 2,3,4,5 */
		DO(anx_write(a, 0x28, 0));
		DO(anx_mask(a, 0x47, 3, 0));
	}
#undef DO
	/* Optional, isolated vendor settings, not the full policy profile. */
	if (a->vbus_delay >= 0) {
		ret = anx_write(a, 0x22, a->vbus_delay);
		if (ret) return ret;
	}
	if (a->irq_unmask) {
		ret = anx_write(a, 0x3d, 0xfb);
		if (ret) return ret;
	}
	if (a->policy || a->vbus_delay >= 0 || a->irq_unmask)
		anx_policy_dump(a, "configured");
	auto_pd = i2c_smbus_read_byte_data(a->client, 0x27);
	rp_cfg = i2c_smbus_read_byte_data(a->client, 0x47);
	if (auto_pd < 0 || rp_cfg < 0)
		return auto_pd < 0 ? auto_pd : rp_cfg;
	/* No autonomous PD, no elevated current advertisement in host mode. */
	if (auto_pd & BIT(1))
		return -EPERM;
	if (rp_cfg & 3)
		return -EPERM;
	dev_info(&a->client->dev, "USBC04B FW=208b policy=%d auto_pd=%02x rp_cfg=%02x timing22=%d timing23=%d mask17=%d\n",
		 a->policy, auto_pd, rp_cfg,
		 i2c_smbus_read_byte_data(a->client, 0x22),
		 i2c_smbus_read_byte_data(a->client, 0x23),
		 i2c_smbus_read_byte_data(a->client, 0x17));
	a->fresh_cc = -1;
	a->last_intf = a->last_cdet = a->last_cc = -1;
	return 0;
}

/* Both Qualcomm legacy glue and DWC3 subscribe to this one provider.
 * Keep USB asserted in the fallback peripheral state to preserve the
 * previous QSCRATCH software VBUS-valid behavior. Physical attach is
 * represented separately by the Type-C partner, not EXTCON_USB.
 */
static int anx_data(struct h918_anx *a, bool host)
{
	int ret;
	if (a->host == host) return 0;
	if (host) {
		ret = extcon_set_state_sync(a->extcon, EXTCON_USB, false);
		if (ret) return ret;
		ret = extcon_set_state_sync(a->extcon, EXTCON_USB_HOST, true);
		if (ret) {
			extcon_set_state_sync(a->extcon, EXTCON_USB, true);
			return ret;
		}
	} else {
		ret = extcon_set_state_sync(a->extcon, EXTCON_USB_HOST, false);
		if (ret) return ret;
		ret = extcon_set_state_sync(a->extcon, EXTCON_USB, true);
		if (ret) return ret;
	}
	a->host = host;
	dev_info(&a->client->dev, "USBC04 extcon requested %s\n", host ? "host" : "peripheral");
	return 0;
}

static void anx_vconn(struct h918_anx *a, bool on)
{
	if (a->vconn_on == on) return;
	gpiod_set_value_cansleep(a->vconn, on);
	a->vconn_on = on;
	typec_set_vconn_role(a->port, on ? TYPEC_SOURCE : TYPEC_SINK);
}

static int anx_unpower(struct h918_anx *a)
{
	int ret = 0, err;
	anx_vconn(a, false);
	if (a->boost) {
		ret = regulator_disable(a->vbus);
		if (!ret) a->boost = false;
		else dev_err(&a->client->dev, "USBC04 VBUS disable failed %d\n", ret);
	}
	err = anx_data(a, false);
	return ret ?: err;
}

static void anx_report(struct h918_anx *a, int attached, int orient)
{
	struct typec_partner_desc desc = { .usb_pd = false, .accessory = TYPEC_ACCESSORY_NONE };
	if (a->attached != attached && a->partner) {
		typec_unregister_partner(a->partner);
		a->partner = NULL;
	}
	if (attached && (a->attached != attached || a->orient != orient || !a->partner)) {
		typec_set_data_role(a->port, attached == 2 ? TYPEC_HOST : TYPEC_DEVICE);
		typec_set_pwr_role(a->port, attached == 2 ? TYPEC_SOURCE : TYPEC_SINK);
		typec_set_vconn_role(a->port, a->vconn_on ? TYPEC_SOURCE : TYPEC_SINK);
		/* Do not advertise PD or unverified sink-current capability. */
		typec_set_pwr_opmode(a->port, TYPEC_PWR_MODE_USB);
		if (!a->partner) {
			a->partner = typec_register_partner(a->port, &desc);
			if (IS_ERR(a->partner)) {
				dev_warn_ratelimited(&a->client->dev, "USBC04 partner register failed %ld\n", PTR_ERR(a->partner));
				a->partner = NULL;
			}
		}
	} else if (!attached && a->attached) {
		typec_set_vconn_role(a->port, TYPEC_SINK);
		typec_set_data_role(a->port, TYPEC_DEVICE);
		typec_set_pwr_role(a->port, TYPEC_SINK);
	}
	if (a->attached != attached || a->orient != orient)
		typec_set_orientation(a->port, !attached || !orient ? TYPEC_ORIENTATION_NONE :
				orient == 1 ? TYPEC_ORIENTATION_NORMAL : TYPEC_ORIENTATION_REVERSE);
	if (a->attached != attached || a->orient != orient)
		dev_info(&a->client->dev, "USBC04 attach=%d orientation=%d intf=%02x cc=%02x analog=%02x rd=%02x rp=%02x\n",
			 attached, orient, a->intf, a->cc, a->analog, a->rd, a->rp);
	a->attached = attached;
	a->orient = orient;
}

/* Passive ADC inspection only: firmware owns the ADC mux and trigger. */
static void anx_adc_log(struct h918_anx *a, const char *phase)
{
	int c1, c2, out;
	c1 = i2c_smbus_read_byte_data(a->client, 0x74);
	out = i2c_smbus_read_byte_data(a->client, 0x75);
	c2 = i2c_smbus_read_byte_data(a->client, 0x74);
	if (c1 >= 0 && c1 == c2 && out >= 0 &&
	    (c1 & (BIT(4)|BIT(3)|BIT(2))) == (BIT(4)|BIT(2)))
		dev_info(&a->client->dev, "USBC04C %s ADC ctrl=%02x raw=%02x estimated-vbus=%dmV (firmware ADC, not calibrated)\n",
			 phase, c1, out, (int)(out | ((c1 & BIT(5)) << 3)) * 50);
	else
		dev_info(&a->client->dev, "USBC04C %s ADC ctrl=%d/%d raw=%d (VBUS conversion unavailable)\n", phase, c1, c2, out);
}

static int anx_sample(struct h918_anx *a)
{
	int ret, cdet, irq_first;
#define ANX_READ(field, reg) do { ret = i2c_smbus_read_byte_data(a->client, reg); if (ret < 0) return ret; a->field = ret; } while (0)
	ANX_READ(irq, 0x28); irq_first = a->irq;
	ANX_READ(ext, 0x4f); ANX_READ(intf, 0x29); ANX_READ(cc, 0x2a);
	ANX_READ(analog, 0x40); ANX_READ(rd, 0x48); ANX_READ(rp, 0x0d);
	/* An event may arrive while the status snapshot is being read. */
	ANX_READ(irq, 0x28);
	if (a->irq != irq_first) {
		a->irq |= irq_first;
		ANX_READ(ext, 0x4f); ANX_READ(intf, 0x29); ANX_READ(cc, 0x2a);
		ANX_READ(analog, 0x40); ANX_READ(rd, 0x48); ANX_READ(rp, 0x0d);
	}
#undef ANX_READ
	cdet = gpiod_get_raw_value_cansleep(a->cdet);
	if (cdet < 0) return cdet;
	if (a->irq == 0xff) return -EIO;
	if (a->irq & BIT(4))
		a->fresh_cc = a->cc;
	else if (a->last_cc == 0 && a->cc && !a->source_attempted) {
		/* A transition from an observed open state is independent evidence
		 * of freshness; never reuse a nonzero cached CC across detach. */
		a->fresh_cc = a->cc;
		dev_info(&a->client->dev, "USBC04C CC observed open->%02x without CC IRQ\n", a->cc);
	}
	if (a->intf != a->last_intf || cdet != a->last_cdet || a->cc != a->last_cc) {
		dev_info(&a->client->dev, "USBC04B event cdet=%d intf=%02x cc=%02x fresh=%d analog=%02x rd=%02x rp=%02x irq=%02x ext=%02x\n",
			 cdet, a->intf, a->cc, a->fresh_cc, a->analog, a->rd, a->rp, a->irq, a->ext);
		a->last_intf = a->intf;
		a->last_cdet = cdet;
		a->last_cc = a->cc;
	}
	/* Stop sourcing before acknowledging loss of source request. */
	if (a->boost && (!cdet || (a->intf & 0x28) != 0x28 || (a->analog & BIT(3)))) {
		/* Latch even if the cable appears to remain present. Only a
		 * confirmed physical detach may permit another automatic attempt. */
		a->fault = true;
		if (!a->host)
			a->source_failed = true;
		dev_info(&a->client->dev, "USBC04C source withdrawn: cdet=%d intf=%02x analog=%02x; waiting for physical removal (failed startup=%d)\n", cdet, a->intf, a->analog, a->source_failed);
		ret = anx_unpower(a);
		if (ret) return ret;
		anx_report(a, 0, 0);
	}
	if (a->irq || (a->ext & BIT(2))) {
		a->events++;
		if (a->irq) {
			ret = anx_write(a, 0x28, 0);
			if (ret) return ret;
		}
		ret = anx_write(a, 0x4f, BIT(2));
		if (ret) return ret;
	}
	return cdet;
}

/* MI1 CC nibbles: lower=CC1, upper=CC2. Never infer an orientation
 * from cached CC after detach. Live comparator fields are CC1 bits 7:5
 * and CC2 bits 4:2 in 0x0d, and CC1 bits 3:2/CC2 bits 1:0 in 0x48.
 */
static int anx_cached_orient(struct h918_anx *a, bool source)
{
	int cc1, cc2;
	if (a->fresh_cc < 0 || a->fresh_cc != a->cc)
		return 0;
	cc1 = a->fresh_cc & 15;
	cc2 = a->fresh_cc >> 4;
	if (source) {
		if (cc1 == 1 && (cc2 == 0 || cc2 == 2)) return 1;
		if (cc2 == 1 && (cc1 == 0 || cc1 == 2)) return 2;
	} else {
		if ((cc1 == 4 || cc1 == 8 || cc1 == 12) && !cc2) return 1;
		if ((cc2 == 4 || cc2 == 8 || cc2 == 12) && !cc1) return 2;
	}
	return 0;
}

static int anx_source_orient(struct h918_anx *a, int cdet)
{
	int rd1 = (a->rd >> 2) & 3, rd2 = a->rd & 3;
	int cached = anx_cached_orient(a, true);
	int live = 0;
	if (!cdet || (a->intf & 0x28) != 0x28 || (a->analog & BIT(3)))
		return 0;
	/* Only one Rd; no debug/audio accessory. */
	if (rd1 == 1 && (rd2 == 0 || rd2 == 3)) live = 1;
	if (rd2 == 1 && (rd1 == 0 || rd1 == 3)) live = 2;
	return live && live == cached ? live : 0;
}

static void anx_work(struct work_struct *work)
{
	struct h918_anx *a = container_of(to_delayed_work(work), struct h918_anx, work);
	int ret, cdet, candidate = 0, orient = 0, cached;
	bool rp1, rp2, source;
	mutex_lock(&a->lock);
	if (!a->mode || a->stopping) goto out;
	ret = anx_sample(a);
	if (ret < 0) goto fail;
	cdet = ret;
	rp1 = !!(a->rp & 0xe0);
	rp2 = !!(a->rp & 0x1c);
	source = cdet && (a->intf & 0x28) == 0x28 && !(a->analog & BIT(3));
	if (source && (orient = anx_source_orient(a, cdet))) {
		candidate = 2;
	} else if ((a->analog & 0x18) == 0x18 && (rp1 || rp2) && !(a->intf & 0x28)) {
		candidate = 1;
		cached = anx_cached_orient(a, false);
		/* 0x30 is ambiguous in the live comparator fields. A fresh
		 * firmware CC event can resolve this; never use stale CC. */
		orient = rp1 == rp2 ? cached : rp1 ? 1 : 2;
		if (cached && orient != cached) orient = 0;
	}
	if ((a->intf & 0x28) == 0x28 && candidate != 2)
		dev_warn_ratelimited(&a->client->dev, "USBC04B source request blocked: cdet=%d analog=%02x cc=%02x fresh=%d rd=%02x\n",
			 cdet, a->analog, a->cc, a->fresh_cc, a->rd);
	if (a->boost) {
		ret = regulator_is_enabled(a->vbus);
		if (ret <= 0) { ret = ret ?: -EIO; goto fail; }
		if (source && (candidate != 2 || (a->attached == 2 && orient != a->orient))) {
			/* Bound comparator-only chatter; explicit source withdrawal
			 * was already handled immediately in anx_sample(). */
			if (candidate != 2 && ++a->lost_rd < 3) goto again;
			ret = -ENOLINK;
			goto fail;
		} else a->lost_rd = 0;
	}
	if (candidate != a->candidate || orient != a->candidate_orient) {
		a->candidate = candidate;
		a->candidate_orient = orient;
		a->stable_since = jiffies;
		a->stable = 1;
		dev_info(&a->client->dev, "USBC04 candidate=%d cdet=%d intf=%02x analog=%02x rd=%02x rp=%02x cached-cc=%02x\n",
			 candidate, cdet, a->intf, a->analog, a->rd, a->rp, a->cc);
	} else if (a->stable < 3) a->stable++;
	/* Distinguish firmware role withdrawal from cable removal. GPIO131
	 * must actually be low, source/host requests absent, and the live
	 * analog sink-attach indication clear for at least 500 ms. Never
	 * clear a source-attempt latch just because firmware reverted to DRP. */
	if (!cdet && !(a->intf & 0x28) && !(a->analog & BIT(4))) {
		if (!a->detach_pending) {
			a->detach_pending = true;
			a->detach_since = jiffies;
		}
	} else {
		a->detach_pending = false;
	}
	if (!candidate && !source) {
		ret = anx_unpower(a);
		if (ret) goto fail;
		anx_report(a, 0, 0);
		if (!a->source_failed && a->detach_pending &&
		    time_after_eq(jiffies, a->detach_since + msecs_to_jiffies(500)) &&
		    (a->source_attempted || a->link_seen || a->fault)) {
			a->fresh_cc = -1;
			if (a->rearm_on_detach) {
				dev_info(&a->client->dev, "USBC04C confirmed physical detach: cold rearm policy=%d\n", a->policy);
				ret = anx_off(a);
				if (!ret) ret = anx_init(a);
				if (ret) {
					anx_off(a);
					a->errors++;
					a->fault = true;
					a->mode = 0;
					dev_err(&a->client->dev, "USBC04C rearm failed %d; stopped\n", ret);
					goto out;
				}
				a->candidate = a->stable = a->lost_rd = a->candidate_orient = 0;
				a->stable_since = jiffies;
			}
			a->fault = false;
			a->source_attempted = false;
			a->link_seen = false;
			a->detach_pending = false;
		}
		goto again;
	}
	if (a->stable < 3 || time_before(jiffies, a->stable_since +
			msecs_to_jiffies(candidate == 2 ? a->source_debounce_ms : 150))) goto again;
	if (candidate) a->link_seen = true;
	if (candidate == 1) {
		ret = anx_unpower(a);
		if (ret) goto fail;
		anx_report(a, 1, orient);
	} else if (candidate == 2 && a->mode == 2 && !a->fault &&
		   (a->boost || !a->source_attempted)) {
		if (!a->boost) {
			a->source_attempted = true;
			a->source_attempts++;
			dev_info(&a->client->dev, "USBC04C source qualified orient=%d attempt=%u; requesting VBUS\n", orient, a->source_attempts);
			ret = regulator_enable(a->vbus);
			if (ret) {
				dev_err(&a->client->dev, "USBC04B regulator_enable failed %d\n", ret);
				goto fail;
			}
			a->boost = true;
			/* Verify firmware request again after the regulator's startup delay. */
			ret = anx_sample(a);
			if (ret < 0) goto fail;
			if (!a->boost) { a->fault = true; anx_report(a, 0, 0); goto again; }
			/* Recheck a short-lived comparator mismatch once, but never
			 * keep sourcing on explicit source withdrawal or a role flip. */
			if (anx_source_orient(a, ret) != orient) {
				usleep_range(3000, 5000);
				ret = anx_sample(a);
				if (ret < 0) goto fail;
				if (!a->boost || anx_source_orient(a, ret) != orient) {
					ret = -ENOLINK;
					goto fail;
				}
			}
			anx_adc_log(a, "post-boost");
		}
		ret = regulator_is_enabled(a->vbus);
		if (ret <= 0) { ret = ret ?: -EIO; goto fail; }
		anx_vconn(a, a->vconn_allowed && !!(a->intf & BIT(2)));
		ret = anx_data(a, true);
		if (ret) goto fail;
		anx_report(a, 2, orient);
	} else if (candidate == 2) {
		anx_report(a, 0, 0); /* observe source request; do not claim active source */
	}
	goto again;
fail:
	a->errors++;
	a->fault = true;
	a->source_failed = true;
	dev_err_ratelimited(&a->client->dev, "USBC04 state error %d; source latched off; stop/start required after failure\n", ret);
	anx_unpower(a);
	anx_report(a, 0, 0);
again:
	if (a->mode && !a->stopping)
		mod_delayed_work(system_wq, &a->work, msecs_to_jiffies(a->boost ? 30 : 20));
out:
	mutex_unlock(&a->lock);
}

static irqreturn_t anx_irq(int irq, void *data)
{
	struct h918_anx *a = data;
	if (READ_ONCE(a->mode) && !READ_ONCE(a->stopping))
		mod_delayed_work(system_wq, &a->work, 0);
	return IRQ_HANDLED;
}

static int anx_stop_locked(struct h918_anx *a)
{
	int ret, err;
	mutex_lock(&a->lock);
	a->stopping = true;
	a->mode = 0;
	mutex_unlock(&a->lock);
	synchronize_irq(a->cdet_irq);
	synchronize_irq(a->alert_irq);
	cancel_delayed_work_sync(&a->work);
	mutex_lock(&a->lock);
	ret = anx_unpower(a);
	anx_report(a, 0, 0);
	err = anx_off(a);
	mutex_unlock(&a->lock);
	return ret ?: err;
}

static int anx_stop(struct h918_anx *a)
{
	int ret;
	mutex_lock(&a->control);
	ret = anx_stop_locked(a);
	mutex_unlock(&a->control);
	return ret;
}

static ssize_t run_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%d\n", READ_ONCE(a->mode));
}
static ssize_t run_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	int mode, ret;
	ret = kstrtoint(buf, 0, &mode);
	if (ret) return ret;
	if (mode < 0 || mode > 2) return -EINVAL;
	if (!mode) { ret = anx_stop(a); return ret ?: count; }
	mutex_lock(&a->control);
	mutex_lock(&a->lock);
	if (a->mode) { ret = -EBUSY; goto out; }
	if (a->boost) { ret = -EBUSY; goto out; }
	if (mode == 2 && a->policy == 1) { ret = -EPERM; goto out; }
	ret = anx_init(a);
	if (ret) { anx_off(a); goto out; }
	a->stopping = false;
	a->fault = false;
	a->candidate = a->stable = a->lost_rd = a->candidate_orient = 0;
	a->stable_since = jiffies;
	a->link_seen = false;
	a->source_attempted = false;
	a->source_failed = false;
	a->detach_pending = false;
	a->mode = mode;
	mod_delayed_work(system_wq, &a->work, 0);
out:
	mutex_unlock(&a->lock);
	mutex_unlock(&a->control);
	return ret ?: count;
}
static DEVICE_ATTR_RW(run);

static ssize_t policy_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%d\n", READ_ONCE(a->policy));
}
static ssize_t policy_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	int v, ret = kstrtoint(buf, 0, &v);
	if (ret) return ret;
	if (v < 0 || v > 2) return -EINVAL;
	mutex_lock(&a->control);
	mutex_lock(&a->lock);
	if (a->mode || a->boost) ret = -EBUSY;
	else a->policy = v;
	mutex_unlock(&a->lock);
	mutex_unlock(&a->control);
	return ret ?: count;
}
static DEVICE_ATTR_RW(policy);

static ssize_t rearm_on_detach_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%u\n", READ_ONCE(a->rearm_on_detach));
}
static ssize_t rearm_on_detach_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	bool v;
	int ret = kstrtobool(buf, &v);
	if (ret) return ret;
	mutex_lock(&a->lock);
	a->rearm_on_detach = v;
	mutex_unlock(&a->lock);
	return count;
}
static DEVICE_ATTR_RW(rearm_on_detach);

static ssize_t vconn_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%u\n", READ_ONCE(a->vconn_allowed));
}
static ssize_t vconn_enable_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	bool v;
	int ret = kstrtobool(buf, &v);
	if (ret) return ret;
	mutex_lock(&a->lock);
	a->vconn_allowed = v;
	if (!v) anx_vconn(a, false);
	mutex_unlock(&a->lock);
	return count;
}
static DEVICE_ATTR_RW(vconn_enable);

static ssize_t vbus_delay_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%d\n", READ_ONCE(a->vbus_delay));
}
static ssize_t vbus_delay_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	int v, ret = kstrtoint(buf, 0, &v);
	if (ret) return ret;
	if (v != -1 && v != 0 && v != 0x19) return -EINVAL;
	mutex_lock(&a->control);
	mutex_lock(&a->lock);
	if (a->mode || a->boost) ret = -EBUSY;
	else a->vbus_delay = v;
	mutex_unlock(&a->lock);
	mutex_unlock(&a->control);
	return ret ?: count;
}
static DEVICE_ATTR_RW(vbus_delay);

static ssize_t source_debounce_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%u\n", READ_ONCE(a->source_debounce_ms));
}
static ssize_t source_debounce_ms_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	int v, ret = kstrtoint(buf, 0, &v);
	if (ret) return ret;
	if (v < 40 || v > 150) return -EINVAL;
	mutex_lock(&a->control);
	mutex_lock(&a->lock);
	if (a->mode || a->boost) ret = -EBUSY;
	else a->source_debounce_ms = v;
	mutex_unlock(&a->lock);
	mutex_unlock(&a->control);
	return ret ?: count;
}
static DEVICE_ATTR_RW(source_debounce_ms);

static ssize_t irq_unmask_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%u\n", READ_ONCE(a->irq_unmask));
}
static ssize_t irq_unmask_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	int v, ret = kstrtoint(buf, 0, &v);
	if (ret) return ret;
	if (v < 0 || v > 1) return -EINVAL;
	mutex_lock(&a->control);
	mutex_lock(&a->lock);
	if (a->mode || a->boost) ret = -EBUSY;
	else a->irq_unmask = v;
	mutex_unlock(&a->lock);
	mutex_unlock(&a->control);
	return ret ?: count;
}
static DEVICE_ATTR_RW(irq_unmask);

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct h918_anx *a = dev_get_drvdata(dev);
	ssize_t n;
	mutex_lock(&a->lock);
	n = sysfs_emit(buf, "mode=%d attached=%d candidate=%d stable=%d orient=%d boost_ref=%d boost_hw=%d host_request=%d fault=%d vconn_allowed=%d events=%u errors=%u\nintf=%02x cached_cc=%02x analog=%02x rd=%02x rp=%02x irq=%02x ext=%02x cdet=%d alert=%d\n",
		a->mode, a->attached, a->candidate, a->stable, a->orient, a->boost,
		regulator_is_enabled(a->vbus), a->host, a->fault, a->vconn_allowed, a->events, a->errors,
		a->intf, a->cc, a->analog, a->rd, a->rp, a->irq, a->ext,
		gpiod_get_raw_value_cansleep(a->cdet), gpiod_get_raw_value_cansleep(a->alert));
	n += sysfs_emit_at(buf, n, "policy=%d rearm_on_detach=%d link_seen=%d fresh_cc=%d\n",
			   a->policy, a->rearm_on_detach, a->link_seen, a->fresh_cc);
	n += sysfs_emit_at(buf, n, "source_attempted=%d source_failed=%d source_attempts=%u detach_pending=%d source_debounce_ms=%u vbus_delay=%d irq_unmask=%d\n",
			   a->source_attempted, a->source_failed, a->source_attempts, a->detach_pending,
			   a->source_debounce_ms, a->vbus_delay, a->irq_unmask);
	mutex_unlock(&a->lock);
	return n;
}
static DEVICE_ATTR_RO(status);
static struct attribute *anx_attrs[] = { &dev_attr_run.attr, &dev_attr_status.attr, &dev_attr_vconn_enable.attr, &dev_attr_policy.attr, &dev_attr_rearm_on_detach.attr, &dev_attr_vbus_delay.attr, &dev_attr_source_debounce_ms.attr, &dev_attr_irq_unmask.attr, NULL };
ATTRIBUTE_GROUPS(anx);

static void anx_unregister_port(void *data)
{
	typec_unregister_port(data);
}
static int h918_anx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct h918_anx *a;
	static const struct typec_capability cap = {
		.type = TYPEC_PORT_DRP, .data = TYPEC_PORT_DRD, .revision = USB_TYPEC_REV_1_2,
		.prefer_role = TYPEC_SINK, .orientation_aware = 1,
	};
	int ret, irq;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA)) return -EOPNOTSUPP;
	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a) return -ENOMEM;
	a->client = client;
	a->rearm_on_detach = true;
	a->fresh_cc = -1;
	a->source_debounce_ms = 40;
	a->vbus_delay = -1;
	mutex_init(&a->lock);
	mutex_init(&a->control);
	INIT_DELAYED_WORK(&a->work, anx_work);
#define GET_R(field, name) do { a->field = devm_regulator_get(dev, name); if (IS_ERR(a->field)) return dev_err_probe(dev, PTR_ERR(a->field), name " supply\n"); } while (0)
	GET_R(avdd10, "avdd10"); GET_R(avdd33, "avdd33"); GET_R(vbus, "vbus");
#undef GET_R
	ret = regulator_set_voltage(a->avdd10, 1000000, 1000000);
	if (ret) return ret;
	ret = regulator_set_voltage(a->avdd33, 3300000, 3300000);
	if (ret) return ret;
#define GET_G(field, name, flags) do { a->field = devm_gpiod_get(dev, name, flags); if (IS_ERR(a->field)) return dev_err_probe(dev, PTR_ERR(a->field), name " GPIO\n"); } while (0)
	GET_G(enable, "enable", GPIOD_OUT_LOW); GET_G(reset, "reset", GPIOD_OUT_HIGH);
	GET_G(cdet, "cable-detect", GPIOD_IN); GET_G(alert, "alert", GPIOD_IN);
	GET_G(vconn, "vconn", GPIOD_OUT_LOW);
#undef GET_G
	a->port = typec_register_port(dev, &cap);
	if (IS_ERR(a->port)) return PTR_ERR(a->port);
	ret = devm_add_action_or_reset(dev, anx_unregister_port, a->port);
	if (ret) return ret;
	a->extcon = devm_extcon_dev_allocate(dev, h918_cables);
	if (IS_ERR(a->extcon)) return PTR_ERR(a->extcon);
	ret = devm_extcon_dev_register(dev, a->extcon);
	if (ret) return ret;
	ret = extcon_set_state_sync(a->extcon, EXTCON_USB, true);
	if (ret) return ret;
	i2c_set_clientdata(client, a);
	irq = gpiod_to_irq(a->cdet);
	if (irq < 0) return irq;
	a->cdet_irq = irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, anx_irq, IRQF_ONESHOT | IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, "h918-anx-cdet", a);
	if (ret) return ret;
	irq = gpiod_to_irq(a->alert);
	if (irq < 0) return irq;
	a->alert_irq = irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, anx_irq, IRQF_ONESHOT | IRQF_TRIGGER_FALLING, "h918-anx-alert", a);
	if (ret) return ret;
	dev_info(dev, "USBC04C registered Type-C/extcon; policy=0 default FW; run=0 fallback, 1 observe, 2 auto source\n");
	return 0;
}
static void h918_anx_remove(struct i2c_client *client) { anx_stop(i2c_get_clientdata(client)); }
static void h918_anx_shutdown(struct i2c_client *client) { anx_stop(i2c_get_clientdata(client)); }
static int h918_anx_suspend(struct device *dev) { return anx_stop(dev_get_drvdata(dev)); }
static DEFINE_SIMPLE_DEV_PM_OPS(anx_pm, h918_anx_suspend, NULL);
static const struct of_device_id anx_of_match[] = { { .compatible = "lge,h918-anx7688-diagnostic" }, {} };
MODULE_DEVICE_TABLE(of, anx_of_match);
static struct i2c_driver anx_driver = {
	.driver = { .name = "h918-anx7688-diag", .of_match_table = anx_of_match, .dev_groups = anx_groups, .pm = pm_sleep_ptr(&anx_pm) },
	.probe = h918_anx_probe, .remove = h918_anx_remove, .shutdown = h918_anx_shutdown,
};
module_i2c_driver(anx_driver);
MODULE_DESCRIPTION("LG H918 ANX7688 basic Type-C and DWC3 extcon driver");
MODULE_LICENSE("GPL");

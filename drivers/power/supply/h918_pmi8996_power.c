// SPDX-License-Identifier: GPL-2.0-only
/* H918 PMI8996 retained-profile telemetry. No charger/profile writes.
 * The Gen2 FG IMA access protocol and scaling follow LG's qpnp-fg.c.
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/interrupt.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/unaligned.h>

#define FG_SOC 0x4000
#define FG_BATT 0x4100
#define FG_MEM 0x4400
#define CHGR 0x1000
#define BATIF 0x1200
#define USBIN 0x1300
#define DCIN 0x1400
#define MISC 0x1600
#define RT_STS 0x10
#define IMA_CFG (FG_MEM + 0x50)
#define IMA_CTL (FG_MEM + 0x51)
#define IMA_OPR (FG_MEM + 0x54)
#define IMA_EXP (FG_MEM + 0x55)
#define IMA_HW (FG_MEM + 0x56)
#define IMA_BEAT (FG_MEM + 0x57)
#define IMA_ADDR (FG_MEM + 0x61)
#define IMA_RD (FG_MEM + 0x67)
#define IMA_REQ (BIT(7) | BIT(5))
#define IMA_READY BIT(1)
#define IMA_ERRORS 0xfb

struct h918_sample {
	int present, usb_present, usb_online, dc_online, status, health, type;
	int uv, ua, temp, capacity, design, learned;
	int fcc, fv, icl, aicl, usb_type, vbus_uv;
	unsigned int hvdcp, input;
	u64 timestamp;
	bool status_valid, gauge_valid, soc_valid, design_valid, learned_valid, limits_valid;
	bool vbus_valid;
};

struct h918_power {
	struct device *dev;
	struct regmap *map;
	struct mutex lock;
	struct delayed_work work;
	struct power_supply *battery, *usb, *dc;
	struct h918_sample sample;
	bool ima_fault;
	struct mutex otg_lock;
	unsigned int otg_saved[5], otg_saved_count;
};

static int h918_ima_ready(struct h918_power *p)
{
	unsigned int v;

	usleep_range(40, 60);
	return regmap_read_poll_timeout(p->map, IMA_OPR, v,
					v & IMA_READY, 5000, 1500000);
}

/* Only aligned four-byte SRAM reads. Never select write mode or write data. */
static int h918_ima_word(struct h918_power *p, u16 addr, u8 *data)
{
	u8 a[2];
	unsigned int exp;
	int ret;

	if (addr < 0x400 || addr > 0x5fc || (addr & 3))
		return -EINVAL;
	put_unaligned_le16(addr, a);
	ret = regmap_bulk_write(p->map, IMA_ADDR, a, sizeof(a));
	if (ret)
		return ret;
	ret = h918_ima_ready(p);
	if (ret)
		return ret;
	ret = regmap_bulk_read(p->map, IMA_RD, data, 4);
	if (ret)
		return ret;
	ret = h918_ima_ready(p);
	if (ret)
		return ret;
	ret = regmap_read(p->map, IMA_EXP, &exp);
	if (ret)
		return ret;
	return (exp & IMA_ERRORS) ? -EIO : 0;
}

/* Access requests are always released. Do not attempt vendor IACS recovery
 * (which can write data windows) or reset the gauge if an exception occurs.
 */
static int h918_gauge(struct h918_power *p, struct h918_sample *s)
{
	u8 temp[4], vi[8], profile[4], nom[4], learned[4], soc[2];
	unsigned int cfg, exp, hw, before, after;
	int ret, release, tries;

	if (p->ima_fault)
		return -EIO;
	for (tries = 0; tries < 3; tries++) {
		ret = regmap_read_poll_timeout(p->map, IMA_CFG, cfg,
						!(cfg & BIT(7)), 4000, 24000);
		if (ret)
			return ret;
		ret = regmap_read(p->map, IMA_EXP, &exp);
		if (ret)
			return ret;
		ret = regmap_read(p->map, IMA_HW, &hw);
		if (ret)
			return ret;
		if ((exp & IMA_ERRORS) || ((hw & 0xf) != (hw >> 4)))
			return -EIO;

		ret = regmap_update_bits(p->map, IMA_CFG, IMA_REQ, IMA_REQ);
		if (ret)
			goto release_access;
		ret = regmap_write(p->map, IMA_CTL, 0);
		if (ret)
			goto release_access;
		ret = h918_ima_ready(p);
		if (ret)
			goto release_access;
		ret = regmap_read(p->map, IMA_BEAT, &before);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x550, temp);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x5cc, vi);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x5d0, vi + 4);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x53c, profile);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x4f4, nom);
		if (ret)
			goto release_access;
		ret = h918_ima_word(p, 0x5e4, learned);
		if (ret)
			goto release_access;
		ret = regmap_read(p->map, IMA_BEAT, &after);
		if (!ret && ((before ^ after) & 0xf))
			ret = -EAGAIN;
release_access:
		/* Release both IMA access bits, as in the vendor driver. */
		release = regmap_update_bits(p->map, IMA_CFG, IMA_REQ,
					     0);
		if (release) {
			p->ima_fault = true;
			dev_err(p->dev, "POWER01: IMA release failed; polling disabled: %d\n", release);
			return release;
		}
		if (ret != -EAGAIN)
			break;
	}
	if (ret)
		return ret;

	/* OEM ADC scaling: 152.587 uV/uA per LSB; current charging is
	 * negative in the vendor gauge, positive in the Linux supply ABI.
	 */
	s->uv = div_u64((u64)get_unaligned_le16(vi + 1) * 152587, 1000);
	s->ua = -div_s64((s64)(s16)get_unaligned_le16(vi + 3) * 152587, 1000);
	s->temp = (int)get_unaligned_le16(temp + 2) * 625 / 1000 - 2730;
	s->design = (int)get_unaligned_le16(nom) * 1000;
	if (s->uv < 2000000 || s->uv > 5000000 || s->temp < -600 || s->temp > 1500)
		return -ERANGE;
	s->gauge_valid = true;
	/* No synthetic 50% fallback. Profile bit alone does not prove battery ID. */
	if (!(profile[0] & BIT(0)))
		return 0;
	s->design_valid = s->design >= 1000000 && s->design <= 6000000;
	s->learned = (int)(s16)get_unaligned_le16(learned) * 1000;
	s->learned_valid = s->design_valid && s->learned >= s->design / 2 &&
			   s->learned <= s->design * 3 / 2;
	for (tries = 0; tries < 5; tries++) {
		ret = regmap_bulk_read(p->map, FG_SOC + 0x09, soc, sizeof(soc));
		if (ret)
			return ret;
		if (soc[0] == soc[1]) {
			s->capacity = DIV_ROUND_CLOSEST((int)soc[0] * 100, 255);
			s->soc_valid = true;
			return 0;
		}
	}
	return -EAGAIN;
}

static int h918_status(struct h918_power *p, struct h918_sample *s)
{
	unsigned int fg, bat, usb, input, dc, chg, rt, type;
	int ret;

#define H918_READ(a, v) do { ret = regmap_read(p->map, (a), &(v)); if (ret) return ret; } while (0)
	H918_READ(FG_BATT + RT_STS, fg);
	H918_READ(BATIF + RT_STS, bat);
	H918_READ(USBIN + RT_STS, usb);
	H918_READ(USBIN + 0x0d, input);
	H918_READ(DCIN + RT_STS, dc);
	H918_READ(CHGR + 0x0e, chg);
	H918_READ(CHGR + RT_STS, rt);
#undef H918_READ
	s->present = !(fg & BIT(6)) && !(bat & (BIT(6) | BIT(7)));
	s->input = input;
	s->usb_present = !!(usb & BIT(2));
	s->usb_online = s->usb_present && !(usb & BIT(1)) && !!(input & GENMASK(5, 3));
	s->dc_online = !(dc & (BIT(0) | BIT(1)));
	type = (chg >> 1) & 3;
	s->type = type == 1 ? POWER_SUPPLY_CHARGE_TYPE_TRICKLE :
		   type == 2 ? POWER_SUPPLY_CHARGE_TYPE_FAST :
		   type == 3 ? POWER_SUPPLY_CHARGE_TYPE_STANDARD : POWER_SUPPLY_CHARGE_TYPE_NONE;
	if (!s->present)
		s->status = POWER_SUPPLY_STATUS_UNKNOWN;
	else if (!s->usb_online && !s->dc_online)
		s->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (rt & BIT(7))
		s->status = POWER_SUPPLY_STATUS_FULL;
	else if ((chg & BIT(3)) || !type)
		s->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		s->status = POWER_SUPPLY_STATUS_CHARGING;
	if (!s->present)
		s->health = POWER_SUPPLY_HEALTH_UNKNOWN;
	else if (bat & BIT(4))
		s->health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (bat & BIT(0))
		s->health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (bat & BIT(2))
		s->health = POWER_SUPPLY_HEALTH_COLD;
	else if (bat & BIT(1))
		s->health = POWER_SUPPLY_HEALTH_WARM;
	else if (bat & BIT(3))
		s->health = POWER_SUPPLY_HEALTH_COOL;
	else
		s->health = POWER_SUPPLY_HEALTH_GOOD;
	s->status_valid = true;
	return 0;
}

/* Decode existing hardware settings, never change them. */
static void h918_limits(struct h918_power *p, struct h918_sample *s)
{
	static const int ma[] = {
		300, 400, 500, 600, 700, 800, 900, 1000,
		1100, 1200, 1300, 1400, 1450, 1500, 1550, 1600,
		1700, 1800, 1900, 1950, 2000, 2050, 2100, 2200,
		2300, 2400, 2500, 2600, 2700, 2800, 2900, 3000,
	};
	unsigned int fcc, fv, icl, aicl, type, hvdcp;

	if (regmap_read(p->map, CHGR + 0xf2, &fcc) ||
	    regmap_read(p->map, CHGR + 0xf4, &fv) ||
	    regmap_read(p->map, USBIN + 0xf2, &icl) ||
	    regmap_read(p->map, USBIN + 0x07, &aicl) ||
	    regmap_read(p->map, MISC + 0x08, &type) ||
	    regmap_read(p->map, USBIN + 0x0c, &hvdcp))
		return;
	fv &= 0x3f;
	s->fcc = ma[fcc & 31] * 1000;
	s->icl = ma[icl & 31] * 1000;
	s->aicl = (aicl & BIT(6)) ? 0 : ma[aicl & 31] * 1000;
	s->hvdcp = hvdcp;
	s->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	if (s->usb_present) {
		if (type & BIT(4))
			s->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		else if (type & BIT(6))
			s->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		else if (type & BIT(7))
			s->usb_type = POWER_SUPPLY_USB_TYPE_CDP;
	}
	if (fv < 5 || fv > 0x33)
		return;
	s->fv = (fv <= 0x2a ? 3600 + (fv - 5) * 20 :
		 fv <= 0x2c ? 4340 + (fv - 0x2a) * 10 :
		 4360 + (fv - 0x2c) * 20) * 1000;
	s->limits_valid = true;
}

/* Keep battery telemetry available even if the optional ADC provider is
 * missing or still probing. IIO voltage is in mV, power_supply uses uV.
 */
static void h918_vbus(struct h918_power *p, struct h918_sample *s)
{
	struct iio_channel *chan;
	int ret, uv;

	if (!s->usb_present)
		return;
	chan = iio_channel_get(p->dev, "usbin");
	if (IS_ERR(chan))
		return;
	ret = iio_read_channel_processed_scale(chan, &uv, 1000);
	iio_channel_release(chan);
	if (!ret && uv >= 0 && uv <= 20000000) {
		s->vbus_uv = uv;
		s->vbus_valid = true;
	}
}

static enum power_supply_property h918_bat_props[] = {
	POWER_SUPPLY_PROP_PRESENT, POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH, POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_TECHNOLOGY, POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW, POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP, POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL, POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_SCOPE, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
};
static enum power_supply_property h918_usb_props[] = {
	POWER_SUPPLY_PROP_PRESENT, POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};
static enum power_supply_property h918_input_props[] = {
	POWER_SUPPLY_PROP_PRESENT, POWER_SUPPLY_PROP_ONLINE,
};

static int h918_get(struct power_supply *psy, enum power_supply_property prop,
		    union power_supply_propval *v)
{
	struct h918_power *p = power_supply_get_drvdata(psy);
	struct h918_sample s;

	mutex_lock(&p->lock);
	s = p->sample;
	mutex_unlock(&p->lock);
	if (!s.status_valid || ktime_get_boottime_seconds() - s.timestamp > 15)
		return -ENODATA;
	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY) {
		if (psy->desc->type == POWER_SUPPLY_TYPE_USB &&
		    prop == POWER_SUPPLY_PROP_VOLTAGE_NOW) {
			if (!s.vbus_valid)
				return -ENODATA;
			v->intval = s.vbus_uv;
			return 0;
		}
		if (psy->desc->type == POWER_SUPPLY_TYPE_USB &&
		    (prop == POWER_SUPPLY_PROP_USB_TYPE || prop == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)) {
			if (!s.limits_valid)
				return -ENODATA;
			v->intval = prop == POWER_SUPPLY_PROP_USB_TYPE ? s.usb_type : s.icl;
			return 0;
		}
		if (prop != POWER_SUPPLY_PROP_ONLINE && prop != POWER_SUPPLY_PROP_PRESENT)
			return -EINVAL;
		v->intval = psy->desc->type == POWER_SUPPLY_TYPE_MAINS ? s.dc_online :
			(prop == POWER_SUPPLY_PROP_PRESENT ? s.usb_present : s.usb_online);
		return 0;
	}
	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT: v->intval = s.present; break;
	case POWER_SUPPLY_PROP_SCOPE: v->intval = POWER_SUPPLY_SCOPE_SYSTEM; break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (!s.limits_valid) return -ENODATA;
		v->intval = s.fcc; break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (!s.limits_valid) return -ENODATA;
		v->intval = s.fv; break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (!s.learned_valid) return -ENODATA;
		v->intval = s.learned; break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (!s.learned_valid || !s.soc_valid) return -ENODATA;
		v->intval = DIV_ROUND_CLOSEST(s.learned * s.capacity, 100); break;
	case POWER_SUPPLY_PROP_STATUS: v->intval = s.status; break;
	case POWER_SUPPLY_PROP_HEALTH: v->intval = s.health; break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE: v->intval = s.type; break;
	case POWER_SUPPLY_PROP_TECHNOLOGY: v->intval = POWER_SUPPLY_TECHNOLOGY_LION; break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (!s.soc_valid) return -ENODATA;
		v->intval = s.capacity; break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!s.design_valid) return -ENODATA;
		v->intval = s.design; break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!s.gauge_valid) return -ENODATA;
		v->intval = s.uv; break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!s.gauge_valid) return -ENODATA;
		v->intval = s.ua; break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!s.gauge_valid) return -ENODATA;
		v->intval = s.temp; break;
	default: return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc h918_battery_desc = {
	.name = "h918-battery", .type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = h918_bat_props, .num_properties = ARRAY_SIZE(h918_bat_props),
	.get_property = h918_get,
};
static const struct power_supply_desc h918_usb_desc = {
	.name = "h918-usb", .type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) | BIT(POWER_SUPPLY_USB_TYPE_CDP),
	.properties = h918_usb_props, .num_properties = ARRAY_SIZE(h918_usb_props),
	.get_property = h918_get,
};
static const struct power_supply_desc h918_dc_desc = {
	.name = "h918-dc", .type = POWER_SUPPLY_TYPE_MAINS,
	.properties = h918_input_props, .num_properties = ARRAY_SIZE(h918_input_props),
	.get_property = h918_get,
};

static void h918_sample(struct h918_power *p)
{
	struct h918_sample s = {};
	int ret;

	ret = h918_status(p, &s);
	if (ret)
		dev_warn_ratelimited(p->dev, "POWER01: charger status read failed: %d\n", ret);
	else {
		h918_limits(p, &s);
		ret = s.present ? h918_gauge(p, &s) : 0;
		if (ret)
			dev_warn_ratelimited(p->dev, "POWER01: FG sample failed: %d\n", ret);
		/* The charger phase may be FAST while system load exceeds input
		 * power. Report net battery discharge using the validated gauge
		 * sign; keep the line supply ONLINE and charge phase unchanged.
		 * A small deadband avoids flipping state around zero current.
		 */
		if (s.present && s.gauge_valid && s.ua < -50000 &&
		    s.status == POWER_SUPPLY_STATUS_CHARGING)
			s.status = POWER_SUPPLY_STATUS_DISCHARGING;
		h918_vbus(p, &s);
	}
	s.timestamp = ktime_get_boottime_seconds();
	mutex_lock(&p->lock);
	if (s.limits_valid && (!p->sample.limits_valid ||
	    s.usb_present != p->sample.usb_present || s.input != p->sample.input ||
	    s.hvdcp != p->sample.hvdcp || s.aicl != p->sample.aicl))
		dev_info(p->dev, "POWER01: USB present=%d online=%d type=%d input=%#x HVDCP=%#x ICL=%duA AICL=%duA FCC=%duA FV=%duV\n",
			 s.usb_present, s.usb_online, s.usb_type, s.input, s.hvdcp,
			 s.icl, s.aicl, s.fcc, s.fv);
	p->sample = s;
	mutex_unlock(&p->lock);
}

static void h918_poll(struct work_struct *work)
{
	struct h918_power *p = container_of(to_delayed_work(work), struct h918_power, work);

	h918_sample(p);
	power_supply_changed(p->battery);
	power_supply_changed(p->usb);
	power_supply_changed(p->dc);
	schedule_delayed_work(&p->work, msecs_to_jiffies(5000));
}

static void h918_cancel(void *data)
{
	struct h918_power *p = data;

	cancel_delayed_work_sync(&p->work);
}

/* USBC04: PMI8996 full SMBCHG, vendor qpnp-smbcharger.c. No PD voltage changes. */
static const struct { unsigned int reg, mask, val; } otg_settings[] = {
	{ 0x16e2, BIT(2), 0 }, /* FLASH_ICL_DISABLE_WA: keep ICL loop enabled */
	{ 0x11f6, BIT(2), BIT(2) }, /* disable pulse skipping */
	{ 0x12f6, 3, 3 }, /* LG switching frequency */
	{ 0x11f2, 3, 1 }, /* 2.9 V UVLO */
	{ 0x11f3, 3, 1 }, /* 600 mA hardware limit; advertise default USB current */
};

static int h918_otg_secure(struct h918_power *p, unsigned int reg,
			   unsigned int mask, unsigned int val)
{
	unsigned int old;
	int ret = regmap_read(p->map, reg, &old);

	if (ret)
		return ret;
	ret = regmap_write(p->map, (reg & ~0xff) + 0xd0, 0xa5);
	if (ret)
		return ret;
	return regmap_write(p->map, reg, (old & ~mask) | (val & mask));
}

/* Caller holds otg_lock. Restore only the settings owned by this driver. */
static int h918_otg_off(struct h918_power *p)
{
	int ret, err;
	unsigned int v;

	ret = regmap_update_bits(p->map, 0x1242, BIT(0), 0);
	if (ret)
		return ret;
	ret = regmap_read(p->map, 0x1242, &v);
	if (ret || (v & BIT(0)))
		return ret ?: -EIO;
	while (p->otg_saved_count) {
		unsigned int i = p->otg_saved_count - 1;

		err = h918_otg_secure(p, otg_settings[i].reg,
				otg_settings[i].mask, p->otg_saved[i]);
		if (err) {
			dev_err(p->dev, "USBC04 restore %#x failed: %d\n", otg_settings[i].reg, err);
			return err;
		}
		p->otg_saved_count--;
	}
	return 0;
}

static int h918_otg_enable(struct regulator_dev *rdev)
{
	struct h918_power *p = rdev_get_drvdata(rdev);
	unsigned int usb, input, cmd, bat, v, i;
	int ret;

	mutex_lock(&p->otg_lock);
	if (p->otg_saved_count) {
		ret = -EBUSY;
		goto out;
	}
	/* Fail closed on an already active source or sensed external VBUS.
	 * USBIN RT status + input status are not a precision vSafe0V ADC.
	 * Caller must also establish live, unambiguous Type-C source attach.
	 */
	ret = regmap_read(p->map, 0x1242, &cmd);
	if (ret) goto out;
	ret = regmap_read(p->map, 0x1310, &usb);
	if (ret) goto out;
	ret = regmap_read(p->map, 0x130d, &input);
	if (ret) goto out;
	ret = regmap_read(p->map, 0x1210, &bat);
	if (ret) goto out;
	ret = regmap_read(p->map, 0x11f1, &v);
	if (ret) goto out;
	if ((cmd & 1) || (usb & (BIT(2) | BIT(1))) || !(usb & BIT(0)) ||
	    (input & GENMASK(5, 3)) || (bat & (BIT(6)|BIT(7)|BIT(4)|BIT(0)|BIT(2))) ||
	    ((v & GENMASK(3,2)) == 4)) {
		dev_warn(p->dev, "USBC04 boost blocked cmd=%02x usb=%02x input=%02x bat=%02x cfg=%02x\n", cmd, usb, input, bat, v);
		ret = -EBUSY;
		goto out;
	}
	mutex_lock(&p->lock);
	ret = (!p->sample.gauge_valid || p->sample.uv < 3400000 ||
	       ktime_get_boottime_seconds() - p->sample.timestamp > 15) ? -EAGAIN : 0;
	mutex_unlock(&p->lock);
	if (ret) goto out;
	for (i = 0; i < ARRAY_SIZE(otg_settings); i++) {
		ret = regmap_read(p->map, otg_settings[i].reg, &v);
		if (ret) goto rollback;
		p->otg_saved[i] = v;
		p->otg_saved_count = i + 1;
		ret = h918_otg_secure(p, otg_settings[i].reg, otg_settings[i].mask,
				      otg_settings[i].val);
		if (ret) goto rollback;
		if (i == 1) msleep(20);
	}
	/* Recheck after configuration, before enabling boost. */
	ret = regmap_read(p->map, 0x1310, &usb);
	if (ret) goto rollback;
	ret = regmap_read(p->map, 0x130d, &input);
	if (ret) goto rollback;
	if ((usb & (BIT(2)|BIT(1))) || !(usb & BIT(0)) || (input & GENMASK(5,3))) {
		ret = -EBUSY;
		goto rollback;
	}
	ret = regmap_update_bits(p->map, 0x1242, BIT(0), BIT(0));
	if (ret) goto rollback;
	ret = regmap_read(p->map, 0x1242, &v);
	if (ret || !(v & 1)) { ret = ret ?: -EIO; goto rollback; }
	dev_info(p->dev, "USBC04 OTG boost enabled, limit 600mA\n");
	goto out;
rollback:
	if (h918_otg_off(p))
		dev_err(p->dev, "USBC04 OTG rollback failed\n");
out:
	mutex_unlock(&p->otg_lock);
	return ret;
}

static int h918_otg_disable(struct regulator_dev *rdev)
{
	struct h918_power *p = rdev_get_drvdata(rdev);
	int ret;
	mutex_lock(&p->otg_lock);
	ret = h918_otg_off(p);
	mutex_unlock(&p->otg_lock);
	dev_info(p->dev, "USBC04 OTG disable ret=%d\n", ret);
	return ret;
}

static int h918_otg_is_enabled(struct regulator_dev *rdev)
{
	struct h918_power *p = rdev_get_drvdata(rdev);
	unsigned int v;
	int ret = regmap_read(p->map, 0x1242, &v);
	return ret ?: !!(v & BIT(0));
}

static const struct regulator_ops h918_otg_ops = {
	.enable = h918_otg_enable, .disable = h918_otg_disable,
	.is_enabled = h918_otg_is_enabled,
};
static const struct regulator_desc h918_otg_desc = {
	.name = "h918-otg-vbus", .type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE, .ops = &h918_otg_ops,
	.n_voltages = 1, .fixed_uV = 5000000,
};

static irqreturn_t h918_otg_fault(int irq, void *data)
{
	struct h918_power *p = data;
	mutex_lock(&p->otg_lock);
	if (p->otg_saved_count) {
		dev_err(p->dev, "USBC04 OTG fault IRQ %d, disabling boost; no automatic retry\n", irq);
		if (h918_otg_off(p))
			dev_err(p->dev, "USBC04 emergency boost disable failed\n");
	}
	mutex_unlock(&p->otg_lock);
	return IRQ_HANDLED;
}

static int h918_otg_register(struct platform_device *pdev, struct h918_power *p)
{
	struct regulator_config cfg = { .dev = p->dev, .driver_data = p };
	struct regulator_dev *rdev;
	struct device_node *np;
	unsigned int v;
	int ret, irq, i;
	static const char * const names[] = { "otg-fail", "otg-oc" };

	mutex_init(&p->otg_lock);
	ret = regmap_read(p->map, 0x1105, &v);
	if (ret || v != 8)
		return dev_err_probe(p->dev, ret ?: -ENODEV, "USBC04 unexpected OTG subtype\n");
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		irq = platform_get_irq_byname(pdev, names[i]);
		if (irq < 0) return irq;
		ret = devm_request_threaded_irq(p->dev, irq, NULL, h918_otg_fault,
						IRQF_ONESHOT, names[i], p);
		if (ret) return ret;
	}
	np = of_get_child_by_name(p->dev->of_node, "otg-vbus");
	if (!np) return -ENODEV;
	cfg.of_node = np;
	cfg.init_data = of_get_regulator_init_data(p->dev, np, &h918_otg_desc);
	if (!cfg.init_data) { of_node_put(np); return -EINVAL; }
	rdev = devm_regulator_register(p->dev, &h918_otg_desc, &cfg);
	of_node_put(np);
	return PTR_ERR_OR_ZERO(rdev);
}

static int h918_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct h918_power *p;
	unsigned int v;
	int ret, i;
	static const struct { unsigned int base, subtype; } id[] = {
		{ FG_SOC, 9 }, { FG_BATT, 10 }, { FG_MEM, 12 },
		{ CHGR, 1 }, { BATIF, 3 }, { USBIN, 4 }, { DCIN, 5 }, { MISC, 7 },
	};
	static char *supplied_to[] = { "h918-battery" };

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->map = dev_get_regmap(dev->parent, NULL);
	if (!p->map)
		return -EPROBE_DEFER;
	ret = regmap_read(p->map, 0x105, &v);
	if (ret)
		return ret;
	if (v != 0x13)
		return dev_err_probe(dev, -ENODEV, "POWER01: unexpected PMIC subtype %#x\n", v);
	for (i = 0; i < ARRAY_SIZE(id); i++) {
		ret = regmap_read(p->map, id[i].base + 5, &v);
		if (ret)
			return ret;
		if (v != id[i].subtype)
			return dev_err_probe(dev, -ENODEV, "POWER01: block %#x subtype %#x expected %#x\n",
					     id[i].base, v, id[i].subtype);
	}
	ret = regmap_read(p->map, FG_MEM + 1, &v);
	if (ret)
		return ret;
	if (v != 3)
		return dev_err_probe(dev, -ENODEV, "POWER01: unsupported MEMIF digital revision %u\n", v);
	mutex_init(&p->lock);
	INIT_DELAYED_WORK(&p->work, h918_poll);
	h918_sample(p);
	cfg.drv_data = p;
	p->battery = devm_power_supply_register(dev, &h918_battery_desc, &cfg);
	if (IS_ERR(p->battery))
		return PTR_ERR(p->battery);
	cfg.supplied_to = supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(supplied_to);
	p->usb = devm_power_supply_register(dev, &h918_usb_desc, &cfg);
	if (IS_ERR(p->usb))
		return PTR_ERR(p->usb);
	p->dc = devm_power_supply_register(dev, &h918_dc_desc, &cfg);
	if (IS_ERR(p->dc))
		return PTR_ERR(p->dc);
	ret = h918_otg_register(pdev, p);
	if (ret)
		return dev_err_probe(dev, ret, "USBC04 OTG registration\n");
	ret = devm_add_action_or_reset(dev, h918_cancel, p);
	if (ret)
		return ret;
	dev_info(dev, "POWER01: PMI8996 MEMIF rev3; charger status=%d FG sample=%d SOC=%d; telemetry and USBC04 OTG regulator\n",
		 p->sample.status_valid, p->sample.gauge_valid, p->sample.soc_valid);
	schedule_delayed_work(&p->work, msecs_to_jiffies(5000));
	return 0;
}

static const struct of_device_id h918_match[] = {
	{ .compatible = "lge,h918-pmi8996-power" }, {}
};
MODULE_DEVICE_TABLE(of, h918_match);
static struct platform_driver h918_driver = {
	.probe = h918_probe,
	.driver = { .name = "h918-pmi8996-power", .of_match_table = h918_match },
};
module_platform_driver(h918_driver);
MODULE_DESCRIPTION("LG H918 PMI8996 retained profile and SMBCHG telemetry");
MODULE_LICENSE("GPL");

MODULE_IMPORT_NS("IIO_CONSUMER");

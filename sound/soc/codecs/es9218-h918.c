// SPDX-License-Identifier: GPL-2.0-only
/* LG Elsa ES9218 PCM bring-up, derived from LG/ESS downstream sequences.
 * Rev B (ES9218VA) only; no impedance detection, DoP or high-voltage mode.
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/pcm_params.h>
#include <sound/tlv.h>

struct ess {
 struct device *dev;
 struct regmap *map;
 struct gpio_desc *power, *reset, *mode;
 struct mutex lock;
 unsigned int vol[2];
 bool active, powered, pumps, hifi, bypass;
};
/* Register addresses and sequencing from LG's ES9218 rev-B driver. */
struct step { u8 reg, val, ms; };
#define W(r,v) {r,v,0}
#define D(r,v,d) {r,v,d}
static const struct step cp_on[] = {
 W(26,1), W(46,0x80), W(47,0x18), W(47,0x58), W(52,1), D(45,0x18,3),
};
static const struct step pcm_init[] = {
 W(5,0x75), W(7,0xa0), W(11,0x90), W(13,0), W(27,0xc4), W(29,5),
 W(1,0x80), /* I2S: 32-bit slots, 24 valid PCM bits */
 W(17,0x9d), W(18,0xfc), W(19,0xd6), W(20,0x78),
 W(3,0x4f), /* normal 32-ohm analog attenuation */
};
static const struct step hifi_a[] = {
 W(14,6), W(6,0x47), W(45,0xcc), W(47,0x68), W(48,1), W(46,0x80),
 D(47,0x7f,5), D(45,0xdc,2), W(45,0xfc), W(47,0x78), W(46,0x81), D(32,2,8),
};
static const struct step hifi_b[] = {
 W(47,0x58), W(48,0x41), D(14,0x87,50), W(46,0x83), W(46,3),
};
static const struct step hifi_off[] = {
 W(45,0x7c), W(47,0x78), W(48,0x41), W(14,0x86), W(46,0x81),
};
static const struct step cp_off[] = {
 W(45,0x98), W(47,0x78), W(46,0x80),
};
static int seq(struct ess *e, const struct step *s, size_t n)
{
 int ret;
 while (n--) {
  ret = regmap_write(e->map,s->reg,s->val);
  if (ret) return ret;
  if (s->ms) msleep(s->ms);
  s++;
 }
 return 0;
}
#define RUN(e,s) seq(e,s,ARRAY_SIZE(s))
static void hard_off(struct ess *e)
{
 gpiod_set_value_cansleep(e->reset,1); /* logical reset asserted */
 gpiod_set_value_cansleep(e->mode,0);
 msleep(10);
 gpiod_set_value_cansleep(e->power,0);
 e->active=e->powered=e->pumps=e->hifi=e->bypass=false;
}
static int charge_start(struct ess *e)
{
 int ret;
 gpiod_set_value_cansleep(e->reset,0);
 usleep_range(1000,1500);
 ret=RUN(e,cp_on);
 if (ret) return ret;
 e->pumps=true;
 gpiod_set_value_cansleep(e->mode,1);
 gpiod_set_value_cansleep(e->reset,1);
 return 0;
}
static int volume_apply(struct ess *e)
{
 int ret=regmap_write(e->map,15,255-e->vol[0]);
 return ret ? ret : regmap_write(e->map,16,255-e->vol[1]);
}
static int stop_locked(struct ess *e)
{
 int ret=0;
 if (!e->powered) return 0;
 if (e->hifi) {
  if ((ret=RUN(e,hifi_off))) goto out;
  gpiod_set_value_cansleep(e->mode,0);
  if ((ret=regmap_write(e->map,14,7))) goto out;
  msleep(50);
  if ((ret=regmap_write(e->map,48,1))) goto out;
  if ((ret=regmap_write(e->map,32,0))) goto out;
  gpiod_set_value_cansleep(e->reset,1);
  if ((ret=charge_start(e))) goto out;
 }
 if (e->pumps) {
  gpiod_set_value_cansleep(e->reset,0);
  usleep_range(1000,1500);
  if ((ret=RUN(e,cp_off))) goto out;
  gpiod_set_value_cansleep(e->mode,0);
  if ((ret=regmap_write(e->map,47,0x58))) goto out;
  if ((ret=regmap_write(e->map,45,0))) goto out;
  msleep(10);
  if ((ret=regmap_write(e->map,47,0x18))) goto out;
  msleep(3);
 }
out:
 hard_off(e);
 if (ret) dev_err(e->dev,"ES9218 shutdown I2C error: %d\n",ret);
 return ret;
}
/* Cold OFF -> low-power bypass. Called with e->lock held.
 * LG Rev-B chargepump_start ends with GPIO2 high and RESETb low.
 */
static int power_to_lpb_locked(struct ess *e)
{
 unsigned int id;
 int ret;
 if (e->powered) return -EBUSY;
 gpiod_set_value_cansleep(e->mode,0);
 gpiod_set_value_cansleep(e->power,1);
 e->powered=true;
 msleep(10);
 gpiod_set_value_cansleep(e->reset,0);
 usleep_range(1000,1500);
 ret=regmap_read(e->map,64,&id);
 if (ret) goto fail;
 dev_info(e->dev,"ES9218 CHIPSTATUS=%#x\n",id);
 if ((id & 0xf8)!=0xc8) { ret=-ENODEV; goto fail; }
 ret=charge_start(e);
 if (ret) goto fail;
 return 0;
fail:
 stop_locked(e);
 return ret;
}

static int start_locked(struct ess *e)
{
 int ret;
 if (e->bypass) return -EBUSY;
 if (e->active) return 0;
 ret=power_to_lpb_locked(e);
 if (ret) return ret;
 gpiod_set_value_cansleep(e->reset,0);
 usleep_range(1000,1500);
 ret=RUN(e,pcm_init); if (ret) goto fail;
 ret=volume_apply(e); if (ret) goto fail;
 ret=RUN(e,hifi_a); if (ret) goto fail;
 gpiod_set_value_cansleep(e->mode,0);
 msleep(8);
 ret=RUN(e,hifi_b); if (ret) goto fail;
 gpiod_set_value_cansleep(e->mode,1);
 e->hifi=e->active=true;
 dev_info(e->dev,"ES9218 HiFi1 active, 192kHz stereo S24_LE (32-bit I2S slots)\n");
 return 0;
fail:
 dev_err(e->dev,"ES9218 start failed: %d\n",ret);
 stop_locked(e);
 return ret;
}
static int dac_event(struct snd_soc_dapm_widget *w,struct snd_kcontrol *k,int event)
{
 struct ess *e=snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
 int ret;
 mutex_lock(&e->lock);
 if (event == SND_SOC_DAPM_POST_PMU)
  ret=start_locked(e);
 else
  ret=e->hifi ? stop_locked(e) : 0;
 mutex_unlock(&e->lock);
 return ret;
}
/* LPB supply is sequenced before Tasha headphone PA power-up and
 * released after the analog path powers down. Never switch GPIO2 live
 * between conflicting digital and analog streams.
 */
static int bypass_event(struct snd_soc_dapm_widget *w,struct snd_kcontrol *k,int event)
{
 struct ess *e=snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
 int ret=0;
 mutex_lock(&e->lock);
 if (event == SND_SOC_DAPM_PRE_PMU) {
  if (e->hifi || e->active) {
   ret=-EBUSY;
  } else if (!e->bypass) {
   ret=power_to_lpb_locked(e);
   if (!ret) {
    e->bypass=true;
    dev_info(e->dev,"ES9218 LPB active: RESETb low, GPIO2 high\n");
   }
  }
 } else if (event == SND_SOC_DAPM_POST_PMD && e->bypass) {
  ret=stop_locked(e);
  if (!ret) dev_info(e->dev,"ES9218 LPB off\n");
 }
 if (ret) dev_err(e->dev,"ES9218 LPB event %d failed: %d\n",event,ret);
 mutex_unlock(&e->lock);
 return ret;
}
static int vol_get(struct snd_kcontrol *k,struct snd_ctl_elem_value *u)
{
 struct ess *e=snd_soc_component_get_drvdata(snd_kcontrol_chip(k));
 mutex_lock(&e->lock);
 u->value.integer.value[0]=e->vol[0]; u->value.integer.value[1]=e->vol[1];
 mutex_unlock(&e->lock); return 0;
}
static int vol_put(struct snd_kcontrol *k,struct snd_ctl_elem_value *u)
{
 struct ess *e=snd_soc_component_get_drvdata(snd_kcontrol_chip(k));
 long l=u->value.integer.value[0],r=u->value.integer.value[1];
 int ret=0;
 if (l<0 || l>231 || r<0 || r>231) return -EINVAL;
 mutex_lock(&e->lock);
 if (l!=e->vol[0] || r!=e->vol[1]) {
  unsigned int oldl=e->vol[0],oldr=e->vol[1];
  e->vol[0]=l; e->vol[1]=r;
  ret=e->active ? volume_apply(e) : 0;
  if (ret) { e->vol[0]=oldl; e->vol[1]=oldr; stop_locked(e); }
  else ret=1;
 }
 mutex_unlock(&e->lock); return ret;
}
static const DECLARE_TLV_DB_SCALE(vol_tlv,-12750,50,1);
static const struct snd_kcontrol_new controls[]={
 SOC_DOUBLE_EXT_TLV("ES9218 Headphone Playback Volume",SND_SOC_NOPM,0,8,231,0,vol_get,vol_put,vol_tlv),
};
static const struct snd_soc_dapm_widget widgets[]={
 SND_SOC_DAPM_DAC_E("ES9218 DAC","ES9218 Playback",SND_SOC_NOPM,0,0,dac_event,SND_SOC_DAPM_POST_PMU|SND_SOC_DAPM_PRE_PMD),
 SND_SOC_DAPM_OUTPUT("ES9218 HPOUT"),
 SND_SOC_DAPM_INPUT("ES9218 AUXL"),
 SND_SOC_DAPM_INPUT("ES9218 AUXR"),
 SND_SOC_DAPM_SUPPLY("ES9218 LPB Power",SND_SOC_NOPM,0,0,
                     bypass_event,SND_SOC_DAPM_PRE_PMU|SND_SOC_DAPM_POST_PMD),
 SND_SOC_DAPM_PGA("ES9218 Analog Bypass",SND_SOC_NOPM,0,0,NULL,0),
 SND_SOC_DAPM_OUTPUT("ES9218 LPB OUT"),
};
static const struct snd_soc_dapm_route routes[]={
 {"ES9218 HPOUT",NULL,"ES9218 DAC"},
 {"ES9218 Analog Bypass",NULL,"ES9218 AUXL"},
 {"ES9218 Analog Bypass",NULL,"ES9218 AUXR"},
 {"ES9218 Analog Bypass",NULL,"ES9218 LPB Power"},
 {"ES9218 LPB OUT",NULL,"ES9218 Analog Bypass"},
};
static int ess_params(struct snd_pcm_substream *s,struct snd_pcm_hw_params *p,struct snd_soc_dai *d)
{
 return params_rate(p)==192000 && params_channels(p)==2 && params_format(p)==SNDRV_PCM_FORMAT_S24_LE ? 0:-EINVAL;
}
static int ess_fmt(struct snd_soc_dai *d,unsigned int fmt)
{
 return (fmt&SND_SOC_DAIFMT_FORMAT_MASK)==SND_SOC_DAIFMT_I2S &&
  (fmt&SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK)==SND_SOC_DAIFMT_CBC_CFC ? 0:-EINVAL;
}
static const struct snd_soc_dai_ops ops={.hw_params=ess_params,.set_fmt=ess_fmt};
static struct snd_soc_dai_driver dai={
 .name="es9218-hifi", .playback={.stream_name="ES9218 Playback",.channels_min=2,.channels_max=2,.rates=SNDRV_PCM_RATE_192000,.formats=SNDRV_PCM_FMTBIT_S24_LE},.ops=&ops,
};
static const struct snd_soc_component_driver component={
 .controls=controls,.num_controls=ARRAY_SIZE(controls),.dapm_widgets=widgets,.num_dapm_widgets=ARRAY_SIZE(widgets),.dapm_routes=routes,.num_dapm_routes=ARRAY_SIZE(routes),.endianness=1,
};
static const struct regmap_config cfg={.reg_bits=8,.val_bits=8,.max_register=75,.cache_type=REGCACHE_NONE};
static void cleanup(void *p)
{
 struct ess *e=p;
 mutex_lock(&e->lock); stop_locked(e); mutex_unlock(&e->lock);
}
static int probe(struct i2c_client *c)
{
 struct ess *e=devm_kzalloc(&c->dev,sizeof(*e),GFP_KERNEL);
 int ret;
 if (!e) return -ENOMEM;
 e->dev=&c->dev; mutex_init(&e->lock); e->vol[0]=e->vol[1]=175;
 e->power=devm_gpiod_get(&c->dev,"power",GPIOD_OUT_LOW); if (IS_ERR(e->power)) return PTR_ERR(e->power);
 e->reset=devm_gpiod_get(&c->dev,"reset",GPIOD_OUT_HIGH); if (IS_ERR(e->reset)) return PTR_ERR(e->reset);
 e->mode=devm_gpiod_get(&c->dev,"hph-switch",GPIOD_OUT_LOW); if (IS_ERR(e->mode)) return PTR_ERR(e->mode);
 e->map=devm_regmap_init_i2c(c,&cfg); if (IS_ERR(e->map)) return PTR_ERR(e->map);
 i2c_set_clientdata(c,e);
 ret=devm_add_action_or_reset(&c->dev,cleanup,e); if (ret) return ret;
 dev_info(&c->dev,"ES9218 H918 codec registered; chip ID deferred until playback\n");
 return devm_snd_soc_register_component(&c->dev,&component,&dai,1);
}
static void shutdown(struct i2c_client *c) { cleanup(i2c_get_clientdata(c)); }
static const struct of_device_id match[]={ {.compatible="ess,es9218-h918"},{} };
MODULE_DEVICE_TABLE(of,match);
static struct i2c_driver es9218_h918_driver={.driver={.name="es9218-h918",.of_match_table=match},.probe=probe,.shutdown=shutdown};
module_i2c_driver(es9218_h918_driver);
MODULE_DESCRIPTION("LG H918 ES9218 rev-B ASoC PCM codec");
MODULE_LICENSE("GPL");

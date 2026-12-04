// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2018, Linaro Limited

#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "common.h"
#include "qdsp6/q6afe.h"

#define SLIM_MAX_TX_PORTS 16
#define SLIM_MAX_RX_PORTS 16
#define WCD9335_DEFAULT_MCLK_RATE	9600000

static int apq8096_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				      struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);

	/* Dedicated H918 speaker BE, matching the working downstream UCM.
	 * Keep the existing headphone/earpiece and capture links unchanged.
	 */
	if (rtd->dai_link->id == SLIMBUS_0_RX &&
	    !strcmp(rtd->dai_link->name, "H918 Speaker Playback")) {
		struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

		rate->min = rate->max = 192000;
		channels->min = channels->max = 1;
		snd_mask_none(fmt);
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S24_LE);
		return 0;
	}

	rate->min = rate->max = 48000;
	channels->min = channels->max = 2;

	return 0;
}

static int msm_snd_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	u32 rx_ch[SLIM_MAX_RX_PORTS], tx_ch[SLIM_MAX_TX_PORTS];
	u32 rx_ch_cnt = 0, tx_ch_cnt = 0;
	int ret = 0;

	ret = snd_soc_dai_get_channel_map(codec_dai,
				&tx_ch_cnt, tx_ch, &rx_ch_cnt, rx_ch);
	if (ret != 0 && ret != -ENOTSUPP) {
		pr_err("failed to get codec chan map, err:%d\n", ret);
		goto end;
	} else if (ret == -ENOTSUPP) {
		return 0;
	}

	if (rtd->dai_link->id == SLIMBUS_0_RX &&
	    !strcmp(rtd->dai_link->name, "H918 Speaker Playback")) {
		if (rx_ch_cnt != 1 || rx_ch[0] != 144) {
			dev_err(rtd->card->dev,
				"H918 speaker requires exactly RX0 on MIX1 (got %u channels)\n",
				rx_ch_cnt);
			return -EINVAL;
		}
		dev_info(rtd->card->dev,
			 "H918 speaker BE: %u Hz, %u bits, %u channel, SLIM slot %u\n",
			 params_rate(params), params_width(params), params_channels(params), rx_ch[0]);
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
						  rx_ch_cnt, rx_ch);
	else
		ret = snd_soc_dai_set_channel_map(cpu_dai, tx_ch_cnt, tx_ch,
						  0, NULL);
	if (ret != 0 && ret != -ENOTSUPP)
		pr_err("Failed to set cpu chan map, err:%d\n", ret);
	else if (ret == -ENOTSUPP)
		ret = 0;
end:
	return ret;
}

static const struct snd_soc_ops apq8096_ops = {
	.hw_params = msm_snd_hw_params,
};

static int apq8096_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);

	/*
	 * Codec SLIMBUS configuration
	 * RX1, RX2, RX3, RX4, RX5, RX6, RX7, RX8, RX9, RX10, RX11, RX12, RX13
	 * TX1, TX2, TX3, TX4, TX5, TX6, TX7, TX8, TX9, TX10, TX11, TX12, TX13
	 * TX14, TX15, TX16
	 */
	unsigned int rx_ch[SLIM_MAX_RX_PORTS] = {144, 145, 146, 147, 148, 149,
					150, 151, 152, 153, 154, 155, 156};
	unsigned int tx_ch[SLIM_MAX_TX_PORTS] = {128, 129, 130, 131, 132, 133,
					    134, 135, 136, 137, 138, 139,
					    140, 141, 142, 143};

	snd_soc_dai_set_channel_map(codec_dai, ARRAY_SIZE(tx_ch),
					tx_ch, ARRAY_SIZE(rx_ch), rx_ch);

	snd_soc_dai_set_sysclk(codec_dai, 0, WCD9335_DEFAULT_MCLK_RATE,
				SNDRV_PCM_STREAM_PLAYBACK);

	return 0;
}

/* AUDIO13: ESS is I2S, not a SLIMbus codec. */
static int h918_ess_fixup(struct snd_soc_pcm_runtime *rtd,
			  struct snd_pcm_hw_params *p)
{
	struct snd_interval *rate = hw_param_interval(p, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *ch = hw_param_interval(p, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(p, SNDRV_PCM_HW_PARAM_FORMAT);
	rate->min = rate->max = 192000;
	ch->min = ch->max = 2;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S24_LE);
	return 0;
}

static int h918_ess_init(struct snd_soc_pcm_runtime *rtd)
{
	unsigned int fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC;
	int ret;
	ret = snd_soc_dai_set_fmt(snd_soc_rtd_to_codec(rtd, 0), fmt);
	if (ret)
		return ret;
	/* CPU endpoint is clock provider (Q6AFE uses endpoint-relative fmt). */
	return snd_soc_dai_set_fmt(snd_soc_rtd_to_cpu(rtd, 0),
		SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_BP_FP);
}

static int h918_ess_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	int ret;
	ret = snd_soc_dai_set_sysclk(snd_soc_rtd_to_cpu(rtd, 0),
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT, 12288000, 0);
	if (!ret)
		dev_info(rtd->card->dev, "H918 ESS secondary MI2S BCLK 12288000 Hz (192kHz, 24-bit PCM, 32-bit slots)\n");
	return ret;
}

static void h918_ess_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	int ret = snd_soc_dai_set_sysclk(snd_soc_rtd_to_cpu(rtd, 0),
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT, 0, 0);
	if (ret)
		dev_warn(rtd->card->dev, "ESS BCLK disable failed: %d\n", ret);
}

static const struct snd_soc_ops h918_ess_ops = {
	.startup = h918_ess_startup,
	.shutdown = h918_ess_shutdown,
};

static void apq8096_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1 && link->id == SECONDARY_MI2S_RX &&
		    !strcmp(link->name, "H918 ESS Headphone Playback")) {
			link->be_hw_params_fixup = h918_ess_fixup;
			link->init = h918_ess_init;
			link->ops = &h918_ess_ops;
			continue;
		}
		if (link->no_pcm == 1) {
			link->be_hw_params_fixup = apq8096_be_hw_params_fixup;
			link->init = apq8096_init;
			link->ops = &apq8096_ops;
		}
	}
}

static int apq8096_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc_obj(dev, *card);
	if (!card)
		return -ENOMEM;

	card->driver_name = "apq8096";
	card->dev = dev;
	card->owner = THIS_MODULE;
	dev_set_drvdata(dev, card);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	apq8096_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id msm_snd_apq8096_dt_match[] = {
	{.compatible = "qcom,apq8096-sndcard"},
	{}
};

MODULE_DEVICE_TABLE(of, msm_snd_apq8096_dt_match);

static struct platform_driver msm_snd_apq8096_driver = {
	.probe  = apq8096_platform_probe,
	.driver = {
		.name = "msm-snd-apq8096",
		.of_match_table = msm_snd_apq8096_dt_match,
	},
};
module_platform_driver(msm_snd_apq8096_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("APQ8096 ASoC Machine Driver");
MODULE_LICENSE("GPL");

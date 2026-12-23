// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Otto Pflüger
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "sprd-card-common.h"

SND_SOC_DAILINK_DEFS(fe_fast_playback,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_FE_FAST_PLAYBACK")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(fe_capture_dsp,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_FE_CAPTURE_DSP")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(voice_hostless,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_FE_VOICE")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(voice_capture,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_FE_VOICE_CAPTURE")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_iis0,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_IIS0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_iis1,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_IIS1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_iis2,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_IIS2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be_iis3,
	DAILINK_COMP_ARRAY(COMP_CPU("VBC_IIS3")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static const struct snd_soc_pcm_stream voice_params = {
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min = 8000,
	.rate_max = 8000,
	.channels_min = 1,
	.channels_max = 1,
};

static struct snd_soc_dai_link ums9230_card_dai_links[] = {
	/* DPCM frontend */
	{
		.name = "FE_FAST_PLAYBACK",
		.stream_name = "FE_FAST_PLAYBACK",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(fe_fast_playback),
	},
	{
		.name = "FE_CAPTURE_DSP",
		.stream_name = "FE_CAPTURE_DSP",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(fe_capture_dsp),
	},

	/* Modem voice channels */
	{
		.name = "VOICE",
		.stream_name = "VOICE",
		.c2c_params = &voice_params,
		.num_c2c_params = 1,
		SND_SOC_DAILINK_REG(voice_hostless),
	},
	{
		.name = "VOICE_CAPTURE",
		.stream_name = "VOICE_CAPTURE",
		.capture_only = 1,
		SND_SOC_DAILINK_REG(voice_capture),
	},

	/* DPCM backend */
	{
		.name = "IIS0",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(be_iis0),
	},
	{
		.name = "IIS1",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(be_iis1),
	},
	{
		.name = "IIS2",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(be_iis2),
	},
	{
		.name = "IIS3",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(be_iis3),
	},
};

/* The P30 machine driver has one static card. */
static struct snd_soc_jack p30_jack;
static struct snd_soc_jack_pin p30_pin = {
	.pin = "Headphones",
	.mask = SND_JACK_HEADPHONE,
};
static struct regmap *p30_map;
static int p30_last, p30_reported;
static const struct { unsigned int reg, mask; } p30_detect[] = {
	/* SC2730 headset_eic_init, analog setup and input sampling only */
	{ 0x10d0, 0x8000 }, { 0x10d8, 0x0010 }, { 0x10d8, 0x0200 },
	{ 0x10d0, 0x0080 }, { 0x10d8, 0x8000 }, { 0x1008, 0x1000 },
	{ 0x1204, 0xfc00 },
};

static unsigned int p30_saved[ARRAY_SIZE(p30_detect)];
static void p30_poll(struct work_struct *work);
static DECLARE_DELAYED_WORK(p30_work, p30_poll);

static void p30_poll(struct work_struct *work)
{
	unsigned int status;
	int present;

	if (regmap_read(p30_map, 0x1184, &status)) {
		p30_last = -1;
	} else {
		/* ANA_STS0 measured 0xb800 inserted, 0x2000 removed.
		 * Test bit 12 independently of microphone identification.
		 */
		present = !!(status & BIT(12));
		if (present == p30_last && present != p30_reported) {
			p30_reported = present;
			snd_soc_jack_report(&p30_jack,
				present ? SND_JACK_HEADPHONE : 0, SND_JACK_HEADPHONE);
			pr_info("P30 headphone %s (ANA_STS0=%#x)\n",
				present ? "inserted" : "removed", status);
		}
		p30_last = present;
	}
	schedule_delayed_work(&p30_work, msecs_to_jiffies(200));
}

static void p30_restore(int n)
{
	while (n--) {
		regmap_update_bits(p30_map, p30_detect[n].reg,
				   p30_detect[n].mask, p30_saved[n]);
	}
	p30_map = NULL;
}

static int p30_card_remove(struct snd_soc_card *card)
{
	cancel_delayed_work_sync(&p30_work);
	if (p30_map)
		p30_restore(ARRAY_SIZE(p30_detect));
	return 0;
}

static int p30_card_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_component *c;
	int i, ret;

	for_each_card_components(card, c) {
		if (of_device_is_compatible(c->dev->of_node, "sprd,sc2730-audio-codec")) {
			p30_map = c->regmap;
			break;
		}
	}
	if (!p30_map) {
		dev_warn(card->dev, "SC2730 jack regmap missing\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(p30_detect); i++) {
		ret = regmap_read(p30_map, p30_detect[i].reg, &p30_saved[i]);
		if (ret)
			goto fail;
		ret = regmap_set_bits(p30_map, p30_detect[i].reg, p30_detect[i].mask);
		if (ret)
			goto fail;
	}
	ret = snd_soc_card_jack_new_pins(card, "Headphones", SND_JACK_HEADPHONE,
					 &p30_jack, &p30_pin, 1);
	if (ret)
		goto fail;
	p30_last = p30_reported = -1;
	schedule_delayed_work(&p30_work, 0);
	return 0;
fail:
	p30_restore(i);
	dev_warn(card->dev, "SC2730 jack unavailable: %d\n", ret);
	return 0;
}

static struct snd_soc_card ums9230_card = {
	.remove = p30_card_remove,
	.late_probe = p30_card_late_probe,
	.dai_link = ums9230_card_dai_links,
	.num_links = ARRAY_SIZE(ums9230_card_dai_links),
	.owner = THIS_MODULE,
};

static int ums9230_card_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card;
	int ret;

	card = &ums9230_card;
	card->dev = dev;

	ret = sprd_card_parse_of(card);
	if (ret)
		return ret;

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id ums9230_card_of_match[] = {
	{ .compatible = "sprd,ums9230-audio-card" },
	{ }
};
MODULE_DEVICE_TABLE(of, ums9230_card_of_match);

static struct platform_driver ums9230_card_driver = {
	.driver = {
		.name = "snd-soc-ums9230-card",
		.of_match_table = ums9230_card_of_match,
	},
	.probe = ums9230_card_probe,
};

module_platform_driver(ums9230_card_driver);

MODULE_DESCRIPTION("Unisoc ASoC Machine Driver");
MODULE_LICENSE("GPL");

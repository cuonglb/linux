// SPDX-License-Identifier: GPL-2.0
/*
 * Sound card for the Planet Cosmo Communicator: the SoC audio front end
 * (mt8183-afe-pcm, the MT6771 has the same block) wired to the MT6358 codec,
 * two mainline aw8738 pulse-mode speaker amplifiers, and MT6358 ACCDET jack
 * detection.
 *
 * Speakers are driven from the MT6358 headphone buffers (HPL/HPR Mux =
 * "Audio Playback") via Amp1/Amp2 (GPIO153, GPIO111 managed by aw8738).
 * Earpiece (MT6358 Receiver) and Secondary Mic (AIN2) are routed for VoIP
 * or future userspace VoLTE calls; headphone GPIO108/107 stay available as
 * mixer switches.
 */
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../../codecs/mt6358-accdet.h"

static int cosmo_playback_startup(struct snd_pcm_substream *substream)
{
	static const unsigned int rates[] = { 48000 };
	static const struct snd_pcm_hw_constraint_list constraints_rates = {
		.count = ARRAY_SIZE(rates),
		.list = rates,
	};
	static const unsigned int channels[] = { 2 };
	static const struct snd_pcm_hw_constraint_list constraints_channels = {
		.count = ARRAY_SIZE(channels),
		.list = channels,
	};
	struct snd_pcm_runtime *runtime = substream->runtime;

	snd_pcm_hw_constraint_list(runtime, 0, SNDRV_PCM_HW_PARAM_RATE,
				   &constraints_rates);
	runtime->hw.channels_max = 2;
	snd_pcm_hw_constraint_list(runtime, 0, SNDRV_PCM_HW_PARAM_CHANNELS,
				   &constraints_channels);
	runtime->hw.formats = SNDRV_PCM_FMTBIT_S16_LE;
	snd_pcm_hw_constraint_msbits(runtime, 0, 16, 16);

	return 0;
}

static const struct snd_soc_ops cosmo_playback_ops = {
	.startup = cosmo_playback_startup,
};

SND_SOC_DAILINK_DEFS(playback1,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(primary_codec,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6358-sound", "mt6358-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link cosmo_sound_dai_links[] = {
	/* FE */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		.ops = &cosmo_playback_ops,
		SND_SOC_DAILINK_REG(playback1),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture1),
	},
	/* BE */
	{
		.name = "Primary Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(primary_codec),
	},
};

enum { COSMO_GPIO_HP_EN, COSMO_GPIO_HP_CS, COSMO_GPIO_NUM };

static const char * const cosmo_gpio_names[COSMO_GPIO_NUM] = {
	"hp-en", "hp-cs",
};

struct cosmo_sound_priv {
	struct gpio_desc *gpio[COSMO_GPIO_NUM];
	bool on[COSMO_GPIO_NUM];
	struct snd_soc_component *accdet;
	struct snd_soc_jack hp_jack;
};

static int cosmo_gpio_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct cosmo_sound_priv *priv = snd_soc_card_get_drvdata(card);

	ucontrol->value.integer.value[0] = priv->on[kcontrol->private_value];
	return 0;
}

static int cosmo_gpio_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct cosmo_sound_priv *priv = snd_soc_card_get_drvdata(card);
	unsigned int i = kcontrol->private_value;
	bool on = !!ucontrol->value.integer.value[0];

	if (priv->on[i] == on)
		return 0;
	priv->on[i] = on;
	gpiod_set_value_cansleep(priv->gpio[i], on);
	return 1;
}

#define COSMO_GPIO_SWITCH(xname, xindex) \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	  .info = snd_ctl_boolean_mono_info, .get = cosmo_gpio_get, \
	  .put = cosmo_gpio_put, .private_value = xindex }

static const struct snd_soc_dapm_widget cosmo_sound_widgets[] = {
	SND_SOC_DAPM_SPK("Speakers", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_MIC("Built-in Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_MIC("Secondary Mic", NULL),
};

static const struct snd_kcontrol_new cosmo_sound_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speakers"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Built-in Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
	SOC_DAPM_PIN_SWITCH("Secondary Mic"),
	COSMO_GPIO_SWITCH("Headphone Enable Switch", COSMO_GPIO_HP_EN),
	COSMO_GPIO_SWITCH("Headphone Select Switch", COSMO_GPIO_HP_CS),
};

static struct snd_soc_jack_pin cosmo_jack_pins[] = {
	{ .pin = "Headphone",	.mask = SND_JACK_HEADPHONE },
	{ .pin = "Headset Mic",	.mask = SND_JACK_MICROPHONE },
};

static int cosmo_late_probe(struct snd_soc_card *card)
{
	struct cosmo_sound_priv *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!priv->accdet)
		return 0;

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack", SND_JACK_HEADSET,
					 &priv->hp_jack, cosmo_jack_pins,
					 ARRAY_SIZE(cosmo_jack_pins));
	if (ret)
		return dev_err_probe(card->dev, ret,
				     "Headset Jack create failed\n");

	return mt6358_accdet_enable_jack_detect(priv->accdet, &priv->hp_jack);
}

static struct snd_soc_card cosmo_sound_card = {
	.name = "cosmo",
	.owner = THIS_MODULE,
	.controls = cosmo_sound_controls,
	.num_controls = ARRAY_SIZE(cosmo_sound_controls),
	.dapm_widgets = cosmo_sound_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cosmo_sound_widgets),
	.dai_link = cosmo_sound_dai_links,
	.num_links = ARRAY_SIZE(cosmo_sound_dai_links),
	.fully_routed = true,
	.late_probe = cosmo_late_probe,
};

static int cosmo_get_accdet(struct device *dev, struct cosmo_sound_priv *priv)
{
	struct device_node *np;
	struct platform_device *accdet_pdev;

	priv->accdet = NULL;
	np = of_parse_phandle(dev->of_node, "mediatek,accdet", 0);
	if (!np)
		return 0;

	accdet_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!accdet_pdev)
		return -EPROBE_DEFER;

	priv->accdet = snd_soc_lookup_component(&accdet_pdev->dev, NULL);
	put_device(&accdet_pdev->dev);
	if (!priv->accdet)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the ACCDET component\n");
	return 0;
}

static int cosmo_sound_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &cosmo_sound_card;
	struct device_node *platform_node;
	struct snd_soc_dai_link *dai_link;
	struct cosmo_sound_priv *priv;
	int ret, i;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	for (i = 0; i < COSMO_GPIO_NUM; i++) {
		priv->gpio[i] = devm_gpiod_get_optional(&pdev->dev,
							cosmo_gpio_names[i],
							GPIOD_OUT_LOW);
		if (IS_ERR(priv->gpio[i]))
			return dev_err_probe(&pdev->dev, PTR_ERR(priv->gpio[i]),
					     "%s gpio\n", cosmo_gpio_names[i]);
	}

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "property 'mediatek,platform' missing\n");

	card->dev = &pdev->dev;
	snd_soc_card_set_drvdata(card, priv);

	ret = cosmo_get_accdet(&pdev->dev, priv);
	if (ret)
		goto out;

	for_each_card_prelinks(card, i, dai_link)
		dai_link->platforms->of_node = platform_node;

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		goto out;

	ret = snd_soc_of_parse_aux_devs(card, "audio-aux-devs");
	if (ret)
		goto out;

	ret = devm_snd_soc_register_card(&pdev->dev, card);
	if (ret)
		dev_err_probe(&pdev->dev, ret, "failed to register card\n");

out:
	of_node_put(platform_node);
	return ret;
}

static const struct of_device_id cosmo_sound_dt_match[] = {
	{ .compatible = "planet,cosmo-sound" },
	{}
};
MODULE_DEVICE_TABLE(of, cosmo_sound_dt_match);

static struct platform_driver cosmo_sound_driver = {
	.driver = {
		.name = "cosmo-sound",
		.of_match_table = cosmo_sound_dt_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = cosmo_sound_probe,
};
module_platform_driver(cosmo_sound_driver);

MODULE_DESCRIPTION("Planet Cosmo Communicator sound card (MT6771 AFE + MT6358 + AW8738)");
MODULE_LICENSE("GPL");

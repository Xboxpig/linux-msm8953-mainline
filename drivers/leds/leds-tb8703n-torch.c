// SPDX-License-Identifier: GPL-2.0-only
/*
 * TB8703N-M229 (run-20260819-a16-ui-hw): minimal torch-only driver for the
 * PMI8950 "qpnp-flash-led" v1 block (SPMI peripheral 0xd300).
 *
 * Mainline leds-qcom-flash only speaks the newer mvflash 3ch/4ch register
 * layout (PMI8998/PM8150+) and will not bind this hardware.  Rather than
 * port the whole 2.7k-line downstream driver, this exposes exactly the one
 * user-visible feature the mandate asks for: a torch, as a plain LED class
 * device (/sys/class/leds/led:torch_0), 15 current levels of ~13.3 mA each
 * (200 mA full scale, stock DT caps torch at 200 mA / runs it at 120 mA).
 *
 * Every register write below mirrors the stock 4.9 leds-qpnp-flash.c torch
 * path 1:1 (same masks, same order):
 *   on : unlock(0xD0=0xA5) -> TORCH(0xE4)=0 (enable) -> LED0 current ->
 *        MAX_CURRENT=0xF -> MODULE_ENABLE(0x46)=0x80 -> headroom-sense ch0
 *        on -> STROBE(0x47) LED0 sw-strobe on
 *   off: STROBE off -> ramp-down delay -> headroom-sense off ->
 *        unlock -> TORCH(0xE4)=3 (disable) -> MODULE_ENABLE=0x60 (default)
 * Torch mode draws from VPH_PWR directly; the downstream driver only votes
 * the charger boost (FLASH_ACTIVE) for the high-current FLASH mode, so no
 * charger/smbchg interaction is needed here at all.
 */

#include <linux/delay.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define FLASH_MAX_CURRENT(b)		((b) + 0x41)
#define FLASH_LED0_CURRENT(b)		((b) + 0x42)
#define FLASH_MODULE_ENABLE_CTRL(b)	((b) + 0x46)
#define FLASH_LED_STROBE_CTRL(b)	((b) + 0x47)
#define FLASH_HEADROOM(b)		((b) + 0x4a)
#define FLASH_STARTUP_DELAY(b)		((b) + 0x4b)
#define FLASH_VREG_OK_FORCE(b)		((b) + 0x4f)
#define FLASH_HDRM_SNS_ENABLE_CTRL0(b)	((b) + 0x5c)
#define FLASH_LED_UNLOCK_SECURE(b)	((b) + 0xd0)
#define FLASH_TORCH(b)			((b) + 0xe4)

#define FLASH_UNLOCK_SECURE_VAL		0xa5
#define FLASH_TORCH_MASK		0x03
#define FLASH_LED_TORCH_ENABLE		0x00
#define FLASH_LED_TORCH_DISABLE	0x03
#define FLASH_CURRENT_MASK		0x7f
#define FLASH_TORCH_MAX_LEVEL		0x0f
#define FLASH_MODULE_ENABLE_MASK	0xe0
#define FLASH_MODULE_ENABLE		0x80
#define FLASH_MODULE_CTRL_DEFAULT	0x60
#define FLASH_LED0_TRIGGER		BIT(7)
#define FLASH_STROBE_TYPE_HW		BIT(2)
#define FLASH_HDRM_SNS_MASK		0x81
#define FLASH_HDRM_SNS_ENABLE		0x81
#define FLASH_HDRM_SNS_DISABLE		0x01
#define FLASH_VREG_OK_FORCE_MASK	0xc0
#define FLASH_VREG_OK_HW		0x40	/* pmic-charger-support */
#define FLASH_HEADROOM_MASK		0x03
#define FLASH_HEADROOM_500MV		0x03	/* 500/100 - 2 */
#define FLASH_STARTUP_DLY_MASK		0x03
#define FLASH_STARTUP_DLY_128US	0x03

struct tb8703n_torch {
	struct led_classdev cdev;
	struct regmap *regmap;
	u32 base;
	struct mutex lock;
};

static int torch_write(struct tb8703n_torch *t, u16 addr, u8 mask, u8 val)
{
	return regmap_update_bits(t->regmap, addr, mask, val);
}

/* the secure unlock arms exactly one following secured-register write */
static int torch_secured_write(struct tb8703n_torch *t, u16 addr, u8 mask,
			       u8 val)
{
	int ret;

	ret = regmap_write(t->regmap, FLASH_LED_UNLOCK_SECURE(t->base),
			   FLASH_UNLOCK_SECURE_VAL);
	if (ret)
		return ret;
	return regmap_update_bits(t->regmap, addr, mask, val);
}

static int tb8703n_torch_off(struct tb8703n_torch *t)
{
	int ret;

	ret = torch_write(t, FLASH_LED_STROBE_CTRL(t->base),
			  FLASH_LED0_TRIGGER | FLASH_STROBE_TYPE_HW, 0);
	if (ret)
		return ret;
	/* FLASH_RAMP_DN_DELAY_US of the stock driver */
	usleep_range(2160, 2600);
	ret = torch_write(t, FLASH_HDRM_SNS_ENABLE_CTRL0(t->base),
			  FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_DISABLE);
	if (ret)
		return ret;
	ret = torch_secured_write(t, FLASH_TORCH(t->base), FLASH_TORCH_MASK,
				  FLASH_LED_TORCH_DISABLE);
	if (ret)
		return ret;
	return torch_write(t, FLASH_MODULE_ENABLE_CTRL(t->base),
			   FLASH_MODULE_ENABLE_MASK,
			   FLASH_MODULE_CTRL_DEFAULT);
}

static int tb8703n_torch_on(struct tb8703n_torch *t, u8 level)
{
	int ret;

	ret = torch_secured_write(t, FLASH_TORCH(t->base), FLASH_TORCH_MASK,
				  FLASH_LED_TORCH_ENABLE);
	if (ret)
		return ret;
	ret = torch_write(t, FLASH_LED0_CURRENT(t->base), FLASH_CURRENT_MASK,
			  level);
	if (ret)
		return ret;
	ret = torch_write(t, FLASH_MAX_CURRENT(t->base), FLASH_CURRENT_MASK,
			  FLASH_TORCH_MAX_LEVEL);
	if (ret)
		return ret;
	ret = torch_write(t, FLASH_MODULE_ENABLE_CTRL(t->base),
			  FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_ENABLE);
	if (ret)
		return ret;
	ret = torch_write(t, FLASH_HDRM_SNS_ENABLE_CTRL0(t->base),
			  FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_ENABLE);
	if (ret)
		return ret;
	/* sw strobe: mask covers the hw-strobe-type bit so it reads 0 */
	return torch_write(t, FLASH_LED_STROBE_CTRL(t->base),
			   FLASH_LED0_TRIGGER | FLASH_STROBE_TYPE_HW,
			   FLASH_LED0_TRIGGER);
}

static int tb8703n_torch_set(struct led_classdev *cdev,
			     enum led_brightness value)
{
	struct tb8703n_torch *t =
		container_of(cdev, struct tb8703n_torch, cdev);
	int ret;

	mutex_lock(&t->lock);
	if (value)
		ret = tb8703n_torch_on(t, (u8)value);
	else
		ret = tb8703n_torch_off(t);
	mutex_unlock(&t->lock);

	if (ret)
		dev_err(cdev->dev, "TB8703N-M229: torch %s failed: %d\n",
			value ? "on" : "off", ret);
	else
		pr_info("TB8703N-M229: torch level %d applied\n", value);

	return ret;
}

static int tb8703n_torch_probe(struct platform_device *pdev)
{
	struct tb8703n_torch *t;
	int ret;

	t = devm_kzalloc(&pdev->dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;

	t->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!t->regmap)
		return -ENODEV;

	ret = of_property_read_u32(pdev->dev.of_node, "reg", &t->base);
	if (ret)
		return ret;

	mutex_init(&t->lock);

	/* one-time module init, mirroring stock qpnp_flash_led_init_settings
	 * (only the registers that matter for torch)
	 */
	ret = torch_write(t, FLASH_MODULE_ENABLE_CTRL(t->base),
			  FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_CTRL_DEFAULT);
	ret = ret ?: torch_write(t, FLASH_LED_STROBE_CTRL(t->base),
				 0xc0, 0);
	ret = ret ?: torch_write(t, FLASH_HEADROOM(t->base),
				 FLASH_HEADROOM_MASK, FLASH_HEADROOM_500MV);
	ret = ret ?: torch_write(t, FLASH_STARTUP_DELAY(t->base),
				 FLASH_STARTUP_DLY_MASK,
				 FLASH_STARTUP_DLY_128US);
	ret = ret ?: torch_write(t, FLASH_VREG_OK_FORCE(t->base),
				 FLASH_VREG_OK_FORCE_MASK, FLASH_VREG_OK_HW);
	if (ret) {
		dev_err(&pdev->dev,
			"TB8703N-M229: flash block init failed: %d\n", ret);
		return ret;
	}

	t->cdev.name = "led:torch_0";
	t->cdev.max_brightness = FLASH_TORCH_MAX_LEVEL;	/* 15 x ~13.3 mA */
	t->cdev.brightness_set_blocking = tb8703n_torch_set;

	ret = devm_led_classdev_register(&pdev->dev, &t->cdev);
	if (ret)
		return ret;

	dev_info(&pdev->dev,
		 "TB8703N-M229: PMI8950 qpnp v1 torch ready @0x%04x (max %d)\n",
		 t->base, FLASH_TORCH_MAX_LEVEL);
	return 0;
}

static const struct of_device_id tb8703n_torch_of_match[] = {
	{ .compatible = "lenovo,tb8703n-torch" },
	{ }
};
MODULE_DEVICE_TABLE(of, tb8703n_torch_of_match);

static struct platform_driver tb8703n_torch_driver = {
	.driver = {
		.name = "tb8703n-torch",
		.of_match_table = tb8703n_torch_of_match,
	},
	.probe = tb8703n_torch_probe,
};
module_platform_driver(tb8703n_torch_driver);

MODULE_DESCRIPTION("TB8703N minimal PMI8950 qpnp-flash-led v1 torch driver");
MODULE_LICENSE("GPL");

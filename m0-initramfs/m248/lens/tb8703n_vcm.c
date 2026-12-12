// SPDX-License-Identifier: GPL-2.0-only
/* TB8703N M246 only. The shipped DT names this rear VCM as DW9719. */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-subdev.h>

#define VCM_DAC 0x02
#define VCM_MAX 1023
#define VCM_DEFAULT 160
#define VCM_STEP 16

struct tb_lens {
	struct i2c_client *client;
	struct regulator *supply;
	struct mutex lock;
	bool active;
	bool enabled;
	int inf, macro, low, high;
};

static int tb_position(struct tb_lens *v)
{
	int hi, lo;

	/* Sequential reads on this VCM return 0xff for the second byte. */
	hi = i2c_smbus_read_byte_data(v->client, VCM_DAC);
	if (hi < 0)
		return hi;
	if (hi > (VCM_MAX >> 8))
		return -EIO;
	lo = i2c_smbus_read_byte_data(v->client, VCM_DAC + 1);
	if (lo < 0)
		return lo;
	return (hi << 8) | lo;
}

/* A DAC write can be acknowledged while the last movement is still busy. */
static int tb_step(struct tb_lens *v, int next)
{
	int ret, attempt, pos;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = i2c_smbus_write_word_swapped(v->client, VCM_DAC, next);
		if (ret)
			return ret;
		usleep_range(4500, 5000);
		pos = tb_position(v);
		if (pos < 0)
			return pos;
		if (pos == next)
			return 0;
		usleep_range(4500, 5000);
	}
	dev_warn_ratelimited(&v->client->dev, "DAC read %d, expected %d\n", pos, next);
	return -EIO;
}

static int tb_move(struct tb_lens *v, int target)
{
	int pos = tb_position(v);
	int ret;

	if (pos < 0)
		return pos;
	if (target > v->high)
		return -ERANGE;
	while (pos != target) {
		pos += clamp(target - pos, -VCM_STEP, VCM_STEP);
		ret = tb_step(v, pos);
		if (ret)
			return ret;
	}
	return 0;
}

static int tb_disable(struct tb_lens *v)
{
	int ret = 0, err;

	if (v->active)
		ret = tb_move(v, 0);
	v->active = false;
	if (!v->enabled)
		return ret;
	err = regulator_disable(v->supply);
	if (!err)
		v->enabled = false;
	return err ?: ret;
}

static int tb_enable(struct tb_lens *v)
{
	int ret;

	if (v->active)
		return 0;
	if (!v->enabled) {
		ret = regulator_enable(v->supply);
		if (ret)
			return ret;
		v->enabled = true;
		usleep_range(5000, 6000);
	}
	/* Reject a real DW9719 and devices unlike the M246 probe. */
	ret = i2c_smbus_read_byte_data(v->client, 0);
	if (ret != 0) {
		if (ret > 0)
			ret = -ENODEV;
		goto fail;
	}
	ret = i2c_smbus_write_byte_data(v->client, 1, 0x39);
	if (ret)
		goto fail;
	ret = i2c_smbus_write_byte_data(v->client, 5, 0x4f);
	if (ret)
		goto fail;
	usleep_range(1000, 1500);
	ret = tb_position(v);
	if (ret < 0)
		goto fail;
	v->active = true;
	return 0;
fail:
	dev_err(&v->client->dev, "DW9718S init failed (%d)\n", ret);
	tb_disable(v);
	return ret;
}

static ssize_t active_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct tb_lens *v = dev_get_drvdata(dev);

	guard(mutex)(&v->lock);
	return sysfs_emit(buf, "%d\n", v->active);
}

static ssize_t active_store(struct device *dev, struct device_attribute *a,
			    const char *buf, size_t count)
{
	struct tb_lens *v = dev_get_drvdata(dev);
	bool active;
	int ret = kstrtobool(buf, &active);

	if (ret)
		return ret;
	guard(mutex)(&v->lock);
	ret = active ? tb_enable(v) : tb_disable(v);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(active);

static ssize_t focus_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct tb_lens *v = dev_get_drvdata(dev);
	int pos;

	guard(mutex)(&v->lock);
	if (!v->active)
		return -EHOSTDOWN;
	pos = tb_position(v);
	if (pos < 0)
		return pos;
	return sysfs_emit(buf, "%d\n", pos);
}

static ssize_t focus_store(struct device *dev, struct device_attribute *a,
			   const char *buf, size_t count)
{
	struct tb_lens *v = dev_get_drvdata(dev);
	int pos, ret = kstrtoint(buf, 10, &pos);

	if (ret)
		return ret;
	guard(mutex)(&v->lock);
	if (!v->active)
		return -EHOSTDOWN;
	if (pos < v->low || pos > v->high)
		return -ERANGE;
	ret = tb_move(v, pos);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(focus);

static ssize_t registers_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct tb_lens *v = dev_get_drvdata(dev);
	int ctrl, mode, pos;

	guard(mutex)(&v->lock);
	if (!v->active)
		return -EHOSTDOWN;
	ctrl = i2c_smbus_read_byte_data(v->client, 1);
	if (ctrl < 0)
		return ctrl;
	mode = i2c_smbus_read_byte_data(v->client, 5);
	if (mode < 0)
		return mode;
	pos = tb_position(v);
	if (pos < 0)
		return pos;
	return sysfs_emit(buf, "01=%02x 05=%02x dac=%d\n", ctrl, mode, pos);
}
static DEVICE_ATTR_RO(registers);

/* Sensor OTP access uses the stock Qtech page 0 read sequence. */
static int tb_otp_read(struct i2c_client *sensor, u16 reg, u8 *data, u16 len)
{
	u8 addr[] = { reg >> 8, reg & 0xff };
	struct i2c_msg msg[] = {
		{ .addr = sensor->addr, .len = sizeof(addr), .buf = addr },
		{ .addr = sensor->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret = i2c_transfer(sensor->adapter, msg, ARRAY_SIZE(msg));

	return ret < 0 ? ret : ret == ARRAY_SIZE(msg) ? 0 : -EIO;
}

static int tb_sensor_write(struct i2c_client *sensor, u16 reg, u8 value)
{
	u8 msg[] = { reg >> 8, reg & 0xff, value };
	int ret = i2c_master_send(sensor, msg, sizeof(msg));

	return ret < 0 ? ret : ret == sizeof(msg) ? 0 : -EIO;
}

static int tb_read_af(struct tb_lens *v, struct i2c_client *sensor)
{
	struct device *dev = &sensor->dev;
	u8 flag, data[5];
	int delta, inf, macro, slot, base, step, end, ret;

	ret = tb_otp_read(sensor, 0x321d, &flag, 1);
	if (ret)
		return ret;
	if ((flag & 0x30) == 0x10)
		slot = 1;
	else if ((flag & 0xc0) == 0x40)
		slot = 0;
	else {
		dev_warn(dev, "AF OTP invalid flag %#x\n", flag);
		ret = -ENODATA;
		return ret;
	}
	ret = tb_otp_read(sensor, 0x321e + 7 * slot, data, sizeof(data));
	if (ret)
		return ret;
	inf = (data[1] << 2) | (data[2] >> 6);
	macro = (data[3] << 2) | (data[4] >> 6);
	delta = macro - inf;
	/* Integer version of the stock Qtech 0.31 and 1.57 margins. */
	base = inf - DIV_ROUND_UP(31 * delta, 100);
	step = ((157 * delta / 100) * 128) / 536;
	end = base + step * 536 / 128;
	if (inf < 1 || macro <= inf || base < 0 || end < macro || end > VCM_MAX) {
		dev_warn(dev, "AF OTP out of range %d..%d\n", inf, macro);
		ret = -ERANGE;
		return ret;
	}
	v->inf = inf;
	v->macro = macro;
	v->low = base;
	v->high = end;
	return 0;
}

static int tb_read_page_zero(struct tb_lens *v, struct i2c_client *sensor)
{
	/* Stock tb8703-msm8953-camera-sensor-mtp.dtsi eeprom0 pages 1-7. */
	static const struct {
		u16 reg;
		u8 val;
	} setup[] = {
		{ 0x3302, 0x02 }, { 0x3303, 0x58 }, { 0x012a, 0x18 },
		{ 0x012b, 0x00 }, { 0x3300, 0x08 }, { 0x3200, 0x01 },
		{ 0x3202, 0x00 },
	};
	u8 old[ARRAY_SIZE(setup)], mode, chip[2];
	int i, ret, err;

	ret = tb_otp_read(sensor, 0, chip, sizeof(chip));
	if (ret)
		return ret;
	if (chip[0] != 0x02 || chip[1] != 0x19)
		return -ENODEV;
	ret = tb_otp_read(sensor, 0x0100, &mode, 1);
	if (ret)
		return ret;
	if (mode)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		ret = tb_otp_read(sensor, setup[i].reg, &old[i], 1);
		if (ret)
			return ret;
		if (setup[i].reg == 0x3200 && old[i])
			return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		ret = tb_sensor_write(sensor, setup[i].reg, setup[i].val);
		if (ret)
			goto restore;
		if (setup[i].reg == 0x3200 || setup[i].reg == 0x3202)
			usleep_range(1000, 1500);
	}
	ret = tb_read_af(v, sensor);
restore:
	while (i-- > 0) {
		err = tb_sensor_write(sensor, setup[i].reg, old[i]);
		if (err) {
			dev_err(&sensor->dev, "restore %#04x failed (%d)\n",
				setup[i].reg, err);
			ret = err;
			v->inf = 0;
			v->low = VCM_DEFAULT;
			v->high = VCM_DEFAULT;
		}
	}
	return ret;
}

static int tb_otp(struct tb_lens *v)
{
	struct device *dev;
	struct i2c_client *sensor;
	struct v4l2_subdev *sd;
	struct v4l2_subdev_state *state;
	int ret = -ENODEV;

	dev = device_find_child_by_name(&v->client->adapter->dev, "0-0010");
	if (!dev)
		return ret;
	device_lock(dev);
	sensor = i2c_verify_client(dev);
	if (!sensor || sensor->addr != 0x10 || !dev->driver ||
	    strcmp(dev->driver->name, "imx219") ||
	    !of_device_is_compatible(dev->of_node, "sony,imx219"))
		goto put;
	sd = i2c_get_clientdata(sensor);
	if (!sd)
		goto put;
	/* Serialize the standby-only operation against imx219_set_stream(). */
	state = v4l2_subdev_lock_and_get_active_state(sd);
	if (!state)
		goto put;
	ret = pm_runtime_resume_and_get(dev);
	if (!ret) {
		ret = tb_read_page_zero(v, sensor);
		pm_runtime_put_sync(dev);
	}
	v4l2_subdev_unlock_state(state);
put:
	device_unlock(dev);
	put_device(dev);
	return ret;
}

static ssize_t calibration_show(struct device *dev, struct device_attribute *a,
				char *buf)
{
	struct tb_lens *v = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&v->lock);
	if (!v->inf) {
		ret = tb_otp(v);
		if (ret)
			return ret;
	}
	return sysfs_emit(buf, "%d %d %d %d\n", v->low, v->inf, v->macro, v->high);
}
static DEVICE_ATTR_ADMIN_RO(calibration);

static struct attribute *tb_attrs[] = {
	&dev_attr_active.attr, &dev_attr_focus.attr, &dev_attr_registers.attr,
	&dev_attr_calibration.attr, NULL,
};
ATTRIBUTE_GROUPS(tb);

static int tb_probe(struct i2c_client *client)
{
	struct tb_lens *v;

	if (!of_device_is_compatible(of_root, "lenovo,tb8703n") ||
	    client->adapter->nr != 0 || client->addr != 0x0c ||
	    !of_node_name_eq(client->dev.of_node, "vcm"))
		return -ENODEV;
	v = devm_kzalloc(&client->dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->supply = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(v->supply))
		return PTR_ERR(v->supply);
	v->client = client;
	v->low = VCM_DEFAULT;
	v->high = VCM_DEFAULT;
	mutex_init(&v->lock);
	i2c_set_clientdata(client, v);
	return 0;
}

static void tb_remove(struct i2c_client *client)
{
	struct tb_lens *v = i2c_get_clientdata(client);

	guard(mutex)(&v->lock);
	if (tb_disable(v))
		dev_warn(&client->dev, "VCM park or power down failed\n");
}

static const struct of_device_id tb_of_match[] = {
	{ .compatible = "dongwoon,dw9719" },
	{ }
};
static struct i2c_driver tb_driver = {
	.driver = {
		.name = "tb8703n_dw9718s",
		.of_match_table = tb_of_match,
		.dev_groups = tb_groups,
	},
	.probe = tb_probe,
	.remove = tb_remove,
	.shutdown = tb_remove,
};
module_i2c_driver(tb_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TB8703N M246 rear DW9718S lens");

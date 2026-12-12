// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal driver for the Himax HX852xF touchscreen controller.
 *
 * The packet layout and power-on commands are derived from Lenovo's
 * TB8703N downstream HX8529-F65 driver.  Firmware flashing, vendor procfs
 * interfaces and background recovery work are intentionally not carried
 * over: the controller firmware is already present in flash.
 */

#include <linux/delay.h>
#include <linux/bitops.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define HX852XF_MAX_POINTS	10
#define HX852XF_EVENT_SIZE	56
#define HX852XF_EVENT_REG	0x86

struct hx852xf_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties props;
	struct gpio_desc *enable_gpio;
	struct regulator *vcc_i2c;
	struct delayed_work poll_work;
	struct mutex event_lock;
	unsigned int poll_interval_ms;
	u16 active_slots;
	u8 sensor_id;
	u64 empty_frames;
	u64 invalid_frames;
	u64 valid_frames;
	bool split_read_transfer;
	bool reported_empty_frame;
	bool reported_invalid_frame;
	bool reported_valid_frame;
};

static int hx852xf_read(struct hx852xf_ts *ts, u8 command, void *data,
			   size_t length)
{
	struct i2c_msg messages[] = {
		{
			.addr = ts->client->addr,
			.len = sizeof(command),
			.buf = &command,
		},
		{
			.addr = ts->client->addr,
			.flags = I2C_M_RD,
			.len = length,
			.buf = data,
		},
	};
	int error;

	if (ts->split_read_transfer) {
		/*
		 * TB8703N's QUP v2 path advances a pointer write but fails to
		 * complete the following repeated-start read. The HX852xF accepts
		 * a STOP between these phases, so keep the workaround opt-in by DT.
		 */
		error = i2c_transfer(ts->client->adapter, messages, 1);
		if (error != 1)
			return error < 0 ? error : -EIO;

		usleep_range(100, 200);
		error = i2c_transfer(ts->client->adapter, &messages[1], 1);
		if (error == 1)
			return 0;
	} else {
		error = i2c_transfer(ts->client->adapter, messages,
					     ARRAY_SIZE(messages));
		if (error == ARRAY_SIZE(messages))
			return 0;
	}

	return error < 0 ? error : -EIO;
}

static int hx852xf_write(struct hx852xf_ts *ts, const u8 *data, size_t length)
{
	struct i2c_msg message = {
		.addr = ts->client->addr,
		.len = length,
		.buf = (u8 *)data,
	};
	int error;

	error = i2c_transfer(ts->client->adapter, &message, 1);
	if (error == 1)
		return 0;

	return error < 0 ? error : -EIO;
}

static int hx852xf_write_command(struct hx852xf_ts *ts, u8 command)
{
	return hx852xf_write(ts, &command, sizeof(command));
}

static void hx852xf_power_off(void *data)
{
	struct hx852xf_ts *ts = data;

	regulator_disable(ts->vcc_i2c);
	if (ts->enable_gpio)
		gpiod_set_value_cansleep(ts->enable_gpio, 0);
}

static int hx852xf_power_on(struct hx852xf_ts *ts)
{
	int error;

	if (ts->enable_gpio)
		gpiod_set_value_cansleep(ts->enable_gpio, 1);

	error = regulator_enable(ts->vcc_i2c);
	if (error) {
		if (ts->enable_gpio)
			gpiod_set_value_cansleep(ts->enable_gpio, 0);
		return error;
	}

	error = devm_add_action_or_reset(&ts->client->dev, hx852xf_power_off,
					 ts);
	if (error)
		return error;

	/* Downstream waits for the 1.8 V rail and external 3.3 V switch. */
	msleep(130);
	return 0;
}

static int hx852xf_reset(struct hx852xf_ts *ts, struct gpio_desc *reset_gpio)
{
	gpiod_set_value_cansleep(reset_gpio, 0);
	msleep(20);
	gpiod_set_value_cansleep(reset_gpio, 1);
	msleep(20);

	return 0;
}

static int hx852xf_check_id(struct hx852xf_ts *ts)
{
	u8 id[3];
	int error;

	error = hx852xf_read(ts, 0xd1, id, sizeof(id));
	if (error)
		return error;

	if (id[0] != 0x06 || id[1] != 0x85 ||
	    (id[2] != 0x28 && id[2] != 0x29 && id[2] != 0x30)) {
		dev_err(&ts->client->dev, "unexpected controller id %*ph\n",
			(int)sizeof(id), id);
		return -ENODEV;
	}

	dev_info(&ts->client->dev, "HX852xF controller id %*ph\n",
		 (int)sizeof(id), id);
	return 0;
}

/*
 * HX8529-F65 boards identify their sensor matrix through two controller ID
 * pins.  The downstream TB8703N driver samples both pull states, restores the
 * selected pulls, then writes the resulting ID to the controller.  Without
 * this transaction the chip can answer I2C requests but emit all-0xff event
 * frames because no panel matrix is selected.
 */
static int hx852xf_select_sensor(struct hx852xf_ts *ts)
{
	u8 read_high;
	u8 read_low;
	u8 id0;
	u8 id1;
	u8 pull[3] = { 0x56, 0x02, 0x02 };
	u8 sensor[2];
	int error;

	error = hx852xf_write(ts, pull, sizeof(pull));
	if (error)
		return error;
	usleep_range(1000, 2000);

	error = hx852xf_read(ts, 0x57, &read_high, sizeof(read_high));
	if (error)
		return error;

	pull[1] = 0x01;
	pull[2] = 0x01;
	error = hx852xf_write(ts, pull, sizeof(pull));
	if (error)
		return error;
	usleep_range(1000, 2000);

	error = hx852xf_read(ts, 0x57, &read_low, sizeof(read_low));
	if (error)
		return error;

	if (!(read_high & BIT(0)))
		id0 = 0x02;
	else if (!(read_low & BIT(0)))
		id0 = 0x01;
	else
		id0 = 0x04;

	if (!(read_high & BIT(1)))
		id1 = 0x02;
	else if (!(read_low & BIT(1)))
		id1 = 0x01;
	else
		id1 = 0x04;

	/* Restore the pull levels selected by the two physical ID pins. */
	pull[1] = id0 == 0x04 ? 0x02 : 0x01;
	pull[2] = id1 == 0x04 ? 0x02 : 0x01;
	error = hx852xf_write(ts, pull, sizeof(pull));
	if (error)
		return error;
	usleep_range(1000, 2000);

	ts->sensor_id = (id1 << 4) | id0;
	sensor[0] = 0xf3;
	sensor[1] = ts->sensor_id;
	error = hx852xf_write(ts, sensor, sizeof(sensor));
	if (error)
		return error;
	usleep_range(1000, 2000);

	dev_info(&ts->client->dev,
		 "HX852xF sensor id 0x%02x (pull-high 0x%02x, pull-low 0x%02x)\n",
		 ts->sensor_id, read_high, read_low);
	return 0;
}

/*
 * F-series configuration-bank reads must be bracketed by 0x8c writes.  Apart
 * from recording the discovered geometry and IRQ mode, the reset to bank zero
 * is required before resuming normal sensing.
 */
static int hx852xf_read_config(struct hx852xf_ts *ts, u8 start, u8 *data,
				       size_t length)
{
	u8 select[] = { 0x8c, 0x11 };
	u8 address[] = { 0x8b, 0x00, start };
	u8 reset[] = { 0x8c, 0x00 };
	int error;
	int reset_error;

	error = hx852xf_write(ts, select, sizeof(select));
	if (error)
		return error;
	usleep_range(10000, 12000);

	error = hx852xf_write(ts, address, sizeof(address));
	if (!error) {
		usleep_range(10000, 12000);
		error = hx852xf_read(ts, 0x5a, data, length);
	}

	reset_error = hx852xf_write(ts, reset, sizeof(reset));
	usleep_range(10000, 12000);
	return error ? error : reset_error;
}

static int hx852xf_initialize(struct hx852xf_ts *ts)
{
	static const u8 configure[] = { 0x97, 0x06, 0x03 };
	static const u8 mode[] = { 0xa6, 0x11, 0x00 };
	static const u8 quiesce[] = { 0x83, 0x81, 0x82, 0x80 };
	static const unsigned int quiesce_delays[] = { 30, 50, 50, 50 };
	static const u8 resume[] = { 0x83, 0x81 };
	static const unsigned int resume_delays[] = { 30, 50 };
	u8 panel_info[12];
	u8 irq_info[10];
	int error;
	int i;

	error = hx852xf_select_sensor(ts);
	if (error)
		return error;

	error = hx852xf_write(ts, configure, sizeof(configure));
	if (error)
		return error;
	usleep_range(1000, 2000);

	error = hx852xf_write(ts, mode, sizeof(mode));
	if (error)
		return error;
	usleep_range(1000, 2000);

	/* Mirror the downstream F-series sense / configuration state machine. */
	for (i = 0; i < ARRAY_SIZE(quiesce); i++) {
		error = hx852xf_write_command(ts, quiesce[i]);
		if (error)
			return error;
		msleep(quiesce_delays[i]);
	}

	error = hx852xf_read_config(ts, 0x70, panel_info, sizeof(panel_info));
	if (error)
		return error;

	error = hx852xf_read_config(ts, 0x02, irq_info, sizeof(irq_info));
	if (error)
		return error;

	dev_info(&ts->client->dev,
		 "HX852xF config: rx=%u tx=%u points=%u xy-flags=0x%02x irq-mode=0x%02x raw=%*ph\n",
		 panel_info[0], panel_info[1], panel_info[2] >> 4, panel_info[4],
		 irq_info[1], (int)sizeof(panel_info), panel_info);

	for (i = 0; i < ARRAY_SIZE(resume); i++) {
		error = hx852xf_write_command(ts, resume[i]);
		if (error)
			return error;
		msleep(resume_delays[i]);
	}

	return 0;
}

static int hx852xf_register_input(struct hx852xf_ts *ts)
{
	struct input_dev *input;
	int error;

	input = devm_input_allocate_device(&ts->client->dev);
	if (!input)
		return -ENOMEM;

	input->name = "Himax HX852xF Touchscreen";
	input->id.bustype = BUS_I2C;

	input_set_capability(input, EV_KEY, BTN_TOUCH);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(input, true, &ts->props);

	error = input_mt_init_slots(input, HX852XF_MAX_POINTS,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	error = input_register_device(input);
	if (error)
		return error;

	ts->input = input;
	return 0;
}

static bool hx852xf_checksum_valid(const u8 *event)
{
	u8 checksum = 0;
	int i;

	for (i = 0; i < HX852XF_EVENT_SIZE; i++)
		checksum += event[i];

	return !checksum;
}

static bool hx852xf_touch_valid(struct hx852xf_ts *ts, const u8 *event,
				u16 active, u8 point_count)
{
	int i;

	if (point_count > HX852XF_MAX_POINTS ||
	    hweight16(active) != point_count)
		return false;

	for (i = 0; i < HX852XF_MAX_POINTS; i++) {
		u16 x;
		u16 y;

		if (!(active & BIT(i)))
			continue;

		x = ((u16)event[i * 4] << 8) | event[i * 4 + 1];
		y = ((u16)event[i * 4 + 2] << 8) | event[i * 4 + 3];
		if (x > input_abs_get_max(ts->input, ABS_MT_POSITION_X) ||
		    y > input_abs_get_max(ts->input, ABS_MT_POSITION_Y))
			return false;
	}

	return true;
}

static void hx852xf_process_event(struct hx852xf_ts *ts)
{
	u8 event[HX852XF_EVENT_SIZE];
	u16 active;
	u8 point_count;
	int error;
	int i;

	mutex_lock(&ts->event_lock);

	error = hx852xf_read(ts, HX852XF_EVENT_REG, event, sizeof(event));
	if (error) {
		dev_err_ratelimited(&ts->client->dev,
					"failed to read touch event: %d\n", error);
		goto out_unlock;
	}

	if (!hx852xf_checksum_valid(event)) {
		dev_dbg(&ts->client->dev, "discarding touch event with bad checksum\n");
		ts->invalid_frames++;
		if (!ts->reported_invalid_frame) {
			dev_info(&ts->client->dev,
				 "HX852xF first invalid event: checksum (invalid=%llu)\n",
				 ts->invalid_frames);
			ts->reported_invalid_frame = true;
		}
		goto out_unlock;
	}

	/* The legacy packet stores the count at byte 52 and slots at 53/54. */
	point_count = event[52] == 0xff ? 0 : event[52] & 0x0f;
	/*
	 * HX8529-F65 exposes a 16-bit finger bitmap while this panel has ten
	 * contacts. The unused high bits are set in valid packets (for example
	 * 0xf001 for slot 0), so only consume the advertised contact bits.
	 */
	active = (event[53] | ((u16)event[54] << 8)) &
		 GENMASK(HX852XF_MAX_POINTS - 1, 0);
	if (!point_count) {
		active = 0;
		ts->empty_frames++;
		if (!ts->reported_empty_frame) {
			dev_info(&ts->client->dev,
				 "HX852xF first empty event: count=0x%02x slots=0x%04x\n",
				 event[52], event[53] | ((u16)event[54] << 8));
			ts->reported_empty_frame = true;
		}
	} else if (!hx852xf_touch_valid(ts, event, active, point_count)) {
		dev_dbg(&ts->client->dev, "discarding invalid touch frame\n");
		ts->invalid_frames++;
		if (!ts->reported_invalid_frame) {
			dev_info(&ts->client->dev,
				 "HX852xF first invalid event: count=%u slots=0x%04x\n",
				 point_count, active);
			ts->reported_invalid_frame = true;
		}
		goto out_unlock;
	}

	if (!active && !ts->active_slots)
		goto out_unlock;

	if (active)
		ts->valid_frames++;
	if (active && !ts->reported_valid_frame) {
		dev_info(&ts->client->dev,
			 "HX852xF first valid event: count=%u slots=0x%04x\n",
			 point_count, active);
		ts->reported_valid_frame = true;
	}

	for (i = 0; i < HX852XF_MAX_POINTS; i++) {
		u16 x;
		u16 y;

		input_mt_slot(ts->input, i);
		if (!(active & BIT(i))) {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
			continue;
		}

		x = ((u16)event[i * 4] << 8) | event[i * 4 + 1];
		y = ((u16)event[i * 4 + 2] << 8) | event[i * 4 + 3];
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
				 event[HX852XF_MAX_POINTS * 4 + i]);
		input_report_abs(ts->input, ABS_MT_WIDTH_MAJOR,
				 event[HX852XF_MAX_POINTS * 4 + i]);
	}

	input_mt_sync_frame(ts->input);
	input_report_key(ts->input, BTN_TOUCH, !!active);
	input_sync(ts->input);
	ts->active_slots = active;

out_unlock:
	mutex_unlock(&ts->event_lock);
}

static irqreturn_t hx852xf_irq(int irq, void *data)
{
	struct hx852xf_ts *ts = data;

	hx852xf_process_event(ts);
	return IRQ_HANDLED;
}

static void hx852xf_poll_work(struct work_struct *work)
{
	struct hx852xf_ts *ts = container_of(to_delayed_work(work),
					     struct hx852xf_ts, poll_work);

	hx852xf_process_event(ts);
	schedule_delayed_work(&ts->poll_work,
			      msecs_to_jiffies(ts->poll_interval_ms));
}

static void hx852xf_cancel_polling(void *data)
{
	struct hx852xf_ts *ts = data;

	cancel_delayed_work_sync(&ts->poll_work);
}

static int hx852xf_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hx852xf_ts *ts;
	struct gpio_desc *reset_gpio;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "adapter does not support I2C transfers\n");

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "missing interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);
	mutex_init(&ts->event_lock);
	ts->split_read_transfer = of_property_read_bool(dev->of_node,
						       "himax,split-read-transfer");
	of_property_read_u32(dev->of_node, "himax,poll-interval-ms",
			     &ts->poll_interval_ms);
	if (ts->split_read_transfer)
		dev_info(dev, "using STOP-separated I2C reads for QUP diagnostic\n");
	if (ts->poll_interval_ms && ts->poll_interval_ms < 10)
		return dev_err_probe(dev, -EINVAL,
				     "poll interval must be at least 10 ms\n");

	ts->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ts->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->enable_gpio),
				     "failed to get enable GPIO\n");

	reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset_gpio))
		return dev_err_probe(dev, PTR_ERR(reset_gpio),
				     "failed to get reset GPIO\n");

	ts->vcc_i2c = devm_regulator_get(dev, "vcc_i2c");
	if (IS_ERR(ts->vcc_i2c))
		return dev_err_probe(dev, PTR_ERR(ts->vcc_i2c),
				     "failed to get I2C supply\n");

	error = hx852xf_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to power controller\n");

	hx852xf_reset(ts, reset_gpio);

	error = hx852xf_check_id(ts);
	if (error)
		return dev_err_probe(dev, error, "HX852xF not detected\n");

	error = hx852xf_initialize(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to initialize controller\n");

	error = hx852xf_register_input(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to register input device\n");

	if (ts->poll_interval_ms) {
		INIT_DELAYED_WORK(&ts->poll_work, hx852xf_poll_work);
		error = devm_add_action_or_reset(dev, hx852xf_cancel_polling, ts);
		if (error)
			return error;
		schedule_delayed_work(&ts->poll_work,
				      msecs_to_jiffies(ts->poll_interval_ms));
		dev_info(dev, "using %u ms touch polling fallback\n",
			 ts->poll_interval_ms);
		return 0;
	}

	return devm_request_threaded_irq(dev, client->irq, NULL, hx852xf_irq,
					 IRQF_ONESHOT, dev_name(dev), ts);
}

static const struct of_device_id hx852xf_of_match[] = {
	{ .compatible = "himax,hx852xf" },
	{ }
};
MODULE_DEVICE_TABLE(of, hx852xf_of_match);

static struct i2c_driver hx852xf_driver = {
	.probe = hx852xf_probe,
	.driver = {
		.name = "himax-hx852xf",
		.of_match_table = hx852xf_of_match,
	},
};
module_i2c_driver(hx852xf_driver);

MODULE_AUTHOR("TB8703N mainline bring-up contributors");
MODULE_DESCRIPTION("Himax HX852xF touchscreen driver");
MODULE_LICENSE("GPL");

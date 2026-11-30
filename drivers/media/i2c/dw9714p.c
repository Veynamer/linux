// SPDX-License-Identifier: GPL-2.0
/*
 * Dongwoon DW9714P voice coil lens driver
 *
 * The DW9714P supports both the legacy command-word interface and an
 * advanced register interface. This driver uses the register interface,
 * which is used by the X6816D vendor actuator implementation.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-subdev.h>

#define DW9714P_MAX_FOCUS_POS	1023
#define DW9714P_CTRL_STEPS	16
#define DW9714P_CTRL_DELAY_US	1000

#define DW9714P_CONTROL		CCI_REG8(0x02)
#define DW9714P_CONTROL_PD	BIT(0)
#define DW9714P_POSITION	CCI_REG16(0x03)
#define DW9714P_SAC_CFG		CCI_REG8(0x06)
#define DW9714P_PRESC		CCI_REG8(0x07)
#define DW9714P_SAC_TIME	CCI_REG8(0x08)

#define DW9714P_DEFAULT_SAC_MODE	4
#define DW9714P_DEFAULT_PRESC		1
#define DW9714P_DEFAULT_SAC_TIME	0x2f

struct dw9714p_device {
	struct v4l2_subdev sd;
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vdd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	u8 sac_mode;
	u8 presc;
	u8 sac_time;
};

static inline struct dw9714p_device *to_dw9714p(struct v4l2_subdev *sd)
{
	return container_of(sd, struct dw9714p_device, sd);
}

static int dw9714p_write_command(struct dw9714p_device *dw9714p,
				 u32 reg, u8 value)
{
	return cci_write(dw9714p->regmap, reg, value, NULL);
}

static int dw9714p_set_position(struct dw9714p_device *dw9714p,
				u16 position)
{
	/* Register 0x03 latches the 10-bit target from the following two bytes. */
	return cci_write(dw9714p->regmap, DW9714P_POSITION, position, NULL);
}

static int dw9714p_power_down(struct dw9714p_device *dw9714p)
{
	int ret, regulator_ret;

	ret = cci_write(dw9714p->regmap, DW9714P_CONTROL,
			DW9714P_CONTROL_PD, NULL);
	regulator_ret = regulator_disable(dw9714p->vdd);

	return ret ? ret : regulator_ret;
}

static int dw9714p_power_up(struct dw9714p_device *dw9714p)
{
	int ret;

	ret = regulator_enable(dw9714p->vdd);
	if (ret)
		return ret;

	/* Allow the supply and the internal power-on reset to settle. */
	usleep_range(1000, 1200);

	/* Enter DW9714P advanced register mode, then leave power-down. */
	ret = dw9714p_write_command(dw9714p, CCI_REG8(0xed), 0xab);
	if (ret)
		goto err_power_down;

	ret = cci_write(dw9714p->regmap, DW9714P_CONTROL,
			DW9714P_CONTROL_PD, NULL);
	if (ret)
		goto err_power_down;

	ret = cci_write(dw9714p->regmap, DW9714P_CONTROL, 0, NULL);
	if (ret)
		goto err_power_down;

	usleep_range(1000, 1200);

	ret = dw9714p_write_command(dw9714p, DW9714P_SAC_CFG,
					BIT(7) | (dw9714p->sac_mode & 0xf));
	if (ret)
		goto err_power_down;

	ret = dw9714p_write_command(dw9714p, DW9714P_PRESC,
					dw9714p->presc & 0x3);
	if (ret)
		goto err_power_down;

	ret = dw9714p_write_command(dw9714p, DW9714P_SAC_TIME,
					dw9714p->sac_time & 0x7f);
	if (ret)
		goto err_power_down;

	return 0;

err_power_down:
	regulator_disable(dw9714p->vdd);
	return ret;
}

static int dw9714p_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9714p_device *dw9714p =
		container_of(ctrl->handler, struct dw9714p_device, ctrls);
	int ret;

	if (!pm_runtime_get_if_in_use(dw9714p->dev))
		return 0;

	ret = dw9714p_set_position(dw9714p, ctrl->val);
	pm_runtime_put(dw9714p->dev);

	return ret;
}

static const struct v4l2_ctrl_ops dw9714p_ctrl_ops = {
	.s_ctrl = dw9714p_set_ctrl,
};

static int dw9714p_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9714p_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9714p_internal_ops = {
	.open = dw9714p_open,
	.close = dw9714p_close,
};

static const struct v4l2_subdev_core_ops dw9714p_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops dw9714p_subdev_ops = {
	.core = &dw9714p_core_ops,
};

static int dw9714p_init_controls(struct dw9714p_device *dw9714p)
{
	v4l2_ctrl_handler_init(&dw9714p->ctrls, 1);

	dw9714p->focus = v4l2_ctrl_new_std(&dw9714p->ctrls,
					  &dw9714p_ctrl_ops,
					  V4L2_CID_FOCUS_ABSOLUTE, 0,
					  DW9714P_MAX_FOCUS_POS, 1, 0);
	if (dw9714p->ctrls.error) {
		int ret = dw9714p->ctrls.error;

		v4l2_ctrl_handler_free(&dw9714p->ctrls);
		return ret;
	}

	dw9714p->sd.ctrl_handler = &dw9714p->ctrls;

	return 0;
}

static int dw9714p_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9714p_device *dw9714p = to_dw9714p(sd);
	int position, ret;

	for (position = dw9714p->focus->val & ~(DW9714P_CTRL_STEPS - 1);
	     position >= 0; position -= DW9714P_CTRL_STEPS) {
		ret = dw9714p_set_position(dw9714p, position);
		if (ret)
			return ret;

		usleep_range(DW9714P_CTRL_DELAY_US,
			     DW9714P_CTRL_DELAY_US + 10);
	}

	return dw9714p_power_down(dw9714p);
}

static int dw9714p_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9714p_device *dw9714p = to_dw9714p(sd);
	int position, ret;

	ret = dw9714p_power_up(dw9714p);
	if (ret)
		return ret;

	for (position = 0; position < dw9714p->focus->val;
	     position += DW9714P_CTRL_STEPS) {
		ret = dw9714p_set_position(dw9714p, position);
		if (ret)
			goto err_power_down;

		usleep_range(DW9714P_CTRL_DELAY_US,
			     DW9714P_CTRL_DELAY_US + 10);
	}

	return dw9714p_set_position(dw9714p, dw9714p->focus->val);

err_power_down:
	if (dw9714p_power_down(dw9714p))
		dev_err(dw9714p->dev, "failed to power down after resume error\n");
	return ret;
}

static int dw9714p_probe(struct i2c_client *client)
{
	struct dw9714p_device *dw9714p;
	u32 value;
	int ret;

	dw9714p = devm_kzalloc(&client->dev, sizeof(*dw9714p), GFP_KERNEL);
	if (!dw9714p)
		return -ENOMEM;

	dw9714p->dev = &client->dev;
	dw9714p->sac_mode = DW9714P_DEFAULT_SAC_MODE;
	dw9714p->presc = DW9714P_DEFAULT_PRESC;
	dw9714p->sac_time = DW9714P_DEFAULT_SAC_TIME;
	if (!device_property_read_u32(&client->dev, "dongwoon,sac-mode", &value))
		dw9714p->sac_mode = value;
	if (!device_property_read_u32(&client->dev, "dongwoon,vcm-prescale",
				      &value))
		dw9714p->presc = value;
	if (!device_property_read_u32(&client->dev, "dongwoon,sac-time", &value))
		dw9714p->sac_time = value;
	dw9714p->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(dw9714p->regmap))
		return PTR_ERR(dw9714p->regmap);

	dw9714p->vdd = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(dw9714p->vdd))
		return dev_err_probe(&client->dev, PTR_ERR(dw9714p->vdd),
				     "failed to get VDD supply\n");

	v4l2_i2c_subdev_init(&dw9714p->sd, client, &dw9714p_subdev_ops);
	dw9714p->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			     V4L2_SUBDEV_FL_HAS_EVENTS;
	dw9714p->sd.internal_ops = &dw9714p_internal_ops;

	ret = dw9714p_init_controls(dw9714p);
	if (ret)
		return ret;

	ret = media_entity_pads_init(&dw9714p->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;

	dw9714p->sd.entity.function = MEDIA_ENT_F_LENS;

	/* Keep autofocus available when runtime PM is disabled. */
	ret = dw9714p_power_up(dw9714p);
	if (ret)
		goto err_cleanup_media;

	pm_runtime_set_active(&client->dev);
	pm_runtime_get_noresume(&client->dev);
	pm_runtime_enable(&client->dev);

	ret = v4l2_async_register_subdev(&dw9714p->sd);
	if (ret)
		goto err_pm_runtime;

	pm_runtime_set_autosuspend_delay(&client->dev, 1000);
	pm_runtime_use_autosuspend(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return 0;

err_pm_runtime:
	pm_runtime_disable(&client->dev);
	pm_runtime_put_noidle(&client->dev);
	dw9714p_power_down(dw9714p);
err_cleanup_media:
	media_entity_cleanup(&dw9714p->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&dw9714p->ctrls);

	return ret;
}

static void dw9714p_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9714p_device *dw9714p = to_dw9714p(sd);
	int ret;

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		ret = dw9714p_power_down(dw9714p);
		if (ret)
			dev_err(&client->dev, "failed to power down: %d\n", ret);
	}
	pm_runtime_set_suspended(&client->dev);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&dw9714p->ctrls);
	media_entity_cleanup(&sd->entity);
}

static DEFINE_RUNTIME_DEV_PM_OPS(dw9714p_pm_ops, dw9714p_runtime_suspend,
				 dw9714p_runtime_resume, NULL);

static const struct of_device_id dw9714p_of_table[] = {
	{ .compatible = "dongwoon,dw9714p" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw9714p_of_table);

static const struct i2c_device_id dw9714p_i2c_ids[] = {
	{ "dw9714p" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, dw9714p_i2c_ids);

static struct i2c_driver dw9714p_i2c_driver = {
	.driver = {
		.name = "dw9714p",
		.of_match_table = dw9714p_of_table,
		.pm = pm_sleep_ptr(&dw9714p_pm_ops),
	},
	.probe = dw9714p_probe,
	.remove = dw9714p_remove,
	.id_table = dw9714p_i2c_ids,
};
module_i2c_driver(dw9714p_i2c_driver);

MODULE_DESCRIPTION("Dongwoon DW9714P VCM lens driver");
MODULE_LICENSE("GPL");

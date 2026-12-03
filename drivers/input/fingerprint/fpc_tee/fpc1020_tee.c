/*
 * FPC1020 Fingerprint sensor device driver
 *
 * This driver will control the platform resources that the FPC fingerprint
 * sensor needs to operate. The major things are probing the sensor to check
 * that it is actually connected and let the Kernel know this and with that also
 * enabling and disabling of regulators, controlling GPIOs such as sensor reset
 * line, sensor IRQ line.
 *
 * The driver will expose most of its available functionality in sysfs which
 * enables dynamic control of these features from eg. a user space process.
 *
 * The sensor's IRQ events will be pushed to Kernel's event handling system and
 * are exposed in the drivers event node.
 *
 * This driver will NOT send any commands to the sensor it only controls the
 * electrical parts.
 *
 *
 * Copyright (c) 2015 Fingerprint Cards AB <tech@fingerprints.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License Version 2
 * as published by the Free Software Foundation.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#define FPC_TTW_HOLD_TIME 1000

#define RESET_LOW_SLEEP_MIN_US 5000
#define RESET_LOW_SLEEP_MAX_US (RESET_LOW_SLEEP_MIN_US + 100)
#define RESET_HIGH_SLEEP1_MIN_US 100
#define RESET_HIGH_SLEEP1_MAX_US (RESET_HIGH_SLEEP1_MIN_US + 100)
#define RESET_HIGH_SLEEP2_MIN_US 5000
#define RESET_HIGH_SLEEP2_MAX_US (RESET_HIGH_SLEEP2_MIN_US + 100)
#define PWR_ON_SLEEP_MIN_US 100
#define PWR_ON_SLEEP_MAX_US (PWR_ON_SLEEP_MIN_US + 900)

#define NUM_PARAMS_REG_ENABLE_SET 2

#define RELEASE_WAKELOCK_W_V "release_wakelock_with_verification"
#define RELEASE_WAKELOCK "release_wakelock"
#define START_IRQS_RECEIVED_CNT "start_irqs_received_counter"

static const char * const pctl_names[] = {
	"fpc1020_reset_reset",
	"fpc1020_reset_active",
	"fpc1020_irq_active",
};

struct vreg_config {
	char *name;
	unsigned long vmin;
	unsigned long vmax;
	int ua_load;
};

static const struct vreg_config vreg_conf[] = {
        {"fp_vdd_vreg", 1800000UL, 1800000UL, 6000},
};

struct fpc1020_data {
	struct device *dev;

	struct pinctrl *fingerprint_pinctrl;
	struct pinctrl_state *pinctrl_state[ARRAY_SIZE(pctl_names)];
	struct regulator *vreg[ARRAY_SIZE(vreg_conf)];
	struct regulator *request_vreg;

	struct wakeup_source *ttw_ws;
	int irq_gpio;
	int irq;

	int nbr_irqs_received;
	int nbr_irqs_received_counter_start;

	struct mutex lock; /* To set/get exported values in sysfs */
	bool prepared;
	bool irq_requested;
	bool gpios_requested;
	bool irq_wake;
	bool request_vreg_enabled;
	atomic_t wakeup_enabled; /* Used both in ISR and non-ISR */
	int irqf;
};

static irqreturn_t fpc1020_irq_handler(int irq, void *handle);
static int hw_reset(struct fpc1020_data *fpc1020);
static int select_pin_ctl(struct fpc1020_data *fpc1020, const char *name);

/* Hold the GPIO while configuring the shared fingerprint pins. */
static int fpc1020_claim_pins(struct fpc1020_data *fpc1020)
{
	int ret;

	if (fpc1020->gpios_requested)
		return 0;

	ret = devm_gpio_request(fpc1020->dev, fpc1020->irq_gpio,
			       "fpc,gpio_irq");
	if (!ret)
		fpc1020->gpios_requested = true;

	return ret;
}

static void fpc1020_release_idle_pins(struct fpc1020_data *fpc1020)
{
	if (fpc1020->gpios_requested && !fpc1020->irq_requested &&
	    !fpc1020->prepared && !fpc1020->request_vreg_enabled) {
		devm_gpio_free(fpc1020->dev, fpc1020->irq_gpio);
		fpc1020->gpios_requested = false;
	}
}

static int fpc1020_request_irq(struct fpc1020_data *fpc1020)
{
	struct device *dev = fpc1020->dev;
	int ret;

	if (fpc1020->irq_requested)
		return 0;

	ret = fpc1020_claim_pins(fpc1020);
	if (ret)
		return ret;

	ret = select_pin_ctl(fpc1020, "fpc1020_irq_active");
	if (ret)
		goto release_pins;

	ret = gpio_direction_input(fpc1020->irq_gpio);
	if (ret)
		goto release_pins;

	ret = gpio_to_irq(fpc1020->irq_gpio);
	if (ret < 0)
		goto release_pins;
	fpc1020->irq = ret;

	ret = devm_request_threaded_irq(dev, fpc1020->irq, NULL,
					fpc1020_irq_handler, fpc1020->irqf,
					dev_name(dev), fpc1020);
	if (ret)
		goto release_pins;

	fpc1020->irq_requested = true;
	fpc1020->irq_wake = !enable_irq_wake(fpc1020->irq);
	return 0;

release_pins:
	fpc1020_release_idle_pins(fpc1020);
	return ret;
}

static void fpc1020_release_irq(struct fpc1020_data *fpc1020)
{
	if (fpc1020->irq_requested) {
		if (fpc1020->irq_wake)
			disable_irq_wake(fpc1020->irq);
		devm_free_irq(fpc1020->dev, fpc1020->irq, fpc1020);
		fpc1020->irq_wake = false;
		fpc1020->irq_requested = false;
	}
}

static int fpc1020_request_power(struct fpc1020_data *fpc1020, bool enable)
{
	int ret;

	if (fpc1020->request_vreg_enabled == enable)
		return 0;

	if (enable)
		ret = regulator_enable(fpc1020->request_vreg);
	else
		ret = regulator_disable(fpc1020->request_vreg);

	if (!ret)
		fpc1020->request_vreg_enabled = enable;

	return ret;
}

static ssize_t request_vreg_set(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	struct regulator *vreg;
	bool was_enabled;
	int ret;

	mutex_lock(&fpc1020->lock);
	vreg = fpc1020->request_vreg;
	if (!vreg) {
		vreg = devm_regulator_get(dev, "fp_vdd_vreg");
		if (IS_ERR(vreg)) {
			ret = PTR_ERR(vreg);
			goto unlock;
		}
		fpc1020->request_vreg = vreg;
	}

	if (!strncmp(buf, "enable", strlen("enable"))) {
		ret = fpc1020_request_irq(fpc1020);
		if (ret)
			goto unlock;

		was_enabled = fpc1020->request_vreg_enabled;
		ret = fpc1020_request_power(fpc1020, true);
		if (ret) {
			fpc1020_release_irq(fpc1020);
			goto release_pins;
		}
		if (!was_enabled)
			usleep_range(100000, 200000);
	} else if (!strncmp(buf, "disable", strlen("disable"))) {
		fpc1020_release_irq(fpc1020);
		ret = fpc1020_request_power(fpc1020, false);
	} else if (!strncmp(buf, "force_disable", strlen("force_disable"))) {
		ret = fpc1020_claim_pins(fpc1020);
		if (ret)
			goto unlock;

		fpc1020_release_irq(fpc1020);
		ret = fpc1020_request_power(fpc1020, false);
		if (!ret)
			ret = regulator_force_disable(vreg);
	} else if (!strncmp(buf, "power_on_reset", strlen("power_on_reset"))) {
		ret = fpc1020_claim_pins(fpc1020);
		if (ret)
			goto unlock;

		was_enabled = fpc1020->request_vreg_enabled;
		ret = fpc1020_request_power(fpc1020, true);
		if (ret)
			goto release_pins;
		if (!was_enabled)
			usleep_range(100000, 200000);

		ret = hw_reset(fpc1020);
		if (ret && !was_enabled)
			fpc1020_request_power(fpc1020, false);
	} else {
		ret = -EINVAL;
	}

release_pins:
	fpc1020_release_idle_pins(fpc1020);
unlock:
	mutex_unlock(&fpc1020->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR(request_vreg, S_IWUSR, NULL, request_vreg_set);

static int vreg_setup(struct fpc1020_data *fpc1020, const char *name,
	bool enable)
{
	size_t i;
	int rc;
	struct regulator *vreg;
	struct device *dev = fpc1020->dev;

	for (i = 0; i < ARRAY_SIZE(fpc1020->vreg); i++) {
		const char *n = vreg_conf[i].name;

		if (!strncmp(n, name, strlen(n)))
			goto found;
	}

	dev_err(dev, "Regulator %s not found\n", name);

	return -EINVAL;

found:
	vreg = fpc1020->vreg[i];
	if (enable) {
		if (!vreg) {
			vreg = regulator_get(dev, name);
			if (IS_ERR(vreg)) {
				dev_err(dev, "Unable to get %s\n", name);
				return PTR_ERR(vreg);
			}
		}

		rc = regulator_set_load(vreg, vreg_conf[i].ua_load);
		if (rc < 0)
			dev_err(dev, "Unable to set current on %s, %d\n",
					name, rc);
                dev_err(dev, "%s\n",name);

		rc = regulator_enable(vreg);
		if (rc) {
			dev_err(dev, "error enabling %s: %d\n", name, rc);
			regulator_put(vreg);
			vreg = NULL;
		}
		fpc1020->vreg[i] = vreg;
	} else {
		if (vreg) {
			if (regulator_is_enabled(vreg)) {
				regulator_disable(vreg);
				dev_dbg(dev, "disabled %s\n", name);
			}
			regulator_put(vreg);
			fpc1020->vreg[i] = NULL;
		}
		rc = 0;
	}

	return rc;
}

/**
 * sysfs node for controlling clocks.
 *
 * This is disabled in platform variant of this driver but kept for
 * backwards compatibility. Only prints a debug print that it is
 * disabled.
 *
 */
static ssize_t clk_enable_set(struct device *dev,
	struct device_attribute *attr,
	const char *buf, size_t count)
{
	dev_dbg(dev,
		"clk_enable sysfs node not enabled in platform driver\n");

	return count;
}
static DEVICE_ATTR(clk_enable, S_IWUSR, NULL, clk_enable_set);

/**
 * Will try to select the set of pins (GPIOS) defined in a pin control node of
 * the device tree named @p name.
 *
 * The node can contain several eg. GPIOs that is controlled when selecting it.
 * The node may activate or deactivate the pins it contains, the action is
 * defined in the device tree node itself and not here. The states used
 * internally is fetched at probe time.
 *
 * @see pctl_names
 * @see fpc1020_probe
 */
static int select_pin_ctl(struct fpc1020_data *fpc1020, const char *name)
{
	size_t i;
	int rc;
	struct device *dev = fpc1020->dev;

	for (i = 0; i < ARRAY_SIZE(fpc1020->pinctrl_state); i++) {
		const char *n = pctl_names[i];

		if (!strncmp(n, name, strlen(n))) {
			rc = pinctrl_select_state(fpc1020->fingerprint_pinctrl,
					fpc1020->pinctrl_state[i]);
			if (rc)
				dev_err(dev, "cannot select '%s'\n", name);
			else
				dev_dbg(dev, "Selected '%s'\n", name);
			goto exit;
		}
	}

	rc = -EINVAL;
	dev_err(dev, "%s:'%s' not found\n", __func__, name);

exit:
	return rc;
}

static ssize_t pinctl_set(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc;

	mutex_lock(&fpc1020->lock);
	rc = fpc1020_claim_pins(fpc1020);
	if (!rc) {
		rc = select_pin_ctl(fpc1020, buf);
		fpc1020_release_idle_pins(fpc1020);
	}
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}
static DEVICE_ATTR(pinctl_set, S_IWUSR, NULL, pinctl_set);

static ssize_t regulator_enable_set(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	char op;
	char name[16];
	int rc;
	bool enable;

	if (NUM_PARAMS_REG_ENABLE_SET != sscanf(buf, "%15[^,],%c", name, &op))
		return -EINVAL;
	if (op == 'e')
		enable = true;
	else if (op == 'd')
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc1020->lock);
	rc = vreg_setup(fpc1020, name, enable);
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}
static DEVICE_ATTR(regulator_enable, S_IWUSR, NULL, regulator_enable_set);

static int hw_reset(struct fpc1020_data *fpc1020)
{
	int irq_gpio;
	int rc;
	struct device *dev = fpc1020->dev;
	irq_gpio = gpio_get_value(fpc1020->irq_gpio);
	dev_info(dev, "IRQ before reset %d\n", irq_gpio);
	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");

	if (rc)
		goto exit;
	usleep_range(RESET_HIGH_SLEEP1_MIN_US, RESET_HIGH_SLEEP1_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
	if (rc)
		goto exit;
	usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
	if (rc)
		goto exit;
	usleep_range(RESET_HIGH_SLEEP2_MIN_US, RESET_HIGH_SLEEP2_MAX_US);

	irq_gpio = gpio_get_value(fpc1020->irq_gpio);
	dev_info(dev, "IRQ after reset %d\n", irq_gpio);

exit:
	return rc;
}

static ssize_t hw_reset_set(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int rc;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	if (!strncmp(buf, "reset", strlen("reset"))) {
		mutex_lock(&fpc1020->lock);
		rc = fpc1020_claim_pins(fpc1020);
		if (!rc) {
			rc = hw_reset(fpc1020);
			fpc1020_release_idle_pins(fpc1020);
		}
		mutex_unlock(&fpc1020->lock);
	} else {
		return -EINVAL;
	}

	return rc ? rc : count;
}
static DEVICE_ATTR(hw_reset, S_IWUSR, NULL, hw_reset_set);

/**
 * Will setup GPIOs, and regulators to correctly initialize the touch sensor to
 * be ready for work.
 *
 * In the correct order according to the sensor spec this function will
 * enable/disable regulators, and reset line, all to set the sensor in a
 * correct power on or off state "electrical" wise.
 *
 * @see  device_prepare_set
 * @note This function will not send any commands to the sensor it will only
 *       control it "electrically".
 */
static int device_prepare(struct fpc1020_data *fpc1020, bool enable)
{
	int rc = 0;

	mutex_lock(&fpc1020->lock);
	if (enable == fpc1020->prepared)
		goto unlock;

	rc = fpc1020_claim_pins(fpc1020);
	if (rc)
		goto unlock;

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
	if (rc)
		goto release_pins;

	if (!enable)
		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
	rc = vreg_setup(fpc1020, "fp_vdd_vreg", enable);
	if (rc)
		goto release_pins;

	if (enable) {
		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
		rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
		if (rc) {
			vreg_setup(fpc1020, "fp_vdd_vreg", false);
			goto release_pins;
		}
	}
	fpc1020->prepared = enable;

release_pins:
	fpc1020_release_idle_pins(fpc1020);
unlock:
	mutex_unlock(&fpc1020->lock);

	return rc;
}

/**
 * sysfs node to enable/disable (power up/power down) the touch sensor
 *
 * @see device_prepare
 */
static ssize_t device_prepare_set(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	int rc;
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	if (!strncmp(buf, "enable", strlen("enable")))
		rc = device_prepare(fpc1020, true);
	else if (!strncmp(buf, "disable", strlen("disable")))
		rc = device_prepare(fpc1020, false);
	else
		return -EINVAL;

	return rc ? rc : count;
}
static DEVICE_ATTR(device_prepare, S_IWUSR, NULL, device_prepare_set);

/**
 * sysfs node for controlling whether the driver is allowed
 * to wake up the platform on interrupt.
 *
 */
static ssize_t wakeup_enable_set(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	/* Userspace lock */
	mutex_lock(&fpc1020->lock);
	mutex_unlock(&fpc1020->lock);

	return ret;
}
static DEVICE_ATTR(power_cfg, S_IWUSR, NULL, wakeup_enable_set);
static DEVICE_ATTR(wakeup_enable, S_IWUSR, NULL, wakeup_enable_set);

/**
 * sysfs node for controlling the wakelock.
 */
static ssize_t handle_wakelock_cmd(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct  fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	mutex_lock(&fpc1020->lock);
	if (!strncmp(buf, RELEASE_WAKELOCK_W_V,
		min(count, strlen(RELEASE_WAKELOCK_W_V)))) {
		if (fpc1020->nbr_irqs_received_counter_start ==
				fpc1020->nbr_irqs_received) {
			__pm_relax(fpc1020->ttw_ws);
		} else {
			dev_dbg(dev, "Ignore releasing of wakelock %d != %d",
				fpc1020->nbr_irqs_received_counter_start,
				fpc1020->nbr_irqs_received);
		}
	} else if (!strncmp(buf, RELEASE_WAKELOCK, min(count,
				strlen(RELEASE_WAKELOCK)))) {
		__pm_relax(fpc1020->ttw_ws);
	} else if (!strncmp(buf, START_IRQS_RECEIVED_CNT,
			min(count, strlen(START_IRQS_RECEIVED_CNT)))) {
		fpc1020->nbr_irqs_received_counter_start =
		fpc1020->nbr_irqs_received;
	} else
		ret = -EINVAL;
	mutex_unlock(&fpc1020->lock);

	return ret;
}
static DEVICE_ATTR(handle_wakelock, S_IWUSR, NULL, handle_wakelock_cmd);

/**
 * sysf node to check the interrupt status of the sensor, the interrupt
 * handler should perform sysf_notify to allow userland to poll the node.
 *
 */
static ssize_t irq_get(struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int irq = gpio_get_value(fpc1020->irq_gpio);

	return scnprintf(buf, PAGE_SIZE, "%i\n", irq);
}

/**
 * writing to the irq node will just drop a printk message
 * and return success, used for latency measurement.
 *
 */
static ssize_t irq_ack(struct device *dev,
	struct device_attribute *attr,
	const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	dev_dbg(fpc1020->dev, "%s\n", __func__);

	return count;
}
static DEVICE_ATTR(irq, S_IRUSR | S_IWUSR, irq_get, irq_ack);

static ssize_t vendor_update(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int rc = 0;
	return rc ? rc : count;
}
static DEVICE_ATTR(vendor, S_IWUSR, NULL, vendor_update);

static struct attribute *attributes[] = {
	&dev_attr_pinctl_set.attr,
	&dev_attr_device_prepare.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq.attr,
        &dev_attr_handle_wakelock.attr,
	&dev_attr_request_vreg.attr,
	&dev_attr_vendor.attr,
        &dev_attr_power_cfg.attr,
	NULL
};

static const struct attribute_group attribute_group = {
	.attrs = attributes,
};

static irqreturn_t fpc1020_irq_handler(int irq, void *handle)
{
	struct fpc1020_data *fpc1020 = handle;

	dev_dbg(fpc1020->dev, "%s\n", __func__);

	if (atomic_read(&fpc1020->wakeup_enabled)) {
		fpc1020->nbr_irqs_received++;
		__pm_wakeup_event(fpc1020->ttw_ws, FPC_TTW_HOLD_TIME);
	}

	sysfs_notify(&fpc1020->dev->kobj, NULL, dev_attr_irq.attr.name);

	return IRQ_HANDLED;
}

static int fpc1020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int rc = 0;
	size_t i;
	struct device_node *np = dev->of_node;
	bool enable_on_boot;
	struct fpc1020_data *fpc1020 = devm_kzalloc(dev, sizeof(*fpc1020),
			GFP_KERNEL);

	if (!fpc1020) {
		dev_err(dev,
			"failed to allocate memory for struct fpc1020_data\n");
		rc = -ENOMEM;
		goto exit;
	}

	fpc1020->dev = dev;
	platform_set_drvdata(pdev, fpc1020);

	if (!np) {
		dev_err(dev, "no of node found\n");
		rc = -EINVAL;
		goto exit;
	}

	fpc1020->fingerprint_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fpc1020->fingerprint_pinctrl)) {
		if (PTR_ERR(fpc1020->fingerprint_pinctrl) == -EPROBE_DEFER) {
			dev_info(dev, "pinctrl not ready\n");
			rc = -EPROBE_DEFER;
			goto exit;
		}
		dev_err(dev, "Target does not use pinctrl\n");
		fpc1020->fingerprint_pinctrl = NULL;
		rc = -EINVAL;
		goto exit;
	}

	for (i = 0; i < ARRAY_SIZE(fpc1020->pinctrl_state); i++) {
		const char *n = pctl_names[i];
		struct pinctrl_state *state =
			pinctrl_lookup_state(fpc1020->fingerprint_pinctrl, n);
		if (IS_ERR(state)) {
			dev_err(dev, "cannot find '%s'\n", n);
			rc = -EINVAL;
			goto exit;
		}
		dev_info(dev, "found pin control %s\n", n);
		fpc1020->pinctrl_state[i] = state;
	}

	fpc1020->irq_gpio = of_get_named_gpio(np, "fpc,gpio_irq", 0);
	if (fpc1020->irq_gpio < 0)
		return fpc1020->irq_gpio;

	enable_on_boot = of_property_read_bool(np, "fpc,enable-on-boot");
	rc = fpc1020_claim_pins(fpc1020);
	if (!rc) {
		rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
		if (!rc)
			rc = select_pin_ctl(fpc1020, "fpc1020_irq_active");
		if (!rc && !enable_on_boot)
			rc = hw_reset(fpc1020);
		fpc1020_release_idle_pins(fpc1020);
		if (rc)
			return rc;
	} else if (rc != -EBUSY) {
		return rc;
	}

	atomic_set(&fpc1020->wakeup_enabled, 1);
	fpc1020->irqf = IRQF_TRIGGER_RISING | IRQF_ONESHOT | IRQF_NO_SUSPEND;
	mutex_init(&fpc1020->lock);

	rc = device_init_wakeup(dev, true);
	if (rc)
		goto destroy_lock;

	fpc1020->ttw_ws = wakeup_source_register(dev, "fpc_ttw_ws");
	if (!fpc1020->ttw_ws) {
		rc = -ENOMEM;
		goto disable_wakeup;
	}

	rc = sysfs_create_group(&dev->kobj, &attribute_group);
	if (rc) {
		dev_err(dev, "could not create sysfs\n");
		goto unregister_wakeup;
	}

	if (enable_on_boot) {
		dev_info(dev, "Enabling hardware\n");
		rc = device_prepare(fpc1020, true);
		if (!rc) {
			mutex_lock(&fpc1020->lock);
			rc = fpc1020_claim_pins(fpc1020);
			if (!rc) {
				rc = hw_reset(fpc1020);
				fpc1020_release_idle_pins(fpc1020);
			}
			mutex_unlock(&fpc1020->lock);
		}
		if (rc && rc != -EBUSY)
			dev_warn(dev, "Could not initialize fingerprint: %d\n",
				 rc);
	}

	return 0;

unregister_wakeup:
	wakeup_source_unregister(fpc1020->ttw_ws);
disable_wakeup:
	device_init_wakeup(dev, false);
destroy_lock:
	mutex_destroy(&fpc1020->lock);
exit:
	return rc;
}

static int fpc1020_remove(struct platform_device *pdev)
{
	struct fpc1020_data *fpc1020 = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	sysfs_remove_group(&dev->kobj, &attribute_group);
	fpc1020_release_irq(fpc1020);
	device_prepare(fpc1020, false);
	fpc1020_request_power(fpc1020, false);
	vreg_setup(fpc1020, "fp_vdd_vreg", false);
	fpc1020_release_idle_pins(fpc1020);
	wakeup_source_unregister(fpc1020->ttw_ws);
	device_init_wakeup(dev, false);
	mutex_destroy(&fpc1020->lock);

	return 0;
}

static struct of_device_id fpc1020_of_match[] = {
	{ .compatible = "fpc,fpc1020", },
	{}
};
MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static struct platform_driver fpc1020_driver = {
	.driver = {
		.name	= "fpc1020",
		.owner	= THIS_MODULE,
		.of_match_table = fpc1020_of_match,
	},
	.probe	= fpc1020_probe,
	.remove	= fpc1020_remove,
};

static int __init fpc1020_init(void)
{
	int rc = platform_driver_register(&fpc1020_driver);

	if (!rc)
		pr_info("%s OK\n", __func__);
	else
		pr_err("%s %d\n", __func__, rc);

	return rc;
}

static void __exit fpc1020_exit(void)
{
	pr_info("%s\n", __func__);
	platform_driver_unregister(&fpc1020_driver);
}

module_init(fpc1020_init);
module_exit(fpc1020_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Aleksej Makarov");
MODULE_AUTHOR("Henrik Tillman <henrik.tillman@fingerprints.com>");
MODULE_DESCRIPTION("FPC1020 Fingerprint sensor device driver.");

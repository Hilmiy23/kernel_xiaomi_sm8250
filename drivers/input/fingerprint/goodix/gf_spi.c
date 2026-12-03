// SPDX-License-Identifier: GPL-2.0
/*
 * TEE driver for goodix fingerprint sensor
 * Copyright (C) 2016 Goodix
 * Copyright (C) 2022 Jebaitedneko <Jebaitedneko@gmail.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/netlink.h>
#include <net/sock.h>

static struct gf_dev {
	dev_t devt;
	struct list_head device_entry;
	struct platform_device *spi;
	struct input_dev *input;
	struct regulator *vreg;
	struct wakeup_source *fp_wakelock;
	unsigned int users;
	int irq_gpio, rst_gpio, pwr_gpio;
	int irq;
	bool irq_wake;
} gf;

static DEFINE_MUTEX(gf_lock);

#define MAX_MSGSIZE 2
static struct sock *nl_sk = NULL;
static int pid = -1;
static inline int sendnlmsg(void) {
	struct sk_buff *skb_1 = alloc_skb(NLMSG_SPACE(MAX_MSGSIZE), GFP_KERNEL);
	struct nlmsghdr *nlh = nlmsg_put(skb_1, 0, 0, 0, MAX_MSGSIZE, 0);
	char msg[MAX_MSGSIZE] = { 1, 0 };
	memcpy(NLMSG_DATA(nlh), msg, MAX_MSGSIZE);
	NETLINK_CB(skb_1).portid = NETLINK_CB(skb_1).dst_group = 0;
	netlink_unicast(nl_sk, skb_1, pid, MSG_DONTWAIT);
	return 1;
}

static inline void nl_data_ready(struct sk_buff *__skb) {
	struct sk_buff *skb = skb_get(__skb);
	struct nlmsghdr *nlh = nlmsg_hdr(skb);
	pid = nlh->nlmsg_pid;
	kfree_skb(skb);
}

#define NETLINK_TEST 25
static int netlink_init(void)
{
	struct netlink_kernel_cfg netlink_cfg = {
		.input = nl_data_ready,
	};

	nl_sk = netlink_kernel_create(&init_net, NETLINK_TEST, &netlink_cfg);
	return nl_sk ? 0 : -ENOMEM;
}

static inline void netlink_exit(void) {
	netlink_kernel_release(nl_sk);
	nl_sk = NULL;
}

static int gf_set_irq_wake(struct gf_dev *gf_dev, bool enable)
{
	int ret;

	if (gf_dev->irq_wake == enable)
		return 0;

	ret = irq_set_irq_wake(gf_dev->irq, enable);
	if (!ret)
		gf_dev->irq_wake = enable;

	return ret;
}

#define WAKELOCK_HOLD_TIME 400
static inline irqreturn_t gf_irq(int irq, void *handle) {

	struct gf_dev *gf_dev = handle;

	if (gf_dev && gf_dev->fp_wakelock)
		__pm_wakeup_event(gf_dev->fp_wakelock, WAKELOCK_HOLD_TIME);

	return sendnlmsg();
}

static void gf_cleanup(struct gf_dev *gf_dev)
{
	if (gf_dev->irq >= 0) {
		gf_set_irq_wake(gf_dev, false);
		free_irq(gf_dev->irq, gf_dev);
		gf_dev->irq = -EINVAL;
		gf_dev->irq_wake = false;
	}
	if (gf_dev->vreg) {
		regulator_disable(gf_dev->vreg);
		regulator_put(gf_dev->vreg);
		gf_dev->vreg = NULL;
	}
	if (gpio_is_valid(gf_dev->pwr_gpio)) {
		gpio_set_value_cansleep(gf_dev->pwr_gpio, 0);
		gpio_free(gf_dev->pwr_gpio);
		gf_dev->pwr_gpio = -EINVAL;
	}
	if (gpio_is_valid(gf_dev->rst_gpio)) {
		gpio_free(gf_dev->rst_gpio);
		gf_dev->rst_gpio = -EINVAL;
	}
	if (gpio_is_valid(gf_dev->irq_gpio)) {
		gpio_free(gf_dev->irq_gpio);
		gf_dev->irq_gpio = -EINVAL;
	}
}

static int gf_setup(struct gf_dev *gf_dev)
{
	struct device *dev = &gf_dev->spi->dev;
	struct device_node *np = dev->of_node;
	struct regulator *vreg;
	const char *pwr_name = "fp-gpio-pwr";
	int pwr_gpio = -ENOENT;
	int rst_gpio, irq_gpio, irq, ret;

	irq_gpio = of_get_named_gpio(np, "goodix,gpio-irq", 0);
	if (irq_gpio < 0)
		return irq_gpio;
	rst_gpio = of_get_named_gpio(np, "goodix,gpio-reset", 0);
	if (rst_gpio < 0)
		return rst_gpio;
	if (!of_find_property(np, pwr_name, NULL))
		pwr_name = "goodix,gpio-pwr";
	if (of_find_property(np, pwr_name, NULL)) {
		pwr_gpio = of_get_named_gpio(np, pwr_name, 0);
		if (pwr_gpio < 0)
			return pwr_gpio;
	}

	/* Some boards share the IRQ and reset pins with an alternate sensor. */
	ret = gpio_request_one(irq_gpio, GPIOF_IN, "gpio-irq");
	if (ret)
		return ret;
	gf_dev->irq_gpio = irq_gpio;

	ret = gpio_request(rst_gpio, "gpio-reset");
	if (ret)
		goto cleanup;
	gf_dev->rst_gpio = rst_gpio;

	if (gpio_is_valid(pwr_gpio)) {
		ret = gpio_request_one(pwr_gpio, GPIOF_OUT_INIT_HIGH,
				       "goodix_pwr");
		if (ret)
			goto cleanup;
		gf_dev->pwr_gpio = pwr_gpio;
	}

	vreg = regulator_get_optional(dev, "fp_vdd_vreg");
	if (IS_ERR(vreg)) {
		ret = PTR_ERR(vreg);
		if (ret != -ENODEV || !gpio_is_valid(pwr_gpio) ||
		    of_find_property(np, "fp_vdd_vreg-supply", NULL))
			goto cleanup;
	} else {
		ret = regulator_is_enabled(vreg);
		if (ret < 0)
			goto put_regulator;
		if (ret) {
			regulator_set_load(vreg, 100000);
		} else if (regulator_is_supported_voltage(vreg, 3000000,
							   3000000) > 0) {
			ret = regulator_set_voltage(vreg, 3000000, 3000000);
			if (ret)
				goto put_regulator;
		}
		ret = regulator_enable(vreg);
		if (ret)
			goto put_regulator;
		gf_dev->vreg = vreg;
	}

	ret = gpio_direction_output(rst_gpio, 1);
	if (ret)
		goto cleanup;

	irq = gpio_to_irq(irq_gpio);
	if (irq < 0) {
		ret = irq;
		goto cleanup;
	}
	ret = request_threaded_irq(irq, NULL, gf_irq,
				   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				   "gf", gf_dev);
	if (ret)
		goto cleanup;
	gf_dev->irq = irq;

	return 0;

put_regulator:
	regulator_put(vreg);
cleanup:
	gf_cleanup(gf_dev);
	return ret;
}

static void gpio_reset(struct gf_dev *gf_dev)
{
	gpio_set_value_cansleep(gf_dev->rst_gpio, 0);
	mdelay(3);
	gpio_set_value_cansleep(gf_dev->rst_gpio, 1);
	mdelay(3);
}

#define GF_IOC_MAGIC 'g'
#define GF_IOC_INIT _IOR(GF_IOC_MAGIC, 0, uint8_t)
#define GF_IOC_RESET _IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ _IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ _IO(GF_IOC_MAGIC, 4)
static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gf_dev = filp->private_data;
	u8 netlink_route = NETLINK_TEST;
	long ret = 0;

	mutex_lock(&gf_lock);
	if (!gf_dev->spi) {
		ret = -ENODEV;
		goto unlock;
	}

	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &netlink_route,
				 sizeof(netlink_route)))
			ret = -EFAULT;
		break;
	case GF_IOC_DISABLE_IRQ:
		ret = gf_set_irq_wake(gf_dev, false);
		break;
	case GF_IOC_ENABLE_IRQ:
		ret = gf_set_irq_wake(gf_dev, true);
		break;
	case GF_IOC_RESET:
		gpio_reset(gf_dev);
		break;
	default:
		break;
	}

unlock:
	mutex_unlock(&gf_lock);
	return ret;
}

static int gf_open(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf_dev = &gf;
	int ret = 0;

	mutex_lock(&gf_lock);
	if (!gf_dev->spi || gf_dev->devt != inode->i_rdev) {
		ret = -ENODEV;
		goto unlock;
	}

	if (!gf_dev->users) {
		ret = gf_setup(gf_dev);
		if (ret)
			goto unlock;
		gpio_reset(gf_dev);
	}
	gf_dev->users++;
	filp->private_data = gf_dev;
	nonseekable_open(inode, filp);
unlock:
	mutex_unlock(&gf_lock);
	return ret;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf_dev = filp->private_data;

	mutex_lock(&gf_lock);
	if (!--gf_dev->users && gf_dev->spi)
		gf_cleanup(gf_dev);
	mutex_unlock(&gf_lock);

	return 0;
}

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = gf_ioctl,
	.open = gf_open,
	.release = gf_release,
};

static struct class *gf_class;
#define N_SPI_MINORS 256
static DECLARE_BITMAP(minors, N_SPI_MINORS);
static LIST_HEAD(device_list);
static int SPIDEV_MAJOR;
#define GF_DEV_NAME "goodix_fp"
#define GF_INPUT_NAME "uinput-goodix"
static int gf_probe(struct platform_device *pdev)
{
	struct gf_dev *gf_dev = &gf;
	struct device *dev;
	unsigned long minor;
	int ret;

	mutex_lock(&gf_lock);
	if (gf_dev->spi || gf_dev->users) {
		ret = -EBUSY;
		goto unlock;
	}

	gf_dev->irq = -EINVAL;
	gf_dev->irq_gpio = gf_dev->rst_gpio = gf_dev->pwr_gpio = -EINVAL;
	gf_dev->input = input_allocate_device();
	if (!gf_dev->input) {
		ret = -ENOMEM;
		goto unlock;
	}
	gf_dev->input->name = GF_INPUT_NAME;
	ret = input_register_device(gf_dev->input);
	if (ret) {
		input_free_device(gf_dev->input);
		goto unlock;
	}

	gf_dev->fp_wakelock = wakeup_source_register(&pdev->dev, "fp_wakelock");
	if (!gf_dev->fp_wakelock)
		dev_warn(&pdev->dev, "Failed to register wakelock\n");

	minor = find_first_zero_bit(minors, N_SPI_MINORS);
	gf_dev->devt = MKDEV(SPIDEV_MAJOR, minor);
	dev = device_create(gf_class, &pdev->dev, gf_dev->devt, gf_dev,
			    GF_DEV_NAME);
	if (IS_ERR(dev)) {
		wakeup_source_unregister(gf_dev->fp_wakelock);
		input_unregister_device(gf_dev->input);
		ret = PTR_ERR(dev);
		goto unlock;
	}

	INIT_LIST_HEAD(&gf_dev->device_entry);
	set_bit(minor, minors);
	list_add(&gf_dev->device_entry, &device_list);
	gf_dev->spi = pdev;
unlock:
	mutex_unlock(&gf_lock);
	return ret;
}

static int gf_remove(struct platform_device *pdev)
{
	struct gf_dev *gf_dev = &gf;

	mutex_lock(&gf_lock);
	gf_cleanup(gf_dev);
	gf_dev->spi = NULL;
	wakeup_source_unregister(gf_dev->fp_wakelock);
	input_unregister_device(gf_dev->input);
	list_del(&gf_dev->device_entry);
	clear_bit(MINOR(gf_dev->devt), minors);
	device_destroy(gf_class, gf_dev->devt);
	mutex_unlock(&gf_lock);

	return 0;
}

static const struct of_device_id gx_match_table[] = {
	{.compatible = "goodix,fingerprint"},
	{},
};

static struct platform_driver gf_driver = {
	.driver = {
		.name = GF_DEV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = gx_match_table,
	},
	.probe = gf_probe,
	.remove = gf_remove,
};

#define CHRD_DRIVER_NAME "goodix_fp_spi"
#define CLASS_NAME "goodix_fp"
static int __init gf_init(void)
{
	int ret;

	ret = register_chrdev(0, CHRD_DRIVER_NAME, &gf_fops);
	if (ret < 0)
		return ret;
	SPIDEV_MAJOR = ret;
	gf_class = class_create(THIS_MODULE, CLASS_NAME);
	if (IS_ERR(gf_class)) {
		ret = PTR_ERR(gf_class);
		goto unregister_chrdev;
	}
	ret = netlink_init();
	if (ret)
		goto destroy_class;
	ret = platform_driver_register(&gf_driver);
	if (!ret)
		return 0;

	netlink_exit();
destroy_class:
	class_destroy(gf_class);
unregister_chrdev:
	unregister_chrdev(SPIDEV_MAJOR, CHRD_DRIVER_NAME);
	return ret;
}
module_init(gf_init);

static inline void __exit gf_exit(void) {
	platform_driver_unregister(&gf_driver);
	netlink_exit();
	class_destroy(gf_class);
	unregister_chrdev(SPIDEV_MAJOR, CHRD_DRIVER_NAME);
}
module_exit(gf_exit);

MODULE_AUTHOR("Jiangtao Yi, <yijiangtao@goodix.com>");
MODULE_AUTHOR("Jandy Gou, <gouqingsong@goodix.com>");
MODULE_AUTHOR("Jebaitedneko, <Jebaitedneko@gmail.com>");
MODULE_DESCRIPTION("goodix fingerprint sensor device driver");
MODULE_LICENSE("GPL");

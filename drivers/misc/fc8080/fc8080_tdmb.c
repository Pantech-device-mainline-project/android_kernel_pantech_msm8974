// SPDX-License-Identifier: GPL-2.0
/*
 * The T-DMB receiver FCI FC8080 on SPI, as /dev/tdmb.
 *
 * The chip code (bbm, fc8080_*, fci_*) is that of FCI, as in the Pantech
 * downstream kernel; this is the glue to the SPI bus, the board and the
 * character device that the downstream dmb_spi, dmb_hw and tdmb_dev were.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <uapi/linux/fc8080.h>

#include "fci_types.h"
#include "fc8080_regs.h"
#include "fc8080_isr.h"
#include "fc8080_spi.h"
#include "fci_tun.h"
#include "bbm.h"

#define FC8080_FIFO_SIZE	SZ_256K

struct spi_device *fc8080_spi_device;

struct fc8080 {
	struct device *dev;
	struct gpio_desc *power_gpio;
	struct clk *xo;
	int irq;
	struct miscdevice misc;

	/* The chip: the ioctls and the interrupt thread */
	struct mutex lock;
	bool powered;
	u8 service_type;
	u8 subch_id;

	/* The records for read() */
	DECLARE_KFIFO_PTR(fifo, u8);
	struct mutex read_lock;
	wait_queue_head_t wait;
	u32 dropped;
	u8 record[FC8080_RECORD_MAX];

	unsigned int users;
};

static struct fc8080 *fc8080;

static void fc8080_push(struct fc8080 *fc, u8 type, u8 subch_id, const u8 *data,
			int length)
{
	struct fc8080_record *rec = (struct fc8080_record *)fc->record;
	unsigned int len = sizeof(*rec) + length;

	if (length <= 0 || len > sizeof(fc->record))
		return;

	if (kfifo_avail(&fc->fifo) < len) {
		fc->dropped++;
		return;
	}

	rec->type = type;
	rec->subch_id = subch_id;
	rec->length = length;
	memcpy(rec + 1, data, length);
	kfifo_in(&fc->fifo, fc->record, len);
	wake_up_interruptible(&fc->wait);
}

static s32 fc8080_fic_callback(u32 userdata, u8 *data, s32 length)
{
	fc8080_push(fc8080, FC8080_RECORD_FIC, 0, data, length);
	return 0;
}

static s32 fc8080_msc_callback(u32 userdata, u8 subch_id, u8 *data, s32 length)
{
	fc8080_push(fc8080, FC8080_RECORD_MSC, subch_id, data, length);
	return 0;
}

static irqreturn_t fc8080_irq_thread(int irq, void *data)
{
	struct fc8080 *fc = data;

	mutex_lock(&fc->lock);
	if (fc->powered)
		fc8080_isr(NULL);
	mutex_unlock(&fc->lock);

	return IRQ_HANDLED;
}

/* The FIC buffer interrupt, with the buffers of the services */
static void fc8080_fic_enable(bool enable)
{
	u16 mask;

	bbm_com_word_read(NULL, BBM_BUF_INT, &mask);
	if (enable)
		mask |= 0x100;
	else
		mask &= ~0x100;
	bbm_com_word_write(NULL, BBM_BUF_INT, mask);
	bbm_com_word_write(NULL, BBM_BUF_ENABLE, mask);
}

static void fc8080_power_off(struct fc8080 *fc)
{
	if (!fc->powered)
		return;

	fc->powered = false;
	gpiod_set_value_cansleep(fc->power_gpio, 0);
	msleep(1);
	clk_disable_unprepare(fc->xo);
}

static int fc8080_power_on(struct fc8080 *fc)
{
	int ret, i;

	if (fc->powered)
		return 0;

	ret = clk_prepare_enable(fc->xo);
	if (ret)
		return ret;

	/* As downstream: the chip does not always answer the first time */
	for (i = 0; i < 10; i++) {
		gpiod_set_value_cansleep(fc->power_gpio, 1);
		msleep(35);

		if (!bbm_com_hostif_select(NULL, BBM_SPI) &&
		    bbm_com_probe(NULL) == BBM_OK)
			break;

		gpiod_set_value_cansleep(fc->power_gpio, 0);
		msleep(250);
	}
	if (i == 10) {
		dev_err(fc->dev, "no answer from the chip\n");
		ret = -ENODEV;
		goto err;
	}

	bbm_com_fic_callback_register(0, fc8080_fic_callback);
	bbm_com_msc_callback_register(0, fc8080_msc_callback);

	if (bbm_com_init(NULL) ||
	    bbm_com_tuner_select(NULL, FC8080_TUNER, BAND3_TYPE)) {
		dev_err(fc->dev, "failed to init the chip\n");
		ret = -EIO;
		goto err;
	}

	fc->powered = true;
	fc->service_type = 0;

	return 0;

err:
	gpiod_set_value_cansleep(fc->power_gpio, 0);
	clk_disable_unprepare(fc->xo);
	return ret;
}

static void fc8080_stop(struct fc8080 *fc)
{
	switch (fc->service_type) {
	case FC8080_SERVICE_DAB:
		bbm_com_audio_deselect(NULL, 0, 2);
		break;
	case FC8080_SERVICE_DMB:
		bbm_com_video_deselect(NULL, 0, 0, 0);
		break;
	case FC8080_SERVICE_DATA:
		bbm_com_data_deselect(NULL, 0, 1);
		break;
	default:
		break;
	}
	fc->service_type = 0;

	bbm_com_word_write(NULL, BBM_BUF_ENABLE, 0);
	msleep(60);
}

static int fc8080_tune(struct fc8080 *fc, struct fc8080_tune *tune)
{
	fc8080_stop(fc);

	if (bbm_com_tuner_set_freq(NULL, tune->freq_khz))
		return -EIO;

	tune->locked = bbm_com_scan_status(NULL) == BBM_OK;
	if (tune->locked)
		fc8080_fic_enable(true);

	return 0;
}

static int fc8080_start(struct fc8080 *fc, struct fc8080_service *svc)
{
	s32 res;

	fc8080_stop(fc);

	if (bbm_com_tuner_set_freq(NULL, svc->freq_khz))
		return -EIO;

	/* The FIC is not needed while a service plays */
	fc8080_fic_enable(false);

	switch (svc->type) {
	case FC8080_SERVICE_DAB:
		bbm_com_word_write(NULL, BBM_BUF_CH2_END,
				   CH2_BUF_START + svc->bitrate * 12 * 2 - 1);
		bbm_com_word_write(NULL, BBM_BUF_CH2_THR,
				   svc->bitrate * 6 * 2 - 1);
		res = bbm_com_audio_select(NULL, svc->subch_id, 2);
		break;
	case FC8080_SERVICE_DMB:
		res = bbm_com_video_select(NULL, svc->subch_id, 0, 0);
		break;
	case FC8080_SERVICE_DATA:
		res = bbm_com_data_select(NULL, svc->subch_id, 1);
		break;
	default:
		return -EINVAL;
	}
	if (res)
		return -EIO;

	fc->service_type = svc->type;
	fc->subch_id = svc->subch_id;

	return 0;
}

static int fc8080_ant_level(u32 pcber)
{
	if (pcber >= 1000)
		return 0;
	if (pcber >= 750)
		return 1;
	if (pcber >= 500)
		return 2;
	if (pcber >= 200)
		return 3;
	return 4;
}

static void fc8080_signal(struct fc8080 *fc, struct fc8080_signal *sig)
{
	struct {
		u32 start;
		u16 reserved0;
		u16 reserved1;
		u32 reserved2;
		u32 dmp_ber_rxd_bits;
		u32 dmp_ber_err_bits;
		u16 ber_rxd_rsps;
		u16 ber_err_rsps;
		u32 ber_err_bits;
	} __packed dm;
	u8 sync = 0;
	u64 bits;

	bbm_com_read(NULL, BBM_SYNC_STAT, &sync);
	sig->locked = !!(sync & 0x20);

	bbm_com_bulk_read(NULL, BBM_DM, (u8 *)&dm, sizeof(dm));
	sig->rssi = (s8)(dm.ber_err_bits >> 24);
	dm.ber_err_bits &= 0xffffff;
	dm.dmp_ber_err_bits &= 0xffffff;

	if (!dm.dmp_ber_rxd_bits)
		sig->pcber = 20000;
	else
		sig->pcber = div_u64((u64)dm.dmp_ber_err_bits * 10000,
				     dm.dmp_ber_rxd_bits);

	bits = (u64)dm.ber_rxd_rsps * 204 * 8;
	if (!bits)
		sig->rsber = 20000;
	else
		sig->rsber = div64_u64((u64)dm.ber_err_bits * 10000, bits);

	sig->level = fc8080_ant_level(sig->pcber);
	sig->dropped = fc->dropped;
}

static long fc8080_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct fc8080 *fc = container_of(file->private_data, struct fc8080, misc);
	void __user *uarg = (void __user *)arg;
	struct fc8080_service svc;
	struct fc8080_signal sig;
	struct fc8080_tune tune;
	u32 on;
	int ret;

	mutex_lock(&fc->lock);

	if (cmd != FC8080_IOC_POWER && !fc->powered) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FC8080_IOC_POWER:
		ret = get_user(on, (u32 __user *)uarg);
		if (ret)
			break;
		if (on) {
			ret = fc8080_power_on(fc);
		} else {
			fc8080_stop(fc);
			fc8080_power_off(fc);
		}
		break;
	case FC8080_IOC_TUNE:
		ret = -EFAULT;
		if (copy_from_user(&tune, uarg, sizeof(tune)))
			break;
		ret = fc8080_tune(fc, &tune);
		if (!ret && copy_to_user(uarg, &tune, sizeof(tune)))
			ret = -EFAULT;
		break;
	case FC8080_IOC_START:
		ret = -EFAULT;
		if (copy_from_user(&svc, uarg, sizeof(svc)))
			break;
		ret = fc8080_start(fc, &svc);
		break;
	case FC8080_IOC_STOP:
		fc8080_stop(fc);
		ret = 0;
		break;
	case FC8080_IOC_SIGNAL:
		memset(&sig, 0, sizeof(sig));
		fc8080_signal(fc, &sig);
		ret = copy_to_user(uarg, &sig, sizeof(sig)) ? -EFAULT : 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	/* Drop what was received for the previous channel or service */
	if (!ret && (cmd == FC8080_IOC_TUNE || cmd == FC8080_IOC_START ||
		     cmd == FC8080_IOC_STOP || cmd == FC8080_IOC_POWER)) {
		mutex_lock(&fc->read_lock);
		kfifo_reset(&fc->fifo);
		fc->dropped = 0;
		mutex_unlock(&fc->read_lock);
	}

out:
	mutex_unlock(&fc->lock);
	return ret;
}

static ssize_t fc8080_read(struct file *file, char __user *buf, size_t count,
			   loff_t *ppos)
{
	struct fc8080 *fc = container_of(file->private_data, struct fc8080, misc);
	struct fc8080_record rec;
	unsigned int copied, total = 0;
	int ret;

	if (count < FC8080_RECORD_MAX)
		return -EINVAL;

	if (kfifo_is_empty(&fc->fifo)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(fc->wait,
					       !kfifo_is_empty(&fc->fifo));
		if (ret)
			return ret;
	}

	mutex_lock(&fc->read_lock);
	/* Whole records only, as many as fit */
	while (kfifo_out_peek(&fc->fifo, (u8 *)&rec, sizeof(rec)) == sizeof(rec)) {
		unsigned int len = sizeof(rec) + rec.length;

		if (total + len > count || kfifo_len(&fc->fifo) < len)
			break;

		ret = kfifo_to_user(&fc->fifo, buf + total, len, &copied);
		if (ret) {
			mutex_unlock(&fc->read_lock);
			return ret;
		}
		total += copied;
	}
	mutex_unlock(&fc->read_lock);

	return total;
}

static __poll_t fc8080_poll(struct file *file, poll_table *wait)
{
	struct fc8080 *fc = container_of(file->private_data, struct fc8080, misc);

	poll_wait(file, &fc->wait, wait);

	return kfifo_is_empty(&fc->fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int fc8080_open(struct inode *inode, struct file *file)
{
	struct fc8080 *fc = container_of(file->private_data, struct fc8080, misc);

	mutex_lock(&fc->lock);
	fc->users++;
	mutex_unlock(&fc->lock);

	return 0;
}

static int fc8080_release(struct inode *inode, struct file *file)
{
	struct fc8080 *fc = container_of(file->private_data, struct fc8080, misc);

	/* Do not leave the receiver on for nobody */
	mutex_lock(&fc->lock);
	if (!--fc->users && fc->powered) {
		fc8080_stop(fc);
		fc8080_power_off(fc);
	}
	mutex_unlock(&fc->lock);

	return 0;
}

static const struct file_operations fc8080_fops = {
	.owner = THIS_MODULE,
	.open = fc8080_open,
	.release = fc8080_release,
	.read = fc8080_read,
	.poll = fc8080_poll,
	.unlocked_ioctl = fc8080_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static int fc8080_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fc8080 *fc;
	int ret;

	if (fc8080)
		return -EBUSY;

	fc = devm_kzalloc(dev, sizeof(*fc), GFP_KERNEL);
	if (!fc)
		return -ENOMEM;

	fc->dev = dev;
	mutex_init(&fc->lock);
	mutex_init(&fc->read_lock);
	init_waitqueue_head(&fc->wait);

	ret = kfifo_alloc(&fc->fifo, FC8080_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	fc->power_gpio = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(fc->power_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(fc->power_gpio),
				    "failed to get the power GPIO\n");
		goto err_fifo;
	}

	fc->xo = devm_clk_get_optional(dev, "xo");
	if (IS_ERR(fc->xo)) {
		ret = dev_err_probe(dev, PTR_ERR(fc->xo),
				    "failed to get the XO clock\n");
		goto err_fifo;
	}

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		goto err_fifo;
	fc8080_spi_device = spi;
	fc8080 = fc;

	fc->irq = spi->irq;
	ret = devm_request_threaded_irq(dev, fc->irq, NULL, fc8080_irq_thread,
					IRQF_ONESHOT, "fc8080", fc);
	if (ret) {
		dev_err(dev, "failed to request the IRQ: %d\n", ret);
		goto err_global;
	}

	fc->misc.minor = MISC_DYNAMIC_MINOR;
	fc->misc.name = "tdmb";
	fc->misc.fops = &fc8080_fops;
	fc->misc.parent = dev;
	ret = misc_register(&fc->misc);
	if (ret)
		goto err_global;

	spi_set_drvdata(spi, fc);

	return 0;

err_global:
	fc8080 = NULL;
	fc8080_spi_device = NULL;
err_fifo:
	kfifo_free(&fc->fifo);
	return ret;
}

static void fc8080_remove(struct spi_device *spi)
{
	struct fc8080 *fc = spi_get_drvdata(spi);

	misc_deregister(&fc->misc);
	devm_free_irq(fc->dev, fc->irq, fc);

	mutex_lock(&fc->lock);
	fc8080_power_off(fc);
	mutex_unlock(&fc->lock);

	kfifo_free(&fc->fifo);
	fc8080 = NULL;
	fc8080_spi_device = NULL;
}

static const struct of_device_id fc8080_of_match[] = {
	{ .compatible = "fci,fc8080" },
	{ }
};
MODULE_DEVICE_TABLE(of, fc8080_of_match);

static const struct spi_device_id fc8080_spi_ids[] = {
	{ "fc8080" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fc8080_spi_ids);

static struct spi_driver fc8080_driver = {
	.driver = {
		.name = "fc8080",
		.of_match_table = fc8080_of_match,
	},
	.id_table = fc8080_spi_ids,
	.probe = fc8080_probe,
	.remove = fc8080_remove,
};
module_spi_driver(fc8080_driver);

MODULE_DESCRIPTION("FCI FC8080 T-DMB receiver");
MODULE_LICENSE("GPL");

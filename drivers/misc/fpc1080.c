// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint Cards FPC1080 swipe sensor.
 *
 * The sensor has eight lines of 128 pixels under which the finger is drawn.
 * The driver has it take frame after frame for as long as the finger is on
 * it, keeps the frames in which the finger moved and hands them to user
 * space, which puts the picture together and does the matching.
 *
 * The character device and its ioctls are those of the driver of the vendor
 * (FPC1080 swipe sensor driver, Fingerprint Cards AB). Of its navigation
 * modes, in which the sensor is a pointing device, there is the swipe one:
 * a swipe up or down on the sensor is a key of the arrow up or down. It runs
 * whenever nothing is captured, unless user space stops it.
 *
 * On some boards the sensor sits in a cover that can be taken off. Such a
 * board has a line that tells that the cover is there, and the sensor is
 * set up when it is put on.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define FPC1080_SMRT_DATA			0x10
#define FPC1080_FNGR_DRIVE_CONF			0x1c
#define  FPC1080_SPI_FNGR_DRV_EXT		BIT(1)
#define  FPC1080_SPI_SMRT_SENS_EN		BIT(0)
#define FPC1080_WAIT_FOR_FINGER_PRESENT		0x24
#define FPC1080_ACTIVATE_DEEP_SLEEP		0x2c
#define FPC1080_SET_SMART_REF			0x48
#define FPC1080_RD_INTERRUPT_WITH_CLEAR		0x64
#define  FPC1080_IRQ_REBOOT			0xff
#define  FPC1080_IRQ_FING_UP			BIT(1)
#define FPC1080_REG_HW_ID			0x9c
#define  FPC1080_HARDWARE_ID			0x1a
#define FPC1080_ADC_OFFSET			0xa0
#define FPC1080_ADC_GAIN			0xa4
#define FPC1080_PXL_SETUP			0xa8
#define FPC1080_CAPTURE_IMAGE			0xc0
#define FPC1080_READ_AND_CAPTURE_IMAGE		0xcc

/* The answer to FPC1080_SMRT_DATA, after the two bytes of the command */
#define FPC1080_SMRT_Y				3
#define FPC1080_SMRT_X				4

#define FPC1080_FRAME_SIZE			(128 * 8)
#define FPC1080_MAX_FRAMES			256

#define FPC1080_ATTACH_DEBOUNCE			msecs_to_jiffies(20)
/* What the cover needs to sit before the sensor is talked to */
#define FPC1080_ATTACH_SETTLE			msecs_to_jiffies(2000)
/* From an interrupt of a swipe until user space has read and matched it */
#define FPC1080_WAKE_MS				2000

#define FPC1080_IOCTL_START_CAPTURE		_IO(0xfc, 0)
#define FPC1080_IOCTL_ABORT_CAPTURE		_IO(0xfc, 1)
#define FPC1080_IOCTL_START_NAVI		_IOW(0xfc, 4, int)
#define FPC1080_IOCTL_STOP_NAVI			_IO(0xfc, 5)

/*
 * The navigation of the vendor: where in a frame a line of the one before is
 * looked for, and how far the finger goes for a swipe to count
 */
#define FPC1080_NAV_WIDTH			128
#define FPC1080_NAV_ROWS			8
#define FPC1080_NAV_PADDING			24
#define FPC1080_NAV_RANGE_X			4
#define FPC1080_NAV_RANGE_Y			6
#define FPC1080_NAV_MIN_CONTRAST		1400
#define FPC1080_SWIPE_THRESHOLD			20

struct fpc1080 {
	struct spi_device *spi;
	struct miscdevice misc;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *attach_gpio;
	int irq;

	/* The sensor, the capture it is doing and the state below */
	struct mutex lock;
	bool present;
	bool removed;

	wait_queue_head_t irq_wait;
	bool irq_seen;
	/* The capture work holds it while it may use the SPI */
	struct mutex io_lock;
	bool suspended;
	bool irq_wake;

	struct work_struct capture_work;
	bool capture_stop;
	bool capture_done;
	wait_queue_head_t data_wait;
	/* Read by one reader at a time (read_lock), written by the capture */
	struct mutex read_lock;
	DECLARE_KFIFO_PTR(frames, u8);

	struct delayed_work attach_work;

	/* Navigation: what user space wants, and whether it is what runs */
	struct input_dev *input;
	bool nav_wanted;
	bool nav;
	u8 *nav_frame[2];
	int nav_sum;
	bool nav_key_sent;

	u8 adc_gain;
	u8 adc_offset;
	u8 pxl_setup;

	u32 frames_captured;
	u32 frames_stored;

	/* Transfer buffers, in memory of their own for the controller */
	u8 *frame;
	u8 tx[8] ____cacheline_aligned;
	u8 rx[8];
};

static int fpc1080_xfer(struct fpc1080 *fpc, unsigned int len, bool rx)
{
	struct spi_transfer t = {
		.tx_buf = fpc->tx,
		.rx_buf = rx ? fpc->rx : NULL,
		.len = len,
	};

	return spi_sync_transfer(fpc->spi, &t, 1);
}

/* A command of one byte */
static int fpc1080_cmd(struct fpc1080 *fpc, u8 cmd)
{
	fpc->tx[0] = cmd;

	return fpc1080_xfer(fpc, 1, false);
}

static int fpc1080_write_reg(struct fpc1080 *fpc, u8 reg, u8 val)
{
	fpc->tx[0] = reg;
	fpc->tx[1] = val;

	return fpc1080_xfer(fpc, 2, false);
}

/* The sensor answers in the byte after the one of the register */
static int fpc1080_read_reg(struct fpc1080 *fpc, u8 reg, u8 *val)
{
	int ret;

	fpc->tx[0] = reg;
	fpc->tx[1] = 0;

	ret = fpc1080_xfer(fpc, 2, true);
	if (ret)
		return ret;

	*val = fpc->rx[1];

	return 0;
}

static irqreturn_t fpc1080_interrupt(int irq, void *data)
{
	struct fpc1080 *fpc = data;

	/* A swipe user space waits for: stay up until it has looked at it */
	if (!READ_ONCE(fpc->capture_done))
		pm_wakeup_event(&fpc->spi->dev, FPC1080_WAKE_MS);

	WRITE_ONCE(fpc->irq_seen, true);
	wake_up(&fpc->irq_wait);

	return IRQ_HANDLED;
}

/*
 * The capture work is not frozen in a suspend, as it waits for the finger that
 * ends it. Keep it off the SPI until the resume.
 */
static void fpc1080_io_lock(struct fpc1080 *fpc)
{
	mutex_lock(&fpc->io_lock);
	while (fpc->suspended && !READ_ONCE(fpc->capture_stop)) {
		mutex_unlock(&fpc->io_lock);
		wait_event_idle(fpc->irq_wait, !READ_ONCE(fpc->suspended) ||
				READ_ONCE(fpc->capture_stop));
		mutex_lock(&fpc->io_lock);
	}
}

/*
 * Wait for the sensor to raise its interrupt line and read why it did, which
 * lowers the line again. The sensor waits for a finger for as long as it
 * takes, so this only ends on its own when the capture is stopped.
 */
static int fpc1080_wait_irq(struct fpc1080 *fpc, u8 *status)
{
	/* Navigation waits for a finger for hours: do not poll for the stop */
	mutex_unlock(&fpc->io_lock);
	wait_event_interruptible(fpc->irq_wait, READ_ONCE(fpc->irq_seen) ||
				 READ_ONCE(fpc->capture_stop));
	fpc1080_io_lock(fpc);
	if (READ_ONCE(fpc->capture_stop))
		return -EINTR;
	if (!READ_ONCE(fpc->irq_seen))
		return -EINTR;

	WRITE_ONCE(fpc->irq_seen, false);

	return fpc1080_read_reg(fpc, FPC1080_RD_INTERRUPT_WITH_CLEAR, status);
}

static int fpc1080_cmd_wait_irq(struct fpc1080 *fpc, u8 cmd, u8 *status)
{
	int ret;

	ret = fpc1080_cmd(fpc, cmd);
	if (ret)
		return ret;

	return fpc1080_wait_irq(fpc, status);
}

/*
 * Reset the sensor, which ends whatever it was doing. It raises the
 * interrupt line when it is ready and gives the reset as the reason.
 */
static int fpc1080_reset(struct fpc1080 *fpc)
{
	u8 status;
	int ret;

	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	usleep_range(1000, 1500);
	disable_irq(fpc->irq);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(1250, 2000);

	if (!gpiod_get_value_cansleep(fpc->irq_gpio)) {
		usleep_range(2000, 3000);
		if (!gpiod_get_value_cansleep(fpc->irq_gpio)) {
			enable_irq(fpc->irq);
			return -EIO;
		}
	}

	WRITE_ONCE(fpc->irq_seen, false);
	enable_irq(fpc->irq);

	ret = fpc1080_read_reg(fpc, FPC1080_RD_INTERRUPT_WITH_CLEAR, &status);
	if (ret)
		return ret;

	if (status != FPC1080_IRQ_REBOOT) {
		dev_err(&fpc->spi->dev, "status %#x after the reset\n", status);
		return -EIO;
	}

	/* The edge of the line going up was taken with the IRQ disabled */
	WRITE_ONCE(fpc->irq_seen, false);

	return 0;
}

static void fpc1080_power_off(struct fpc1080 *fpc)
{
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	gpiod_set_value_cansleep(fpc->power_gpio, 0);
	fpc->present = false;
}

/* Power the sensor up and see that it is the one. Called with the lock. */
static int fpc1080_power_on(struct fpc1080 *fpc)
{
	struct device *dev = &fpc->spi->dev;
	u8 id;
	int ret;

	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	gpiod_set_value_cansleep(fpc->power_gpio, 1);
	usleep_range(150, 300);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(1000, 1500);

	ret = fpc1080_reset(fpc);
	if (ret) {
		dev_dbg(dev, "no answer to the reset: %d\n", ret);
		goto err_off;
	}

	ret = fpc1080_read_reg(fpc, FPC1080_REG_HW_ID, &id);
	if (ret)
		goto err_off;

	if (id != FPC1080_HARDWARE_ID) {
		dev_err(dev, "hardware ID %#x, not %#x\n", id,
			FPC1080_HARDWARE_ID);
		ret = -ENODEV;
		goto err_off;
	}

	ret = fpc1080_cmd(fpc, FPC1080_ACTIVATE_DEEP_SLEEP);
	if (ret)
		goto err_off;

	fpc->present = true;
	dev_info(dev, "FPC1080 found\n");

	return 0;

err_off:
	fpc1080_power_off(fpc);

	return ret;
}

/*
 * Has the finger moved since the frame that was kept? The sensor compares
 * the frames itself and tells by how much they differ.
 */
static int fpc1080_moved(struct fpc1080 *fpc, int min_y)
{
	int ret;

	memset(fpc->tx, 0, sizeof(fpc->tx));
	fpc->tx[0] = FPC1080_SMRT_DATA;

	ret = fpc1080_xfer(fpc, 8, true);
	if (ret)
		return ret;

	return fpc->rx[2 + FPC1080_SMRT_X] > 0 ||
	       fpc->rx[2 + FPC1080_SMRT_Y] >= min_y;
}

/* Read the frame that was taken and have the sensor take the next one */
static int fpc1080_read_frame(struct fpc1080 *fpc)
{
	struct spi_transfer t[2] = {
		{
			.tx_buf = fpc->tx,
			.len = 2,
		}, {
			.rx_buf = fpc->frame,
			.len = FPC1080_FRAME_SIZE,
		},
	};
	int ret;

	fpc->tx[0] = FPC1080_READ_AND_CAPTURE_IMAGE;
	fpc->tx[1] = 0;

	ret = spi_sync_transfer(fpc->spi, t, ARRAY_SIZE(t));
	if (ret)
		return ret;

	/* A reader that does not keep up loses the end of the swipe */
	if (kfifo_avail(&fpc->frames) >= FPC1080_FRAME_SIZE) {
		kfifo_in(&fpc->frames, fpc->frame, FPC1080_FRAME_SIZE);
		fpc->frames_stored++;
	}

	wake_up_interruptible(&fpc->data_wait);

	return 0;
}

static int fpc1080_capture(struct fpc1080 *fpc)
{
	bool keep = true;
	u8 status;
	int ret;

	ret = fpc1080_write_reg(fpc, FPC1080_ADC_GAIN, fpc->adc_gain);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_ADC_OFFSET, fpc->adc_offset);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_PXL_SETUP, fpc->pxl_setup);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_FNGR_DRIVE_CONF,
				FPC1080_SPI_FNGR_DRV_EXT |
				FPC1080_SPI_SMRT_SENS_EN);
	if (ret)
		return ret;

	ret = fpc1080_cmd_wait_irq(fpc, FPC1080_WAIT_FOR_FINGER_PRESENT,
				   &status);
	if (ret)
		return ret;

	ret = fpc1080_cmd_wait_irq(fpc, FPC1080_CAPTURE_IMAGE, &status);
	if (ret)
		return ret;

	while (!READ_ONCE(fpc->capture_stop)) {
		fpc->frames_captured++;

		if (keep) {
			/* The frames after this one are compared with it */
			ret = fpc1080_cmd_wait_irq(fpc, FPC1080_SET_SMART_REF,
						   &status);
			if (ret)
				return ret;

			ret = fpc1080_read_frame(fpc);
			if (ret)
				return ret;

			ret = fpc1080_wait_irq(fpc, &status);
		} else {
			ret = fpc1080_cmd_wait_irq(fpc, FPC1080_CAPTURE_IMAGE,
						   &status);
		}
		if (ret)
			return ret;

		if (status & FPC1080_IRQ_FING_UP)
			return 0;

		ret = fpc1080_moved(fpc, 3);
		if (ret < 0)
			return ret;

		keep = ret;
	}

	return -EINTR;
}

/* How the lines in the middle of two frames differ, one moved by (x, y) */
static int fpc1080_nav_diff(const u8 *a, const u8 *b)
{
	int diff = 0;
	int x, y;

	for (y = 0; y < FPC1080_NAV_ROWS - FPC1080_NAV_RANGE_Y; y++)
		for (x = 0; x < FPC1080_NAV_WIDTH - 2 * FPC1080_NAV_PADDING; x++)
			diff += abs(a[x + y * FPC1080_NAV_WIDTH] -
				    b[x + y * FPC1080_NAV_WIDTH]);

	return diff;
}

/*
 * Find how far the finger went from one frame to the next, as the vendor
 * driver does: the shift of one that matches the other best, and none if
 * that is not much better a match than none
 */
static int fpc1080_nav_movement(const u8 *prev, const u8 *cur)
{
	const u8 *p = prev + FPC1080_NAV_PADDING;
	const u8 *c = cur + FPC1080_NAV_PADDING;
	int min_diff = 255 * 40;
	int same1 = 0, same2 = 0;
	int mx = 0, my = 0;
	int x, y, diff;

	for (y = 0; y < FPC1080_NAV_RANGE_Y; y++) {
		for (x = -FPC1080_NAV_RANGE_X; x <= FPC1080_NAV_RANGE_X; x++) {
			int off = x + y * FPC1080_NAV_WIDTH;

			diff = fpc1080_nav_diff(p, c + off);
			if (diff < min_diff) {
				min_diff = diff;
				mx = x;
				my = y;
			}
			if (!x && !y)
				same1 = diff;

			diff = fpc1080_nav_diff(c, p + off);
			if (diff < min_diff) {
				min_diff = diff;
				mx = -x;
				my = -y;
			}
			if (!x && !y)
				same2 = diff;
		}
	}

	if ((mx || my) && min_diff &&
	    max(same1, same2) * 1000 / min_diff < FPC1080_NAV_MIN_CONTRAST)
		return 0;

	return my;
}

/* One key per swipe, once the finger has gone far enough up or down */
static void fpc1080_nav_swipe(struct fpc1080 *fpc, int dy)
{
	unsigned int key;

	if (fpc->nav_key_sent)
		return;

	fpc->nav_sum += dy;
	if (abs(fpc->nav_sum) < FPC1080_SWIPE_THRESHOLD)
		return;

	key = fpc->nav_sum > 0 ? KEY_DOWN : KEY_UP;
	input_report_key(fpc->input, key, 1);
	input_sync(fpc->input);
	input_report_key(fpc->input, key, 0);
	input_sync(fpc->input);
	fpc->nav_key_sent = true;
}

/* Read the frame that was taken into buf and have the sensor take the next */
static int fpc1080_read_nav_frame(struct fpc1080 *fpc, u8 *buf)
{
	struct spi_transfer t[2] = {
		{
			.tx_buf = fpc->tx,
			.len = 2,
		}, {
			.rx_buf = buf,
			.len = FPC1080_FRAME_SIZE,
		},
	};

	fpc->tx[0] = FPC1080_READ_AND_CAPTURE_IMAGE;
	fpc->tx[1] = 0;

	return spi_sync_transfer(fpc->spi, t, ARRAY_SIZE(t));
}

/* The capture of the vendor's navigation, for as long as it is not stopped */
static int fpc1080_navigate(struct fpc1080 *fpc)
{
	unsigned int cur;
	bool keep, first;
	u8 status;
	int ret;

	ret = fpc1080_write_reg(fpc, FPC1080_ADC_GAIN, fpc->adc_gain);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_ADC_OFFSET, fpc->adc_offset);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_PXL_SETUP, fpc->pxl_setup);
	if (ret)
		return ret;

	ret = fpc1080_write_reg(fpc, FPC1080_FNGR_DRIVE_CONF,
				FPC1080_SPI_FNGR_DRV_EXT |
				FPC1080_SPI_SMRT_SENS_EN);
	if (ret)
		return ret;

	while (!READ_ONCE(fpc->capture_stop)) {
		ret = fpc1080_cmd_wait_irq(fpc, FPC1080_WAIT_FOR_FINGER_PRESENT,
					   &status);
		if (ret)
			return ret;

		ret = fpc1080_cmd_wait_irq(fpc, FPC1080_CAPTURE_IMAGE, &status);
		if (ret)
			return ret;

		fpc->nav_sum = 0;
		fpc->nav_key_sent = false;
		keep = true;
		first = true;
		cur = 0;

		while (!READ_ONCE(fpc->capture_stop)) {
			if (keep) {
				ret = fpc1080_cmd_wait_irq(fpc,
							   FPC1080_SET_SMART_REF,
							   &status);
				if (ret)
					return ret;

				ret = fpc1080_read_nav_frame(fpc,
							     fpc->nav_frame[cur]);
				if (ret)
					return ret;

				if (!first)
					fpc1080_nav_swipe(fpc,
						fpc1080_nav_movement(
							fpc->nav_frame[!cur],
							fpc->nav_frame[cur]));
				first = false;
				cur = !cur;

				ret = fpc1080_wait_irq(fpc, &status);
			} else {
				ret = fpc1080_cmd_wait_irq(fpc,
							   FPC1080_CAPTURE_IMAGE,
							   &status);
			}
			if (ret)
				return ret;

			if (status & FPC1080_IRQ_FING_UP)
				break;

			ret = fpc1080_moved(fpc, 2);
			if (ret < 0)
				return ret;

			keep = ret;
		}
	}

	return -EINTR;
}

static void fpc1080_capture_work(struct work_struct *work)
{
	struct fpc1080 *fpc = container_of(work, struct fpc1080, capture_work);
	int ret;

	fpc1080_io_lock(fpc);
	if (fpc->nav) {
		ret = fpc1080_navigate(fpc);
		mutex_unlock(&fpc->io_lock);
		if (ret != -EINTR)
			dev_err(&fpc->spi->dev, "navigation failed: %d\n", ret);
		return;
	}

	ret = fpc1080_capture(fpc);
	mutex_unlock(&fpc->io_lock);
	if (ret && ret != -EINTR)
		dev_err(&fpc->spi->dev, "capture failed: %d\n", ret);
	else
		dev_dbg(&fpc->spi->dev, "%u frames, %u kept (%d)\n",
			fpc->frames_captured, fpc->frames_stored, ret);

	WRITE_ONCE(fpc->capture_done, true);
	wake_up_interruptible(&fpc->data_wait);
}

/* Called with the lock */
static void fpc1080_stop_capture(struct fpc1080 *fpc)
{
	WRITE_ONCE(fpc->capture_stop, true);
	wake_up(&fpc->irq_wait);
	cancel_work_sync(&fpc->capture_work);
	WRITE_ONCE(fpc->capture_stop, false);
	fpc->nav = false;
}

/* Called with the lock */
static int fpc1080_abort_capture(struct fpc1080 *fpc)
{
	int ret;

	fpc1080_stop_capture(fpc);

	mutex_lock(&fpc->read_lock);
	kfifo_reset(&fpc->frames);
	mutex_unlock(&fpc->read_lock);

	if (!fpc->present)
		return -ENODEV;

	ret = fpc1080_reset(fpc);
	if (ret != -EIO)
		return ret;

	/*
	 * Static from the finger can leave the sensor deaf to its reset
	 * pin; the vendor kernel then took its power away and gave it back.
	 */
	dev_warn(&fpc->spi->dev, "no answer to the reset, powering it again\n");
	fpc1080_power_off(fpc);
	usleep_range(1000, 2000);
	ret = fpc1080_power_on(fpc);
	if (ret)
		return ret;

	return fpc1080_reset(fpc);
}

/* Called with the lock */
static int fpc1080_start_capture(struct fpc1080 *fpc)
{
	int ret;

	ret = fpc1080_abort_capture(fpc);
	if (ret)
		return ret;

	fpc->frames_captured = 0;
	fpc->frames_stored = 0;
	WRITE_ONCE(fpc->capture_done, false);
	queue_work(system_long_wq, &fpc->capture_work);

	return 0;
}

/* Called with the lock */
static int fpc1080_start_navigation(struct fpc1080 *fpc)
{
	int ret;

	ret = fpc1080_abort_capture(fpc);
	if (ret)
		return ret;

	WRITE_ONCE(fpc->capture_done, true);
	fpc->nav = true;
	queue_work(system_long_wq, &fpc->capture_work);

	return 0;
}

/* Called with the lock */
static int fpc1080_sleep(struct fpc1080 *fpc)
{
	int ret;

	ret = fpc1080_abort_capture(fpc);
	if (ret)
		return ret;

	WRITE_ONCE(fpc->capture_done, true);

	return fpc1080_cmd(fpc, FPC1080_ACTIVATE_DEEP_SLEEP);
}

static int fpc1080_open(struct inode *inode, struct file *file)
{
	struct fpc1080 *fpc = container_of(file->private_data, struct fpc1080,
					   misc);
	int ret = 0;

	mutex_lock(&fpc->lock);
	if (fpc->removed)
		ret = -ENODEV;
	else if (!fpc->present)
		ret = fpc1080_power_on(fpc);
	mutex_unlock(&fpc->lock);

	file->private_data = fpc;

	return ret ? -ENODEV : stream_open(inode, file);
}

static int fpc1080_release(struct inode *inode, struct file *file)
{
	struct fpc1080 *fpc = file->private_data;

	mutex_lock(&fpc->lock);
	/* What user space leaves running when it is done is navigation */
	if (fpc->present && !fpc->nav) {
		if (fpc->nav_wanted)
			fpc1080_start_navigation(fpc);
		else
			fpc1080_sleep(fpc);
	}
	mutex_unlock(&fpc->lock);

	return 0;
}

static ssize_t fpc1080_read(struct file *file, char __user *buf, size_t count,
			    loff_t *ppos)
{
	struct fpc1080 *fpc = file->private_data;
	unsigned int copied;
	int ret;

	if (kfifo_is_empty(&fpc->frames) && !READ_ONCE(fpc->capture_done)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(fpc->data_wait,
					       !kfifo_is_empty(&fpc->frames) ||
					       READ_ONCE(fpc->capture_done));
		if (ret)
			return ret;
	}

	if (mutex_lock_interruptible(&fpc->read_lock))
		return -ERESTARTSYS;
	ret = kfifo_to_user(&fpc->frames, buf, count, &copied);
	mutex_unlock(&fpc->read_lock);

	return ret ? ret : copied;
}

static __poll_t fpc1080_poll(struct file *file, poll_table *wait)
{
	struct fpc1080 *fpc = file->private_data;

	poll_wait(file, &fpc->data_wait, wait);

	if (!kfifo_is_empty(&fpc->frames))
		return EPOLLIN | EPOLLRDNORM;

	if (READ_ONCE(fpc->capture_done))
		return EPOLLHUP;

	return 0;
}

static long fpc1080_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct fpc1080 *fpc = file->private_data;
	int ret;

	if (mutex_lock_interruptible(&fpc->lock))
		return -ERESTARTSYS;

	switch (cmd) {
	case FPC1080_IOCTL_START_CAPTURE:
		ret = fpc1080_start_capture(fpc);
		break;
	case FPC1080_IOCTL_ABORT_CAPTURE:
		ret = fpc1080_abort_capture(fpc);
		WRITE_ONCE(fpc->capture_done, true);
		wake_up_interruptible(&fpc->data_wait);
		break;
	case FPC1080_IOCTL_START_NAVI:
		/* Whatever the mode asked for, the swipe one is what there is */
		fpc->nav_wanted = true;
		ret = fpc1080_start_navigation(fpc);
		break;
	case FPC1080_IOCTL_STOP_NAVI:
		fpc->nav_wanted = false;
		ret = fpc1080_sleep(fpc);
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	mutex_unlock(&fpc->lock);

	return ret;
}

static const struct file_operations fpc1080_fops = {
	.owner = THIS_MODULE,
	.open = fpc1080_open,
	.release = fpc1080_release,
	.read = fpc1080_read,
	.poll = fpc1080_poll,
	.unlocked_ioctl = fpc1080_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void fpc1080_attach_work(struct work_struct *work)
{
	struct fpc1080 *fpc = container_of(to_delayed_work(work),
					   struct fpc1080, attach_work);
	struct device *dev = &fpc->spi->dev;
	char *envp[] = { NULL, NULL };
	bool attached = gpiod_get_value_cansleep(fpc->attach_gpio);

	mutex_lock(&fpc->lock);
	if (fpc->removed) {
		mutex_unlock(&fpc->lock);
		return;
	}

	if (!attached) {
		if (fpc->present) {
			dev_info(dev, "cover taken off\n");
			fpc1080_stop_capture(fpc);
			WRITE_ONCE(fpc->capture_done, true);
			wake_up_interruptible(&fpc->data_wait);
		}
		fpc1080_power_off(fpc);
		envp[0] = "FPC1080_STATE=UNUSABLE";
	} else if (fpc->present) {
		envp[0] = "FPC1080_STATE=USABLE";
	} else if (!fpc1080_power_on(fpc)) {
		if (fpc->nav_wanted)
			fpc1080_start_navigation(fpc);
		envp[0] = "FPC1080_STATE=USABLE";
	} else {
		dev_warn(dev, "cover on, but no sensor answers\n");
		envp[0] = "FPC1080_STATE=POORCONNECT";
	}
	mutex_unlock(&fpc->lock);

	kobject_uevent_env(&fpc->misc.this_device->kobj, KOBJ_CHANGE, envp);
}

static irqreturn_t fpc1080_attach_interrupt(int irq, void *data)
{
	struct fpc1080 *fpc = data;
	bool attached = gpiod_get_value_cansleep(fpc->attach_gpio);

	mod_delayed_work(system_long_wq, &fpc->attach_work,
			 attached ? FPC1080_ATTACH_SETTLE :
				    FPC1080_ATTACH_DEBOUNCE);

	return IRQ_HANDLED;
}

static ssize_t present_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->present);
}
static DEVICE_ATTR_RO(present);

static ssize_t attached_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	if (!fpc->attach_gpio)
		return sysfs_emit(buf, "1\n");

	return sysfs_emit(buf, "%d\n",
			  gpiod_get_value_cansleep(fpc->attach_gpio));
}
static DEVICE_ATTR_RO(attached);

static ssize_t frames_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u %u\n", fpc->frames_captured,
			  fpc->frames_stored);
}
static DEVICE_ATTR_RO(frames);

static struct attribute *fpc1080_attrs[] = {
	&dev_attr_present.attr,
	&dev_attr_attached.attr,
	&dev_attr_frames.attr,
	NULL
};
ATTRIBUTE_GROUPS(fpc1080);

static int fpc1080_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fpc1080 *fpc;
	u32 val;
	int ret;

	fpc = devm_kzalloc(dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;

	fpc->frame = devm_kmalloc(dev, FPC1080_FRAME_SIZE, GFP_KERNEL);
	if (!fpc->frame)
		return -ENOMEM;

	fpc->nav_frame[0] = devm_kmalloc(dev, FPC1080_FRAME_SIZE, GFP_KERNEL);
	fpc->nav_frame[1] = devm_kmalloc(dev, FPC1080_FRAME_SIZE, GFP_KERNEL);
	if (!fpc->nav_frame[0] || !fpc->nav_frame[1])
		return -ENOMEM;

	fpc->input = devm_input_allocate_device(dev);
	if (!fpc->input)
		return -ENOMEM;

	fpc->input->name = "fpc1080";
	fpc->input->id.bustype = BUS_SPI;
	input_set_capability(fpc->input, EV_KEY, KEY_UP);
	input_set_capability(fpc->input, EV_KEY, KEY_DOWN);

	fpc->spi = spi;
	spi_set_drvdata(spi, fpc);
	mutex_init(&fpc->lock);
	mutex_init(&fpc->read_lock);
	mutex_init(&fpc->io_lock);
	init_waitqueue_head(&fpc->irq_wait);
	init_waitqueue_head(&fpc->data_wait);
	INIT_WORK(&fpc->capture_work, fpc1080_capture_work);
	INIT_DELAYED_WORK(&fpc->attach_work, fpc1080_attach_work);
	fpc->capture_done = true;
	/* The vendor driver navigates as soon as the sensor is there */
	fpc->nav_wanted = true;

	/* What the sensor has after its reset is not what gives a picture */
	fpc->adc_gain = 16;
	fpc->adc_offset = 21;
	fpc->pxl_setup = 44;
	if (!device_property_read_u32(dev, "fpc,adc-gain", &val))
		fpc->adc_gain = val;
	if (!device_property_read_u32(dev, "fpc,adc-offset", &val))
		fpc->adc_offset = val;
	if (!device_property_read_u32(dev, "fpc,pixel-setup", &val))
		fpc->pxl_setup = val;

	fpc->power_gpio = devm_gpiod_get_optional(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(fpc->power_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->power_gpio),
				     "no power GPIO\n");

	fpc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->reset_gpio),
				     "no reset GPIO\n");

	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->irq_gpio),
				     "no interrupt GPIO\n");

	fpc->attach_gpio = devm_gpiod_get_optional(dev, "attach", GPIOD_IN);
	if (IS_ERR(fpc->attach_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->attach_gpio),
				     "no attach GPIO\n");

	ret = kfifo_alloc(&fpc->frames,
			  FPC1080_MAX_FRAMES * FPC1080_FRAME_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		goto err_fifo;

	fpc->irq = gpiod_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0) {
		ret = fpc->irq;
		goto err_fifo;
	}

	ret = devm_device_init_wakeup(dev);
	if (ret)
		goto err_fifo;

	ret = devm_request_irq(dev, fpc->irq, fpc1080_interrupt,
			       IRQF_TRIGGER_RISING, "fpc1080", fpc);
	if (ret)
		goto err_fifo;

	/*
	 * Look for the sensor whatever the cover says: it costs nothing and
	 * tells of a line that tells the wrong thing.
	 */
	mutex_lock(&fpc->lock);
	ret = fpc1080_power_on(fpc);
	mutex_unlock(&fpc->lock);
	if (ret) {
		if (!fpc->attach_gpio) {
			ret = dev_err_probe(dev, ret, "no sensor\n");
			goto err_fifo;
		}
		dev_info(dev, "no sensor (cover %s), waiting for the cover\n",
			 gpiod_get_value_cansleep(fpc->attach_gpio) ?
			 "on" : "off");
	}

	fpc->misc.minor = MISC_DYNAMIC_MINOR;
	fpc->misc.name = "fpc1080";
	fpc->misc.fops = &fpc1080_fops;
	fpc->misc.parent = dev;
	ret = input_register_device(fpc->input);
	if (ret)
		goto err_off;

	ret = misc_register(&fpc->misc);
	if (ret)
		goto err_off;

	if (fpc->present) {
		mutex_lock(&fpc->lock);
		fpc1080_start_navigation(fpc);
		mutex_unlock(&fpc->lock);
	}

	if (fpc->attach_gpio) {
		ret = devm_request_threaded_irq(dev,
						gpiod_to_irq(fpc->attach_gpio),
						NULL, fpc1080_attach_interrupt,
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"fpc1080-attach", fpc);
		if (ret)
			goto err_misc;
	}

	return 0;

err_misc:
	misc_deregister(&fpc->misc);
err_off:
	fpc1080_power_off(fpc);
err_fifo:
	kfifo_free(&fpc->frames);

	return ret;
}

static void fpc1080_remove(struct spi_device *spi)
{
	struct fpc1080 *fpc = spi_get_drvdata(spi);

	if (fpc->attach_gpio)
		disable_irq(gpiod_to_irq(fpc->attach_gpio));
	cancel_delayed_work_sync(&fpc->attach_work);

	mutex_lock(&fpc->lock);
	fpc->removed = true;
	fpc1080_stop_capture(fpc);
	WRITE_ONCE(fpc->capture_done, true);
	wake_up_interruptible(&fpc->data_wait);
	fpc1080_power_off(fpc);
	mutex_unlock(&fpc->lock);

	misc_deregister(&fpc->misc);
	kfifo_free(&fpc->frames);
}

static int fpc1080_suspend(struct device *dev)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	/* The work lets go of it whenever it waits for the sensor */
	mutex_lock(&fpc->io_lock);
	WRITE_ONCE(fpc->suspended, true);
	mutex_unlock(&fpc->io_lock);

	/* A swipe unlocks the phone, but the ones of navigation can wait */
	if (device_may_wakeup(dev) && fpc->present &&
	    !READ_ONCE(fpc->capture_done))
		fpc->irq_wake = !enable_irq_wake(fpc->irq);

	return 0;
}

static int fpc1080_resume(struct device *dev)
{
	struct fpc1080 *fpc = dev_get_drvdata(dev);

	if (fpc->irq_wake) {
		disable_irq_wake(fpc->irq);
		fpc->irq_wake = false;

		/* The line stays up until the work reads the reason */
		if (gpiod_get_value_cansleep(fpc->irq_gpio)) {
			pm_wakeup_event(dev, FPC1080_WAKE_MS);
			WRITE_ONCE(fpc->irq_seen, true);
		}
	}

	mutex_lock(&fpc->io_lock);
	WRITE_ONCE(fpc->suspended, false);
	mutex_unlock(&fpc->io_lock);
	wake_up(&fpc->irq_wait);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fpc1080_pm_ops, fpc1080_suspend,
				fpc1080_resume);

static const struct of_device_id fpc1080_of_match[] = {
	{ .compatible = "fpc,fpc1080" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1080_of_match);

static const struct spi_device_id fpc1080_id[] = {
	{ "fpc1080" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fpc1080_id);

static struct spi_driver fpc1080_driver = {
	.driver = {
		.name = "fpc1080",
		.of_match_table = fpc1080_of_match,
		.dev_groups = fpc1080_groups,
		.pm = pm_sleep_ptr(&fpc1080_pm_ops),
	},
	.probe = fpc1080_probe,
	.remove = fpc1080_remove,
	.id_table = fpc1080_id,
};
module_spi_driver(fpc1080_driver);

MODULE_DESCRIPTION("Fingerprint Cards FPC1080 swipe sensor");
MODULE_LICENSE("GPL");

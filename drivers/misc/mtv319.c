// SPDX-License-Identifier: GPL-2.0
/*
 * The T-DMB receiver RAONTECH MTV319 on SPI, as /dev/tdmb.
 *
 * It speaks the interface of the FCI FC8080 (uapi/linux/fc8080.h), so that
 * the same userspace drives both. The chip sequences are those of the
 * RAONTECH library in the Pantech downstream kernel (mtv319_tdmb.c,
 * mtv319_rf.c), for its one setup there: commands and stream on SPI, a
 * 19.2 MHz clock, the Korean band and one service at a time.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <uapi/linux/fc8080.h>

/* The register pages */
#define MTV319_HOST		0x0
#define MTV319_OFDM		0x8
#define MTV319_FEC		0x9
#define MTV319_SPI		0xe
#define MTV319_RF		0xf

/* The SPI commands: command and page, register, length */
#define MTV319_CMD_WRITE	0x80
#define MTV319_CMD_READ		0x90
#define MTV319_CMD_MEM		0xa0
#define MTV319_CMD_LEN		3

/* SPI 0x10, and masked by 0x24 */
#define MTV319_INT_OVERFLOW	BIT(1)
#define MTV319_INT_THRESHOLD	BIT(3)
#define MTV319_INT_UNDERFLOW	BIT(5)
#define MTV319_INT_BITS		(MTV319_INT_OVERFLOW | MTV319_INT_THRESHOLD | \
				 MTV319_INT_UNDERFLOW)

/* The stream comes by 16 packets, the FIC of a frame by 3, padded */
#define MTV319_PKT		188
#define MTV319_MSC_SIZE		(16 * MTV319_PKT)
#define MTV319_FIC_SIZE		(3 * MTV319_PKT)
#define MTV319_FIC_LEN		384

/* The header of the packets of a DAB service */
#define MTV319_HDR_LEN		4
#define MTV319_HDR_SYNC		0xe2
#define MTV319_HDR_PAYLOAD	(MTV319_PKT - MTV319_HDR_LEN)
#define MTV319_HDR_ID_DAB	0
#define MTV319_HDR_LAST		BIT(0)		/* 1 last, 3 alone */

#define MTV319_CLK_KHZ		19200
#define MTV319_CER_NONE		20000

#define MTV319_FIFO_SIZE	SZ_256K

struct mtv319_reg {
	u8 reg;
	u8 val;
};

static const struct mtv319_reg mtv319_host_init[] = {
	{ 0x05, 0x80 }, { 0x04, 0x40 }, { 0x08, 0x10 }, { 0x09, 0x00 },
	{ 0x10, 0xa0 }, { 0x13, 0x04 }, { 0x0b, 0xce }, { 0x0d, 0x17 },
	{ 0x19, 0x20 }, { 0x20, 0x19 }, { 0x05, 0xbf }, { 0x07, 0x41 },
	{ 0x07, 0x40 }, { 0x1d, 0xc4 },
};

static const struct mtv319_reg mtv319_ofdm_init[] = {
	{ 0x10, 0xcb }, { 0x1f, 0x08 }, { 0x31, 0xff }, { 0x32, 0xff },
	{ 0x38, 0xd6 }, { 0x39, 0x16 }, { 0x3a, 0xba }, { 0x3b, 0x40 },
	{ 0x3f, 0x00 }, { 0x6c, 0x0c }, { 0x6f, 0x40 }, { 0x86, 0x20 },
	{ 0x87, 0x3f }, { 0x40, 0x42 }, { 0x96, 0x02 },
};

static const struct mtv319_reg mtv319_fec_init[] = {
	{ 0x2d, 0x80 }, { 0x2e, 0x5f }, { 0x34, 0x00 }, { 0x37, 0x00 },
	{ 0xa8, 0x7f }, { 0xaa, 0x00 }, { 0xb0, 0x07 }, { 0xd5, 0x80 },
	{ 0xea, MTV319_HDR_SYNC }, { 0xf8, 0x04 }, { 0xfa, 0x07 },
	/* The outputs off: FIC, DAB, DMB, DAB+ */
	{ 0xb2, 0x80 }, { 0xb3, 0xf6 }, { 0xb4, 0x86 }, { 0xb5, 0xb6 },
	/* The stream to the SPI memory, without the packets in error */
	{ 0xa4, 0x81 }, { 0xa5, 0xc0 }, { 0xaf, 0x00 }, { 0xb0, 0x04 },
	{ 0xaa, 0x7f }, { 0xd3, 0x00 },
};

/* The interrupt active low, by itself on the threshold */
static const struct mtv319_reg mtv319_spi_init[] = {
	{ 0x21, 0x02 }, { 0x27, 0x00 }, { 0x2b, 0x63 }, { 0x2a, 0x01 },
	{ 0x2a, 0x00 },
};

static const struct mtv319_reg mtv319_rf_init[] = {
	{ 0x21, 0x08 }, { 0x22, 0x6c }, { 0x23, 0x54 }, { 0x25, 0x0f },
	{ 0x26, 0xe8 }, { 0x32, 0xff }, { 0x36, 0x88 }, { 0x38, 0x49 },
	{ 0x39, 0x31 }, { 0x3a, 0xd0 }, { 0x3b, 0x88 }, { 0x3e, 0x71 },
	{ 0x42, 0x06 }, { 0x43, 0x4f }, { 0x44, 0x60 }, { 0x45, 0x9a },
	{ 0x46, 0xd7 }, { 0x48, 0x65 }, { 0x49, 0x2c }, { 0x4a, 0x24 },
	{ 0x4e, 0x60 }, { 0x4f, 0x50 }, { 0x51, 0x06 }, { 0x52, 0x44 },
	{ 0x56, 0xd8 }, { 0x57, 0x86 }, { 0x58, 0x1a }, { 0x59, 0x20 },
	{ 0x63, 0x0c }, { 0x64, 0x0c }, { 0x65, 0x4c }, { 0x66, 0x0c },
	{ 0x67, 0x0c }, { 0x68, 0x4c }, { 0x69, 0x0c }, { 0x6a, 0x0c },
	{ 0x6b, 0x4c }, { 0x6d, 0x1e }, { 0x6e, 0x1e }, { 0x6f, 0x1e },
	{ 0x70, 0x1e }, { 0x71, 0x1e }, { 0x72, 0x1e }, { 0x73, 0x1f },
	{ 0x74, 0x1f }, { 0x78, 0x08 }, { 0x7a, 0x07 }, { 0x7b, 0x03 },
	{ 0x7d, 0x08 }, { 0x86, 0x84 }, { 0x87, 0x34 }, { 0x8e, 0xae },
	{ 0x8f, 0x94 }, { 0x93, 0x1b }, { 0x94, 0xc3 }, { 0x95, 0x70 },
	{ 0x97, 0x7f }, { 0x99, 0x5c }, { 0x9a, 0xbf }, { 0x9b, 0xc6 },
	{ 0x9d, 0x96 }, { 0x9f, 0xd7 }, { 0xa7, 0x11 },
};

/* A quick look for a signal, and back to the reception */
static const struct mtv319_reg mtv319_ofdm_scan[] = {
	{ 0x14, 0x26 }, { 0x19, 0x34 }, { 0x40, 0x40 }, { 0x4c, 0x40 },
	{ 0x50, 0x06 },
};

static const struct mtv319_reg mtv319_fec_scan[] = {
	{ 0x2d, 0x0c }, { 0x2e, 0x07 },
};

static const struct mtv319_reg mtv319_fec_play[] = {
	{ 0x2d, 0x80 }, { 0x2e, 0x5f },
};

static const struct mtv319_reg mtv319_ofdm_play[] = {
	{ 0x14, 0x46 }, { 0x50, 0x02 }, { 0x40, 0x42 }, { 0x4c, 0x42 },
};

/* The clock of the ADC, kept off the channel, and the offset it makes */
static const struct mtv319_channel {
	u32 freq_khz;
	u8 feedback;
	u32 tnco;
} mtv319_channels[] = {
	{ 175280, 0x51, 0x40ba16d6 },	/* 7A */
	{ 177008, 0x51, 0x40ba16d6 },	/* 7B */
	{ 178736, 0x52, 0x3ff003d4 },	/* 7C */
	{ 181280, 0x51, 0x40ba16d6 },	/* 8A */
	{ 183008, 0x52, 0x3ff003d4 },	/* 8B */
	{ 184736, 0x53, 0x3f2acf59 },	/* 8C */
	{ 187280, 0x52, 0x3ff003d4 },	/* 9A */
	{ 189008, 0x53, 0x3f2acf59 },	/* 9B */
	{ 190736, 0x54, 0x3e6a4ce1 },	/* 9C */
	{ 193280, 0x55, 0x3dae5200 },	/* 10A */
	{ 195008, 0x50, 0x41893720 },	/* 10B */
	{ 196736, 0x55, 0x3dae5200 },	/* 10C */
	{ 199280, 0x4f, 0x425d95cc },	/* 11A */
	{ 201008, 0x50, 0x41893720 },	/* 11B */
	{ 202736, 0x50, 0x41893720 },	/* 11C */
	{ 205280, 0x51, 0x40ba16d6 },	/* 12A */
	{ 207008, 0x52, 0x3ff003d4 },	/* 12B */
	{ 208736, 0x53, 0x3f2acf59 },	/* 12C */
	{ 211280, 0x54, 0x3e6a4ce1 },	/* 13A */
	{ 213008, 0x54, 0x3e6a4ce1 },	/* 13B */
	{ 214736, 0x53, 0x3f2acf59 },	/* 13C */
};

enum mtv319_mode {
	MTV319_IDLE,
	MTV319_FIC_MODE,	/* tuned: the FIC by interrupt */
	MTV319_MSC_MODE,	/* a service plays: the stream by interrupt */
};

struct mtv319 {
	struct device *dev;
	struct spi_device *spi;
	struct gpio_desc *enable_gpio;
	struct regulator *vdd;		/* NULL with an enable GPIO */
	struct gpio_desc *power_gpio;
	struct clk *xo;
	int irq;
	struct miscdevice misc;

	/* The chip: the ioctls and the interrupt thread */
	struct mutex lock;
	bool powered;
	enum mtv319_mode mode;
	u32 freq_khz;		/* tuned to, or 0 */
	u8 subch_id;
	bool dmb;

	/* The SPI buffers, DMA safe */
	u8 *cmd;
	u8 *buf;

	/* The records for read() */
	DECLARE_KFIFO_PTR(fifo, u8);
	struct mutex read_lock;
	wait_queue_head_t wait;
	u32 dropped;
	u8 *record;

	unsigned int users;
};

/* The registers of the tuner have bit 4 inverted on SPI */
static u8 mtv319_addr(u8 page, u8 reg)
{
	return page == MTV319_RF ? reg ^ 0x10 : reg;
}

static u8 mtv319_read(struct mtv319 *m, u8 page, u8 reg)
{
	u8 tx[MTV319_CMD_LEN] = { MTV319_CMD_READ | page, mtv319_addr(page, reg), 1 };
	u8 val = 0;

	spi_write_then_read(m->spi, tx, sizeof(tx), &val, 1);

	return val;
}

static void mtv319_write(struct mtv319 *m, u8 page, u8 reg, u8 val)
{
	u8 tx[MTV319_CMD_LEN + 1] = {
		MTV319_CMD_WRITE | page, mtv319_addr(page, reg), 1, val
	};

	spi_write_then_read(m->spi, tx, sizeof(tx), NULL, 0);
}

static void mtv319_write_table(struct mtv319 *m, u8 page,
			       const struct mtv319_reg *regs, unsigned int count)
{
	for (; count--; regs++)
		mtv319_write(m, page, regs->reg, regs->val);
}

#define mtv319_load(m, page, table) \
	mtv319_write_table(m, page, table, ARRAY_SIZE(table))

/* Raise and lower a bit: the chip latches its status registers on it */
static void mtv319_pulse(struct mtv319 *m, u8 page, u8 reg, u8 bit)
{
	u8 val = mtv319_read(m, page, reg);

	mtv319_write(m, page, reg, val | bit);
	mtv319_write(m, page, reg, val & ~bit);
}

/* Read len bytes of the stream memory into m->buf */
static int mtv319_read_mem(struct mtv319 *m, unsigned int len)
{
	struct spi_transfer xfers[2] = {
		{ .tx_buf = m->cmd, .len = MTV319_CMD_LEN },
		{ .rx_buf = m->buf, .len = len },
	};

	m->cmd[0] = MTV319_CMD_MEM;
	m->cmd[1] = 0;
	m->cmd[2] = MTV319_PKT;

	return spi_sync_transfer(m->spi, xfers, ARRAY_SIZE(xfers));
}

/* Empty the stream memory, and its interrupts with it */
static void mtv319_clear_mem(struct mtv319 *m)
{
	mtv319_write(m, MTV319_SPI, 0x2a, 1);
	mtv319_write(m, MTV319_SPI, 0x2a, 0);
}

/* Clock out a transfer the chip may still be in the middle of */
static void mtv319_recover(struct mtv319 *m)
{
	unsigned int len = MTV319_CMD_LEN + MTV319_MSC_SIZE;
	struct spi_transfer xfer = { .tx_buf = m->buf, .len = len };

	memset(m->buf, 0xff, len);
	spi_sync_transfer(m->spi, &xfer, 1);
	mtv319_clear_mem(m);
}

/* rtv_StopDemod */
static void mtv319_stop_demod(struct mtv319 *m)
{
	mtv319_write(m, MTV319_OFDM, 0x10, 0xca);
	mtv319_write(m, MTV319_FEC, 0xfb, mtv319_read(m, MTV319_FEC, 0xfb) | 0x01);
	mtv319_write(m, MTV319_FEC, 0xf8, mtv319_read(m, MTV319_FEC, 0xf8) | 0x80);
}

/* rtv_SoftReset */
static void mtv319_soft_reset(struct mtv319 *m)
{
	u8 val = mtv319_read(m, MTV319_OFDM, 0x10);

	mtv319_write(m, MTV319_OFDM, 0x10, val & ~0x01);
	mtv319_write(m, MTV319_OFDM, 0x10, val | 0x01);
	mtv319_pulse(m, MTV319_FEC, 0xfb, 0x01);
	mtv319_pulse(m, MTV319_FEC, 0xf8, 0x80);
}

/* Start the calibration of the VCO */
static void mtv319_vco_cal(struct mtv319 *m, u8 val)
{
	mtv319_write(m, MTV319_RF, 0x2a, val | 0x80);
	mtv319_write(m, MTV319_RF, 0x2a, val | 0xc0);
	mtv319_write(m, MTV319_RF, 0x2a, val | 0x80);
	mtv319_write(m, MTV319_RF, 0x2a, val);
}

/* rtvRF_SetFrequency: the clock of the ADC, then the PLL of the tuner */
static int mtv319_set_freq(struct mtv319 *m, u32 freq_khz)
{
	const struct mtv319_channel *ch = NULL;
	u32 pll = freq_khz * 4, nf;
	u8 val;
	int i;

	for (i = 0; i < ARRAY_SIZE(mtv319_channels); i++)
		if (mtv319_channels[i].freq_khz == freq_khz)
			ch = &mtv319_channels[i];
	if (!ch)
		return -EINVAL;

	mtv319_write(m, MTV319_RF, 0x25, 0x04);
	mtv319_write(m, MTV319_RF, 0x26, ch->feedback);
	for (i = 0; ; i++) {
		usleep_range(1000, 1500);
		if (mtv319_read(m, MTV319_RF, 0x02) & 0x80)
			break;
		if (i == 10) {
			dev_err(m->dev, "the clock of the ADC did not lock\n");
			return -EIO;
		}
	}
	for (i = 0; i < 4; i++)
		mtv319_write(m, MTV319_OFDM, 0x38 + i, ch->tnco >> (8 * i));

	/* The ratio to the clock, with 20 bits of fraction */
	nf = (pll / MTV319_CLK_KHZ) << 20;
	nf += ((pll % MTV319_CLK_KHZ) << 16) / (MTV319_CLK_KHZ >> 4);
	mtv319_write(m, MTV319_RF, 0x21, nf >> 22);
	mtv319_write(m, MTV319_RF, 0x22, nf >> 14);
	mtv319_write(m, MTV319_RF, 0x23, nf >> 6);

	val = mtv319_read(m, MTV319_RF, 0x32);
	mtv319_write(m, MTV319_RF, 0x32, val | 0x02);
	val = mtv319_read(m, MTV319_RF, 0x2a) & 0x3f;
	for (i = 0; i < 10; i++) {
		mtv319_vco_cal(m, val);
		usleep_range(1000, 1500);
		if (mtv319_read(m, MTV319_RF, 0x00) & 0x20)
			return 0;
	}

	dev_err(m->dev, "the PLL did not lock\n");
	return -EIO;
}

/* rtvTDMB_Initialize */
static int mtv319_init(struct mtv319 *m)
{
	u8 v27, v29;
	int i;

	for (i = 0; ; i++) {
		mtv319_write(m, MTV319_SPI, 0x29, 0x31);
		mtv319_write(m, MTV319_SPI, 0x27, 0x10);
		v27 = mtv319_read(m, MTV319_SPI, 0x27);
		v29 = mtv319_read(m, MTV319_SPI, 0x29);
		if (v27 == 0x10 && v29 == 0x31)
			break;
		if (i == 100) {
			dev_err(m->dev, "no MTV319: %#04x %#04x\n", v27, v29);
			return -ENODEV;
		}
		usleep_range(5000, 6000);
	}

	mtv319_load(m, MTV319_HOST, mtv319_host_init);
	mtv319_load(m, MTV319_OFDM, mtv319_ofdm_init);
	mtv319_load(m, MTV319_FEC, mtv319_fec_init);
	mtv319_load(m, MTV319_SPI, mtv319_spi_init);
	mtv319_load(m, MTV319_RF, mtv319_rf_init);
	mtv319_soft_reset(m);

	return 0;
}

static void mtv319_push(struct mtv319 *m, u8 type, u8 subch_id, const u8 *data,
		       unsigned int length)
{
	struct fc8080_record *rec = (struct fc8080_record *)m->record;
	unsigned int len = sizeof(*rec) + length;

	if (!length || len > FC8080_RECORD_MAX)
		return;

	if (kfifo_avail(&m->fifo) < len) {
		m->dropped++;
		return;
	}

	rec->type = type;
	rec->subch_id = subch_id;
	rec->length = length;
	memcpy(rec + 1, data, length);
	kfifo_in(&m->fifo, m->record, len);
	wake_up_interruptible(&m->wait);
}

/* Have the interrupt come at size bytes of the stream */
static void mtv319_irq_on(struct mtv319 *m, unsigned int size)
{
	mtv319_write(m, MTV319_SPI, 0x23, size / MTV319_PKT);
	mtv319_clear_mem(m);
	mtv319_write(m, MTV319_SPI, 0x24, (u8)~MTV319_INT_BITS);
	mtv319_write(m, MTV319_HOST, 0x1d, 0xc0);
}

/* All the outputs and the interrupt off */
static void mtv319_idle(struct mtv319 *m)
{
	if (m->mode == MTV319_FIC_MODE) {
		mtv319_write(m, MTV319_FEC, 0xb2, 0x80);
	} else if (m->mode == MTV319_MSC_MODE && m->dmb) {
		mtv319_write(m, MTV319_FEC, 0x81, 0x00);
		mtv319_write(m, MTV319_FEC, 0xb4, 0x80);
	} else if (m->mode == MTV319_MSC_MODE) {
		mtv319_write(m, MTV319_FEC, 0xb3, 0x86);
		mtv319_write(m, MTV319_FEC, 0xb8, 0x00);
	}

	mtv319_write(m, MTV319_SPI, 0x24, 0xff);
	mtv319_clear_mem(m);
	m->mode = MTV319_IDLE;
}

/*
 * The packets of a DMB service are its TS. Those of a DAB service have a
 * header, with the length of the sub-channel in a frame: join their data.
 */
static unsigned int mtv319_unpack(struct mtv319 *m)
{
	unsigned int in, out = 0;

	for (in = 0; in < MTV319_MSC_SIZE; in += MTV319_PKT) {
		const u8 *p = m->buf + in;
		unsigned int len;

		if (m->dmb) {
			if (p[0] != 0x47)
				continue;
			len = MTV319_PKT;
		} else {
			if (p[0] != MTV319_HDR_SYNC ||
			    p[1] != (MTV319_HDR_ID_DAB << 6 | m->subch_id))
				continue;
			len = get_unaligned_be16(p + 2) & 0x3fff;
			if (!len)
				continue;
			if ((p[2] >> 6) & MTV319_HDR_LAST)
				len = (len - 1) % MTV319_HDR_PAYLOAD + 1;
			else
				len = MTV319_HDR_PAYLOAD;
			p += MTV319_HDR_LEN;
		}
		memmove(m->buf + out, p, len);
		out += len;
	}

	return out;
}

static irqreturn_t mtv319_irq_thread(int irq, void *data)
{
	struct mtv319 *m = data;
	bool fic;
	u8 status;

	mutex_lock(&m->lock);
	if (!m->powered || m->mode == MTV319_IDLE)
		goto out;

	/* A register that always reads the same: is the chip in step? */
	status = mtv319_read(m, MTV319_SPI, 0x10);
	if (mtv319_read(m, MTV319_SPI, 0x55) != 0xaa ||
	    (status & ~MTV319_INT_BITS)) {
		dev_warn_ratelimited(m->dev, "lost the SPI, status %#04x\n", status);
		mtv319_recover(m);
		goto out;
	}

	if (status & MTV319_INT_UNDERFLOW) {
		mtv319_clear_mem(m);
		goto out;
	}
	if (!(status & MTV319_INT_THRESHOLD))
		goto out;

	fic = m->mode == MTV319_FIC_MODE;
	if (mtv319_read_mem(m, fic ? MTV319_FIC_SIZE : MTV319_MSC_SIZE))
		goto out;

	if (fic)
		mtv319_push(m, FC8080_RECORD_FIC, 0, m->buf, MTV319_FIC_LEN);
	else
		mtv319_push(m, FC8080_RECORD_MSC, m->subch_id, m->buf,
			    mtv319_unpack(m));
out:
	mutex_unlock(&m->lock);

	return IRQ_HANDLED;
}

static void mtv319_chip_off(struct mtv319 *m)
{
	if (m->vdd)
		regulator_disable(m->vdd);
	gpiod_set_value_cansleep(m->enable_gpio, 0);
	gpiod_set_value_cansleep(m->power_gpio, 0);
	usleep_range(1000, 1500);
	clk_disable_unprepare(m->xo);
}

static void mtv319_power_off(struct mtv319 *m)
{
	if (!m->powered)
		return;

	m->powered = false;
	mtv319_chip_off(m);
}

static int mtv319_power_on(struct mtv319 *m)
{
	int ret;

	if (m->powered)
		return 0;

	ret = clk_prepare_enable(m->xo);
	if (ret)
		return ret;

	usleep_range(1000, 1500);
	if (m->vdd) {
		ret = regulator_enable(m->vdd);
		if (ret) {
			clk_disable_unprepare(m->xo);
			return ret;
		}
	}
	gpiod_set_value_cansleep(m->enable_gpio, 1);
	gpiod_set_value_cansleep(m->power_gpio, 1);
	msleep(20);

	ret = mtv319_init(m);
	if (ret) {
		mtv319_chip_off(m);
		return ret;
	}

	m->powered = true;
	m->mode = MTV319_IDLE;
	m->freq_khz = 0;

	return 0;
}

static void mtv319_stop(struct mtv319 *m)
{
	mtv319_idle(m);
}

/* rtvTDMB_ScanFrequency: wait for a FIC that decodes, or give up early */
static bool mtv319_scan(struct mtv319 *m)
{
	unsigned long start = jiffies;

	for (;;) {
		unsigned int ms = jiffies_to_msecs(jiffies - start);
		u8 lock, scan, fic_err;
		u16 peak;

		mtv319_pulse(m, MTV319_OFDM, 0x82, 0x02);
		mtv319_pulse(m, MTV319_OFDM, 0x12, 0x80);
		lock = mtv319_read(m, MTV319_OFDM, 0xb8);
		scan = mtv319_read(m, MTV319_OFDM, 0xd4);
		peak = mtv319_read(m, MTV319_OFDM, 0xd6) << 8;
		peak |= mtv319_read(m, MTV319_OFDM, 0xd5);
		fic_err = mtv319_read(m, MTV319_FEC, 0x30);

		/* The gain settled, and the search over */
		if ((lock & 0x08) && ((scan & 0x02) || ms > 200)) {
			if (!(scan & 0x01) && peak <= 600)
				return false;
			/* Not the transmission mode I */
			if (mtv319_read(m, MTV319_OFDM, 0xba) & 0x30)
				return false;
			if (lock & 0x01) {
				if (fic_err < 100)
					return true;
				if (fic_err != 255)
					return false;
			} else if (ms > 500) {
				return false;
			}
		}

		if (ms >= 1000)
			return false;
		usleep_range(4000, 5000);
	}
}

static int mtv319_tune(struct mtv319 *m, struct fc8080_tune *tune)
{
	int ret;

	mtv319_idle(m);
	m->freq_khz = 0;

	mtv319_load(m, MTV319_OFDM, mtv319_ofdm_scan);
	mtv319_load(m, MTV319_FEC, mtv319_fec_scan);
	mtv319_stop_demod(m);

	m->mode = MTV319_FIC_MODE;
	mtv319_irq_on(m, MTV319_FIC_SIZE);
	mtv319_write(m, MTV319_FEC, 0xb2, 0x02);

	ret = mtv319_set_freq(m, tune->freq_khz);
	if (!ret) {
		msleep(50);
		mtv319_soft_reset(m);
		tune->locked = mtv319_scan(m);
	}

	mtv319_load(m, MTV319_FEC, mtv319_fec_play);
	mtv319_load(m, MTV319_OFDM, mtv319_ofdm_play);

	if (ret || !tune->locked)
		mtv319_idle(m);
	else
		m->freq_khz = tune->freq_khz;

	return ret;
}

/* rtvTDMB_OpenSubChannel */
static int mtv319_start(struct mtv319 *m, struct fc8080_service *svc)
{
	bool retune = m->freq_khz != svc->freq_khz;
	int ret;

	if (svc->subch_id > 63 ||
	    svc->type < FC8080_SERVICE_DAB || svc->type > FC8080_SERVICE_DATA)
		return -EINVAL;

	mtv319_idle(m);

	if (retune) {
		mtv319_stop_demod(m);
	} else {
		mtv319_write(m, MTV319_OFDM, 0x10, 0xca);
		mtv319_write(m, MTV319_OFDM, 0x10, 0xcb);
	}

	m->subch_id = svc->subch_id;
	m->dmb = svc->type == FC8080_SERVICE_DMB;
	m->mode = MTV319_MSC_MODE;
	mtv319_irq_on(m, MTV319_MSC_SIZE);
	if (m->dmb) {
		mtv319_write(m, MTV319_FEC, 0x81, 0xc0 | m->subch_id);
		mtv319_write(m, MTV319_FEC, 0xb4, 0x12);
	} else {
		mtv319_write(m, MTV319_FEC, 0xb3, 0x06);
		mtv319_write(m, MTV319_FEC, 0xb8, 0x80 | m->subch_id);
	}

	if (retune) {
		m->freq_khz = 0;
		ret = mtv319_set_freq(m, svc->freq_khz);
		mtv319_soft_reset(m);
		if (ret) {
			mtv319_idle(m);
			return ret;
		}
		m->freq_khz = svc->freq_khz;
	}

	return 0;
}

/* The levels of the vendor, by the BER before Viterbi, folded into 0 to 4 */
static u32 mtv319_ant_level(u32 pcber)
{
	if (pcber >= 980)
		return 0;
	if (pcber >= 600)
		return 1;
	if (pcber >= 400)
		return 2;
	if (pcber >= 250)
		return 3;
	return 4;
}

/* The input level from the gains of the tuner, as rtvTDMB_GetRSSI */
static s32 mtv319_rssi(struct mtv319 *m)
{
	/* In 1/1000 dB: a step of the RF gain, one of the baseband, the LNA */
	static const struct { s32 rf, bb, lna; } gain[] = {
		{ 2800, 440, -5000 }, { 3300, 300, 20000 },
		{ 3000, 300, 32000 }, { 3000, 400, 33000 },
	};
	u8 rf = mtv319_read(m, MTV319_RF, 0x00);
	u8 bb = mtv319_read(m, MTV319_RF, 0x01);
	unsigned int lna = (rf >> 3) & 0x3;

	return -((rf & 0x7) * gain[lna].rf + bb * gain[lna].bb +
		 gain[lna].lna) / 1000;
}

static u32 mtv319_read_be(struct mtv319 *m, u8 reg, unsigned int bytes)
{
	u32 val = 0;

	while (bytes--)
		val = val << 8 | mtv319_read(m, MTV319_FEC, reg++);

	return val;
}

static void mtv319_signal(struct mtv319 *m, struct fc8080_signal *sig)
{
	u32 count, period;
	bool fec;

	mtv319_pulse(m, MTV319_OFDM, 0x12, 0x80);
	mtv319_pulse(m, MTV319_FEC, 0x11, 0x04);
	fec = mtv319_read(m, MTV319_FEC, 0x10) & 0x01;
	sig->locked = fec && (mtv319_read(m, MTV319_OFDM, 0xb8) & 0x01);

	/* Before Viterbi, of the service or else of the FIC */
	sig->pcber = MTV319_CER_NONE;
	if (fec) {
		if (m->mode == MTV319_MSC_MODE) {
			period = mtv319_read_be(m, 0x3e, 4);
			count = mtv319_read_be(m, 0x42, 4);
		} else {
			period = mtv319_read_be(m, 0x3a, 2);
			count = mtv319_read_be(m, 0x3c, 2);
		}
		if (period)
			sig->pcber = min_t(u64, MTV319_CER_NONE,
					   div_u64((u64)count * 10000, period));
	}

	/* After it, with the RS of DMB only */
	if (m->mode == MTV319_MSC_MODE && m->dmb) {
		sig->rsber = 10000;
		period = mtv319_read_be(m, 0x34, 2);
		if ((mtv319_read(m, MTV319_FEC, 0xa2) & 0x08) && period) {
			count = mtv319_read_be(m, 0x56, 3) & 0x7fffff;
			sig->rsber = div_u64((u64)count * 10000, period * 8 * 204);
		}
	}

	sig->rssi = mtv319_rssi(m);
	sig->level = mtv319_ant_level(sig->pcber);
	sig->dropped = m->dropped;
}

static long mtv319_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mtv319 *m = container_of(file->private_data, struct mtv319, misc);
	void __user *uarg = (void __user *)arg;
	struct fc8080_service svc;
	struct fc8080_signal sig;
	struct fc8080_tune tune;
	u32 on;
	int ret;

	mutex_lock(&m->lock);

	if (cmd != FC8080_IOC_POWER && !m->powered) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FC8080_IOC_POWER:
		ret = get_user(on, (u32 __user *)uarg);
		if (ret)
			break;
		if (on) {
			ret = mtv319_power_on(m);
		} else {
			if (m->powered)
				mtv319_stop(m);
			mtv319_power_off(m);
		}
		break;
	case FC8080_IOC_TUNE:
		ret = -EFAULT;
		if (copy_from_user(&tune, uarg, sizeof(tune)))
			break;
		ret = mtv319_tune(m, &tune);
		if (!ret && copy_to_user(uarg, &tune, sizeof(tune)))
			ret = -EFAULT;
		break;
	case FC8080_IOC_START:
		ret = -EFAULT;
		if (copy_from_user(&svc, uarg, sizeof(svc)))
			break;
		ret = mtv319_start(m, &svc);
		break;
	case FC8080_IOC_STOP:
		mtv319_stop(m);
		ret = 0;
		break;
	case FC8080_IOC_SIGNAL:
		memset(&sig, 0, sizeof(sig));
		mtv319_signal(m, &sig);
		ret = copy_to_user(uarg, &sig, sizeof(sig)) ? -EFAULT : 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	/* Drop what was received for the previous channel or service */
	if (!ret && (cmd == FC8080_IOC_TUNE || cmd == FC8080_IOC_START ||
		     cmd == FC8080_IOC_STOP || cmd == FC8080_IOC_POWER)) {
		mutex_lock(&m->read_lock);
		kfifo_reset(&m->fifo);
		m->dropped = 0;
		mutex_unlock(&m->read_lock);
	}

out:
	mutex_unlock(&m->lock);
	return ret;
}

static ssize_t mtv319_fread(struct file *file, char __user *buf, size_t count,
			   loff_t *ppos)
{
	struct mtv319 *m = container_of(file->private_data, struct mtv319, misc);
	struct fc8080_record rec;
	unsigned int copied, total = 0;
	int ret;

	if (count < FC8080_RECORD_MAX)
		return -EINVAL;

	if (kfifo_is_empty(&m->fifo)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(m->wait, !kfifo_is_empty(&m->fifo));
		if (ret)
			return ret;
	}

	mutex_lock(&m->read_lock);
	/* Whole records only, as many as fit */
	while (kfifo_out_peek(&m->fifo, (u8 *)&rec, sizeof(rec)) == sizeof(rec)) {
		unsigned int len = sizeof(rec) + rec.length;

		if (total + len > count || kfifo_len(&m->fifo) < len)
			break;

		ret = kfifo_to_user(&m->fifo, buf + total, len, &copied);
		if (ret) {
			mutex_unlock(&m->read_lock);
			return ret;
		}
		total += copied;
	}
	mutex_unlock(&m->read_lock);

	return total;
}

static __poll_t mtv319_poll(struct file *file, poll_table *wait)
{
	struct mtv319 *m = container_of(file->private_data, struct mtv319, misc);

	poll_wait(file, &m->wait, wait);

	return kfifo_is_empty(&m->fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int mtv319_open(struct inode *inode, struct file *file)
{
	struct mtv319 *m = container_of(file->private_data, struct mtv319, misc);

	mutex_lock(&m->lock);
	m->users++;
	mutex_unlock(&m->lock);

	return 0;
}

static int mtv319_release(struct inode *inode, struct file *file)
{
	struct mtv319 *m = container_of(file->private_data, struct mtv319, misc);

	/* Do not leave the receiver on for nobody */
	mutex_lock(&m->lock);
	if (!--m->users && m->powered) {
		mtv319_stop(m);
		mtv319_power_off(m);
	}
	mutex_unlock(&m->lock);

	return 0;
}

static const struct file_operations mtv319_fops = {
	.owner = THIS_MODULE,
	.open = mtv319_open,
	.release = mtv319_release,
	.read = mtv319_fread,
	.poll = mtv319_poll,
	.unlocked_ioctl = mtv319_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static int mtv319_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mtv319 *m;
	int ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;

	m->dev = dev;
	m->spi = spi;
	mutex_init(&m->lock);
	mutex_init(&m->read_lock);
	init_waitqueue_head(&m->wait);

	m->cmd = devm_kmalloc(dev, MTV319_CMD_LEN, GFP_KERNEL);
	m->buf = devm_kmalloc(dev, MTV319_CMD_LEN + MTV319_MSC_SIZE, GFP_KERNEL);
	m->record = devm_kmalloc(dev, FC8080_RECORD_MAX, GFP_KERNEL);
	if (!m->cmd || !m->buf || !m->record)
		return -ENOMEM;

	/* The board switches the core supply by a GPIO or as a regulator */
	m->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(m->vdd)) {
		if (PTR_ERR(m->vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(m->vdd),
					     "failed to get the supply\n");
		m->vdd = NULL;
	}

	if (m->vdd)
		m->enable_gpio = devm_gpiod_get_optional(dev, "enable",
							 GPIOD_OUT_LOW);
	else
		m->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(m->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(m->enable_gpio),
				     "failed to get the enable GPIO\n");

	m->power_gpio = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(m->power_gpio))
		return dev_err_probe(dev, PTR_ERR(m->power_gpio),
				     "failed to get the power GPIO\n");

	m->xo = devm_clk_get_optional(dev, "xo");
	if (IS_ERR(m->xo))
		return dev_err_probe(dev, PTR_ERR(m->xo),
				     "failed to get the XO clock\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = kfifo_alloc(&m->fifo, MTV319_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	m->irq = spi->irq;
	ret = devm_request_threaded_irq(dev, m->irq, NULL, mtv319_irq_thread,
					IRQF_ONESHOT, "mtv319", m);
	if (ret) {
		dev_err(dev, "failed to request the IRQ: %d\n", ret);
		goto err_fifo;
	}

	m->misc.minor = MISC_DYNAMIC_MINOR;
	m->misc.name = "tdmb";
	m->misc.fops = &mtv319_fops;
	m->misc.parent = dev;
	ret = misc_register(&m->misc);
	if (ret)
		goto err_fifo;

	spi_set_drvdata(spi, m);

	return 0;

err_fifo:
	kfifo_free(&m->fifo);
	return ret;
}

static void mtv319_remove(struct spi_device *spi)
{
	struct mtv319 *m = spi_get_drvdata(spi);

	misc_deregister(&m->misc);
	devm_free_irq(m->dev, m->irq, m);

	mutex_lock(&m->lock);
	mtv319_power_off(m);
	mutex_unlock(&m->lock);

	kfifo_free(&m->fifo);
}

static const struct of_device_id mtv319_of_match[] = {
	{ .compatible = "raontech,mtv319" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtv319_of_match);

static const struct spi_device_id mtv319_spi_ids[] = {
	{ "mtv319" },
	{ }
};
MODULE_DEVICE_TABLE(spi, mtv319_spi_ids);

static struct spi_driver mtv319_driver = {
	.driver = {
		.name = "mtv319",
		.of_match_table = mtv319_of_match,
	},
	.id_table = mtv319_spi_ids,
	.probe = mtv319_probe,
	.remove = mtv319_remove,
};
module_spi_driver(mtv319_driver);

MODULE_DESCRIPTION("RAONTECH MTV319 T-DMB receiver");
MODULE_LICENSE("GPL");

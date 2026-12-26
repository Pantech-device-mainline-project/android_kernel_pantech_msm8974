// SPDX-License-Identifier: GPL-2.0
/*
 * The T-DMB receivers INC T3A00 and T3900 on SPI, as /dev/tdmb.
 *
 * It speaks the interface of the FCI FC8080 (uapi/linux/fc8080.h), so that
 * the same userspace drives both. The chip sequences are those of the INC
 * library in the Pantech downstream kernel (t3a00_process.c,
 * t3a00_rf_ctrl500.c and those of the T3900), for its one setup there:
 * commands and stream on SPI, a 19.2 MHz clock, transmission mode I, the
 * Korean band and one service at a time.
 *
 * The chip needs the organization of the sub-channel to play it, which the
 * FC8080 finds by itself: take it from the FIG 0/1 of the FIC, as it comes
 * in after a tune or else by polling the FIC when the service starts.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/crc-itu-t.h>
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
#include <linux/unaligned.h>
#include <uapi/linux/fc8080.h>

/* The register blocks */
#define T3A00_INT		0x0100
#define T3A00_GEN		0x0200
#define T3A00_PHY		0x0500
#define T3A00_DEINT		0x0600
#define T3A00_VTB		0x0700
#define T3A00_MPI		0x0a00
#define T3A00_RS		0x0b00
#define T3A00_RF		0x0e00
#define T3A00_FIC		0x1000
#define T3A00_STREAM		0x2000

/* The SPI commands, in the top nibble of the word after the address */
#define T3A00_CMD_REG_READ	0x0000
#define T3A00_CMD_REG_WRITE	0x1000
#define T3A00_CMD_MEM_READ	0x2000
#define T3A00_CMD_LEN		GENMASK(11, 0)

/* The interrupts */
#define T3A00_INT_MPI		BIT(0)		/* stream data ready */
#define T3A00_INT_FIC		BIT(9)		/* FIC received */
/* Pulses of 255 cycles, cleared by the chip */
#define T3A00_INT_CTRL		(0x2000 | 0x00ff)

/* The state of the demodulator, from PHY 0x10: 5 and up is in sync */
#define T3A00_OPER_STATE	GENMASK(14, 12)
#define T3A00_OPER_SYNC		5

/* The stream comes by 12 TS packets */
#define T3A00_MSC_CHUNK		(188 * 12)
#define T3A00_MSC_CHUNKS_MAX	3
#define T3A00_MPI_CS_SIZE	(188 * 8)

/* Mode I: 12 FIBs a frame of 96 ms */
#define T3A00_FIB_SIZE		32
#define T3A00_FIC_SIZE		(12 * T3A00_FIB_SIZE)
#define T3A00_FRAME_MS		96

#define T3A00_SYNC_TIMEOUT_MS	2500
#define T3A00_FIC_TIMEOUT_MS	2500

#define T3A00_FIFO_SIZE		SZ_256K

/* The PLL from 19.2 MHz, and the one for 196.736 MHz (10C) */
#define T3A00_PLL_DEFAULT	0x0380
#define T3A00_PLL_10C		0x0880
#define T3A00_FREQ_10C		196736

/* The RF500 tuner: up to 208 registers, of which 16 depend on the channel */
#define T3A00_RF_REGS_MAX	208
#define T3A00_RF_DIFFS_MAX	16

struct t3a00_channel {
	u32 freq_khz;
	u8 regs[T3A00_RF_DIFFS_MAX];
};

/* The tuner registers of 7A; the other channels change some of them */
static const u8 t3a00_rf_base[] = {
	0x14, 0x01, 0x6a, 0x00, 0xad, 0x05, 0x55, 0x03, 0xe8, 0x43, 0x66, 0x0c,
	0x21, 0x20, 0xd8, 0xb8, 0x3c, 0x7c, 0x48, 0x00, 0x00, 0x00, 0x01, 0x32,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x0a, 0x07, 0x60, 0x9a, 0x7b,
	0xf1, 0xf7, 0x00, 0x28, 0x05, 0xf5, 0xf0, 0xff, 0xfa, 0x92, 0xf1, 0x3f,
	0x00, 0x32, 0x28, 0x27, 0x00, 0x00, 0x00, 0x00, 0x3f, 0x16, 0x12, 0x38,
	0x38, 0x34, 0x34, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x00, 0x00, 0x71,
	0xd1, 0x4b, 0x4b, 0x48, 0x48, 0x48, 0x48, 0x48, 0x49, 0x40, 0x00, 0x08,
	0x88, 0x77, 0x00, 0x87, 0x00, 0x47, 0x00, 0x37, 0x00, 0x0f, 0x34, 0x00,
	0x0a, 0xe0, 0x01, 0x1e, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x71, 0x9e, 0x0f, 0x9a, 0x7d, 0x3b, 0x79, 0x64, 0x02, 0xe3, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xff, 0xe7, 0xff, 0x18, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x7f, 0xe6, 0x00, 0x20, 0x33,
	0x97, 0xe4, 0x94, 0x18, 0xee, 0x00, 0x00, 0x40, 0x00, 0x00, 0x11, 0x00,
	0x00, 0x9f, 0x38, 0xb5, 0x78, 0x80, 0x00, 0x66, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x30, 0x46, 0x46, 0x00, 0x46, 0x46, 0x46, 0xc4, 0x47,
	0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x81, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00,
	0x00, 0x70, 0x00, 0x00,
};

/* The registers that differ between the channels */
static const u8 t3a00_rf_diff_reg[] = {
	0, 1, 2, 4, 5, 6, 18, 34, 36, 43, 44, 56, 83, 84, 85, 163,
};

/* Their values for the 21 channels of the Korean band */
static const struct t3a00_channel t3a00_channels[] = {
	{ 175280, { 0x14, 0x01, 0x6a, 0xad, 0x05, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x08, 0x88, 0x77, 0x66 } },	/* 7A */
	{ 177008, { 0x00, 0x01, 0x72, 0xad, 0x18, 0x88, 0x48, 0x9a, 0xf1, 0xf5, 0xf0, 0x3f, 0x07, 0x77, 0x77, 0x66 } },	/* 7B */
	{ 178736, { 0x10, 0x01, 0x72, 0xad, 0x0b, 0xbb, 0x9a, 0x96, 0xf1, 0xff, 0xfa, 0x3f, 0x07, 0x77, 0x66, 0x66 } },	/* 7C */
	{ 181280, { 0x04, 0x01, 0x7a, 0xad, 0x15, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x07, 0x77, 0x66, 0x66 } },	/* 8A */
	{ 183008, { 0x14, 0x01, 0x7a, 0xad, 0x08, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x07, 0x77, 0x66, 0x66 } },	/* 8B */
	{ 184736, { 0x00, 0x01, 0x82, 0xad, 0x1b, 0xbb, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x06, 0x66, 0x66, 0x66 } },	/* 8C */
	{ 187280, { 0x18, 0x01, 0x82, 0xad, 0x05, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x06, 0x66, 0x55, 0x66 } },	/* 9A */
	{ 189008, { 0x04, 0x01, 0x8a, 0xad, 0x18, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x06, 0x66, 0x55, 0x66 } },	/* 9B */
	{ 190736, { 0x14, 0x01, 0x8a, 0xad, 0x0b, 0xbb, 0x48, 0x9a, 0xe3, 0xff, 0xfa, 0x3f, 0x06, 0x66, 0x55, 0x66 } },	/* 9C */
	{ 193280, { 0x08, 0x01, 0x92, 0xad, 0x15, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x06, 0x66, 0x44, 0x66 } },	/* 10A */
	{ 195008, { 0x18, 0x01, 0x92, 0xad, 0x08, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x03, 0x06, 0x66, 0x44, 0x06 } },	/* 10B */
	{ 196736, { 0x04, 0x01, 0x9a, 0xad, 0x1b, 0xbb, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x03, 0x05, 0x55, 0x44, 0x06 } },	/* 10C */
	{ 199280, { 0x1c, 0x01, 0x9a, 0xad, 0x05, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x28, 0x05, 0x55, 0x44, 0x66 } },	/* 11A */
	{ 201008, { 0x08, 0x01, 0xa2, 0xad, 0x18, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x28, 0x05, 0x55, 0x44, 0x66 } },	/* 11B */
	{ 202736, { 0x18, 0x01, 0xa2, 0xad, 0x0b, 0xbb, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x05, 0x55, 0x33, 0x66 } },	/* 11C */
	{ 205280, { 0x0c, 0x01, 0xaa, 0xad, 0x15, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x03, 0x05, 0x55, 0x33, 0x06 } },	/* 12A */
	{ 207008, { 0x1c, 0x01, 0xaa, 0xad, 0x08, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x03, 0x04, 0x44, 0x33, 0x06 } },	/* 12B */
	{ 208736, { 0x00, 0x02, 0x62, 0xed, 0x1a, 0x06, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x03, 0x04, 0x44, 0x33, 0x06 } },	/* 12C */
	{ 211280, { 0x00, 0x01, 0xba, 0xad, 0x05, 0x55, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x3f, 0x04, 0x44, 0x33, 0x66 } },	/* 13A */
	{ 213008, { 0x0c, 0x01, 0xba, 0xad, 0x18, 0x88, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x28, 0x04, 0x44, 0x22, 0x66 } },	/* 13B */
	{ 214736, { 0x1c, 0x01, 0xba, 0xad, 0x0b, 0xbb, 0x48, 0x9a, 0xf1, 0xff, 0xfa, 0x28, 0x04, 0x44, 0x22, 0x66 } },	/* 13C */
};

/* The same for the tuner of the T3900 */
static const u8 t3900_rf_base[] = {
	0x55, 0x9f, 0xf1, 0xf8, 0x02, 0x41, 0xfc, 0x00, 0x00, 0xc0, 0x00, 0x0c,
	0xc3, 0x00, 0xc0, 0x40, 0x5a, 0x80, 0x03, 0xe8, 0x0c, 0xc0, 0x88, 0x33,
	0x08, 0xf0, 0xf0, 0xd0, 0x02, 0x00, 0x12, 0x41, 0x4d, 0x0c, 0xe8, 0x03,
	0xe8, 0xc1, 0x88, 0x08, 0xe0, 0x10, 0x40, 0xfc, 0x00, 0x00, 0x00, 0x00,
	0x0f, 0x01, 0x00, 0x70, 0x4c, 0xf0, 0x8c, 0xf0, 0x80, 0xc0, 0xc0, 0x70,
	0x70, 0x80, 0x10, 0x00, 0xee, 0xe0, 0x33, 0x44, 0x48, 0x33, 0x6e, 0x68,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x0b, 0x2b, 0x00, 0x80, 0x60, 0x00,
	0x00, 0x00, 0x94, 0x44, 0x00, 0x15, 0x0f, 0x18, 0x18, 0x0e, 0x04, 0x00,
	0x00, 0x00, 0xfb, 0xb0, 0x68, 0x20, 0x00, 0x08, 0x60, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xff, 0xff, 0x00, 0x00, 0xe0, 0x00, 0x10, 0x00, 0x0f, 0x0c, 0x00, 0xf3,
	0x00, 0x00, 0x80, 0x00, 0x78, 0x00, 0x07, 0x80, 0x00, 0x60, 0x00, 0x00,
	0xf8, 0x00, 0x04, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0xf0, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x80, 0x10, 0xc0, 0x10, 0x00, 0x08, 0x1c, 0xc0,
	0x22, 0x96, 0xa5, 0xe0, 0xf0, 0xbf, 0xc0, 0x80, 0x03, 0x00, 0x05, 0xdc,
	0x00, 0x05, 0xdc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x01, 0x00, 0xe0, 0x00, 0x00, 0x00, 0x00,
};

static const u8 t3900_rf_diff_reg[] = {
	20, 28, 30, 31, 33, 34, 59, 60, 64, 65, 173, 175,
};

static const struct t3a00_channel t3900_channels[] = {
	{ 175280, { 0x0c, 0x02, 0x12, 0x41, 0x0c, 0xe8, 0x70, 0x70, 0xee, 0xe0, 0xbf, 0x80 } },	/* 7A */
	{ 177008, { 0x0c, 0x02, 0x12, 0x44, 0x09, 0x11, 0x70, 0x70, 0xee, 0xe0, 0xff, 0x80 } },	/* 7B */
	{ 178736, { 0x0c, 0x02, 0x12, 0x47, 0x05, 0x3a, 0x80, 0x60, 0xcc, 0xc0, 0xbf, 0x80 } },	/* 7C */
	{ 181280, { 0x0c, 0x02, 0x12, 0x4b, 0x0c, 0xe8, 0x60, 0x60, 0xcc, 0xc0, 0xbf, 0x80 } },	/* 8A */
	{ 183008, { 0x0c, 0x03, 0x1c, 0x45, 0x0d, 0x9a, 0x60, 0x60, 0xbb, 0xb0, 0xbf, 0x80 } },	/* 8B */
	{ 184736, { 0x0c, 0x02, 0x13, 0x41, 0x05, 0x3a, 0x60, 0x60, 0xaa, 0xa0, 0xbf, 0x80 } },	/* 8C */
	{ 187280, { 0x0c, 0x02, 0x13, 0x45, 0x0c, 0xe8, 0x60, 0x60, 0xaa, 0xa0, 0xbf, 0x80 } },	/* 9A */
	{ 189008, { 0x0c, 0x02, 0x13, 0x48, 0x09, 0x11, 0x50, 0x50, 0x99, 0x90, 0xbf, 0x80 } },	/* 9B */
	{ 190736, { 0x0c, 0x02, 0x13, 0x4b, 0x05, 0x3a, 0x50, 0x50, 0x99, 0x90, 0xbf, 0x80 } },	/* 9C */
	{ 193280, { 0x0c, 0x02, 0x13, 0x4f, 0x0c, 0xe8, 0x50, 0x50, 0x99, 0x90, 0xbf, 0x80 } },	/* 10A */
	{ 195008, { 0x0c, 0x02, 0x14, 0x42, 0x09, 0x12, 0x40, 0x40, 0x88, 0x80, 0xff, 0x50 } },	/* 10B */
	{ 196736, { 0x0c, 0x02, 0x14, 0x45, 0x05, 0x3a, 0x40, 0x40, 0x88, 0x80, 0xff, 0x50 } },	/* 10C */
	{ 199280, { 0x0c, 0x02, 0x14, 0x49, 0x0c, 0xe8, 0x40, 0x40, 0x88, 0x80, 0xbf, 0x80 } },	/* 11A */
	{ 201008, { 0x0c, 0x03, 0x1f, 0x42, 0x0d, 0x9a, 0x40, 0x40, 0x77, 0x70, 0xbf, 0x80 } },	/* 11B */
	{ 202736, { 0x0c, 0x02, 0x14, 0x4f, 0x05, 0x3a, 0x40, 0x40, 0x66, 0x60, 0xbf, 0x80 } },	/* 11C */
	{ 205280, { 0x0c, 0x02, 0x15, 0x43, 0x0c, 0xe8, 0x40, 0x40, 0x66, 0x60, 0xbf, 0x80 } },	/* 12A */
	{ 207008, { 0x0c, 0x02, 0x15, 0x46, 0x09, 0x11, 0x20, 0x20, 0x66, 0x60, 0xbf, 0x80 } },	/* 12B */
	{ 208736, { 0x0c, 0x02, 0x15, 0x49, 0x05, 0x3a, 0x20, 0x20, 0x66, 0x60, 0xbf, 0x80 } },	/* 12C */
	{ 211280, { 0x4c, 0x02, 0x15, 0x4d, 0x0c, 0xe8, 0x20, 0x20, 0x66, 0x60, 0xbf, 0x80 } },	/* 13A */
	{ 213008, { 0x0c, 0x02, 0x16, 0x40, 0x09, 0x11, 0x20, 0x20, 0x66, 0x60, 0xbf, 0x80 } },	/* 13B */
	{ 214736, { 0x0c, 0x02, 0x16, 0x43, 0x05, 0x3a, 0x20, 0x20, 0x66, 0x60, 0xbf, 0x80 } },	/* 13C */
};

/* The size in CU of a sub-channel of the short form, by its table index */
static const u16 t3a00_uep_size[64] = {
	16, 21, 24, 29, 35, 24, 29, 35, 42, 52, 29, 35, 42, 52, 32, 42,
	48, 58, 70, 40, 52, 58, 70, 84, 48, 58, 70, 84, 104, 58, 70, 84,
	104, 64, 84, 96, 116, 140, 80, 104, 116, 140, 168, 96, 116, 140, 168, 208,
	116, 140, 168, 208, 232, 128, 168, 192, 232, 280, 160, 208, 280, 192, 280, 416,
};

/* The organization of a sub-channel, from FIG 0/1 */
struct t3a00_subch {
	bool valid;
	bool long_form;
	u16 start;		/* CU */
	u16 size;		/* CU */
	u8 table_index;		/* short form */
	u8 option;		/* long form */
	u8 level;		/* long form */
};

enum t3a00_mode {
	T3A00_IDLE,
	T3A00_FIC_MODE,		/* tuned: the FIC by interrupt */
	T3A00_MSC_MODE,		/* a service plays: the stream by interrupt */
};

struct t3a00;

struct t3a00_reg {
	u16 reg;
	u16 val;
};

/* What differs between the chips */
struct t3a00_chip {
	const u8 *rf_base;
	unsigned int rf_regs;
	const u8 *rf_diff_reg;
	unsigned int rf_diffs;
	const struct t3a00_channel *channels;	/* 21 of them */

	const struct t3a00_reg *init;
	unsigned int num_init;
	u16 gen10;			/* for the 19.2 MHz clock, on the T3A00 */
	unsigned int reset_ms;		/* from the reset to the first access */

	u16 fic_reg;			/* where a new FIC shows, and its bit */
	u16 fic_ready;
	bool deint_burst;		/* the deinterleaver of the T3900 */

	const u16 (*rssi)[2];		/* -dBm by the gain of the tuner */
	unsigned int num_rssi;
	unsigned int good_pcber;	/* below it the signal is at its best */

	int (*setup)(struct t3a00 *t);
	int (*set_channel)(struct t3a00 *t, u32 freq_khz);
	void (*rf_settings)(struct t3a00 *t, bool play);
	bool (*sync)(struct t3a00 *t);
	void (*halt)(struct t3a00 *t);
	unsigned int (*gain)(struct t3a00 *t);
};

struct t3a00 {
	const struct t3a00_chip *chip;
	struct device *dev;
	struct spi_device *spi;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct clk *xo;
	int irq;
	struct miscdevice misc;

	/* The chip: the ioctls and the interrupt thread */
	struct mutex lock;
	bool powered;
	bool tuned_once;
	enum t3a00_mode mode;
	u32 freq_khz;		/* in sync on it, or 0 */
	u8 subch_id;
	struct t3a00_subch subch[64];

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

/* The SPI access: the address, the command, then the data, 16 bits big endian */

static u16 t3a00_read(struct t3a00 *t, u16 reg)
{
	u8 tx[4] = { reg >> 8, reg, T3A00_CMD_REG_READ >> 8, 1 };
	u8 rx[2] = { };

	spi_write_then_read(t->spi, tx, sizeof(tx), rx, sizeof(rx));

	return rx[0] << 8 | rx[1];
}

static void t3a00_write(struct t3a00 *t, u16 reg, u16 val)
{
	u8 tx[6] = { reg >> 8, reg, T3A00_CMD_REG_WRITE >> 8, 1, val >> 8, val };

	spi_write_then_read(t->spi, tx, sizeof(tx), NULL, 0);
}

static void t3a00_set_bits(struct t3a00 *t, u16 reg, u16 bits)
{
	t3a00_write(t, reg, t3a00_read(t, reg) | bits);
}

/* Read len bytes of a memory into t->buf, by pieces of at most 4095 */
static int t3a00_read_mem(struct t3a00 *t, u16 addr, unsigned int len)
{
	unsigned int done = 0;
	int ret = 0;

	while (done < len) {
		unsigned int n = min_t(unsigned int, len - done, T3A00_CMD_LEN);
		u16 cmd = T3A00_CMD_MEM_READ | n;
		struct spi_transfer xfers[2] = {
			{ .tx_buf = t->cmd, .len = 4 },
			{ .rx_buf = t->buf + done, .len = n },
		};

		t->cmd[0] = addr >> 8;
		t->cmd[1] = addr;
		t->cmd[2] = cmd >> 8;
		t->cmd[3] = cmd;
		ret = spi_sync_transfer(t->spi, xfers, ARRAY_SIZE(xfers));
		if (ret)
			break;
		done += n;
	}

	return ret;
}

static void t3a00_set_irqs(struct t3a00 *t, u16 enable)
{
	t3a00_write(t, T3A00_INT + 0x00, T3A00_INT_CTRL);
	t3a00_write(t, T3A00_INT + 0x02, ~enable);
}

static void t3a00_clear_irqs(struct t3a00 *t, u16 irqs)
{
	t3a00_write(t, T3A00_INT + 0x03, irqs);
}

static unsigned int t3a00_oper_state(struct t3a00 *t)
{
	return FIELD_GET(T3A00_OPER_STATE, t3a00_read(t, T3A00_PHY + 0x10));
}

/* Program the PLL, and wait for it to lock */
static int t3a00_set_pll(struct t3a00 *t, u16 r1, u16 r2, u16 r3, u16 r4)
{
	t3a00_write(t, T3A00_GEN + 0x00, 0x0000);
	t3a00_write(t, T3A00_GEN + 0x01, r1);
	t3a00_write(t, T3A00_GEN + 0x02, r2);
	t3a00_write(t, T3A00_GEN + 0x03, r3);
	t3a00_write(t, T3A00_GEN + 0x04, r4);
	t3a00_write(t, T3A00_GEN + 0x00, 0x0001);
	msleep(10);

	return t3a00_read(t, T3A00_GEN + 0x05) & BIT(0) ? 0 : -EIO;
}

/* 10C has a PLL of its own, against a spur */
static int t3a00_set_channel(struct t3a00 *t, u32 freq_khz)
{
	u16 pll = t3a00_read(t, T3A00_GEN + 0x01);
	int ret;

	if (freq_khz == T3A00_FREQ_10C) {
		if (pll != T3A00_PLL_10C) {
			ret = t3a00_set_pll(t, T3A00_PLL_10C, 0x0d03, 0x5556, 0x3850);
			if (ret)
				return ret;
			t3a00_write(t, T3A00_PHY + 0xf9, 0x046a);
		}
	} else {
		if (pll != T3A00_PLL_DEFAULT) {
			ret = t3a00_set_pll(t, T3A00_PLL_DEFAULT, 0x03d3, 0x70a3, 0xd740);
			if (ret)
				return ret;
		}
		t3a00_write(t, T3A00_PHY + 0xf9, 0x0000);
	}

	return 0;
}

/* The channels with a spur of the clock get the other filter */
static int t3900_set_channel(struct t3a00 *t, u32 freq_khz)
{
	bool spur = freq_khz == 189008 || freq_khz == 196736 ||
		    freq_khz == 205280 || freq_khz == 213008;
	u16 v;

	v = t3a00_read(t, T3A00_PHY + 0xc6) & ~BIT(3);
	t3a00_write(t, T3A00_PHY + 0xc6, spur ? v | BIT(3) : v);
	v = t3a00_read(t, T3A00_PHY + 0x41) & 0xfc00;
	t3a00_write(t, T3A00_PHY + 0x41, v | (spur ? 0x0111 : 0x00cc));

	return 0;
}

/* INC_READY: the clocks for the channel, then the tuner */
static int t3a00_ready(struct t3a00 *t, u32 freq_khz)
{
	const struct t3a00_chip *chip = t->chip;
	const struct t3a00_channel *ch = NULL;
	u8 regs[T3A00_RF_REGS_MAX];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(t3a00_channels); i++)
		if (chip->channels[i].freq_khz == freq_khz)
			ch = &chip->channels[i];
	if (!ch)
		return -EINVAL;

	ret = chip->set_channel(t, freq_khz);
	if (ret)
		return ret;

	memcpy(regs, chip->rf_base, chip->rf_regs);
	for (i = 0; i < chip->rf_diffs; i++)
		regs[chip->rf_diff_reg[i]] = ch->regs[i];
	for (i = 0; i < chip->rf_regs; i++)
		t3a00_write(t, T3A00_RF + i, regs[i]);

	return 0;
}

/* The gains of the tuner while it looks for the signal, and while it plays */
static void t3a00_rf_settings(struct t3a00 *t, bool play)
{
	if (play) {
		t3a00_write(t, T3A00_RF + 0x22, 154);
		t3a00_write(t, T3A00_RF + 0x23, 154 - 31);
		t3a00_write(t, T3A00_PHY + 0x90, 0x0430);
	} else {
		t3a00_write(t, T3A00_RF + 0x22, 150);
		t3a00_write(t, T3A00_RF + 0x23, 150 - 31);
		t3a00_write(t, T3A00_RF + 0x1f,
			    (t3a00_read(t, T3A00_RF + 0x1f) & 0xf0) | 11);
		t3a00_write(t, T3A00_PHY + 0x90, 0x0640);
	}

	t3a00_write(t, T3A00_RF + 0xad, 0x47);
	t3a00_write(t, T3A00_RF + 0xad, 0x46);
	t3a00_write(t, T3A00_RF + 0xac, 0x47);
	t3a00_write(t, T3A00_RF + 0xac, 0x46);
	t3a00_write(t, T3A00_RF + 0xca, 0x00);
	t3a00_write(t, T3A00_RF + 0xca, 0x01);

	if (play) {
		t3a00_write(t, T3A00_RF + 0x1f, 0x0d);
		t3a00_write(t, T3A00_RF + 0x22, 0x8c);
		t3a00_write(t, T3A00_RF + 0x23, 0x82);
		t3a00_write(t, T3A00_RF + 0x31, 0x28);
		t3a00_write(t, T3A00_RF + 0x32, 0x1e);
	}
}

/* On the T3900 it is the delays of the gain control, in IF and in RF */
static void t3900_rf_settings(struct t3a00 *t, bool play)
{
	unsigned int if_delay = play ? 1000 : 1500, rf_delay = play ? 1100 : 1500;
	u16 v = t3a00_read(t, T3A00_PHY + 0x41) & 0x0fff;

	t3a00_write(t, T3A00_PHY + 0x41, v | (play ? 0x4000 : 0xc000));
	t3a00_write(t, T3A00_RF + 0xb6, if_delay & 0xff);
	t3a00_write(t, T3A00_RF + 0xb5, if_delay >> 8);
	t3a00_write(t, T3A00_RF + 0xb4, 0);
	t3a00_write(t, T3A00_RF + 0xb3, rf_delay & 0xff);
	t3a00_write(t, T3A00_RF + 0xb2, rf_delay >> 8);
	t3a00_write(t, T3A00_RF + 0xb1, 0);
}

static void t3a00_start_sync(struct t3a00 *t)
{
	t->chip->rf_settings(t, false);

	/* Power down outside the sub-channel: off until the service starts */
	t3a00_write(t, T3A00_PHY + 0xa8, 0x3000);
	t3a00_write(t, T3A00_PHY + 0xaa, 0x0000);

	t3a00_write(t, T3A00_PHY + 0xbc, 0x4088);
	t3a00_write(t, T3A00_PHY + 0x3a, 0x0001);
}

/* INC_SYNCDETECTOR: wait for the sync, or give up early on no signal */
static bool t3a00_sync(struct t3a00 *t)
{
	unsigned int state, seen = 0, ticks = 0, off_ref = 0;

	t3a00_start_sync(t);
	msleep(180);

	for (;;) {
		u8 rf_level = t3a00_read(t, T3A00_RF + 0xd1) & 0x3f;
		u8 if_level = t3a00_read(t, T3A00_RF + 0xd2) & 0x3f;
		u16 d0 = t3a00_read(t, T3A00_PHY + 0x28);
		u16 d1 = t3a00_read(t, T3A00_PHY + 0x8a);
		bool off0 = d0 && abs(d0 - 0x100) >= 4;
		bool off1 = d1 && abs(d1 - 0x100) >= 4;

		state = t3a00_oper_state(t);
		if (state >= 3)
			seen = state;

		if (state >= T3A00_OPER_SYNC) {
			t3a00_write(t, T3A00_PHY + 0xbc, 0x4008);
			return true;
		}

		/* No signal: nothing at all, or the gains at their top */
		if (!seen && !d0 && !d1)
			return false;
		if (rf_level >= 0x3f && if_level >= 0x37)
			return false;

		msleep(20);
		if (++ticks >= T3A00_SYNC_TIMEOUT_MS / 20)
			return false;

		if (rf_level > 0x20) {
			/* A strong signal that keeps off the reference */
			off_ref += off0 + off1;
			if (off_ref >= 30)
				return false;
		} else if (state == 4 && rf_level > 0x10 && !(d1 && !off1) &&
			   !(d0 && !off0) && if_level) {
			return false;
		}
	}
}

static bool t3900_sync(struct t3a00 *t)
{
	unsigned int ticks, quiet = 0;
	bool null_seen = false;

	t3a00_start_sync(t);
	msleep(200);

	for (ticks = 1; ticks < T3A00_SYNC_TIMEOUT_MS / 20; ticks++) {
		unsigned int state, level, power, corr, coarse;

		msleep(20);

		state = t3a00_oper_state(t);
		level = t3a00_read(t, T3A00_PHY + 0x14) & 0x0f00;
		power = t3a00_read(t, T3A00_PHY + 0x16);
		corr = t3a00_read(t, T3A00_PHY + 0x2c) >> 10;
		coarse = t3a00_read(t, T3A00_PHY + 0x1c) & 0x0fff;

		if (state >= T3A00_OPER_SYNC) {
			t3a00_write(t, T3A00_PHY + 0xbc, 0x4008);
			return true;
		}

		if (state >= 2)
			null_seen = true;

		if (!null_seen) {
			/* No null symbol: no signal, at once or in 800 ms */
			if (corr < 1 || corr > 6)
				return false;
			if (power <= 0x2000 && coarse == 0xf && ++quiet > 2)
				return false;
			if (ticks >= 800 / 20)
				return false;
			continue;
		}

		/* Too strong, or too weak, to ever get in sync */
		if (ticks >= 300 / 20 && !level)
			return false;
		if (ticks < 1500 / 20 && power && power <= 0x5000)
			return false;
	}

	return false;
}

/* Stop the demodulator, and wait for it */
static void t3a00_stop_phy(struct t3a00 *t)
{
	int i;

	t3a00_write(t, T3A00_PHY + 0x3b, 0x4000);
	msleep(25);

	for (i = 0; i < 10; i++) {
		msleep(2);
		if (t3a00_read(t, T3A00_PHY + 0x3b) == 0x8000)
			return;
	}
	dev_dbg(t->dev, "the demodulator did not stop\n");
}

/* INC_STOP */
static void t3a00_halt(struct t3a00 *t)
{
	t3a00_write(t, T3A00_RS + 0x00, 0x0000);
	t3a00_stop_phy(t);
}

/* The T3900 has its deinterleaver stop first, and its stream buffer cleared */
static void t3900_halt(struct t3a00 *t)
{
	int i;

	t3a00_write(t, T3A00_RS + 0x00, 0x0000);

	if (t3a00_read(t, T3A00_DEINT + 0x01) == 0x0011) {
		t3a00_write(t, T3A00_DEINT + 0x01, 0x0001);
		for (i = 0; i < 10; i++) {
			u16 v = t3a00_read(t, T3A00_DEINT + 0x01);

			if (v != 0xffff && (v & 0x8000))
				break;
			msleep(10);
		}
	}

	t3a00_set_bits(t, T3A00_MPI + 0x00, 0x8000);
	t3a00_stop_phy(t);
}

/* INC_INIT, for mode I, the stream on SPI and a clock of 19.2 MHz */
static const struct t3a00_reg t3a00_init_regs[] = {
	{ T3A00_VTB + 0x00, 0x8000 },
	{ T3A00_VTB + 0x01, 0x0141 },	/* the CRC of the FIC left to the host */
	{ T3A00_VTB + 0x05, 0x0008 },
	{ T3A00_RS + 0x01, 0x014c },	/* the TS errors of the RS BER */
	{ T3A00_RS + 0x09, 0x000c },
	{ T3A00_PHY + 0x00, 0xf0ff },
	{ T3A00_PHY + 0x88, 0x2210 },
	{ T3A00_PHY + 0x98, 0x0000 },
	{ T3A00_PHY + 0x41, 0xcccc },
	{ T3A00_PHY + 0xb0, 0x8320 },
	{ T3A00_PHY + 0xb4, 0x4c01 },
	{ T3A00_PHY + 0xbc, 0x4088 },
	{ T3A00_PHY + 0x40, 0xe05c },	/* resync by itself */
	{ T3A00_PHY + 0x8c, 0x0183 },
	{ T3A00_PHY + 0xf4, 0xc31f },
	{ T3A00_PHY + 0xeb, 0x0037 },
	{ T3A00_DEINT + 0x01, 0x0001 },
	{ T3A00_RS + 0x0a, 0x80f0 },
	/* Mode I */
	{ T3A00_PHY + 0xd0, 0x7f1f },
	{ T3A00_PHY + 0x80, 0x4082 },
	{ T3A00_PHY + 0x90, 0x0430 },
	{ T3A00_PHY + 0xc8, 0x3f31 },
	/* The stream: SPI, CS active low, clock active high, 4 MHz */
	{ T3A00_MPI + 0x01, 0x2206 },
	{ T3A00_MPI + 0x00, 0x0025 },
	{ T3A00_MPI + 0x02, T3A00_MPI_CS_SIZE },
	{ T3A00_MPI + 0x04, T3A00_MSC_CHUNK },
	{ T3A00_MPI + 0x05, T3A00_MSC_CHUNK - 188 },
};

static const struct t3a00_reg t3900_init_regs[] = {
	{ T3A00_VTB + 0x00, 0x8000 },
	{ T3A00_VTB + 0x01, 0x0141 },	/* the CRC of the FIC left to the host */
	{ T3A00_VTB + 0x05, 0x0008 },
	{ T3A00_RS + 0x01, 0x014c },	/* the TS errors of the RS BER */
	{ T3A00_RS + 0x09, 0x000c },
	{ T3A00_PHY + 0x00, 0xf0ff },
	{ T3A00_PHY + 0x88, 0x2210 },
	{ T3A00_PHY + 0x98, 0x0000 },
	{ T3A00_PHY + 0x41, 0xcccc },
	{ T3A00_PHY + 0xb0, 0x8320 },
	{ T3A00_PHY + 0xb4, 0x4c01 },
	{ T3A00_PHY + 0xbc, 0x4088 },
	{ T3A00_PHY + 0x40, 0xe05c },	/* resync by itself */
	{ T3A00_PHY + 0x8c, 0x0186 },
	{ T3A00_RS + 0x0a, 0x80f0 },
	/* Mode I */
	{ T3A00_PHY + 0xd0, 0x7f1f },
	{ T3A00_PHY + 0x80, 0x4082 },
	{ T3A00_PHY + 0x90, 0x0430 },
	{ T3A00_PHY + 0xc8, 0x3ff1 },
	/* The stream: SPI, CS active low, clock active high, 4 MHz */
	{ T3A00_MPI + 0x01, 0x2206 },
	{ T3A00_MPI + 0x00, 0x0025 },
	{ T3A00_MPI + 0x02, T3A00_MPI_CS_SIZE },
	{ T3A00_MPI + 0x04, T3A00_MSC_CHUNK },
	{ T3A00_MPI + 0x05, T3A00_MSC_CHUNK - 188 },
};

static int t3a00_setup(struct t3a00 *t)
{
	t3a00_write(t, T3A00_MPI + 0x00, 0x0005);

	return t3a00_set_pll(t, T3A00_PLL_DEFAULT, 0x03d3, 0x70a3, 0xd740);
}

static int t3900_setup(struct t3a00 *t)
{
	static const struct t3a00_reg pll[] = {
		{ T3A00_GEN + 0x01, 0x0003 },
		{ T3A00_GEN + 0x02, 0x0086 },
		{ T3A00_GEN + 0x03, 0x0066 },
		{ T3A00_GEN + 0x04, 0x6666 },
		{ T3A00_GEN + 0x05, 0x0075 },
		{ T3A00_GEN + 0x06, 0x0000 },
		{ T3A00_GEN + 0x07, 0x0000 },
		{ T3A00_GEN + 0x00, 0xffff },
		{ T3A00_GEN + 0x21, 0x7fff },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(pll); i++)
		t3a00_write(t, pll[i].reg, pll[i].val);
	msleep(10);

	return t3a00_read(t, T3A00_GEN + 0x09) & BIT(0) ? 0 : -EIO;
}

static int t3a00_init(struct t3a00 *t)
{
	const struct t3a00_chip *chip = t->chip;
	unsigned int i;
	u16 id;
	int ret;

	ret = chip->setup(t);
	if (ret) {
		dev_err(t->dev, "the PLL did not lock\n");
		return ret;
	}

	id = t3a00_read(t, T3A00_PHY + 0x10);
	if ((id & 0xf00) < 0xa00) {
		dev_err(t->dev, "no receiver: %#06x\n", id);
		return -ENODEV;
	}

	t3a00_write(t, T3A00_PHY + 0x3b, 0xffff);
	if (chip->gen10)
		t3a00_write(t, T3A00_GEN + 0x10, chip->gen10);
	msleep(10);

	t3a00_write(t, T3A00_INT + 0x00, T3A00_INT_CTRL);
	for (i = 0; i < chip->num_init; i++)
		t3a00_write(t, chip->init[i].reg, chip->init[i].val);

	ret = t3a00_ready(t, chip->channels[0].freq_khz);
	msleep(100);

	return ret;
}

/*
 * FIG 0/1 (EN 300 401 6.2.1), in the FIBs of a FIC: the organization of the
 * sub-channels. The FIBs with a bad CRC are skipped.
 */
static void t3a00_parse_fig01(struct t3a00 *t, const u8 *d, unsigned int len)
{
	while (len >= 3) {
		struct t3a00_subch *s = &t->subch[d[0] >> 2];

		s->start = (d[0] & 0x03) << 8 | d[1];
		s->long_form = d[2] & 0x80;
		if (!s->long_form) {
			s->table_index = d[2] & 0x3f;
			s->size = t3a00_uep_size[s->table_index];
			d += 3;
			len -= 3;
		} else {
			if (len < 4)
				return;
			s->option = (d[2] >> 4) & 0x07;
			s->level = (d[2] >> 2) & 0x03;
			s->size = (d[2] & 0x03) << 8 | d[3];
			d += 4;
			len -= 4;
		}
		s->valid = true;
	}
}

static void t3a00_parse_fic(struct t3a00 *t, const u8 *fic, unsigned int len)
{
	for (; len >= T3A00_FIB_SIZE; fic += T3A00_FIB_SIZE, len -= T3A00_FIB_SIZE) {
		const u8 *d = fic, *end = fic + 30;

		if ((u16)~crc_itu_t(0xffff, fic, 30) != get_unaligned_be16(fic + 30))
			continue;

		while (d < end && *d != 0xff) {
			unsigned int type = d[0] >> 5, flen = d[0] & 0x1f;

			if (d + 1 + flen > end)
				break;
			/* Type 0, extension 1, this ensemble and configuration */
			if (type == 0 && flen >= 1 && !(d[1] & 0xc0) &&
			    (d[1] & 0x1f) == 1)
				t3a00_parse_fig01(t, d + 2, flen - 1);
			d += 1 + flen;
		}
	}
}

static void t3a00_push(struct t3a00 *t, u8 type, u8 subch_id, const u8 *data,
		       unsigned int length)
{
	struct fc8080_record *rec = (struct fc8080_record *)t->record;
	unsigned int len = sizeof(*rec) + length;

	if (!length || len > FC8080_RECORD_MAX)
		return;

	if (kfifo_avail(&t->fifo) < len) {
		t->dropped++;
		return;
	}

	rec->type = type;
	rec->subch_id = subch_id;
	rec->length = length;
	memcpy(rec + 1, data, length);
	kfifo_in(&t->fifo, t->record, len);
	wake_up_interruptible(&t->wait);
}

/* Read the FIC of the last frame into t->buf, if it is there and whole */
static bool t3a00_read_fic(struct t3a00 *t)
{
	unsigned int len = t3a00_read(t, T3A00_VTB + 0x09) + 1;

	if (len != T3A00_FIC_SIZE)
		return false;

	return !t3a00_read_mem(t, T3A00_FIC, len);
}

static void t3a00_isr_fic(struct t3a00 *t)
{
	if (!t3a00_read_fic(t))
		return;

	t3a00_parse_fic(t, t->buf, T3A00_FIC_SIZE);
	t3a00_push(t, FC8080_RECORD_FIC, 0, t->buf, T3A00_FIC_SIZE);
}

static void t3a00_isr_msc(struct t3a00 *t)
{
	unsigned int avail = t3a00_read(t, T3A00_MPI + 0x06);
	unsigned int chunks = min(avail / T3A00_MSC_CHUNK, T3A00_MSC_CHUNKS_MAX);

	if (!chunks) {
		/* Too early: rearm the stream interrupt */
		t3a00_write(t, T3A00_INT + 0x02, (u16)~T3A00_INT_MPI);
		return;
	}

	if (t3a00_read_mem(t, T3A00_STREAM, chunks * T3A00_MSC_CHUNK))
		return;

	t3a00_push(t, FC8080_RECORD_MSC, t->subch_id, t->buf,
		   chunks * T3A00_MSC_CHUNK);
}

static irqreturn_t t3a00_irq_thread(int irq, void *data)
{
	struct t3a00 *t = data;

	mutex_lock(&t->lock);
	if (t->powered) {
		if (t->mode == T3A00_FIC_MODE)
			t3a00_isr_fic(t);
		else if (t->mode == T3A00_MSC_MODE)
			t3a00_isr_msc(t);
	}
	mutex_unlock(&t->lock);

	return IRQ_HANDLED;
}

static void t3a00_idle(struct t3a00 *t)
{
	t3a00_set_irqs(t, 0);
	t3a00_clear_irqs(t, 0xffff);
	t->mode = T3A00_IDLE;
}

static void t3a00_power_off(struct t3a00 *t)
{
	if (!t->powered)
		return;

	t->powered = false;
	gpiod_set_value_cansleep(t->reset_gpio, 1);
	msleep(1);
	gpiod_set_value_cansleep(t->power_gpio, 0);
	clk_disable_unprepare(t->xo);
}

static int t3a00_power_on(struct t3a00 *t)
{
	int ret;

	if (t->powered)
		return 0;

	ret = clk_prepare_enable(t->xo);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(t->reset_gpio, 1);
	msleep(1);
	gpiod_set_value_cansleep(t->power_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(t->reset_gpio, 0);
	msleep(t->chip->reset_ms);

	ret = t3a00_init(t);
	if (ret) {
		gpiod_set_value_cansleep(t->reset_gpio, 1);
		gpiod_set_value_cansleep(t->power_gpio, 0);
		clk_disable_unprepare(t->xo);
		return ret;
	}

	t->powered = true;
	t->tuned_once = false;
	t->mode = T3A00_IDLE;
	t->freq_khz = 0;

	return 0;
}

static void t3a00_stop(struct t3a00 *t)
{
	if (t->mode == T3A00_MSC_MODE) {
		t3a00_idle(t);
		t->chip->halt(t);
		t->freq_khz = 0;
	} else {
		t3a00_idle(t);
	}
}

/* Tune to the ensemble; on a new one, forget the sub-channels of the last */
static int t3a00_tune_to(struct t3a00 *t, u32 freq_khz, bool *locked)
{
	int ret;

	t3a00_idle(t);
	t->chip->halt(t);
	t->freq_khz = 0;
	memset(t->subch, 0, sizeof(t->subch));

	ret = t3a00_ready(t, freq_khz);
	if (ret)
		return ret;

	/* The gain control of the tuner settles in 100 ms, after the power on */
	if (!t->tuned_once) {
		msleep(100);
		t->tuned_once = true;
	}

	*locked = t->chip->sync(t);
	if (*locked)
		t->freq_khz = freq_khz;

	return 0;
}

static int t3a00_tune(struct t3a00 *t, struct fc8080_tune *tune)
{
	bool locked;
	int ret;

	ret = t3a00_tune_to(t, tune->freq_khz, &locked);
	if (ret)
		return ret;

	tune->locked = locked;
	if (locked) {
		t->mode = T3A00_FIC_MODE;
		t3a00_set_irqs(t, T3A00_INT_FIC);
		t3a00_clear_irqs(t, T3A00_INT_FIC);
	}

	return 0;
}

/* Poll the FIC for the organization of a sub-channel, as INC_FICDECODER */
static bool t3a00_find_subch(struct t3a00 *t, u8 subch_id)
{
	unsigned int i;

	for (i = 0; i < T3A00_FIC_TIMEOUT_MS / (T3A00_FRAME_MS / 4); i++) {
		if (t->subch[subch_id].valid)
			return true;

		msleep(T3A00_FRAME_MS / 4);
		if (!(t3a00_read(t, t->chip->fic_reg) & t->chip->fic_ready))
			continue;
		if (t3a00_read_fic(t))
			t3a00_parse_fic(t, t->buf, T3A00_FIC_SIZE);
	}

	return t->subch[subch_id].valid;
}

/* INC_START and INC_SET_CHANNEL, for one sub-channel */
static void t3a00_start_subch(struct t3a00 *t, u8 subch_id, bool dmb)
{
	const struct t3a00_subch *s = &t->subch[subch_id];
	static const u8 eep_a[] = { 12, 8, 6, 4 }, eep_b[] = { 27, 21, 18, 15 };
	unsigned int first, last;
	u16 v;

	if (!t->chip->deint_burst)
		t3a00_write(t, T3A00_DEINT + 0x01, 0x0000);
	t3a00_write(t, T3A00_RS + 0x00, 0x0000);

	t3a00_write(t, T3A00_DEINT + 0x02, (subch_id & 0x3f) << 10 | s->start);
	if (!s->long_form) {
		t3a00_write(t, T3A00_DEINT + 0x03, 0x8000 | s->table_index);
		t3a00_write(t, T3A00_VTB + 0x02, s->table_index);
	} else {
		/* The rate of the EEP, in units of 8 or 32 kbit/s */
		v = s->size / (s->option ? eep_b : eep_a)[s->level];
		t3a00_write(t, T3A00_DEINT + 0x03, 0x8000 | 0x400 | s->size);
		t3a00_write(t, T3A00_VTB + 0x02, 0x8000 | s->option << 12 |
			    s->level << 10 | v);
	}
	/* The other two sub-channels of the chip unused */
	t3a00_write(t, T3A00_DEINT + 0x04, 0);
	t3a00_write(t, T3A00_DEINT + 0x05, 0);
	t3a00_write(t, T3A00_VTB + 0x03, 0);
	t3a00_write(t, T3A00_DEINT + 0x06, 0);
	t3a00_write(t, T3A00_DEINT + 0x07, 0);
	t3a00_write(t, T3A00_VTB + 0x04, 0);

	/* Power down outside the symbols of the sub-channel, in mode I */
	first = s->start * 64 / 3072 + 4;
	last = (s->start + s->size) * 64 / 3072 + 5;
	t3a00_write(t, T3A00_PHY + 0xaa, (first & 0xff) << 8 | (last & 0xff));
	t3a00_set_bits(t, T3A00_PHY + 0xa8, BIT(0));

	/* The decoding: the RS of DMB for a video service, as is for the others */
	v = t3a00_read(t, T3A00_VTB + 0x01) & ~0x3;
	t3a00_write(t, T3A00_VTB + 0x01, v | (dmb ? 0x2 : 0x1));
	t3a00_set_bits(t, T3A00_RS + 0x00, 0x40);
	t3a00_set_bits(t, T3A00_VTB + 0x00, 0x0001);
	t3a00_set_bits(t, T3A00_RS + 0x00, 0x8000);

	if (t->chip->deint_burst) {
		t3a00_write(t, T3A00_DEINT + 0x01, 0x0011);
		t3a00_write(t, T3A00_DEINT + 0x00, 0x0001);
	} else {
		t3a00_write(t, T3A00_DEINT + 0x00, 0x0001);
		t3a00_write(t, T3A00_DEINT + 0x01, 0x0001);
	}
	t3a00_set_bits(t, T3A00_MPI + 0x00, 0x8000);
}

static int t3a00_start(struct t3a00 *t, struct fc8080_service *svc)
{
	bool locked;
	int ret;

	if (svc->subch_id >= ARRAY_SIZE(t->subch) ||
	    svc->type < FC8080_SERVICE_DAB || svc->type > FC8080_SERVICE_DATA)
		return -EINVAL;

	t3a00_stop(t);

	if (t->freq_khz != svc->freq_khz ||
	    t3a00_oper_state(t) < T3A00_OPER_SYNC) {
		ret = t3a00_tune_to(t, svc->freq_khz, &locked);
		if (ret)
			return ret;
		if (!locked)
			return -EIO;
	}

	t3a00_idle(t);
	if (!t3a00_find_subch(t, svc->subch_id)) {
		dev_dbg(t->dev, "no sub-channel %u in the FIC\n", svc->subch_id);
		return -ENOENT;
	}

	t3a00_start_subch(t, svc->subch_id, svc->type == FC8080_SERVICE_DMB);
	t->chip->rf_settings(t, true);

	t->subch_id = svc->subch_id;
	t->mode = T3A00_MSC_MODE;
	t3a00_clear_irqs(t, 0xffff);
	t3a00_set_irqs(t, T3A00_INT_MPI);

	return 0;
}

/* The levels of the vendor, by the BER before Viterbi, folded into 0 to 4 */
static u32 t3a00_ant_level(struct t3a00 *t, u32 pcber)
{
	if (pcber >= 1150)
		return 0;
	if (pcber >= 900)
		return 1;
	if (pcber >= 600)
		return 2;
	if (pcber >= t->chip->good_pcber)
		return 3;
	return 4;
}

/*
 * The input level from the gain of the tuner, as INC_GET_RSSI: from the
 * weakest to the strongest, taken as -dBm.
 */
static const u16 t3a00_rssi_table[][2] = {
	{ 100, 4060 }, { 90, 3470 }, { 80, 3000 }, { 70, 2630 },
	{ 60, 2120 }, { 50, 1610 }, { 40, 1220 }, { 30, 770 },
	{ 20, 370 }, { 10, 16 },
};

static const u16 t3900_rssi_table[][2] = {
	{ 100, 1190 }, { 95, 1120 }, { 90, 1055 }, { 85, 995 },
	{ 80, 930 }, { 75, 875 }, { 70, 790 }, { 65, 700 },
	{ 60, 655 }, { 55, 600 }, { 50, 545 }, { 45, 485 },
	{ 40, 440 }, { 35, 375 }, { 30, 310 }, { 25, 250 },
	{ 20, 185 },
};

static unsigned int t3a00_gain(struct t3a00 *t)
{
	return (t3a00_read(t, T3A00_RF + 0xd1) & 0x3f) << 6 |
	       ((t3a00_read(t, T3A00_VTB + 0x06) >> 4) & 0x3f);
}

static unsigned int t3900_gain(struct t3a00 *t)
{
	return ((t3a00_read(t, T3A00_RF + 0xd4) >> 5) & 0x3ff) * 117302 / 100000;
}

static s32 t3a00_rssi(struct t3a00 *t)
{
	const u16 (*adc)[2] = t->chip->rssi;
	unsigned int val = t->chip->gain(t), i;

	if (val >= adc[0][1])
		return -adc[0][0];

	for (i = 1; i < t->chip->num_rssi; i++) {
		unsigned int step = (adc[i - 1][1] - adc[i][1]) /
				    (adc[i - 1][0] - adc[i][0]);

		if (val >= adc[i][1])
			return -(s32)(adc[i][0] + (val - adc[i][1]) / max(step, 1U));
	}

	return -adc[t->chip->num_rssi - 1][0];
}

static void t3a00_signal(struct t3a00 *t, struct fc8080_signal *sig)
{
	u32 vtb_err = t3a00_read(t, T3A00_VTB + 0x06);
	u32 vtb_data = t3a00_read(t, T3A00_VTB + 0x08);
	u64 rs_bits = t3a00_read(t, T3A00_RS + 0x02);
	u64 rs_ts = t3a00_read(t, T3A00_RS + 0x03);

	sig->locked = t3a00_oper_state(t) >= T3A00_OPER_SYNC;

	if (!sig->locked || !vtb_data)
		sig->pcber = 20000;
	else
		sig->pcber = vtb_err * 10000 / (vtb_data * 64);

	/* Over the 0x14c TS packets of a measure */
	sig->rsber = div_u64((rs_bits * 16 + rs_ts * 188 * 8) * 10000,
			     0x14c * 188 * 8);

	sig->rssi = t3a00_rssi(t);
	sig->level = t3a00_ant_level(t, sig->pcber);
	sig->dropped = t->dropped;
}

static long t3a00_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct t3a00 *t = container_of(file->private_data, struct t3a00, misc);
	void __user *uarg = (void __user *)arg;
	struct fc8080_service svc;
	struct fc8080_signal sig;
	struct fc8080_tune tune;
	u32 on;
	int ret;

	mutex_lock(&t->lock);

	if (cmd != FC8080_IOC_POWER && !t->powered) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FC8080_IOC_POWER:
		ret = get_user(on, (u32 __user *)uarg);
		if (ret)
			break;
		if (on) {
			ret = t3a00_power_on(t);
		} else {
			if (t->powered)
				t3a00_stop(t);
			t3a00_power_off(t);
		}
		break;
	case FC8080_IOC_TUNE:
		ret = -EFAULT;
		if (copy_from_user(&tune, uarg, sizeof(tune)))
			break;
		ret = t3a00_tune(t, &tune);
		if (!ret && copy_to_user(uarg, &tune, sizeof(tune)))
			ret = -EFAULT;
		break;
	case FC8080_IOC_START:
		ret = -EFAULT;
		if (copy_from_user(&svc, uarg, sizeof(svc)))
			break;
		ret = t3a00_start(t, &svc);
		break;
	case FC8080_IOC_STOP:
		t3a00_stop(t);
		ret = 0;
		break;
	case FC8080_IOC_SIGNAL:
		memset(&sig, 0, sizeof(sig));
		t3a00_signal(t, &sig);
		ret = copy_to_user(uarg, &sig, sizeof(sig)) ? -EFAULT : 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	/* Drop what was received for the previous channel or service */
	if (!ret && (cmd == FC8080_IOC_TUNE || cmd == FC8080_IOC_START ||
		     cmd == FC8080_IOC_STOP || cmd == FC8080_IOC_POWER)) {
		mutex_lock(&t->read_lock);
		kfifo_reset(&t->fifo);
		t->dropped = 0;
		mutex_unlock(&t->read_lock);
	}

out:
	mutex_unlock(&t->lock);
	return ret;
}

static ssize_t t3a00_fread(struct file *file, char __user *buf, size_t count,
			   loff_t *ppos)
{
	struct t3a00 *t = container_of(file->private_data, struct t3a00, misc);
	struct fc8080_record rec;
	unsigned int copied, total = 0;
	int ret;

	if (count < FC8080_RECORD_MAX)
		return -EINVAL;

	if (kfifo_is_empty(&t->fifo)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(t->wait, !kfifo_is_empty(&t->fifo));
		if (ret)
			return ret;
	}

	mutex_lock(&t->read_lock);
	/* Whole records only, as many as fit */
	while (kfifo_out_peek(&t->fifo, (u8 *)&rec, sizeof(rec)) == sizeof(rec)) {
		unsigned int len = sizeof(rec) + rec.length;

		if (total + len > count || kfifo_len(&t->fifo) < len)
			break;

		ret = kfifo_to_user(&t->fifo, buf + total, len, &copied);
		if (ret) {
			mutex_unlock(&t->read_lock);
			return ret;
		}
		total += copied;
	}
	mutex_unlock(&t->read_lock);

	return total;
}

static __poll_t t3a00_poll(struct file *file, poll_table *wait)
{
	struct t3a00 *t = container_of(file->private_data, struct t3a00, misc);

	poll_wait(file, &t->wait, wait);

	return kfifo_is_empty(&t->fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int t3a00_open(struct inode *inode, struct file *file)
{
	struct t3a00 *t = container_of(file->private_data, struct t3a00, misc);

	mutex_lock(&t->lock);
	t->users++;
	mutex_unlock(&t->lock);

	return 0;
}

static int t3a00_release(struct inode *inode, struct file *file)
{
	struct t3a00 *t = container_of(file->private_data, struct t3a00, misc);

	/* Do not leave the receiver on for nobody */
	mutex_lock(&t->lock);
	if (!--t->users && t->powered) {
		t3a00_stop(t);
		t3a00_power_off(t);
	}
	mutex_unlock(&t->lock);

	return 0;
}

static const struct file_operations t3a00_fops = {
	.owner = THIS_MODULE,
	.open = t3a00_open,
	.release = t3a00_release,
	.read = t3a00_fread,
	.poll = t3a00_poll,
	.unlocked_ioctl = t3a00_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static int t3a00_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct t3a00 *t;
	int ret;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;

	t->chip = spi_get_device_match_data(spi);
	if (!t->chip)
		return -ENODEV;

	t->dev = dev;
	t->spi = spi;
	mutex_init(&t->lock);
	mutex_init(&t->read_lock);
	init_waitqueue_head(&t->wait);

	t->cmd = devm_kmalloc(dev, 4, GFP_KERNEL);
	t->buf = devm_kmalloc(dev, T3A00_MSC_CHUNK * T3A00_MSC_CHUNKS_MAX, GFP_KERNEL);
	t->record = devm_kmalloc(dev, FC8080_RECORD_MAX, GFP_KERNEL);
	if (!t->cmd || !t->buf || !t->record)
		return -ENOMEM;

	t->power_gpio = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(t->power_gpio))
		return dev_err_probe(dev, PTR_ERR(t->power_gpio),
				     "failed to get the power GPIO\n");

	t->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(t->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(t->reset_gpio),
				     "failed to get the reset GPIO\n");

	t->xo = devm_clk_get_optional(dev, "xo");
	if (IS_ERR(t->xo))
		return dev_err_probe(dev, PTR_ERR(t->xo),
				     "failed to get the XO clock\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ret = kfifo_alloc(&t->fifo, T3A00_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	t->irq = spi->irq;
	ret = devm_request_threaded_irq(dev, t->irq, NULL, t3a00_irq_thread,
					IRQF_ONESHOT, "t3a00", t);
	if (ret) {
		dev_err(dev, "failed to request the IRQ: %d\n", ret);
		goto err_fifo;
	}

	t->misc.minor = MISC_DYNAMIC_MINOR;
	t->misc.name = "tdmb";
	t->misc.fops = &t3a00_fops;
	t->misc.parent = dev;
	ret = misc_register(&t->misc);
	if (ret)
		goto err_fifo;

	spi_set_drvdata(spi, t);

	return 0;

err_fifo:
	kfifo_free(&t->fifo);
	return ret;
}

static void t3a00_remove(struct spi_device *spi)
{
	struct t3a00 *t = spi_get_drvdata(spi);

	misc_deregister(&t->misc);
	devm_free_irq(t->dev, t->irq, t);

	mutex_lock(&t->lock);
	t3a00_power_off(t);
	mutex_unlock(&t->lock);

	kfifo_free(&t->fifo);
}

static const struct t3a00_chip t3a00_chip = {
	.rf_base = t3a00_rf_base,
	.rf_regs = ARRAY_SIZE(t3a00_rf_base),
	.rf_diff_reg = t3a00_rf_diff_reg,
	.rf_diffs = ARRAY_SIZE(t3a00_rf_diff_reg),
	.channels = t3a00_channels,
	.init = t3a00_init_regs,
	.num_init = ARRAY_SIZE(t3a00_init_regs),
	.gen10 = 0x0422,
	.reset_ms = 10,
	.fic_reg = T3A00_VTB + 0x0f,
	.fic_ready = BIT(1),
	.rssi = t3a00_rssi_table,
	.num_rssi = ARRAY_SIZE(t3a00_rssi_table),
	.good_pcber = 180,
	.setup = t3a00_setup,
	.set_channel = t3a00_set_channel,
	.rf_settings = t3a00_rf_settings,
	.sync = t3a00_sync,
	.halt = t3a00_halt,
	.gain = t3a00_gain,
};

static const struct t3a00_chip t3900_chip = {
	.rf_base = t3900_rf_base,
	.rf_regs = ARRAY_SIZE(t3900_rf_base),
	.rf_diff_reg = t3900_rf_diff_reg,
	.rf_diffs = ARRAY_SIZE(t3900_rf_diff_reg),
	.channels = t3900_channels,
	.init = t3900_init_regs,
	.num_init = ARRAY_SIZE(t3900_init_regs),
	.reset_ms = 100,
	.fic_reg = T3A00_VTB + 0x00,
	.fic_ready = BIT(14),
	.deint_burst = true,
	.rssi = t3900_rssi_table,
	.num_rssi = ARRAY_SIZE(t3900_rssi_table),
	.good_pcber = 250,
	.setup = t3900_setup,
	.set_channel = t3900_set_channel,
	.rf_settings = t3900_rf_settings,
	.sync = t3900_sync,
	.halt = t3900_halt,
	.gain = t3900_gain,
};

static const struct of_device_id t3a00_of_match[] = {
	{ .compatible = "inc,t3a00", .data = &t3a00_chip },
	{ .compatible = "inc,t3900", .data = &t3900_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, t3a00_of_match);

static const struct spi_device_id t3a00_spi_ids[] = {
	{ "t3a00", (kernel_ulong_t)&t3a00_chip },
	{ "t3900", (kernel_ulong_t)&t3900_chip },
	{ }
};
MODULE_DEVICE_TABLE(spi, t3a00_spi_ids);

static struct spi_driver t3a00_driver = {
	.driver = {
		.name = "t3a00",
		.of_match_table = t3a00_of_match,
	},
	.id_table = t3a00_spi_ids,
	.probe = t3a00_probe,
	.remove = t3a00_remove,
};
module_spi_driver(t3a00_driver);

MODULE_DESCRIPTION("INC T3A00 and T3900 T-DMB receivers");
MODULE_LICENSE("GPL");

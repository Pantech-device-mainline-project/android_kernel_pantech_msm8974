/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * The T-DMB receiver FCI FC8080, as /dev/tdmb.
 *
 * read() returns whole records: a struct fc8080_record, then its data. The
 * FIC records carry FIBs of 32 bytes, the MSC records the data of the
 * service started: TS packets for a DMB (video) service, the audio frames
 * for a DAB service, the packets for a data service.
 */
#ifndef _UAPI_LINUX_FC8080_H
#define _UAPI_LINUX_FC8080_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FC8080_RECORD_FIC	0
#define FC8080_RECORD_MSC	1

struct fc8080_record {
	__u8 type;
	__u8 subch_id;
	__u16 length;
};

/* The largest record, header included */
#define FC8080_RECORD_MAX	(sizeof(struct fc8080_record) + 8192)

struct fc8080_tune {
	__u32 freq_khz;
	__u32 locked;		/* out */
};

#define FC8080_SERVICE_DAB	1
#define FC8080_SERVICE_DMB	2
#define FC8080_SERVICE_DATA	3

struct fc8080_service {
	__u32 freq_khz;
	__u8 subch_id;
	__u8 type;		/* FC8080_SERVICE_* */
	__u16 bitrate;		/* kbit/s, for a DAB service */
};

struct fc8080_signal {
	__u32 locked;
	__u32 pcber;		/* bit error rate before Viterbi, x 10^-4 */
	__u32 rsber;		/* after Viterbi, before RS, x 10^-4 */
	__s32 rssi;		/* dBm */
	__u32 level;		/* antenna level, 0 to 4 */
	__u32 dropped;		/* records lost as nobody read them */
};

#define FC8080_IOC_MAGIC	'F'
#define FC8080_IOC_POWER	_IOW(FC8080_IOC_MAGIC, 0, __u32)
#define FC8080_IOC_TUNE		_IOWR(FC8080_IOC_MAGIC, 1, struct fc8080_tune)
#define FC8080_IOC_START	_IOW(FC8080_IOC_MAGIC, 2, struct fc8080_service)
#define FC8080_IOC_STOP		_IO(FC8080_IOC_MAGIC, 3)
#define FC8080_IOC_SIGNAL	_IOR(FC8080_IOC_MAGIC, 4, struct fc8080_signal)

#endif /* _UAPI_LINUX_FC8080_H */

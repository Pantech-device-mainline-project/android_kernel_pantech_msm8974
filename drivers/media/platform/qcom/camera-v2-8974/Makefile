# SPDX-License-Identifier: GPL-2.0-only
#
# The Qualcomm camera_v2 stack of the MSM8974 (msm-3.4, as Pantech carried
# it for the ef63 on LineageOS 21), for the vendor camera daemon of the
# Nexus 5 that the ef63 runs.

CAMV2 := $(src)

subdir-ccflags-y += -I$(CAMV2)/include -I$(CAMV2) -I$(CAMV2)/compat \
		    -I$(CAMV2)/sensor -I$(CAMV2)/sensor/io -I$(CAMV2)/sensor/cci \
		    -I$(CAMV2)/sensor/eeprom -I$(CAMV2)/sensor/ois \
		    -I$(CAMV2)/sensor/csid/include/csi3.0 \
		    -I$(CAMV2)/sensor/csiphy/include/csi3.0 \
		    -I$(CAMV2)/isp -I$(CAMV2)/pproc -I$(CAMV2)/msm_vb2 \
		    -I$(CAMV2)/camera -I$(CAMV2)/jpeg_10
subdir-ccflags-y += -include $(CAMV2)/compat/camv2_compat.h
ccflags-y += $(subdir-ccflags-y)

obj-y += compat/
obj-y += msm.o
obj-y += camera/
obj-y += msm_vb2/
obj-y += sensor/
obj-y += isp/
obj-y += ispif/
obj-y += jpeg_10/
obj-y += msm_buf_mgr/
obj-y += pproc/

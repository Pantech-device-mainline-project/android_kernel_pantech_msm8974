// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2018, The Linux Foundation. All rights reserved.
 *
 * Inspired by dwc3-of-simple.c
 */

#include <linux/io.h>
#include <linux/of.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/clk.h>
#include <linux/irq.h>
#include <linux/of_clk.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/interconnect.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/usb/of.h>
#include <linux/regulator/consumer.h>
#include <linux/extcon.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/reset.h>
#include <linux/iopoll.h>
#include <linux/usb/hcd.h>
#include <linux/usb.h>
#include "core.h"
#include "glue.h"

/* USB QSCRATCH Hardware registers */
#define QSCRATCH_HS_PHY_CTRL			0x10
#define UTMI_OTG_VBUS_VALID			BIT(20)
#define SW_SESSVLD_SEL				BIT(28)

#define QSCRATCH_SS_PHY_CTRL			0x30
#define LANE0_PWR_PRESENT			BIT(24)

#define QSCRATCH_GENERAL_CFG			0x08
#define PIPE_UTMI_CLK_SEL			BIT(0)
#define PIPE3_PHYSTATUS_SW			BIT(3)
#define PIPE_UTMI_CLK_DIS			BIT(8)

#define QSCRATCH_PARAMETER_OVERRIDE_X		0x14
#define QSCRATCH_CHARGING_DET_CTRL		0x18
#define QSCRATCH_CHARGING_DET_OUTPUT		0x1c
#define QSCRATCH_ALT_INTERRUPT_EN		0x20
#define QSCRATCH_HS_PHY_IRQ_STAT		0x24
#define QSCRATCH_CGCTL				0x28
#define QSCRATCH_SS_PHY_PARAM_CTRL_1		0x34
#define DBM_EN					BIT(1)

#define PWR_EVNT_LPM_IN_L2_MASK			BIT(4)
#define PWR_EVNT_LPM_OUT_L2_MASK		BIT(5)

#define SDM845_QSCRATCH_BASE_OFFSET		0xf8800
#define SDM845_QSCRATCH_SIZE			0x400
#define SDM845_DWC3_CORE_SIZE			0xcd00

/* Interconnect path bandwidths in MBps */
#define USB_MEMORY_AVG_HS_BW MBps_to_icc(240)
#define USB_MEMORY_PEAK_HS_BW MBps_to_icc(700)
#define USB_MEMORY_AVG_SS_BW  MBps_to_icc(1000)
#define USB_MEMORY_PEAK_SS_BW MBps_to_icc(2500)
#define APPS_USB_AVG_BW 0
#define APPS_USB_PEAK_BW MBps_to_icc(40)

/* Qualcomm SoCs with multiport support has up to 4 ports */
#define DWC3_QCOM_MAX_PORTS	4

static const u32 pwr_evnt_irq_stat_reg[DWC3_QCOM_MAX_PORTS] = {
	0x58,
	0x1dc,
	0x228,
	0x238,
};

struct dwc3_qcom_port {
	int			qusb2_phy_irq;
	int			dp_hs_phy_irq;
	int			dm_hs_phy_irq;
	int			ss_phy_irq;
	enum usb_device_speed	usb2_speed;
};

struct dwc3_qcom {
	struct device		*dev;
	void __iomem		*qscratch_base;
	struct dwc3		dwc;
	struct clk_bulk_data	*clks;
	/* The PHY senses VBUS itself, QSCRATCH has no override of it */
	bool			no_vbus_override;
	int			num_clocks;
	struct reset_control	*resets;
	struct dwc3_qcom_port	ports[DWC3_QCOM_MAX_PORTS];
	u8			num_ports;

	enum usb_dr_mode	mode;
	bool			is_suspended;
	bool			pm_suspended;
	struct icc_path		*icc_path_ddr;
	struct icc_path		*icc_path_apps;

	enum usb_role		current_role;

	/* what the port gives as a host */
	struct regulator	*vbus;
	bool			vbus_on;

	/* what is plugged into the port, and what it can give */
	struct extcon_dev	*vbus_edev;
	struct notifier_block	vbus_nb;
	struct power_supply_desc usb_psy_desc;
	struct power_supply	*usb_psy;
	struct delayed_work	chg_work;
	struct delayed_work	chg_check_work;
	enum power_supply_usb_type usb_type;
	bool			chg_online;
	bool			chg_host;
	bool			chg_waited;
	int			chg_current;
};

#define to_dwc3_qcom(d) container_of((d), struct dwc3_qcom, dwc)

static inline void dwc3_qcom_setbits(void __iomem *base, u32 offset, u32 val)
{
	u32 reg;

	reg = readl(base + offset);
	reg |= val;
	writel(reg, base + offset);

	/* ensure that above write is through */
	readl(base + offset);
}

static inline void dwc3_qcom_clrbits(void __iomem *base, u32 offset, u32 val)
{
	u32 reg;

	reg = readl(base + offset);
	reg &= ~val;
	writel(reg, base + offset);

	/* ensure that above write is through */
	readl(base + offset);
}

static void dwc3_qcom_vbus_override_enable(struct dwc3_qcom *qcom, bool enable)
{
	if (qcom->no_vbus_override)
		return;

	if (enable) {
		dwc3_qcom_setbits(qcom->qscratch_base, QSCRATCH_SS_PHY_CTRL,
				  LANE0_PWR_PRESENT);
		dwc3_qcom_setbits(qcom->qscratch_base, QSCRATCH_HS_PHY_CTRL,
				  UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
	} else {
		dwc3_qcom_clrbits(qcom->qscratch_base, QSCRATCH_SS_PHY_CTRL,
				  LANE0_PWR_PRESENT);
		dwc3_qcom_clrbits(qcom->qscratch_base, QSCRATCH_HS_PHY_CTRL,
				  UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
	}
}

static int dwc3_qcom_interconnect_enable(struct dwc3_qcom *qcom)
{
	int ret;

	ret = icc_enable(qcom->icc_path_ddr);
	if (ret)
		return ret;

	ret = icc_enable(qcom->icc_path_apps);
	if (ret)
		icc_disable(qcom->icc_path_ddr);

	return ret;
}

static int dwc3_qcom_interconnect_disable(struct dwc3_qcom *qcom)
{
	int ret;

	ret = icc_disable(qcom->icc_path_ddr);
	if (ret)
		return ret;

	ret = icc_disable(qcom->icc_path_apps);
	if (ret)
		icc_enable(qcom->icc_path_ddr);

	return ret;
}

/**
 * dwc3_qcom_interconnect_init() - Get interconnect path handles
 * and set bandwidth.
 * @qcom:			Pointer to the concerned usb core.
 *
 */
static int dwc3_qcom_interconnect_init(struct dwc3_qcom *qcom)
{
	enum usb_device_speed max_speed;
	struct device *dev = qcom->dev;
	int ret;

	qcom->icc_path_ddr = of_icc_get(dev, "usb-ddr");
	if (IS_ERR(qcom->icc_path_ddr)) {
		return dev_err_probe(dev, PTR_ERR(qcom->icc_path_ddr),
				     "failed to get usb-ddr path\n");
	}

	qcom->icc_path_apps = of_icc_get(dev, "apps-usb");
	if (IS_ERR(qcom->icc_path_apps)) {
		ret = dev_err_probe(dev, PTR_ERR(qcom->icc_path_apps),
				    "failed to get apps-usb path\n");
		goto put_path_ddr;
	}

	max_speed = usb_get_maximum_speed(qcom->dwc.dev);
	if (max_speed >= USB_SPEED_SUPER || max_speed == USB_SPEED_UNKNOWN) {
		ret = icc_set_bw(qcom->icc_path_ddr,
				USB_MEMORY_AVG_SS_BW, USB_MEMORY_PEAK_SS_BW);
	} else {
		ret = icc_set_bw(qcom->icc_path_ddr,
				USB_MEMORY_AVG_HS_BW, USB_MEMORY_PEAK_HS_BW);
	}
	if (ret) {
		dev_err(dev, "failed to set bandwidth for usb-ddr path: %d\n", ret);
		goto put_path_apps;
	}

	ret = icc_set_bw(qcom->icc_path_apps, APPS_USB_AVG_BW, APPS_USB_PEAK_BW);
	if (ret) {
		dev_err(dev, "failed to set bandwidth for apps-usb path: %d\n", ret);
		goto put_path_apps;
	}

	return 0;

put_path_apps:
	icc_put(qcom->icc_path_apps);
put_path_ddr:
	icc_put(qcom->icc_path_ddr);
	return ret;
}

/**
 * dwc3_qcom_interconnect_exit() - Release interconnect path handles
 * @qcom:			Pointer to the concerned usb core.
 *
 * This function is used to release interconnect path handle.
 */
static void dwc3_qcom_interconnect_exit(struct dwc3_qcom *qcom)
{
	icc_put(qcom->icc_path_ddr);
	icc_put(qcom->icc_path_apps);
}

/* Only usable in contexts where the role can not change. */
static bool dwc3_qcom_is_host(struct dwc3_qcom *qcom)
{
	return qcom->dwc.xhci;
}

static enum usb_device_speed dwc3_qcom_read_usb2_speed(struct dwc3_qcom *qcom, int port_index)
{
	struct usb_device *udev;
	struct usb_hcd __maybe_unused *hcd;
	struct dwc3 *dwc = &qcom->dwc;

	/*
	 * FIXME: Fix this layering violation.
	 */
	hcd = platform_get_drvdata(dwc->xhci);

#ifdef CONFIG_USB
	udev = usb_hub_find_child(hcd->self.root_hub, port_index + 1);
#else
	udev = NULL;
#endif
	if (!udev)
		return USB_SPEED_UNKNOWN;

	return udev->speed;
}

static void dwc3_qcom_enable_wakeup_irq(int irq, unsigned int polarity)
{
	if (!irq)
		return;

	if (polarity)
		irq_set_irq_type(irq, polarity);

	enable_irq(irq);
	enable_irq_wake(irq);
}

static void dwc3_qcom_disable_wakeup_irq(int irq)
{
	if (!irq)
		return;

	disable_irq_wake(irq);
	disable_irq_nosync(irq);
}

static void dwc3_qcom_disable_port_interrupts(struct dwc3_qcom_port *port)
{
	dwc3_qcom_disable_wakeup_irq(port->qusb2_phy_irq);

	if (port->usb2_speed == USB_SPEED_LOW) {
		dwc3_qcom_disable_wakeup_irq(port->dm_hs_phy_irq);
	} else if ((port->usb2_speed == USB_SPEED_HIGH) ||
			(port->usb2_speed == USB_SPEED_FULL)) {
		dwc3_qcom_disable_wakeup_irq(port->dp_hs_phy_irq);
	} else {
		dwc3_qcom_disable_wakeup_irq(port->dp_hs_phy_irq);
		dwc3_qcom_disable_wakeup_irq(port->dm_hs_phy_irq);
	}

	dwc3_qcom_disable_wakeup_irq(port->ss_phy_irq);
}

static void dwc3_qcom_enable_port_interrupts(struct dwc3_qcom_port *port)
{
	dwc3_qcom_enable_wakeup_irq(port->qusb2_phy_irq, 0);

	/*
	 * Configure DP/DM line interrupts based on the USB2 device attached to
	 * the root hub port. When HS/FS device is connected, configure the DP line
	 * as falling edge to detect both disconnect and remote wakeup scenarios. When
	 * LS device is connected, configure DM line as falling edge to detect both
	 * disconnect and remote wakeup. When no device is connected, configure both
	 * DP and DM lines as rising edge to detect HS/HS/LS device connect scenario.
	 */

	if (port->usb2_speed == USB_SPEED_LOW) {
		dwc3_qcom_enable_wakeup_irq(port->dm_hs_phy_irq,
					    IRQ_TYPE_EDGE_FALLING);
	} else if ((port->usb2_speed == USB_SPEED_HIGH) ||
			(port->usb2_speed == USB_SPEED_FULL)) {
		dwc3_qcom_enable_wakeup_irq(port->dp_hs_phy_irq,
					    IRQ_TYPE_EDGE_FALLING);
	} else {
		dwc3_qcom_enable_wakeup_irq(port->dp_hs_phy_irq,
					    IRQ_TYPE_EDGE_RISING);
		dwc3_qcom_enable_wakeup_irq(port->dm_hs_phy_irq,
					    IRQ_TYPE_EDGE_RISING);
	}

	dwc3_qcom_enable_wakeup_irq(port->ss_phy_irq, 0);
}

static void dwc3_qcom_disable_interrupts(struct dwc3_qcom *qcom)
{
	int i;

	for (i = 0; i < qcom->num_ports; i++)
		dwc3_qcom_disable_port_interrupts(&qcom->ports[i]);
}

static void dwc3_qcom_enable_interrupts(struct dwc3_qcom *qcom)
{
	int i;

	for (i = 0; i < qcom->num_ports; i++)
		dwc3_qcom_enable_port_interrupts(&qcom->ports[i]);
}

static int dwc3_qcom_suspend(struct dwc3_qcom *qcom, bool wakeup)
{
	u32 val;
	int i, ret;

	if (qcom->is_suspended)
		return 0;

	for (i = 0; i < qcom->num_ports; i++) {
		val = readl(qcom->qscratch_base + pwr_evnt_irq_stat_reg[i]);
		if (!(val & PWR_EVNT_LPM_IN_L2_MASK))
			dev_err(qcom->dev, "port-%d HS-PHY not in L2\n", i + 1);
	}
	clk_bulk_disable_unprepare(qcom->num_clocks, qcom->clks);

	ret = dwc3_qcom_interconnect_disable(qcom);
	if (ret)
		dev_warn(qcom->dev, "failed to disable interconnect: %d\n", ret);

	/*
	 * The role is stable during suspend as role switching is done from a
	 * freezable workqueue.
	 */
	if (dwc3_qcom_is_host(qcom) && wakeup) {
		for (i = 0; i < qcom->num_ports; i++)
			qcom->ports[i].usb2_speed = dwc3_qcom_read_usb2_speed(qcom, i);
		dwc3_qcom_enable_interrupts(qcom);
	}

	qcom->is_suspended = true;

	return 0;
}

static int dwc3_qcom_resume(struct dwc3_qcom *qcom, bool wakeup)
{
	int ret;
	int i;

	if (!qcom->is_suspended)
		return 0;

	if (dwc3_qcom_is_host(qcom) && wakeup)
		dwc3_qcom_disable_interrupts(qcom);

	ret = clk_bulk_prepare_enable(qcom->num_clocks, qcom->clks);
	if (ret < 0)
		return ret;

	ret = dwc3_qcom_interconnect_enable(qcom);
	if (ret)
		dev_warn(qcom->dev, "failed to enable interconnect: %d\n", ret);

	/* Clear existing events from PHY related to L2 in/out */
	for (i = 0; i < qcom->num_ports; i++) {
		dwc3_qcom_setbits(qcom->qscratch_base,
				  pwr_evnt_irq_stat_reg[i],
				  PWR_EVNT_LPM_IN_L2_MASK | PWR_EVNT_LPM_OUT_L2_MASK);
	}

	qcom->is_suspended = false;

	return 0;
}

static irqreturn_t qcom_dwc3_resume_irq(int irq, void *data)
{
	struct dwc3_qcom *qcom = data;
	struct dwc3 *dwc = &qcom->dwc;

	/* If pm_suspended then let pm_resume take care of resuming h/w */
	if (qcom->pm_suspended)
		return IRQ_HANDLED;

	/*
	 * This is safe as role switching is done from a freezable workqueue
	 * and the wakeup interrupts are disabled as part of resume.
	 */
	if (dwc3_qcom_is_host(qcom))
		pm_runtime_resume(&dwc->xhci->dev);

	return IRQ_HANDLED;
}

static void dwc3_qcom_select_utmi_clk(struct dwc3_qcom *qcom)
{
	/* Configure dwc3 to use UTMI clock as PIPE clock not present */
	dwc3_qcom_setbits(qcom->qscratch_base, QSCRATCH_GENERAL_CFG,
			  PIPE_UTMI_CLK_DIS);

	usleep_range(100, 1000);

	dwc3_qcom_setbits(qcom->qscratch_base, QSCRATCH_GENERAL_CFG,
			  PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW);

	usleep_range(100, 1000);

	dwc3_qcom_clrbits(qcom->qscratch_base, QSCRATCH_GENERAL_CFG,
			  PIPE_UTMI_CLK_DIS);
}

static int dwc3_qcom_request_irq(struct dwc3_qcom *qcom, int irq,
				 const char *name)
{
	int ret;

	/* Keep wakeup interrupts disabled until suspend */
	ret = devm_request_threaded_irq(qcom->dev, irq, NULL,
					qcom_dwc3_resume_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					name, qcom);
	if (ret)
		dev_err(qcom->dev, "failed to request irq %s: %d\n", name, ret);

	return ret;
}

static int dwc3_qcom_setup_port_irq(struct dwc3_qcom *qcom,
				    struct platform_device *pdev,
				    int port_index, bool is_multiport)
{
	const char *irq_name;
	int irq;
	int ret;

	if (is_multiport)
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "dp_hs_phy_%d", port_index + 1);
	else
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "dp_hs_phy_irq");
	if (!irq_name)
		return -ENOMEM;

	irq = platform_get_irq_byname_optional(pdev, irq_name);
	if (irq > 0) {
		ret = dwc3_qcom_request_irq(qcom, irq, irq_name);
		if (ret)
			return ret;
		qcom->ports[port_index].dp_hs_phy_irq = irq;
	}

	if (is_multiport)
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "dm_hs_phy_%d", port_index + 1);
	else
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "dm_hs_phy_irq");
	if (!irq_name)
		return -ENOMEM;

	irq = platform_get_irq_byname_optional(pdev, irq_name);
	if (irq > 0) {
		ret = dwc3_qcom_request_irq(qcom, irq, irq_name);
		if (ret)
			return ret;
		qcom->ports[port_index].dm_hs_phy_irq = irq;
	}

	if (is_multiport)
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "ss_phy_%d", port_index + 1);
	else
		irq_name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "ss_phy_irq");
	if (!irq_name)
		return -ENOMEM;

	irq = platform_get_irq_byname_optional(pdev, irq_name);
	if (irq > 0) {
		ret = dwc3_qcom_request_irq(qcom, irq, irq_name);
		if (ret)
			return ret;
		qcom->ports[port_index].ss_phy_irq = irq;
	}

	if (is_multiport)
		return 0;

	irq = platform_get_irq_byname_optional(pdev, "qusb2_phy");
	if (irq > 0) {
		ret = dwc3_qcom_request_irq(qcom, irq, "qusb2_phy");
		if (ret)
			return ret;
		qcom->ports[port_index].qusb2_phy_irq = irq;
	}

	return 0;
}

static int dwc3_qcom_find_num_ports(struct platform_device *pdev)
{
	char irq_name[14];
	int port_num;
	int irq;

	irq = platform_get_irq_byname_optional(pdev, "dp_hs_phy_1");
	if (irq < 0)
		return 1;

	for (port_num = 2; port_num <= DWC3_QCOM_MAX_PORTS; port_num++) {
		sprintf(irq_name, "dp_hs_phy_%d", port_num);

		irq = platform_get_irq_byname_optional(pdev, irq_name);
		if (irq < 0)
			return port_num - 1;
	}

	return DWC3_QCOM_MAX_PORTS;
}

static int dwc3_qcom_setup_irq(struct dwc3_qcom *qcom, struct platform_device *pdev)
{
	bool is_multiport;
	int ret;
	int i;

	qcom->num_ports = dwc3_qcom_find_num_ports(pdev);
	is_multiport = (qcom->num_ports > 1);

	for (i = 0; i < qcom->num_ports; i++) {
		ret = dwc3_qcom_setup_port_irq(qcom, pdev, i, is_multiport);
		if (ret)
			return ret;
	}

	return 0;
}

static void dwc3_qcom_set_vbus(struct dwc3_qcom *qcom, bool on)
{
	int ret;

	if (!qcom->vbus || qcom->vbus_on == on)
		return;

	ret = on ? regulator_enable(qcom->vbus) : regulator_disable(qcom->vbus);
	if (ret)
		dev_err(qcom->dev, "failed to turn VBUS %s: %d\n",
			on ? "on" : "off", ret);
	else
		qcom->vbus_on = on;
}

static void dwc3_qcom_set_role_notifier(struct dwc3 *dwc, enum usb_role next_role)
{
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);

	if (qcom->current_role == next_role)
		return;

	/* VBUS is from here as a host: no charger, until it is off again */
	if (next_role == USB_ROLE_HOST)
		qcom->chg_host = true;
	dwc3_qcom_set_vbus(qcom, next_role == USB_ROLE_HOST);
	if (next_role != USB_ROLE_HOST)
		qcom->chg_host = false;
	if (qcom->usb_psy)
		mod_delayed_work(system_freezable_wq, &qcom->chg_work, 2 * HZ);

	if (pm_runtime_resume_and_get(qcom->dev)) {
		dev_dbg(qcom->dev, "Failed to resume device\n");
		return;
	}

	/*
	 * System sleep turns the clocks off behind the back of runtime PM,
	 * which still has the controller down as active: the wrapper is not
	 * to be touched then. dwc3_qcom_resume() sets the override for the
	 * role recorded below.
	 */
	if (qcom->is_suspended)
		goto out;

	if (qcom->current_role == USB_ROLE_DEVICE)
		dwc3_qcom_vbus_override_enable(qcom, false);
	else if (qcom->current_role != USB_ROLE_DEVICE)
		dwc3_qcom_vbus_override_enable(qcom, true);

out:
	pm_runtime_mark_last_busy(qcom->dev);
	pm_runtime_put_sync(qcom->dev);

	/*
	 * Current role changes via usb_role_switch_set_role callback protected
	 * internally by mutex lock.
	 */
	qcom->current_role = next_role;
}

static void dwc3_qcom_run_stop_notifier(struct dwc3 *dwc, bool is_on)
{
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);

	/*
	 * When autosuspend is enabled and controller goes to suspend
	 * after removing UDC from userspace, the next UDC write needs
	 * setting of QSCRATCH VBUS_VALID to "1" to generate a connect
	 * done event.
	 */
	if (!is_on)
		return;

	dwc3_qcom_vbus_override_enable(qcom, true);
	pm_runtime_mark_last_busy(qcom->dev);
}

static struct dwc3_glue_ops dwc3_qcom_glue_ops = {
	.pre_set_role	= dwc3_qcom_set_role_notifier,
	.pre_run_stop	= dwc3_qcom_run_stop_notifier,
};

/*
 * MSM8974 has no PHY driver for its USB3 core: the PHYs are set up through
 * QSCRATCH, as the downstream kernel does.
 */
static int dwc3_qcom_msm8974_phy_init(struct dwc3_qcom *qcom,
				      resource_size_t base)
{
	void __iomem *qs = qcom->qscratch_base;
	void __iomem *phycfg;
	unsigned int args[2];
	struct regmap *tcsr;
	u32 val;

	/* The HS PHY is shared with the HS core: hand it to this one */
	tcsr = syscon_regmap_lookup_by_phandle_args(qcom->dev->of_node,
						    "qcom,phy-select",
						    ARRAY_SIZE(args), args);
	if (IS_ERR(tcsr))
		return dev_err_probe(qcom->dev, PTR_ERR(tcsr),
				     "failed to get phy-select\n");
	regmap_write(tcsr, args[0], args[1]);

	/* The bootloader's charger detection may be left on the data lines */
	writel(0, qs + QSCRATCH_CHARGING_DET_CTRL);
	writel(0xfff, qs + QSCRATCH_HS_PHY_IRQ_STAT);
	writel(0, qs + QSCRATCH_ALT_INTERRUPT_EN);

	/* The SS PHY's reference clock from the pads, needed in HS mode too */
	writel(0x10210002, qs + QSCRATCH_SS_PHY_CTRL);
	msleep(30);
	writel(0x10210082, qs + QSCRATCH_SS_PHY_CTRL);
	usleep_range(2000, 2200);
	writel(0x10210002, qs + QSCRATCH_SS_PHY_CTRL);
	usleep_range(2000, 2200);
	writel(0x10210102, qs + QSCRATCH_SS_PHY_CTRL);
	writel(0x07f8164d, qs + QSCRATCH_SS_PHY_PARAM_CTRL_1);
	usleep_range(2000, 2200);

	/* HS PHY: UTMI clock on, HV interrupts clamped, retention off */
	writel(0x05220bb2, qs + QSCRATCH_HS_PHY_CTRL);
	usleep_range(2000, 2200);

	/* xHCI 1.0, DBM on, as the stock kernel leaves it */
	writel(BIT(2) | DBM_EN, qs + QSCRATCH_GENERAL_CFG);

	if (!device_property_read_u32(qcom->dev, "qcom,hsphy-init", &val)) {
		u32 reg = readl(qs + QSCRATCH_PARAMETER_OVERRIDE_X);

		reg = (reg & ~0x03ffffff) | (val & 0x03ffffff);
		writel(reg, qs + QSCRATCH_PARAMETER_OVERRIDE_X);
	}

	/* The RAMs' master clock, which clock gating would otherwise stop */
	writel(readl(qs + QSCRATCH_CGCTL) | 0x18, qs + QSCRATCH_CGCTL);

	/* Reset the HS PHY so it takes the setup, as downstream does */
	phycfg = ioremap(base + DWC3_GUSB2PHYCFG(0), 4);
	if (phycfg) {
		writel(readl(phycfg) | DWC3_GUSB2PHYCFG_PHYSOFTRST, phycfg);
		msleep(100);
		writel(readl(phycfg) & ~DWC3_GUSB2PHYCFG_PHYSOFTRST, phycfg);
		msleep(100);
		iounmap(phycfg);
	}

	qcom->no_vbus_override = true;

	return 0;
}

/*
 * Charger detection of MSM8974, as the vendor kernel does it: 2 A from a
 * charger, and after a while from what neither looks like one nor enumerates
 * the device. 500 mA from a host, more once it has: the charger takes less by
 * itself when the voltage of the port breaks down.
 */
#define CHG_CURRENT_DEFAULT		500000
#define CHG_CURRENT_HOST		1500000
#define CHG_CURRENT_MAX			2000000

#define CHG_DET_MASK			0x3f
#define CHG_DET_DCD			0x02
#define CHG_DET_PRIMARY			0x30
#define CHG_DET_SECONDARY		0x34
#define CHG_DET_OUT_VOUT		BIT(0)
#define CHG_DET_OUT_DCD			BIT(1)

static void dwc3_qcom_chg_det_set(struct dwc3_qcom *qcom, u32 val)
{
	void __iomem *reg = qcom->qscratch_base + QSCRATCH_CHARGING_DET_CTRL;

	writel((readl(reg) & ~CHG_DET_MASK) | val, reg);
	readl(reg);
}

static bool dwc3_qcom_chg_det_out(struct dwc3_qcom *qcom, u32 bit)
{
	return readl(qcom->qscratch_base + QSCRATCH_CHARGING_DET_OUTPUT) & bit;
}

static void dwc3_qcom_chg_det_reset(struct dwc3_qcom *qcom)
{
	writel(0, qcom->qscratch_base + QSCRATCH_CHARGING_DET_CTRL);
	writel(0xfff, qcom->qscratch_base + QSCRATCH_HS_PHY_IRQ_STAT);
	writel(0, qcom->qscratch_base + QSCRATCH_ALT_INTERRUPT_EN);
	readl(qcom->qscratch_base + QSCRATCH_CHARGING_DET_CTRL);
	udelay(100);
}

/* BC 1.2, on data lines without the pull-up of the device */
static enum power_supply_usb_type dwc3_qcom_chg_detect(struct dwc3_qcom *qcom)
{
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_SDP;
	int i;

	dwc3_qcom_chg_det_reset(qcom);

	/* until the data pins have contact, 600 ms at the most */
	dwc3_qcom_chg_det_set(qcom, CHG_DET_DCD);
	for (i = 0; i < 6; i++) {
		msleep(100);
		if (dwc3_qcom_chg_det_out(qcom, CHG_DET_OUT_DCD))
			break;
	}
	dwc3_qcom_chg_det_set(qcom, 0);
	usleep_range(1000, 1200);

	dwc3_qcom_chg_det_set(qcom, CHG_DET_PRIMARY);
	msleep(50);
	if (dwc3_qcom_chg_det_out(qcom, CHG_DET_OUT_VOUT)) {
		dwc3_qcom_chg_det_set(qcom, 0);
		msleep(20);
		dwc3_qcom_chg_det_set(qcom, CHG_DET_SECONDARY);
		msleep(50);
		type = dwc3_qcom_chg_det_out(qcom, CHG_DET_OUT_VOUT) ?
			POWER_SUPPLY_USB_TYPE_DCP : POWER_SUPPLY_USB_TYPE_CDP;
	}

	dwc3_qcom_chg_det_reset(qcom);
	dev_info(qcom->dev, "charger detection: %s, data contact %s\n",
		 type == POWER_SUPPLY_USB_TYPE_DCP ? "DCP" :
		 type == POWER_SUPPLY_USB_TYPE_CDP ? "CDP" : "SDP",
		 i < 6 ? "yes" : "no");

	return type;
}

static void dwc3_qcom_chg_set(struct dwc3_qcom *qcom, bool online,
			      enum power_supply_usb_type type, int current_max)
{
	qcom->chg_online = online;
	qcom->usb_type = type;
	qcom->chg_current = current_max;
	/* Android tells a charger from a host by the type of the supply */
	qcom->usb_psy_desc.type = type == POWER_SUPPLY_USB_TYPE_DCP ?
		POWER_SUPPLY_TYPE_USB_DCP :
		type == POWER_SUPPLY_USB_TYPE_CDP ?
		POWER_SUPPLY_TYPE_USB_CDP : POWER_SUPPLY_TYPE_USB;
	power_supply_changed(qcom->usb_psy);
}

static void dwc3_qcom_chg_work(struct work_struct *work)
{
	struct dwc3_qcom *qcom = container_of(work, struct dwc3_qcom,
					      chg_work.work);
	struct dwc3 *dwc = &qcom->dwc;
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_SDP;
	bool online;

	online = extcon_get_state(qcom->vbus_edev, EXTCON_USB) > 0 &&
		 !qcom->chg_host;
	if (online == qcom->chg_online)
		return;

	cancel_delayed_work_sync(&qcom->chg_check_work);
	qcom->chg_waited = false;

	if (!online) {
		dwc3_qcom_chg_set(qcom, false, POWER_SUPPLY_USB_TYPE_UNKNOWN,
				  CHG_CURRENT_DEFAULT);
		return;
	}

	/* the gadget goes away with the role, which the mutex protects */
	mutex_lock(&dwc->mutex);
	if (dwc->current_dr_role == DWC3_GCTL_PRTCAP_DEVICE && dwc->gadget &&
	    !pm_runtime_resume_and_get(qcom->dev)) {
		bool connected = dwc->gadget->connected;

		if (connected)
			usb_gadget_disconnect(dwc->gadget);
		type = dwc3_qcom_chg_detect(qcom);
		if (connected)
			usb_gadget_connect(dwc->gadget);
		pm_runtime_mark_last_busy(qcom->dev);
		pm_runtime_put_autosuspend(qcom->dev);
	}
	mutex_unlock(&dwc->mutex);

	dwc3_qcom_chg_set(qcom, true, type,
			  type == POWER_SUPPLY_USB_TYPE_SDP ?
			  CHG_CURRENT_DEFAULT : CHG_CURRENT_MAX);
	queue_delayed_work(system_freezable_wq, &qcom->chg_check_work, 3 * HZ);
}

/*
 * A host enumerates the device, whatever the detection took it for. What
 * does not is a charger that does not follow BC 1.2.
 */
static void dwc3_qcom_chg_check_work(struct work_struct *work)
{
	struct dwc3_qcom *qcom = container_of(work, struct dwc3_qcom,
					      chg_check_work.work);
	struct dwc3 *dwc = &qcom->dwc;
	bool configured;

	mutex_lock(&dwc->mutex);
	configured = dwc->current_dr_role == DWC3_GCTL_PRTCAP_DEVICE &&
		     dwc->gadget && dwc->gadget->state >= USB_STATE_CONFIGURED;
	mutex_unlock(&dwc->mutex);

	if (configured) {
		if (qcom->usb_type != POWER_SUPPLY_USB_TYPE_CDP)
			dwc3_qcom_chg_set(qcom, true, POWER_SUPPLY_USB_TYPE_SDP,
					  CHG_CURRENT_HOST);
		return;
	}

	if (qcom->usb_type == POWER_SUPPLY_USB_TYPE_SDP) {
		dwc3_qcom_chg_set(qcom, true, POWER_SUPPLY_USB_TYPE_DCP,
				  CHG_CURRENT_DEFAULT);
	} else if (qcom->chg_current != CHG_CURRENT_MAX) {
		dwc3_qcom_chg_set(qcom, true, POWER_SUPPLY_USB_TYPE_DCP,
				  CHG_CURRENT_MAX);
		qcom->chg_waited = true;
	} else if (!qcom->chg_waited) {
		return;
	}
	/* a host may only have been asleep: look for it from time to time */
	queue_delayed_work(system_freezable_wq, &qcom->chg_check_work, 30 * HZ);
}

static int dwc3_qcom_vbus_notifier(struct notifier_block *nb,
				   unsigned long state, void *data)
{
	struct dwc3_qcom *qcom = container_of(nb, struct dwc3_qcom, vbus_nb);

	/* the change may have woken the system, which is to see it handled */
	pm_wakeup_event(&qcom->usb_psy->dev, 2 * MSEC_PER_SEC);

	/* not a cable taken out when VBUS only breaks down for a moment */
	mod_delayed_work(system_freezable_wq, &qcom->chg_work,
			 state ? 0 : HZ);

	return NOTIFY_OK;
}

static int dwc3_qcom_usb_psy_get_property(struct power_supply *psy,
					  enum power_supply_property psp,
					  union power_supply_propval *val)
{
	struct dwc3_qcom *qcom = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = qcom->chg_online;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = qcom->usb_type;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = qcom->chg_current;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property dwc3_qcom_usb_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static char *dwc3_qcom_usb_psy_supplied_to[] = {
	"bq24190-charger",
	"smb347-usb",
};

/* The second extcon, if any, is the one that tells VBUS */
static int dwc3_qcom_chg_init(struct dwc3_qcom *qcom)
{
	struct power_supply_config cfg = {
		.drv_data = qcom,
		.supplied_to = dwc3_qcom_usb_psy_supplied_to,
		.num_supplicants = ARRAY_SIZE(dwc3_qcom_usb_psy_supplied_to),
	};
	int ret;

	if (!qcom->vbus_edev)
		return 0;

	qcom->chg_current = CHG_CURRENT_DEFAULT;
	qcom->usb_psy_desc = (struct power_supply_desc) {
		.name = "usb",
		.type = POWER_SUPPLY_TYPE_USB,
		.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
			     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
			     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
			     BIT(POWER_SUPPLY_USB_TYPE_DCP),
		.properties = dwc3_qcom_usb_psy_props,
		.num_properties = ARRAY_SIZE(dwc3_qcom_usb_psy_props),
		.get_property = dwc3_qcom_usb_psy_get_property,
	};
	qcom->usb_psy = power_supply_register(qcom->dev, &qcom->usb_psy_desc,
					      &cfg);
	if (IS_ERR(qcom->usb_psy))
		return PTR_ERR(qcom->usb_psy);

	INIT_DELAYED_WORK(&qcom->chg_work, dwc3_qcom_chg_work);
	INIT_DELAYED_WORK(&qcom->chg_check_work, dwc3_qcom_chg_check_work);
	qcom->vbus_nb.notifier_call = dwc3_qcom_vbus_notifier;
	ret = extcon_register_notifier(qcom->vbus_edev, EXTCON_USB,
				       &qcom->vbus_nb);
	if (ret) {
		power_supply_unregister(qcom->usb_psy);
		return ret;
	}
	queue_delayed_work(system_freezable_wq, &qcom->chg_work, 0);

	return 0;
}

static void dwc3_qcom_chg_exit(struct dwc3_qcom *qcom)
{
	if (!qcom->vbus_edev)
		return;

	extcon_unregister_notifier(qcom->vbus_edev, EXTCON_USB, &qcom->vbus_nb);
	cancel_delayed_work_sync(&qcom->chg_work);
	cancel_delayed_work_sync(&qcom->chg_check_work);
	power_supply_unregister(qcom->usb_psy);
}

static int dwc3_qcom_probe(struct platform_device *pdev)
{
	struct dwc3_probe_data	probe_data = {};
	struct device		*dev = &pdev->dev;
	struct dwc3_qcom	*qcom;
	struct resource		res;
	struct resource		*r;
	int			ret;
	bool			ignore_pipe_clk;
	bool			wakeup_source;

	qcom = devm_kzalloc_obj(&pdev->dev, *qcom);
	if (!qcom)
		return -ENOMEM;

	qcom->dev = &pdev->dev;

	qcom->resets = devm_reset_control_array_get_optional_exclusive(dev);
	if (IS_ERR(qcom->resets)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(qcom->resets),
				     "failed to get resets\n");
	}

	ret = devm_clk_bulk_get_all(&pdev->dev, &qcom->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	qcom->num_clocks = ret;

	ret = reset_control_assert(qcom->resets);
	if (ret) {
		dev_err(&pdev->dev, "failed to assert resets, err=%d\n", ret);
		return ret;
	}

	usleep_range(10, 1000);

	ret = reset_control_deassert(qcom->resets);
	if (ret) {
		dev_err(&pdev->dev, "failed to deassert resets, err=%d\n", ret);
		return ret;
	}

	ret = clk_bulk_prepare_enable(qcom->num_clocks, qcom->clks);
	if (ret < 0)
		return ret;

	r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!r) {
		ret = -EINVAL;
		goto clk_disable;
	}
	res = *r;
	res.end = res.start + SDM845_QSCRATCH_BASE_OFFSET;

	qcom->qscratch_base = devm_ioremap(dev, res.end, SDM845_QSCRATCH_SIZE);
	if (!qcom->qscratch_base) {
		dev_err(dev, "failed to map qscratch region\n");
		ret = -ENOMEM;
		goto clk_disable;
	}

	if (of_device_is_compatible(dev->of_node, "qcom,msm8974-dwc3")) {
		ret = dwc3_qcom_msm8974_phy_init(qcom, r->start);
		if (ret)
			goto clk_disable;
	}

	ret = dwc3_qcom_setup_irq(qcom, pdev);
	if (ret) {
		dev_err(dev, "failed to setup IRQs, err=%d\n", ret);
		goto clk_disable;
	}

	/*
	 * Disable pipe_clk requirement if specified. Used when dwc3
	 * operates without SSPHY and only HS/FS/LS modes are supported.
	 */
	ignore_pipe_clk = device_property_read_bool(dev,
				"qcom,select-utmi-as-pipe-clk");
	if (ignore_pipe_clk)
		dwc3_qcom_select_utmi_clk(qcom);

	qcom->mode = usb_get_dr_mode(dev);

	if (qcom->mode == USB_DR_MODE_HOST) {
		qcom->current_role = USB_ROLE_HOST;
	} else if (qcom->mode == USB_DR_MODE_PERIPHERAL) {
		qcom->current_role = USB_ROLE_DEVICE;
		dwc3_qcom_vbus_override_enable(qcom, true);
	} else {
		if ((device_property_read_bool(dev, "usb-role-switch")) &&
		    (usb_get_role_switch_default_mode(dev) == USB_DR_MODE_HOST))
			qcom->current_role = USB_ROLE_HOST;
		else
			qcom->current_role = USB_ROLE_DEVICE;
	}

	qcom->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(qcom->vbus)) {
		ret = PTR_ERR(qcom->vbus);
		if (ret != -ENODEV) {
			dev_err_probe(dev, ret, "failed to get VBUS\n");
			goto clk_disable;
		}
		qcom->vbus = NULL;
	}

	if (of_count_phandle_with_args(dev->of_node, "extcon", NULL) > 1) {
		qcom->vbus_edev = extcon_get_edev_by_phandle(dev, 1);
		if (IS_ERR(qcom->vbus_edev)) {
			ret = dev_err_probe(dev, PTR_ERR(qcom->vbus_edev),
					    "failed to get the VBUS extcon\n");
			goto clk_disable;
		}
	}

	qcom->dwc.glue_ops = &dwc3_qcom_glue_ops;

	qcom->dwc.dev = dev;
	probe_data.dwc = &qcom->dwc;
	probe_data.res = &res;
	probe_data.ignore_clocks_and_resets = true;
	probe_data.properties = DWC3_DEFAULT_PROPERTIES;
	ret = dwc3_core_probe(&probe_data);
	if (ret)  {
		ret = dev_err_probe(dev, ret, "failed to register DWC3 Core\n");
		goto clk_disable;
	}

	ret = dwc3_qcom_interconnect_init(qcom);
	if (ret)
		goto remove_core;

	wakeup_source = of_property_read_bool(dev->of_node, "wakeup-source");
	device_init_wakeup(&pdev->dev, wakeup_source);

	qcom->is_suspended = false;

	ret = dwc3_qcom_chg_init(qcom);
	if (ret) {
		dev_err_probe(dev, ret, "failed to set up the charger detection\n");
		goto interconnect_exit;
	}

	return 0;

interconnect_exit:
	dwc3_qcom_interconnect_exit(qcom);
remove_core:
	dwc3_core_remove(&qcom->dwc);
clk_disable:
	clk_bulk_disable_unprepare(qcom->num_clocks, qcom->clks);

	return ret;
}

static void dwc3_qcom_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);

	if (pm_runtime_resume_and_get(qcom->dev) < 0)
		return;

	dwc3_qcom_chg_exit(qcom);
	dwc3_core_remove(&qcom->dwc);
	dwc3_qcom_set_vbus(qcom, false);
	clk_bulk_disable_unprepare(qcom->num_clocks, qcom->clks);
	dwc3_qcom_interconnect_exit(qcom);

	pm_runtime_put_noidle(qcom->dev);
}

static int dwc3_qcom_pm_suspend(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);
	bool wakeup = device_may_wakeup(dev);
	int ret;

	ret = dwc3_pm_suspend(&qcom->dwc);
	if (ret)
		return ret;

	ret = dwc3_qcom_suspend(qcom, wakeup);
	if (ret)
		return ret;

	qcom->pm_suspended = true;

	return 0;
}

static int dwc3_qcom_pm_resume(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);
	bool wakeup = device_may_wakeup(dev);
	int ret;

	ret = dwc3_qcom_resume(qcom, wakeup);
	if (ret)
		return ret;

	qcom->pm_suspended = false;

	ret = dwc3_pm_resume(&qcom->dwc);
	if (ret)
		return ret;

	return 0;
}

static void dwc3_qcom_complete(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);

	dwc3_pm_complete(dwc);
}

static int dwc3_qcom_prepare(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);

	return dwc3_pm_prepare(dwc);
}

static int dwc3_qcom_runtime_suspend(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);
	int ret;

	ret = dwc3_runtime_suspend(&qcom->dwc);
	if (ret)
		return ret;

	return dwc3_qcom_suspend(qcom, true);
}

static int dwc3_qcom_runtime_resume(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_qcom *qcom = to_dwc3_qcom(dwc);
	int ret;

	ret = dwc3_qcom_resume(qcom, true);
	if (ret)
		return ret;

	return dwc3_runtime_resume(&qcom->dwc);
}

static int dwc3_qcom_runtime_idle(struct device *dev)
{
	return dwc3_runtime_idle(dev_get_drvdata(dev));
}

static const struct dev_pm_ops dwc3_qcom_dev_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(dwc3_qcom_pm_suspend, dwc3_qcom_pm_resume)
	RUNTIME_PM_OPS(dwc3_qcom_runtime_suspend, dwc3_qcom_runtime_resume,
			   dwc3_qcom_runtime_idle)
	.complete = pm_sleep_ptr(dwc3_qcom_complete),
	.prepare = pm_sleep_ptr(dwc3_qcom_prepare),
};

static const struct of_device_id dwc3_qcom_of_match[] = {
	{ .compatible = "qcom,snps-dwc3" },
	{ }
};
MODULE_DEVICE_TABLE(of, dwc3_qcom_of_match);

static struct platform_driver dwc3_qcom_driver = {
	.probe		= dwc3_qcom_probe,
	.remove		= dwc3_qcom_remove,
	.shutdown	= dwc3_qcom_remove,
	.driver		= {
		.name	= "dwc3-qcom",
		.pm	= pm_ptr(&dwc3_qcom_dev_pm_ops),
		.of_match_table	= dwc3_qcom_of_match,
	},
};

module_platform_driver(dwc3_qcom_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("DesignWare DWC3 QCOM Glue Driver");

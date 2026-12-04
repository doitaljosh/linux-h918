// SPDX-License-Identifier: GPL-2.0-only
/* H918 IPA resource, identification and DMA transport bring-up. */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>

#define H918_IPA_RATE 200000000UL
#define H918_IPA_AVG_BW 80000U
#define H918_IPA_PEAK_BW 640000U

/* LG downstream ipa_v2/ipa_reg.h and ipa_ram_mmap.h. */
#define IPA25_COMP_HW_VERSION 0x30
#define IPA25_VERSION 0x34
#define IPA25_COMP_CFG 0x38
#define IPA25_SHARED_MEM_SIZE 0x50
#define IPA25_REQUIRED_SRAM 0x1fc0

/* OEM msm_sps_4k layout: sps/bam.c, EE0 only. */
#define IPA25_BAM_REVISION 0x1000
#define IPA25_BAM_NUM_PIPES 0x1008
#define IPA25_BAM_CTRL 0x0
#define IPA25_BAM_EE0_IRQ_MASK 0x3004
#define IPA25_BAM_EE0_PIPE_ATTR 0x300c
#define IPA25_BAM_AP_PIPES 0x3c /* OEM AP endpoints 2-5 */

static bool vote;
module_param(vote, bool, 0400);
MODULE_PARM_DESC(vote, "Explicitly test temporary clock and interconnect votes");

static bool identify;
module_param(identify, bool, 0400);
MODULE_PARM_DESC(identify, "Read IPA identification registers (requires vote=1)");

static bool bam;
module_param(bam, bool, 0400);
MODULE_PARM_DESC(bam, "Read IPA BAM identification and EE0 attributes (requires vote=1 identify=1)");

/* Private copy of the upstream message codec; ipa.ko does not export it. */
#include "ipa_qmi_msg.c"
#include "h918_ipa25_transport.h"

static bool transport;
module_param(transport, bool, 0400);
MODULE_PARM_DESC(transport, "Claim AP DMA channels and exercise the immediate command transport");

static bool prepare_core;
module_param(prepare_core, bool, 0400);
MODULE_PARM_DESC(prepare_core, "Temporary core enable/BCR, only with MPSS offline (requires transport)");

static bool write_test;
module_param(write_test, bool, 0400);
MODULE_PARM_DESC(write_test, "Test DMA write and restore 32 bytes of AP context (requires offline MPSS and prepare_core)");

static bool init_tables;
module_param(init_tables, bool, 0400);
MODULE_PARM_DESC(init_tables, "Offline OEM table initialization and restore (requires prepare_core)");

static bool packet_test;
module_param(packet_test, bool, 0400);
MODULE_PARM_DESC(packet_test, "Offline AP packet DMA loopback (requires init_tables)");

static bool live;
module_param(live, bool, 0400);
MODULE_PARM_DESC(live, "Experimental persistent QMI and MAP datapath; MPSS offline, reboot to unload");

static int h918_bam_identify(struct device *dev, void __iomem *base)
{
	u32 rev, raw_pipes, ctrl, attr, irq_mask, pipes, ees;

	dev_info(dev, "IPA03C: reading 4K-layout BAM identification at 0x684000\n");
	rev = readl(base + IPA25_BAM_REVISION);
	raw_pipes = readl(base + IPA25_BAM_NUM_PIPES);
	dev_info(dev, "IPA03C: BAM_REVISION=0x%08x BAM_NUM_PIPES=0x%08x\n",
		 rev, raw_pipes);
	pipes = raw_pipes & 0xff;
	ees = (rev >> 8) & 0xf;
	if (rev == U32_MAX || raw_pipes == U32_MAX || !(rev & 0xff) ||
	    !ees || pipes < 6 || pipes > 31)
		return dev_err_probe(dev, -EIO, "IPA03C invalid BAM identification\n");

	dev_info(dev, "IPA03C: revision=0x%02x pipes=%u execution-environments=%u secured=%u command-descriptors=%u address-width-field=%u\n",
		 rev & 0xff, pipes, ees, !!(rev & BIT(16)),
		 !!(rev & BIT(23)), (raw_pipes >> 14) & 3);
	ctrl = readl(base + IPA25_BAM_CTRL);
	attr = readl(base + IPA25_BAM_EE0_PIPE_ATTR);
	irq_mask = readl(base + IPA25_BAM_EE0_IRQ_MASK);
	dev_info(dev, "IPA03C: BAM_CTRL=0x%08x EE0_PIPE_ATTR=0x%08x EE0_IRQ_MASK=0x%08x\n",
		 ctrl, attr, irq_mask);
	if (ctrl == U32_MAX || attr == U32_MAX || irq_mask == U32_MAX)
		return dev_err_probe(dev, -EIO, "IPA03C invalid BAM control/EE0 readback\n");
	dev_info(dev, "IPA03C: global-enable=%u EE0-enable=%u EE0-pipes=0x%08x AP-expected=0x%08x AP-visible=0x%08x\n",
		 !!(ctrl & BIT(1)), !!(attr & BIT(31)), attr & 0x7fffffff,
		 IPA25_BAM_AP_PIPES, attr & IPA25_BAM_AP_PIPES);
	if ((attr & IPA25_BAM_AP_PIPES) != IPA25_BAM_AP_PIPES)
		dev_warn(dev, "IPA03C: not all OEM AP endpoint bits visible; do not assume pipe ownership\n");
	dev_info(dev, "IPA03C: PASS BAM identification readable; no register writes or pipe access\n");
	return 0;
}

static int h918_ipa_identify(struct device *dev, void __iomem *base)
{
	u32 hw, version, cfg, shared, total, restricted;

	dev_info(dev, "IPA03B: reading IPA core identification at 0x6c0000\n");
	hw = readl(base + IPA25_COMP_HW_VERSION);
	version = readl(base + IPA25_VERSION);
	cfg = readl(base + IPA25_COMP_CFG);
	shared = readl(base + IPA25_SHARED_MEM_SIZE);
	dev_info(dev, "IPA03B: COMP_HW_VERSION=0x%08x IPA_VERSION=0x%08x COMP_CFG=0x%08x SHARED_MEM_SIZE=0x%08x\n",
		 hw, version, cfg, shared);
	/* The OEM tests IPA_VERSION for nonzero after initialization.
	 * We intentionally do not reset or enable the component here.
	 */
	if (!version || version == U32_MAX || hw == U32_MAX ||
	    cfg == U32_MAX || shared == U32_MAX)
		return dev_err_probe(dev, -EIO, "IPA03B invalid identification readback\n");

	restricted = shared >> 16;
	total = shared & 0xffff;
	if (restricted > total || total - restricted < IPA25_REQUIRED_SRAM) {
		dev_err(dev, "IPA03B: SRAM total=%u restricted=%u required=%u; insufficient or invalid\n",
			total, restricted, IPA25_REQUIRED_SRAM);
		return -ERANGE;
	}
	dev_info(dev, "IPA03B: SRAM total=%u restricted=%u usable=%u required=%u\n",
		 total, restricted, total - restricted, IPA25_REQUIRED_SRAM);
	dev_info(dev, "IPA03B: PASS readable identification and sufficient SRAM; no register writes\n");
	return 0;
}

static int h918_ipa_diag_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct icc_path *memory, *imem;
	struct resource *res;
	void __iomem *id_base = NULL, *bam_base = NULL;
	struct clk *core;
	unsigned long old_rate, rate;
	int ret, cleanup;
	bool keep = false;

	if (!of_machine_is_compatible("lg,h918"))
		return -ENODEV;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x6c0000 || resource_size(res) != 0xeffc)
		return dev_err_probe(dev, -EINVAL, "unexpected IPA core resource\n");

	if (live && (!init_tables || !prepare_core || !transport || !bam || !identify || !vote || write_test || packet_test))
		return -EINVAL;
	if (packet_test && !init_tables)
		return -EINVAL;
	if ((write_test || init_tables) && !prepare_core)
		return -EINVAL;
	if (prepare_core && !transport)
		return -EINVAL;
	if (transport && (!bam || !identify || !vote))
		return dev_err_probe(dev, -EINVAL, "transport requires vote=1 identify=1 bam=1\n");
	if (bam && (!identify || !vote))
		return dev_err_probe(dev, -EINVAL, "bam requires vote=1 identify=1\n");
	if (identify && !vote)
		return dev_err_probe(dev, -EINVAL, "identify requires vote=1\n");
	if (identify) {
		id_base = devm_ioremap_resource(dev, res);
		if (IS_ERR(id_base))
			return dev_err_probe(dev, PTR_ERR(id_base), "IPA core mapping\n");
	}
	if (bam) {
		/* Only read identification while the child is not populated. */
		bam_base = devm_ioremap(dev, 0x684000, IPA25_BAM_EE0_PIPE_ATTR + 4);
		if (!bam_base)
			return -ENOMEM;
	}

	core = devm_clk_get(dev, "core");
	if (IS_ERR(core))
		return dev_err_probe(dev, PTR_ERR(core), "IPA core clock lookup\n");

	memory = devm_of_icc_get(dev, "memory");
	if (IS_ERR(memory))
		return dev_err_probe(dev, PTR_ERR(memory), "IPA DDR path lookup\n");
	imem = devm_of_icc_get(dev, "imem");
	if (IS_ERR(imem))
		return dev_err_probe(dev, PTR_ERR(imem), "IPA IMEM path lookup\n");
	if (!memory || !imem)
		return dev_err_probe(dev, -ENODEV, "missing IPA interconnect path\n");

	old_rate = clk_get_rate(core);
	dev_info(dev, "IPA03A: resource %pR, RPM clock reported %lu Hz, DDR and IMEM paths resolved\n",
		 res, old_rate);
	if (!vote) {
		dev_info(dev, "IPA03A: PASS resource lookup only; no votes or MMIO\n");
		return 0;
	}

	/* Do not enable a clock at an unexpected cached/default rate. */
	if (!old_rate)
		return dev_err_probe(dev, -EINVAL, "invalid initial clock rate\n");
	ret = clk_rate_exclusive_get(core);
	if (ret)
		return dev_err_probe(dev, ret, "IPA clock exclusivity\n");
	ret = clk_set_rate(core, H918_IPA_RATE);
	if (ret)
		goto put_rate;
	rate = clk_get_rate(core);
	if (rate != H918_IPA_RATE) {
		dev_err(dev, "IPA03A: requested %lu Hz, provider reports %lu Hz; refusing enable\n",
			H918_IPA_RATE, rate);
		ret = -ERANGE;
		goto restore_rate;
	}

	ret = icc_set_bw(memory, H918_IPA_AVG_BW, H918_IPA_PEAK_BW);
	if (ret)
		goto clear_memory;
	ret = icc_set_bw(imem, H918_IPA_AVG_BW, H918_IPA_PEAK_BW);
	if (ret)
		goto clear_imem;
	ret = clk_prepare_enable(core);
	if (ret)
		goto clear_imem;
	dev_info(dev, "IPA03A: clock enable and bandwidth votes accepted; reported %lu Hz\n",
		 clk_get_rate(core));
	msleep(250);
	if (identify)
		ret = h918_ipa_identify(dev, id_base);
	if (!ret && bam)
		ret = h918_bam_identify(dev, bam_base);
	if (!ret && transport)
		ret = ipa25_transport_test(dev, id_base, prepare_core, write_test,
					   init_tables, packet_test, live, &keep);
	if (keep) {
		/* A live modem may retain DMA addresses indefinitely. Pin this
		 * bring-up driver until reboot; retain power and child provider.
		 */
		__module_get(THIS_MODULE);
		return 0;
	}
	clk_disable_unprepare(core);

clear_imem:
	cleanup = icc_set_bw(imem, 0, 0);
	if (cleanup) {
		dev_err(dev, "IPA03A: IMEM vote release failed: %d\n", cleanup);
		if (!ret)
			ret = cleanup;
	}
clear_memory:
	cleanup = icc_set_bw(memory, 0, 0);
	if (cleanup) {
		dev_err(dev, "IPA03A: DDR vote release failed: %d\n", cleanup);
		if (!ret)
			ret = cleanup;
	}
restore_rate:
	cleanup = clk_set_rate(core, old_rate);
	if (cleanup) {
		dev_err(dev, "IPA03A: clock rate restoration failed: %d\n", cleanup);
		if (!ret)
			ret = cleanup;
	}
put_rate:
	clk_rate_exclusive_put(core);
	if (ret)
		return dev_err_probe(dev, ret, "IPA03A vote test failed\n");
	dev_info(dev, "IPA03A: PASS temporary votes accepted and released; %s\n",
		 transport ? "transport test (see IPA04 results)" :
		 identify ? "read-only MMIO" : "no MMIO");
	return 0;
}

/* Match the established IPA sysfs ABI consumed by ModemManager's DPM code.
 * Endpoint numbers are from the AP perspective (WAN TX 4, WAN RX 5).
 * Do not advertise MAPv4/v5 checksum offload: this backend uses plain MAP.
 */
static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "2.5\n");
}
static DEVICE_ATTR_RO(version);

static ssize_t tx_endpoint_id_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "4\n");
}
static DEVICE_ATTR_RO(tx_endpoint_id);

static ssize_t rx_endpoint_id_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "5\n");
}
static DEVICE_ATTR_RO(rx_endpoint_id);

static struct device_attribute dev_attr_modem_tx = __ATTR(modem_tx, 0444,
							   tx_endpoint_id_show, NULL);
static struct device_attribute dev_attr_modem_rx = __ATTR(modem_rx, 0444,
							   rx_endpoint_id_show, NULL);

static struct attribute *h918_ipa_version_attrs[] = {
	&dev_attr_version.attr, NULL,
};
static const struct attribute_group h918_ipa_version_group = {
	.attrs = h918_ipa_version_attrs,
};
static struct attribute *h918_ipa_modem_attrs[] = {
	&dev_attr_tx_endpoint_id.attr, &dev_attr_rx_endpoint_id.attr, NULL,
};
static const struct attribute_group h918_ipa_modem_group = {
	.name = "modem", .attrs = h918_ipa_modem_attrs,
};
static struct attribute *h918_ipa_endpoint_attrs[] = {
	&dev_attr_modem_tx.attr, &dev_attr_modem_rx.attr, NULL,
};
static const struct attribute_group h918_ipa_endpoint_group = {
	.name = "endpoint_id", .attrs = h918_ipa_endpoint_attrs,
};
static const struct attribute_group *h918_ipa_groups[] = {
	&h918_ipa_version_group, &h918_ipa_modem_group,
	&h918_ipa_endpoint_group, NULL,
};

static const struct of_device_id h918_ipa_diag_match[] = {
	{ .compatible = "lge,h918-ipa-diagnostic" },
	{ }
};
/* Intentionally omit MODULE_DEVICE_TABLE: no automatic loading. */
static struct platform_driver h918_ipa_diag_driver = {
	.driver = {
		.name = "ipa",
		.dev_groups = h918_ipa_groups,
		.of_match_table = h918_ipa_diag_match,
		.suppress_bind_attrs = true,
	},
};

static int __init h918_ipa_diag_init(void)
{
	return platform_driver_probe(&h918_ipa_diag_driver, h918_ipa_diag_probe);
}
module_init(h918_ipa_diag_init);

static void __exit h918_ipa_diag_exit(void)
{
	platform_driver_unregister(&h918_ipa_diag_driver);
}
module_exit(h918_ipa_diag_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("LG H918 IPA 2.5 resource and identification diagnostic");

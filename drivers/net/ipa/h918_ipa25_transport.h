/* SPDX-License-Identifier: GPL-2.0-only */
/* H918 IPA v2.5 DMAengine transport; deliberately not a GSI client. */
#ifndef H918_IPA25_TRANSPORT_H
#define H918_IPA25_TRANSPORT_H

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/of_dma.h>
#include <linux/of_platform.h>
#include <linux/remoteproc.h>
#include <linux/scatterlist.h>

#define IPA25_SRAM_DIRECT	0x5000
#define IPA25_COMP_ENABLE	BIT(0)
#define IPA25_BCR		0x5b0
#define IPA25_BCR_VALUE		0x001fff7f
#define IPA25_DMA_SHARED_MEM	19
#define IPA25_DMA_FROM_IPA	BIT(16)
#define IPA25_DMA_SKIP_CLEAR	BIT(17)
#define IPA25_AP_CTX_OFFSET	0x0710
#define IPA25_TEST_BYTES	32

/* OEM ipa_hw_defs.h: size/opcode are separate.  The command contains
 * a 32-bit system address. The BAM descriptor's length contains 19,
 * NOT sizeof(struct ipa25_mem_cmd).
 */
struct ipa25_mem_cmd {
	__le32 size;
	__le32 system_addr;
	__le32 local_flags;
	__le32 reserved;
};

struct ipa25_dma_buffer {
	struct ipa25_mem_cmd cmd;
	__le32 data[IPA25_TEST_BYTES / sizeof(__le32)];
};

struct ipa25_completion {
	struct completion done;
	enum dmaengine_tx_result result;
	u32 residue;
};

static void ipa25_complete(void *arg, const struct dmaengine_result *result)
{
	struct ipa25_completion *c = arg;

	c->result = result ? result->result : DMA_TRANS_ABORTED;
	c->residue = result ? result->residue : 0;
	complete(&c->done);
}

/* Common immediate command submission for future header/filter/route setup.
 * payload is already allocated/mapped by the caller on the BAM DMA device.
 */
static int ipa25_submit_command(struct device *dev, struct dma_chan *chan,
				dma_addr_t payload, u16 opcode, bool *uncertain)
{
	struct dma_async_tx_descriptor *tx;
	struct ipa25_completion c;
	struct scatterlist sg;
	dma_cookie_t cookie;
	int ret;

	*uncertain = false;
	if (upper_32_bits(payload) || !opcode || opcode > 20)
		return -EINVAL;
	init_completion(&c.done);
	c.result = DMA_TRANS_ABORTED;
	c.residue = 0;
	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = payload;
	sg_dma_len(&sg) = opcode;
	tx = dmaengine_prep_slave_sg(chan, &sg, 1, DMA_MEM_TO_DEV,
				    DMA_PREP_IMM_CMD | DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!tx)
		return -EIO;
	tx->callback_result = ipa25_complete;
	tx->callback_param = &c;
	cookie = dmaengine_submit(tx);
	ret = dma_submit_error(cookie);
	if (ret)
		return ret;
	dma_wmb();
	dma_async_issue_pending(chan);
	if (!wait_for_completion_timeout(&c.done, msecs_to_jiffies(2000))) {
		*uncertain = true;
		ret = dmaengine_terminate_sync(chan);
		dev_err(dev, "IPA04: command %u timed out; terminate=%d; reboot before retry\n",
			opcode, ret);
		return -ETIMEDOUT;
	}
	dmaengine_synchronize(chan);
	if (c.result != DMA_TRANS_NOERROR || c.residue) {
		*uncertain = true;
		dev_err(dev, "IPA04: command %u result=%d residue=%u\n",
			opcode, c.result, c.residue);
		return -EIO;
	}
	dev_info(dev, "IPA04: command opcode %u completed\n", opcode);
	return 0;
}

/* Verify command completion independently of the BAM IRQ. Allow a small
 * interval for IPA's internal command pipeline to finish the memory access.
 */
static bool ipa25_sram_equals(void __iomem *core, const u32 *expected)
{
	unsigned int i;

	for (i = 0; i < IPA25_TEST_BYTES / sizeof(u32); i++)
		if (readl(core + IPA25_SRAM_DIRECT + IPA25_AP_CTX_OFFSET + 4 * i) != expected[i])
			return false;
	return true;
}

static int ipa25_mem_command(struct device *dev, struct dma_chan *cmd,
			     struct ipa25_dma_buffer *buf, dma_addr_t phys,
			     bool from_ipa, bool *uncertain)
{
	dma_addr_t out = phys + offsetof(struct ipa25_dma_buffer, data);

	buf->cmd.size = cpu_to_le32(IPA25_TEST_BYTES << 16);
	buf->cmd.system_addr = cpu_to_le32(lower_32_bits(out));
	buf->cmd.local_flags = cpu_to_le32(IPA25_AP_CTX_OFFSET |
					 IPA25_DMA_SKIP_CLEAR |
					 (from_ipa ? IPA25_DMA_FROM_IPA : 0));
	return ipa25_submit_command(dev, cmd, phys, IPA25_DMA_SHARED_MEM, uncertain);
}

/* Real SRAM <-> system RAM transfers through the AP command pipe.
 * No global table writes. The optional write test is limited to 32 bytes
 * in the OEM AP processing context, only with MPSS held offline. Restore
 * the original bytes and verify by MMIO before returning success.
 * On uncertain completion intentionally retain the coherent allocation
 * until reboot (hardware might still own it).
 */
static int ipa25_test_sram(struct device *dev, void __iomem *core,
			   struct dma_chan *cmd, bool write_test)
{
	struct device *dma_dev = dmaengine_get_dma_device(cmd);
	struct ipa25_dma_buffer *buf;
	dma_addr_t phys, out;
	u32 before[IPA25_TEST_BYTES / sizeof(u32)], pattern[ARRAY_SIZE(before)], shared;
	bool uncertain, equal = false;
	unsigned int i, n;
	int ret;

	static_assert(sizeof(struct ipa25_mem_cmd) == 16);
	shared = readl(core + IPA25_SHARED_MEM_SIZE);
	if (shared != 0x2000)
		return dev_err_probe(dev, -ERANGE, "IPA04: unexpected SRAM size/restriction\n");
	for (i = 0; i < ARRAY_SIZE(before); i++) {
		before[i] = readl(core + IPA25_SRAM_DIRECT + IPA25_AP_CTX_OFFSET + 4 * i);
		pattern[i] = ~before[i];
	}
	buf = dma_alloc_coherent(dma_dev, sizeof(*buf), &phys, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	out = phys + offsetof(struct ipa25_dma_buffer, data);
	if (upper_32_bits(phys) || upper_32_bits(out + IPA25_TEST_BYTES - 1)) {
		ret = -ERANGE;
		goto free;
	}
	memset(buf, 0, sizeof(*buf));
	for (i = 0; i < ARRAY_SIZE(before); i++)
		buf->data[i] = cpu_to_le32(pattern[i]);
	dev_info(dev, "IPA04: SRAM read command, bytes=%u offset=%#x\n",
		 IPA25_TEST_BYTES, IPA25_AP_CTX_OFFSET);
	ret = ipa25_mem_command(dev, cmd, buf, phys, true, &uncertain);
	if (uncertain)
		goto retain;
	if (ret)
		goto free;
	for (n = 0; n < 50; n++) {
		dma_rmb();
		equal = true;
		for (i = 0; i < ARRAY_SIZE(before); i++)
			if (le32_to_cpu(READ_ONCE(buf->data[i])) != before[i])
				equal = false;
		if (equal)
			break;
		usleep_range(1000, 2000);
	}
	if (!equal || !ipa25_sram_equals(core, before)) {
		dev_err(dev, "IPA04: SRAM read mismatch (first word before=%08x dma=%08x)\n",
			before[0], le32_to_cpu(buf->data[0]));
		ret = -EIO;
		goto retain;
	}
	dev_info(dev, "IPA04: PASS %u DMA bytes equal independent SRAM MMIO reads\n",
		 IPA25_TEST_BYTES);
	if (!write_test)
		goto free;

	/* The caller holds MPSS offline and there is no network interface.
	 * Use AP context only; no canary, modem, or uC memory is modified.
	 */
	for (i = 0; i < ARRAY_SIZE(pattern); i++)
		buf->data[i] = cpu_to_le32(pattern[i]);
	ret = ipa25_mem_command(dev, cmd, buf, phys, false, &uncertain);
	if (ret) {
		dev_err(dev, "IPA04: write test failed; AP context might be changed\n");
		goto retain;
	}
	for (n = 0; n < 50; n++) {
		if (ipa25_sram_equals(core, pattern))
			break;
		usleep_range(1000, 2000);
	}
	equal = n != 50;
	if (!equal) {
		/* Don't reuse a payload that IPA might still be reading. */
		dev_err(dev, "IPA04: write verification timed out; AP context might be changed\n");
		ret = -EIO;
		goto retain;
	}
	for (i = 0; i < ARRAY_SIZE(before); i++)
		buf->data[i] = cpu_to_le32(before[i]);
	ret = ipa25_mem_command(dev, cmd, buf, phys, false, &uncertain);
	if (ret) {
		dev_err(dev, "IPA04: restore command failed; AP context might be changed\n");
		goto retain;
	}
	for (n = 0; n < 50; n++) {
		if (ipa25_sram_equals(core, before))
			break;
		usleep_range(1000, 2000);
	}
	if (n == 50) {
		dev_err(dev, "IPA04: restore did not match original SRAM; reboot required\n");
		ret = -EIO;
		goto retain;
	}
	dev_info(dev, "IPA04: PASS SRAM write, MMIO verification and original contents restored\n");
free:
	dma_free_coherent(dma_dev, sizeof(*buf), buf, phys);
	return ret;
retain:
	dev_err(dev, "IPA04: retaining uncertain DMA buffer; reboot before retry or MPSS startup\n");
	return ret;
}

#include "h918_ipa25_init.h"
#include "h918_ipa25_live.h"

/* Create the remote-controlled DMA controller only after parent votes are
 * live. Request all four AP channels; only the command pipe is programmed
 * in this test. A future packet path can reuse these exact channel names.
 */
static int ipa25_transport_test(struct device *dev, void __iomem *core,
				bool prepare_core, bool write_test,
				bool init_tables, bool packet_test, bool live, bool *keep)
{
	static const char * const names[] = { "lan-rx", "cmd-tx", "wan-tx", "wan-rx" };
	struct dma_chan *chans[ARRAY_SIZE(names)] = {};
	struct device_node *endpoints;
	struct rproc *mpss = NULL;
	u32 cfg, bcr = 0, phandle;
	unsigned int i;
	int ret;
	bool changed = false;

	cfg = readl(core + IPA25_COMP_CFG);
	if (cfg == U32_MAX)
		return -EIO;
	if (!(cfg & IPA25_COMP_ENABLE) && !prepare_core)
		dev_warn(dev, "IPA04: IPA core enable bit clear; channel allocation only, use prepare_core=1 with MPSS offline\n");
	if (prepare_core) {
		/* Prevent MPSS startup/shutdown racing global IPA configuration. */
		ret = of_property_read_u32(dev->of_node, "lge,mpss", &phandle);
		if (ret)
			return ret;
		mpss = rproc_get_by_phandle(phandle);
		if (IS_ERR_OR_NULL(mpss))
			return mpss ? PTR_ERR(mpss) : -ENODEV;
		mutex_lock(&mpss->lock);
		if (mpss->state != RPROC_OFFLINE) {
			ret = dev_err_probe(dev, -EBUSY, "IPA04: prepare_core requires registered, offline MPSS\n");
			goto unlock;
		}
	}
	endpoints = of_get_child_by_name(dev->of_node, "dma-endpoints");
	if (!endpoints) {
		ret = -ENODEV;
		goto unlock;
	}
	ret = of_platform_populate(dev->of_node, NULL, NULL, dev);
	if (ret)
		goto depopulate;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		chans[i] = of_dma_request_slave_channel(endpoints, names[i]);
		if (IS_ERR(chans[i])) {
			ret = PTR_ERR(chans[i]);
			chans[i] = NULL;
			dev_err(dev, "IPA04: request %s failed: %d\n", names[i], ret);
			goto release;
		}
		dev_info(dev, "IPA04: DMAengine channel %s acquired\n", names[i]);
	}
	dev_info(dev, "IPA04: PASS all four AP DMAengine channels acquired\n");
	if (!(cfg & IPA25_COMP_ENABLE) && !prepare_core) {
		ret = 0;
		goto release;
	}
	if (prepare_core) {
		bcr = readl(core + IPA25_BCR);
		if (bcr == U32_MAX) {
			ret = -EIO;
			goto release;
		}
		/* OEM values, without the OEM global reset. Only while MPSS offline. */
		writel(cfg | IPA25_COMP_ENABLE, core + IPA25_COMP_CFG);
		writel(IPA25_BCR_VALUE, core + IPA25_BCR);
		changed = true;
		if (!(readl(core + IPA25_COMP_CFG) & IPA25_COMP_ENABLE) ||
		    readl(core + IPA25_BCR) != IPA25_BCR_VALUE) {
			ret = -EIO;
			goto release;
		}
		dev_info(dev, "IPA04: temporary OEM core enable/BCR accepted (no global reset)\n");
	}
	if (live) {
		/* Keep even partially initialized state resident; QMI must not
		 * run if the preparation fails. Reboot before retrying.
		 */
		ret = ipa25_live_prepare(dev, core, chans);
		*keep = true;
		if (ret)
			dev_err(dev, "IPA06: persistent preparation error=%d; NOT ARMED; reboot before MPSS startup\n", ret);
		of_node_put(endpoints);
		ret = 0;
		goto unlock;
	}
	ret = ipa25_test_sram(dev, core, chans[1], write_test);
	if (!ret && init_tables)
		ret = ipa25_offline_init(dev, core, chans, packet_test);
release:
	/* On a failed transaction, terminate_sync already reset the command
	 * pipe. Release all channel references before removing the provider.
	 */
	for (i = ARRAY_SIZE(names); i > 0; i--)
		if (chans[i - 1])
			dma_release_channel(chans[i - 1]);
	if (changed) {
		writel(bcr, core + IPA25_BCR);
		writel(cfg, core + IPA25_COMP_CFG);
		if (readl(core + IPA25_COMP_CFG) != cfg || readl(core + IPA25_BCR) != bcr) {
			dev_err(dev, "IPA04: failed to restore core registers; reboot required\n");
			ret = -EIO;
		}
	}
depopulate:
	of_platform_depopulate(dev);
	of_node_put(endpoints);
unlock:
	if (mpss) {
		mutex_unlock(&mpss->lock);
		rproc_put(mpss);
	}
	return ret;
}
#endif

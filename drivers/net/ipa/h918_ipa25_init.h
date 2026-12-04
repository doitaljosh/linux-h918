/* SPDX-License-Identifier: GPL-2.0-only */
/* MSM8996 IPA 2.5 table initialization and offline packet transport test.
 * Layout and command encodings from LG ipa_v2/{ipa.c,ipa_ram_mmap.h,
 * ipa_hw_defs.h,ipa_reg.h}.  Only run while MPSS is locked offline.
 */
#ifndef H918_IPA25_INIT_H
#define H918_IPA25_INIT_H
#include "ipa_qmi_msg.h"

#define IPA25_V4_FLT 0x288
#define IPA25_V6_FLT 0x2e8
#define IPA25_V4_RT 0x348
#define IPA25_V6_RT 0x388
#define IPA25_MODEM_HDR 0x3c8
#define IPA25_MODEM_CTX 0x510
#define IPA25_MODEM_MEM 0x914
#define IPA25_MODEM_SIZE 5800
#define IPA25_CTX_BASE_REG 0x5e0
#define IPA25_TABLE_START 0x280
#define IPA25_TABLE_END 0x914
#define IPA25_PKT_LEN 64
#define IPA25_RX_LEN 256

struct ipa25_init_buf {
	__le64 table_cmd;
	struct ipa25_mem_cmd mem_cmd;
	__le32 source[256];
	__le32 empty_rule __aligned(128);
	u8 tx[IPA25_PKT_LEN];
	u8 rx[IPA25_RX_LEN];
};

static const struct ipa25_table_spec {
	u16 offset, size, opcode;
	bool filter;
} ipa25_tables[] = {
	{ IPA25_MODEM_HDR, 320, 9, false },
	{ IPA25_V4_RT, 60, 7, false },
	{ IPA25_V6_RT, 60, 8, false },
	{ IPA25_V4_FLT, 88, 3, true },
	{ IPA25_V6_FLT, 88, 4, true },
};

static bool ipa25_words_match(void __iomem *sram, u16 off,
			       const __le32 *words, unsigned int bytes)
{
	unsigned int i;

	for (i = 0; i < bytes / 4; i++)
		if (readl(sram + off + 4 * i) != le32_to_cpu(words[i]))
			return false;
	return true;
}

static int ipa25_wait_words(void __iomem *sram, u16 off,
			    const __le32 *words, unsigned int bytes)
{
	unsigned int i;

	for (i = 0; i < 100; i++) {
		if (ipa25_words_match(sram, off, words, bytes))
			return 0;
		usleep_range(1000, 2000);
	}
	return -EIO;
}

/* Exact legacy QMI memory contract.  No message is sent in offline mode.
 * Route count field is the last modem index, not number of entries.
 */
static void ipa25_init_request(struct ipa_init_modem_driver_req *req)
{
	memset(req, 0, sizeof(*req));
	req->platform_type_valid = 1;
	req->platform_type = IPA_QMI_PLATFORM_TYPE_MSM_ANDROID;
	req->hdr_tbl_info_valid = 1;
	req->hdr_tbl_info.start = IPA25_MODEM_HDR;
	req->hdr_tbl_info.end = IPA25_MODEM_HDR + 320 - 1;
	req->v4_route_tbl_info_valid = 1;
	req->v4_route_tbl_info.start = IPA25_V4_RT;
	req->v4_route_tbl_info.end = 6;
	req->v6_route_tbl_info_valid = 1;
	req->v6_route_tbl_info.start = IPA25_V6_RT;
	req->v6_route_tbl_info.end = 6;
	req->v4_filter_tbl_start_valid = 1;
	req->v4_filter_tbl_start = IPA25_V4_FLT;
	req->v6_filter_tbl_start_valid = 1;
	req->v6_filter_tbl_start = IPA25_V6_FLT;
	req->modem_mem_info_valid = 1;
	req->modem_mem_info.start = IPA25_MODEM_MEM;
	req->modem_mem_info.size = IPA25_MODEM_SIZE;
	req->ctrl_comm_dest_end_pt_valid = 1;
	req->ctrl_comm_dest_end_pt = 5;
	req->hdr_proc_ctx_tbl_info_valid = 1;
	req->hdr_proc_ctx_tbl_info.start = IPA25_MODEM_CTX;
	req->hdr_proc_ctx_tbl_info.end = IPA25_MODEM_CTX + 512 - 1;
}

static int ipa25_init_tables(struct device *dev, void __iomem *core,
			     struct dma_chan *cmd, struct ipa25_init_buf *buf,
			     dma_addr_t phys)
{
	static const u16 canaries[] = {
		0x280, 0x284, 0x2e0, 0x2e4, 0x340, 0x344,
		0x384, 0x3c4, 0x508, 0x50c, 0x910, 0x1fbc,
	};
	void __iomem *sram = core + IPA25_SRAM_DIRECT;
	dma_addr_t src = phys + offsetof(struct ipa25_init_buf, source);
	dma_addr_t empty = phys + offsetof(struct ipa25_init_buf, empty_rule);
	struct ipa_init_modem_driver_req req;
	bool uncertain;
	unsigned int i, j;
	int ret;

	for (i = 0; i < ARRAY_SIZE(canaries); i++)
		writel(0xdeadbeef, sram + canaries[i]);
	buf->empty_rule = 0;
	for (i = 0; i < ARRAY_SIZE(ipa25_tables); i++) {
		const struct ipa25_table_spec *t = &ipa25_tables[i];
		unsigned int shift = (t->opcode == 4 || t->opcode == 8) ? 48 : 44;

		memset(buf->source, 0, sizeof(buf->source));
		if (t->opcode != 9)
			for (j = 0; j < t->size / 4; j++)
				buf->source[j] = cpu_to_le32(lower_32_bits(empty));
		if (t->filter)
			buf->source[0] = cpu_to_le32(0x1fffff);
		/* Force observable change even if the region was already initialized. */
		if (t->opcode == 9) {
			for (j = 0; j < t->size / 4; j++)
				writel(U32_MAX, sram + t->offset + 4 * j);
			readl(sram + t->offset);
		}
		buf->table_cmd = cpu_to_le64((u64)src | ((u64)t->size << 32) |
					    ((u64)t->offset << shift));
		ret = ipa25_submit_command(dev, cmd, phys, t->opcode, &uncertain);
		if (ret)
			return ret;
		ret = ipa25_wait_words(sram, t->offset, buf->source, t->size);
		if (ret)
			return dev_err_probe(dev, ret, "IPA05: table opcode %u MMIO mismatch\n", t->opcode);
		dev_info(dev, "IPA05: PASS table opcode=%u offset=%#x size=%u\n",
			 t->opcode, t->offset, t->size);
	}
	memset(buf->source, 0, sizeof(buf->source));
	buf->mem_cmd.size = cpu_to_le32(1024 << 16);
	buf->mem_cmd.system_addr = cpu_to_le32(lower_32_bits(src));
	buf->mem_cmd.local_flags = cpu_to_le32(IPA25_MODEM_CTX | IPA25_DMA_SKIP_CLEAR);
	ret = ipa25_submit_command(dev, cmd, phys + offsetof(struct ipa25_init_buf, mem_cmd),
				   IPA25_DMA_SHARED_MEM, &uncertain);
	if (ret)
		return ret;
	ret = ipa25_wait_words(sram, IPA25_MODEM_CTX, buf->source, 1024);
	if (ret)
		return ret;
	writel(IPA25_MODEM_CTX, core + IPA25_CTX_BASE_REG);
	if (readl(core + IPA25_CTX_BASE_REG) != IPA25_MODEM_CTX)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(canaries); i++)
		if (readl(sram + canaries[i]) != 0xdeadbeef)
			return dev_err_probe(dev, -EIO, "IPA05: canary mismatch at %#x\n", canaries[i]);
	ipa25_init_request(&req);
	dev_info(dev, "IPA05: PASS header contexts and %zu SRAM canaries; QMI layout prepared (not sent), modem memory=%#x+%u WAN RX=%u\n",
		 ARRAY_SIZE(canaries), req.modem_mem_info.start, req.modem_mem_info.size,
		 req.ctrl_comm_dest_end_pt);
	return 0;
}

/* Offline AP-only DMA mode, not QMAP.  Producer 4 routes directly to
 * consumer 2; no traffic goes to the modem or external network.
 */
static int ipa25_packet_loopback(struct device *dev, void __iomem *core,
				 struct dma_chan *rx, struct dma_chan *tx,
				 struct ipa25_init_buf *buf, dma_addr_t phys)
{
	static const u16 rx_regs[] = { 0x70, 0xc0, 0x170, 0x1c0, 0x220, 0x320, 0x4c0 };
	static const u16 tx_regs[] = { 0x70, 0xc0, 0x120, 0x170, 0x1c0, 0x270, 0x2c0, 0x320, 0x470, 0x4c0 };
	u32 old_rx[ARRAY_SIZE(rx_regs)], old_tx[ARRAY_SIZE(tx_regs)];
	struct ipa25_completion rxc, txc;
	struct dma_async_tx_descriptor *d;
	struct scatterlist sg;
	unsigned int i;
	bool tx_done, rx_done;
	int ret = -EIO;

	for (i = 0; i < ARRAY_SIZE(rx_regs); i++)
		old_rx[i] = readl(core + rx_regs[i] + 2 * 4);
	for (i = 0; i < ARRAY_SIZE(tx_regs); i++)
		old_tx[i] = readl(core + tx_regs[i] + 4 * 4);
	/* Bypass header processing, NAT, aggregation and status insertion. */
	for (i = 0; i < ARRAY_SIZE(rx_regs); i++)
		writel(0, core + rx_regs[i] + 2 * 4);
	for (i = 0; i < ARRAY_SIZE(tx_regs); i++)
		writel(0, core + tx_regs[i] + 4 * 4);
	writel(3 | (2 << 4), core + 0x2c0 + 4 * 4);
	if ((readl(core + 0x2c0 + 4 * 4) & 0x1f7) != 0x23)
		goto restore;
	for (i = 0; i < IPA25_PKT_LEN; i++)
		buf->tx[i] = (u8)(0x5a ^ i);
	memset(buf->rx, 0xa5, sizeof(buf->rx));
	init_completion(&rxc.done);
	init_completion(&txc.done);
	rxc.result = txc.result = DMA_TRANS_ABORTED;
	rxc.residue = txc.residue = 0;
	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = phys + offsetof(struct ipa25_init_buf, rx);
	sg_dma_len(&sg) = IPA25_RX_LEN;
	d = dmaengine_prep_slave_sg(rx, &sg, 1, DMA_DEV_TO_MEM,
				     DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!d)
		goto restore;
	d->callback_result = ipa25_complete;
	d->callback_param = &rxc;
	if (dma_submit_error(dmaengine_submit(d)))
		goto stop;
	dma_wmb();
	dma_async_issue_pending(rx);
	/* Give DMAengine's tasklet time to publish the RX descriptor first. */
	msleep(20);
	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = phys + offsetof(struct ipa25_init_buf, tx);
	sg_dma_len(&sg) = IPA25_PKT_LEN;
	d = dmaengine_prep_slave_sg(tx, &sg, 1, DMA_MEM_TO_DEV,
				     DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!d)
		goto stop;
	d->callback_result = ipa25_complete;
	d->callback_param = &txc;
	if (dma_submit_error(dmaengine_submit(d)))
		goto stop;
	dma_wmb();
	dma_async_issue_pending(tx);
	tx_done = wait_for_completion_timeout(&txc.done, msecs_to_jiffies(2000));
	rx_done = wait_for_completion_timeout(&rxc.done, msecs_to_jiffies(2000));
	if (!tx_done || !rx_done) {
		ret = -ETIMEDOUT;
		dev_err(dev, "IPA05: packet timeout tx_done=%u rx_done=%u\n",
			tx_done, rx_done);
		goto stop;
	}
	dmaengine_synchronize(tx);
	dmaengine_synchronize(rx);
	dma_rmb();
	dev_info(dev, "IPA05: packet TX result=%d residue=%u RX result=%d residue=%u\n",
		 txc.result, txc.residue, rxc.result, rxc.residue);
	if (txc.result == DMA_TRANS_NOERROR && !txc.residue &&
	    rxc.result == DMA_TRANS_NOERROR && rxc.residue == IPA25_RX_LEN - IPA25_PKT_LEN &&
	    !memcmp(buf->tx, buf->rx, IPA25_PKT_LEN) &&
	    !memchr_inv(buf->rx + IPA25_PKT_LEN, 0xa5, IPA25_RX_LEN - IPA25_PKT_LEN)) {
		ret = 0;
		dev_info(dev, "IPA05: PASS packet loopback 64 bytes, RX residue 192, untouched RX tail\n");
	}
stop:
	/* Quiesce the producer before resetting either DMA channel. */
	writel(BIT(1), core + 0x70 + 4 * 4);
	readl(core + 0x70 + 4 * 4);
	dmaengine_terminate_sync(tx);
	dmaengine_terminate_sync(rx);
restore:
	for (i = ARRAY_SIZE(tx_regs); i > 0; i--)
		writel(old_tx[i - 1], core + tx_regs[i - 1] + 4 * 4);
	for (i = ARRAY_SIZE(rx_regs); i > 0; i--)
		writel(old_rx[i - 1], core + rx_regs[i - 1] + 2 * 4);
	readl(core + 0x70 + 2 * 4);
	for (i = 0; i < ARRAY_SIZE(rx_regs); i++)
		if (readl(core + rx_regs[i] + 2 * 4) != old_rx[i])
			ret = -EIO;
	for (i = 0; i < ARRAY_SIZE(tx_regs); i++)
		if (readl(core + tx_regs[i] + 4 * 4) != old_tx[i])
			ret = -EIO;
	return ret;
}

static int ipa25_offline_init(struct device *dev, void __iomem *core,
			      struct dma_chan **chans, bool packets)
{
	struct device *dma_dev = dmaengine_get_dma_device(chans[1]);
	void __iomem *sram = core + IPA25_SRAM_DIRECT;
	struct ipa25_init_buf *buf;
	__le32 *snapshot;
	dma_addr_t phys;
	u32 last, ctx;
	unsigned int i;
	int ret;

	if (readl(core + IPA25_SHARED_MEM_SIZE) != 0x2000)
		return -ERANGE;
	snapshot = kmalloc(IPA25_TABLE_END - IPA25_TABLE_START, GFP_KERNEL);
	if (!snapshot)
		return -ENOMEM;
	buf = dma_alloc_coherent(dma_dev, sizeof(*buf), &phys, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto free_snapshot;
	}
	if (upper_32_bits(phys + sizeof(*buf) - 1)) {
		ret = -ERANGE;
		goto free_dma;
	}
	for (i = IPA25_TABLE_START; i < IPA25_TABLE_END; i += 4)
		snapshot[(i - IPA25_TABLE_START) / 4] = cpu_to_le32(readl(sram + i));
	last = readl(sram + 0x1fbc);
	ctx = readl(core + IPA25_CTX_BASE_REG);
	ret = ipa25_init_tables(dev, core, chans[1], buf, phys);
	if (!ret && packets)
		ret = ipa25_packet_loopback(dev, core, chans[0], chans[2], buf, phys);
	if (ret) {
		/* A failed command may still reference our coherent payload. */
		dev_err(dev, "IPA05: offline init failed %d; retained DMA buffer, reboot before MPSS startup\n", ret);
		goto free_snapshot;
	}
	for (i = IPA25_TABLE_START; i < IPA25_TABLE_END; i += 4)
		writel(le32_to_cpu(snapshot[(i - IPA25_TABLE_START) / 4]), sram + i);
	writel(last, sram + 0x1fbc);
	writel(ctx, core + IPA25_CTX_BASE_REG);
	if (!ipa25_words_match(sram, IPA25_TABLE_START, snapshot, IPA25_TABLE_END - IPA25_TABLE_START) ||
	    readl(sram + 0x1fbc) != last || readl(core + IPA25_CTX_BASE_REG) != ctx) {
		ret = -EIO;
		dev_err(dev, "IPA05: restore mismatch; reboot before MPSS startup\n");
		goto free_snapshot;
	}
	dev_info(dev, "IPA05: PASS original SRAM and context register restored\n");
free_dma:
	dma_free_coherent(dma_dev, sizeof(*buf), buf, phys);
free_snapshot:
	kfree(snapshot);
	return ret;
}
#endif

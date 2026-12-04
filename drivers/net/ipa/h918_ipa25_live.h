/* SPDX-License-Identifier: GPL-2.0-only */
/* Experimental, boot-lifetime H918 IPA 2.5 QMI and QMAP datapath.
 * Start with MPSS offline. No SSR, suspend, hot-unbind or module unload.
 * Keep all coherent rule/descriptor storage alive until reboot.
 */
#ifndef H918_IPA25_LIVE_H
#define H918_IPA25_LIVE_H
#include <linux/if_arp.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/qrtr.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <linux/if_ether.h>
#include <linux/atomic.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include "h918_ipa25_filter_qmi.h"

#define IPA25_LIVE_SVC 0x31
#define IPA25_LIVE_RX_SLOTS 32
#define IPA25_LIVE_BUFSZ 8192
#define IPA25_STATUS_SIZE 32
#define IPA25_WAN_ROUTE 8
#define IPA25_LAN_ROUTE 7
/* Generic aggregation: enable, type GENERIC (4), 6 KiB, 1 timer tick,
 * one packet, software EOF. A full MTU packet fits in the receive buffer. */
#define IPA25_RX_AGGR (1 | (4 << 2) | (6 << 5) | (1 << 10) | (1 << 15) | BIT(21))
#define IPA25_LIVE_MTU 1500

struct ipa25_live;
struct ipa25_rx_slot {
	struct ipa25_live *live;
	struct work_struct work;
	struct dma_chan *chan;
	void *data;
	dma_addr_t phys;
	bool wan;
	struct dmaengine_result result;
};

struct ipa25_live_counters {
	atomic64_t submitted, completed, bytes, empty, errors;
};

struct ipa25_live {
	struct device *dev, *dma_dev;
	void __iomem *core;
	struct dma_chan *chans[4];
	struct ipa25_init_buf *tables;
	dma_addr_t table_phys;
	void *pool;
	dma_addr_t pool_phys;
	__le32 *rule_mem;
	dma_addr_t rule_phys;
	struct ipa25_rx_slot rx[IPA25_LIVE_RX_SLOTS];
	struct net_device *net;
	struct workqueue_struct *rx_wq;
	struct work_struct tx_work, init_work;
	struct delayed_work uc_work;
	struct sk_buff *tx_skb;
	struct ipa25_completion tx_done;
	struct qmi_handle client, server;
	struct mutex qmi_lock;
	struct sockaddr_qrtr modem, peer;
	bool client_up, server_up, discovered, initialized, registered, indicated;
	bool uc_ready, modem_complete, modem_pending, failed, ready;
	u8 initial_uc_response;
	struct ipa25_live_counters rx_stats[2];
	atomic64_t tx_dma, tx_status, tx_exception, wan_invalid, filter_req, filter_notify;
	struct ipa_install_fltr_rule_req_msg_v01 *filter_cache;
	unsigned int filter_count;
	bool filter_cache_valid;
	/* LAN status records can straddle two DMA buffers. */
	u8 lan_status[IPA25_STATUS_SIZE];
	unsigned int lan_status_len, lan_skip;
};

/* No retry in this revision: the modem may own table entries after INIT.
 * Preserve all DMA allocations; never attempt SSR over uncertain state.
 */
static void ipa25_live_fail(struct ipa25_live *s, const char *reason)
{
	WRITE_ONCE(s->failed, true);
	WRITE_ONCE(s->ready, false);
	if (s->net) {
		netif_carrier_off(s->net);
		netif_stop_queue(s->net);
	}
	dev_err(s->dev, "IPA06: FAILED: %s; reboot before retry\n", reason);
}

/* Plain MAP v1 framing: byte0 flags/pad, byte1 mux, BE16 payload length.
 * Length includes padding. Accept complete aggregates, including commands.
 */
static bool ipa25_map_valid(const u8 *p, unsigned int n)
{
	while (n) {
		unsigned int len;

		if (n < 4 || (p[0] & BIT(6)))
			return false;
		len = ((unsigned int)p[2] << 8) | p[3];
		if (!len || len > n - 4 || (p[0] & 0x3f) > len)
			return false;
		p += 4 + len;
		n -= 4 + len;
	}
	return true;
}

static int ipa25_live_rx_submit(struct ipa25_rx_slot *r);

/* The OEM LAN consumer receives packet status records, both TX completion
 * reports (status only) and exception packets (status + aligned data +
 * eight-byte trailer). This is not WAN QMAP traffic. Never inject it into
 * RMNET. Handle a split status or payload across BAM buffers.
 */
static void ipa25_live_lan_status(struct ipa25_live *s, const u8 *p,
				 unsigned int n)
{
	while (n) {
		unsigned int take, src, dst, plen, opcode, exc;
		u32 w0, w1, w3, w6;

		if (s->lan_skip) {
			take = min(n, s->lan_skip);
			s->lan_skip -= take;
			p += take;
			n -= take;
			continue;
		}
		take = min(n, IPA25_STATUS_SIZE - s->lan_status_len);
		memcpy(s->lan_status + s->lan_status_len, p, take);
		s->lan_status_len += take;
		p += take;
		n -= take;
		if (s->lan_status_len != IPA25_STATUS_SIZE)
			continue;
		s->lan_status_len = 0;
		w0 = get_unaligned_le32(s->lan_status);
		w1 = get_unaligned_le32(s->lan_status + 4);
		w3 = get_unaligned_le32(s->lan_status + 12);
		w6 = get_unaligned_le32(s->lan_status + 24);
		opcode = w0 & 0xff;
		exc = (w0 >> 8) & 0xff;
		plen = w1 & 0xffff;
		src = (w1 >> 16) & 31;
		dst = (w1 >> 24) & 31;
		if (src >= 20 || dst >= 20 || plen > IPA25_LIVE_BUFSZ) {
			dev_warn_ratelimited(s->dev, "IPA07: invalid LAN status %08x %08x\n", w0, w1);
			return;
		}
		if (src == 4 && plen) {
			atomic64_inc(&s->tx_status);
			if (exc || opcode == 2 || dst == 2)
				atomic64_inc(&s->tx_exception);
		}
		if (plen)
			dev_info_ratelimited(s->dev,
				"IPA07: status op=%u exc=%#x src=%u dst=%u len=%u mask=%#x filt=%u route=%u match=%u\n",
				opcode, exc, src, dst, plen, w0 >> 16,
				(w3 >> 8) & 255, (w6 >> 17) & 31, (w6 >> 22) & 1);
		if (dst == 2 && plen && (opcode == 0 || opcode == 2 || opcode == 3 || opcode == 6))
			s->lan_skip = ALIGN(plen, 4) + 8;
	}
}


static void ipa25_live_rx_work(struct work_struct *work)
{
	struct ipa25_rx_slot *r = container_of(work, struct ipa25_rx_slot, work);
	struct ipa25_live *s = r->live;
	unsigned int n;
	struct sk_buff *skb;
	struct ipa25_live_counters *stats = &s->rx_stats[r->wan];

	if (READ_ONCE(s->failed))
		return;
	if (r->result.result != DMA_TRANS_NOERROR ||
	    r->result.residue > IPA25_LIVE_BUFSZ) {
		atomic64_inc(&stats->errors);
		ipa25_live_fail(s, "RX DMA error");
		return;
	}
	dma_rmb();
	n = IPA25_LIVE_BUFSZ - r->result.residue;
	atomic64_inc(&stats->completed);
	atomic64_add(n, &stats->bytes);
	if (!n)
		atomic64_inc(&stats->empty);
	if (!r->wan && n)
		ipa25_live_lan_status(s, r->data, n);
	if (r->wan && n && READ_ONCE(s->ready) && netif_running(s->net)) {
		if (ipa25_map_valid(r->data, n)) {
			skb = netdev_alloc_skb(s->net, n);
			if (skb) {
				skb_put_data(skb, r->data, n);
				skb->protocol = htons(ETH_P_MAP);
				skb->dev = s->net;
				s->net->stats.rx_packets++;
				s->net->stats.rx_bytes += n;
				netif_rx(skb);
			} else {
				s->net->stats.rx_dropped++;
			}
		} else {
			atomic64_inc(&s->wan_invalid);
			s->net->stats.rx_errors++;
			dev_warn_ratelimited(s->dev, "IPA07: non-MAP WAN RX length=%u first=%*ph\n", n, min(n, 4U), r->data);
		}
	} else if (n) {
		/* LAN exceptions and pre-handshake WAN packets are drained only. */
		dev_dbg(s->dev, "IPA06: drained %s RX %u bytes\n", r->wan ? "WAN" : "LAN", n);
	}
	if (!READ_ONCE(s->failed) && ipa25_live_rx_submit(r))
		ipa25_live_fail(s, "RX refill failed");
}

static void ipa25_live_rx_done(void *arg, const struct dmaengine_result *res)
{
	struct ipa25_rx_slot *r = arg;

	if (res)
		r->result = *res;
	else
		r->result.result = DMA_TRANS_ABORTED;
	queue_work(r->live->rx_wq, &r->work);
}

static int ipa25_live_rx_submit(struct ipa25_rx_slot *r)
{
	struct dma_async_tx_descriptor *d;
	struct scatterlist sg;
	int ret;

	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = r->phys;
	sg_dma_len(&sg) = IPA25_LIVE_BUFSZ;
	d = dmaengine_prep_slave_sg(r->chan, &sg, 1, DMA_DEV_TO_MEM,
				     DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!d)
		return -ENOMEM;
	d->callback_result = ipa25_live_rx_done;
	d->callback_param = r;
	ret = dma_submit_error(dmaengine_submit(d));
	if (ret)
		return ret;
	dma_wmb();
	atomic64_inc(&r->live->rx_stats[r->wan].submitted);
	dma_async_issue_pending(r->chan);
	return 0;
}

/* One in-flight TX packet; the worker can sleep. Coherent storage and
 * callback state have boot lifetime even on timeout. No unsafe DMA teardown.
 */
static void ipa25_live_tx_work(struct work_struct *work)
{
	struct ipa25_live *s = container_of(work, struct ipa25_live, tx_work);
	struct sk_buff *skb = xchg(&s->tx_skb, NULL);
	struct dma_async_tx_descriptor *d;
	struct scatterlist sg;
	unsigned int n;
	int ret;

	if (!skb)
		return;
	n = skb->len;
	if (!READ_ONCE(s->ready) || READ_ONCE(s->failed) ||
	    skb_copy_bits(skb, 0, s->pool, n) || !ipa25_map_valid(s->pool, n))
		goto drop;
	init_completion(&s->tx_done.done);
	s->tx_done.result = DMA_TRANS_ABORTED;
	s->tx_done.residue = 0;
	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = s->pool_phys;
	sg_dma_len(&sg) = n;
	d = dmaengine_prep_slave_sg(s->chans[2], &sg, 1, DMA_MEM_TO_DEV,
				     DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!d)
		goto drop;
	d->callback_result = ipa25_complete;
	d->callback_param = &s->tx_done;
	ret = dma_submit_error(dmaengine_submit(d));
	if (ret)
		goto drop;
	dma_wmb();
	dma_async_issue_pending(s->chans[2]);
	if (!wait_for_completion_timeout(&s->tx_done.done, msecs_to_jiffies(2000)) ||
	    s->tx_done.result != DMA_TRANS_NOERROR || s->tx_done.residue) {
		ipa25_live_fail(s, "TX DMA incomplete");
		goto drop;
	}
	dmaengine_synchronize(s->chans[2]);
	atomic64_inc(&s->tx_dma);
	s->net->stats.tx_packets++;
	s->net->stats.tx_bytes += n;
	goto done;
drop:
	s->net->stats.tx_dropped++;
done:
	dev_kfree_skb_any(skb);
	if (READ_ONCE(s->ready) && !READ_ONCE(s->failed) && netif_running(s->net))
		netif_wake_queue(s->net);
}

static int ipa25_live_open(struct net_device *net)
{
	struct ipa25_live *s = *(struct ipa25_live **)netdev_priv(net);

	if (!READ_ONCE(s->ready) || READ_ONCE(s->failed))
		return -ENOLINK;
	netif_start_queue(net);
	return 0;
}

static int ipa25_live_stop(struct net_device *net)
{
	struct ipa25_live *s = *(struct ipa25_live **)netdev_priv(net);

	netif_stop_queue(net);
	flush_work(&s->tx_work);
	return 0;
}

static netdev_tx_t ipa25_live_xmit(struct sk_buff *skb, struct net_device *net)
{
	struct ipa25_live *s = *(struct ipa25_live **)netdev_priv(net);

	if (skb->protocol != htons(ETH_P_MAP) || !skb->len ||
	    skb->len > IPA25_LIVE_BUFSZ || !READ_ONCE(s->ready) || READ_ONCE(s->failed)) {
		net->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	netif_stop_queue(net);
	if (cmpxchg(&s->tx_skb, NULL, skb))
		return NETDEV_TX_BUSY;
	schedule_work(&s->tx_work);
	return NETDEV_TX_OK;
}

static const struct net_device_ops ipa25_live_netops = {
	.ndo_open = ipa25_live_open,
	.ndo_stop = ipa25_live_stop,
	.ndo_start_xmit = ipa25_live_xmit,
};

static void ipa25_live_netsetup(struct net_device *net)
{
	net->netdev_ops = &ipa25_live_netops;
	net->type = ARPHRD_RAWIP;
	net->hard_header_len = 0;
	net->min_header_len = ETH_HLEN;
	net->addr_len = 0;
	net->min_mtu = ETH_MIN_MTU;
	net->max_mtu = net->mtu = IPA25_LIVE_MTU;
	net->tx_queue_len = 100;
	net->flags &= ~(IFF_BROADCAST | IFF_MULTICAST);
	net->needed_headroom = 4;
}

/* OEM IPA2 handshake: INIT_DRIVER success plus registration of the
 * indication. The newer 0x35 request is accepted only if status is success.
 * The uC completion is separately observed before bringing carrier up.
 */
static void ipa25_live_ready_locked(struct ipa25_live *s)
{
	struct ipa_init_complete_ind ind = { };
	int ret;

	if (READ_ONCE(s->failed) || !s->initialized || !s->registered)
		return;
	if (!s->indicated) {
		ret = qmi_send_indication(&s->server, &s->peer, IPA_QMI_INIT_COMPLETE,
					  IPA_QMI_INIT_COMPLETE_IND_SZ, ipa_init_complete_ind_ei, &ind);
		if (ret < 0) {
			ipa25_live_fail(s, "INIT_COMPLETE indication failed");
			return;
		}
		s->indicated = true;
		dev_info(s->dev, "IPA06: QMI INIT_COMPLETE indication sent\n");
	}
	if (s->uc_ready && (!s->modem_pending || s->modem_complete) &&
	    !READ_ONCE(s->ready) && !READ_ONCE(s->failed)) {
		WRITE_ONCE(s->ready, true);
		netif_carrier_on(s->net);
		if (netif_running(s->net))
			netif_wake_queue(s->net);
		dev_info(s->dev, "IPA07: READY: QMI and uC initialized, %s MAP datapath enabled\n", s->net->name);
	}
}

static void ipa25_live_register(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			       struct qmi_txn *txn, const void *decoded)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);
	struct ipa_indication_register_rsp rsp = { };
	int ret;

	if (sq->sq_node != 0 || READ_ONCE(s->failed)) {
		rsp.rsp.result = QMI_RESULT_FAILURE_V01;
		rsp.rsp.error = QMI_ERR_INCOMPATIBLE_STATE_V01;
	}
	ret = qmi_send_response(qmi, sq, txn, IPA_QMI_INDICATION_REGISTER,
				 IPA_QMI_INDICATION_REGISTER_RSP_SZ, ipa_indication_register_rsp_ei, &rsp);
	mutex_lock(&s->qmi_lock);
	if (!rsp.rsp.result && ret >= 0) {
		s->peer = *sq;
		s->registered = true;
		dev_info(s->dev, "IPA06: modem INDICATION_REGISTER from %u:%u\n", sq->sq_node, sq->sq_port);
		ipa25_live_ready_locked(s);
	}
	mutex_unlock(&s->qmi_lock);
}

static void ipa25_live_uc_qmi(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			     struct qmi_txn *txn, const void *decoded)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);
	const struct ipa_driver_init_complete_req *req = decoded;
	struct ipa_driver_init_complete_rsp rsp = { };
	int ret;

	if (sq->sq_node != 0 || req->status > 1 || READ_ONCE(s->failed)) {
		rsp.rsp.result = QMI_RESULT_FAILURE_V01;
		rsp.rsp.error = QMI_ERR_INCOMPATIBLE_STATE_V01;
	}
	ret = qmi_send_response(qmi, sq, txn, IPA_QMI_DRIVER_INIT_COMPLETE,
				 IPA_QMI_DRIVER_INIT_COMPLETE_RSP_SZ, ipa_driver_init_complete_rsp_ei, &rsp);
	mutex_lock(&s->qmi_lock);
	if (!rsp.rsp.result && ret >= 0) {
		/* The modem completion request reports its own driver/uC state.
		 * Accept the legacy boolean/status encodings 0 and 1, as the
		 * upstream handler treats receipt of this message as completion.
		 */
		s->modem_complete = true;
		s->uc_ready = true;
		dev_info(s->dev, "IPA06: modem DRIVER_INIT_COMPLETE status=%u (modem-reported uC ready)\n", req->status);
		ipa25_live_ready_locked(s);
	}
	mutex_unlock(&s->qmi_lock);
}

/* LG sets modem-cfg-emb-pipe-flt on MSM8996. Its install handler caches
 * the legacy UL specifications and returns handles 69+i; modem owns
 * the hardware installation. Do not rewrite its SRAM or claim AP-side
 * filter programming. Other source pipes and v3 extensions are unsupported.
 */
static void ipa25_live_filter_install(struct qmi_handle *qmi,
		struct sockaddr_qrtr *sq, struct qmi_txn *txn, const void *decoded)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);
	const struct ipa_install_fltr_rule_req_msg_v01 *req = decoded;
	struct ipa_install_fltr_rule_resp_msg_v01 rsp = { };
	unsigned int i, j, count = req->filter_spec_list_len;
	int ret;

	atomic64_inc(&s->filter_req);
	if (sq->sq_node != 0 || READ_ONCE(s->failed) ||
	    !req->filter_spec_list_valid || count > IPA25_FILTER_CACHE_MAX ||
	    (req->source_pipe_index_valid && req->source_pipe_index != 4) ||
	    (req->xlat_filter_indices_list_valid && req->xlat_filter_indices_list_len > count))
		goto reject;
	for (i = 0; i < count; i++) {
		const struct ipa_filter_spec_type_v01 *f = &req->filter_spec_list[i];
		const struct ipa_filter_rule_type_v01 *r = &f->filter_rule;

		if (f->ip_type < 1 || f->ip_type > 3 ||
		    f->filter_action < 1 || f->filter_action > 4 ||
		    (f->is_routing_table_index_valid && f->route_table_index >= 15) ||
		    (f->is_mux_id_valid && f->mux_id > 255) ||
		    r->num_ihl_offset_range_16 > 2 || r->num_offset_meq_32 > 2 ||
		    r->num_ihl_offset_meq_32 > 2 || r->num_offset_meq_128 > 2)
			goto reject;
		for (j = 0; j < i; j++)
			if (f->filter_spec_identifier == req->filter_spec_list[j].filter_spec_identifier)
				goto reject;
		rsp.filter_handle_list[i].filter_spec_identifier = f->filter_spec_identifier;
		rsp.filter_handle_list[i].filter_handle = IPA25_FILTER_HANDLE_BASE + i;
	}
	if (req->xlat_filter_indices_list_valid)
		for (i = 0; i < req->xlat_filter_indices_list_len; i++)
			if (req->xlat_filter_indices_list[i] >= count)
				goto reject;
	mutex_lock(&s->qmi_lock);
	*s->filter_cache = *req;
	WRITE_ONCE(s->filter_count, count);
	WRITE_ONCE(s->filter_cache_valid, true);
	mutex_unlock(&s->qmi_lock);
	rsp.filter_handle_list_valid = 1;
	rsp.filter_handle_list_len = count;
	dev_info(s->dev, "IPA07: embedded UL filter cache count=%u source=%u/%u (modem programs hardware)\n",
		 count, req->source_pipe_index_valid, req->source_pipe_index);
	goto reply;
reject:
	rsp.resp.result = QMI_RESULT_FAILURE_V01;
	rsp.resp.error = QMI_ERR_NOT_SUPPORTED_V01;
	dev_warn(s->dev, "IPA07: rejected unsupported/invalid filter request count=%u source=%u/%u\n",
		 count, req->source_pipe_index_valid, req->source_pipe_index);
reply:
	ret = qmi_send_response(qmi, sq, txn, IPA25_FILTER_INSTALL,
		IPA25_FILTER_MAX_RSP, ipa_install_fltr_rule_resp_msg_data_v01_ei, &rsp);
	if (ret < 0)
		dev_warn(s->dev, "IPA07: filter response error=%d\n", ret);
}

static void ipa25_live_filter_notify(struct qmi_handle *qmi,
		struct sockaddr_qrtr *sq, struct qmi_txn *txn, const void *decoded)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);
	const struct ipa_fltr_installed_notif_req_msg_v01 *req = decoded;
	struct ipa_indication_register_rsp rsp = { };
	int ret;

	atomic64_inc(&s->filter_notify);
	if (sq->sq_node != 0 || READ_ONCE(s->failed) || req->source_pipe_index >= 20 ||
	    req->install_status > 1 || req->filter_index_list_len > QMI_IPA_MAX_FILTERS_V01) {
		rsp.rsp.result = QMI_RESULT_FAILURE_V01;
		rsp.rsp.error = QMI_ERR_MALFORMED_MSG_V01;
	}
	dev_info(s->dev, "IPA07: modem filter notification pipe=%u status=%u count=%u\n",
		 req->source_pipe_index, req->install_status, req->filter_index_list_len);
	ret = qmi_send_response(qmi, sq, txn, IPA25_FILTER_NOTIFY, 7,
		ipa_indication_register_rsp_ei, &rsp);
	if (ret < 0)
		dev_warn(s->dev, "IPA07: filter notify reply error=%d\n", ret);
}

static const struct qmi_msg_handler ipa25_live_handlers[] = {
	{ .type = QMI_REQUEST, .msg_id = IPA_QMI_INDICATION_REGISTER,
	  .ei = ipa_indication_register_req_ei, .decoded_size = sizeof(struct ipa_indication_register_req),
	  .fn = ipa25_live_register },
	{ .type = QMI_REQUEST, .msg_id = IPA_QMI_DRIVER_INIT_COMPLETE,
	  .ei = ipa_driver_init_complete_req_ei, .decoded_size = sizeof(struct ipa_driver_init_complete_req),
	  .fn = ipa25_live_uc_qmi },
	{ .type = QMI_REQUEST, .msg_id = IPA25_FILTER_INSTALL,
	  .ei = ipa_install_fltr_rule_req_msg_data_v01_ei,
	  .decoded_size = sizeof(struct ipa_install_fltr_rule_req_msg_v01),
	  .fn = ipa25_live_filter_install },
	{ .type = QMI_REQUEST, .msg_id = IPA25_FILTER_NOTIFY,
	  .ei = ipa_fltr_installed_notif_req_msg_data_v01_ei,
	  .decoded_size = sizeof(struct ipa_fltr_installed_notif_req_msg_v01),
	  .fn = ipa25_live_filter_notify },
	{ }
};

static void ipa25_live_init_work(struct work_struct *work)
{
	struct ipa25_live *s = container_of(work, struct ipa25_live, init_work);
	struct ipa_init_modem_driver_req req;
	struct ipa_init_modem_driver_rsp rsp = { };
	struct qmi_txn txn;
	struct sockaddr_qrtr modem;
	int ret;

	mutex_lock(&s->qmi_lock);
	modem = s->modem;
	mutex_unlock(&s->qmi_lock);
	if (READ_ONCE(s->failed))
		return;
	ipa25_init_request(&req);
	/* OEM first boot: omit is_ssr_bootup, modem loads uC. */
	ret = qmi_txn_init(&s->client, &txn, ipa_init_modem_driver_rsp_ei, &rsp);
	if (ret < 0)
		goto fail;
	ret = qmi_send_request(&s->client, &modem, &txn, IPA_QMI_INIT_DRIVER,
			       IPA_QMI_INIT_DRIVER_REQ_SZ, ipa_init_modem_driver_req_ei, &req);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		goto fail;
	}
	dev_info(s->dev, "IPA06: INIT_DRIVER sent to %u:%u\n", modem.sq_node, modem.sq_port);
	ret = qmi_txn_wait(&txn, msecs_to_jiffies(60000));
	if (ret < 0)
		goto fail;
	dev_info(s->dev, "IPA06: INIT_DRIVER response result=%u error=%u modem-ctrl=%u/%u default=%u/%u pending=%u/%u\n",
		 rsp.rsp.result, rsp.rsp.error, rsp.ctrl_comm_dest_end_pt_valid, rsp.ctrl_comm_dest_end_pt,
		 rsp.default_end_pt_valid, rsp.default_end_pt, rsp.modem_driver_init_pending_valid, rsp.modem_driver_init_pending);
	if (rsp.rsp.result != QMI_RESULT_SUCCESS_V01) {
		ipa25_live_fail(s, "modem rejected INIT_DRIVER");
		return;
	}
	mutex_lock(&s->qmi_lock);
	s->initialized = true;
	s->modem_pending = rsp.modem_driver_init_pending_valid && rsp.modem_driver_init_pending;
	ipa25_live_ready_locked(s);
	mutex_unlock(&s->qmi_lock);
	return;
fail:
	dev_err(s->dev, "IPA06: INIT_DRIVER transaction error=%d\n", ret);
	ipa25_live_fail(s, "INIT_DRIVER transaction failed");
}

static int ipa25_live_new_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, client);
	int ret = 0;

	if (svc->node != 0)
		return -ENODEV;
	mutex_lock(&s->qmi_lock);
	if (s->discovered || READ_ONCE(s->failed)) {
		ret = -EBUSY;
	} else {
		s->discovered = true;
		s->modem.sq_family = AF_QIPCRTR;
		s->modem.sq_node = svc->node;
		s->modem.sq_port = svc->port;
		schedule_work(&s->init_work);
	}
	mutex_unlock(&s->qmi_lock);
	return ret;
}

static void ipa25_live_del_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, client);

	if (svc->node == 0)
		ipa25_live_fail(s, "modem IPA service disappeared (SSR unsupported)");
}

static void ipa25_live_bye(struct qmi_handle *qmi, unsigned int node)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);

	if (node == 0 && READ_ONCE(s->discovered))
		ipa25_live_fail(s, "modem QRTR node disappeared");
}

static const struct qmi_ops ipa25_live_client_ops = {
	.new_server = ipa25_live_new_server,
	.del_server = ipa25_live_del_server,
};
static void ipa25_live_server_message(struct qmi_handle *qmi,
		struct sockaddr_qrtr *sq, const void *data, size_t len)
{
	struct ipa25_live *s = container_of(qmi, struct ipa25_live, server);
	const struct qmi_header *hdr = data;
	const struct qmi_msg_handler *h;
	struct qmi_txn txn = { };
	struct ipa_indication_register_rsp rsp = { };
	void *decoded;
	u16 id;
	int ret;

	if (len < sizeof(*hdr) || hdr->type != QMI_REQUEST || sq->sq_node != 0)
		return;
	id = le16_to_cpu(hdr->msg_id);
	txn.id = le16_to_cpu(hdr->txn_id);
	dev_info_ratelimited(s->dev, "IPA07: modem QMI request id=%#x len=%zu\n", id, len);
	if (le16_to_cpu(hdr->msg_len) != len - sizeof(*hdr)) {
		rsp.rsp.error = QMI_ERR_MALFORMED_MSG_V01;
		goto reject;
	}
	/* The old decoder ignores unknown optional TLVs; never acknowledge a
	 * v3 extended filter list as an IPA2 rule installation. */
	if (id == IPA25_FILTER_INSTALL) {
		const u8 *p = data + sizeof(*hdr);
		size_t left = len - sizeof(*hdr);

		while (left) {
			u16 tlv_len;

			if (left < 3 || (tlv_len = get_unaligned_le16(p + 1)) > left - 3) {
				rsp.rsp.error = QMI_ERR_MALFORMED_MSG_V01;
				goto reject;
			}
			if (p[0] > 0x14) {
				rsp.rsp.error = QMI_ERR_NOT_SUPPORTED_V01;
				goto reject;
			}
			p += 3 + tlv_len;
			left -= 3 + tlv_len;
		}
	}
	for (h = ipa25_live_handlers; h->fn; h++) {
		if (h->msg_id != id)
			continue;
		decoded = kzalloc(h->decoded_size, GFP_KERNEL);
		if (!decoded) {
			rsp.rsp.error = QMI_ERR_NO_MEMORY_V01;
			goto reject;
		}
		ret = qmi_decode_message(data, len, h->ei, decoded);
		if (ret >= 0)
			h->fn(qmi, sq, &txn, decoded);
		kfree(decoded);
		if (ret >= 0)
			return;
		rsp.rsp.error = QMI_ERR_MALFORMED_MSG_V01;
		goto reject;
	}
	rsp.rsp.error = QMI_ERR_NOT_SUPPORTED_V01;
reject:
	rsp.rsp.result = QMI_RESULT_FAILURE_V01;
	dev_warn_ratelimited(s->dev, "IPA07: modem QMI id=%#x rejected error=%u\n", id, rsp.rsp.error);
	qmi_send_response(qmi, sq, &txn, id, 7, ipa_indication_register_rsp_ei, &rsp);
}

static const struct qmi_ops ipa25_live_server_ops = {
	.bye = ipa25_live_bye,
	.msg_handler = ipa25_live_server_message,
};

/* Read OEM uC mailbox responseOp (offset 8) rather than clear global IRQs.
 * No uC commands are sent in this revision. Keep power voted throughout.
 */
static void ipa25_live_uc_work(struct work_struct *work)
{
	struct ipa25_live *s = container_of(to_delayed_work(work), struct ipa25_live, uc_work);
	void __iomem *uc = s->core + IPA25_SRAM_DIRECT;
	u8 response, event;

	if (READ_ONCE(s->failed))
		return;
	response = readl(uc + 8) & 0xff;
	event = readl(uc + 16) & 0xff;
	mutex_lock(&s->qmi_lock);
	if (response == 1 && s->initial_uc_response != 1 && !s->uc_ready) {
		s->uc_ready = true;
		dev_info(s->dev, "IPA06: uC INIT_COMPLETED response=%u interface=%#x event=%#x\n",
			 response, readl(uc + 0x24) & 0xffff, event);
		ipa25_live_ready_locked(s);
	}
	mutex_unlock(&s->qmi_lock);
	if (!READ_ONCE(s->ready))
		schedule_delayed_work(&s->uc_work, msecs_to_jiffies(250));
}

/* OEM endpoint configuration for non-checksummed MAP with bounded
 * RX aggregation. Do not touch modem pipes or modem-owned filter rules.
 */
static void ipa25_live_endpoints(struct ipa25_live *s)
{
	static const u16 rx_regs[] = { 0xc0, 0x170, 0x1c0, 0x220, 0x320, 0x3c0, 0x420, 0x4c0 };
	static const u16 tx_regs[] = { 0xc0, 0x120, 0x170, 0x1c0, 0x270, 0x2c0, 0x320, 0x370, 0x470, 0x4c0 };
	unsigned int i, p;
	void __iomem *core = s->core;

	for (p = 2; p <= 5; p += 3) {
		for (i = 0; i < ARRAY_SIZE(rx_regs); i++)
			writel(0, core + rx_regs[i] + 4 * p);
		/* LAN exception header, WAN MAP length and mux fields. */
		if (p == 2) {
			writel(2, core + 0x170 + 4 * p);
			writel(BIT(1) | (2 << 10), core + 0x1c0 + 4 * p);
		}
		/* Generic aggregation and an EOT on each received packet. */
		writel(IPA25_RX_AGGR, core + 0x320 + 4 * p);
		if (p == 2)
			writel(BIT(0), core + 0x4c0 + 4 * p);
		if (p == 5) {
			writel(4 | BIT(6) | BIT(7) | BIT(19) | (2 << 20), core + 0x170 + 4 * p);
			writel(BIT(1) | BIT(3), core + 0x1c0 + 4 * p);
			writel(0xff000000, core + 0x220 + 4 * p);
		}
	}
	for (i = 0; i < ARRAY_SIZE(tx_regs); i++)
		writel(0, core + tx_regs[i] + 4 * 4);
	/* IPA_BASIC with QMAP header, no checksum/deaggregation offload. */
	writel(4 | BIT(6), core + 0x170 + 4 * 4);
	writel(2 << 4, core + 0x2c0 + 4 * 4);
	writel(IPA25_LAN_ROUTE, core + 0x370 + 4 * 4);
	/* OEM sends producer packet-status reports to AP LAN pipe 2. */
	writel(BIT(0) | (2 << 1), core + 0x4c0 + 4 * 4);
	/* Default route exceptions to LAN, not to a modem-owned pipe. */
	writel((2 << 1) | BIT(6) | (2 << 17), core + 0x44);
	for (p = 2; p <= 5; p++)
		writel(0, core + 0x70 + p * 4);
	readl(core + 0x70 + 5 * 4);
}

/* Called with MPSS locked offline and AP pipes acquired. Caller pins
 * module and holds all clock/interconnect/provider resources until reboot,
 * including on partial initialization failure. Never advertise QMI until
 * the real tables and DMA receive buffers have been installed.
 */
/* Install the OEM system-memory exception header and AP default route.
 * The v2.5 catch-all rule has OFFSET_MEQ32_0, zero offset/mask/value,
 * destination LAN2, system header at offset zero, then zero terminator.
 * Route index 7 is AP-owned; preserve modem indices 0..6.
 */
static int ipa25_live_default_route(struct ipa25_live *s)
{
	struct ipa25_init_buf *buf = s->tables;
	void __iomem *sram = s->core + IPA25_SRAM_DIRECT;
	u32 rule = lower_32_bits(s->rule_phys + 128);
	u32 wan_rule = lower_32_bits(s->rule_phys + 256);
	bool uncertain;
	int ret;

	memset(s->rule_mem, 0, PAGE_SIZE);
	s->rule_mem[128 / 4] = cpu_to_le32(BIT(2) | (2 << 16) | BIT(21));
	/* A second catch-all route inserts the zeroed 4-byte QMAP header
	 * at system header offset 8 (OEM 8-byte allocation bin). */
	s->rule_mem[256 / 4] = cpu_to_le32(BIT(2) | (5 << 16) | BIT(21) | (2 << 22));
	buf->table_cmd = cpu_to_le64(lower_32_bits(s->rule_phys));
	ret = ipa25_submit_command(s->dev, s->chans[1], s->table_phys, 10, &uncertain);
	if (ret)
		return ret;
	dma_wmb();
	writel(rule, sram + IPA25_V4_RT + 7 * 4);
	writel(rule, sram + IPA25_V6_RT + 7 * 4);
	writel(wan_rule, sram + IPA25_V4_RT + IPA25_WAN_ROUTE * 4);
	writel(wan_rule, sram + IPA25_V6_RT + IPA25_WAN_ROUTE * 4);
	if (readl(sram + IPA25_V4_RT + 7 * 4) != rule ||
	    readl(sram + IPA25_V6_RT + 7 * 4) != rule ||
	    readl(sram + IPA25_V4_RT + IPA25_WAN_ROUTE * 4) != wan_rule ||
	    readl(sram + IPA25_V6_RT + IPA25_WAN_ROUTE * 4) != wan_rule)
		return -EIO;
	dev_info(s->dev, "IPA07: AP exception route 7 and WAN route 8 installed, modem indices untouched\n");
	return 0;
}

static ssize_t ipa07_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ipa25_live *s = dev_get_drvdata(dev);
	ssize_t pos = 0;
	unsigned int i, p;
	static const u16 regs[] = { 0x70, 0xc0, 0x120, 0x170, 0x1c0, 0x220,
		0x270, 0x2c0, 0x320, 0x370, 0x3c0, 0x420, 0x470, 0x4c0 };
	void __iomem *sram;

	if (!s)
		return -ENODEV;
	sram = s->core + IPA25_SRAM_DIRECT;
	pos += sysfs_emit_at(buf, pos, "ready=%u failed=%u filter_cache=%u count=%u\n",
		READ_ONCE(s->ready), READ_ONCE(s->failed), READ_ONCE(s->filter_cache_valid), READ_ONCE(s->filter_count));
	for (i = 0; i < 2; i++) {
		struct ipa25_live_counters *c = &s->rx_stats[i];
		pos += sysfs_emit_at(buf, pos, "%s submitted=%lld completed=%lld bytes=%lld empty=%lld errors=%lld\n",
			i ? "WAN" : "LAN", atomic64_read(&c->submitted), atomic64_read(&c->completed),
			atomic64_read(&c->bytes), atomic64_read(&c->empty), atomic64_read(&c->errors));
	}
	pos += sysfs_emit_at(buf, pos, "tx_dma=%lld tx_status=%lld tx_exception=%lld wan_invalid=%lld filter_req=%lld filter_notify=%lld\n",
		atomic64_read(&s->tx_dma), atomic64_read(&s->tx_status), atomic64_read(&s->tx_exception),
		atomic64_read(&s->wan_invalid), atomic64_read(&s->filter_req), atomic64_read(&s->filter_notify));
	pos += sysfs_emit_at(buf, pos, "route=%08x filter=%08x\n", readl(s->core + 0x44), readl(s->core + 0x48));
	/* Read-only snapshots: AP pipes, modem producer 6 and consumer 8. */
	for (p = 2; p <= 8; p++) {
		pos += sysfs_emit_at(buf, pos, "ep%u:", p);
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			pos += sysfs_emit_at(buf, pos, " %03x=%08x", regs[i], readl(s->core + regs[i] + 4 * p));
		pos += sysfs_emit_at(buf, pos, "\n");
	}
	for (i = 0; i < 2; i++) {
		u16 flt = i ? IPA25_V6_FLT : IPA25_V4_FLT;
		u16 rt = i ? IPA25_V6_RT : IPA25_V4_RT;
		pos += sysfs_emit_at(buf, pos, "v%u filter bitmap=%08x pipe4=%08x pipe6=%08x routes:",
			i ? 6 : 4, readl(sram + flt), readl(sram + flt + (4 + 2) * 4), readl(sram + flt + (6 + 2) * 4));
		for (p = 0; p < 9; p++)
			pos += sysfs_emit_at(buf, pos, " %u=%08x", p, readl(sram + rt + 4 * p));
		pos += sysfs_emit_at(buf, pos, "\n");
	}
	pos += sysfs_emit_at(buf, pos, "empty_rule=%08x\n", lower_32_bits(s->table_phys + offsetof(struct ipa25_init_buf, empty_rule)));
	return pos;
}
static DEVICE_ATTR_RO(ipa07_stats);

static int ipa25_live_prepare(struct device *dev, void __iomem *core,
			      struct dma_chan **chans)
{
	struct ipa25_live *s;
	unsigned int i;
	int ret;

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->filter_cache = kzalloc(sizeof(*s->filter_cache), GFP_KERNEL);
	if (!s->filter_cache) {
		kfree(s);
		return -ENOMEM;
	}
	s->dma_dev = dmaengine_get_dma_device(chans[1]);
	s->core = core;
	memcpy(s->chans, chans, sizeof(s->chans));
	mutex_init(&s->qmi_lock);
	for (i = 0; i < ARRAY_SIZE(s->rx_stats); i++) {
		atomic64_set(&s->rx_stats[i].submitted, 0);
		atomic64_set(&s->rx_stats[i].completed, 0);
		atomic64_set(&s->rx_stats[i].bytes, 0);
		atomic64_set(&s->rx_stats[i].empty, 0);
		atomic64_set(&s->rx_stats[i].errors, 0);
	}
	atomic64_set(&s->tx_dma, 0);
	atomic64_set(&s->tx_status, 0);
	atomic64_set(&s->tx_exception, 0);
	atomic64_set(&s->wan_invalid, 0);
	atomic64_set(&s->filter_req, 0);
	atomic64_set(&s->filter_notify, 0);
	INIT_WORK(&s->tx_work, ipa25_live_tx_work);
	INIT_WORK(&s->init_work, ipa25_live_init_work);
	INIT_DELAYED_WORK(&s->uc_work, ipa25_live_uc_work);
	s->rx_wq = alloc_ordered_workqueue("h918_ipa_rx", WQ_MEM_RECLAIM);
	if (!s->rx_wq)
		return -ENOMEM;
	s->tables = dma_alloc_coherent(s->dma_dev, sizeof(*s->tables), &s->table_phys, GFP_KERNEL);
	s->pool = dma_alloc_coherent(s->dma_dev, (1 + IPA25_LIVE_RX_SLOTS) * IPA25_LIVE_BUFSZ,
				     &s->pool_phys, GFP_KERNEL);
	s->rule_mem = dma_alloc_coherent(s->dma_dev, PAGE_SIZE, &s->rule_phys, GFP_KERNEL);
	if (!s->tables || !s->pool || !s->rule_mem ||
	    upper_32_bits(s->rule_phys + PAGE_SIZE - 1) ||
	    upper_32_bits(s->table_phys + sizeof(*s->tables) - 1) ||
	    upper_32_bits(s->pool_phys + (1 + IPA25_LIVE_RX_SLOTS) * IPA25_LIVE_BUFSZ - 1))
		return -ENOMEM;
	memset(s->tables, 0, sizeof(*s->tables));
	memset(s->pool, 0, (1 + IPA25_LIVE_RX_SLOTS) * IPA25_LIVE_BUFSZ);
	ret = ipa25_init_tables(dev, core, chans[1], s->tables, s->table_phys);
	if (ret)
		goto fail;
	/* OEM modem SRAM is initialized separately, before handing it to MPSS. */
	for (i = IPA25_MODEM_MEM; i < IPA25_MODEM_MEM + IPA25_MODEM_SIZE; i += 4)
		writel(0, core + IPA25_SRAM_DIRECT + i);
	for (i = IPA25_MODEM_MEM; i < IPA25_MODEM_MEM + IPA25_MODEM_SIZE; i += 4)
		if (readl(core + IPA25_SRAM_DIRECT + i)) {
			ret = -EIO;
			goto fail;
		}
	if (readl(core + IPA25_SRAM_DIRECT + 0x1fbc) != 0xdeadbeef) {
		ret = -EIO;
		goto fail;
	}
	ret = ipa25_live_default_route(s);
	if (ret)
		goto fail;
	ipa25_live_endpoints(s);
	s->initial_uc_response = readl(core + IPA25_SRAM_DIRECT + 8) & 0xff;
	dev_info(dev, "IPA06: initial uC response opcode=%#x\n", s->initial_uc_response);
	s->net = alloc_netdev(sizeof(struct ipa25_live *), "rmnet_ipa%d", NET_NAME_UNKNOWN, ipa25_live_netsetup);
	if (!s->net) {
		ret = -ENOMEM;
		goto fail;
	}
	*(struct ipa25_live **)netdev_priv(s->net) = s;
	SET_NETDEV_DEV(s->net, dev);
	netif_carrier_off(s->net);
	ret = register_netdev(s->net);
	if (ret) {
		free_netdev(s->net);
		s->net = NULL;
		goto fail;
	}
	for (i = 0; i < IPA25_LIVE_RX_SLOTS; i++) {
		struct ipa25_rx_slot *r = &s->rx[i];

		r->live = s;
		r->wan = i >= IPA25_LIVE_RX_SLOTS / 2;
		r->chan = chans[r->wan ? 3 : 0];
		r->data = s->pool + (i + 1) * IPA25_LIVE_BUFSZ;
		r->phys = s->pool_phys + (i + 1) * IPA25_LIVE_BUFSZ;
		INIT_WORK(&r->work, ipa25_live_rx_work);
		ret = ipa25_live_rx_submit(r);
		if (ret)
			goto fail;
	}
	/* Allow BAM tasklets to publish descriptors before QMI service exposure. */
	msleep(30);
	ret = qmi_handle_init(&s->client, IPA_QMI_CLIENT_MAX_RCV_SZ, &ipa25_live_client_ops, NULL);
	if (ret)
		goto fail;
	s->client_up = true;
	ret = qmi_handle_init(&s->server, IPA25_FILTER_MAX_MSG, &ipa25_live_server_ops, ipa25_live_handlers);
	if (ret)
		goto fail;
	s->server_up = true;
	ret = qmi_add_server(&s->server, IPA25_LIVE_SVC, 1, 1);
	if (ret)
		goto fail;
	ret = qmi_add_lookup(&s->client, IPA25_LIVE_SVC, 1, 2);
	if (ret)
		goto fail;
	dev_set_drvdata(dev, s);
	ret = device_create_file(dev, &dev_attr_ipa07_stats);
	if (ret)
		dev_warn(dev, "IPA07: stats attribute creation failed: %d\n", ret);
	schedule_delayed_work(&s->uc_work, msecs_to_jiffies(250));
	dev_info(dev, "IPA07: ARMED: persistent tables, LAN/WAN RX buffers, %s carrier-off, QMI service 49:1:1; start MPSS now\n", s->net->name);
	return 0;
fail:
	ipa25_live_fail(s, "persistent initialization failed");
	return ret;
}
#endif

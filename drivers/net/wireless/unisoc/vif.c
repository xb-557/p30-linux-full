// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Otto Pflüger
 */

#include "cmd.h"
#include "txrx.h"
#include "vif.h"

static int sc23xx_iftype_to_mode(enum nl80211_iftype iftype,
				 enum sc23xx_vif_mode *mode,
				 u8 *idx)
{
	switch (iftype) {
	case NL80211_IFTYPE_STATION:
		*mode = SC23XX_MODE_STATION;
		*idx = SC23XX_VIF_STA;
		break;
	case NL80211_IFTYPE_AP:
		*mode = SC23XX_MODE_AP;
		*idx = SC23XX_VIF_AP;
		break;
	case NL80211_IFTYPE_P2P_DEVICE:
		*mode = SC23XX_MODE_P2P_DEVICE;
		*idx = SC23XX_VIF_P2P_DEVICE;
		break;
	case NL80211_IFTYPE_P2P_CLIENT:
		*mode = SC23XX_MODE_P2P_CLIENT;
		*idx = SC23XX_VIF_AP;
		break;
	case NL80211_IFTYPE_P2P_GO:
		*mode = SC23XX_MODE_P2P_GO;
		*idx = SC23XX_VIF_AP;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const char *sc23xx_vif_idx_to_string(u8 idx)
{
	switch (idx) {
	case SC23XX_VIF_STA:
		return "STA";
	case SC23XX_VIF_AP:
		return "AP, P2P or 2nd STA";
	case SC23XX_VIF_P2P_DEVICE:
		return "P2P device";
	default:
		break;
	}

	return "unknown type";
}

/* ndo_stop cannot report a failed firmware CLOSE to the networking core.
 * Keep the old context ID and mode even if the netdev is deleted. Never
 * publish a new generation before the last owner has released the rings.
 */
static int sc23xx_finish_close(struct sc23xx_dev *sdev)
{
	bool recovered = false;
	int i, ret = 0;

	mutex_lock(&sdev->submit_lock);
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		if (!sdev->pending_close[i])
			continue;

		ret = sc23xx_cmd_close_ctx(sdev, i, sdev->pending_close[i]);
		if (ret)
			goto out;

		sdev->pending_close[i] = 0;
		recovered = true;
	}
	if (recovered && !atomic_read(&sdev->open_count))
		sc23xx_free_txrx_buffers(sdev);
out:
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

static int sc23xx_close(struct net_device *ndev);

static int sc23xx_open(struct net_device *ndev)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	int ret;

	ret = sc23xx_finish_close(vif->sdev);
	if (ret)
		return ret;

	/* Restore the original carrier state when switching back to STA. */
	vif->ap_igtk = 0;
	if (vif->mode == SC23XX_MODE_AP)
		netif_carrier_off(ndev);
	else
		netif_carrier_on(ndev);
	ret = sc23xx_cmd_open(vif, ndev->dev_addr);
	if (ret)
		return ret;

	spin_lock_irq(&vif->sdev->tx_buf_lock);
	if (vif->sdev->tx_blocked)
		netif_stop_queue(ndev);
	else
		netif_start_queue(ndev);
	set_bit(SC23XX_FLAG_OPENED, &vif->flags);
	spin_unlock_irq(&vif->sdev->tx_buf_lock);

	atomic_inc(&vif->sdev->open_count);
	wake_up(&vif->sdev->tx_wait);

	ret = sc23xx_cmd_set_regdom(vif->sdev);
	if (ret) {
		wiphy_err(vif->sdev->wiphy,
			  "failed to send initial regdomain to firmware\n");
		netif_stop_queue(ndev);
		sc23xx_close(ndev);
		return ret;
	}

	return 0;
}

static int sc23xx_close(struct net_device *ndev)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	int ret;

	flush_work(&vif->sdev->special_tx_work);
	flush_workqueue(vif->sdev->evt_wq);
	cancel_delayed_work_sync(&vif->scan_timeout);
	sc23xx_notify_scan_done(vif, true);
	cancel_work_sync(&vif->mc_work);
	mutex_lock(&vif->sdev->submit_lock);
	ret = sc23xx_cmd_close(vif);
	if (ret) {
		vif->sdev->pending_close[vif->idx] = vif->mode;
		netdev_warn(ndev, "CLOSE ctx=%u failed: %d, retaining DMA (tx=%u rx=%d)\n",
			    vif->idx, ret, READ_ONCE(vif->sdev->tx_buf_count),
			    atomic_read(&vif->sdev->rx_buf_count));
	}

	clear_bit(SC23XX_FLAG_OPENED, &vif->flags);
	if (atomic_dec_return(&vif->sdev->open_count) == 0) {
		vif->sdev->tx_generation++;
		if (!memchr_inv(vif->sdev->pending_close, 0,
				sizeof(vif->sdev->pending_close)))
			sc23xx_free_txrx_buffers(vif->sdev);
	}
	mutex_unlock(&vif->sdev->submit_lock);

	return 0;
}

static void sc23xx_multicast_work(struct work_struct *work)
{
	struct sc23xx_vif *vif = container_of(work, struct sc23xx_vif, mc_work);
	struct net_device *ndev = vif->wdev.netdev;
	int ret;

	if (vif->mode == SC23XX_MODE_AP || !vif->sdev->max_mc_mac_addrs ||
	    !test_bit(SC23XX_FLAG_OPENED, &vif->flags))
		return;

	if (vif->mode == SC23XX_MODE_STATION &&
	    READ_ONCE(vif->state) != SC23XX_STATE_CONNECTED)
		return;

	ret = sc23xx_cmd_set_multicast(vif);
	if (ret)
		netdev_info_once(ndev,
				 "firmware rejected multicast list: %d\n", ret);
}

static void sc23xx_set_multicast(struct net_device *ndev)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);

	schedule_work(&vif->mc_work);
}

static int sc23xx_set_mac_addr(struct net_device *ndev, void *addr)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	struct sockaddr *sa = addr;
	int ret;

	if (test_bit(SC23XX_FLAG_OPENED, &vif->flags)) {
		ret = sc23xx_cmd_set_mac_addr(vif, sa->sa_data);
		if (ret)
			return ret;
	}

	eth_commit_mac_addr_change(ndev, addr);

	return 0;
}

static netdev_tx_t sc23xx_start_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);

	/* Both the command path and the single DMA mapping need a
	 * contiguous frame. No hardware checksum feature is advertised.
	 */
	if (READ_ONCE(vif->state) != SC23XX_STATE_CONNECTED ||
	    skb->len < ETH_HLEN || skb_linearize(skb) ||
	    skb_cow_head(skb, ndev->needed_headroom) ||
	    (skb->ip_summed == CHECKSUM_PARTIAL && skb_checksum_help(skb))) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;

	if (sc23xx_tx_special_data(vif, skb))
		return NETDEV_TX_OK;

	sc23xx_tx_prepare(vif, skb);
	sc23xx_tx_data(vif->sdev, skb);

	return NETDEV_TX_OK;
}

static void sc23xx_scan_timeout_work(struct work_struct *work)
{
	struct sc23xx_vif *vif = container_of(work, struct sc23xx_vif, scan_timeout.work);

	mutex_lock(&vif->scan_lock);
	if (vif->scan_req && !vif->scan_aborting) {
		vif->scan_aborting = true;
		netdev_warn(vif->wdev.netdev, "scan timed out, aborting\n");
		sc23xx_cmd_abort_scan(vif);
	}
	mutex_unlock(&vif->scan_lock);
	sc23xx_notify_scan_done(vif, true);
}

static void sc23xx_ip_notify_work(struct work_struct *work)
{
	struct sc23xx_vif *vif = container_of(work, struct sc23xx_vif, ip_notify_work);
	__be32 addr = READ_ONCE(vif->ipv4_addr);

	if (!addr || !test_bit(SC23XX_FLAG_OPENED, &vif->flags) ||
	    vif->state != SC23XX_STATE_CONNECTED)
		return;

	sc23xx_cmd_notify_ip_acquired(vif, (const u8 *)&addr, sizeof(addr));
}

static void sc23xx_tx_timeout(struct net_device *ndev, unsigned int txqueue)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	struct sc23xx_dev *sdev = vif->sdev;
	unsigned long flags;

	netdev_warn(ndev, "TX timeout (q=%u tx_bufs=%u blocked=%d rx_bufs=%d pwr=%d)\n",
		    txqueue, sdev->tx_buf_count, sdev->tx_blocked,
		    atomic_read(&sdev->rx_buf_count), sdev->pwr_state);
	spin_lock_irqsave(&sdev->tx_buf_lock, flags);
	if (sdev->tx_blocked && sdev->tx_buf_count < 160) {
		sdev->tx_blocked = false;
		netif_wake_queue(ndev);
	}
	spin_unlock_irqrestore(&sdev->tx_buf_lock, flags);
	wake_up(&sdev->tx_wait);
}

static const struct net_device_ops sc23xx_netdev_ops = {
	.ndo_open = sc23xx_open,
	.ndo_stop = sc23xx_close,
	.ndo_start_xmit = sc23xx_start_xmit,
	.ndo_set_mac_address = sc23xx_set_mac_addr,
	.ndo_set_rx_mode = sc23xx_set_multicast,
	.ndo_tx_timeout = sc23xx_tx_timeout,
};

struct sc23xx_vif *sc23xx_vif_new(struct sc23xx_dev *sdev, const char *name,
				  enum nl80211_iftype iftype)
{
	struct wireless_dev *wdev;
	struct net_device *ndev;
	struct sc23xx_vif *vif;
	u8 mac_addr[ETH_ALEN];
	int i, ret;

	ndev = alloc_netdev(sizeof(*vif), name, NET_NAME_UNKNOWN, ether_setup);
	if (!ndev)
		return ERR_PTR(-ENOMEM);

	vif = netdev_priv(ndev);
	mutex_init(&vif->scan_lock);
	vif->sdev = sdev;

	INIT_WORK(&vif->mc_work, sc23xx_multicast_work);
	INIT_DELAYED_WORK(&vif->scan_timeout, sc23xx_scan_timeout_work);
	INIT_WORK(&vif->ip_notify_work, sc23xx_ip_notify_work);

	ret = sc23xx_iftype_to_mode(iftype, &vif->mode, &vif->idx);
	if (ret)
		goto err_free_netdev;

	mutex_lock(&sdev->vif_lock);
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		struct sc23xx_vif *other_vif;
		
		other_vif = srcu_dereference_check(sdev->vif[i],
					&sdev->vif_srcu,
					lockdep_is_held(&sdev->vif_lock));
		if (other_vif && !test_bit(SC23XX_FLAG_USE_ALT_MAC,
					   &other_vif->flags))
			set_bit(SC23XX_FLAG_USE_ALT_MAC, &vif->flags);
	}
	/* AP interface may also act as second STA interface */
	if (rcu_access_pointer(sdev->vif[vif->idx]) &&
	    vif->idx == SC23XX_VIF_STA) {
		vif->idx = SC23XX_VIF_AP;
		vif->mode = SC23XX_MODE_STATION_SECOND;
	}
	if (rcu_access_pointer(sdev->vif[vif->idx])) {
		wiphy_err(sdev->wiphy, "%s interface already exists\n",
			  sc23xx_vif_idx_to_string(vif->idx));
		mutex_unlock(&sdev->vif_lock);
		ret = -EINVAL;
		goto err_free_netdev;
	}
	rcu_assign_pointer(sdev->vif[vif->idx], vif);
	mutex_unlock(&sdev->vif_lock);

	wdev = &vif->wdev;
	wdev->wiphy = sdev->wiphy;
	wdev->netdev = ndev;
	wdev->iftype = iftype;

	SET_NETDEV_DEV(ndev, wiphy_dev(sdev->wiphy));
	ndev->needs_free_netdev = true;
	ndev->ieee80211_ptr = wdev;
	ndev->netdev_ops = &sc23xx_netdev_ops;
	ndev->watchdog_timeo = 10 * HZ;
	ndev->needed_headroom = sizeof(struct sc23xx_tx_data_hdr) + ETH_HLEN;
	if (sdev->use_dma)
		ndev->needed_headroom += sizeof(struct sc23xx_addr);

	memcpy(mac_addr, sdev->mac_addr, ETH_ALEN);
	if (test_bit(SC23XX_FLAG_USE_ALT_MAC, &vif->flags))
		mac_addr[5] ^= 0x70;
	eth_hw_addr_set(ndev, mac_addr);

	ret = cfg80211_register_netdevice(ndev);
	if (ret)
		goto err_remove_vif;

	return vif;

err_remove_vif:
	mutex_lock(&sdev->vif_lock);
	sdev->vif[vif->idx] = NULL;
	mutex_unlock(&sdev->vif_lock);
err_free_netdev:
	free_netdev(ndev);
	return ERR_PTR(ret);
}

int sc23xx_vif_reopen(struct sc23xx_vif *vif, enum nl80211_iftype iftype)
{
	struct sc23xx_dev *sdev = vif->sdev;
	enum sc23xx_vif_mode mode;
	u8 idx;
	int ret;

	if (vif->wdev.iftype == iftype)
		return 0;
	ret = sc23xx_iftype_to_mode(iftype, &mode, &idx);
	if (ret)
		return ret;

	/* As for other fullmac drivers, require link down for a type change.
	 * ndo_stop/ndo_open own firmware CLOSE/OPEN and open_count. */
	if (netif_running(vif->wdev.netdev) ||
	    test_bit(SC23XX_FLAG_OPENED, &vif->flags))
		return -EBUSY;

	mutex_lock(&sdev->vif_lock);
	if (idx == SC23XX_VIF_STA && rcu_access_pointer(sdev->vif[idx])) {
		idx = SC23XX_VIF_AP;
		mode = SC23XX_MODE_STATION_SECOND;
	}
	if (idx != vif->idx && rcu_access_pointer(sdev->vif[idx])) {
		mutex_unlock(&sdev->vif_lock);
		return -EBUSY;
	}
	rcu_assign_pointer(sdev->vif[vif->idx], NULL);
	synchronize_srcu(&sdev->vif_srcu);
	vif->idx = idx;
	vif->mode = mode;
	vif->wdev.iftype = iftype;
	rcu_assign_pointer(sdev->vif[idx], vif);
	mutex_unlock(&sdev->vif_lock);
	return 0;
}

void sc23xx_notify_scan_done(struct sc23xx_vif *vif, bool aborted)
{
	struct cfg80211_scan_info scan_info = { .aborted = aborted };

	mutex_lock(&vif->scan_lock);
	if (vif->scan_req) {
		cancel_delayed_work(&vif->scan_timeout);
		scan_info.aborted |= vif->scan_aborting;
		cfg80211_scan_done(vif->scan_req, &scan_info);
		vif->scan_req = NULL;
	}
	mutex_unlock(&vif->scan_lock);
}

struct sc23xx_vif *sc23xx_get_vif(struct sc23xx_dev *sdev, int idx)
{
	struct sc23xx_vif *vif = NULL;

	if (idx < SC23XX_VIF_NUM)
		vif = srcu_dereference(sdev->vif[idx], &sdev->vif_srcu);

	if (!vif)
		wiphy_warn(sdev->wiphy, "invalid interface index %d\n", idx);

	return vif;
}

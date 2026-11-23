// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Otto Pflüger
 */

#include <linux/firmware.h>
#include <linux/nvmem-consumer.h>
#include <linux/rtnetlink.h>

#include "sc23xx.h"

#include "cmd.h"
#include "txrx.h"
#include "vif.h"

#define SC23XX_CONFIG_MAGIC 0x4353	/* "SC" (little-endian) */

#define CHAN2G(_idx, _freq) { \
	.band = NL80211_BAND_2GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_idx), \
	.max_power = 30, \
}

#define CHAN5G(_idx, _freq) { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_idx), \
	.max_power = 30, \
}

#define RATE(_bitrate) { \
	.bitrate = (_bitrate), \
	.hw_value = (_bitrate / 10), \
}

#define RATE_EXT(_idx, _bitrate) { \
	.bitrate = (_bitrate), \
	.hw_value = 0x80 + (_idx), \
}

static struct ieee80211_channel sc23xx_2ghz_channels[] = {
	CHAN2G(1, 2412), CHAN2G(2, 2417), CHAN2G(3, 2422),
	CHAN2G(4, 2427), CHAN2G(5, 2432), CHAN2G(6, 2437),
	CHAN2G(7, 2442), CHAN2G(8, 2447), CHAN2G(9, 2452),
	CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472), CHAN2G(14, 2484),
};

static struct ieee80211_rate sc23xx_rates[] = {
	RATE(10), RATE(20), RATE(55), RATE(110),
	RATE(60), RATE(90), RATE(120), RATE(180),
	RATE(240), RATE(360), RATE(480), RATE(540),

	RATE_EXT(0, 65), RATE_EXT(1, 130),
	RATE_EXT(2, 195), RATE_EXT(3, 260),
	RATE_EXT(4, 390), RATE_EXT(5, 520),
	RATE_EXT(6, 585), RATE_EXT(7, 650),

	RATE_EXT(8, 130), RATE_EXT(9, 260),
	RATE_EXT(10, 390), RATE_EXT(11, 520),
	RATE_EXT(12, 780), RATE_EXT(13, 1040),
	RATE_EXT(14, 1170), RATE_EXT(15, 1300),
};

static struct ieee80211_channel sc23xx_5ghz_channels[] = {
	CHAN5G(36, 5180), CHAN5G(40, 5200), CHAN5G(44, 5220),
	CHAN5G(48, 5240), CHAN5G(52, 5260), CHAN5G(56, 5280),
	CHAN5G(60, 5300), CHAN5G(64, 5320), CHAN5G(100, 5500),
	CHAN5G(104, 5520), CHAN5G(108, 5540), CHAN5G(112, 5560),
	CHAN5G(116, 5580), CHAN5G(120, 5600), CHAN5G(124, 5620),
	CHAN5G(128, 5640), CHAN5G(132, 5660), CHAN5G(136, 5680),
	CHAN5G(140, 5700), CHAN5G(144, 5720), CHAN5G(149, 5745),
	CHAN5G(153, 5765), CHAN5G(157, 5785), CHAN5G(161, 5805),
	CHAN5G(165, 5825),
};

static const u32 sc23xx_cipher_suites[] = {
	WLAN_CIPHER_SUITE_WEP40,
	WLAN_CIPHER_SUITE_WEP104,
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_SMS4,
	WLAN_CIPHER_SUITE_AES_CMAC,
	WLAN_CIPHER_SUITE_GCMP_256,
};

static const struct ieee80211_txrx_stypes sc23xx_mgmt_stypes[NUM_NL80211_IFTYPES] = {
	[NL80211_IFTYPE_STATION] = {
		.tx = 0xffff,
		.rx = BIT(IEEE80211_STYPE_ACTION >> 4) |
		BIT(IEEE80211_STYPE_PROBE_REQ >> 4)
	},
	[NL80211_IFTYPE_AP] = {
		.tx = 0xffff,
		.rx = BIT(IEEE80211_STYPE_ASSOC_REQ >> 4) |
		BIT(IEEE80211_STYPE_REASSOC_REQ >> 4) |
		BIT(IEEE80211_STYPE_PROBE_REQ >> 4) |
		BIT(IEEE80211_STYPE_DISASSOC >> 4) |
		BIT(IEEE80211_STYPE_AUTH >> 4) |
		BIT(IEEE80211_STYPE_DEAUTH >> 4) |
		BIT(IEEE80211_STYPE_ACTION >> 4)
	},
};

/*
 * The WCN children are descendants of the SDIO function. cfg80211 therefore
 * completes the WLAN handshake before WCN suspends the bus, and resumes it
 * after WCN has restored SDIO and awakened CP2.
 */
int sc23xx_set_suspend(struct sc23xx_dev *sdev, bool suspend)
{
	struct sc23xx_vif *vif;
	int ret = 0, err, srcu_idx, i;

	srcu_idx = srcu_read_lock(&sdev->vif_srcu);
	if (suspend) {
		for (i = 0; i < SC23XX_VIF_NUM; i++) {
			vif = srcu_dereference(sdev->vif[i], &sdev->vif_srcu);
			if (!vif)
				continue;
			ret = sc23xx_vif_wait_scan(vif);
			if (ret)
				goto out;
		}
	}
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		vif = srcu_dereference(sdev->vif[i], &sdev->vif_srcu);
		if (vif && test_bit(SC23XX_FLAG_OPENED, &vif->flags)) {
			err = sc23xx_cmd_set_suspend(vif, suspend);
			if (err && !ret)
				ret = err;
			if (err && suspend)
				break;
		}
	}
	if (ret && suspend) {
		/* Resume all attempted interfaces when suspend must be aborted. */
		for (; i >= 0; i--) {
			vif = srcu_dereference(sdev->vif[i], &sdev->vif_srcu);
			if (vif && test_bit(SC23XX_FLAG_OPENED, &vif->flags)) {
				err = sc23xx_cmd_set_suspend(vif, false);
				if (err)
					wiphy_warn(sdev->wiphy,
						   "suspend rollback failed for vif %d: %d\n",
						   i, err);
			}
		}
	}
out:
	srcu_read_unlock(&sdev->vif_srcu, srcu_idx);

	return ret;
}
EXPORT_SYMBOL_GPL(sc23xx_set_suspend);

#ifdef CONFIG_PM_SLEEP
static const struct wiphy_wowlan_support sc23xx_wowlan_support = {
	.flags = WIPHY_WOWLAN_ANY,
};

static int sc23xx_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wow)
{
	return sc23xx_set_suspend(wiphy_priv(wiphy), true);
}

static int sc23xx_resume(struct wiphy *wiphy)
{
	return sc23xx_set_suspend(wiphy_priv(wiphy), false);
}
#endif

static int sc23xx_scan(struct wiphy *wiphy, struct cfg80211_scan_request *request)
{
	struct sc23xx_vif *vif = netdev_priv(request->wdev->netdev);
	int ret;

	mutex_lock(&vif->scan_lock);
	if (vif->scan_req) {
		mutex_unlock(&vif->scan_lock);
		return -EBUSY;
	}

	reinit_completion(&vif->scan_done);
	vif->scan_req = request;
	mutex_unlock(&vif->scan_lock);

	if (request->ie_len > 0) {
		ret = sc23xx_cmd_set_probe_req_ie(vif, request->ie,
						  request->ie_len);
		if (ret)
			goto err_drop;
	}

	ret = sc23xx_cmd_scan(vif, request);
	if (ret)
		goto err_drop;

	return 0;

err_drop:
	/*
	 * cfg80211 owns the request again the moment ->scan() returns an
	 * error, so drop our pointer rather than handing it back later
	 * through cfg80211_scan_done().
	 */
	mutex_lock(&vif->scan_lock);
	if (vif->scan_req == request) {
		vif->scan_req = NULL;
		complete_all(&vif->scan_done);
	}
	mutex_unlock(&vif->scan_lock);
	return ret;
}

static void sc23xx_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct sc23xx_vif *vif = netdev_priv(wdev->netdev);

	sc23xx_cmd_abort_scan(vif);
}

static int sc23xx_connect(struct wiphy *wiphy, struct net_device *netdev,
			  struct cfg80211_connect_params *sme)
{
	struct sc23xx_vif *vif = netdev_priv(netdev);
	int ret;

	ret = sc23xx_cmd_connect(vif, sme);
	if (ret)
		wiphy_warn(wiphy, "connect request failed: %d (auth %u, WPA %#x, MFP %u)\n",
			   ret, sme->auth_type, sme->crypto.wpa_versions, sme->mfp);

	return ret;
}

static int sc23xx_disconnect(struct wiphy *wiphy, struct net_device *netdev,
			     u16 reason_code)
{
	struct sc23xx_vif *vif = netdev_priv(netdev);

	return sc23xx_cmd_disconnect(vif, reason_code);
}

static int sc23xx_add_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			  u8 key_index, bool pairwise, const u8 *mac_addr,
			  struct key_params *params)
{
	struct sc23xx_vif *vif = netdev_priv(wdev->netdev);

	return sc23xx_cmd_add_key(vif, key_index, pairwise, mac_addr, params);
}

static int sc23xx_del_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link_id,
			  u8 key_index, bool pairwise, const u8 *mac_addr)
{
	struct sc23xx_vif *vif = netdev_priv(wdev->netdev);

	if (!test_bit(SC23XX_FLAG_OPENED, &vif->flags))
		return 0;

	return sc23xx_cmd_del_key(vif, key_index, pairwise, mac_addr);
}

static int sc23xx_set_default_key(struct wiphy *wiphy, struct net_device *netdev,
				  int link_id, u8 key_index, bool unicast,
				  bool multicast)
{
	struct sc23xx_vif *vif = netdev_priv(netdev);

	return sc23xx_cmd_set_def_key(vif, key_index);
}

static struct wireless_dev *sc23xx_add_virtual_intf(struct wiphy *wiphy,
						    const char *name,
						    unsigned char name_assign_type,
						    enum nl80211_iftype type,
						    struct vif_params *params)
{
	struct sc23xx_dev *sdev = wiphy_priv(wiphy);
	struct sc23xx_vif *vif;

	vif = sc23xx_vif_new(sdev, name, type);
	if (IS_ERR(vif))
		return ERR_CAST(vif);

	return &vif->wdev;
}

static int sc23xx_del_virtual_intf(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct sc23xx_vif *vif = netdev_priv(wdev->netdev);
	struct sc23xx_dev *sdev = wiphy_priv(wiphy);

	mutex_lock(&sdev->vif_lock);
	rcu_assign_pointer(sdev->vif[vif->idx], NULL);
	mutex_unlock(&sdev->vif_lock);
	synchronize_srcu(&sdev->vif_srcu);

	cancel_work_sync(&vif->mc_work);

	cfg80211_unregister_wdev(wdev);

	return 0;
}

static int sc23xx_change_virtual_intf(struct wiphy *wiphy, struct net_device *ndev,
				      enum nl80211_iftype type,
				      struct vif_params *params)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);

	return sc23xx_vif_reopen(vif, type);
}

static int sc23xx_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			  struct cfg80211_mgmt_tx_params *params, u64 *cookie)
{
	struct sc23xx_vif *vif = netdev_priv(wdev->netdev);

	return sc23xx_cmd_mgmt_tx(vif, params, cookie);
}

static int sc23xx_set_power_mgmt(struct wiphy *wiphy, struct net_device *ndev,
				 bool enabled, int timeout)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	struct sc23xx_dev *sdev = vif->sdev;
	bool old_fw_power_save;
	enum sc23xx_pwr_state old_pwr_state;
	int ret;

	if (!sdev->bus_ops->tx_kick)
		return sc23xx_cmd_set_power_save(vif, enabled);

	mutex_lock(&sdev->pwr_state_lock);
	old_fw_power_save = sdev->fw_power_save;
	old_pwr_state = sdev->pwr_state;

	/* A suspended CP2 must be awake before changing its power-save mode. */
	if (!enabled && sdev->pwr_state == SC23XX_PWR_SUSPENDED) {
		ret = sc23xx_cmd_wakeup_fw(vif);
		if (ret) {
			mutex_unlock(&sdev->pwr_state_lock);
			return ret;
		}
		sdev->pwr_state = SC23XX_PWR_ACTIVE;
	}

	/* Publish the new policy before the firmware can send another sleep event. */
	sdev->fw_power_save = enabled;
	if (!enabled)
		sdev->pwr_state = SC23XX_PWR_ACTIVE;
	mutex_unlock(&sdev->pwr_state_lock);

	ret = sc23xx_cmd_set_power_save(vif, enabled);
	if (!ret)
		return ret;

	mutex_lock(&sdev->pwr_state_lock);
	sdev->fw_power_save = old_fw_power_save;
	sdev->pwr_state = old_pwr_state;
	mutex_unlock(&sdev->pwr_state_lock);

	return ret;
}

static int sc23xx_sched_scan_start(struct wiphy *wiphy, struct net_device *ndev,
				   struct cfg80211_sched_scan_request *request)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	int ret;

	if (test_and_set_bit(SC23XX_FLAG_SCHED_SCAN, &vif->flags))
		return -EBUSY;

	ret = sc23xx_cmd_sched_scan_start(vif, request);
	if (ret) {
		clear_bit(SC23XX_FLAG_SCHED_SCAN, &vif->flags);
		return ret;
	}

	return 0;
}

static int sc23xx_sched_scan_stop(struct wiphy *wiphy, struct net_device *ndev,
				  u64 reqid)
{
	struct sc23xx_vif *vif = netdev_priv(ndev);
	int ret;

	ret = sc23xx_cmd_sched_scan_stop(vif);
	if (ret)
		return ret;

	clear_bit(SC23XX_FLAG_SCHED_SCAN, &vif->flags);

	return 0;
}

static int sc23xx_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			      const u8 *mac, struct station_info *sinfo)
{
	struct sc23xx_vif *vif = container_of(wdev, struct sc23xx_vif, wdev);

	if (vif->wdev.iftype != NL80211_IFTYPE_STATION &&
	    vif->wdev.iftype != NL80211_IFTYPE_P2P_CLIENT)
		return -EOPNOTSUPP;
	if (vif->state != SC23XX_STATE_CONNECTED ||
	    !ether_addr_equal(mac, vif->bssid))
		return -ENOENT;
	return sc23xx_cmd_get_station(vif, sinfo);
}

static int sc23xx_dump_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			       int idx, u8 *mac, struct station_info *sinfo)
{
	struct sc23xx_vif *vif = container_of(wdev, struct sc23xx_vif, wdev);

	if (idx)
		return -ENOENT;
	ether_addr_copy(mac, vif->bssid);
	return sc23xx_get_station(wiphy, wdev, mac, sinfo);
}

static const struct cfg80211_ops sc23xx_ops = {
#ifdef CONFIG_PM_SLEEP
	.suspend = sc23xx_suspend,
	.resume = sc23xx_resume,
#endif
	.scan = sc23xx_scan,
	.abort_scan = sc23xx_abort_scan,
	.connect = sc23xx_connect,
	.disconnect = sc23xx_disconnect,
	.add_key = sc23xx_add_key,
	.del_key = sc23xx_del_key,
	.set_default_key = sc23xx_set_default_key,
	.add_virtual_intf = sc23xx_add_virtual_intf,
	.del_virtual_intf = sc23xx_del_virtual_intf,
	.change_virtual_intf = sc23xx_change_virtual_intf,
	.mgmt_tx = sc23xx_mgmt_tx,
	.set_power_mgmt = sc23xx_set_power_mgmt,
	.get_station = sc23xx_get_station,
	.dump_station = sc23xx_dump_station,
	.sched_scan_start = sc23xx_sched_scan_start,
	.sched_scan_stop = sc23xx_sched_scan_stop,
	/*
	 * GTK rekey offload (.set_rekey_data) is deliberately not advertised:
	 * the marlin3_lite firmware asserts on CMD_KEY/SUBCMD_REKEY (resets CP2
	 * right after the 4-way handshake). Rekeying is handled in-host instead.
	 */
};

static void sc23xx_reg_notify(struct wiphy *wiphy,
			      struct regulatory_request *request)
{
	struct sc23xx_dev *sdev = wiphy_priv(wiphy);
	struct sc23xx_vif *vif;
	int ret = 0, srcu_idx, i;

	memcpy(sdev->country_code, request->alpha2, 2);

	srcu_idx = srcu_read_lock(&sdev->vif_srcu);
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		vif = srcu_dereference(sdev->vif[i], &sdev->vif_srcu);
		if (vif && test_bit(SC23XX_FLAG_OPENED, &vif->flags)) {
			ret = sc23xx_cmd_set_regdom(sdev);
			break;
		}
	}
	srcu_read_unlock(&sdev->vif_srcu, srcu_idx);

	if (ret)
		wiphy_err(wiphy,
			  "failed to send new regdomain to firmware: %d\n",
			  ret);
}

void sc23xx_wakeup_fw(struct sc23xx_dev *sdev)
{
	struct sc23xx_vif *vif;
	int ret = 0, srcu_idx, i;

	srcu_idx = srcu_read_lock(&sdev->vif_srcu);
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		vif = srcu_dereference(sdev->vif[i], &sdev->vif_srcu);
		if (vif && test_bit(SC23XX_FLAG_OPENED, &vif->flags)) {
			ret = sc23xx_cmd_wakeup_fw(vif);
			break;
		}
	}
	srcu_read_unlock(&sdev->vif_srcu, srcu_idx);

	if (ret)
		wiphy_err(sdev->wiphy, "failed to wake up firmware\n");
}
EXPORT_SYMBOL_GPL(sc23xx_wakeup_fw);

/* Read the SoC's 64-bit die UID from the two efuse nvmem cells (uid-end@58
 * and uid-start@5c, contiguous) - the same pair btsprd_hci uses to derive the
 * Bluetooth address. Propagates -EPROBE_DEFER if the nvmem provider isn't
 * ready yet.
 */
static int sc23xx_read_uid(struct device *dev, u8 uid[8])
{
	static const char * const names[2] = { "uid-end", "uid-start" };
	struct nvmem_cell *cell;
	size_t len;
	void *buf;
	int i;

	for (i = 0; i < 2; i++) {
		cell = nvmem_cell_get(dev, names[i]);
		if (IS_ERR(cell))
			return PTR_ERR(cell);

		buf = nvmem_cell_read(cell, &len);
		nvmem_cell_put(cell);
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		if (len < 4) {
			kfree(buf);
			return -EINVAL;
		}

		memcpy(uid + i * 4, buf, 4);
		kfree(buf);
	}

	return 0;
}

/* Derive a stable per-unit address from the die UID, so the interface keeps
 * the same MAC across reboots instead of being randomised on every probe.
 *
 * The fold mirrors btsprdsdio_setup_bdaddr(), but XORs the last byte so the
 * Wi-Fi and Bluetooth addresses differ despite sharing a UID. 0x70 is
 * deliberately avoided there: vif.c already uses it to spin the secondary
 * interface's address off this one.
 */
static int sc23xx_mac_addr_from_uid(struct device *dev, u8 *addr)
{
	u8 uid[8];
	int ret;

	ret = sc23xx_read_uid(dev, uid);
	if (ret)
		return ret;

	/* fold all 8 UID bytes into the 6-byte address */
	addr[0] = uid[0] ^ uid[6];
	addr[1] = uid[1] ^ uid[7];
	addr[2] = uid[2];
	addr[3] = uid[3];
	addr[4] = uid[4];
	addr[5] = uid[5] ^ 0x0f;

	/* Unlike bdaddr_t, a MAC is big-endian: addr[0] is the MSB. Force a
	 * locally-administered unicast address (bit1 = 1, bit0 = 0), which also
	 * guarantees the result passes is_valid_ether_addr().
	 */
	addr[0] = (addr[0] & 0xfe) | 0x02;

	return 0;
}

void *sc23xx_alloc_device(struct device *dev, size_t size,
			  const struct sc23xx_bus_ops *bus_ops)
{
	struct sc23xx_dev *sdev;
	struct wiphy *wiphy;
	int ret;
	int i;

	wiphy = wiphy_new(&sc23xx_ops, size);
	if (!wiphy) {
		dev_err(dev, "failed to allocate wiphy\n");
		return ERR_PTR(-ENOMEM);
	}

	set_wiphy_dev(wiphy, dev);

	sdev = wiphy_priv(wiphy);
	sdev->wiphy = wiphy;
	sdev->bus_ops = bus_ops;
	sdev->fw_power_save = true;
	ret = device_get_mac_address(dev, sdev->mac_addr);
	if (ret || !is_valid_ether_addr(sdev->mac_addr)) {
		eth_zero_addr(sdev->mac_addr);
		ret = sc23xx_mac_addr_from_uid(dev, sdev->mac_addr);
		if (ret == -EPROBE_DEFER) {
			wiphy_free(wiphy);
			return ERR_PTR(ret);
		}
		if (ret)
			dev_warn(dev, "no chip UID for MAC derivation (%d)\n",
				 ret);
		else
			dev_info(dev, "UID-derived MAC address %pM\n", sdev->mac_addr);
	}

	/* Scan completion and power-save events must run during suspend. */
	sdev->evt_wq = alloc_ordered_workqueue("%s-events", 0,
					       wiphy_name(wiphy));
	if (!sdev->evt_wq) {
		wiphy_err(sdev->wiphy, "failed to allocate event workqueue\n");
		wiphy_free(sdev->wiphy);
		return ERR_PTR(-ENOMEM);
	}

	mutex_init(&sdev->pwr_state_lock);
	mutex_init(&sdev->cmd_lock);
	mutex_init(&sdev->vif_lock);
	init_srcu_struct(&sdev->vif_srcu);
	spin_lock_init(&sdev->sta_lock);
	spin_lock_init(&sdev->tx_queue_lock);
	spin_lock_init(&sdev->tx_buf_lock);
	spin_lock_init(&sdev->rx_buf_lock);
	init_waitqueue_head(&sdev->rsp_wait);
	init_waitqueue_head(&sdev->tx_wait);
	skb_queue_head_init(&sdev->rsp_q);
	INIT_LIST_HEAD(&sdev->tx_queue);
	INIT_LIST_HEAD(&sdev->tx_buf_cache);
	hash_init(sdev->tx_buf_table);
	hash_init(sdev->rx_buf_table);

	memcpy(sdev->country_code, "00", 2);

	atomic_set(&sdev->tx_seq, 0);
	for (i = 0; i < SC23XX_TX_COLORS; i++)
		atomic_set(&sdev->tx_credit[i], 0);

	for (i = 0; i < SC23XX_STA_IDX_NUM; i++) {
		sdev->sta[i].sdev = sdev;
		INIT_DELAYED_WORK(&sdev->sta[i].tx_ba_setup,
				  sc23xx_cmd_tx_addba_req);
	}

	wiphy->flags |= WIPHY_FLAG_HAS_REMAIN_ON_CHANNEL;
	wiphy->max_remain_on_channel_duration = 5000;
	wiphy->max_num_pmkids = SC23XX_MAX_NUM_PMKIDS;
	wiphy->max_scan_ssids = SC23XX_MAX_SCAN_SSIDS;
	wiphy->max_scan_ie_len = SC23XX_MAX_SCAN_IE_LEN;
	wiphy->cipher_suites = sc23xx_cipher_suites;
	wiphy->n_cipher_suites = ARRAY_SIZE(sc23xx_cipher_suites);
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
#ifdef CONFIG_PM_SLEEP
	wiphy->wowlan = &sc23xx_wowlan_support;
#endif
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) | BIT(NL80211_IFTYPE_AP);
	wiphy->mgmt_stypes = sc23xx_mgmt_stypes;
	wiphy->reg_notifier = sc23xx_reg_notify;
	wiphy->regulatory_flags |= REGULATORY_DISABLE_BEACON_HINTS;

	sdev->band_2ghz.channels = sc23xx_2ghz_channels;
	sdev->band_2ghz.n_channels = ARRAY_SIZE(sc23xx_2ghz_channels);
	sdev->band_2ghz.bitrates = sc23xx_rates;
	sdev->band_2ghz.n_bitrates = ARRAY_SIZE(sc23xx_rates);
	sdev->band_2ghz.ht_cap.ht_supported = true;
	sdev->band_2ghz.ht_cap.cap =
		IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		IEEE80211_HT_CAP_SGI_20 |
		IEEE80211_HT_CAP_SGI_40;

	sdev->band_5ghz.channels = sc23xx_5ghz_channels;
	sdev->band_5ghz.n_channels = ARRAY_SIZE(sc23xx_5ghz_channels);
	sdev->band_5ghz.bitrates = sc23xx_rates + 4;
	sdev->band_5ghz.n_bitrates = ARRAY_SIZE(sc23xx_rates) - 4;
	sdev->band_5ghz.ht_cap.ht_supported = true;
	sdev->band_5ghz.ht_cap.cap =
		IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		IEEE80211_HT_CAP_SM_PS |
		IEEE80211_HT_CAP_SGI_20 |
		IEEE80211_HT_CAP_SGI_40;
	sdev->band_5ghz.vht_cap.vht_supported = true;
	sdev->band_5ghz.vht_cap.cap =
		IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_7991 |
		IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
		IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT |
		IEEE80211_VHT_CAP_MU_BEAMFORMEE_CAPABLE |
		IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT |
		IEEE80211_VHT_CAP_VHT_TXOP_PS;
	sdev->band_5ghz.vht_cap.vht_mcs.rx_mcs_map = 0xfff0;
	sdev->band_5ghz.vht_cap.vht_mcs.tx_mcs_map = 0xfff0;

	return sdev;
}
EXPORT_SYMBOL_GPL(sc23xx_alloc_device);

void sc23xx_free_device(struct sc23xx_dev *sdev)
{
	destroy_workqueue(sdev->evt_wq);
	mutex_destroy(&sdev->cmd_lock);
	mutex_destroy(&sdev->vif_lock);
	cleanup_srcu_struct(&sdev->vif_srcu);
	wiphy_free(sdev->wiphy);
}
EXPORT_SYMBOL_GPL(sc23xx_free_device);

int sc23xx_load_config(struct sc23xx_dev *sdev, const char *fw_name)
{
	const struct firmware *fw;
	const u8 *data;
	size_t len;
	int ret;
	u32 i = 1;

	ret = request_firmware(&fw, fw_name, wiphy_dev(sdev->wiphy));
	if (ret)
		return ret;

	data = fw->data;
	len = fw->size;

	while (len) {
		u16 section_size;

		if (len < 4) {
			wiphy_err(sdev->wiphy, "config section header is incomplete\n");
			ret = -EINVAL;
			break;
		}

		if (get_unaligned_le16(data) != SC23XX_CONFIG_MAGIC) {
			wiphy_err(sdev->wiphy, "config header has invalid magic\n");
			ret = -EINVAL;
			break;
		}

		section_size = get_unaligned_le16(data + 2);
		data += 4;
		len -= 4;

		if (section_size == 0) {
			i++;
			continue;
		}

		if (len < section_size) {
			wiphy_err(sdev->wiphy, "config section %d incomplete\n", i);
			ret = -EINVAL;
			break;
		}

		wiphy_dbg(sdev->wiphy, "downloading section %d (%d bytes)\n", i, section_size);

		ret = sc23xx_download_config_section(sdev, i, data, section_size);
		if (ret) {
			wiphy_err(sdev->wiphy, "failed to download config section %d\n", i);
			break;
		}

		data += section_size;
		len -= section_size;
		i++;
	}

	release_firmware(fw);

	return ret;
}
EXPORT_SYMBOL_GPL(sc23xx_load_config);

int sc23xx_register_device(struct sc23xx_dev *sdev)
{
	struct sc23xx_vif *vif;
	int ret;

	ret = sc23xx_get_fw_info(sdev);
	if (ret) {
		wiphy_err(sdev->wiphy, "failed to get firmware info\n");
		return ret;
	}

	/* Neither the platform (DT), the die UID, nor the firmware provided a
	 * MAC (SC2355 keeps it in a per-unit vendor file we don't read); fall
	 * back to a random locally-administered address so the interface is
	 * usable. Note this one changes on every boot.
	 */
	if (!is_valid_ether_addr(sdev->mac_addr)) {
		eth_random_addr(sdev->mac_addr);
		sdev->mac_addr_random = true;
		wiphy_info(sdev->wiphy, "using random MAC address %pM\n",
			   sdev->mac_addr);
	}
	if (!sdev->mac_addr_random) {
		ether_addr_copy(sdev->wiphy->perm_addr, sdev->mac_addr);
		wiphy_info(sdev->wiphy, "permanent MAC address %pM\n",
			   sdev->mac_addr);
	} else {
		eth_zero_addr(sdev->wiphy->perm_addr);
	}

	ret = wiphy_register(sdev->wiphy);
	if (ret) {
		wiphy_err(sdev->wiphy, "failed to register wiphy\n");
		return ret;
	}

	rtnl_lock();
	vif = sc23xx_vif_new(sdev, "wlan%d", NL80211_IFTYPE_STATION);
	rtnl_unlock();
	if (IS_ERR(vif)) {
		wiphy_err(sdev->wiphy, "failed to create initial interface\n");
		wiphy_unregister(sdev->wiphy);
		return PTR_ERR(vif);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(sc23xx_register_device);

void sc23xx_unregister_device(struct sc23xx_dev *sdev)
{
	struct sc23xx_vif *vif;
	struct sc23xx_sta *sta;
	int i, tid;

	WRITE_ONCE(sdev->stopping, true);
	rtnl_lock();
	for (i = 0; i < SC23XX_VIF_NUM; i++) {
		mutex_lock(&sdev->vif_lock);
		vif = rcu_replace_pointer(sdev->vif[i], NULL,
					  lockdep_is_held(&sdev->vif_lock));
		mutex_unlock(&sdev->vif_lock);
		if (vif) {
			synchronize_srcu(&sdev->vif_srcu);
			cancel_work_sync(&vif->mc_work);
			cfg80211_unregister_wdev(&vif->wdev);
		}
	}
	rtnl_unlock();

	drain_workqueue(sdev->evt_wq);
	for (i = 0; i < SC23XX_STA_IDX_NUM; i++)
		cancel_delayed_work_sync(&sdev->sta[i].tx_ba_setup);

	spin_lock_irq(&sdev->sta_lock);
	for (i = 0; i < SC23XX_STA_IDX_NUM; i++) {
		sta = &sdev->sta[i];
		for (tid = 0; tid < SC23XX_MAX_TID_NUM; tid++) {
			kfree(sta->r[tid].buf);
			sta->r[tid].buf = NULL;
			timer_shutdown(&sta->r[tid].timer);
		}
	}
	spin_unlock_irq(&sdev->sta_lock);

	wiphy_unregister(sdev->wiphy);
	sc23xx_free_txrx_buffers(sdev);
}
EXPORT_SYMBOL_GPL(sc23xx_unregister_device);

MODULE_AUTHOR("Otto Pflüger");
MODULE_DESCRIPTION("Unisoc SC23xx wireless driver");
MODULE_LICENSE("GPL");

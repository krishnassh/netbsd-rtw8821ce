/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * NetBSD driver for the Realtek RTL8821CE, ported from Linux rtw88.
 *
 * Copyright(c) 2018-2019  Realtek Corporation
 * NetBSD port, 2026.
 *
 * Station mode, 802.11a/b/g on channels 1-11, 36-48 and 149-165, WPA with
 * software encryption.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/intr.h>
#include <sys/kernel.h>
#include <sys/mbuf.h>
#include <sys/module.h>
#include <sys/sockio.h>
#include <sys/systm.h>

#include <net/bpf.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>

#include <dev/pci/pcidevs.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>

#include "rtwcevar.h"

#define RTWCE_BAR		PCI_BAR(2)

/* PCIe DMA and interrupt registers, from pci.h. */
#define RTK_PCI_HIMR0		0x0b0
#define RTK_PCI_HISR0		0x0b4
#define RTK_IMR_ROK		BIT(0)
#define RTK_IMR_RDU		BIT(1)
#define RTK_IMR_BEDOK		BIT(4)
#define RTK_IMR_MGNTDOK		BIT(6)
#define RTWCE_IMR \
    (RTK_IMR_ROK | RTK_IMR_RDU | RTK_IMR_BEDOK | RTK_IMR_MGNTDOK)
#define RTK_PCI_RXBD_NUM	0x382
#define RTK_PCI_RXBD_DESA	0x338
#define RTK_PCI_RXBD_IDX	0x3b4
#define RTK_PCI_RWPTR_CLR	0x39c

static const struct {
	uint16_t desa, num, idx;
	uint8_t qsel;
} rtwce_txreg[RTWCE_NTXQ] = {
	[RTWCE_TXQ_MGMT] = { 0x310, 0x380, 0x3b0, 18 },
	[RTWCE_TXQ_DATA] = { 0x328, 0x388, 0x3a8, 0 },
};

#define TX_COUNT		32
#define TX_STRIDE		2560
#define TX_DESC_SIZE		48
#define TX_DMA_SIZE		(PAGE_SIZE + TX_COUNT * TX_STRIDE)

#define RX_COUNT		32
#define RX_STRIDE		12288
#define RX_BUFSIZE		11478
#define RX_DESC_SIZE		24
#define RX_DMA_SIZE		(PAGE_SIZE + RX_COUNT * RX_STRIDE)

/* Hardware rate codes: CCK 0-3, then OFDM 4-11.  Rate tables. */
#define RATE_1M			0x00
#define RATE_6M			0x04
#define RATEID_BG		6
#define RATEID_G		7
#define RATEID_B		8

/* Firmware commands and messages, from fw.h. */
#define H2C_MEDIA_STATUS	0x01
#define H2C_RA_INFO		0x40
#define H2C_RSSI		0x42
#define C2H_RA_RPT		0x0c

/* The one station the firmware tracks for us: the access point. */
#define RTWCE_MACID		0

/* Seconds without a beacon before the access point is considered gone. */
#define RTWCE_BEACON_TIMEOUT	7

/* Rates in the order of their hardware codes, in 500 kbit/s. */
static const uint8_t rtwce_rates[12] =
    { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 };

struct rtwce_rxbd {
	uint16_t buf_size;
	uint16_t pkt_size;
	uint32_t dma;
};

static int	rtwce_match(device_t, cfdata_t, void *);
static void	rtwce_attach(device_t, device_t, void *);
static int	rtwce_detach(device_t, int);
static int	rtwce_init(struct ifnet *);
static void	rtwce_stop(struct ifnet *, int);
static void	rtwce_start(struct ifnet *);
static void	rtwce_tx_drain(struct rtwce_softc *);
static void	rtwce_reset(struct rtwce_softc *);

CFATTACH_DECL_NEW(rtwce, sizeof(struct rtwce_softc),
    rtwce_match, rtwce_attach, rtwce_detach, NULL);

/* Add the transmit and receive rings to the chip. */
static void
rtwce_data_rings(struct rtwce_softc *sc)
{
	struct rtwce_rxbd *bd = (void *)sc->sc_rxdma.kva;
	const uint32_t rxpa = sc->sc_rxdma.map->dm_segs[0].ds_addr;
	u_int i, q;

	for (i = 0; i < RX_COUNT; i++) {
		bd[i].buf_size = htole16(RX_BUFSIZE);
		bd[i].pkt_size = 0;
		bd[i].dma = htole32(rxpa + PAGE_SIZE + i * RX_STRIDE);
	}
	sc->sc_rxnext = 0;
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxdma.map, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	rtwce_ring_setup(sc);
	for (q = 0; q < RTWCE_NTXQ; q++) {
		sc->sc_txq[q].cur = sc->sc_txq[q].done = 0;
		WR2(sc, rtwce_txreg[q].num, TX_COUNT);
		WR4(sc, rtwce_txreg[q].desa,
		    sc->sc_txq[q].dma.map->dm_segs[0].ds_addr);
	}
	WR2(sc, RTK_PCI_RXBD_NUM, RX_COUNT);
	WR4(sc, RTK_PCI_RXBD_DESA, rxpa);
	WR4(sc, RTK_PCI_RWPTR_CLR, 0xffffffff);
	SET4(sc, 0x300, BIT(15) | BIT(20));	/* reset DMA */
}

/*
 * Transmit one 802.11 frame.  The mbuf is copied, and always freed by
 * this function.
 */
static int
rtwce_tx(struct rtwce_softc *sc, struct mbuf *m, struct ieee80211_node *ni)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_frame *wh = mtod(m, struct ieee80211_frame *);
	const bool mgmt = (wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK) !=
	    IEEE80211_FC0_TYPE_DATA;
	const bool mcast = IEEE80211_IS_MULTICAST(wh->i_addr1);
	const u_int q = mgmt ? RTWCE_TXQ_MGMT : RTWCE_TXQ_DATA;
	struct rtwce_txq *txq = &sc->sc_txq[q];
	struct rtwce_txbd *bd;
	uint32_t *desc, pa;
	uint8_t *buf;
	bool fixed;
	u_int rate, rateid, len, i;
	bool eapol = false;

	i = txq->cur;
	if ((i + 1) % TX_COUNT == txq->done)
		goto drop;

	if (!mgmt) {
		/* EAPOL frames matter too much to send fast. */
		uint8_t llc[8];
		const u_int hlen = sizeof(struct ieee80211_frame);

		if (m->m_pkthdr.len >= (int)(hlen + sizeof(llc))) {
			m_copydata(m, hlen, sizeof(llc), llc);
			eapol = llc[6] == 0x88 && llc[7] == 0x8e;
		}
	}
	if (wh->i_fc[1] & IEEE80211_FC1_WEP) {
		if (ieee80211_crypto_encap(ic, ni, m) == NULL)
			goto drop;
		wh = mtod(m, struct ieee80211_frame *);
	}
	len = m->m_pkthdr.len;
	if (len > TX_STRIDE - TX_DESC_SIZE)
		goto drop;

	/*
	 * Management, broadcast and EAPOL frames go at a low fixed rate.
	 * For everything else the firmware picks and adapts the rate.
	 */
	fixed = mgmt || mcast || eapol;
	if (mgmt && sc->sc_chan <= 14) {
		rate = RATE_1M;
		rateid = RATEID_B;
	} else {
		rate = fixed ? RATE_6M : 0;
		rateid = fixed || sc->sc_chan > 14 ? RATEID_G : RATEID_BG;
	}

	buf = txq->dma.kva + PAGE_SIZE + i * TX_STRIDE;
	pa = txq->dma.map->dm_segs[0].ds_addr + PAGE_SIZE + i * TX_STRIDE;
	desc = (void *)buf;
	memset(desc, 0, TX_DESC_SIZE);
	desc[0] = htole32(len | (TX_DESC_SIZE << 16) |
	    (mcast ? BIT(24) : 0) | BIT(26) | BIT(31));
	desc[1] = htole32((rtwce_txreg[q].qsel << 8) | (rateid << 16));
	/* Use the rate below, without falling back to others. */
	desc[3] = htole32(fixed ? BIT(8) | BIT(10) : 0);
	desc[4] = htole32(rate);
	desc[8] = htole32(BIT(15));		/* hardware sequence number */
	m_copydata(m, 0, len, buf + TX_DESC_SIZE);
	m_freem(m);

	bd = (void *)(txq->dma.kva + i * 16);
	bd[0].buf_size = htole16(TX_DESC_SIZE);
	bd[0].psb_len = htole16((len + TX_DESC_SIZE - 1) / 128 + 1);
	bd[0].dma = htole32(pa);
	bd[1].buf_size = htole16(len);
	bd[1].psb_len = 0;
	bd[1].dma = htole32(pa + TX_DESC_SIZE);
	bus_dmamap_sync(sc->sc_dmat, txq->dma.map, 0, TX_DMA_SIZE,
	    BUS_DMASYNC_PREWRITE);

	txq->cur = (i + 1) % TX_COUNT;
	WR2(sc, rtwce_txreg[q].idx, txq->cur);
	return 0;

drop:
	m_freem(m);
	return ENOBUFS;
}

static bool
rtwce_tx_full(struct rtwce_softc *sc)
{
	u_int q;

	for (q = 0; q < RTWCE_NTXQ; q++)
		if ((sc->sc_txq[q].cur + 2) % TX_COUNT == sc->sc_txq[q].done ||
		    (sc->sc_txq[q].cur + 1) % TX_COUNT == sc->sc_txq[q].done)
			return true;
	return false;
}

static void
rtwce_tx_done(struct rtwce_softc *sc)
{
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	bool busy = false;
	u_int q;

	for (q = 0; q < RTWCE_NTXQ; q++) {
		struct rtwce_txq *txq = &sc->sc_txq[q];
		const u_int hw = (RD4(sc, rtwce_txreg[q].idx) >> 16) & 0xfff;

		while (hw < TX_COUNT && txq->done != hw) {
			txq->done = (txq->done + 1) % TX_COUNT;
			if_statinc(ifp, if_opackets);
		}
		if (txq->done != txq->cur)
			busy = true;
	}
	if (!busy)
		sc->sc_tx_timer = 0;
	if (!rtwce_tx_full(sc))
		ifp->if_flags &= ~IFF_OACTIVE;
}

/* Send what is queued and give the chip up to 50 ms to finish. */
static void
rtwce_tx_drain(struct rtwce_softc *sc)
{
	u_int i, q, busy;

	rtwce_start(&sc->sc_ec.ec_if);
	for (i = 0; i < 500; i++) {
		rtwce_tx_done(sc);
		for (busy = 0, q = 0; q < RTWCE_NTXQ; q++)
			busy |= sc->sc_txq[q].done != sc->sc_txq[q].cur;
		if (!busy)
			return;
		delay(100);
	}
}

static void
rtwce_start(struct ifnet *ifp)
{
	struct rtwce_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_node *ni;
	struct ether_header *eh;
	struct mbuf *m;

	if ((ifp->if_flags & (IFF_RUNNING | IFF_OACTIVE)) != IFF_RUNNING)
		return;

	for (;;) {
		if (rtwce_tx_full(sc)) {
			ifp->if_flags |= IFF_OACTIVE;
			break;
		}
		IF_DEQUEUE(&ic->ic_mgtq, m);
		if (m != NULL) {
			ni = M_GETCTX(m, struct ieee80211_node *);
			M_CLEARCTX(m);
		} else {
			if (ic->ic_state != IEEE80211_S_RUN)
				break;
			IFQ_DEQUEUE(&ifp->if_snd, m);
			if (m == NULL)
				break;
			if (m->m_len < (int)sizeof(*eh) &&
			    (m = m_pullup(m, sizeof(*eh))) == NULL) {
				if_statinc(ifp, if_oerrors);
				continue;
			}
			eh = mtod(m, struct ether_header *);
			ni = ieee80211_find_txnode(ic, eh->ether_dhost);
			if (ni == NULL) {
				m_freem(m);
				if_statinc(ifp, if_oerrors);
				continue;
			}
			bpf_mtap(ifp, m, BPF_D_OUT);
			if ((m = ieee80211_encap(ic, m, ni)) == NULL) {
				ieee80211_free_node(ni);
				if_statinc(ifp, if_oerrors);
				continue;
			}
		}
		bpf_mtap3(ic->ic_rawbpf, m, BPF_D_OUT);
		if (rtwce_tx(sc, m, ni) != 0)
			if_statinc(ifp, if_oerrors);
		else {
			sc->sc_tx_timer = 5;
			ifp->if_timer = 1;
		}
		if (ni != NULL)
			ieee80211_free_node(ni);
	}
}

/* Restarting sleeps (firmware is read from disk), so do it in a thread. */
static void
rtwce_reset(struct rtwce_softc *sc)
{
	if (sc->sc_reset_pending)
		return;
	sc->sc_reset_pending = true;
	workqueue_enqueue(sc->sc_wq, &sc->sc_reset_work, NULL);
}

static void
rtwce_reset_work(struct work *wk, void *arg)
{
	struct rtwce_softc *sc = arg;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	int s;

	s = splnet();
	sc->sc_reset_pending = false;
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
	    (IFF_UP | IFF_RUNNING))
		(void)rtwce_init(ifp);
	splx(s);
}

static void
rtwce_watchdog(struct ifnet *ifp)
{
	struct rtwce_softc *sc = ifp->if_softc;

	ifp->if_timer = 0;
	if (sc->sc_tx_timer > 0) {
		if (--sc->sc_tx_timer == 0) {
			aprint_error_dev(sc->sc_dev,
			    "transmit timeout, restarting\n");
			if_statinc(ifp, if_oerrors);
			rtwce_reset(sc);
		} else
			ifp->if_timer = 1;
	}
	ieee80211_watchdog(&sc->sc_ic);
}

/* The firmware reports the rate it has settled on. */
static void
rtwce_c2h(struct rtwce_softc *sc, const uint8_t *p, u_int len)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_node *ni = ic->ic_bss;
	u_int code, i;

	/* Message ID, sequence number, payload. */
	if (len < 4 || p[0] != C2H_RA_RPT || p[3] != RTWCE_MACID ||
	    ic->ic_state != IEEE80211_S_RUN)
		return;
	code = p[2] & 0x7f;
	if (code >= __arraycount(rtwce_rates))
		return;
	for (i = 0; i < ni->ni_rates.rs_nrates; i++) {
		if ((ni->ni_rates.rs_rates[i] & IEEE80211_RATE_VAL) ==
		    rtwce_rates[code]) {
			ni->ni_txrate = i;	/* shown by ifconfig */
			return;
		}
	}
}

static void
rtwce_beacon_seen(struct rtwce_softc *sc, const uint8_t *p, u_int len,
    u_int rssi)
{
	struct ieee80211com *ic = &sc->sc_ic;

	if (ic->ic_state != IEEE80211_S_RUN ||
	    len < sizeof(struct ieee80211_frame) ||
	    p[0] != IEEE80211_FC0_SUBTYPE_BEACON ||
	    !IEEE80211_ADDR_EQ(p + 16, ic->ic_bss->ni_bssid))
		return;
	sc->sc_beacon_age = 0;
	sc->sc_rssi = rssi;
}

/*
 * Signal strength from the PHY status, 0-100 (dBm + 100).  CCK frames
 * report the receiver's gain settings, OFDM frames report power.
 */
static u_int
rtwce_rssi(struct rtwce_softc *sc, const uint8_t *st, u_int len)
{
	/* By LNA index, for front end type 0 and for the others. */
	static const int8_t gain0[8] =
	    { 22, 8, -6, -22, -31, -40, -46, -52 };
	static const int8_t gain1[16] = { 10, 6, 2, -2, -6, -10, -14, -17,
	    -20, -24, -28, -31, -34, -37, -40, -44 };
	uint32_t w3;
	u_int lna, vga;
	int dbm;

	if (len < 16)
		return 0;
	if ((st[0] & 0xf) != 0) {
		dbm = st[1] - 110;
	} else {
		w3 = le32dec(st + 12);
		vga = (w3 >> 8) & 0x1f;
		lna = ((w3 >> 13) & 0x7) | (((w3 >> 23) & 1) << 3);
		if (sc->sc_rfe != 0)
			dbm = gain1[lna] - 2 * vga;
		else if (lna < __arraycount(gain0))
			dbm = gain0[lna] - 2 * vga;
		else
			return 0;
	}
	return imax(0, imin(100, dbm + 100));
}

/* Pass one received frame to net80211. */
static void
rtwce_rx_frame(struct rtwce_softc *sc, const uint8_t *p)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	const uint32_t w0 = le32dec(p), w2 = le32dec(p + 8);
	const u_int len = w0 & 0x3fff;
	const u_int info = ((w0 >> 16) & 0xf) * 8, shift = (w0 >> 24) & 3;
	const u_int off = RX_DESC_SIZE + info + shift;
	struct ieee80211_node *ni;
	struct mbuf *m;
	u_int rssi = 0;

	if (w2 & BIT(28)) {			/* message from firmware */
		if (off + len <= RX_BUFSIZE)
			rtwce_c2h(sc, p + off, len);
		return;
	}
	/* Control frames such as ACK are too short to be of interest. */
	if (len < sizeof(struct ieee80211_frame_min) + IEEE80211_CRC_LEN)
		return;
	/* CRC or ICV error, or a length we can't use. */
	if ((w0 & (BIT(14) | BIT(15))) != 0 ||
	    len > MCLBYTES || off + len > RX_BUFSIZE) {
		if_statinc(ifp, if_ierrors);
		return;
	}
	if (w0 & BIT(26))			/* PHY status present */
		rssi = rtwce_rssi(sc, p + RX_DESC_SIZE + shift, info);

	MGETHDR(m, M_DONTWAIT, MT_DATA);
	if (m == NULL)
		return;
	if (len > MHLEN) {
		MCLGET(m, M_DONTWAIT);
		if (!(m->m_flags & M_EXT)) {
			m_freem(m);
			return;
		}
	}
	m->m_pkthdr.len = m->m_len = len - IEEE80211_CRC_LEN;
	memcpy(mtod(m, void *), p + off, m->m_len);
	m_set_rcvif(m, ifp);

	rtwce_beacon_seen(sc, mtod(m, const uint8_t *), m->m_len, rssi);
	ni = ieee80211_find_rxnode(ic, mtod(m, struct ieee80211_frame_min *));
	ieee80211_input(ic, m, ni, rssi, 0);
	ieee80211_free_node(ni);
}

static void
rtwce_rx(struct rtwce_softc *sc)
{
	struct rtwce_rxbd *bd = (void *)sc->sc_rxdma.kva;
	const u_int hw = (RD4(sc, RTK_PCI_RXBD_IDX) >> 16) & 0xfff;

	if (hw >= RX_COUNT)
		return;
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxdma.map, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	while (sc->sc_running && sc->sc_rxnext != hw) {
		const u_int i = sc->sc_rxnext;

		rtwce_rx_frame(sc,
		    sc->sc_rxdma.kva + PAGE_SIZE + i * RX_STRIDE);
		bd[i].buf_size = htole16(RX_BUFSIZE);
		bd[i].pkt_size = 0;
		sc->sc_rxnext = (i + 1) % RX_COUNT;
	}
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxdma.map, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	WR2(sc, RTK_PCI_RXBD_IDX, sc->sc_rxnext);
}

static int
rtwce_intr(void *arg)
{
	struct rtwce_softc *sc = arg;
	uint32_t status;

	if (!sc->sc_running)
		return 0;
	status = RD4(sc, RTK_PCI_HISR0);
	if (status == 0xffffffff || (status & RTWCE_IMR) == 0)
		return 0;

	WR4(sc, RTK_PCI_HIMR0, 0);
	WR4(sc, RTK_PCI_HISR0, status);
	softint_schedule(sc->sc_sih);
	return 1;
}

static void
rtwce_softintr(void *arg)
{
	struct rtwce_softc *sc = arg;
	int s;

	s = splnet();
	if (sc->sc_running) {
		rtwce_rx(sc);
		rtwce_tx_done(sc);
		rtwce_start(&sc->sc_ec.ec_if);
	}
	if (sc->sc_running)
		WR4(sc, RTK_PCI_HIMR0, RTWCE_IMR);
	splx(s);
}

static void
rtwce_next_scan(void *arg)
{
	struct rtwce_softc *sc = arg;
	int s;

	s = splnet();
	if (sc->sc_running && sc->sc_ic.ic_state == IEEE80211_S_SCAN)
		ieee80211_next_scan(&sc->sc_ic);
	splx(s);
}

static void
rtwce_set_addr(struct rtwce_softc *sc, uint32_t reg, const uint8_t *addr)
{
	u_int i;

	for (i = 0; i < IEEE80211_ADDR_LEN; i++)
		WR1(sc, reg + i, addr[i]);
}

/*
 * Tell the firmware about the access point, so it can choose transmit
 * rates from the ones both sides support.
 */
static void
rtwce_join(struct rtwce_softc *sc)
{
	const struct ieee80211_node *ni = sc->sc_ic.ic_bss;
	uint32_t mask = 0, rateid;
	u_int i, code;

	for (i = 0; i < ni->ni_rates.rs_nrates; i++)
		for (code = 0; code < __arraycount(rtwce_rates); code++)
			if ((ni->ni_rates.rs_rates[i] & IEEE80211_RATE_VAL) ==
			    rtwce_rates[code])
				mask |= 1U << code;
	if ((mask & 0xff0) == 0)
		rateid = RATEID_B;
	else if ((mask & 0xf) == 0)
		rateid = RATEID_G;
	else
		rateid = RATEID_BG;

	sc->sc_beacon_age = 0;
	rtwce_h2c(sc, H2C_MEDIA_STATUS | BIT(8) | (RTWCE_MACID << 16), 0);
	/* Initial rate level 1, 20 MHz, power training off. */
	rtwce_h2c(sc, H2C_RA_INFO | (RTWCE_MACID << 8) | (rateid << 16) |
	    (1U << 21) | BIT(30), mask);
}

static void
rtwce_leave(struct rtwce_softc *sc)
{
	rtwce_h2c(sc, H2C_MEDIA_STATUS | (RTWCE_MACID << 16), 0);
}

/* Once a second while associated. */
static void
rtwce_link_tick(void *arg)
{
	struct rtwce_softc *sc = arg;
	struct ieee80211com *ic = &sc->sc_ic;
	int s;

	s = splnet();
	if (sc->sc_running && ic->ic_state == IEEE80211_S_RUN &&
	    ic->ic_opmode == IEEE80211_M_STA) {
		if (++sc->sc_beacon_age > RTWCE_BEACON_TIMEOUT) {
			ieee80211_beacon_miss(ic);
		} else {
			/* Signal strength guides rate adaptation. */
			rtwce_h2c(sc, H2C_RSSI | (RTWCE_MACID << 8) |
			    (sc->sc_rssi << 24), 0);
			if ((sc->sc_ticks++ & 1) == 0)
				rtwce_dig(sc);
			callout_schedule(&sc->sc_link_to, hz);
		}
	}
	splx(s);
}

static void
rtwce_set_link(struct rtwce_softc *sc, const uint8_t *bssid, u_int aid)
{
	static const uint8_t none[IEEE80211_ADDR_LEN];

	rtwce_set_addr(sc, 0x618, bssid ? bssid : none);	/* BSSID */
	/* Network type: station with link, or none. */
	WR4(sc, REG_CR, (RD4(sc, REG_CR) & ~0x30000U) |
	    (bssid ? 0x20000 : 0));
	WR4(sc, 0x6a8, (RD4(sc, 0x6a8) & ~0x7ffU) | (aid & 0x7ff));
}

static int
rtwce_newstate(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
	struct rtwce_softc *sc = ic->ic_ifp->if_softc;
	int s;

	s = splnet();
	callout_stop(&sc->sc_scan_to);
	callout_stop(&sc->sc_link_to);

	if (sc->sc_running && ic->ic_opmode == IEEE80211_M_STA &&
	    ic->ic_state == IEEE80211_S_RUN && nstate != IEEE80211_S_RUN)
		rtwce_leave(sc);

	if (sc->sc_running && nstate != IEEE80211_S_INIT) {
		const u_int chan = ieee80211_chan2ieee(ic, ic->ic_curchan);

		if (rtwce_channel_ok(chan) && nstate != IEEE80211_S_ASSOC)
			rtwce_set_channel(sc, chan);

		switch (nstate) {
		case IEEE80211_S_SCAN:
			rtwce_set_link(sc, NULL, 0);
			rtwce_dig_reset(sc);
			callout_schedule(&sc->sc_scan_to, mstohz(200));
			break;
		case IEEE80211_S_AUTH:
		case IEEE80211_S_ASSOC:
			rtwce_set_link(sc, ic->ic_bss->ni_bssid, 0);
			break;
		case IEEE80211_S_RUN:
			rtwce_set_link(sc, ic->ic_bss->ni_bssid,
			    ic->ic_bss->ni_associd);
			if (ic->ic_opmode == IEEE80211_M_STA) {
				rtwce_join(sc);
				callout_schedule(&sc->sc_link_to, hz);
			}
			break;
		default:
			break;
		}
	}
	splx(s);

	return sc->sc_newstate(ic, nstate, arg);
}

static int
rtwce_init(struct ifnet *ifp)
{
	struct rtwce_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int error;

	rtwce_stop(ifp, 0);

	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    sc->sc_csr | PCI_COMMAND_MASTER_ENABLE);
	rtwce_ring_setup(sc);
	error = rtwce_power_on(sc);
	if (error) {
		aprint_error_dev(sc->sc_dev, "power on failed: %d\n", error);
		goto fail;
	}
	rtwce_ring_setup(sc);
	error = rtwce_firmware(sc);
	if (error)
		goto fail;
	rtwce_data_rings(sc);
	sc->sc_h2cbox = 0;
	error = rtwce_mac_init(sc);
	if (error) {
		aprint_error_dev(sc->sc_dev, "MAC setup failed\n");
		goto fail;
	}
	rtwce_phy_init(sc);

	IEEE80211_ADDR_COPY(ic->ic_myaddr, CLLADDR(ifp->if_sadl));
	rtwce_set_addr(sc, 0x610, ic->ic_myaddr);
	rtwce_set_channel(sc, 1);
	/* Retry limits. */
	WR2(sc, REG_RETRY_LIMIT, 0x3030);

	sc->sc_running = true;
	ifp->if_flags |= IFF_RUNNING;
	ifp->if_flags &= ~IFF_OACTIVE;
	WR4(sc, RTK_PCI_HISR0, 0xffffffff);
	WR4(sc, RTK_PCI_HIMR0, RTWCE_IMR);

	if (ic->ic_opmode == IEEE80211_M_MONITOR)
		ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
	else if (ic->ic_roaming != IEEE80211_ROAMING_MANUAL)
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	return 0;

fail:
	pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
	    sc->sc_csr);
	(void)rtwce_power_switch(sc, false);
	return error;
}

static void
rtwce_stop(struct ifnet *ifp, int disable)
{
	struct rtwce_softc *sc = ifp->if_softc;
	int s;

	s = splnet();
	/*
	 * Leaving the network queues a disassociation.  Send it while the
	 * interface still runs, or the access point keeps our old session
	 * and ignores the next attempt to join.
	 */
	ieee80211_new_state(&sc->sc_ic, IEEE80211_S_INIT, -1);
	if (sc->sc_running)
		rtwce_tx_drain(sc);

	ifp->if_timer = 0;
	sc->sc_tx_timer = 0;
	ifp->if_flags &= ~(IFF_RUNNING | IFF_OACTIVE);
	callout_stop(&sc->sc_scan_to);
	callout_stop(&sc->sc_link_to);

	if (sc->sc_running) {
		sc->sc_running = false;
		WR4(sc, RTK_PCI_HIMR0, 0);
		WR1(sc, REG_TXPAUSE, 0xff);
		WR1(sc, REG_CR, 0);
		(void)rtwce_power_switch(sc, false);
		pci_conf_write(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG,
		    sc->sc_csr);
	}
	splx(s);
}

static int
rtwce_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct rtwce_softc *sc = ifp->if_softc;
	struct ieee80211com *ic = &sc->sc_ic;
	int s, error = 0;

	s = splnet();
	switch (cmd) {
	case SIOCSIFFLAGS:
		if ((error = ifioctl_common(ifp, cmd, data)) != 0)
			break;
		switch (ifp->if_flags & (IFF_UP | IFF_RUNNING)) {
		case IFF_UP:
			error = rtwce_init(ifp);
			if (error != 0)
				ifp->if_flags &= ~IFF_UP;
			break;
		case IFF_RUNNING:
			rtwce_stop(ifp, 1);
			break;
		}
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		error = ether_ioctl(ifp, cmd, data);
		if (error == ENETRESET)
			error = 0;
		break;
	default:
		error = ieee80211_ioctl(ic, cmd, data);
		break;
	}

	if (error == ENETRESET) {
		error = 0;
		if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
		    (IFF_UP | IFF_RUNNING) &&
		    ic->ic_roaming != IEEE80211_ROAMING_MANUAL)
			error = rtwce_init(ifp);
	}
	splx(s);
	return error;
}

static int
rtwce_media_change(struct ifnet *ifp)
{
	int error;

	error = ieee80211_media_change(ifp);
	if (error != ENETRESET)
		return error;
	if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
	    (IFF_UP | IFF_RUNNING))
		return rtwce_init(ifp);
	return 0;
}

static void
rtwce_net_attach(struct rtwce_softc *sc)
{
	struct ieee80211com *ic = &sc->sc_ic;
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	u_int i;

	ic->ic_ifp = ifp;
	ic->ic_phytype = IEEE80211_T_OFDM;
	ic->ic_opmode = IEEE80211_M_STA;
	ic->ic_state = IEEE80211_S_INIT;
	ic->ic_caps = IEEE80211_C_SHPREAMBLE | IEEE80211_C_SHSLOT |
	    IEEE80211_C_WPA | IEEE80211_C_MONITOR;
	ic->ic_sup_rates[IEEE80211_MODE_11A] = ieee80211_std_rateset_11a;
	ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
	ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
	for (i = 1; i <= 11; i++) {
		ic->ic_channels[i].ic_freq =
		    ieee80211_ieee2mhz(i, IEEE80211_CHAN_2GHZ);
		ic->ic_channels[i].ic_flags = IEEE80211_CHAN_CCK |
		    IEEE80211_CHAN_OFDM | IEEE80211_CHAN_DYN |
		    IEEE80211_CHAN_2GHZ;
	}
	for (i = 36; i <= 165; i += i == 48 ? 101 : 4) {
		ic->ic_channels[i].ic_freq =
		    ieee80211_ieee2mhz(i, IEEE80211_CHAN_5GHZ);
		ic->ic_channels[i].ic_flags = IEEE80211_CHAN_A;
	}
	IEEE80211_ADDR_COPY(ic->ic_myaddr, sc->sc_mac);

	ifp->if_softc = sc;
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_init = rtwce_init;
	ifp->if_stop = rtwce_stop;
	ifp->if_ioctl = rtwce_ioctl;
	ifp->if_start = rtwce_start;
	ifp->if_watchdog = rtwce_watchdog;
	IFQ_SET_READY(&ifp->if_snd);
	memcpy(ifp->if_xname, device_xname(sc->sc_dev), IFNAMSIZ);

	if_initialize(ifp);
	ieee80211_ifattach(ic);
	ifp->if_percpuq = if_percpuq_create(ifp);
	if_register(ifp);

	sc->sc_newstate = ic->ic_newstate;
	ic->ic_newstate = rtwce_newstate;
	ieee80211_media_init(ic, rtwce_media_change, ieee80211_media_status);
	ieee80211_announce(ic);
	sc->sc_attached = true;
}

static bool
rtwce_suspend(device_t self, const pmf_qual_t *qual)
{
	struct rtwce_softc *sc = device_private(self);

	rtwce_stop(&sc->sc_ec.ec_if, 0);
	return true;
}

static bool
rtwce_resume(device_t self, const pmf_qual_t *qual)
{
	struct rtwce_softc *sc = device_private(self);
	struct ifnet *ifp = &sc->sc_ec.ec_if;

	if (ifp->if_flags & IFF_UP)
		(void)rtwce_init(ifp);
	return true;
}

/* Leave the chip powered off for whatever boots next. */
static bool
rtwce_shutdown(device_t self, int howto)
{
	struct rtwce_softc *sc = device_private(self);

	rtwce_stop(&sc->sc_ec.ec_if, 1);
	return true;
}

static int
rtwce_match(device_t parent, cfdata_t match, void *aux)
{
	const struct pci_attach_args *pa = aux;

	if (PCI_VENDOR(pa->pa_id) != PCI_VENDOR_REALTEK)
		return 0;
	return PCI_PRODUCT(pa->pa_id) == PCI_PRODUCT_REALTEK_RTL8821CE ||
	    PCI_PRODUCT(pa->pa_id) == 0xb821;
}

static void
rtwce_attach(device_t parent, device_t self, void *aux)
{
	struct rtwce_softc *sc = device_private(self);
	const struct pci_attach_args *pa = aux;
	char intrbuf[PCI_INTRSTR_LEN];
	const char *intrstr;
	pcireg_t type, csr;
	uint32_t cfg;
	u_int q;
	int error;

	sc->sc_dev = self;
	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;
	sc->sc_dmat = pa->pa_dmat;	/* 32-bit addresses */
	pci_aprint_devinfo(pa, NULL);

	error = pci_set_powerstate(pa->pa_pc, pa->pa_tag, PCI_PMCSR_STATE_D0);
	if (error && error != EOPNOTSUPP) {
		aprint_error_dev(self, "can't set power state: %d\n", error);
		return;
	}
	csr = pci_conf_read(pa->pa_pc, pa->pa_tag, PCI_COMMAND_STATUS_REG);
	csr &= ~PCI_COMMAND_MASTER_ENABLE;
	csr |= PCI_COMMAND_MEM_ENABLE;
	pci_conf_write(pa->pa_pc, pa->pa_tag, PCI_COMMAND_STATUS_REG, csr);
	sc->sc_csr = csr;

	type = pci_mapreg_type(pa->pa_pc, pa->pa_tag, RTWCE_BAR);
	if (pci_mapreg_map(pa, RTWCE_BAR, type, 0, &sc->sc_st, &sc->sc_sh,
	    NULL, &sc->sc_size) != 0) {
		aprint_error_dev(self, "can't map registers\n");
		return;
	}
	cfg = RD4(sc, REG_SYS_CFG1);
	if (cfg == 0xffffffff) {
		aprint_error_dev(self, "chip does not respond\n");
		return;
	}
	sc->sc_cut = BIT_GET_CHIP_VER(cfg);

	error = rtwce_dma_alloc(sc, &sc->sc_fwdma, RTWCE_DMA_SIZE);
	if (error == 0)
		error = rtwce_dma_alloc(sc, &sc->sc_rxdma, RX_DMA_SIZE);
	for (q = 0; error == 0 && q < RTWCE_NTXQ; q++)
		error = rtwce_dma_alloc(sc, &sc->sc_txq[q].dma, TX_DMA_SIZE);
	if (error) {
		aprint_error_dev(self, "can't allocate DMA memory: %d\n",
		    error);
		return;
	}

	/* Read the eFuse, then power off until the interface is up. */
	rtwce_ring_setup(sc);
	error = rtwce_power_on(sc);
	if (error) {
		aprint_error_dev(self, "power on failed: %d\n", error);
		return;
	}
	error = rtwce_read_mac(sc, sc->sc_mac);
	(void)rtwce_power_switch(sc, false);
	if (error) {
		aprint_error_dev(self, "eFuse read failed: %d\n", error);
		return;
	}
	aprint_normal_dev(self, "RTL8821CE cut %c, address %s\n",
	    'A' + sc->sc_cut, ether_sprintf(sc->sc_mac));

	if (pci_intr_alloc(pa, &sc->sc_pihp, NULL, 0)) {
		aprint_error_dev(self, "can't map interrupt\n");
		return;
	}
	intrstr = pci_intr_string(pa->pa_pc, sc->sc_pihp[0], intrbuf,
	    sizeof(intrbuf));
	callout_init(&sc->sc_scan_to, 0);
	callout_setfunc(&sc->sc_scan_to, rtwce_next_scan, sc);
	callout_init(&sc->sc_link_to, 0);
	callout_setfunc(&sc->sc_link_to, rtwce_link_tick, sc);
	sc->sc_sih = softint_establish(SOFTINT_NET, rtwce_softintr, sc);
	sc->sc_ih = pci_intr_establish_xname(pa->pa_pc, sc->sc_pihp[0],
	    IPL_NET, rtwce_intr, sc, device_xname(self));
	if (sc->sc_ih == NULL) {
		aprint_error_dev(self, "can't establish interrupt\n");
		return;
	}
	aprint_normal_dev(self, "interrupting at %s\n", intrstr);

	if (workqueue_create(&sc->sc_wq, device_xname(self), rtwce_reset_work,
	    sc, PRI_NONE, IPL_SOFTNET, 0)) {
		aprint_error_dev(self, "can't create workqueue\n");
		return;
	}
	rtwce_net_attach(sc);

	if (pmf_device_register1(self, rtwce_suspend, rtwce_resume,
	    rtwce_shutdown))
		pmf_class_network_register(self, &sc->sc_ec.ec_if);
	else
		aprint_error_dev(self, "can't establish power handler\n");
}

static int
rtwce_detach(device_t self, int flags)
{
	struct rtwce_softc *sc = device_private(self);
	struct ifnet *ifp = &sc->sc_ec.ec_if;
	u_int q;

	if (sc->sc_attached) {
		pmf_device_deregister(self);
		rtwce_stop(ifp, 1);
		workqueue_wait(sc->sc_wq, &sc->sc_reset_work);
		ieee80211_ifdetach(&sc->sc_ic);
		if_detach(ifp);
		callout_halt(&sc->sc_scan_to, NULL);
		callout_destroy(&sc->sc_scan_to);
		callout_halt(&sc->sc_link_to, NULL);
		callout_destroy(&sc->sc_link_to);
	}
	if (sc->sc_wq != NULL)
		workqueue_destroy(sc->sc_wq);
	if (sc->sc_ih != NULL)
		pci_intr_disestablish(sc->sc_pc, sc->sc_ih);
	if (sc->sc_sih != NULL)
		softint_disestablish(sc->sc_sih);
	if (sc->sc_pihp != NULL)
		pci_intr_release(sc->sc_pc, sc->sc_pihp, 1);
	rtwce_dma_free(sc, &sc->sc_fwdma);
	rtwce_dma_free(sc, &sc->sc_rxdma);
	for (q = 0; q < RTWCE_NTXQ; q++)
		rtwce_dma_free(sc, &sc->sc_txq[q].dma);
	if (sc->sc_size != 0)
		bus_space_unmap(sc->sc_st, sc->sc_sh, sc->sc_size);
	return 0;
}

MODULE(MODULE_CLASS_DRIVER, if_rtwce, "pci");

#ifdef _MODULE
#include "ioconf.c"
#endif

static int
if_rtwce_modcmd(modcmd_t cmd, void *opaque)
{
	int error = 0;

#ifdef _MODULE
	switch (cmd) {
	case MODULE_CMD_INIT:
		error = config_init_component(cfdriver_ioconf_rtwce,
		    cfattach_ioconf_rtwce, cfdata_ioconf_rtwce);
		break;
	case MODULE_CMD_FINI:
		error = config_fini_component(cfdriver_ioconf_rtwce,
		    cfattach_ioconf_rtwce, cfdata_ioconf_rtwce);
		break;
	default:
		error = ENOTTY;
		break;
	}
#endif

	return error;
}

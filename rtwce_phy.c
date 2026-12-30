/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * MAC, baseband and radio setup, and a passive scan, ported from Linux
 * rtw88 (mac.c, phy.c, coex.c, rtw8821c.c).
 *
 * Copyright(c) 2018-2019  Realtek Corporation
 * NetBSD port, 2026.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/kmem.h>
#include <sys/systm.h>

#include <net/if_ether.h>

#include <dev/pci/pcivar.h>

#include "rtwcevar.h"
#include "rtwce_tables.h"

#define REG_INIRTS_RATE_SEL	0x480
#define BIT_DIS_CHK_VHTSIGB_CRC		BIT(6)
#define REG_SND_PTCL_CTRL		0x0718

#define RF_BASE			0x2800
#define RF_MASK			0xfffff

#define RTK_PCI_RXBD_NUM	0x382
#define RTK_PCI_RXBD_DESA	0x338
#define RTK_PCI_RXBD_IDX	0x3b4
#define RTK_PCI_RXBD_DMA_RESET	(BIT(15) | BIT(20))

#define RX_COUNT		32
#define RX_STRIDE		12288
#define RX_BUFSIZE		11478
#define RX_DESC_SIZE		24
#define RX_DMA_SIZE		(PAGE_SIZE + RX_COUNT * RX_STRIDE)

#define MAX_NETWORKS		64

struct rtwce_rxbd {
	uint16_t buf_size;
	uint16_t pkt_size;
	uint32_t dma;
};

struct rtwce_found {
	uint8_t bssid[ETHER_ADDR_LEN];
};

struct rtwce_scan_state {
	struct rtwce_found net[MAX_NETWORKS];
	u_int nnet, frames, bad;
};

static void
mask4(struct rtwce_softc *sc, uint32_t reg, uint32_t mask, uint32_t val)
{
	if (mask != 0xffffffff)
		val = (RD4(sc, reg) & ~mask) |
		    ((val << (ffs(mask) - 1)) & mask);
	WR4(sc, reg, val);
}

static void
mask1(struct rtwce_softc *sc, uint32_t reg, uint8_t mask, uint8_t val)
{
	WR1(sc, reg, (RD1(sc, reg) & ~mask) |
	    ((val << (ffs(mask) - 1)) & mask));
}

static void
set1(struct rtwce_softc *sc, uint32_t reg, uint8_t bits)
{
	WR1(sc, reg, RD1(sc, reg) | bits);
}

static void
clr1(struct rtwce_softc *sc, uint32_t reg, uint8_t bits)
{
	WR1(sc, reg, RD1(sc, reg) & ~bits);
}

/*
 * RF registers are read through a memory window, but must be written
 * through the serial interface at 0xc90.
 */
static uint32_t
rf_read(struct rtwce_softc *sc, uint8_t addr)
{
	return RD4(sc, RF_BASE + addr * 4) & RF_MASK;
}

static void
rf_write(struct rtwce_softc *sc, uint8_t addr, uint32_t mask, uint32_t val)
{
	if (mask != RF_MASK)
		val = (rf_read(sc, addr) & ~mask) | (val << (ffs(mask) - 1));
	WR4(sc, 0xc90, (((uint32_t)addr << 20) | (val & RF_MASK)) & 0x0fffffff);
	delay(13);
}

enum rtwce_table { TBL_MAC, TBL_AGC, TBL_BB, TBL_RF };

static void
rtwce_cfg(struct rtwce_softc *sc, enum rtwce_table type, uint32_t addr,
    uint32_t data)
{
	switch (type) {
	case TBL_MAC:
		WR1(sc, addr, data);
		break;
	case TBL_AGC:
		WR4(sc, addr, data);
		break;
	case TBL_BB:
		if (addr == 0xfe)
			delay(50000);
		else if (addr == 0xfd)
			delay(5000);
		else if (addr == 0xfc)
			delay(1000);
		else if (addr == 0xfb)
			delay(50);
		else if (addr == 0xfa)
			delay(5);
		else if (addr == 0xf9)
			delay(1);
		else
			WR4(sc, addr, data);
		break;
	case TBL_RF:
		if (addr == 0xffe)
			delay(50000);
		else if (addr == 0xfe)
			delay(100);
		else {
			rf_write(sc, addr, RF_MASK, data);
			delay(1);
		}
		break;
	}
}

/* Does a table condition apply to this chip and board? */
static bool
rtwce_cond_match(struct rtwce_softc *sc, uint32_t cond)
{
	const u_int cut = (cond >> 24) & 0xf, pkg = (cond >> 12) & 0xf;
	const u_int intf = (cond >> 8) & 0xf, rfe = cond & 0xff;

	if (cut != 0 && cut != (sc->sc_cut ? sc->sc_cut : 15))
		return false;
	if (pkg != 0 && pkg != (sc->sc_pkg ? sc->sc_pkg : 15))
		return false;
	if (intf != 0 && intf != 1)		/* PCIe */
		return false;
	return rfe == sc->sc_rfe;
}

/* Tables are address/value pairs with if/else/endif markers. */
static void
rtwce_load_table(struct rtwce_softc *sc, enum rtwce_table type,
    const uint32_t *tbl, u_int n)
{
	uint32_t cond = 0;
	bool matched = true, skipped = false;
	u_int i;

	for (i = 0; i + 1 < n; i += 2) {
		const uint32_t w = tbl[i];

		if (w & BIT(31)) {		/* if, else, endif */
			switch ((w >> 28) & 3) {
			case 3:
				matched = true;
				skipped = false;
				break;
			case 2:
				matched = !skipped;
				break;
			default:
				cond = w;
				break;
			}
		} else if (w & BIT(30)) {	/* check the condition */
			if (!skipped) {
				matched = rtwce_cond_match(sc, cond);
				skipped = matched;
			} else
				matched = false;
		} else if (matched)
			rtwce_cfg(sc, type, w, tbl[i + 1]);
	}
}

#define LOAD(sc, type, t) rtwce_load_table((sc), (type), (t), __arraycount(t))

/* Queues, packet buffer layout and MAC registers. */
static int
rtwce_mac_init(struct rtwce_softc *sc)
{
	/* 512 pages of TX buffer; the last 52 are reserved. */
	const uint16_t boundary = 460, h2cq_page = 500;
	const uint32_t h2cq = h2cq_page << 7, h2cq_size = 8 << 7;

	/* VO/VI to normal, BE/BK to low, management extra, high to high. */
	WR2(sc, REG_TXDMA_PQ_MAP,
	    BIT_TXDMA_HIQ_MAP(3) | BIT_TXDMA_MGQ_MAP(0) |
	    BIT_TXDMA_BKQ_MAP(1) | BIT_TXDMA_BEQ_MAP(1) |
	    BIT_TXDMA_VIQ_MAP(2) | BIT_TXDMA_VOQ_MAP(2));
	WR1(sc, REG_CR, 0);
	WR1(sc, REG_CR, MAC_TRX_ENABLE);
	WR4(sc, REG_H2CQ_CSR, BIT_H2CQ_FULL);

	WR2(sc, REG_FIFOPAGE_INFO_1, 16);
	WR2(sc, REG_FIFOPAGE_INFO_2, 16);
	WR2(sc, REG_FIFOPAGE_INFO_3, 16);
	WR2(sc, REG_FIFOPAGE_INFO_4, 14);
	WR2(sc, REG_FIFOPAGE_INFO_5, boundary - 16 - 16 - 16 - 14 - 1);
	SET4(sc, REG_RQPN_CTRL_2, BIT_LD_RQPN);
	WR2(sc, REG_FIFOPAGE_CTRL_2, boundary);
	set1(sc, REG_FWHW_TXQ_CTRL + 2, BIT_EN_WR_FREE_TAIL >> 16);
	WR2(sc, REG_BCNQ_BDNY_V1, boundary);
	WR2(sc, REG_FIFOPAGE_CTRL_2 + 2, boundary);
	WR2(sc, REG_BCNQ1_BDNY_V1, boundary);
	WR4(sc, REG_RXFF_BNDY, 16384 - 256 - 1);
	set1(sc, REG_AUTO_LLT_V1, BIT_AUTO_INIT_LLT_V1);
	if (rtwce_wait(sc, REG_AUTO_LLT_V1, BIT_AUTO_INIT_LLT_V1, 0, 10000))
		return ETIMEDOUT;
	WR1(sc, REG_CR + 3, 0);

	/* Host to firmware command queue. */
	mask4(sc, REG_H2C_HEAD, 0x3ffff, h2cq);
	mask4(sc, REG_H2C_READ_ADDR, 0x3ffff, h2cq);
	mask4(sc, REG_H2C_TAIL, 0x3ffff, h2cq + h2cq_size);
	WR1(sc, REG_H2C_INFO, (RD1(sc, REG_H2C_INFO) & 0xfc) | 0x01);
	WR1(sc, REG_H2C_INFO, (RD1(sc, REG_H2C_INFO) & 0xfb) | 0x04);
	set1(sc, REG_TXDMA_OFFSET_CHK + 1, 0x80);

	/* Protocol. */
	WR1(sc, REG_AMPDU_MAX_TIME_V1, 0x70);
	set1(sc, REG_TX_HANG_CTRL, BIT_EN_EOF_V1);
	WR1(sc, REG_PRECNT_CTRL, (0x1e4 | BIT_EN_PRECNT) & 0xff);
	WR1(sc, REG_PRECNT_CTRL + 1, (0x1e4 | BIT_EN_PRECNT) >> 8);
	WR4(sc, REG_PROT_MODE_CTRL, 0x202008ff);
	WR2(sc, REG_BAR_MODE_CTRL + 2, 0x0801);
	WR1(sc, REG_FAST_EDCA_VOVI_SETTING, 6);
	WR1(sc, REG_FAST_EDCA_VOVI_SETTING + 2, 6);
	WR1(sc, REG_FAST_EDCA_BEBK_SETTING, 6);
	WR1(sc, REG_FAST_EDCA_BEBK_SETTING + 2, 6);
	set1(sc, REG_INIRTS_RATE_SEL, BIT(5));

	/* EDCA. */
	clr1(sc, REG_TIMER0_SRC_SEL, BIT_TSFT_SEL_TIMER0);
	WR2(sc, REG_TXPAUSE, 0);
	WR1(sc, REG_SLOT, 0x09);
	WR1(sc, REG_PIFS, 0x19);
	WR4(sc, REG_SIFS, 0x0a | (0x0e << BIT_SHIFT_SIFS_OFDM_CTX) |
	    (0x10 << BIT_SHIFT_SIFS_CCK_TRX) |
	    (0x10 << BIT_SHIFT_SIFS_OFDM_TRX));
	WR2(sc, REG_EDCA_VO_PARAM + 2, 0x186);
	WR2(sc, REG_EDCA_VI_PARAM + 2, 0x3bc);
	WR4(sc, REG_RD_NAV_NXT, 0x001b0005);
	WR2(sc, REG_RXTSF_OFFSET_CCK, 0x3030);
	set1(sc, REG_BCN_CTRL, BIT_EN_BCN_FUNCTION);
	WR4(sc, REG_TBTT_PROHIBIT, 0x04 | (0x64 << BIT_SHIFT_TBTT_HOLD_TIME_AP));
	WR1(sc, REG_DRVERLYINT, 0x04);
	WR1(sc, REG_BCNDMATIM, 0x02);
	clr1(sc, REG_TX_PTCL_CTRL + 1, BIT_SIFS_BK_EN >> 8);

	/* Receive filters: all management frames from any network. */
	WR4(sc, REG_RXFLTMAP0, 0x0fffffff);
	WR2(sc, REG_RXFLTMAP2, 0xffff);
	WR4(sc, REG_RCR, 0xe400220e);
	WR1(sc, REG_RX_PKT_LIMIT, 12288 >> 9);
	WR1(sc, REG_TCR + 2, 0x30);
	WR1(sc, REG_TCR + 1, 0x30);
	WR1(sc, REG_ACKTO_CCK, 0x40);
	set1(sc, REG_WMAC_TRXPTCL_CTL_H, BIT(1));
	set1(sc, REG_SND_PTCL_CTRL, BIT_DIS_CHK_VHTSIGB_CRC);
	WR4(sc, REG_WMAC_OPTION_FUNCTION + 8, 0xb0810041);
	WR1(sc, REG_WMAC_OPTION_FUNCTION + 4, 0x98);

	/* Ask for PHY status in front of each frame. */
	WR1(sc, REG_RX_DRVINFO_SZ, 4);
	WR1(sc, REG_TRXFF_BNDY + 1, (RD1(sc, REG_TRXFF_BNDY + 1) & 0xf0) | 0x0f);
	SET4(sc, REG_RCR, BIT_APP_PHYSTS);
	CLR4(sc, REG_WMAC_OPTION_FUNCTION + 4, BIT(8) | BIT(9));
	return 0;
}

static void
rtwce_phy_init(struct rtwce_softc *sc)
{
	uint8_t v;

	/* Power on and reset baseband and RF. */
	v = RD1(sc, REG_SYS_FUNC_EN) | BIT(6);		/* PCIe analog */
	WR1(sc, REG_SYS_FUNC_EN, v);
	WR1(sc, REG_SYS_FUNC_EN, v | BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST);
	WR1(sc, REG_SYS_FUNC_EN, v & ~(BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST));
	WR1(sc, REG_SYS_FUNC_EN, v | BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST);
	WR1(sc, REG_RF_CTRL, BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
	delay(10);
	WR1(sc, REG_WLRF1 + 3, BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
	delay(10);
	CLR4(sc, 0x808, BIT(28) | BIT(29));		/* RX path off */

	LOAD(sc, TBL_MAC, rtwce_tbl_mac);
	LOAD(sc, TBL_BB, rtwce_tbl_bb);
	LOAD(sc, TBL_AGC, rtwce_tbl_agc);
	if (sc->sc_rfe == 2 || sc->sc_rfe == 4)
		LOAD(sc, TBL_AGC, rtwce_tbl_agc_btg_type2);
	LOAD(sc, TBL_RF, rtwce_tbl_rf_a);

	mask4(sc, REG_AFE_XTAL_CTRL, 0x7e000000, sc->sc_xtal);
	mask4(sc, REG_AFE_PLL_CTRL, 0x7e, sc->sc_xtal);
	mask4(sc, 0x0a2c, BIT(18) | BIT(22), 0);	/* CCK report */

	SET4(sc, 0x808, BIT(28) | BIT(29));		/* RX path on */
	sc->sc_cck[0] = RD4(sc, 0xa24);
	sc->sc_cck[1] = RD4(sc, 0xa28);
	sc->sc_cck[2] = RD4(sc, 0xaac);
}

/*
 * The antenna is shared with Bluetooth.  There is no Bluetooth driver, so
 * give it to Wi-Fi.
 */
static void
rtwce_antenna(struct rtwce_softc *sc, bool is5g)
{
	const bool inverse = sc->sc_rfe == 3 || sc->sc_rfe == 11 ||
	    sc->sc_rfe == 4 || sc->sc_rfe == 12;
	const bool at_btg = sc->sc_rfe == 2 || sc->sc_rfe == 10 ||
	    sc->sc_rfe == 7 || sc->sc_rfe == 15 || sc->sc_rfe == 4 ||
	    sc->sc_rfe == 12;
	uint32_t v;

	/* Grant: Bluetooth always low, Wi-Fi always high. */
	if (rtwce_wait(sc, LTECOEX_ACCESS_CTRL, LTECOEX_READY, LTECOEX_READY,
	    10000) == 0) {
		WR4(sc, LTECOEX_ACCESS_CTRL, 0x800f0038);
		v = RD4(sc, LTECOEX_READ_DATA);
		WR4(sc, LTECOEX_WRITE_DATA, (v & ~0xff00U) | 0x7700);
		WR4(sc, LTECOEX_ACCESS_CTRL, 0xc00f0038);
	}
	/* Wi-Fi controls the antenna path. */
	set1(sc, REG_SYS_SDIO_CTRL + 3, BIT_LTE_MUX_CTRL_PATH >> 24);

	if (sc->sc_rfe == 5 || sc->sc_rfe == 13 || sc->sc_rfe == 6 ||
	    sc->sc_rfe == 14)
		return;				/* no antenna switch */

	CLR4(sc, REG_LED_CFG, BIT_DPDT_SEL_EN);
	SET4(sc, REG_LED_CFG, BIT_DPDT_WL_SEL);
	mask1(sc, REG_RFE_CTRL8, BIT_MASK_RFE_SEL89, 0x77);
	if (at_btg)
		v = inverse ? 2 : (sc->sc_rfe != 4 && sc->sc_rfe != 2 ? 3 : 2);
	else if (is5g)
		v = inverse ? 2 : 1;
	else
		v = inverse ? 1 : 2;
	mask4(sc, REG_RFE_CTRL8, 0xf0000000, v);
	set1(sc, 0x67, BIT(5) | BIT(4));
}

/* Tune to a 20 MHz channel. */
static void
rtwce_set_channel(struct rtwce_softc *sc, u_int chan)
{
	const bool is5g = chan > 14;
	const bool btg = sc->sc_rfe == 2 || sc->sc_rfe == 4 ||
	    sc->sc_rfe == 7 || sc->sc_rfe == 10 || sc->sc_rfe == 12 ||
	    sc->sc_rfe == 15;
	uint32_t v, rf18;

	/* Baseband. */
	if (!is5g) {
		mask4(sc, 0x808, BIT(28), 1);
		mask4(sc, 0x454, BIT(7), 0);
		mask4(sc, 0xa80, BIT(18), 0);
		mask4(sc, 0x814, 0x0000fc00, 15);
		mask4(sc, 0xc1c, 0xf00, 0);
		mask4(sc, 0x860, 0x1ffe0000, 0x96a);
		WR4(sc, 0xa24, sc->sc_cck[0]);
		mask4(sc, 0xa28, 0xffff, sc->sc_cck[1] & 0xffff);
		WR4(sc, 0xaac, sc->sc_cck[2]);
	} else {
		mask4(sc, 0xa80, BIT(18), 1);
		mask4(sc, 0x454, BIT(7), 1);
		mask4(sc, 0x808, BIT(28), 0);
		mask4(sc, 0x814, 0x0000fc00, 15);
		mask4(sc, 0xc1c, 0xf00, chan <= 64 ? 1 : chan <= 144 ? 2 : 3);
		mask4(sc, 0x860, 0x1ffe0000, chan <= 48 ? 0x494 :
		    chan <= 64 ? 0x453 : chan <= 116 ? 0x452 : 0x412);
	}
	v = RD4(sc, 0x8ac);
	WR4(sc, 0x8ac, (v & 0xffcffc00) | 0x10010000);
	mask4(sc, 0x8c4, BIT(30), 1);

	/* MAC. */
	WR1(sc, REG_DATA_SC, 0);
	CLR4(sc, REG_WMAC_TRXPTCL_CTL, BIT_RFMOD);
	v = RD4(sc, REG_AFE_CTRL1) & ~BIT_MAC_CLK_SEL;
	WR4(sc, REG_AFE_CTRL1, v);			/* 80 MHz clock */
	WR1(sc, REG_USTIME_TSF, MAC_CLK_SPEED);
	WR1(sc, REG_USTIME_EDCA, MAC_CLK_SPEED);
	v = RD1(sc, REG_CCK_CHECK) & ~BIT_CHECK_CCK_EN;
	if (is5g)
		v |= BIT_CHECK_CCK_EN;
	WR1(sc, REG_CCK_CHECK, v);

	/* RF. */
	rf18 = rf_read(sc, 0x18);
	rf18 &= ~(BIT(16) | BIT(9) | BIT(8) | 0xff | BIT(18) | BIT(17) |
	    BIT(11) | BIT(10));
	rf18 |= (is5g ? BIT(16) | BIT(8) : 0) | chan | BIT(11) | BIT(10);
	if (chan >= 100 && chan <= 140)
		rf18 |= BIT(17);
	else if (chan > 140)
		rf18 |= BIT(18);

	SET4(sc, 0x1080, BIT(16));
	SET4(sc, 0x000, BIT(26));
	v = RD4(sc, 0xcb8);
	v &= ~(BIT(16) | BIT(18) | BIT(20) | BIT(22) | BIT(21) | BIT(23));
	if (is5g)
		v |= BIT(20) | BIT(22) | BIT(23);
	else if (btg) {
		v |= BIT(16);
		mask4(sc, 0xa84, 0x00ff0000, 0x0e);
		mask4(sc, 0xa80, 0x0000ffff, 0xfc84);
	} else {
		v |= BIT(20) | BIT(22) | BIT(21);
		mask4(sc, 0xa84, 0x00ff0000, 0x12);
		mask4(sc, 0xa80, 0x0000ffff, 0x7532);
	}
	WR4(sc, 0xcb8, v);
	if (!is5g) {
		rf_write(sc, 0xdf, BIT(6), 1);
		rf_write(sc, 0x64, 0xf, 0xf);
	} else
		rf_write(sc, 0xdf, BIT(6), 0);
	rf_write(sc, 0x18, RF_MASK, rf18);
	rf_write(sc, 0xb8, BIT(19), 0);
	rf_write(sc, 0xb8, BIT(19), 1);

	/* RX filter for 20 MHz. */
	mask4(sc, 0x948, BIT(29) | BIT(28), 2);
	mask4(sc, 0x94c, BIT(29) | BIT(28), 2);
	mask4(sc, 0xc20, BIT(31), 1);
	mask4(sc, 0x8f0, BIT(31), 0);

	rtwce_antenna(sc, is5g);
}

static int
rtwce_rx_alloc(struct rtwce_softc *sc)
{
	struct rtwce_rxbd *bd;
	void *kva;
	uint32_t pa;
	u_int i;
	int error, nsegs;

	error = bus_dmamem_alloc(sc->sc_dmat, RX_DMA_SIZE, PAGE_SIZE, 0,
	    &sc->sc_rxseg, 1, &nsegs, BUS_DMA_WAITOK);
	if (error)
		return error;
	error = bus_dmamem_map(sc->sc_dmat, &sc->sc_rxseg, nsegs, RX_DMA_SIZE,
	    &kva, BUS_DMA_WAITOK | BUS_DMA_COHERENT);
	if (error)
		goto free;
	error = bus_dmamap_create(sc->sc_dmat, RX_DMA_SIZE, 1, RX_DMA_SIZE, 0,
	    BUS_DMA_WAITOK, &sc->sc_rxmap);
	if (error)
		goto unmap;
	error = bus_dmamap_load(sc->sc_dmat, sc->sc_rxmap, kva, RX_DMA_SIZE,
	    NULL, BUS_DMA_WAITOK);
	if (error)
		goto destroy;

	sc->sc_rx = kva;
	sc->sc_rxnext = 0;
	memset(sc->sc_rx, 0, RX_DMA_SIZE);
	bd = kva;
	pa = sc->sc_rxmap->dm_segs[0].ds_addr;
	for (i = 0; i < RX_COUNT; i++) {
		bd[i].buf_size = htole16(RX_BUFSIZE);
		bd[i].dma = htole32(pa + PAGE_SIZE + i * RX_STRIDE);
	}
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxmap, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	return 0;

destroy:
	bus_dmamap_destroy(sc->sc_dmat, sc->sc_rxmap);
unmap:
	bus_dmamem_unmap(sc->sc_dmat, kva, RX_DMA_SIZE);
free:
	bus_dmamem_free(sc->sc_dmat, &sc->sc_rxseg, 1);
	return error;
}

static void
rtwce_rx_free(struct rtwce_softc *sc)
{
	bus_dmamap_unload(sc->sc_dmat, sc->sc_rxmap);
	bus_dmamap_destroy(sc->sc_dmat, sc->sc_rxmap);
	bus_dmamem_unmap(sc->sc_dmat, sc->sc_rx, RX_DMA_SIZE);
	bus_dmamem_free(sc->sc_dmat, &sc->sc_rxseg, 1);
}

/* Print each network once, from its beacons and probe responses. */
static void
rtwce_frame(struct rtwce_softc *sc, struct rtwce_scan_state *st,
    const uint8_t *f, u_int len, u_int chan)
{
	char name[33];
	u_int off, i, n;

	if (len < 36 || (f[0] != 0x80 && f[0] != 0x50))
		return;
	for (i = 0; i < st->nnet; i++)
		if (memcmp(st->net[i].bssid, f + 16, ETHER_ADDR_LEN) == 0)
			return;
	if (st->nnet == MAX_NETWORKS)
		return;
	memcpy(st->net[st->nnet++].bssid, f + 16, ETHER_ADDR_LEN);

	name[0] = '\0';
	for (off = 36; off + 2 <= len && off + 2 + f[off + 1] <= len;
	    off += 2 + f[off + 1]) {
		if (f[off] == 0) {		/* SSID */
			n = uimin(f[off + 1], 32);
			for (i = 0; i < n; i++) {
				const uint8_t c = f[off + 2 + i];
				name[i] = c >= 0x20 && c != 0x7f ? c : '?';
			}
			name[n] = '\0';
		} else if (f[off] == 3 && f[off + 1] == 1)
			chan = f[off + 2];	/* DS parameter set */
	}
	aprint_normal_dev(sc->sc_dev, "found \"%s\" %s channel %u\n", name,
	    ether_sprintf(f + 16), chan);
}

static void
rtwce_rx_poll(struct rtwce_softc *sc, struct rtwce_scan_state *st, u_int chan)
{
	struct rtwce_rxbd * const bd = (void *)sc->sc_rx;
	const u_int hw = (RD4(sc, RTK_PCI_RXBD_IDX) >> 16) & 0xfff;

	if (hw >= RX_COUNT)
		return;
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxmap, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	while (sc->sc_rxnext != hw) {
		const u_int i = sc->sc_rxnext;
		const uint8_t *p = sc->sc_rx + PAGE_SIZE + i * RX_STRIDE;
		const uint32_t w0 = le32dec(p), w2 = le32dec(p + 8);
		const u_int len = w0 & 0x3fff;
		const u_int off = RX_DESC_SIZE + ((w0 >> 16) & 0xf) * 8 +
		    ((w0 >> 24) & 3);

		st->frames++;
		if (w0 & (BIT(14) | BIT(15)))		/* CRC, ICV */
			st->bad++;
		else if (!(w2 & BIT(28)) && len >= 4 &&	/* not firmware */
		    off + len <= RX_BUFSIZE)
			rtwce_frame(sc, st, p + off, len - 4, chan);

		bd[i].buf_size = htole16(RX_BUFSIZE);
		bd[i].pkt_size = 0;
		sc->sc_rxnext = (i + 1) % RX_COUNT;
	}
	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxmap, 0, RX_DMA_SIZE,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	WR2(sc, RTK_PCI_RXBD_IDX, sc->sc_rxnext);
}

/* Listen on each channel and print the networks heard.  Never transmits. */
void
rtwce_scan(struct rtwce_softc *sc)
{
	static const uint8_t channels[] = {
		1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
		36, 40, 44, 48, 149, 153, 157, 161, 165
	};
	struct rtwce_scan_state *st;
	u_int i, t;

	if (rtwce_rx_alloc(sc)) {
		aprint_error_dev(sc->sc_dev, "can't allocate RX memory\n");
		return;
	}
	st = kmem_zalloc(sizeof(*st), KM_SLEEP);

	/* Firmware is up: restart the rings and add the receive ring. */
	rtwce_ring_setup(sc);
	WR2(sc, RTK_PCI_RXBD_NUM, RX_COUNT);
	WR4(sc, RTK_PCI_RXBD_DESA, sc->sc_rxmap->dm_segs[0].ds_addr);
	WR4(sc, 0x39c, 0xffffffff);
	SET4(sc, 0x300, RTK_PCI_RXBD_DMA_RESET);

	if (rtwce_mac_init(sc)) {
		aprint_error_dev(sc->sc_dev, "MAC setup failed\n");
		goto out;
	}
	rtwce_phy_init(sc);
	for (i = 0; i < __arraycount(channels); i++) {
		rtwce_set_channel(sc, channels[i]);
		for (t = 0; t < 30; t++) {	/* 300 ms */
			delay(10000);
			rtwce_rx_poll(sc, st, channels[i]);
		}
	}
	aprint_normal_dev(sc->sc_dev,
	    "scan: %u networks, %u frames, %u bad\n",
	    st->nnet, st->frames, st->bad);
out:
	WR1(sc, REG_CR, 0);
	kmem_free(st, sizeof(*st));
	rtwce_rx_free(sc);
}

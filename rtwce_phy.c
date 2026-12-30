/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * MAC, baseband and radio setup, ported from Linux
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
int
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

void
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
	sc->sc_igi_def = sc->sc_igi = RD4(sc, 0xc50) & 0x7f;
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

/*
 * Set the transmit power of the CCK and OFDM rates: the card's calibrated
 * base value plus the by-rate offset, never above the regulatory limit.
 */
static int
rtwce_5g_index(u_int chan)
{
	u_int i;

	for (i = 0; i < __arraycount(rtwce_5g); i++)
		if (rtwce_5g[i].chan == chan)
			return i;
	return -1;
}

/* The channels we have power data for, and so may transmit on. */
bool
rtwce_channel_ok(u_int chan)
{
	return (chan >= 1 && chan <= 11) || rtwce_5g_index(chan) >= 0;
}

/*
 * Set the transmit power of the CCK and OFDM rates: the card's calibrated
 * base value plus the by-rate offset, never above the regulatory limit.
 */
static void
rtwce_set_txpower(struct rtwce_softc *sc, u_int chan)
{
	static const uint32_t swing[4] = { 0x200, 0x16a, 0x101, 0x0b6 };
	const bool is5g = chan > 14;
	const int ch5 = is5g ? rtwce_5g_index(chan) : -1;
	const u_int group = chan <= 2 ? 0 : chan <= 5 ? 1 : chan <= 8 ? 2 : 3;
	const u_int bbswing = is5g ? sc->sc_swing5 : sc->sc_swing;
	uint32_t word = 0;
	u_int rate;

	mask4(sc, 0xc1c, 0xffe00000, swing[(bbswing > 9 ? 0 : bbswing) / 3]);

	/* Rates 0-3 are CCK (2.4 GHz only), 4-11 are OFDM. */
	for (rate = is5g ? 4 : 0; rate < 12; rate++) {
		const bool cck = rate < 4;
		const int8_t *table;
		int base, ref, limit, off, idx;

		if (is5g)
			base = sc->sc_pwr5[rtwce_5g[ch5].group];
		else
			base = cck ? sc->sc_pwr_cck[group] :
			    sc->sc_pwr_ht40[group];
		if (base > 0x3f)
			base = 0x20;		/* not programmed */
		if (!cck)
			base += is5g ? sc->sc_pwr5_ofdm_diff :
			    sc->sc_pwr_ofdm_diff;

		table = is5g ? rtwce_rate_ofdm_5g : rtwce_rate_ofdm;
		ref = cck ? rtwce_rate_cck[3] : table[7];
		off = (cck ? rtwce_rate_cck[rate] : table[rate - 4]) - ref;
		if (is5g)
			limit = rtwce_5g[ch5].limit;
		else
			limit = (cck ? rtwce_limit_cck :
			    rtwce_limit_ofdm)[chan - 1];
		off = imin(off, limit - ref);
		idx = imax(0, imin(base + off, 0x3f));

		word |= (uint32_t)idx << ((rate & 3) * 8);
		if ((rate & 3) == 3) {
			WR4(sc, 0x1d00 + (rate & ~3), word);
			word = 0;
		}
	}
}

/* Tune to a 20 MHz channel. */
void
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
	if (rtwce_channel_ok(chan))
		rtwce_set_txpower(sc, chan);

	/* Rates for ACK and CTS replies; no CCK on 5 GHz. */
	WR4(sc, REG_RRSR, (RD4(sc, REG_RRSR) & ~0xfffffU) |
	    (is5g ? 0x150 : 0x15f));
	sc->sc_chan = chan;
}

/* Undo sensitivity adjustments, as before scanning. */
void
rtwce_dig_reset(struct rtwce_softc *sc)
{
	sc->sc_igi = sc->sc_igi_def;
	mask4(sc, 0xc50, 0x7f, sc->sc_igi);
}

/*
 * Dynamic initial gain, simplified from rtw_phy_dig().  Raise the
 * receiver's threshold when noise triggers it falsely too often, lower it
 * when the air is quiet, within bounds set by the access point's signal.
 * Called every other second while associated.
 */
void
rtwce_dig(struct rtwce_softc *sc)
{
	u_int fa, igi, rssi, lower, upper;

	fa = RD2(sc, 0xf48);			/* OFDM false alarms */
	if (RD4(sc, 0x808) & BIT(28))		/* CCK receiver on */
		fa += RD2(sc, 0xa5c);

	/* Restart the hardware counters. */
	SET4(sc, 0x9a4, BIT(17));
	CLR4(sc, 0x9a4, BIT(17));
	CLR4(sc, 0xa2c, BIT(15));
	SET4(sc, 0xa2c, BIT(15));
	SET4(sc, 0xb58, BIT(0));
	CLR4(sc, 0xb58, BIT(0));

	igi = sc->sc_igi;
	if (fa > 750)
		igi += 4;
	else if (fa > 500)
		igi += 3;
	else if (fa > 250)
		igi += 2;
	igi -= 2;

	rssi = uimax(sc->sc_rssi, 0x1c);
	lower = uimin(rssi, 0x40);
	upper = uimin(lower + 15, uimin(0x5a, rssi + 15));
	igi = uimax(lower, uimin(igi, upper));

	if (igi != sc->sc_igi) {
		sc->sc_igi = igi;
		mask4(sc, 0xc50, 0x7f, igi);
	}
}

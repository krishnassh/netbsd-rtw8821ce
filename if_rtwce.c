/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * NetBSD driver for the Realtek RTL8821CE, ported from Linux rtw88.
 *
 * Copyright(c) 2018-2019  Realtek Corporation
 * NetBSD port, 2026.
 *
 * Stage 2: attach, power on, read the MAC address, load the firmware and
 * check that it starts, power off.  No 802.11 support yet.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/endian.h>
#include <sys/kmem.h>
#include <sys/module.h>
#include <sys/systm.h>

#include <net/if_ether.h>

#include <dev/firmload.h>
#include <dev/pci/pcidevs.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>

#define BIT(n)			(1U << (n))
#define GENMASK(h, l)		((uint32_t)__BITS(h, l))

#include "rtwce_reg.h"

/* Power sequence format, from rtw88 main.h. */
struct rtw_pwr_seq_cmd {
	uint16_t offset;
	uint8_t cut_mask;
	uint8_t intf_mask;
	uint8_t base:4;
	uint8_t cmd:4;
	uint8_t mask;
	uint8_t value;
};

#define RTW_PWR_CMD_READ	0x00
#define RTW_PWR_CMD_WRITE	0x01
#define RTW_PWR_CMD_POLLING	0x02
#define RTW_PWR_CMD_DELAY	0x03
#define RTW_PWR_CMD_END		0x04

#define RTW_PWR_ADDR_MAC	0x00
#define RTW_PWR_ADDR_USB	0x01
#define RTW_PWR_ADDR_PCIE	0x02
#define RTW_PWR_ADDR_SDIO	0x03

#define RTW_PWR_INTF_SDIO_MSK	BIT(0)
#define RTW_PWR_INTF_USB_MSK	BIT(1)
#define RTW_PWR_INTF_PCI_MSK	BIT(2)
#define RTW_PWR_INTF_ALL_MSK	(BIT(0) | BIT(1) | BIT(2) | BIT(3))

#define RTW_PWR_CUT_TEST_MSK	BIT(0)
#define RTW_PWR_CUT_A_MSK	BIT(1)
#define RTW_PWR_CUT_B_MSK	BIT(2)
#define RTW_PWR_CUT_C_MSK	BIT(3)
#define RTW_PWR_CUT_D_MSK	BIT(4)
#define RTW_PWR_CUT_E_MSK	BIT(5)
#define RTW_PWR_CUT_F_MSK	BIT(6)
#define RTW_PWR_CUT_G_MSK	BIT(7)
#define RTW_PWR_CUT_ALL_MSK	0xFF

enum { RTW_PWR_DELAY_US, RTW_PWR_DELAY_MS };

#include "rtwce_pwrseq.h"

/* Chip constants, from rtw8821c.c and pci.c. */
#define RTWCE_BAR		PCI_BAR(2)
#define RTWCE_RPWM		0x03d9
#define RTWCE_SYS_FUNC_EN	0xd8
#define RTWCE_EFUSE_SIZE	512	/* physical and logical */
#define RTWCE_EFUSE_PROTECT	96
#define RTWCE_EFUSE_MAC		0xd0	/* offset in the logical map */
#define RTWCE_POLL_COUNT	20000

#define RTWCE_FIRMWARE		"rtw8821c_fw.bin"
#define RTWCE_FW_MAXSIZE	(256 * 1024)
#define RTWCE_FW_HDR_SIZE	64
#define RTWCE_FW_CHKSUM_SIZE	8
#define RTWCE_FW_CHUNK		4096
#define RTWCE_TXDESC_SIZE	48
#define RTWCE_QSEL_BEACON	16
#define RTWCE_RATEID_G		7
#define RTWCE_RATE_6M		0x04

/* OCP addresses, from mac.h. */
#define RTWCE_OCP_TXBUF		0x18780000
#define RTWCE_OCP_DMEM		0x00200000

/* PCIe DMA registers, from pci.h. */
#define RTK_PCI_CTRL		0x300
#define BIT_RX_TAG_EN		BIT(15)
#define BIT_RST_TRXDMA_INTF	BIT(20)
#define RTK_PCI_TXBD_DESA_BCNQ	0x308
#define RTK_PCI_TXBD_BCN_WORK	0x383
#define BIT_PCI_BCNQ_FLAG	BIT(4)
#define RTK_PCI_TXBD_RWPTR_CLR	0x39c
#define RTK_PCI_TXBD_H2CQ_CSR	0x1330
#define BIT_CLR_H2CQ_HW_IDX	BIT(8)
#define BIT_CLR_H2CQ_HOST_IDX	BIT(16)
#define RTK_PCI_HIMR0		0x0b0
#define RTK_PCI_HIMR1		0x0b8
#define RTK_PCI_HIMR3		0x10b8

/*
 * DMA area: the beacon queue ring, which carries the firmware, a zeroed
 * ring that all unused queues point at, and the packet buffer.
 */
#define RTWCE_DMA_BCNQ		0
#define RTWCE_DMA_IDLE		4096
#define RTWCE_DMA_BUF		8192
#define RTWCE_DMA_SIZE		16384

/* TX buffer descriptor, from pci.h. */
struct rtwce_txbd {
	uint16_t buf_size;
	uint16_t psb_len;
	uint32_t dma;
};

struct rtwce_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_st;
	bus_space_handle_t	sc_sh;
	bus_size_t		sc_size;
	uint8_t			sc_cut;

	bus_dma_tag_t		sc_dmat;
	bus_dmamap_t		sc_map;
	bus_dma_segment_t	sc_seg;
	uint8_t			*sc_dma;
};

#define RD1(sc, r)	bus_space_read_1((sc)->sc_st, (sc)->sc_sh, (r))
#define RD2(sc, r)	bus_space_read_2((sc)->sc_st, (sc)->sc_sh, (r))
#define RD4(sc, r)	bus_space_read_4((sc)->sc_st, (sc)->sc_sh, (r))
#define WR1(sc, r, v)	bus_space_write_1((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define WR2(sc, r, v)	bus_space_write_2((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define WR4(sc, r, v)	bus_space_write_4((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define SET4(sc, r, b)	WR4((sc), (r), RD4((sc), (r)) | (b))
#define CLR4(sc, r, b)	WR4((sc), (r), RD4((sc), (r)) & ~(b))

static int	rtwce_match(device_t, cfdata_t, void *);
static void	rtwce_attach(device_t, device_t, void *);
static int	rtwce_detach(device_t, int);

CFATTACH_DECL_NEW(rtwce, sizeof(struct rtwce_softc),
    rtwce_match, rtwce_attach, rtwce_detach, NULL);

static int
rtwce_poll(struct rtwce_softc *sc, const struct rtw_pwr_seq_cmd *cmd)
{
	int i;

	for (i = 0; i < RTWCE_POLL_COUNT; i++) {
		if ((RD1(sc, cmd->offset) & cmd->mask) ==
		    (cmd->value & cmd->mask))
			return 0;
		delay(50);
	}
	return ETIMEDOUT;
}

static int
rtwce_run_pwr_seq(struct rtwce_softc *sc,
    const struct rtw_pwr_seq_cmd * const *seq)
{
	const struct rtw_pwr_seq_cmd *c;
	const uint8_t cut_mask = 1U << (sc->sc_cut + 1);
	uint8_t v;

	for (; *seq != NULL; seq++) {
		for (c = *seq; c->cmd != RTW_PWR_CMD_END; c++) {
			if (!(c->intf_mask & RTW_PWR_INTF_PCI_MSK) ||
			    !(c->cut_mask & cut_mask))
				continue;

			switch (c->cmd) {
			case RTW_PWR_CMD_WRITE:
				v = RD1(sc, c->offset) & ~c->mask;
				WR1(sc, c->offset, v | (c->value & c->mask));
				break;
			case RTW_PWR_CMD_POLLING:
				if (rtwce_poll(sc, c) == 0)
					break;
				/* PCIe: toggle PFM_WOWL and try once more. */
				v = RD1(sc, REG_SYS_PW_CTRL);
				WR1(sc, REG_SYS_PW_CTRL, v | BIT_PFM_WOWL);
				WR1(sc, REG_SYS_PW_CTRL, v & ~BIT_PFM_WOWL);
				if (rtwce_poll(sc, c) == 0)
					break;
				aprint_error_dev(sc->sc_dev,
				    "power poll timed out at 0x%x\n",
				    c->offset);
				return ETIMEDOUT;
			case RTW_PWR_CMD_DELAY:
				if (c->value == RTW_PWR_DELAY_US)
					delay(c->offset);
				else
					delay(c->offset * 1000);
				break;
			case RTW_PWR_CMD_READ:
				break;
			default:
				return EINVAL;
			}
		}
	}
	return 0;
}

static void
rtwce_pre_system_cfg(struct rtwce_softc *sc)
{
	WR1(sc, REG_RSV_CTRL, 0);
	SET4(sc, REG_HCI_OPT_CTRL, BIT_USB_SUS_DIS);

	/* Pin mux. */
	SET4(sc, REG_PAD_CTRL1, BIT_PAPE_WLBT_SEL | BIT_LNAON_WLBT_SEL);
	CLR4(sc, REG_LED_CFG, BIT_PAPE_SEL_EN | BIT_LNAON_SEL_EN);
	SET4(sc, REG_GPIO_MUXCFG, BIT_WLRFE_4_5_EN);

	/* Keep baseband and RF off. */
	WR1(sc, REG_SYS_FUNC_EN, RD1(sc, REG_SYS_FUNC_EN) &
	    ~(BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST));
	WR1(sc, REG_RF_CTRL, RD1(sc, REG_RF_CTRL) &
	    ~(BIT_RF_SDM_RSTB | BIT_RF_RSTB | BIT_RF_EN));
	CLR4(sc, REG_WLRF1, BIT_WLRF1_BBRF_EN);
}

/* Returns EALREADY if the chip is already in the requested state. */
static int
rtwce_power_switch(struct rtwce_softc *sc, bool on)
{
	uint8_t rpwm;

	/* Firmware left running (warm reboot from another OS): wake it. */
	rpwm = RD1(sc, RTWCE_RPWM);
	if (RD2(sc, REG_MCUFW_CTRL) == 0xc078)
		WR1(sc, RTWCE_RPWM, (rpwm ^ BIT_RPWM_TOGGLE) &
		    BIT_RPWM_TOGGLE);

	if (on == (RD1(sc, REG_CR) != 0xea))
		return EALREADY;

	return rtwce_run_pwr_seq(sc,
	    on ? card_enable_flow_8821c : card_disable_flow_8821c);
}

static int
rtwce_power_on(struct rtwce_softc *sc)
{
	uint32_t v;
	int error;

	rtwce_pre_system_cfg(sc);
	error = rtwce_power_switch(sc, true);
	if (error == EALREADY) {
		(void)rtwce_power_switch(sc, false);
		rtwce_pre_system_cfg(sc);
		error = rtwce_power_switch(sc, true);
	}
	if (error)
		return error;

	SET4(sc, REG_CPU_DMEM_CON, BIT_WL_PLATFORM_RST | BIT_DDMA_EN);
	WR1(sc, REG_SYS_FUNC_EN + 1,
	    RD1(sc, REG_SYS_FUNC_EN + 1) | RTWCE_SYS_FUNC_EN);
	WR1(sc, REG_CR_EXT + 3, (RD1(sc, REG_CR_EXT + 3) & 0xf0) | 0x0c);

	/* Firmware will be loaded by the driver, not from flash. */
	v = RD4(sc, REG_MCUFW_CTRL);
	if (v & BIT_BOOT_FSPI_EN) {
		WR4(sc, REG_MCUFW_CTRL, v & ~BIT_BOOT_FSPI_EN);
		CLR4(sc, REG_GPIO_MUXCFG, BIT_FSPI_EN);
	}
	return 0;
}

static int
rtwce_read_physical_efuse(struct rtwce_softc *sc, uint8_t *map)
{
	uint32_t ctl, addr;
	int i;

	/* Select the Wi-Fi bank and turn off the 2.5V LDO. */
	CLR4(sc, REG_LDO_EFUSE_CTRL, BIT_MASK_EFUSE_BANK_SEL);
	WR1(sc, REG_LDO_EFUSE_CTRL + 3,
	    RD1(sc, REG_LDO_EFUSE_CTRL + 3) & ~BIT(7));

	ctl = RD4(sc, REG_EFUSE_CTRL);
	for (addr = 0; addr < RTWCE_EFUSE_SIZE; addr++) {
		ctl &= ~(BIT_MASK_EF_DATA | BITS_EF_ADDR);
		ctl |= (addr & BIT_MASK_EF_ADDR) << BIT_SHIFT_EF_ADDR;
		WR4(sc, REG_EFUSE_CTRL, ctl & ~BIT_EF_FLAG);

		for (i = 0; i < 100000; i++) {
			delay(1);
			ctl = RD4(sc, REG_EFUSE_CTRL);
			if (ctl & BIT_EF_FLAG)
				break;
		}
		if ((ctl & BIT_EF_FLAG) == 0)
			return ETIMEDOUT;
		map[addr] = ctl & BIT_MASK_EF_DATA;
	}
	return 0;
}

/* Expand the block-compressed eFuse into the logical map. */
static int
rtwce_parse_efuse(const uint8_t *phy, uint8_t *log)
{
	const u_int end = RTWCE_EFUSE_SIZE - RTWCE_EFUSE_PROTECT;
	u_int p = 0, l, blk, words, i;
	uint8_t h1, h2;

	memset(log, 0xff, RTWCE_EFUSE_SIZE);
	while (p < end) {
		h1 = phy[p];
		h2 = phy[p + 1];
		if (h1 == 0xff || ((h1 & 0x1f) == 0x0f && h2 == 0xff))
			break;

		if ((h1 & 0x1f) == 0x0f) {
			blk = ((h2 & 0xf0) >> 1) | ((h1 >> 5) & 0x07);
			words = h2 & 0x0f;
			p += 2;
		} else {
			blk = (h1 & 0xf0) >> 4;
			words = h1 & 0x0f;
			p += 1;
		}

		for (i = 0; i < 4; i++) {
			if (words & BIT(i))	/* bit set: not written */
				continue;
			l = (blk << 3) + (i << 1);
			if (p + 2 > end || l + 2 > RTWCE_EFUSE_SIZE)
				return EINVAL;
			log[l] = phy[p];
			log[l + 1] = phy[p + 1];
			p += 2;
		}
	}
	return 0;
}

static int
rtwce_read_mac(struct rtwce_softc *sc, uint8_t *mac)
{
	uint8_t *phy, *log;
	int error;

	phy = kmem_alloc(RTWCE_EFUSE_SIZE, KM_SLEEP);
	log = kmem_alloc(RTWCE_EFUSE_SIZE, KM_SLEEP);

	error = rtwce_read_physical_efuse(sc, phy);
	if (error == 0)
		error = rtwce_parse_efuse(phy, log);
	if (error == 0)
		memcpy(mac, log + RTWCE_EFUSE_MAC, ETHER_ADDR_LEN);

	kmem_free(log, RTWCE_EFUSE_SIZE);
	kmem_free(phy, RTWCE_EFUSE_SIZE);
	return error;
}

/* Wait until (register & mask) == want. */
static int
rtwce_wait(struct rtwce_softc *sc, uint32_t reg, uint32_t mask, uint32_t want,
    int usec)
{
	for (; usec > 0; usec -= 10) {
		if ((RD4(sc, reg) & mask) == want)
			return 0;
		delay(10);
	}
	return ETIMEDOUT;
}

static int
rtwce_dma_alloc(struct rtwce_softc *sc)
{
	void *kva;
	int error, nsegs;

	error = bus_dmamem_alloc(sc->sc_dmat, RTWCE_DMA_SIZE, PAGE_SIZE, 0,
	    &sc->sc_seg, 1, &nsegs, BUS_DMA_WAITOK);
	if (error)
		return error;
	error = bus_dmamem_map(sc->sc_dmat, &sc->sc_seg, nsegs,
	    RTWCE_DMA_SIZE, &kva, BUS_DMA_WAITOK | BUS_DMA_COHERENT);
	if (error)
		goto free;
	error = bus_dmamap_create(sc->sc_dmat, RTWCE_DMA_SIZE, 1,
	    RTWCE_DMA_SIZE, 0, BUS_DMA_WAITOK, &sc->sc_map);
	if (error)
		goto unmap;
	error = bus_dmamap_load(sc->sc_dmat, sc->sc_map, kva, RTWCE_DMA_SIZE,
	    NULL, BUS_DMA_WAITOK);
	if (error)
		goto destroy;

	sc->sc_dma = kva;
	memset(sc->sc_dma, 0, RTWCE_DMA_SIZE);
	return 0;

destroy:
	bus_dmamap_destroy(sc->sc_dmat, sc->sc_map);
unmap:
	bus_dmamem_unmap(sc->sc_dmat, kva, RTWCE_DMA_SIZE);
free:
	bus_dmamem_free(sc->sc_dmat, &sc->sc_seg, 1);
	return error;
}

static void
rtwce_dma_free(struct rtwce_softc *sc)
{
	bus_dmamap_unload(sc->sc_dmat, sc->sc_map);
	bus_dmamap_destroy(sc->sc_dmat, sc->sc_map);
	bus_dmamem_unmap(sc->sc_dmat, sc->sc_dma, RTWCE_DMA_SIZE);
	bus_dmamem_free(sc->sc_dmat, &sc->sc_seg, 1);
}

/*
 * Mask interrupts and point every queue at our own memory.  Addresses left
 * behind by another OS must not survive.
 */
static void
rtwce_ring_setup(struct rtwce_softc *sc)
{
	static const struct {
		uint16_t desa, num;
	} idle[] = {
		{ 0x1320, 0x1328 },	/* H2C */
		{ 0x310, 0x380 },	/* management */
		{ 0x330, 0x38a },	/* BK */
		{ 0x328, 0x388 },	/* BE */
		{ 0x320, 0x386 },	/* VI */
		{ 0x318, 0x384 },	/* VO */
		{ 0x340, 0x38c },	/* high */
		{ 0x338, 0x382 },	/* RX */
	};
	const uint32_t base = sc->sc_map->dm_segs[0].ds_addr;
	u_int i;

	WR4(sc, RTK_PCI_HIMR0, 0);
	WR4(sc, RTK_PCI_HIMR1, 0);
	WR4(sc, RTK_PCI_HIMR3, 0);

	WR1(sc, RTK_PCI_CTRL + 3, RD1(sc, RTK_PCI_CTRL + 3) | 0xf7);
	WR4(sc, RTK_PCI_TXBD_DESA_BCNQ, base + RTWCE_DMA_BCNQ);
	for (i = 0; i < __arraycount(idle); i++) {
		WR2(sc, idle[i].num, 1);
		WR4(sc, idle[i].desa, base + RTWCE_DMA_IDLE);
	}
	WR4(sc, RTK_PCI_TXBD_RWPTR_CLR, 0xffffffff);
	SET4(sc, RTK_PCI_TXBD_H2CQ_CSR,
	    BIT_CLR_H2CQ_HOST_IDX | BIT_CLR_H2CQ_HW_IDX);
	SET4(sc, RTK_PCI_CTRL, BIT_RST_TRXDMA_INTF | BIT_RX_TAG_EN);
}

/* Send one chunk to the chip's TX buffer through the beacon queue. */
static int
rtwce_write_rsvd_page(struct rtwce_softc *sc, const uint8_t *data, u_int len)
{
	uint8_t * const buf = sc->sc_dma + RTWCE_DMA_BUF;
	struct rtwce_txbd * const bd = (void *)(sc->sc_dma + RTWCE_DMA_BCNQ);
	uint32_t * const desc = (void *)buf;
	const uint32_t pa = sc->sc_map->dm_segs[0].ds_addr + RTWCE_DMA_BUF;
	uint8_t bcn, cr, txq;
	int error;

	/* TX descriptor, then the data. */
	memset(desc, 0, RTWCE_TXDESC_SIZE);
	desc[0] = htole32(len | (RTWCE_TXDESC_SIZE << 16) |
	    (len > 4 && (data[4] & 1) ? BIT(24) : 0) |		/* multicast */
	    BIT(26) |				/* last segment */
	    BIT(31));				/* no sequence by queue */
	desc[1] = htole32((RTWCE_QSEL_BEACON << 8) | (RTWCE_RATEID_G << 16));
	desc[3] = htole32(BIT(8) | BIT(10));	/* fixed rate, no fallback */
	desc[4] = htole32(RTWCE_RATE_6M);
	desc[8] = htole32(BIT(15));		/* hardware sequence number */
	memcpy(buf + RTWCE_TXDESC_SIZE, data, len);

	bd[0].buf_size = htole16(RTWCE_TXDESC_SIZE);
	bd[0].psb_len = htole16(((len + RTWCE_TXDESC_SIZE - 1) / 128 + 1) |
	    BIT(15));				/* owned by the chip */
	bd[0].dma = htole32(pa);
	bd[1].buf_size = htole16(len);
	bd[1].psb_len = 0;
	bd[1].dma = htole32(pa + RTWCE_TXDESC_SIZE);

	bus_dmamap_sync(sc->sc_dmat, sc->sc_map, 0, RTWCE_DMA_SIZE,
	    BUS_DMASYNC_PREWRITE);

	/* Page 0, and clear the "beacon valid" flag. */
	WR2(sc, REG_FIFOPAGE_CTRL_2, BIT_BCN_VALID_V1);
	cr = RD1(sc, REG_CR + 1);
	WR1(sc, REG_CR + 1, cr | (BIT_ENSWBCN >> 8));
	bcn = RD1(sc, REG_BCN_CTRL);
	WR1(sc, REG_BCN_CTRL,
	    (bcn & ~BIT_EN_BCN_FUNCTION) | BIT_DIS_TSF_UDT);
	txq = RD1(sc, REG_FWHW_TXQ_CTRL + 2);
	WR1(sc, REG_FWHW_TXQ_CTRL + 2, txq & ~(BIT_EN_BCNQ_DL >> 16));

	/* Start the transfer. */
	WR1(sc, RTK_PCI_TXBD_BCN_WORK,
	    RD1(sc, RTK_PCI_TXBD_BCN_WORK) | BIT_PCI_BCNQ_FLAG);
	error = rtwce_wait(sc, REG_FIFOPAGE_CTRL_2, BIT_BCN_VALID_V1,
	    BIT_BCN_VALID_V1, 100000);

	bus_dmamap_sync(sc->sc_dmat, sc->sc_map, 0, RTWCE_DMA_SIZE,
	    BUS_DMASYNC_POSTWRITE);

	WR2(sc, REG_FIFOPAGE_CTRL_2, BIT_BCN_VALID_V1);
	WR1(sc, REG_BCN_CTRL, bcn);
	WR1(sc, REG_FWHW_TXQ_CTRL + 2, txq);
	WR1(sc, REG_CR + 1, cr);

	if (error)
		aprint_error_dev(sc->sc_dev, "DMA to the chip timed out\n");
	return error;
}

/* Copy one firmware section to the chip's memory and verify it. */
static int
rtwce_load_section(struct rtwce_softc *sc, const uint8_t *data, uint32_t dst,
    uint32_t len)
{
	uint32_t off, n, ctrl;
	uint8_t v, ok;
	int error;

	SET4(sc, REG_DDMA_CH0CTRL, BIT_DDMACH0_RESET_CHKSUM_STS);

	for (off = 0; off < len; off += n) {
		n = uimin(len - off, RTWCE_FW_CHUNK);
		error = rtwce_write_rsvd_page(sc, data + off, n);
		if (error)
			return error;

		/* The chip's own DMA engine moves it to its final place. */
		error = rtwce_wait(sc, REG_DDMA_CH0CTRL, BIT_DDMACH0_OWN, 0,
		    10000);
		if (error)
			return error;
		ctrl = BIT_DDMACH0_CHKSUM_EN | BIT_DDMACH0_OWN |
		    (n & BIT_MASK_DDMACH0_DLEN);
		if (off != 0)
			ctrl |= BIT_DDMACH0_CHKSUM_CONT;
		WR4(sc, REG_DDMA_CH0SA, RTWCE_OCP_TXBUF + RTWCE_TXDESC_SIZE);
		WR4(sc, REG_DDMA_CH0DA, dst + off);
		WR4(sc, REG_DDMA_CH0CTRL, ctrl);
		error = rtwce_wait(sc, REG_DDMA_CH0CTRL, BIT_DDMACH0_OWN, 0,
		    10000);
		if (error) {
			aprint_error_dev(sc->sc_dev,
			    "chip memory copy timed out\n");
			return error;
		}
	}

	ok = dst < RTWCE_OCP_DMEM ?
	    BIT_IMEM_DW_OK | BIT_IMEM_CHKSUM_OK :
	    BIT_DMEM_DW_OK | BIT_DMEM_CHKSUM_OK;
	v = RD1(sc, REG_MCUFW_CTRL);
	if (RD4(sc, REG_DDMA_CH0CTRL) & BIT_DDMACH0_CHKSUM_STS) {
		aprint_error_dev(sc->sc_dev,
		    "bad firmware checksum at 0x%x\n", dst);
		return EIO;
	}
	WR1(sc, REG_MCUFW_CTRL, v | ok);
	return 0;
}

static int
rtwce_ltecoex_ready(struct rtwce_softc *sc)
{
	return rtwce_wait(sc, LTECOEX_ACCESS_CTRL, LTECOEX_READY,
	    LTECOEX_READY, 10000);
}

/* Download the image and start the chip's CPU.  Follows mac.c. */
static int
rtwce_load_firmware(struct rtwce_softc *sc, const uint8_t *fw, size_t size)
{
	uint32_t dmem, imem, emem, ltecoex, rqpn;
	uint16_t page1, v16;
	uint8_t pqmap, cr, bcn;
	int error;

	if (size < RTWCE_FW_HDR_SIZE)
		return EINVAL;
	dmem = le32dec(fw + 0x24);
	imem = le32dec(fw + 0x30);
	emem = (fw[0x18] & BIT(4)) ? le32dec(fw + 0x34) : 0;
	if (dmem > size || imem > size || emem > size)
		return EINVAL;
	dmem += RTWCE_FW_CHKSUM_SIZE;
	imem += RTWCE_FW_CHKSUM_SIZE;
	if (emem)
		emem += RTWCE_FW_CHKSUM_SIZE;
	if (size != RTWCE_FW_HDR_SIZE + (size_t)dmem + imem + emem)
		return EINVAL;

	/* Keep the Bluetooth coexistence setting across the CPU restart. */
	error = rtwce_ltecoex_ready(sc);
	if (error)
		return error;
	WR4(sc, LTECOEX_ACCESS_CTRL, 0x800f0038);
	ltecoex = RD4(sc, LTECOEX_READ_DATA);

	/* Stop the chip's CPU. */
	WR1(sc, REG_SYS_FUNC_EN + 1,
	    RD1(sc, REG_SYS_FUNC_EN + 1) & ~BIT_FEN_CPUEN);
	WR1(sc, REG_RSV_CTRL + 1,
	    RD1(sc, REG_RSV_CTRL + 1) & ~BIT_WLMCU_IOIF);

	/* Only the high priority queue is used; save what we change. */
	pqmap = RD1(sc, REG_TXDMA_PQ_MAP + 1);
	WR1(sc, REG_TXDMA_PQ_MAP + 1, 3 << 6);
	cr = RD1(sc, REG_CR);
	WR1(sc, REG_CR, BIT_HCI_TXDMA_EN | BIT_TXDMA_EN);
	WR4(sc, REG_H2CQ_CSR, BIT_H2CQ_FULL);
	page1 = RD2(sc, REG_FIFOPAGE_INFO_1);
	rqpn = RD4(sc, REG_RQPN_CTRL_2) | BIT_LD_RQPN;
	WR2(sc, REG_FIFOPAGE_INFO_1, 0x200);
	WR4(sc, REG_RQPN_CTRL_2, rqpn);
	bcn = RD1(sc, REG_BCN_CTRL);
	WR1(sc, REG_BCN_CTRL,
	    (bcn & ~BIT_EN_BCN_FUNCTION) | BIT_DIS_TSF_UDT);

	/* Reset the CPU's platform. */
	WR1(sc, REG_CPU_DMEM_CON + 2,
	    RD1(sc, REG_CPU_DMEM_CON + 2) & ~(BIT_WL_PLATFORM_RST >> 16));
	WR1(sc, REG_SYS_CLK_CTRL + 1,
	    RD1(sc, REG_SYS_CLK_CTRL + 1) & ~(BIT_CPU_CLK_EN >> 8));
	WR1(sc, REG_CPU_DMEM_CON + 2,
	    RD1(sc, REG_CPU_DMEM_CON + 2) | (BIT_WL_PLATFORM_RST >> 16));
	WR1(sc, REG_SYS_CLK_CTRL + 1,
	    RD1(sc, REG_SYS_CLK_CTRL + 1) | (BIT_CPU_CLK_EN >> 8));

	v16 = RD2(sc, REG_MCUFW_CTRL) & 0x3800;
	WR2(sc, REG_MCUFW_CTRL, v16 | BIT_MCUFWDL_EN);

	error = rtwce_load_section(sc, fw + RTWCE_FW_HDR_SIZE,
	    le32dec(fw + 0x20) & ~BIT(31), dmem);
	if (error == 0)
		error = rtwce_load_section(sc, fw + RTWCE_FW_HDR_SIZE + dmem,
		    le32dec(fw + 0x3c) & ~BIT(31), imem);
	if (error == 0 && emem != 0)
		error = rtwce_load_section(sc,
		    fw + RTWCE_FW_HDR_SIZE + dmem + imem,
		    le32dec(fw + 0x38) & ~BIT(31), emem);
	if (error)
		goto fail;

	WR1(sc, REG_TXDMA_PQ_MAP + 1, pqmap);
	WR1(sc, REG_CR, cr);
	WR4(sc, REG_H2CQ_CSR, BIT_H2CQ_FULL);
	WR2(sc, REG_FIFOPAGE_INFO_1, page1);
	WR4(sc, REG_RQPN_CTRL_2, rqpn);
	WR1(sc, REG_BCN_CTRL, bcn);

	WR4(sc, REG_TXDMA_STATUS, BTI_PAGE_OVF);
	v16 = RD2(sc, REG_MCUFW_CTRL);
	if ((v16 & BIT_CHECK_SUM_OK) != BIT_CHECK_SUM_OK) {
		error = EIO;
		goto fail;
	}
	WR2(sc, REG_MCUFW_CTRL, (v16 | BIT_FW_DW_RDY) & ~BIT_MCUFWDL_EN);

	/* Start the CPU. */
	WR1(sc, REG_RSV_CTRL + 1,
	    RD1(sc, REG_RSV_CTRL + 1) | BIT_WLMCU_IOIF);
	WR1(sc, REG_SYS_FUNC_EN + 1,
	    RD1(sc, REG_SYS_FUNC_EN + 1) | BIT_FEN_CPUEN);

	error = rtwce_ltecoex_ready(sc);
	if (error)
		goto fail;
	WR4(sc, LTECOEX_WRITE_DATA, ltecoex);
	WR4(sc, LTECOEX_ACCESS_CTRL, 0xc00f0038);

	error = rtwce_wait(sc, REG_MCUFW_CTRL, FW_READY_MASK, FW_READY,
	    500000);
	if (error) {
		aprint_error_dev(sc->sc_dev,
		    "firmware did not start: ctrl 0x%x debug 0x%x\n",
		    RD4(sc, REG_MCUFW_CTRL), RD4(sc, REG_FW_DBG7));
		goto fail;
	}
	return 0;

fail:
	WR1(sc, REG_MCUFW_CTRL, RD1(sc, REG_MCUFW_CTRL) & ~BIT_MCUFWDL_EN);
	WR1(sc, REG_SYS_FUNC_EN + 1,
	    RD1(sc, REG_SYS_FUNC_EN + 1) | BIT_FEN_CPUEN);
	return error;
}

static void
rtwce_firmware(struct rtwce_softc *sc)
{
	firmware_handle_t fh;
	uint8_t *fw;
	size_t size;
	int error;

	error = firmware_open("if_rtwce", RTWCE_FIRMWARE, &fh);
	if (error) {
		aprint_error_dev(sc->sc_dev,
		    "can't open firmware if_rtwce/%s: %d\n",
		    RTWCE_FIRMWARE, error);
		return;
	}
	size = firmware_get_size(fh);
	if (size < RTWCE_FW_HDR_SIZE || size > RTWCE_FW_MAXSIZE) {
		aprint_error_dev(sc->sc_dev, "bad firmware size %zu\n", size);
		(void)firmware_close(fh);
		return;
	}
	fw = firmware_malloc(size);
	error = firmware_read(fh, 0, fw, size);
	(void)firmware_close(fh);
	if (error == 0)
		error = rtwce_load_firmware(sc, fw, size);
	if (error)
		aprint_error_dev(sc->sc_dev, "firmware load failed: %d\n",
		    error);
	else
		aprint_normal_dev(sc->sc_dev,
		    "firmware %u.%u running\n", le16dec(fw + 4), fw[6]);
	firmware_free(fw, size);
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
	uint8_t mac[ETHER_ADDR_LEN];
	pcireg_t type, csr;
	uint32_t cfg;
	int error;

	sc->sc_dev = self;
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
	sc->sc_dmat = pa->pa_dmat;	/* 32-bit addresses */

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
	aprint_normal_dev(self, "RTL8821CE cut %c\n", 'A' + sc->sc_cut);

	error = rtwce_dma_alloc(sc);
	if (error) {
		aprint_error_dev(self, "can't allocate DMA memory: %d\n",
		    error);
		return;
	}
	rtwce_ring_setup(sc);

	error = rtwce_power_on(sc);
	if (error) {
		aprint_error_dev(self, "power on failed: %d\n", error);
		rtwce_dma_free(sc);
		return;
	}
	error = rtwce_read_mac(sc, mac);
	if (error)
		aprint_error_dev(self, "eFuse read failed: %d\n", error);
	else
		aprint_normal_dev(self, "address %s\n", ether_sprintf(mac));

	/* Bus mastering only while the firmware is being sent. */
	rtwce_ring_setup(sc);
	pci_conf_write(pa->pa_pc, pa->pa_tag, PCI_COMMAND_STATUS_REG,
	    csr | PCI_COMMAND_MASTER_ENABLE);
	rtwce_firmware(sc);
	pci_conf_write(pa->pa_pc, pa->pa_tag, PCI_COMMAND_STATUS_REG, csr);

	(void)rtwce_power_switch(sc, false);
	rtwce_dma_free(sc);
}

static int
rtwce_detach(device_t self, int flags)
{
	struct rtwce_softc *sc = device_private(self);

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

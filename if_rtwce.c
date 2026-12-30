/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * NetBSD driver for the Realtek RTL8821CE, ported from Linux rtw88.
 *
 * Copyright(c) 2018-2019  Realtek Corporation
 * NetBSD port, 2026.
 *
 * Stage 1: attach, power on, read the eFuse and MAC address, power off.
 * No 802.11 support yet.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/kmem.h>
#include <sys/module.h>
#include <sys/systm.h>

#include <net/if_ether.h>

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

struct rtwce_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_st;
	bus_space_handle_t	sc_sh;
	bus_size_t		sc_size;
	uint8_t			sc_cut;
};

#define RD1(sc, r)	bus_space_read_1((sc)->sc_st, (sc)->sc_sh, (r))
#define RD2(sc, r)	bus_space_read_2((sc)->sc_st, (sc)->sc_sh, (r))
#define RD4(sc, r)	bus_space_read_4((sc)->sc_st, (sc)->sc_sh, (r))
#define WR1(sc, r, v)	bus_space_write_1((sc)->sc_st, (sc)->sc_sh, (r), (v))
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
	pci_conf_write(pa->pa_pc, pa->pa_tag, PCI_COMMAND_STATUS_REG,
	    csr | PCI_COMMAND_MEM_ENABLE);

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

	error = rtwce_power_on(sc);
	if (error) {
		aprint_error_dev(self, "power on failed: %d\n", error);
		return;
	}
	error = rtwce_read_mac(sc, mac);
	if (error)
		aprint_error_dev(self, "eFuse read failed: %d\n", error);
	else
		aprint_normal_dev(self, "address %s\n", ether_sprintf(mac));

	(void)rtwce_power_switch(sc, false);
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

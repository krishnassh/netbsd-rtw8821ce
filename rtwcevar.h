/* SPDX-License-Identifier: BSD-3-Clause */
/* Shared definitions of the rtwce driver. */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/device.h>
#include <sys/socket.h>
#include <sys/workqueue.h>

#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>

#include <dev/pci/pcivar.h>

#define BIT(n)			(1U << (n))
#define GENMASK(h, l)		((uint32_t)__BITS(h, l))

#include "rtwce_reg.h"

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

struct rtwce_dma {
	bus_dmamap_t		map;
	bus_dma_segment_t	seg;
	uint8_t			*kva;
	size_t			size;
};

/* TX buffer descriptor, from pci.h. */
struct rtwce_txbd {
	uint16_t buf_size;
	uint16_t psb_len;
	uint32_t dma;
};

#define RTWCE_TXQ_MGMT		0
#define RTWCE_TXQ_DATA		1
#define RTWCE_NTXQ		2

struct rtwce_txq {
	struct rtwce_dma	dma;	/* ring, then packet buffers */
	u_int			cur;	/* next slot to fill */
	u_int			done;	/* oldest slot not yet sent */
};

struct rtwce_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_st;
	bus_space_handle_t	sc_sh;
	bus_size_t		sc_size;
	uint8_t			sc_cut;

	bus_dma_tag_t		sc_dmat;
	struct rtwce_dma	sc_fwdma;	/* firmware and idle rings */
	struct rtwce_dma	sc_rxdma;
	struct rtwce_txq	sc_txq[RTWCE_NTXQ];
	u_int			sc_rxnext;

	/* From the eFuse. */
	uint8_t			sc_mac[6];
	uint8_t			sc_rfe;		/* RF front end type */
	uint8_t			sc_pkg;
	uint8_t			sc_xtal;	/* crystal calibration */
	uint8_t			sc_swing;
	uint8_t			sc_swing5;
	uint8_t			sc_pwr_cck[6];
	uint8_t			sc_pwr5[14];
	int8_t			sc_pwr5_ofdm_diff;
	u_int			sc_chan;	/* tuned to */
	uint8_t			sc_pwr_ht40[5];
	int8_t			sc_pwr_ofdm_diff;
	uint32_t		sc_cck[3];

	/* PCI and interrupt. */
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	pcireg_t		sc_csr;
	pci_intr_handle_t	*sc_pihp;
	void			*sc_ih;
	void			*sc_sih;

	/* 802.11 */
	struct ethercom		sc_ec;
	struct ieee80211com	sc_ic;
	int			(*sc_newstate)(struct ieee80211com *,
				    enum ieee80211_state, int);
	callout_t		sc_scan_to;
	callout_t		sc_link_to;	/* runs while associated */
	u_int			sc_h2cbox;	/* next firmware mailbox */
	u_int			sc_beacon_age;	/* seconds since one was heard */
	u_int			sc_rssi;	/* of our AP, 0-100 */
	u_int			sc_ticks;	/* while associated */
	u_int			sc_igi;		/* receiver initial gain */
	u_int			sc_igi_def;	/* and its value from the table */
	struct workqueue	*sc_wq;		/* restarts a hung chip */
	struct work		sc_reset_work;
	bool			sc_reset_pending;
	int			sc_tx_timer;
	bool			sc_attached;
	bool			sc_running;
};

#define RD1(sc, r)	bus_space_read_1((sc)->sc_st, (sc)->sc_sh, (r))
#define RD2(sc, r)	bus_space_read_2((sc)->sc_st, (sc)->sc_sh, (r))
#define RD4(sc, r)	bus_space_read_4((sc)->sc_st, (sc)->sc_sh, (r))
#define WR1(sc, r, v)	bus_space_write_1((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define WR2(sc, r, v)	bus_space_write_2((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define WR4(sc, r, v)	bus_space_write_4((sc)->sc_st, (sc)->sc_sh, (r), (v))
#define SET4(sc, r, b)	WR4((sc), (r), RD4((sc), (r)) | (b))
#define CLR4(sc, r, b)	WR4((sc), (r), RD4((sc), (r)) & ~(b))

/* rtwce_hw.c */
void	rtwce_ring_setup(struct rtwce_softc *);
int	rtwce_wait(struct rtwce_softc *, uint32_t, uint32_t, uint32_t, int);
int	rtwce_dma_alloc(struct rtwce_softc *, struct rtwce_dma *, size_t);
void	rtwce_dma_free(struct rtwce_softc *, struct rtwce_dma *);
int	rtwce_power_on(struct rtwce_softc *);
int	rtwce_power_switch(struct rtwce_softc *, bool);
int	rtwce_read_mac(struct rtwce_softc *, uint8_t *);
int	rtwce_firmware(struct rtwce_softc *);
void	rtwce_h2c(struct rtwce_softc *, uint32_t, uint32_t);

/* rtwce_phy.c */
int	rtwce_mac_init(struct rtwce_softc *);
void	rtwce_phy_init(struct rtwce_softc *);
void	rtwce_set_channel(struct rtwce_softc *, u_int);
bool	rtwce_channel_ok(u_int);
void	rtwce_dig(struct rtwce_softc *);
void	rtwce_dig_reset(struct rtwce_softc *);

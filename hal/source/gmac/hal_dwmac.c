/*
* Allwinner DWMAC driver.
*
* Copyright(c) 2024 Allwinnertech Co., Ltd.
*
* This file is licensed under the terms of the GNU General Public
* License version 2.  This program is licensed "as is" without any
* warranty of any kind, whether express or implied.
*/

#include <hal_log.h>
#include <hal_mem.h>
#include <hal_cache.h>
#include <hal_phy.h>
#include <sunxi_hal_common.h>

#include "lwip/opt.h"
#include "lwip/def.h"
#include "lwip/mem.h"
#include "lwip/pbuf.h"
#include "lwip/stats.h"

#include "ethernetif.h"
#include "hal_dwmac.h"

#define DWMAC_INFO(chip, fmt, arg...)     hal_log_info("hal-dwmac %08lx.dwmac: %s: " fmt, chip->io_base, __func__, ##arg)
#define DWMAC_WARN(chip, fmt, arg...)     hal_log_warn("hal-dwmac %08lx.dwmac: %s: " fmt, chip->io_base, __func__, ##arg)
#define DWMAC_ERR(chip, fmt, arg...)      hal_log_err("hal-dwmac %08lx.dwmac: %s: " fmt, chip->io_base, __func__, ##arg)
#define DWMAC_DBG(chip, fmt, arg...)      hal_log_debug("hal-dwmac %08lx.dwmac: %s: " fmt, chip->io_base, __func__, ##arg)

#define SUNXI_DWMAC_MDIO_WAIT 	100000
#define SUNXI_DWMAC_SWR_WAIT	500000

static void *sunxi_dwmac_alloc_descs(struct sunxi_dwmac *chip, unsigned int num)
{
	return hal_malloc_align(num * chip->desc_size, SUNXI_DWC_BUFFER_ALIGN);
}

static void sunxi_dwmac_free_descs(void *descs)
{
	hal_free_align(descs);
}

static inline struct sunxi_dwc_desc *sunxi_dwmac_get_desc(struct sunxi_dwmac *chip, unsigned int num, bool rx)
{
	return (rx ? chip->rx_descs : chip->tx_descs) + (num * chip->desc_size);
}

static inline void sunxi_dwmac_inval_desc(void *desc)
{
	unsigned long start = (unsigned long)desc & ~(SUNXI_DWC_BUFFER_ALIGN - 1);
	unsigned long end = ALIGN_UP(start + sizeof(struct sunxi_dwc_desc), SUNXI_DWC_BUFFER_ALIGN);

	hal_dcache_invalidate(start, end - start);
}

static inline void sunxi_dwmac_flush_desc(void *desc)
{
	unsigned long start = (unsigned long)desc & ~(SUNXI_DWC_BUFFER_ALIGN - 1);
	unsigned long end = ALIGN_UP(start + sizeof(struct sunxi_dwc_desc), SUNXI_DWC_BUFFER_ALIGN);

	hal_dcache_clean(start, end - start);
}

static inline void sunxi_dwmac_inval_buffer(void *buf, size_t size)
{
	unsigned long start = round_down((unsigned long)buf, SUNXI_DWC_BUFFER_ALIGN);
	unsigned long end = round_up((unsigned long)buf + size, SUNXI_DWC_BUFFER_ALIGN);

	hal_dcache_invalidate(start, end - start);
}

static inline void sunxi_dwmac_flush_buffer(void *buf, size_t size)
{
	unsigned long start = round_down((unsigned long)buf, SUNXI_DWC_BUFFER_ALIGN);
	unsigned long end = round_up((unsigned long)buf + size, SUNXI_DWC_BUFFER_ALIGN);

	hal_dcache_clean(start, end - start);
}

static int sunxi_dwmac_mdio_wait_idle(struct sunxi_dwmac *chip)
{
	int i;

	for (i = 0; i < SUNXI_DWMAC_MDIO_WAIT; i++) {
		if (!(readl(&chip->mac_regs->mdio_address) & SUNXI_DWC_MAC_MDIO_ADDRESS_GB))
			return 0;
		hal_udelay(1);
	}

	DWMAC_ERR(chip, "timeout %x\n", readl(&chip->mac_regs->mdio_address));
	return -ETIMEDOUT;
}

static int sunxi_dwmac_swr_wait_idle(struct sunxi_dwmac *chip)
{
	int i;

	for (i = 0; i < SUNXI_DWMAC_SWR_WAIT; i++) {
		if (!(readl(&chip->dma_regs->mode) & SUNXI_DWC_DMA_MODE_SWR))
			return 0;
		hal_udelay(1);
	}

	DWMAC_ERR(chip, "timeout %x\n", readl(&chip->dma_regs->mode));
	return -ETIMEDOUT;
}

static int sunxi_dwmac_mdio_read(struct sunxi_dwmac *chip, int addr, int reg)
{
	u32 val = 0;
	int ret;

	DWMAC_DBG(chip, "addr=0x%x, reg=0x%d\n", addr, reg);

	ret = sunxi_dwmac_mdio_wait_idle(chip);
	if (ret) {
		DWMAC_ERR(chip, "mdio bus not idle\n");
		return ret;
	}

	val |= (addr << SUNXI_DWC_MAC_MDIO_ADDRESS_PA_SHIFT) |
			(reg << SUNXI_DWC_MAC_MDIO_ADDRESS_RDA_SHIFT) |
			(SUNXI_DWC_MAC_MDIO_ADDRESS_CR_150_250 << SUNXI_DWC_MAC_MDIO_ADDRESS_CR_SHIFT) |
			(SUNXI_DWC_MAC_MDIO_ADDRESS_GOC_READ << SUNXI_DWC_MAC_MDIO_ADDRESS_GOC_SHIFT) |
			SUNXI_DWC_MAC_MDIO_ADDRESS_GB;
	writel(val, &chip->mac_regs->mdio_address);

	hal_udelay(SUNXI_DWMAC_MDIO_WAIT);

	ret = sunxi_dwmac_mdio_wait_idle(chip);
	if (ret) {
		DWMAC_ERR(chip, "mdio read didn't complete\n");
		return ret;
	}

	val = readl(&chip->mac_regs->mdio_data);
	val &= SUNXI_DWC_MAC_MDIO_DATA_GD_MASK;

	DWMAC_DBG(chip, "val=%x\n", val);

	return val;
}

static int sunxi_dwmac_mdio_write(struct sunxi_dwmac *chip, int addr, int reg, u16 data)
{
	u32 val = 0;
	int ret;

	DWMAC_DBG(chip, "addr=0x%x, reg=%d, data=0x%x\n", addr, reg, data);

	ret = sunxi_dwmac_mdio_wait_idle(chip);
	if (ret) {
		DWMAC_ERR(chip, "mdio bus not idle\n");
		return ret;
	}

	writel(data, &chip->mac_regs->mdio_data);

	val |= (addr << SUNXI_DWC_MAC_MDIO_ADDRESS_PA_SHIFT) |
			(reg << SUNXI_DWC_MAC_MDIO_ADDRESS_RDA_SHIFT) |
			(SUNXI_DWC_MAC_MDIO_ADDRESS_CR_150_250 << SUNXI_DWC_MAC_MDIO_ADDRESS_CR_SHIFT) |
			(SUNXI_DWC_MAC_MDIO_ADDRESS_GOC_WRITE << SUNXI_DWC_MAC_MDIO_ADDRESS_GOC_SHIFT) |
			SUNXI_DWC_MAC_MDIO_ADDRESS_GB;
	writel(val, &chip->mac_regs->mdio_address);

	hal_udelay(SUNXI_DWMAC_MDIO_WAIT);

	ret = sunxi_dwmac_mdio_wait_idle(chip);
	if (ret) {
		DWMAC_ERR(chip, "mdio write didn't complete\n");
		return ret;
	}

	return 0;
}

static void sunxi_dwmac_set_full_duplex(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	setbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_DM);
}

static void sunxi_dwmac_set_half_duplex(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	clrbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_DM);
	/* WAR: Flush TX queue when switching to half-duplex */
	setbits(&chip->mtl_regs->txq0_operation_mode, SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_FTQ);
}

static void sunxi_dwmac_set_gmii_speed(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	clrbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_PS | SUNXI_DWC_MAC_CONFIGURATION_FES);
}

static void sunxi_dwmac_set_mii_speed_100(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	setbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_PS | SUNXI_DWC_MAC_CONFIGURATION_FES);
}

static void sunxi_dwmac_set_mii_speed_10(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	clrsetbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_FES, SUNXI_DWC_MAC_CONFIGURATION_PS);
}

static int sunxi_dwmac_adjust_link(struct sunxi_dwmac *chip, int speed, int duplex)
{
	DWMAC_DBG(chip, "speed=%d, duplex=%d\n", speed, duplex);

	switch (duplex) {
	case DUPLEX_FULL:
		sunxi_dwmac_set_full_duplex(chip);
		break;
	case DUPLEX_HALF:
		sunxi_dwmac_set_half_duplex(chip);
		break;
	default:
		DWMAC_ERR(chip, "invalid duplex %d\n", duplex);
		return -EINVAL;
	}

	switch (speed) {
	case SPEED_1000:
		sunxi_dwmac_set_gmii_speed(chip);
		break;
	case SPEED_100:
		sunxi_dwmac_set_mii_speed_100(chip);
		break;
	case SPEED_10:
		sunxi_dwmac_set_mii_speed_10(chip);
		break;
	default:
		DWMAC_ERR(chip, "invalid speed %d\n", speed);
		return -EINVAL;
	}

	return 0;
}

static void sunxi_dwmac_write_hwaddr(struct sunxi_dwmac *chip, u8 *hwaddr)
{
	u32 val;

	val = (hwaddr[5] << 8) | (hwaddr[4]);
	writel(val, &chip->mac_regs->address0_high);
	val = (hwaddr[3] << 24) | (hwaddr[2] << 16) | (hwaddr[1] << 8) | (hwaddr[0]);
	writel(val, &chip->mac_regs->address0_low);
}

static int sunxi_dwmac_phy_init(struct sunxi_dwmac *chip)
{
	u32 phy_addr = 0, phy_id;
	u16 phy_val, phy_id_high, phy_id_low;
	int i;

	/* scan mdio bus, find phy addr */
	for (i = 1; i < 32; i++) {
		phy_id_high = (u16)sunxi_dwmac_mdio_read(chip, i, MII_PHYSID1);
		phy_id_low = (u16)sunxi_dwmac_mdio_read(chip, i, MII_PHYSID2);
		phy_id = (phy_id_high << 16) | phy_id_low;

		if ((phy_id & 0x1fffffff) == 0x1fffffff)
			continue;

		phy_addr = i;
		DWMAC_INFO(chip, "detect phy addr=0x%x id=0x%x\n", phy_id, phy_addr);
		break;
	}

	if (!phy_addr) {
		DWMAC_ERR(chip, "no phy scan on mdio bus\n");
		return -EINVAL;
	}

	/* close autoneg and set speed/duplex */
	phy_val = sunxi_dwmac_mdio_read(chip, phy_addr, MII_BMCR);
	phy_val &= ~(BMCR_ANENABLE | BMCR_SPEED1000 | BMCR_SPEED100 | BMCR_FULLDPLX);
	switch (chip->plat->speed) {
	case SPEED_1000:
		phy_val |= BMCR_SPEED1000;
		break;
	case SPEED_100:
		phy_val |= BMCR_SPEED100;
		break;
	}
	switch (chip->plat->duplex) {
	case DUPLEX_FULL:
		phy_val |= BMCR_FULLDPLX;
		break;
	case DUPLEX_HALF:
		break;
	}
	sunxi_dwmac_mdio_write(chip, phy_addr, MII_BMCR, phy_val);

	/* type out phy ability */
	phy_val = sunxi_dwmac_mdio_read(chip, phy_addr, MII_BMCR);
	chip->speed = (phy_val & BMCR_SPEED1000) ? SPEED_1000 : ((phy_val & BMCR_SPEED100) ? SPEED_100 : SPEED_10);
	chip->duplex = (phy_val & BMCR_FULLDPLX) ? DUPLEX_FULL : DUPLEX_HALF;
	DWMAC_INFO(chip, "Speed: %dMbps, Mode: %s, Loopback: %s\n",
				chip->speed, (chip->duplex) ? "Full duplex" : "Half duplex",
				(phy_val & BMCR_LOOPBACK) ? "YES" : "NO");

	return 0;
}

static int sunxi_dwmac_start(struct sunxi_dwmac *chip)
{
	int ret, i;
	u32 val, tx_fifo_sz, rx_fifo_sz, tqs, rqs, pbl;
	ulong last_rx_desc;
	ulong desc_pad;

	DWMAC_DBG(chip, "\n");

	chip->tx_desc_idx = chip->rx_desc_idx = 0;

	/*
	* Assert the SWR first, the actually reset the MAC and to latch in
	* e.g. i.MX8M Plus GPR[1] content, which selects interface mode.
	*/
	setbits(&chip->dma_regs->mode, SUNXI_DWC_DMA_MODE_SWR);
	ret = sunxi_dwmac_swr_wait_idle(chip);
	if (ret) {
		DWMAC_ERR(chip, "swr wait is not idle\n");
		goto err;
	}

	ret = sunxi_dwmac_phy_init(chip);
	if (ret) {
		DWMAC_ERR(chip, "phy init failed\n");
		goto err;
	}

	ret = sunxi_dwmac_adjust_link(chip, chip->speed, chip->duplex);
	if (ret) {
		DWMAC_ERR(chip, "adjust link failed\n");
		goto err;
	}

	/* Configure MTL */

	/* Enable Store and Forward mode for TX */
	/* Program Tx operating mode */
	setbits(&chip->mtl_regs->txq0_operation_mode, SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TSF |
			(SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TXQEN_ENABLED << SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TXQEN_SHIFT));

	/* Transmit Queue weight */
	writel(0x10, &chip->mtl_regs->txq0_quantum_weight);

	/* Enable Store and Forward mode for RX, since no jumbo frame */
	setbits(&chip->mtl_regs->rxq0_operation_mode, SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RSF);

	/* Transmit/Receive queue fifo size; use all RAM for 1 queue */
	val = readl(&chip->mac_regs->hw_feature1);
	tx_fifo_sz = (val >> SUNXI_DWC_MAC_HW_FEATURE1_TXFIFOSIZE_SHIFT) &
		SUNXI_DWC_MAC_HW_FEATURE1_TXFIFOSIZE_MASK;
	rx_fifo_sz = (val >> SUNXI_DWC_MAC_HW_FEATURE1_RXFIFOSIZE_SHIFT) &
		SUNXI_DWC_MAC_HW_FEATURE1_RXFIFOSIZE_MASK;

	/* r/tx_fifo_sz is encoded as log2(n / 128). Undo that by shifting */
	tx_fifo_sz = 128 << tx_fifo_sz;
	rx_fifo_sz = 128 << rx_fifo_sz;

	/* r/tqs is encoded as (n / 256) - 1 */
	tqs = tx_fifo_sz / 256 - 1;
	rqs = rx_fifo_sz / 256 - 1;

	clrsetbits(&chip->mtl_regs->txq0_operation_mode,
			SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TQS_MASK <<
			SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT,
			tqs << SUNXI_DWC_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT);
	clrsetbits(&chip->mtl_regs->rxq0_operation_mode,
			SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RQS_MASK <<
			SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT,
			rqs << SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT);

	/* Flow control used only if each channel gets 4KB or more FIFO */
	if (rqs >= ((4096 / 256) - 1)) {
		u32 rfd, rfa;

		setbits(&chip->mtl_regs->rxq0_operation_mode, SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_EHFC);

		/*
		 * Set Threshold for Activating Flow Contol space for min 2
		 * frames ie, (1500 * 1) = 1500 bytes.
		 *
		 * Set Threshold for Deactivating Flow Contol for space of
		 * min 1 frame (frame size 1500bytes) in receive fifo
		 */
		if (rqs == ((4096 / 256) - 1)) {
			/*
			 * This violates the above formula because of FIFO size
			 * limit therefore overflow may occur inspite of this.
			 */
			rfd = 0x3;	/* Full-3K */
			rfa = 0x1;	/* Full-1.5K */
		} else if (rqs == ((8192 / 256) - 1)) {
			rfd = 0x6;	/* Full-4K */
			rfa = 0xa;	/* Full-6K */
		} else if (rqs == ((16384 / 256) - 1)) {
			rfd = 0x6;	/* Full-4K */
			rfa = 0x12;	/* Full-10K */
		} else {
			rfd = 0x6;	/* Full-4K */
			rfa = 0x1E;	/* Full-16K */
		}

		clrsetbits(&chip->mtl_regs->rxq0_operation_mode,
				(SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFD_MASK << SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
				(SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFA_MASK << SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT),
				(rfd << SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
				(rfa << SUNXI_DWC_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT));
	}

	/* Configure MAC */
	clrsetbits(&chip->mac_regs->rxq_ctrl0,
			SUNXI_DWC_MAC_RXQ_CTRL0_RXQ0EN_MASK << SUNXI_DWC_MAC_RXQ_CTRL0_RXQ0EN_SHIFT,
			SUNXI_DWC_MAC_RXQ_CTRL0_RXQ0EN_ENABLED_DCB << SUNXI_DWC_MAC_RXQ_CTRL0_RXQ0EN_SHIFT);

	/* Multicast and Broadcast Queue Enable */
	setbits(&chip->mac_regs->unused_0a4, 0x00100000);
	/* enable promise mode */
	setbits(&chip->mac_regs->unused_004[1], 0x1);

	/* Set TX flow control parameters */
	/* Set Pause Time */
	setbits(&chip->mac_regs->q0_tx_flow_ctrl, 0xffff << SUNXI_DWC_MAC_Q0_TX_FLOW_CTRL_PT_SHIFT);
	/* Assign priority for TX flow control */
	clrbits(&chip->mac_regs->txq_prty_map0,
		     SUNXI_DWC_MAC_TXQ_PRTY_MAP0_PSTQ0_MASK << SUNXI_DWC_MAC_TXQ_PRTY_MAP0_PSTQ0_SHIFT);
	/* Assign priority for RX flow control */
	clrbits(&chip->mac_regs->rxq_ctrl2,
		     SUNXI_DWC_MAC_RXQ_CTRL2_PSRQ0_MASK << SUNXI_DWC_MAC_RXQ_CTRL2_PSRQ0_SHIFT);
	/* Enable flow control */
	setbits(&chip->mac_regs->q0_tx_flow_ctrl, SUNXI_DWC_MAC_Q0_TX_FLOW_CTRL_TFE);
	setbits(&chip->mac_regs->rx_flow_ctrl, SUNXI_DWC_MAC_RX_FLOW_CTRL_RFE);

	clrsetbits(&chip->mac_regs->configuration,
			SUNXI_DWC_MAC_CONFIGURATION_GPSLCE |
			SUNXI_DWC_MAC_CONFIGURATION_WD |
			SUNXI_DWC_MAC_CONFIGURATION_JD |
			SUNXI_DWC_MAC_CONFIGURATION_JE,
			SUNXI_DWC_MAC_CONFIGURATION_CST |
			SUNXI_DWC_MAC_CONFIGURATION_ACS);

	sunxi_dwmac_write_hwaddr(chip, chip->ethernetif->netif->hwaddr);

	/* Configure DMA */

	/* Enable OSP mode */
	setbits(&chip->dma_regs->ch0_tx_control, SUNXI_DWC_DMA_CH0_TX_CONTROL_OSP);

	/* RX buffer size. Must be a multiple of bus width */
	clrsetbits(&chip->dma_regs->ch0_rx_control,
			SUNXI_DWC_DMA_CH0_RX_CONTROL_RBSZ_MASK << SUNXI_DWC_DMA_CH0_RX_CONTROL_RBSZ_SHIFT,
			SUNXI_DWC_MAX_PACKET_SIZE << SUNXI_DWC_DMA_CH0_RX_CONTROL_RBSZ_SHIFT);

	desc_pad = (chip->desc_size - sizeof(struct sunxi_dwc_desc)) / SUNXI_DWC_AXI_WIDTH_64;

	setbits(&chip->dma_regs->ch0_control,
		     SUNXI_DWC_DMA_CH0_CONTROL_PBLX8 |
		     (desc_pad << SUNXI_DWC_DMA_CH0_CONTROL_DSL_SHIFT));

	/*
	 * Burst length must be < 1/2 FIFO size.
	 * FIFO size in tqs is encoded as (n / 256) - 1.
	 * Each burst is n * 8 (PBLX8) * 16 (AXI width) == 128 bytes.
	 * Half of n * 256 is n * 128, so pbl == tqs, modulo the -1.
	 */
	pbl = tqs + 1;
	if (pbl > 32)
		pbl = 32;
	clrsetbits(&chip->dma_regs->ch0_tx_control,
			SUNXI_DWC_DMA_CH0_TX_CONTROL_TXPBL_MASK << SUNXI_DWC_DMA_CH0_TX_CONTROL_TXPBL_SHIFT,
			pbl << SUNXI_DWC_DMA_CH0_TX_CONTROL_TXPBL_SHIFT);

	clrsetbits(&chip->dma_regs->ch0_rx_control,
			SUNXI_DWC_DMA_CH0_RX_CONTROL_RXPBL_MASK << SUNXI_DWC_DMA_CH0_RX_CONTROL_RXPBL_SHIFT,
			8 << SUNXI_DWC_DMA_CH0_RX_CONTROL_RXPBL_SHIFT);

	/* DMA performance configuration */
	val = (2 << SUNXI_DWC_DMA_SYSBUS_MODE_RD_OSR_LMT_SHIFT) |
		SUNXI_DWC_DMA_SYSBUS_MODE_EAME | SUNXI_DWC_DMA_SYSBUS_MODE_BLEN16 |
		SUNXI_DWC_DMA_SYSBUS_MODE_BLEN8 | SUNXI_DWC_DMA_SYSBUS_MODE_BLEN4;
	writel(val, &chip->dma_regs->sysbus_mode);

	/* Set up descriptors */

	memset(chip->tx_descs, 0, chip->desc_size * SUNXI_DWC_DESCRIPTORS_TX);
	memset(chip->rx_descs, 0, chip->desc_size * SUNXI_DWC_DESCRIPTORS_RX);

	for (i = 0; i < SUNXI_DWC_DESCRIPTORS_TX; i++) {
		struct sunxi_dwc_desc *tx_desc = sunxi_dwmac_get_desc(chip, i, false);
		sunxi_dwmac_flush_desc(tx_desc);
	}

	for (i = 0; i < SUNXI_DWC_DESCRIPTORS_RX; i++) {
		struct sunxi_dwc_desc *rx_desc = sunxi_dwmac_get_desc(chip, i, true);
		rx_desc->des0 = (u32)(ulong)(chip->rx_dma_buf + (i * SUNXI_DWC_MAX_PACKET_SIZE));
		rx_desc->des3 = SUNXI_DWC_DESC3_OWN | SUNXI_DWC_DESC3_BUF1V;
		mb();
		sunxi_dwmac_flush_desc(rx_desc);
		sunxi_dwmac_inval_buffer(chip->rx_dma_buf + (i * SUNXI_DWC_MAX_PACKET_SIZE), SUNXI_DWC_MAX_PACKET_SIZE);
	}

	writel(0, &chip->dma_regs->ch0_txdesc_list_haddress);
	writel((ulong)sunxi_dwmac_get_desc(chip, 0, false), &chip->dma_regs->ch0_txdesc_list_address);
	writel(SUNXI_DWC_DESCRIPTORS_TX - 1, &chip->dma_regs->ch0_txdesc_ring_length);

	writel(0, &chip->dma_regs->ch0_rxdesc_list_haddress);
	writel((ulong)sunxi_dwmac_get_desc(chip, 0, true), &chip->dma_regs->ch0_rxdesc_list_address);
	writel(SUNXI_DWC_DESCRIPTORS_RX - 1, &chip->dma_regs->ch0_rxdesc_ring_length);

	/* Enable everything */
	setbits(&chip->dma_regs->ch0_tx_control, SUNXI_DWC_DMA_CH0_TX_CONTROL_ST);
	setbits(&chip->dma_regs->ch0_rx_control, SUNXI_DWC_DMA_CH0_RX_CONTROL_SR);
	setbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_TE | SUNXI_DWC_MAC_CONFIGURATION_RE);

	/* TX tail pointer not written until we need to TX a packet */
	/*
	 * Point RX tail pointer at last descriptor. Ideally, we'd point at the
	 * first descriptor, implying all descriptors were available. However,
	 * that's not distinguishable from none of the descriptors being
	 * available.
	 */
	last_rx_desc = (ulong)sunxi_dwmac_get_desc(chip, SUNXI_DWC_DESCRIPTORS_RX - 1, true);
	writel(last_rx_desc, &chip->dma_regs->ch0_rxdesc_tail_pointer);

	chip->started = true;

	DWMAC_DBG(chip, "OK\n");
	return 0;

err:
	DWMAC_ERR(chip, "FAILED %d\n", ret);
	return ret;
}

static void sunxi_dwmac_stop(struct sunxi_dwmac *chip)
{
	int i;

	DWMAC_DBG(chip, "\n");

	if (!chip->started)
		return;
	chip->started = false;

	/* Disable TX DMA */
	clrbits(&chip->dma_regs->ch0_tx_control, SUNXI_DWC_DMA_CH0_TX_CONTROL_ST);

	/* Wait for TX all packets to drain out of MTL */
	for (i = 0; i < 1000000; i++) {
		u32 val = readl(&chip->mtl_regs->txq0_debug);
		u32 trcsts = (val >> SUNXI_DWC_MTL_TXQ0_DEBUG_TRCSTS_SHIFT) & SUNXI_DWC_MTL_TXQ0_DEBUG_TRCSTS_MASK;
		u32 txqsts = val & SUNXI_DWC_MTL_TXQ0_DEBUG_TXQSTS;
		if ((trcsts != 1) && (!txqsts))
			break;
	}

	/* Turn off MAC TX and RX */
	clrbits(&chip->mac_regs->configuration, SUNXI_DWC_MAC_CONFIGURATION_TE | SUNXI_DWC_MAC_CONFIGURATION_RE);

	/* Wait for all RX packets to drain out of MTL */
	for (i = 0; i < 1000000; i++) {
		u32 val = readl(&chip->mtl_regs->rxq0_debug);
		u32 prxq = (val >> SUNXI_DWC_MTL_RXQ0_DEBUG_PRXQ_SHIFT) & SUNXI_DWC_MTL_RXQ0_DEBUG_PRXQ_MASK;
		u32 rxqsts = (val >> SUNXI_DWC_MTL_RXQ0_DEBUG_RXQSTS_SHIFT) & SUNXI_DWC_MTL_RXQ0_DEBUG_RXQSTS_MASK;
		if ((!prxq) && (!rxqsts))
			break;
	}

	/* Turn off RX DMA */
	clrbits(&chip->dma_regs->ch0_rx_control, SUNXI_DWC_DMA_CH0_RX_CONTROL_SR);

	DWMAC_DBG(chip, "OK\n");
}

static int sunxi_dwmac_send(struct sunxi_dwmac *chip, struct pbuf *p)
{
	struct sunxi_dwc_desc *first, *last;
	struct pbuf *q;
	int i, total = 0;

	first = last = sunxi_dwmac_get_desc(chip, chip->tx_desc_idx, false);
	for (q = p; q != NULL; q = q->next) {
		void *packet = q->payload;
		int length = q->len;
		struct sunxi_dwc_desc *tx_desc = sunxi_dwmac_get_desc(chip, chip->tx_desc_idx, false);
		void *tx_dma_buf = chip->tx_dma_buf + (chip->tx_desc_idx * SUNXI_DWC_MAX_PACKET_SIZE);

		// pkt_hex_dump("TX", (void *)packet, length);
		memcpy(tx_dma_buf, packet, length);
		sunxi_dwmac_flush_buffer(tx_dma_buf, length);

		tx_desc->des0 = (ulong)tx_dma_buf;
		tx_desc->des1 = 0;
		tx_desc->des2 = length;

		/*
		* Make sure that if HW sees the _OWN write below, it will see all the
		* writes to the rest of the descriptor too.
		*/
		mb();
		if (tx_desc == first)
			tx_desc->des3 = SUNXI_DWC_DESC3_FD | length;
		else
			tx_desc->des3 = SUNXI_DWC_DESC3_OWN | length;
		sunxi_dwmac_flush_desc(tx_desc);

		total += length;
		last = tx_desc;
		chip->tx_desc_idx++;
		chip->tx_desc_idx %= SUNXI_DWC_DESCRIPTORS_TX;
	}

	mb();
	last->des3 |= SUNXI_DWC_DESC3_LD;
	first->des3 |= SUNXI_DWC_DESC3_OWN;
	sunxi_dwmac_flush_desc(last);
	sunxi_dwmac_flush_desc(first);

	writel((ulong)sunxi_dwmac_get_desc(chip, chip->tx_desc_idx, false), &chip->dma_regs->ch0_txdesc_tail_pointer);

	DWMAC_DBG(chip, "total=%d\n", total);

	for (i = 0; i < 1000000; i++) {
		sunxi_dwmac_inval_desc(last);
		if (!(readl(&last->des3) & SUNXI_DWC_DESC3_OWN))
			return 0;
		hal_udelay(1);
	}

	DWMAC_DBG(chip, "TX timeout\n");

	return -ETIMEDOUT;
}

static int sunxi_dwmac_recv(struct sunxi_dwmac *chip, u8 **packetp)
{
	struct sunxi_dwc_desc *rx_desc;
	int length;

	DWMAC_DBG(chip, "\n");

	rx_desc = sunxi_dwmac_get_desc(chip, chip->rx_desc_idx, true);
	sunxi_dwmac_inval_desc(rx_desc);
	if (rx_desc->des3 & SUNXI_DWC_DESC3_OWN) {
		DWMAC_DBG(chip, "RX packet not available\n");
		return -EAGAIN;
	}

	*packetp = chip->rx_dma_buf + (chip->rx_desc_idx * SUNXI_DWC_MAX_PACKET_SIZE);
	length = rx_desc->des3 & 0x7fff;
	// pkt_hex_dump("RX", (void *)*packetp, length);
	DWMAC_DBG(chip, "length=%d\n", length);

	sunxi_dwmac_inval_buffer(*packetp, length);

	return length;
}

static int sunxi_dwmac_free_pkt(struct sunxi_dwmac *chip, u8 *packet, int length)
{
	u32 idx, idx_mask = chip->desc_per_cacheline - 1;
	u8 *packet_expected;
	struct sunxi_dwc_desc *rx_desc = NULL;

	DWMAC_DBG(chip, "packet=%p, length=%d\n", packet, length);

	packet_expected = chip->rx_dma_buf + (chip->rx_desc_idx * SUNXI_DWC_MAX_PACKET_SIZE);
	if (packet != packet_expected) {
		DWMAC_ERR(chip, "Unexpected packet (expected %p)\n", packet_expected);
		return -EINVAL;
	}

	sunxi_dwmac_inval_buffer(packet, length);

	if ((chip->rx_desc_idx & idx_mask) == idx_mask) {
		for (idx = chip->rx_desc_idx - idx_mask; idx <= chip->rx_desc_idx; idx++) {
			rx_desc = sunxi_dwmac_get_desc(chip, idx, true);
			rx_desc->des0 = 0;
			mb();
			sunxi_dwmac_flush_desc(rx_desc);
			sunxi_dwmac_inval_buffer(packet, length);
			rx_desc->des0 = (u32)(ulong)(chip->rx_dma_buf + (idx * SUNXI_DWC_MAX_PACKET_SIZE));
			rx_desc->des1 = 0;
			rx_desc->des2 = 0;
			/*
			 * Make sure that if HW sees the _OWN write below,
			 * it will see all the writes to the rest of the
			 * descriptor too.
			 */
			mb();
			rx_desc->des3 = SUNXI_DWC_DESC3_OWN | SUNXI_DWC_DESC3_BUF1V;
			sunxi_dwmac_flush_desc(rx_desc);
		}
		writel((ulong)rx_desc, &chip->dma_regs->ch0_rxdesc_tail_pointer);
	}

	chip->rx_desc_idx++;
	chip->rx_desc_idx %= SUNXI_DWC_DESCRIPTORS_RX;

	return 0;
}

static int sunxi_dwmac_resources_init(struct sunxi_dwmac *chip)
{
	unsigned int desc_step;
	int ret;

	DWMAC_DBG(chip, "\n");

	/* Maximum distance between neighboring descriptors, in Bytes. */
	desc_step = sizeof(struct sunxi_dwc_desc) +
		    SUNXI_DWC_DMA_CH0_CONTROL_DSL_MASK * SUNXI_DWC_AXI_WIDTH_64;
	if (desc_step < SUNXI_DWC_BUFFER_ALIGN) {
		/*
		 * The EQoS hardware implementation cannot place one descriptor
		 * per cacheline, it is necessary to place multiple descriptors
		 * per cacheline in memory and do cache management carefully.
		 */
		chip->desc_size = BIT(fls(desc_step) - 1);
	} else {
		chip->desc_size = ALIGN_UP(sizeof(struct sunxi_dwc_desc),
					(unsigned int)SUNXI_DWC_BUFFER_ALIGN);
	}
	chip->desc_per_cacheline = SUNXI_DWC_BUFFER_ALIGN / chip->desc_size;

	chip->tx_descs = sunxi_dwmac_alloc_descs(chip, SUNXI_DWC_DESCRIPTORS_TX);
	if (!chip->tx_descs) {
		DWMAC_ERR(chip, "sunxi_dwmac_alloc_descs(tx) failed\n");
		ret = -ENOMEM;
		goto err;
	}

	chip->rx_descs = sunxi_dwmac_alloc_descs(chip, SUNXI_DWC_DESCRIPTORS_RX);
	if (!chip->rx_descs) {
		DWMAC_ERR(chip, "sunxi_dwmac_alloc_descs(rx) failed\n");
		ret = -ENOMEM;
		goto err_free_tx_descs;
	}

	chip->tx_dma_buf = hal_malloc_align(SUNXI_DWC_TX_BUFFER_SIZE, SUNXI_DWC_BUFFER_ALIGN);
	if (!chip->tx_dma_buf) {
		DWMAC_ERR(chip, "hal_malloc_align(tx_dma_buf) failed\n");
		ret = -ENOMEM;
		goto err_free_descs;
	}
	DWMAC_DBG(chip, "tx_dma_buf=%p\n", chip->tx_dma_buf);

	chip->rx_dma_buf = hal_malloc_align(SUNXI_DWC_RX_BUFFER_SIZE, SUNXI_DWC_BUFFER_ALIGN);
	if (!chip->rx_dma_buf) {
		DWMAC_ERR(chip, "hal_malloc_align(rx_dma_buf) failed\n");
		ret = -ENOMEM;
		goto err_free_tx_dma_buf;
	}
	DWMAC_DBG(chip, "rx_dma_buf=%p\n", chip->rx_dma_buf);

	sunxi_dwmac_inval_buffer(chip->rx_dma_buf, SUNXI_DWC_RX_BUFFER_SIZE);

	DWMAC_DBG(chip, "OK\n");
	return 0;

err_free_tx_dma_buf:
	hal_free_align(chip->tx_dma_buf);
err_free_descs:
	sunxi_dwmac_free_descs(chip->rx_descs);
err_free_tx_descs:
	sunxi_dwmac_free_descs(chip->tx_descs);
err:
	DWMAC_ERR(chip, "FAILED %d\n", ret);
	return ret;
}

static int sunxi_dwmac_resources_free(struct sunxi_dwmac *chip)
{
	DWMAC_DBG(chip, "\n");
	hal_free_align(chip->rx_dma_buf);
	hal_free_align(chip->tx_dma_buf);
	sunxi_dwmac_free_descs(chip->rx_descs);
	sunxi_dwmac_free_descs(chip->tx_descs);
	DWMAC_DBG(chip, "OK\n");
	return 0;
}

static int sunxi_dwmac_gpio_init(struct sunxi_dwmac *chip)
{
	int i;

	for (i = 0; i < 16; i++) {
		hal_gpio_pinmux_set_function(chip->plat->gpio + i, chip->plat->mux);
		hal_gpio_set_driving_level(chip->plat->gpio + i, chip->plat->driv_level);
	}

	hal_gpio_set_direction(chip->plat->phy_rst, GPIO_DIRECTION_OUTPUT);
	hal_udelay(chip->plat->phy_rst_delay[0]);
	hal_gpio_set_data(chip->plat->phy_rst, GPIO_DATA_LOW);
	hal_udelay(chip->plat->phy_rst_delay[1]);
	hal_gpio_set_data(chip->plat->phy_rst, GPIO_DATA_HIGH);
	hal_udelay(chip->plat->phy_rst_delay[2]);

	return 0;
}

static void sunxi_dwmac_gpio_exit(struct sunxi_dwmac *chip)
{
	int i;

	for (i = 0; i < 16; i++) {
		hal_gpio_pinmux_set_function(chip->plat->gpio + i, GPIO_MUXSEL_DISABLED);
		hal_gpio_set_driving_level(chip->plat->gpio + i, GPIO_DRIVING_LEVEL0);
	}
}

static int sunxi_dwmac_clk_init(struct sunxi_dwmac *chip)
{
	hal_clk_t pll_clk;

	chip->ahb_rst = hal_reset_control_get(HAL_SUNXI_RESET, chip->plat->ahb_rst_id);
	hal_reset_control_deassert(chip->ahb_rst);
	chip->axi_rst = hal_reset_control_get(HAL_SUNXI_RESET, chip->plat->axi_rst_id);
	hal_reset_control_deassert(chip->axi_rst);
	chip->eth_clk = hal_clock_get(HAL_SUNXI_CCU, chip->plat->eth_clk_id);
	hal_clock_enable(chip->eth_clk);
	chip->bus_clk = hal_clock_get(HAL_SUNXI_CCU, chip->plat->bus_clk_id);
	hal_clock_enable(chip->bus_clk);
	if (chip->plat->soc_phy_clk_en) {
		chip->phy_clk = hal_clock_get(HAL_SUNXI_CCU, chip->plat->phy_clk_id);
		hal_clk_set_rate(chip->phy_clk, 25000000);
		hal_clock_enable(chip->phy_clk);
	}
	if (chip->plat->flags & SUNXI_DWMAC_NSI_CLK_GATE) {
		chip->nsi_clk = hal_clock_get(HAL_SUNXI_CCU, chip->plat->nsi_clk_id);
		pll_clk = hal_clock_get(HAL_SUNXI_CCU, CLK_PLL_PERI0_480M);
		hal_clk_set_parent(chip->nsi_clk, pll_clk);
		hal_clk_set_rate(chip->nsi_clk, 480000000);
		hal_clock_enable(chip->nsi_clk);
	}

	return 0;
}

static void sunxi_dwmac_clk_exit(struct sunxi_dwmac *chip)
{
	if (chip->plat->flags & SUNXI_DWMAC_NSI_CLK_GATE)
		hal_clock_disable(chip->nsi_clk);
	if (chip->plat->soc_phy_clk_en)
		hal_clock_disable(chip->phy_clk);
	hal_clock_disable(chip->bus_clk);
	hal_clock_disable(chip->eth_clk);
	hal_reset_control_assert(chip->axi_rst);
	hal_reset_control_assert(chip->ahb_rst);
}

static void sunxi_dwmac_syscfg_init(struct sunxi_dwmac *chip)
{
	u32 reg_val = 0;
	u32 rx_delay = chip->plat->rx_delay;
	u32 tx_delay = chip->plat->tx_delay;

	switch (chip->plat->interface) {
	case PHY_INTERFACE_MODE_MII:
		/* default */
		break;
	case PHY_INTERFACE_MODE_RGMII:
	case PHY_INTERFACE_MODE_RGMII_ID:
	case PHY_INTERFACE_MODE_RGMII_RXID:
	case PHY_INTERFACE_MODE_RGMII_TXID:
		reg_val |= SUNXI_DWMAC_CFG_EPIT | (SUNXI_DWMAC_ETCS_EXT_GMII & SUNXI_DWMAC_CFG_ETCS);
		break;
	case PHY_INTERFACE_MODE_RMII:
		reg_val |= SUNXI_DWMAC_CFG_RMII_EN | (SUNXI_DWMAC_ETCS_MII & SUNXI_DWMAC_CFG_ETCS);
		break;
	}

	reg_val |= (((tx_delay >> 3) & 0x3) << 16) | ((tx_delay & 0x7) << 10);
	reg_val |= (rx_delay & 0x1f) << 5;

	writel(reg_val, chip->syscfg_base);
}

static int sunxi_dwmac_hw_init(struct sunxi_dwmac *chip)
{
	sunxi_dwmac_gpio_init(chip);
	sunxi_dwmac_clk_init(chip);
	sunxi_dwmac_syscfg_init(chip);
	return 0;
}

static void sunxi_dwmac_hw_exit(struct sunxi_dwmac *chip)
{
	sunxi_dwmac_gpio_exit(chip);
	sunxi_dwmac_clk_exit(chip);
}

int hal_dwmac_output(struct ethernetif *ethernetif, struct pbuf *p)
{
	struct sunxi_dwmac *chip = ethernetif->dwmac;

	return sunxi_dwmac_send(chip, p);
}

struct pbuf *hal_dwmac_input(struct ethernetif *ethernetif)
{
	struct sunxi_dwmac *chip = ethernetif->dwmac;
	struct pbuf *p = NULL;
	u8 *pkt = NULL;
	int len;

	while ((len = sunxi_dwmac_recv(chip, &pkt)) && (len == -EAGAIN))
		hal_usleep(10);

	p = pbuf_alloc(PBUF_RAW, len, PBUF_POOL);
	memcpy(p->payload, pkt, len);
	sunxi_dwmac_free_pkt(chip, pkt, len);

	return p;
}

int hal_dwmac_netif_init(struct ethernetif *ethernetif)
{
	struct sunxi_dwmac *chip;
	const struct sunxi_eth_platform *plat = ethernetif->plat;
	int ret;

	chip = hal_malloc(sizeof(*chip));
	if (!chip)
		return ERR_MEM;
	ethernetif->dwmac = chip;
	chip->ethernetif = ethernetif;
	chip->plat = plat;
	chip->io_base = plat->io_base;
	chip->syscfg_base = plat->syscfg_base;
	chip->mac_regs = (void *)(chip->io_base + SUNXI_DWC_MAC_REGS_BASE);
	chip->mtl_regs = (void *)(chip->io_base + SUNXI_DWC_MTL_REGS_BASE);
	chip->dma_regs = (void *)(chip->io_base + SUNXI_DWC_DMA_REGS_BASE);

	DWMAC_DBG(chip, "io_base=0x%lx\n", chip->io_base);
	DWMAC_DBG(chip, "syscfg=0x%lx\n", chip->syscfg_base);
	DWMAC_DBG(chip, "mac_regs=0x%p\n", chip->mac_regs);
	DWMAC_DBG(chip, "mtl_regs=0x%p\n", chip->mtl_regs);
	DWMAC_DBG(chip, "dma_regs=0x%p\n", chip->dma_regs);

	sunxi_dwmac_hw_init(chip);

	ret = sunxi_dwmac_resources_init(chip);
	if (ret < 0) {
		DWMAC_ERR(chip, "sunxi_dwmac_resources_init() failed: %d", ret);
		goto err_resources;
	}

	ret = sunxi_dwmac_start(chip);
	if (ret < 0) {
		DWMAC_ERR(chip, "sunxi_dwmac_start() failed: %d", ret);
		goto err_start;
	}

	DWMAC_DBG(chip, "OK\n");
	return 0;
err_start:
	sunxi_dwmac_resources_free(chip);
err_resources:
	sunxi_dwmac_hw_exit(chip);
	DWMAC_DBG(chip, "FAILED %d\n", ret);
	hal_free(chip);
	chip = NULL;
	return ret;
}

void hal_dwmac_netif_exit(struct ethernetif *ethernetif)
{
	struct sunxi_dwmac *chip = ethernetif->dwmac;

	DWMAC_DBG(chip, "\n");
	sunxi_dwmac_stop(chip);
	sunxi_dwmac_resources_free(chip);
	sunxi_dwmac_hw_exit(chip);
	hal_free(chip);
	chip = NULL;
}

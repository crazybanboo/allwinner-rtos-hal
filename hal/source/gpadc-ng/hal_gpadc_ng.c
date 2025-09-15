/* Copyright (c) 2019-2025 Allwinner Technology Co., Ltd. ALL rights reserved.

 * Allwinner is a trademark of Allwinner Technology Co.,Ltd., registered in
 * the the People's Republic of China and other countries.
 * All Allwinner Technology Co.,Ltd. trademarks are used with permission.

 * DISCLAIMER
 * THIRD PARTY LICENCES MAY BE REQUIRED TO IMPLEMENT THE SOLUTION/PRODUCT.
 * IF YOU NEED TO INTEGRATE THIRD PARTY¡¯S TECHNOLOGY (SONY, DTS, DOLBY, AVS OR MPEGLA, ETC.)
 * IN ALLWINNERS¡¯SDK OR PRODUCTS, YOU SHALL BE SOLELY RESPONSIBLE TO OBTAIN
 * ALL APPROPRIATELY REQUIRED THIRD PARTY LICENCES.
 * ALLWINNER SHALL HAVE NO WARRANTY, INDEMNITY OR OTHER OBLIGATIONS WITH RESPECT TO MATTERS
 * COVERED UNDER ANY REQUIRED THIRD PARTY LICENSE.
 * YOU ARE SOLELY RESPONSIBLE FOR YOUR USAGE OF THIRD PARTY¡¯S TECHNOLOGY.


 * THIS SOFTWARE IS PROVIDED BY ALLWINNER"AS IS" AND TO THE MAXIMUM EXTENT
 * PERMITTED BY LAW, ALLWINNER EXPRESSLY DISCLAIMS ALL WARRANTIES OF ANY KIND,
 * WHETHER EXPRESS, IMPLIED OR STATUTORY, INCLUDING WITHOUT LIMITATION REGARDING
 * THE TITLE, NON-INFRINGEMENT, ACCURACY, CONDITION, COMPLETENESS, PERFORMANCE
 * OR MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE.
 * IN NO EVENT SHALL ALLWINNER BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS, OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED
 * OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#define VERSION GPADC_DRIVER_VERSION

#include <hal_cmd.h>
#include <stdarg.h>
#include <hal_interrupt.h>
#include <sunxi_hal_gpadc_ng.h>
#include <hal_timer.h>
#include <hal_gpio.h>
#include <hal_mem.h>
#include <hal_cache.h>
#include <hal_thread.h>
#include <hal_queue.h>
#include <hal_mutex.h>

#define CONFIG_DRIVERS_GPADC_DEBUG

struct gpadc_info {
	int reg_base;
	int mod_clk;
	int bus_clk;
	int rst_clk;
	int irq_num;
};

const struct gpadc_info gpadc_info_array[] = {
#ifdef GPADC_BASE0_PARAMS
	GPADC_BASE0_PARAMS,
#endif

#ifdef GPADC_BASE1_PARAMS
	GPADC_BASE1_PARAMS,
#endif

#ifdef GPADC_BASE2_PARAMS
	GPADC_BASE2_PARAMS,
#endif

#ifdef GPADC_BASE3_PARAMS
	GPADC_BASE3_PARAMS,
#endif

#ifdef GPADC_BASE4_PARAMS
	GPADC_BASE4_PARAMS,
#endif

#ifdef GPADC_BASE5_PARAMS
	GPADC_BASE5_PARAMS,
#endif

#ifdef GPADC_BASE6_PARAMS
	GPADC_BASE6_PARAMS,
#endif

#ifdef GPADC_BASE7_PARAMS
	GPADC_BASE7_PARAMS,
#endif

#ifdef GPADC_BASE8_PARAMS
	GPADC_BASE8_PARAMS,
#endif

#ifdef GPADC_BASE9_PARAMS
	GPADC_BASE9_PARAMS,
#endif
};

#if defined(CONFIG_ARCH_SUN55IW6)
#define GPADC0_CHANNEL_NUM 10
uint32_t GPADC0_CHANNEL_PINS[GPADC0_CHANNEL_NUM] = {GPIOA(0),
													GPIOA(1),
													GPIOA(2),
													GPIOA(3),
													GPIOA(4),
													GPIOA(5),
													GPIOA(6),
													GPIOA(7),
													GPIOA(8),
													GPIOA(9)};
uint32_t GPADC0_CHANNEL_PINMUX[GPADC0_CHANNEL_NUM] = {2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
#endif

#define GPADC_FIFO_THRESHOLD 32

static inline int hal_gpadc_get_drqsrc(int port)
{
	switch (port) {
		case 0:
			return DRQSRC_GPADC0;
		case 1:
			return DRQSRC_GPADC1;
#if defined(CONFIG_ARCH_SUN55IW6)
		case 2:
			return DRQSRC_GPADC2;
		case 3:
			return DRQSRC_GPADC3;
#endif
		default:
			GPADC_ERR("port%d invalid!\n", port);
			return -1;
	}
}

hal_gpadc_t hal_gpadc[GPADC_PORT];
static struct hal_mutex g_gpadc_lock;
#if defined(CONFIG_ARCH_SUN55IW6)
	int GPADC_CHANNEL_MAX[GPADC_PORT] = {10, 10, 10 , 1};
#elif defined(CONFIG_ARCH_SUN55IW3)
	int GPADC_CHANNEL_MAX[GPADC_PORT] = {12, 12};
#endif

/* misc ops */
#if defined(CONFIG_SUNXI_GPADC_ERR_HOOK)
extern void gpadc_err_report(const char *func, uint32_t line, uint32_t port, uint32_t ch, uint32_t code);
#define GPADC_ERR_REPORT(port, ch, code)	do { gpadc_err_report(__func__, __LINE__, port, ch, code); } while(0)
#else
static unsigned long gpadc_err_cnt;
static unsigned long gpadc_err_line;
#define GPADC_ERR_REPORT(port, ch, code)	do { gpadc_err_cnt++; gpadc_err_line = __LINE__; } while (0)
#endif

#ifndef ECHRNG
#define ECHRNG					(37)
#endif

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif

#ifndef ALIGN_DOWN
#define ALIGN_DOWN(size, align)			((size) & ~((align) - 1))
#endif

#define GPADC_PARA_CHECK
#ifdef GPADC_PARA_CHECK
#define GPADC_PORT_CHK(port, ch, op) \
	do { \
		if (port >= GPADC_PORT) { \
			GPADC_ERR("[%d]port%u is error\n", __LINE__, (unsigned int)port); \
			GPADC_ERR_REPORT(port, ch, -ENODEV); \
			op; \
		}; \
	} while (0)

#define GPADC_CH_CHK(port, ch, op) \
	do { \
		hal_gpadc_t *gpadc = &hal_gpadc[port]; \
		if (ch >= gpadc->channel_num) { \
			GPADC_ERR("[%d]ch%u is error\n", __LINE__, (unsigned int)ch); \
			GPADC_ERR_REPORT(port, ch, -ECHRNG); \
			op; \
		}; \
	} while (0)
#else
#define GPADC_PORT_CHK(port, ch, op)	do { } while (0)
#define GPADC_CH_CHK(port, ch, op)	do { } while (0)
#endif

static inline void gpadc_port_lock_init(void)
{
	if (g_gpadc_lock.ptr)
		return;
	hal_mutex_init(&g_gpadc_lock);
}

static inline unsigned long gpadc_port_lock(void)
{
	hal_mutex_lock(&g_gpadc_lock);
	return 0;
}

static inline void gpadc_port_unlock(unsigned long flags)
{
	hal_mutex_unlock(&g_gpadc_lock);
}

static inline uint32_t gpadc_uV_to_reg_val(uint32_t uv)
{
	uint32_t val, unit_val;

	/* analog voltage range 0~1.8v, 12bits sample rate, unit=1.8v/(2^12) */
	unit_val = VOL_RANGE / 4095; /* 12bits sample rate */
	val = uv / unit_val;
	if (val > VOL_VALUE_MASK)
		val = VOL_VALUE_MASK;

	return val;
}

static inline uint32_t gpadc_reg_val_to_uV(uint32_t reg_val)
{
	return (VOL_RANGE / 4095) * reg_val;
}

static inline uint32_t get_chs_num(uint32_t chs)
{
	uint32_t num = 0;
	while (chs) {
		if (chs & 0x1)
			num++;
		chs = chs >> 1;
	}

	return num;
}

static inline uint32_t get_ch_idx(uint32_t chs, uint32_t ch)
{
	uint32_t i, idx = 0;
	for (i = 0; i < ch; i++) {
		if (chs & (1u << i))
			idx++;
	}

	return idx;
}

static inline void separate_ch_data(uint16_t *dst, uint16_t *src, uint32_t chs_num, uint16_t data_num_per_ch)
{
	uint32_t i, ch;

	if (chs_num == 0)
		return;

	if (chs_num == 1) {
		memcpy(dst, src, data_num_per_ch * sizeof(*dst));
		return;
	}

	for (ch = 0; ch < chs_num; ch++) {
		for (i = 0; i < data_num_per_ch; i++) {
			dst[ch * data_num_per_ch + i] = src[i * chs_num + ch];
		}
	}
}

#define CHANNELS_NO_SELECT			(0)
#define CHANNELS_ALL_SELECT			((1 << (CHANNEL_NUM)) - 1)
/* misc ops */

/* reg ops */
#ifdef GPADC_REG_STATIC_CHECK
#define REG(reg_base, offset)			((unsigned long)((reg_base).base) + (offset))
static inline reg_base_t reg2base(unsigned long addr) { reg_base_t _base = {addr};  return _base; }
#define REG_BASE(_addr)				reg2base(_addr)
#else
#define REG(reg_base, offset)			((unsigned long)(reg_base) + offset)
#define REG_BASE(_addr)				((unsigned long)(_addr))
#endif

#define reg_read(_addr)				hal_readl((_addr))
#define reg_read_bits(_addr, _bits)		(hal_readl((_addr)) & (_bits))
#define reg_write_bits(_addr, _bits)		hal_writel((_bits), (_addr))
#define reg_clear_bits(_addr, _bits)		hal_writel(hal_readl((_addr)) & (~(_bits)), (_addr))
#define reg_set_bits(_addr, _bits)		hal_writel(hal_readl((_addr)) | (_bits), (_addr))
#define reg_set_mask_bits(_addr, _bits, _mask)	hal_writel((hal_readl((_addr)) & (~(_mask))) | (_bits), (_addr))

/* GP_SR_REG */
#define gpadc_set_div_tacq(base, div, tacq)	reg_write_bits(REG((base), GP_SR_REG), (((div) << 16) | tacq))

/* GP_CTRL_REG */
#define gpadc_calibration_enable(base)		reg_set_bits(REG((base), GP_CTRL_REG), GP_CALI_EN)
#define gpadc_calibration_disable(base)		reg_clear_bits(REG((base), GP_CTRL_REG), GP_CALI_EN)

#define gpadc_mode_select(base, mode)		reg_set_mask_bits(REG((base), GP_CTRL_REG), (mode << 18), GP_MODE_SELECT)

#define gpadc_enable(base)			reg_set_bits(REG((base), GP_CTRL_REG), GP_ADC_EN)
#define gpadc_disable(base)			reg_clear_bits(REG((base), GP_CTRL_REG), GP_ADC_EN)
#define gpadc_is_enable(base)			reg_read_bits(REG((base), GP_CTRL_REG), GP_ADC_EN)

/* GP_CS_EN_REG */
#define gpadc_set_channel_select(base, chs)	reg_write_bits(REG((base), GP_CS_EN_REG), (chs) & CHANNELS_ALL_SELECT)
#define gpadc_get_channel_select(base)		(reg_read(REG((base), GP_CS_EN_REG)) & CHANNELS_ALL_SELECT)
#define gpadc_set_cmp_channel_select(base, chs)	reg_write_bits(REG((base), GP_CS_EN_REG), ((chs) & CHANNELS_ALL_SELECT) << 16)
#define gpadc_get_cmp_channel_select(base)	((reg_read(REG((base), GP_CS_EN_REG)) >> 16) & CHANNELS_ALL_SELECT)

/* GP_FIFO_INTC_REG */
#define gpadc_fifo_overrun_irq_enable(base)	reg_set_bits(REG((base), GP_FIFO_INTC_REG), FIFO_OVER_IRQ_EN)
#define gpadc_fifo_overrun_irq_disable(base)	reg_clear_bits(REG((base), GP_FIFO_INTC_REG), FIFO_OVER_IRQ_EN)
#define gpadc_read_fifo_overrun_irq_enable(base) \
						(reg_read_bits(REG((base), GP_FIFO_INTC_REG), FIFO_OVER_IRQ_EN) >> FIFO_OVER_OFFSET)

#define gpadc_fifo_data_irq_enable(base)	reg_set_bits(REG((base), GP_FIFO_INTC_REG), FIFO_DATA_IRQ_EN)
#define gpadc_fifo_data_irq_disable(base)	reg_clear_bits(REG((base), GP_FIFO_INTC_REG), FIFO_DATA_IRQ_EN)
#define gpadc_read_fifo_data_irq_enable(base)	(reg_read_bits(REG((base), GP_FIFO_INTC_REG), FIFO_DATA_IRQ_EN) >> FIFO_DATA_OFFSET)

#define gpadc_fifo_drq_enable(base)		reg_set_bits(REG((base), GP_FIFO_INTC_REG), FIFO_DRQ_EN)
#define gpadc_fifo_drq_disable(base)		reg_clear_bits(REG((base), GP_FIFO_INTC_REG), FIFO_DRQ_EN)

#define gpadc_set_fifo_trig_level(base, level)	reg_set_mask_bits(REG((base), GP_FIFO_INTC_REG), (level << FIFO_CNT_OFFSET), 0x3F << FIFO_CNT_OFFSET)

#define gpadc_flush_fifo(base)			reg_set_bits(REG((base), GP_FIFO_INTC_REG), FIFO_FLUSH)

/* GP_FIFO_INTS_REG */
#define gpadc_fifo_overrun_irq_status(base)	(reg_read_bits(REG((base), GP_FIFO_INTS_REG), FIFO_OVER_PEND) >> FIFO_OVER_OFFSET)
#define gpadc_fifo_overrun_irq_clear(base)	reg_write_bits(REG((base), GP_FIFO_INTS_REG), FIFO_OVER_PEND)

#define gpadc_fifo_data_irq_status(base)	(reg_read_bits(REG((base), GP_FIFO_INTS_REG), FIFO_DATA_PEND) >> FIFO_DATA_OFFSET)
#define gpadc_fifo_data_irq_clear(base)		reg_write_bits(REG((base), GP_FIFO_INTS_REG), FIFO_DATA_PEND)
#define gpadc_get_fifo_cnt(base)		(reg_read_bits(REG((base), GP_FIFO_INTS_REG), FIFO_CNT) >> FIFO_CNT_OFFSET)

/* GP_FIFO_DATA_REG */
#define gpadc_get_fifo_data(base)		hal_readw(REG((base), GP_FIFO_DATA_REG))
#define gpadc_fifo_data_phy_addr(base)		REG((base), GP_FIFO_DATA_REG)

/* GP_CDATA_REG */

/* GP_DATAL_INTC_REG & GP_DATAL_INTS_REG */
#define gpadc_channel_lowirq_enable(base, chs)	reg_write_bits(REG((base), GP_DATAL_INTC_REG), (chs))
#define gpadc_channel_lowirq_disable(base, chs) reg_clear_bits(REG((base), GP_DATAL_INTC_REG), (chs))
#define gpadc_read_channel_lowirq_enable(base)	reg_read(REG((base), GP_DATAL_INTC_REG))
#define gpadc_channel_lowirq_status(base)	reg_read(REG((base), GP_DATAL_INTS_REG))
#define gpadc_channel_lowirq_clear(base, bits)	reg_write_bits(REG((base), GP_DATAL_INTS_REG), (bits))

/* GP_DATAH_INTC_REG & GP_DATAH_INTS_REG */
#define gpadc_channel_highirq_enable(base, chs)	reg_write_bits(REG((base), GP_DATAH_INTC_REG), (chs))
#define gpadc_channel_highirq_disable(base, chs) \
						reg_clear_bits(REG((base), GP_DATAH_INTC_REG), (chs))
#define gpadc_read_channel_highirq_enable(base)	reg_read(REG((base), GP_DATAH_INTC_REG))
#define gpadc_channel_highirq_status(base)	reg_read(REG((base), GP_DATAH_INTS_REG))
#define gpadc_channel_highirq_clear(base, bits)	reg_write_bits(REG((base), GP_DATAH_INTS_REG), (bits))

/* GP_DATA_INTC_REG & GP_DATA_INTS_REG */
#define gpadc_read_channel_irq_enable(base)	reg_read(REG((base), GP_DATA_INTC_REG))
#define gpadc_channel_irq_status(base)		reg_read(REG((base), GP_DATA_INTS_REG))
#define gpadc_channel_irq_clear(base, bits)	reg_write_bits(REG((base), GP_DATA_INTS_REG), (bits))

/* GP_CHn_CMP_DATA_REG */
#define gpadc_channel_cmp_high_data(base, ch, val) \
						reg_set_mask_bits(REG((base), GP_CH0_CMP_DATA_REG + 4 * ch), ((val & VOL_VALUE_MASK) << 16), (VOL_VALUE_MASK << 16));
#define gpadc_channel_cmp_low_data(base, ch, val) \
						reg_set_mask_bits(REG((base), GP_CH0_CMP_DATA_REG + 4 * ch), (val & VOL_VALUE_MASK), VOL_VALUE_MASK);

/* GP_CHn_DATA_REG */
#define gpadc_read_ch_data(base, ch)		reg_read_bits(REG((base), GP_CH0_DATA_REG + 4 * ch), GP_CH_DATA_MASK)

/* GP_CNT_LVL_REG */
#define gpadc_ext_trig_enable(base)		reg_set_bits(REG((base), GP_CNT_LVL_REG), GP_EXT_TRIG_EN)
#define gpadc_ext_trig_disable(base)		reg_clear_bits(REG((base), GP_CNT_LVL_REG), GP_EXT_TRIG_EN)
#define gpadc_set_cnt_level(base, cnt)		reg_set_mask_bits(REG((base), GP_CNT_LVL_REG), (cnt) & GP_CNT_LVL_MASK, GP_CNT_LVL_MASK)
/* reg ops */



static inline int gpadc_get_div_tacq(uint32_t rate, uint32_t *pclk_source, uint32_t *pdiv, uint32_t *ptacq)
{
	uint32_t div, tacq, clk_source;

#if !defined(CONFIG_ARCH_SUN55IW6) && !defined(CONFIG_ARCH_SUN55IW3)
	uint32_t conv_time, t_tacq;

	clk_source = OSC_24MHZ;
	if (rate > 1000000) {
		GPADC_ERR("[GPADC]sample rate %u not support!", rate);
		return GPADC_ERROR;
	} else {
                conv_time = 10000 / (clk_in / MAX_SR) * 13;
                t_tacq = 10000 * DEFAULT_SR  / round_clk * DEFAULT_SR - conv_time;
                tacq = t_tacq * (clk_in / MAX_SR) / 10000 -2;
        }
	div = clk_source / rate - 1;
#else
	if (rate <= 1000000)
		clk_source = OSC_24MHZ;
	else
#if defined(CONFIG_ARCH_SUN55IW6)
		clk_source = OSC_48MHZ;
#else
		return GPADC_ERROR;
#endif
	div = clk_source / rate - 1 -2;
	tacq = div - 0x0e;
#endif
	*pclk_source = clk_source;
	*pdiv = div;
	*ptacq = tacq;
	return GPADC_OK;
}

static int hal_gpadc_clk_select(int port, uint32_t clk_source)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	hal_clk_t pclk_pll;

	if (clk_source == OSC_24MHZ) {
		if (hal_clk_get_rate(gpadc->clk) != OSC_24MHZ) {
			pclk_pll = hal_clock_get(HAL_SUNXI_FIXED_CCU, CLK_SRC_HOSC24M);
			hal_clk_set_parent(gpadc->clk, pclk_pll);
			hal_clk_set_rate(gpadc->clk, 24000000);
		}
#if defined(CONFIG_ARCH_SUN55IW6)
	} else if (clk_source == OSC_48MHZ) {

		if (hal_clk_get_rate(gpadc->clk) != OSC_48MHZ) {
			pclk_pll = hal_clock_get(HAL_SUNXI_CCU, CLK_PLL_PERI0_480M);
			hal_clk_set_parent(gpadc->clk, pclk_pll);
			hal_clk_set_rate(gpadc->clk, 48000000);
		}
#endif
	} else {
		return GPADC_CLK_ERROR;
	}

	return GPADC_OK;
}

static hal_gpadc_status_t hal_gpadc_clk_init(hal_gpadc_t *gpadc)
{
	hal_clk_type_t clk_type = HAL_SUNXI_CCU;
	hal_clk_id_t gpadc_clk_id = gpadc->bus_clk;
	hal_clk_id_t gpadc_mod_clk_id = gpadc->mod_clk;

	hal_reset_type_t reset_type = HAL_SUNXI_RESET;
	hal_reset_id_t gpadc_reset_id = gpadc->rst_clk;
	int ret;

	gpadc->reset = hal_reset_control_get(reset_type, gpadc_reset_id);
	if (hal_reset_control_reset(gpadc->reset))
	{
		GPADC_ERR("gpadc reset deassert failed!\n");
		return GPADC_ERROR;
	}

	gpadc->mbus_clk = hal_clock_get(clk_type, gpadc_clk_id);
	if (hal_clock_enable(gpadc->mbus_clk))
	{
		GPADC_ERR("gpadc clk enable failed!\n");
		goto err0;
	}

	gpadc->clk = hal_clock_get(clk_type, gpadc_mod_clk_id);
	if (hal_clock_enable(gpadc->clk))
	{
		GPADC_ERR("gpadc clk enable failed!\n");
		goto err1;
	}

	/* using OSC_24MHZ default */
	ret = hal_gpadc_clk_select(gpadc->port, OSC_24MHZ);
	if (ret == GPADC_OK)
		return GPADC_OK;

err1:
	hal_clock_disable(gpadc->mbus_clk);
err0:
	hal_reset_control_assert(gpadc->reset);
	return GPADC_ERROR;
}

static void hal_gpadc_clk_exit(hal_gpadc_t *gpadc)
{
	hal_clock_disable(gpadc->clk);
	hal_clock_disable(gpadc->mbus_clk);
	hal_reset_control_assert(gpadc->reset);
}

static hal_gpadc_status_t hal_gpadc_tpadc_init(hal_gpadc_t *gpadc)
{
	int tpadc_reused_controller_num = -1;
	struct reset_control *reset;
	hal_clk_t gating_clk;
	hal_clk_t bus_clk;
	uint32_t reg_val;

#if !defined(CONFIG_ARCH_SUN55IW6)
	hal_reset_id_t RST_BUS_TPADC = 0;
	hal_clk_id_t CLK_TPADC = 0;
	hal_clk_id_t CLK_TPADC_24M = 0;
	unsigned long GPADC_RTP_BASE = 0x0;
#else
	tpadc_reused_controller_num = 1;
#endif

	if ((tpadc_reused_controller_num >= 0) && (gpadc->port == tpadc_reused_controller_num)) {

		reset = hal_reset_control_get(HAL_SUNXI_RESET, RST_BUS_TPADC);
		if (hal_reset_control_reset(reset))
		{
			GPADC_ERR("gpadc tpadc reset deassert failed!\n");
			return GPADC_ERROR;
		}

		gating_clk = hal_clock_get(HAL_SUNXI_CCU, CLK_TPADC);
		if (hal_clock_enable(gating_clk))
		{
			GPADC_ERR("gpadc tpadc gating clk enable failed!\n");
			goto err0;
		}

		bus_clk = hal_clock_get(HAL_SUNXI_CCU, CLK_TPADC_24M);
		if (hal_clock_enable(bus_clk))
		{
			GPADC_ERR("gpadc tpadc bus clk enable failed!\n");
			goto err1;
		}

		/* select ADC mode */
		reg_val = readl((unsigned long)GPADC_RTP_BASE + 0x4);
		reg_val |= BIT(4);
		writel(reg_val, (unsigned long)GPADC_RTP_BASE + 0x4);
	}
	return GPADC_OK;

err1:
	hal_clock_disable(gating_clk);
err0:
	hal_reset_control_assert(reset);
	return GPADC_ERROR;
}

static void hal_gpadc_tpadc_exit(hal_gpadc_t *gpadc)
{
	int tpadc_reused_controller_num = -1;
	struct reset_control *reset;
	hal_clk_t gating_clk;
	hal_clk_t bus_clk;

#if !defined(CONFIG_ARCH_SUN55IW6)
	hal_reset_id_t RST_BUS_TPADC = 0;
	hal_clk_id_t CLK_TPADC = 0;
	hal_clk_id_t CLK_TPADC_24M = 0;
#else
	tpadc_reused_controller_num = 1;
#endif

	if ((tpadc_reused_controller_num >= 0) && (gpadc->port == tpadc_reused_controller_num)) {
		reset = hal_reset_control_get(HAL_SUNXI_RESET, RST_BUS_TPADC);
		gating_clk = hal_clock_get(HAL_SUNXI_CCU, CLK_TPADC);
		bus_clk = hal_clock_get(HAL_SUNXI_CCU, CLK_TPADC_24M);

		hal_clock_disable(bus_clk);
		hal_clock_disable(gating_clk);
		hal_reset_control_assert(reset);
	}
}

/* clk_in: source clock, round_clk: sample rate */
static inline int gpadc_sample_rate_set(int port, uint32_t rate)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	uint32_t clk_source, div, tacq;

	if (gpadc_get_div_tacq(rate, &clk_source, &div, &tacq) != GPADC_OK) {
		return GPADC_ERROR;
	}

	if (hal_gpadc_clk_select(port, clk_source) != GPADC_OK) {
		return GPADC_CLK_ERROR;
	}
	gpadc_set_div_tacq(gpadc->reg_base, div, tacq);
	return GPADC_OK;
}
/* clk ops */

/* pin ops */
static inline int gpadc_pinctrl_init(int port, hal_gpadc_channel_t channel)
{
#ifdef CONFIG_ARCH_SUN55IW6
	if (port == 0) {
		// IP-TODO: for gpadc0 we must config the pin after adc calibration
		// It's only for SUN55iW6
		if (hal_gpio_pinmux_set_function(GPADC0_CHANNEL_PINS[channel], GPADC0_CHANNEL_PINMUX[channel]))
		{
			GPADC_ERR("gpadc0_%d set pin adc function failed!", channel);
			return GPADC_ERROR;
		}
	}
#endif

	hal_mdelay(4);
	return GPADC_OK;
}

static inline int gpadc_pinctrl_exit(int port, hal_gpadc_channel_t channel)
{
#ifdef CONFIG_ARCH_SUN55IW6
	if (port == 0) {
		// IP-TODO: for gpadc0 we must config the pin after adc calibration
		// It's only for SUN55iW6
		if (hal_gpio_pinmux_set_function(GPADC0_CHANNEL_PINS[channel], GPIO_MUXSEL_DISABLED))
		{
			GPADC_ERR("gpadc0_%d set pin disabled function failed!", channel);
			return GPADC_ERROR;
		}
	}
#endif
	return 0;
}
/* pin ops */

#if 1 /* dma ops */
static void hal_gpadc_dma_callback(void* param);
static int hal_gpadc_dma_init(hal_gpadc_t *gpadc)
{
	int ret;

	if (gpadc->dma_chan) {
		GPADC_INFO("[gpadc%d] dma has already init!\n", gpadc->port);
		return 0;
	}

	ret = hal_dma_chan_request(&gpadc->dma_chan);
	if (ret != HAL_DMA_CHAN_STATUS_FREE) {
		GPADC_ERR("[gpadc%d] dma request dma failed\n", gpadc->port);
		goto err;
	}

	ret = hal_dma_callback_install(gpadc->dma_chan, hal_gpadc_dma_callback, gpadc);
	if (ret != HAL_DMA_STATUS_OK) {
		GPADC_ERR("[gpadc%d] register dma callback failed!\n", gpadc->port);
		goto err_free;
	}

	return GPADC_OK;
err_free:
	hal_dma_chan_free(gpadc->dma_chan);
err:
	return GPADC_DMA_ERROR;
}

static inline void hal_gpadc_dma_exit(hal_gpadc_t *gpadc)
{
	if (!gpadc->dma_chan)
		return;

	hal_dma_stop(gpadc->dma_chan);
	hal_dma_chan_free(gpadc->dma_chan);
	gpadc->dma_chan = NULL;
}

static inline int hal_gpadc_dma_config(hal_gpadc_t *gpadc)
{
	struct dma_slave_config config;
	uint32_t drqsrc;
	int ret;

	/* DMA config */
	drqsrc = hal_gpadc_get_drqsrc(gpadc->port);
	if (drqsrc < 0) {
		GPADC_ERR("get dma drqsrc failed!\n");
	}

	memset(&config, 0, sizeof(config));
	config.direction = DMA_DEV_TO_MEM;
	config.dst_addr = (uint32_t) gpadc->dma_buf;
	config.src_addr = (uint32_t)gpadc_fifo_data_phy_addr(gpadc->reg_base);
	config.dst_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
	config.src_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
	config.dst_maxburst = DMA_SLAVE_BURST_4;
	config.src_maxburst = DMA_SLAVE_BURST_4;
	config.slave_id = sunxi_slave_id(DRQDST_SDRAM, drqsrc);

	ret = hal_dma_slave_config(gpadc->dma_chan, &config);
	if (ret != HAL_DMA_STATUS_OK) {
		GPADC_ERR("dma config error,ret:%d\n", ret);
		return ret;
	}

	ret = hal_dma_prep_device(gpadc->dma_chan, config.dst_addr, config.src_addr,
				  gpadc->dma_buf_size, config.direction);
	return ret;
}

static inline void hal_gpadc_dma_start(hal_gpadc_t *gpadc)
{
	hal_dcache_clean_invalidate((unsigned long)gpadc->dma_buf, (unsigned long)gpadc->dma_buf_size);
	hal_dma_start(gpadc->dma_chan);
	gpadc_fifo_drq_enable(gpadc->reg_base);
}

static inline void hal_gpadc_dma_stop(hal_gpadc_t *gpadc)
{
	gpadc_fifo_drq_disable(gpadc->reg_base);
	hal_dma_stop(gpadc->dma_chan);
}

#endif /* dma ops */

/* data ops */
static inline uint32_t gpadc_cpu_read_fifo_data(hal_gpadc_t *gpadc)
{
	int read_len = 0;
	uint32_t ch, i;

	if (gpadc->chs_num == 0) {
		return 0;
	} else {
		while (gpadc_get_fifo_cnt(gpadc->reg_base)) {
			ch = (read_len + gpadc->cur_data_num) % gpadc->chs_num;
			i = (read_len + gpadc->cur_data_num) / gpadc->chs_num;
			gpadc->data_buf[ch * gpadc->data_num_per_ch + i] = gpadc_get_fifo_data(gpadc->reg_base);
			read_len++;
			if (read_len == gpadc->cur_triger_level)
				break;
		}
	}
	if (read_len != gpadc->cur_triger_level)
		GPADC_ERR("fifo data num error: %u != %u\n", read_len, gpadc->cur_triger_level);

	gpadc->cur_data_num += read_len;
	return read_len;
}

static inline int gpadc_read_data(hal_gpadc_t *gpadc, hal_gpadc_channel_t channel)
{
	int val, finish = 0;

try:
	while(!(gpadc_channel_irq_status(gpadc->reg_base) & (1 << channel)))
		;
	if (gpadc_channel_irq_status(gpadc->reg_base) & (1 << channel)) {
		val = gpadc_read_ch_data(gpadc->reg_base, channel);
		gpadc_channel_irq_clear(gpadc->reg_base, (1 << channel));
		finish = 1;
	}
	if (!finish)
		goto try;

	return val;
}
/* data ops */

/* irq & callback */
static inline void gpadc_channel_callback(hal_gpadc_t *gpadc, hal_gpadc_channel_t ch)
{
	if (!gpadc->callback[ch])
		return;

	gpadc->callback[ch](gpadc->callback_para[ch]);
}

static inline void gpadc_channels_callback(hal_gpadc_t *gpadc, uint32_t chs)
{
	uint32_t ch;
	for (ch = 0; ch < gpadc->channel_num; ch++) {
		if (!chs)
			break;
		if (chs & (1u << ch))
			gpadc_channel_callback(gpadc, ch);
		chs &= ~(1u << ch);
	}
}

#if GPADC_THREADED_CALLBACK

#define GPADC_DMA_CALLBACK		(1u << 0)
#define GPADC_FIFO_CALLBACK		(1u << 1)
#define GPADC_OVERRUN_CALLBACK		(1u << 2)
#define GPADC_LOW_IRQ_CALLBACK		(1u << 3)
#define GPADC_HIGH_IRQ_CALLBACK		(1u << 4)

struct gpadc_cb_t {
	hal_gpadc_t *gpadc;
	uint32_t chs;
	uint32_t flags;
};

static void *gpadc_cb_thread_hdl;
static hal_queue_t gpadc_cb_queue;

static void gpadc_cb_thread(void *arg)
{
	int ret;
	hal_tick_t timeout = 500;
	struct gpadc_cb_t info;
	hal_gpadc_t *gpadc;
	unsigned long flags;

	GPADC_ERR("gpadc cb thread enter\n");

	while (gpadc_cb_thread_hdl && gpadc_cb_queue) {
		ret = hal_queue_recv(gpadc_cb_queue, &info, timeout);
		//gpadc_config_update(-1, GPADC_UPDATE_CLEANUP);
		if (!ret) {
			if (info.flags & GPADC_DMA_CALLBACK) {
				flags = gpadc_port_lock();
				gpadc = info.gpadc;
				hal_dcache_clean_invalidate((unsigned long)gpadc->dma_buf, (unsigned long)gpadc->dma_buf_size);
				separate_ch_data(gpadc->data_buf, gpadc->dma_buf, gpadc->chs_num, gpadc->data_num_per_ch);
				gpadc_port_unlock(flags);
			}
			gpadc_channels_callback(info.gpadc, info.chs);
		}

	}

	GPADC_ERR("gpadc cb thread exit\n");
	hal_thread_stop(NULL);
}

static inline int gpadc_threaded_callback_init(void)
{
	int ret = GPADC_ERROR;
	unsigned long flags;

	flags = gpadc_port_lock();
	if (!gpadc_cb_queue)
		gpadc_cb_queue = hal_queue_create("gpadc_cb_queue", sizeof(struct gpadc_cb_t), 32);

	if (!gpadc_cb_queue)
		goto out;

	if (!gpadc_cb_thread_hdl) {
		vTaskEnterCritical();
		gpadc_cb_thread_hdl = hal_thread_create(gpadc_cb_thread, NULL, "gpadc_cb", 0x1000, configMAX_PRIORITIES - 1);
		vTaskExitCritical();
	}

	if (!gpadc_cb_thread_hdl)
		goto out;

	ret = GPADC_OK;
out:
	gpadc_port_unlock(flags);
	return ret;
}

static inline void gpadc_threaded_channels_callback(hal_gpadc_t *gpadc, uint32_t chs, uint32_t flags)
{
	struct gpadc_cb_t info;

	if (!gpadc_cb_thread_hdl || !gpadc_cb_queue) {
		GPADC_ERR("gpadc cb thread not init!\n");
		return;
	}

	info.gpadc = gpadc;
	info.chs = chs;
	info.flags = flags;
	if (hal_queue_send(gpadc_cb_queue, &info))
		GPADC_ERR("gpadc%u threaded_channels_callback failed!\n", gpadc->port);
}
#endif

static inline int gpadc_stop(hal_gpadc_t *gpadc);
static int hal_gpadc_callback(void *param)
{
	GPADC_INFO("gpadc callback, param: %p\n", param);
	return 0;
}

static void hal_gpadc_dma_callback(void* param)
{
	hal_gpadc_t *gpadc = (hal_gpadc_t *)param;
	uint32_t chs;

	GPADC_INFO("DMA finished, callback for each channel...");

	if (!gpadc_is_enable(gpadc->reg_base))
		return;

	chs = gpadc_get_channel_select(gpadc->reg_base);
	gpadc_stop(gpadc);

#if GPADC_THREADED_CALLBACK
	gpadc_threaded_channels_callback(gpadc, chs, GPADC_DMA_CALLBACK);
#else
	hal_dcache_clean_invalidate((unsigned long)gpadc->dma_buf, (unsigned long)gpadc->dma_buf_size);
	separate_ch_data(gpadc->data_buf, gpadc->dma_buf, gpadc->chs_num, gpadc->data_num_per_ch);
	gpadc_channels_callback(gpadc, chs);
#endif
}

static hal_irqreturn_t gpadc_handler(void *dev)
{
	hal_gpadc_t *gpadc = (hal_gpadc_t*) dev;

	uint32_t reg_val, reg_low, reg_high, chs;
	uint32_t reg_enable, reg_enable_low, reg_enable_high;

	if (gpadc->mode == GP_BURST_MODE) {
		reg_enable = gpadc_read_fifo_data_irq_enable(gpadc->reg_base);

		if (reg_enable && (reg_enable & gpadc_fifo_data_irq_status(gpadc->reg_base))) {
			gpadc_cpu_read_fifo_data(gpadc);
			if (gpadc->cur_data_num == gpadc->req_data_num) {
				chs = gpadc_get_channel_select(gpadc->reg_base);
				gpadc_stop(gpadc);
#if GPADC_THREADED_CALLBACK
				gpadc_threaded_channels_callback(gpadc, chs, GPADC_FIFO_CALLBACK);
#else
				gpadc_channels_callback(gpadc, chs);
#endif
			} else if ((gpadc->req_data_num - gpadc->cur_data_num) < gpadc->triger_level){
				gpadc->cur_triger_level = gpadc->req_data_num - gpadc->cur_data_num;
				gpadc_set_fifo_trig_level(gpadc->reg_base, gpadc->cur_triger_level);
			} else if (gpadc->cur_data_num > gpadc->req_data_num) {
				GPADC_ERR("BUG\n");
			}
			gpadc_fifo_data_irq_clear(gpadc->reg_base);
		}

		reg_enable = gpadc_read_fifo_overrun_irq_enable(gpadc->reg_base);
		if (reg_enable && (reg_enable & gpadc_fifo_overrun_irq_status(gpadc->reg_base))) {
			gpadc_fifo_overrun_irq_clear(gpadc->reg_base);

			chs = gpadc_get_channel_select(gpadc->reg_base);
#if GPADC_THREADED_CALLBACK
			gpadc_threaded_channels_callback(gpadc, chs, GPADC_OVERRUN_CALLBACK);
#else
			gpadc_channels_callback(gpadc, chs);
#endif
		}
	}
	else {
		reg_val = gpadc_channel_irq_status(gpadc->reg_base);
		gpadc_channel_irq_clear(gpadc->reg_base, reg_val);
		reg_low = gpadc_channel_lowirq_status(gpadc->reg_base);
		gpadc_channel_lowirq_clear(gpadc->reg_base, reg_val);
		reg_high = gpadc_channel_highirq_status(gpadc->reg_base);
		gpadc_channel_highirq_clear(gpadc->reg_base, reg_val);

		chs = gpadc_get_cmp_channel_select(gpadc->reg_base);
		reg_enable_low = gpadc_read_channel_lowirq_enable(gpadc->reg_base);
		reg_enable_high = gpadc_read_channel_highirq_enable(gpadc->reg_base);

#if GPADC_THREADED_CALLBACK
		gpadc_threaded_channels_callback(gpadc, chs & reg_low & reg_enable_low, GPADC_LOW_IRQ_CALLBACK);
		gpadc_threaded_channels_callback(gpadc, chs & reg_high & reg_enable_high, GPADC_HIGH_IRQ_CALLBACK);
#else
		gpadc_channels_callback(gpadc, chs & reg_low & reg_enable_low);
		gpadc_channels_callback(gpadc, chs & reg_high & reg_enable_high);
#endif
	}

	return 0;
}
/* irq & callback */

static void hal_gpadc_priv_init(hal_gpadc_t *gpadc, int port)
{
	uint8_t i;

	gpadc->port = port;
	gpadc->mode = GP_CONTINUOUS_MODE;
	gpadc->reg_base = REG_BASE(gpadc_info_array[gpadc->port].reg_base);
	gpadc->mod_clk = gpadc_info_array[gpadc->port].mod_clk;
	gpadc->bus_clk = gpadc_info_array[gpadc->port].bus_clk;
	gpadc->rst_clk = gpadc_info_array[gpadc->port].rst_clk;
	gpadc->irq_num = gpadc_info_array[gpadc->port].irq_num;
	gpadc->channel_num = CHANNEL_NUM;
	gpadc->channel_used = 0;
	gpadc->compare_used = 0;
	gpadc->use_dma = 0;
	gpadc->sample_rate = DEFAULT_SR;
	gpadc->extern_triger = 0;
	gpadc->irq_need_enable = 0;

	gpadc->channel_inited = 0;
	gpadc->mode_inited = -1;
	gpadc->changed = 1;

	for (i = 0; i < gpadc->channel_num; i++)
	{
		gpadc->callback[i] = hal_gpadc_callback;
	}
};

static void hal_gpadc_priv_exit(hal_gpadc_t *gpadc)
{
	gpadc->extern_triger = 0;
	gpadc->channel_used = 0;
	gpadc->compare_used = 0;
	gpadc->irq_need_enable = 0;
}

static int hal_gpadc_hw_init(hal_gpadc_t *gpadc)
{
	if (hal_request_irq(gpadc->irq_num, gpadc_handler, "gpadc", gpadc) < 0) {
		GPADC_ERR("gpadc setup irq failed\n");
		return GPADC_IRQ_ERROR;
	}

	if (hal_gpadc_tpadc_init(gpadc))
	{
		GPADC_ERR("gpadc tpadc init error");
		return GPADC_CLK_ERROR;
	}

	if (hal_gpadc_clk_init(gpadc))
	{
		GPADC_ERR("gpadc init clk error");
		return GPADC_CLK_ERROR;
	}

	GPADC_INFO("gpadc set sample rate");
	gpadc_sample_rate_set(gpadc->port, gpadc->sample_rate);
	GPADC_INFO("gpadc enable calibration\n");
	gpadc_calibration_enable(gpadc->reg_base);

#if defined(CONFIG_ARCH_SUN55IW6)
	// IP-TODO: the enable and subsequent pinmux configuration operations must have an interval of at least 2ms.
	if (gpadc->port == 0)
		hal_mdelay(5);
#endif
	return GPADC_OK;
}

static void hal_gpadc_hw_exit(hal_gpadc_t *gpadc)
{
	hal_gpadc_clk_exit(gpadc);
	hal_gpadc_tpadc_exit(gpadc);

	hal_free_irq(gpadc->irq_num);
}

static inline int gpadc_burst_mode_init(hal_gpadc_t *gpadc)
{
	uint32_t chs_num, buf_len, dma_offset = 0;
	int ret;

	gpadc->chs_num = chs_num = get_chs_num(gpadc->channel_used);
	gpadc->dma_buf_size = chs_num * gpadc->data_num_per_ch * sizeof(uint16_t);
	if (gpadc->use_dma) {
		dma_offset = ALIGN_UP(chs_num * gpadc->data_num_per_ch * sizeof(uint16_t), 64);
	}
	buf_len = dma_offset + gpadc->dma_buf_size;

	gpadc->triger_level = chs_num * gpadc->data_num_per_ch;
	if (gpadc->triger_level > GPADC_FIFO_THRESHOLD) {
		gpadc->triger_level = GPADC_FIFO_THRESHOLD;
		gpadc->triger_level = gpadc->triger_level / chs_num * chs_num;
	}

	if (gpadc->data_buf) {
		hal_free_align(gpadc->data_buf);
		gpadc->data_buf = NULL;
	}

	gpadc->data_buf = hal_malloc_align(buf_len, 64);
	if (!gpadc->data_buf) {
		GPADC_ERR("alloc %u bytes failed!\n", buf_len);
		ret = GPADC_ERROR;
		goto err;
	}
	memset(gpadc->data_buf, 0, buf_len);
	gpadc->cur_data_num = 0;
	gpadc->req_data_num = chs_num * gpadc->data_num_per_ch;

	if (gpadc->use_dma) {
		gpadc->dma_buf = (uint16_t *)(dma_offset + (void *)gpadc->data_buf);
		ret = hal_gpadc_dma_init(gpadc);
		if (ret != GPADC_OK) {
			GPADC_ERR("dma init failed!\n");
			goto err;
		}
	}

	return GPADC_OK;
err:
	gpadc->dma_buf = NULL;
	if (gpadc->data_buf) {
		hal_free_align(gpadc->data_buf);
		gpadc->data_buf = NULL;
	}
	return ret;
}

static inline int gpadc_start(hal_gpadc_t *gpadc, bool first)
{
	uint32_t i;
	uint32_t cnt_lvl = 0, clk;

	if (first) {
		gpadc_mode_select(gpadc->reg_base, gpadc->mode);
		/* channel select */
		gpadc_set_cmp_channel_select(gpadc->reg_base, gpadc->compare_used);
		gpadc_set_channel_select(gpadc->reg_base, gpadc->channel_used);

		if (gpadc->compare_used > 0) {
			for (i = 0; i < gpadc->channel_num; i++) {
				if ((gpadc->compare_used >> i) && 0x01) {
					gpadc_channel_cmp_low_data(gpadc->reg_base, i, gpadc_uV_to_reg_val(COMPARE_LOWDATA));
					//gpadc_channel_cmp_high_data(gpadc->reg_base, i, gpadc_uV_to_reg_val(COMPARE_HIGDATA));
				}
			}
			gpadc_channel_lowirq_enable(gpadc->reg_base, gpadc->compare_used);
			//gpadc_channel_highirq_enable(gpadc->reg_base, gpadc->compare_used);
		}
		if (gpadc->use_dma) {
			hal_gpadc_dma_config(gpadc);
		}
		if (gpadc->extern_triger) {
			if (gpadc->extern_triger_delay_ns > 0 ) {
				clk = hal_clk_get_rate(gpadc->clk) / 1000000;
				cnt_lvl = ((gpadc->extern_triger_delay_ns * clk) / 1000) - 3;
				if (cnt_lvl > 0x00FFFFFF) {
					cnt_lvl = 0x00FFFFFF;
					GPADC_ERR("[gpadc%u] delay_ns is too long\n", gpadc->port);
				}
			}
			gpadc_set_cnt_level(gpadc->reg_base, cnt_lvl);
		}
	}

	if (gpadc->mode == GP_BURST_MODE) {
		gpadc->cur_triger_level = gpadc->triger_level;
		gpadc_set_fifo_trig_level(gpadc->reg_base, gpadc->cur_triger_level);

		gpadc_flush_fifo(gpadc->reg_base);
		gpadc_fifo_data_irq_clear(gpadc->reg_base);
		gpadc_fifo_overrun_irq_clear(gpadc->reg_base);

		if (gpadc->use_dma) {
			hal_gpadc_dma_start(gpadc);
		} else {
			gpadc_fifo_data_irq_enable(gpadc->reg_base);
		}
	}

	if (gpadc->irq_need_enable)
		hal_enable_irq(gpadc->irq_num);

	if (gpadc->extern_triger)
		gpadc_ext_trig_enable(gpadc->reg_base);
	else
		gpadc_enable(gpadc->reg_base);
	return 0;
}

static inline int gpadc_stop(hal_gpadc_t *gpadc)
{
	if (gpadc->extern_triger)
		gpadc_ext_trig_disable(gpadc->reg_base);

	gpadc_disable(gpadc->reg_base);
	hal_disable_irq(gpadc->irq_num);

	if (gpadc->compare_used) {
		gpadc_channel_lowirq_enable(gpadc->reg_base, CHANNELS_NO_SELECT);
		//gpadc_channel_highirq_enable(gpadc->reg_base, CHANNELS_NO_SELECT);
	}

	if (gpadc->mode == GP_BURST_MODE) {
		gpadc_fifo_data_irq_disable(gpadc->reg_base);
		gpadc_fifo_overrun_irq_disable(gpadc->reg_base);
		gpadc_fifo_data_irq_clear(gpadc->reg_base);
		gpadc_fifo_overrun_irq_clear(gpadc->reg_base);
		gpadc_flush_fifo(gpadc->reg_base);
	}

	if (gpadc->use_dma)
		hal_gpadc_dma_stop(gpadc);

	return 0;
}

/* eager initialization or lazy initialization */
#define GPADC_UPDATE_RATE		(1u << 1)
#define GPADC_UPDATE_PORT_INIT		(1u << 2)
#define GPADC_UPDATE_PORT_EXIT		(1u << 3)
#define GPADC_UPDATE_CHANNEL_INIT	(1u << 4)
#define GPADC_UPDATE_CHANNEL_EXIT	(1u << 5)
#define GPADC_UPDATE_CHANNEL		(GPADC_UPDATE_CHANNEL_INIT | GPADC_UPDATE_CHANNEL_EXIT)
#define GPADC_UPDATE_MODE		(1u << 6)
#define GPADC_UPDATE_START		(1u << 7)
#define GPADC_UPDATE_STOP		(1u << 8)
#define GPADC_UPDATE_STATE		(GPADC_UPDATE_START | GPADC_UPDATE_STOP)
#define GPADC_UPDATE_SESPEND		(1u << 9)
#define GPADC_UPDATE_RESUME		(1u << 10)
#define GPADC_UPDATE_CLEANUP		(GPADC_UPDATE_SESPEND | GPADC_UPDATE_RESUME)
#define GPADC_UPDATE_ALL		(0xffffffff)

static inline int gpadc_config(int port, unsigned long update_flags)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	int ret = GPADC_OK;
	uint32_t chs;
	int i;

	if ((update_flags & GPADC_UPDATE_CLEANUP) == GPADC_UPDATE_CLEANUP && port == -1) {
		// TODO
		GPADC_ERR("-\n");
	}

	if (update_flags & GPADC_UPDATE_STOP) {
		gpadc_stop(gpadc);
	}

	if (update_flags & GPADC_UPDATE_CHANNEL_EXIT) {
		chs = gpadc->channel_inited & ~(gpadc->channel_used);
		for (i = 0; i < gpadc->channel_num; i++) {
			if (chs & (0x1 << i)) {
				if (gpadc_pinctrl_exit(port, i) != GPADC_OK)
					goto out;
				gpadc->channel_inited &= ~(0x1 << i);
			}
		}
	}

	if (update_flags & GPADC_UPDATE_PORT_EXIT) {
		hal_gpadc_hw_exit(gpadc);
		hal_gpadc_dma_exit(gpadc);
		if (gpadc->data_buf != NULL) {
			hal_free_align(gpadc->data_buf);
			gpadc->data_buf = NULL;
		}
		hal_gpadc_priv_exit(gpadc);
	}

	if (update_flags & GPADC_UPDATE_PORT_INIT) {
		ret = hal_gpadc_hw_init(gpadc);
		if (ret) {
			GPADC_ERR("gpadc init hw failed\n");
			goto out;
		}

		GPADC_INFO("gpadc init success\n");
	}

	if (update_flags & GPADC_UPDATE_RATE) {
		ret = gpadc_sample_rate_set(gpadc->port, gpadc->sample_rate);
		if (ret != GPADC_OK) {
			GPADC_ERR("gpadc set sample rate failed\n");
			goto out;
		}
	}

	if (update_flags & GPADC_UPDATE_CHANNEL_INIT) {
		chs = gpadc->channel_used & ~(gpadc->channel_inited);
		for (i = 0; i < gpadc->channel_num; i++) {
			if (chs & (0x1 << i)) {
				if (gpadc_pinctrl_init(port, i) != GPADC_OK)
					goto out;
				if (chs & gpadc->compare_used) {
					gpadc->irq_need_enable = true;
				}
				gpadc->channel_inited |= (0x1 << i);
			}
		}
	}

	if (update_flags & GPADC_UPDATE_MODE) {
		if (gpadc->mode == GP_BURST_MODE) {
			gpadc_burst_mode_init(gpadc);
			if (gpadc->use_dma)
				gpadc->irq_need_enable = true;
			}
		gpadc->mode_inited = gpadc->mode;
	}

	if (update_flags & GPADC_UPDATE_START) {
		ret = gpadc_start(gpadc, gpadc->changed ? true : false);
		if (ret == GPADC_OK)
			gpadc->changed = 0;
	}
out:
	return ret;
}

static inline int gpadc_config_update(int port, unsigned long update_flags)
{
	int ret = GPADC_OK;
	unsigned long flags;
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	flags = gpadc_port_lock();

#if GPADC_LAZY_INIT
	update_flags |= gpadc->update_flags;
#endif
	// check state
	if (update_flags & GPADC_UPDATE_PORT_EXIT) {
		update_flags |= GPADC_UPDATE_STOP | GPADC_UPDATE_CHANNEL_EXIT;
	}

	if (update_flags & GPADC_UPDATE_CHANNEL) {
		update_flags |= GPADC_UPDATE_MODE;
	}

	if (update_flags & (GPADC_UPDATE_MODE | GPADC_UPDATE_CHANNEL | GPADC_UPDATE_RATE)) {
		gpadc->changed = 1;
	}

#if GPADC_LAZY_INIT
	gpadc->update_flags = update_flags;
	if (!(update_flags & (GPADC_UPDATE_STATE | GPADC_UPDATE_PORT_EXIT)))
		goto out;
#endif
	gpadc_config(port, update_flags);
#if GPADC_LAZY_INIT
	gpadc->update_flags = 0;
#endif
out:
	gpadc_port_unlock(flags);
	return ret;
}


#ifdef CONFIG_ARCH_SUN55IW6
#define qwritel(v, addr)     (*((volatile unsigned long  *)(addr)) = (unsigned long)(v))
static void gpadc_enable_accuracy(uint32_t enable, uint32_t addr)
{
	// 1us for 1M
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
	qwritel(enable, addr);
}

static void gpadc_channel_sync(void)
{
	int i;
	unsigned long flags;
	hal_spinlock_t lock;
	uint32_t reg_addr[GPADC_PORT];
	uint32_t reg_val[GPADC_PORT];
	hal_gpadc_t *gpadc;

	hal_spin_lock_init(&lock);
	for (i=0; i < GPADC_PORT; i++) {
		gpadc = &hal_gpadc[i];
		if (gpadc->channel_used) {
			writel(0x0, REG(gpadc->reg_base, GP_CS_EN_REG));
			reg_val[i] = gpadc->channel_used;
			reg_addr[i] = REG(gpadc->reg_base, GP_CS_EN_REG);
		} else {
			reg_val[i] = 0;
			reg_addr[i] = gpadc_info_array[i].reg_base + GP_CS_EN_REG;
		}
	}

	hal_udelay(50);
	flags = hal_spin_lock_irqsave(&lock);
	dsb();
	gpadc_enable_accuracy(reg_val[0], reg_addr[0]);
	gpadc_enable_accuracy(reg_val[1], reg_addr[1]);
	gpadc_enable_accuracy(reg_val[2], reg_addr[2]);
	qwritel(reg_val[3], (unsigned long)reg_addr[3]);
	isb();
	hal_spin_unlock_irqrestore(&lock, flags);
	hal_spin_lock_deinit(&lock);
}
#endif

static void *g_gpadc_thread;
static int g_gpadc_thread_interval_tick = 5 * 1000;
static void gpadc_thread(void *arg)
{
	while (g_gpadc_thread) {
		hal_msleep(g_gpadc_thread_interval_tick);
		if (!g_gpadc_thread)
			break;
		gpadc_config_update(-1, GPADC_UPDATE_CLEANUP);
	}

	hal_thread_stop(NULL);
}
/* eager initialization or lazy initialization */

/* user api */
hal_gpadc_status_t hal_gpadc_register_callback(int port,
		hal_gpadc_channel_t channel, gpadc_callback_t user_callback, void *para)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	unsigned long flags;

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);
	GPADC_CH_CHK(port, channel, return GPADC_CHANNEL_ERROR);

	if (user_callback == NULL)
		return GPADC_ERROR;

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	gpadc->callback[channel] = user_callback;
	gpadc->callback_para[channel] = para;
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);

	return GPADC_OK;
}

hal_gpadc_status_t hal_gpadc_channel_init(int port, hal_gpadc_channel_t channel, bool keyadc, ...)
{
	bool multiple_enable = false;

	va_list args;
	va_start(args, keyadc);
	if (va_arg(args, int) == true) {
		multiple_enable = true;
	}
	va_end(args);

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);
	if (multiple_enable == false)
		GPADC_CH_CHK(port, channel, return GPADC_CHANNEL_ERROR);

	hal_gpadc_t *gpadc = &hal_gpadc[port];
	unsigned long flags;

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	if (multiple_enable == true) {
		if (keyadc)
			gpadc->compare_used = channel;
		else
			gpadc->channel_used = channel;
	}
	else {
		gpadc->channel_used |= 0x01 << channel;
		/* use gpadc capture key */
		if (keyadc) {
			gpadc->compare_used |= 0x01 << channel;
		}
	}
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);

	return gpadc_config_update(port, GPADC_UPDATE_CHANNEL_INIT);
}

hal_gpadc_status_t hal_gpadc_channel_exit(int port, hal_gpadc_channel_t channel, bool keyadc)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	unsigned long flags;

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);
	GPADC_CH_CHK(port, channel, return GPADC_CHANNEL_ERROR);

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	gpadc->channel_used &= ~(0x01 << channel);
	if (keyadc) {
		gpadc->compare_used &= ~(0x01 << channel);
	}
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);

	return gpadc_config_update(port, GPADC_UPDATE_CHANNEL_EXIT);
}

int hal_gpadc_init(int port)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	int init;
	unsigned long flags;

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	init = gpadc->already_init;
	gpadc->already_init++;
	if (init == 0)
		hal_gpadc_priv_init(gpadc, port);
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);
	if (init) {
		GPADC_INFO("gpadc has been inited, return ok\n");
		return GPADC_OK;
	}

	gpadc_port_lock_init();
	gpadc_threaded_callback_init();

	return gpadc_config_update(port, GPADC_UPDATE_PORT_INIT);
}

hal_gpadc_status_t hal_gpadc_deinit(int port)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	int init;
	unsigned long flags;

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	init = gpadc->already_init;
	if (gpadc->already_init > 0)
		gpadc->already_init--;
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);
	if (init != 1)
		return 0;

	return gpadc_config_update(port, GPADC_UPDATE_PORT_EXIT);
}

int hal_gpadc_config(int port, hal_gpadc_config_t* config)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);

	gpadc->mode = config->mode;
	gpadc->channel_used = config->channel_used;
	gpadc->compare_used  = config->compare_used;

	if (config->sample_rate)
		gpadc->sample_rate = config->sample_rate;

	if (config->data_num_per_ch)
		gpadc->data_num_per_ch = config->data_num_per_ch;

	if (config->use_dma)
		gpadc->use_dma = config->use_dma;


	return gpadc_config_update(port, GPADC_UPDATE_RATE | GPADC_UPDATE_CHANNEL_INIT | GPADC_UPDATE_MODE);
}

int hal_gpadc_get_config(int port, hal_gpadc_config_t* config)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	GPADC_PORT_CHK(port, -1, return GPADC_ERROR);

	config->mode = gpadc->mode;
	config->channel_used = gpadc->channel_used;
	config->compare_used = gpadc->compare_used;
	config->sample_rate = gpadc->sample_rate;
	config->data_num_per_ch = gpadc->data_num_per_ch;
	config->use_dma = gpadc->use_dma;

	return 0;
}

int hal_gpadc_fifo_init(int port, uint16_t data_num_per_ch, bool use_dma)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	gpadc->use_dma = use_dma;
	gpadc->data_num_per_ch = data_num_per_ch;
	gpadc->mode = GP_BURST_MODE;

	return gpadc_config_update(port, GPADC_UPDATE_MODE);
}

uint32_t gpadc_read_channel_data(int port, hal_gpadc_channel_t channel)
{
	int data;
	uint32_t vol_data;
	uint32_t reg_val;
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	if (gpadc->mode == GP_BURST_MODE)
		return GPADC_ERROR;

	reg_val = gpadc_get_channel_select(gpadc->reg_base);
	if (((reg_val >> channel) & 0x01) == 0)
		return GPADC_ERROR;

	data = gpadc_read_data(gpadc, channel);
	vol_data = gpadc_reg_val_to_uV(data) / 1000;
	GPADC_INFO("channel %d vol data: %u\n", channel, vol_data);

	return vol_data;
}

int hal_gpadc_fifo_read_channel_data(int port, hal_gpadc_channel_t channel, uint16_t *data_buf)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	uint32_t chs, idx, data_num;

	if (gpadc->mode != GP_BURST_MODE)
		return GPADC_ERROR;

	chs = gpadc_get_channel_select(gpadc->reg_base) & CHANNEL_SELECT_MAX;
	if (((chs >> channel) & 0x01) == 0)
		return GPADC_ERROR;

	idx = get_ch_idx(chs, channel);

	data_num = gpadc->data_num_per_ch;
	memcpy(data_buf, &gpadc->data_buf[idx * data_num], data_num * sizeof(uint16_t));

	return data_num;
}

void hal_gpadc_set_sample_rate(int port, uint32_t freq)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];

	gpadc->sample_rate = freq;

	gpadc_config_update(port, GPADC_UPDATE_RATE);
}

void hal_gpadc_start(int port)
{
	GPADC_PORT_CHK(port, -1, return);

	gpadc_config_update(port, GPADC_UPDATE_START);

#ifdef CONFIG_ARCH_SUN55IW6
	gpadc_channel_sync();
#endif
}

void hal_gpadc_stop(int port)
{
	GPADC_PORT_CHK(port, -1, return);

	gpadc_config_update(port, GPADC_UPDATE_STOP);
}

int hal_gpadc_external_triger_set(int port, uint32_t delay_ns)
{
	hal_gpadc_t *gpadc = &hal_gpadc[port];
	unsigned long flags;

#if defined(CONFIG_ARCH_SUN55IW6)
	if (port != 3)
		return -1;
#endif

	flags = hal_spin_lock_irqsave(&gpadc->lock);
	gpadc->extern_triger_delay_ns = delay_ns;
	gpadc->extern_triger = 1;
	gpadc->changed = 1;
	hal_spin_unlock_irqrestore(&gpadc->lock, flags);

	return 0;
}

int hal_gpadc_auto_cleanup(int interval_tick)
{
	if (!g_gpadc_thread) {
		g_gpadc_thread = hal_thread_create(gpadc_thread, NULL, "gpadc", 0x1000, configMAX_PRIORITIES - 1);
	}
	g_gpadc_thread_interval_tick = interval_tick;
	if (g_gpadc_thread)
		return GPADC_OK;
	else
		return GPADC_ERROR;
}
/* user api */

#ifdef CONFIG_DRIVERS_GPADC_DEBUG
int hal_gpadc_fifo_debug(int argc, const char **argv)
{
	int port, i, chn_num = 0;
	hal_gpadc_t *gpadc;
	uint32_t buf_len;
	uint32_t chs;

	if (argc < 2)
		return 0;

	port = strtol(argv[1], NULL, 0);
	gpadc = &hal_gpadc[port];

	buf_len = gpadc->dma_buf_size;
	chs = gpadc_get_channel_select(gpadc->reg_base);
	for (i = 0; i < gpadc->channel_num; i++) {
		if ((chs >> i) & 0x01) {
			chn_num++;
		}
	}

	if (gpadc->data_buf == NULL)
		return 0;

	GPADC_ERR("[%d]channel_num:%d |\n", port, chn_num++);
	for (i = 0; i < buf_len; i++) {
		GPADC_ERR("[data%d]:%d \n", i, *(gpadc->data_buf + i));
	}

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(hal_gpadc_fifo_debug, gpadc_fifo_debug, gpadc debug api)
#endif

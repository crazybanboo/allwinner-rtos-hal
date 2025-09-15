/* Copyright (c) 2019-2025 Allwinner Technology Co., Ltd. ALL rights reserved.

 * Allwinner is a trademark of Allwinner Technology Co.,Ltd., registered in
 * the the People's Republic of China and other countries.
 * All Allwinner Technology Co.,Ltd. trademarks are used with permission.

 * DISCLAIMER
 * THIRD PARTY LICENCES MAY BE REQUIRED TO IMPLEMENT THE SOLUTION/PRODUCT.
 * IF YOU NEED TO INTEGRATE THIRD PARTY'S TECHNOLOGY (SONY, DTS, DOLBY, AVS OR MPEGLA, ETC.)
 * IN ALLWINNERS'SDK OR PRODUCTS, YOU SHALL BE SOLELY RESPONSIBLE TO OBTAIN
 * ALL APPROPRIATELY REQUIRED THIRD PARTY LICENCES.
 * ALLWINNER SHALL HAVE NO WARRANTY, INDEMNITY OR OTHER OBLIGATIONS WITH RESPECT TO MATTERS
 * COVERED UNDER ANY REQUIRED THIRD PARTY LICENSE.
 * YOU ARE SOLELY RESPONSIBLE FOR YOUR USAGE OF THIRD PARTY'S TECHNOLOGY.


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


#include <sunxi_hal_lradc.h>
#include <hal_clk.h>
#include <hal_reset.h>
#include <hal_log.h>

#define CONFIG_DRIVERS_LRADC_DEBUG
#ifdef CONFIG_DRIVERS_LRADC_DEBUG
#define LRADC_INFO(fmt, arg...) hal_log_info(fmt, ##arg)
#else
#define LRADC_INFO(fmt, arg...) do {}while(0)
#endif
#define LRADC_ERR(fmt, arg...) hal_log_err(fmt, ##arg)

lradc_func_data lradc_priv;

static uint32_t base_addr = LRADC_BASE;

static uint32_t ctrl_para = FIRST_CONCERT_DLY | KEY_MODE_SELECT
				| (LRADC_HOLD_EN & LEVELB_VOL & LRADC_SAMPLE_2KHZ) | LRADC_EN;

static uint32_t irq_para0 = LRADC_ADC0_UP_EN | LRADC_ADC0_DOWN_EN | LRADC_ADC0_DATA_EN;
static uint32_t irq_para1 = LRADC_ADC1_UP_EN | LRADC_ADC1_DOWN_EN | LRADC_ADC1_DATA_EN;
static uint32_t irq_para;

static void lradc_ctrl_set(void)
{
	uint32_t reg_val = 0;

	reg_val = hal_readl(base_addr + LRADC_CTRL_REG);
	reg_val &= ~(ADC_CHAN_CLEAR);
	reg_val |= ctrl_para;
	hal_writel(reg_val, base_addr + LRADC_CTRL_REG);
}

static void lradc_ctrl_reset(void)
{
	uint32_t reg_val = 0;

	reg_val = hal_readl(base_addr + LRADC_CTRL_REG);
	reg_val &= ~ctrl_para;
	hal_writel(reg_val, base_addr + LRADC_CTRL_REG);
}

static void lradc_irq_set(void)
{
	uint32_t reg_val = 0;

	reg_val = hal_readl(base_addr + LRADC_INTC_REG);
	reg_val &= ~(irq_para0 | irq_para1);
	reg_val |= irq_para;
	hal_writel(reg_val, base_addr + LRADC_INTC_REG);
}

static void lradc_irq_reset(void)
{
	uint32_t reg_val = 0;

	reg_val = hal_readl(base_addr + LRADC_INTC_REG);
	reg_val &= ~irq_para;
	hal_writel(reg_val, base_addr + LRADC_INTC_REG);
}

static void lradc_register_callback(lradc_callback_t user_callback)
{
	lradc_priv.func = user_callback;
}

static hal_irqreturn_t lradc_irq_handler(void *priv_data)
{
	lradc_func_data *lradc_priv = priv_data;
	lradc_callback_t callback = lradc_priv->func;
	uint32_t irq_status;
	uint32_t reg_val = 0;

	irq_status = hal_readl(base_addr + LRADC_INTS_REG);

	if (irq_status & LRADC_ADC0_DATAPEND) {
		reg_val = hal_readl(base_addr + LRADC_DATA0_REG);
		if (NULL != callback)
			callback(irq_status, reg_val);
	}

	if (irq_status & LRADC_ADC1_DATAPEND) {
		reg_val = hal_readl(base_addr + LRADC_DATA1_REG);
		if (NULL != callback)
			callback(irq_status, reg_val);
	}

	hal_writel(irq_status, base_addr + LRADC_INTS_REG);

	return 0;
}

static int32_t lradc_init_irq(void)
{
	uint32_t irqn = SUNXI_IRQ_LRADC;
	if (hal_request_irq(irqn, lradc_irq_handler, "lradc", &lradc_priv) < 0) {
		return -1;
	}

	hal_enable_irq(irqn);

	return 0;
}

static int lradc_init_clk(void)
{
#if defined(CONFIG_ARCH_SUN55IW6) || defined(CONFIG_ARCH_SUN55IW3)
	int ret = 0;
	struct reset_control *reset;

	reset = hal_reset_control_get(LRADC_ERSET_TYPE, LRADC_RESET_ID);
	if (!reset) {
		LRADC_ERR("fail to get lradc rst clk!\n");
		return -1;
	}

	ret = hal_reset_control_deassert(reset);
	if (ret) {
		LRADC_ERR("fail to deassrt lradc rst clk!\n");
		return ret;
	}

	hal_clk_t clk;
	clk = hal_clock_get(LRADC_CLK_TYPE, LRADC_CLK_ID);
	if (!clk) {
		LRADC_ERR("fail to get lradc gate clk!\n");
		return -1;
	}

	ret = hal_clock_enable(clk);
	if (ret) {
		LRADC_ERR("fail to enable lradc gate clk!\n");
		return ret;
	}
#endif
	return 0;
}

static int lradc_deinit_clk(void)
{
#if defined(CONFIG_ARCH_SUN55IW6) || defined(CONFIG_ARCH_SUN55IW3)
	int ret = 0;
	struct reset_control *reset;
	hal_clk_t clk;

	clk = hal_clock_get(LRADC_CLK_TYPE, LRADC_CLK_ID);
	if (!clk) {
		LRADC_ERR("fail to get lradc gate clk!\n");
		return -1;
	}

	ret = hal_clock_disable(clk);
	if (ret) {
		LRADC_ERR("fail to disable lradc gate clk!\n");
		return -1;
	}

	reset = hal_reset_control_get(LRADC_ERSET_TYPE, LRADC_RESET_ID);
	if (!reset) {
		LRADC_ERR("fail to get lradc rst clk!\n");
		return -1;
	}

	ret = hal_reset_control_assert(reset);
	if (ret) {
		LRADC_ERR("fail to assert lradc rst clk!\n");
		return ret;
	}
#endif
	return 0;
}

hal_lradc_status_t hal_lradc_init(int chan_select)
{
	int ret;
	//sunxi_clk_init();
	ctrl_para &= ~(ADC_CHAN_CLEAR);
	irq_para = 0;
	if (chan_select == CHAN0) {
		ctrl_para |= ADC_CHAN0_SELECT;
		irq_para |= irq_para0;
	} else if (chan_select == CHAN1) {
		ctrl_para |= ADC_CHAN1_SELECT;
		irq_para |= irq_para1;
	} else {
		ctrl_para |= ADC_CHAN_ALL_SELECT;
		irq_para |= irq_para1 | irq_para0;
	}

	ret = lradc_init_clk();
	if (ret)
		LRADC_ERR("lradc init clk fail\n");
	lradc_ctrl_set();
	lradc_irq_set();
	lradc_init_irq();

	return HAL_ADC_STATUS_OK;
}

hal_lradc_status_t hal_lradc_deinit(void)
{
	int ret;

	ret = lradc_deinit_clk();
	if (ret)
		LRADC_ERR("lradc deinit clk fail\n");
	lradc_irq_reset();
	lradc_ctrl_reset();

	return HAL_ADC_STATUS_OK;
}

hal_lradc_status_t hal_lradc_register_callback(lradc_callback_t callback)
{
	lradc_register_callback(callback);

	return HAL_ADC_STATUS_OK;
}


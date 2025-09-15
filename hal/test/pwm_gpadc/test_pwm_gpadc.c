/*
 * Copyright (c) 2019-2025 Allwinner Technology Co., Ltd. ALL rights reserved.
 *
 * Allwinner is a trademark of Allwinner Technology Co.,Ltd., registered in
 * the the people's Republic of China and other countries.
 * All Allwinner Technology Co.,Ltd. trademarks are used with permission.
 *
 * DISCLAIMER
 * THIRD PARTY LICENCES MAY BE REQUIRED TO IMPLEMENT THE SOLUTION/PRODUCT.
 * IF YOU NEED TO INTEGRATE THIRD PARTY'S TECHNOLOGY (SONY, DTS, DOLBY, AVS OR MPEGLA, ETC.)
 * IN ALLWINNERS'SDK OR PRODUCTS, YOU SHALL BE SOLELY RESPONSIBLE TO OBTAIN
 * ALL APPROPRIATELY REQUIRED THIRD PARTY LICENCES.
 * ALLWINNER SHALL HAVE NO WARRANTY, INDEMNITY OR OTHER OBLIGATIONS WITH RESPECT TO MATTERS
 * COVERED UNDER ANY REQUIRED THIRD PARTY LICENSE.
 * YOU ARE SOLELY RESPONSIBLE FOR YOUR USAGE OF THIRD PARTY'S TECHNOLOGY.
 *:
 *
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
#define VERSION "v0.1.0"

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include <hal_log.h>
#include <hal_cmd.h>
#include <hal_mem.h>
#include <sunxi_hal_pwm_ng.h>
#include <sunxi_hal_htimer.h>
#include <sunxi_hal_gpadc_ng.h>
#include <hal_time.h>

struct gpadc_test_para_t {
	uint32_t port;
	int channel;
	uint16_t *data_buf;
	uint32_t delay_ns;
	hal_gpadc_config_t cfg;
};

extern int amp_printf(const char *fmt, ...);

static int sunxi_gpadc_callback(void *param)
{
	struct gpadc_test_para_t *gpadc_para = (struct gpadc_test_para_t*) param;
	int i;
	int len;

	len = hal_gpadc_fifo_read_channel_data(gpadc_para->port, gpadc_para->channel, gpadc_para->data_buf);

	amp_printf("%s port %d channel %d :\n",
			gpadc_para->cfg.use_dma ? "[dma]" : "[fifo]", 3,
			0);
	for (i = 0; i < len; i++)
		amp_printf("[%d]%u \n", i, *(gpadc_para->data_buf + i));
	amp_printf("\n");

	return 0;
}

int sunxi_triger_gpadc_test(int argc, char **argv)
{
	struct pwm_config *pwm_cfg;
	struct gpadc_test_para_t* gpadc_para;
	int ret;
	int pwm_port, pwm_channel;

	pwm_cfg = hal_malloc(sizeof(struct pwm_config));

	pwm_port = 1;
	pwm_channel = 0;
	pwm_cfg->duty_ns = 1666;
	pwm_cfg->period_ns = 3332;
	pwm_cfg->polarity = PWM_POLARITY_NORMAL;
	pwm_cfg->pulse_num = 9;
	pwm_cfg->output_mode = PWM_MODE_INTERLEAVED;
	pwm_cfg->group = 0;
	pwm_cfg->restart = 0;
	hal_pwm_init(pwm_port);

	gpadc_para = hal_malloc(sizeof(struct gpadc_test_para_t));
	memset(gpadc_para, 0, sizeof(struct gpadc_test_para_t));

	gpadc_para->port = 3;
	gpadc_para->channel = 0;
	gpadc_para->delay_ns = 168000;		//168us
	gpadc_para->cfg.channel_used = GP_CH0_SELECT;
	gpadc_para->cfg.mode = GP_BURST_MODE;
	gpadc_para->cfg.data_len = 1200;
	gpadc_para->cfg.use_dma = true;
	gpadc_para->cfg.sample_rate = 2000000;

	if (argc >= 2)
		gpadc_para->cfg.data_len = strtol(argv[1], NULL, 0);
	if (argc >= 3)
		gpadc_para->cfg.sample_rate = strtol(argv[2], NULL, 0);
	if (argc >= 4)
		gpadc_para->delay_ns = strtol(argv[3], NULL, 0) * 1000;

	gpadc_para->data_buf = hal_malloc(sizeof(uint16_t) * gpadc_para->cfg.data_len);

	ret = hal_gpadc_init(gpadc_para->port);
	if (ret) {
		hal_log_err("[gpadc%d] init failed!\n" , gpadc_para->port);
		return -1;
	}

	hal_gpadc_config(gpadc_para->port, &gpadc_para->cfg);

	/* register an callback function for dma */
	hal_gpadc_register_callback(gpadc_para->port, gpadc_para->channel, sunxi_gpadc_callback, gpadc_para);

	hal_gpadc_external_triger_set(gpadc_para->port, gpadc_para->delay_ns);

	hal_gpadc_start(gpadc_para->port);

	hal_pwm_triger_gpadc_enable(pwm_port, pwm_channel);

	hal_pwm_control(pwm_port, pwm_channel, pwm_cfg);

	hal_msleep(3000);

	hal_pwm_release(pwm_port, pwm_channel, pwm_cfg);
	hal_pwm_deinit(pwm_port);
	hal_gpadc_deinit(gpadc_para->port);
	hal_free(gpadc_para.data_buf);
	hal_free(pwm_cfg);

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(sunxi_triger_gpadc_test, hal_gpadc_triger, gpadc hal APIs tests)

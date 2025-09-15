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
*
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
#define VERSION "v0.2.5"

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include <hal_mem.h>
#include <hal_sem.h>
#include <hal_log.h>
#include <hal_cache.h>
#include <hal_cmd.h>
#include <hal_timer.h>
#include <sunxi_hal_gpadc_ng.h>
#include <sunxi_hal_htimer.h>

#define CHECK_VERSION_GT(v_str, cmp_str) \
    ( ({ \
        int v_maj, v_min, v_pat, cmp_maj, cmp_min, cmp_pat; \
        sscanf(v_str, "v%d.%d.%d", &v_maj, &v_min, &v_pat); \
        sscanf(cmp_str, "v%d.%d.%d", &cmp_maj, &cmp_min, &cmp_pat); \
        int result = ((v_maj > cmp_maj) || ((v_maj == cmp_maj) && (v_min > cmp_min)) || \
                      ((v_maj == cmp_maj) && (v_min == cmp_min) && (v_pat > cmp_pat))); \
        result; \
    }) )

struct gpadc_test_para_t {
	uint32_t port;
	int channel;
	uint32_t samp_rate;
	uint32_t period_us;
	uint32_t data_len;
	uint16_t *data_buf;
	int timer;
	bool use_dma;
};

extern int amp_printf(const char *fmt, ...);
extern int GPADC_CHANNEL_MAX[GPADC_PORT];

#define BUF_LEN 4
#define FIFO_BUF_LEN 1500
int channel = -1;

int sunxi_gpadc_irq_callback(uint32_t dada_type, uint32_t data)
{
	int vol_data;
	data = ((VOL_RANGE / 4096) * data);
	vol_data = data / 1000;
	printf("channel %d vol data: %d\n", channel, vol_data);

	return 0;
}

int sunxi_gpadc_test(int argc, char **argv)
{
	int ret = -1;
	uint32_t vol_data;
	uint32_t port;
	int count = 1;
	int delay = 0;

	printf("Run gpadc test\n");

	if (argc < 3)
	{
		hal_log_err("usage: hal_gpadc_ng [port] [channel]\n");
		return -1;
	}

	port = strtol(argv[1], NULL, 0);
	ret = hal_gpadc_init(port);
	if (ret) {
		hal_log_err("gpadc init failed!\n");
		return -1;
	}

	channel = strtol(argv[2], NULL, 0);

	if (channel < 0 || channel > CHANNEL_NUM)
	{
		hal_log_err("channel %d is wrong, must between 0 and %d\n", channel, CHANNEL_NUM);
		return -1;
	}

	if(argv[3])
	{
		count = strtol(argv[3], NULL, 0);
		if(count <=0) {
			hal_log_err("count param error, used defaule value\n");
			count = 1;
		}
	}

	if(argv[4])
	{
		delay = strtol(argv[4], NULL, 0);
		if(delay <=0) {
			hal_log_err("delay param error, used defaule value\n");
			delay = 1000;
		}
	}
	printf("[%s][%d]: port %d, channel %d, count %d, delay %d\n"
		, __func__, __LINE__, port, channel, count, delay);

	hal_gpadc_channel_init(port, channel, 0);
	hal_gpadc_start(port);

	while(count > 0) {
		vol_data = gpadc_read_channel_data(port, channel);
		printf("GPADC[%d]:channel %d vol data is %u\n", port, channel, vol_data);

		count--;
		hal_udelay(delay);
	}

	hal_gpadc_channel_exit(port, channel, 0);
	hal_gpadc_deinit(port);

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(sunxi_gpadc_test, hal_gpadc_ng, gpadc hal APIs tests)

static void sunxi_test_timer_cb(void *param)
{
	struct gpadc_test_para_t* gpadc_para =(struct gpadc_test_para_t*) param;

	hal_gpadc_start(gpadc_para->port);
}

static int sunxi_gpadc_irq_callback_for_channel(void *param)
{
	struct gpadc_test_para_t *gpadc_para = (struct gpadc_test_para_t*) param;
	int i;
	int len;

	hal_gpadc_stop(gpadc_para->port);

	len = hal_gpadc_fifo_read_channel_data(gpadc_para->port,
			gpadc_para->channel, gpadc_para->data_buf);

	amp_printf("%s port %d channel %d :\n",
			gpadc_para->use_dma ? "[dma]" : "[fifo]", gpadc_para->port,
			gpadc_para->channel);
	for (i = 0; i < len; i++)
		amp_printf("[%d]%u \n", i, *(gpadc_para->data_buf + i));
	amp_printf("\n");

	return 0;
}

int sunxi_gpadc_burst_test(int argc, char **argv)
{
	int ret = -1;
	struct gpadc_test_para_t gpadc_para;

	printf("Run gpadc test with burst mode\n");

	gpadc_para.period_us = 0;
	gpadc_para.timer = HAL_HRTIMER8;
	gpadc_para.data_len = 1400;
	gpadc_para.samp_rate = DEFAULT_SR; 	//1M sample rate
	gpadc_para.use_dma = true;

	if (argc < 3) {
		hal_log_err(
				"usage: hal_gpadc_ng_burst [port] [channel] [data_len] [use_dma] [sample_rate] [period_us]\n");
		return -1;
	}

	gpadc_para.port = strtol(argv[1], NULL, 0);
	gpadc_para.channel = strtol(argv[2], NULL, 0);
	if (gpadc_para.channel < 0 || gpadc_para.channel > CHANNEL_NUM) {
		hal_log_err("channel %d is wrong, must between 0 and %d\n", channel,
				CHANNEL_NUM);
		return -1;
	}

	if (argc >= 4)
		gpadc_para.data_len = strtol(argv[3], NULL, 0);

	if (argc >= 5)
		gpadc_para.use_dma = strtol(argv[4], NULL, 0);

	if (argc >= 6)
		gpadc_para.samp_rate = strtol(argv[5], NULL, 0);

	if (argc >= 7)
		gpadc_para.period_us = strtol(argv[6], NULL, 0);

	gpadc_para.data_buf = hal_malloc(sizeof(uint16_t) * gpadc_para.data_len);

	/* hardware init and set package length */
	ret = hal_gpadc_init(gpadc_para.port);
	if (ret) {
		hal_log_err("gpadc init failed!\n");
		return -1;
	}

	ret = hal_gpadc_fifo_init(gpadc_para.port, gpadc_para.data_len,
			gpadc_para.use_dma);
	if (ret) {
		hal_log_err("dma init failed!\n");
		return -1;
	}

	printf("[%s][%d]: port %d, channel %d\n", __func__, __LINE__,
			gpadc_para.port, gpadc_para.channel);

	/* set sample rate of the port */
	hal_gpadc_set_sample_rate(gpadc_para.port, gpadc_para.samp_rate);

	hal_gpadc_channel_init(gpadc_para.port, gpadc_para.channel, 0);

	/* register an callback function for dma */
	hal_gpadc_register_callback(gpadc_para.port, gpadc_para.channel,
			sunxi_gpadc_irq_callback_for_channel, &gpadc_para);

	if (gpadc_para.period_us > 0) {
		hal_htimer_base_init(gpadc_para.timer);
		hal_htimer_init(gpadc_para.timer);
		hal_htimer_set_periodic(gpadc_para.timer, gpadc_para.period_us,
				sunxi_test_timer_cb, &gpadc_para);

		hal_gpadc_start(gpadc_para.port);
	} else {
		hal_gpadc_start(gpadc_para.port);

		hal_msleep(1000);
		hal_gpadc_deinit(gpadc_para.port);
	}

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(sunxi_gpadc_burst_test, hal_gpadc_ng_burst, gpadc burst with callback tests)

static void sunxi_gpadc_timing_test_cb(void *param)
{
	struct gpadc_test_para_t* gpadc_para =(struct gpadc_test_para_t*) param;
	int i,len;

	len = hal_gpadc_fifo_read_channel_data(gpadc_para->port, gpadc_para->channel, gpadc_para->data_buf);
	for(i=0;i<len;i++)
	amp_printf("[%d]%u \n", i, *(gpadc_para->data_buf+i));
	amp_printf("\n");
}

int sunxi_gpadc_timing_fifo_test(int argc, char **argv)
{
	int ret = -1;
	struct gpadc_test_para_t gpadc_para;

	printf("Run gpadc test with burst mode\n");

	gpadc_para.period_us = 0;
	gpadc_para.timer = HAL_HRTIMER10;
	gpadc_para.data_len = FIFO_BUF_LEN;
	gpadc_para.samp_rate = DEFAULT_SR; 	//1M sample rate
	gpadc_para.use_dma = true;

	if (argc < 3) {
		hal_log_err(
				"usage: hal_gpadc_ng_timing [port] [channel] [data_len] [use_dma] [sample_rate] [period_us]\n");
		return -1;
	}

	gpadc_para.port = strtol(argv[1], NULL, 0);
	gpadc_para.channel = strtol(argv[2], NULL, 0);
	if (gpadc_para.channel < 0 || gpadc_para.channel > CHANNEL_NUM) {
		hal_log_err("channel %d is wrong, must between 0 and %d\n", channel,
				CHANNEL_NUM);
		return -1;
	}

	if (argc >= 4)
		gpadc_para.data_len = strtol(argv[3], NULL, 0);

	if (argc >= 5)
		gpadc_para.use_dma = strtol(argv[4], NULL, 0);

	if (argc >= 6)
		gpadc_para.samp_rate = strtol(argv[5], NULL, 0);

	if (argc >= 7)
		gpadc_para.period_us = strtol(argv[6], NULL, 0);

	gpadc_para.data_buf = hal_malloc(sizeof(uint16_t) * gpadc_para.data_len);

	/* hardware init and set package length */
	ret = hal_gpadc_init(gpadc_para.port);
	if (ret) {
		hal_log_err("gpadc init failed!\n");
		return -1;
	}

	ret = hal_gpadc_fifo_init(gpadc_para.port, gpadc_para.data_len,
			gpadc_para.use_dma);
	if (ret) {
		hal_log_err("dma init failed!\n");
		return -1;
	}

	printf("[%s][%d]: port %d, channel %d\n", __func__, __LINE__,
			gpadc_para.port, gpadc_para.channel);

	/* set sample rate of the port */
	hal_gpadc_set_sample_rate(gpadc_para.port, gpadc_para.samp_rate);

	hal_gpadc_channel_init(gpadc_para.port, gpadc_para.channel, 0);

	if (gpadc_para.period_us > 0) {
		hal_htimer_base_init(gpadc_para.timer);
		hal_htimer_init(gpadc_para.timer);
		hal_htimer_set_periodic(gpadc_para.timer, gpadc_para.period_us,
				sunxi_gpadc_timing_test_cb, &gpadc_para);
	}

	hal_gpadc_start(gpadc_para.port);

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(sunxi_gpadc_timing_fifo_test, hal_gpadc_ng_timing, gpadc burst APIs tests)

void gpadc_test_thread(void *param)
{
	int port = *((int*)param);
	hal_gpadc_config_t* gpadc_config;
	static int vol_data[CHANNEL_MAX_NUM];
	int i, j;

	gpadc_config = hal_malloc(sizeof(hal_gpadc_config_t));
	memset(gpadc_config, 0 ,sizeof(hal_gpadc_config_t));

	while(1) {
		if (port < GPADC_PORT)
			i = port;
		else
			i = 0;

		for (; i < GPADC_PORT; i++) {
			printf(" |port-%d| ", i);

			hal_gpadc_get_config(i, gpadc_config);

			for (j = 0; j < GPADC_CHANNEL_MAX[i]; j++) {
					if ((gpadc_config->channel_used >> j) & 0x01) {
						vol_data[j] = gpadc_read_channel_data(i,j);
						printf("%4d|", vol_data[j]);
					}
			}

			if(port != 0xff)
				break;
		}

		printf("\n");

		hal_msleep(10);
	}

	if (port == 0xff) {
		for (i = 0; i < GPADC_PORT; i++)
			hal_gpadc_deinit(i);
	}
	else {
		hal_gpadc_deinit(port);
	}
	hal_thread_stop(NULL);
}

int sunxi_gpadc_all_test(int argc, char **argv)
{
	hal_gpadc_config_t* gpadc_config;
	int opt;
	int gpadc_all_flag = 0;
	int port = 0xff;
	int i;

	gpadc_config = hal_malloc(sizeof(hal_gpadc_config_t));
	memset(gpadc_config, 0 ,sizeof(hal_gpadc_config_t));

	while ((opt = getopt(argc, argv, "ap:c:")) != -1) {
        switch (opt) {
            case 'a':
				gpadc_all_flag = true;
				port = 0xff;
                break;
            case 'p':
				if (gpadc_all_flag) {
					hal_log_err("Error: You must specify either -a or -p option.\n");
					return -1;
				}
				gpadc_all_flag = false;
				port = atoi(optarg);
                break;
			case 'c':
				gpadc_config->channel_used = strtol(optarg, NULL, 0);
				break;
            default:
err_input:
				hal_log_err("Usage: hal_gpadc_test [-a] open all port\n");
				hal_log_err("		[-p][port_num] open GPADC port\n");
				hal_log_err("		[-c][channel_used_bit] enable channel by bit \n");
				hal_log_err("eg: hal_gpadc_test -p 0 -c 0x0ff\n");
                return -1;
        }
    }

	if (optind == 1 || (!gpadc_all_flag && port == 0xff))
		goto err_input;

	/* 	This "channel_used" parameter is set using with bit and enabled at the same time.
	 *	gpadc_config->channel_used = (GP_CH0_SELECT | GP_CH1_SELECT | GP_CH2_SELECT
	 *				| GP_CH3_SELECT | GP_CH4_SELECT | GP_CH5_SELECT | GP_CH6_SELECT
	 *				|GP_CH7_SELECT |GP_CH8_SELECT |GP_CH9_SELECT);
	 */
	if ((gpadc_all_flag) || (gpadc_config->channel_used == 0))
		gpadc_config->channel_used = CHANNEL_SELECT_MAX;

	gpadc_config->mode = GP_CONTINUOUS_MODE;
	gpadc_config->sample_rate = 1000000;

	if (gpadc_all_flag) {
		for (i = 0; i < GPADC_PORT; i++) {
			hal_gpadc_init(i);
			hal_gpadc_config(i, gpadc_config);
			hal_gpadc_start(i);
		}
	} else {
			hal_gpadc_init(port);
			hal_gpadc_set_sample_rate(port, gpadc_config->sample_rate);

			hal_gpadc_channel_init(port, gpadc_config->channel_used, 0, 1);
	/*
	 * The original interface is compatible with the new method of use.
	 * The function is equivalent to the following code writing, but it is more efficient.
	 *	for (j = 0; j < CHANNEL_MAX_NUM; j++) {
	 *		if ((gpadc_config->channel_used << j) & 0x01)
	 *			hal_gpadc_channel_init(i, j, 0);
	 *	}
	 */
			hal_gpadc_start(port);
	}

	/* create a thread for read data */
	char thread_name[64];
	if (gpadc_all_flag)
		sprintf(thread_name, "gpadc_test_thread_%s", "all");
	else
		sprintf(thread_name, "gpadc_test_thread_%d", port);

	void *thread;
	thread = hal_thread_create(gpadc_test_thread, &port, thread_name, 8 * 1024, HAL_THREAD_PRIORITY_MIDDLE);
	if (thread != NULL)
		hal_thread_start(thread);

	hal_free(gpadc_config);

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(sunxi_gpadc_all_test, hal_gpadc_test, gpadc hal all channel tests)
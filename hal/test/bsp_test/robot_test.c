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
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "interrupt.h"
#include <hal_thread.h>
#include <portmacro.h>
#include "FreeRTOS.h"
#include "task.h"
#include "hal_status.h"
#include "md5.h"
#include <sunxi_hal_twi.h>
#include <hal_uart.h>
#include <hal_cmd.h>
#include <hal_time.h>
#include <hal_mem.h>
#include <sunxi_hal_htimer.h>
#include <sunxi_hal_spi.h>
#include <sunxi_hal_pwm_ng.h>
#include <sunxi_hal_gpadc_ng.h>
#include <sunxi_hal_common.h>
#include <openamp/sunxi_helper/rpmsg_master.h>
#include "hal_log.h"
#include "robot_test.h"

extern int amp_printf(const char *fmt, ...);

static robot_status_t robot_status;

/************************** FUNCTION PUBLIC *********************************/
static void dump_msg(char *buf, int size)
{
	for (int i = 0; i < size; i++) {
		if (i % 8 == 0)
			test_log("\n");

		test_log("[%d] 0x%d  ", i, buf[i]);
	}
}

/********************* Find the greatest common divisor *********************/
static int math_gcd(int a, int b)
{
	return b == 0 ? a : math_gcd(b, a % b);
}

/************************** Find the least common multiple ******************/
int math_lcm(int a, int b)
{
	return a * b / math_gcd(a, b);
}

/******************************** TIMER *************************************/
static void robot_htimer_init(int id)
{
	hal_htimer_base_init(id);
	hal_htimer_init(id);
}

static void robot_htimer_deinit(int id)
{
	hal_htimer_deinit(id);
	hal_htimer_base_deinit(id);
}

/******************************** TWI TEST ***********************************/
#ifdef ROBOT_TEST_TWI

/****************** twi port Num******************/
#define TWI_TEST_PORT0		0
#define TWI_TEST_PORT1		1
#define TWI_TEST_PORT2		2
#define TWI_TEST_PORT_NUM	3

char twi_thraed_name_table[TWI_TEST_PORT_NUM][64] = {
#ifdef TWI_TEST_PORT0
	"robot_twi0_thread",
#endif
#ifdef TWI_TEST_PORT1
	"robot_twi1_thread",
#endif
#ifdef TWI_TEST_PORT2
	"robot_twi6_thread",
#endif
		};

thread_create_para_t twi_thread_cfg[TWI_TEST_PORT_NUM] = {
	/*			[name]					[handle]		[priority]		*/
#ifdef TWI_TEST_PORT0
	{ (char*) &twi_thraed_name_table[0],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef TWI_TEST_PORT1
	{ (char*) &twi_thraed_name_table[1],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef TWI_TEST_PORT2
	{ (char*) &twi_thraed_name_table[2],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
		};

static char robot_test_slave_addr[8] = { 0x50, 0x51, 0x52, 0x53, 0x54, 0x55,
		0x56, 0x57 };


/******************************** twi test default *****************************
 *  Port 0: Charger_IC  |100kHz   |Use as a charging device
			|Write and Read write 2 bytes of data 10 times every 50ms
 *  Port 1: HALL_IC     |200Khz   |Use as a hall sensors
			|Write and Read 2byte data to the 2 different addresses once every 20ms
 *  Port 6: LED_IC      |200Khz   |Use as a LED tape lights
			|Write and Read data of different lengths 3 times every 20ms (24/24/2)
*******************************************************************************/
static robot_twi_test_config_t robot_twi_test_cfg_default[TWI_TEST_PORT_NUM] = {
#ifdef TWI_TEST_PORT0
	{	/*port 0*/	/*num 1*/
		.cfg = {	.port = 0,
					.addr = 0x50,
					.freq = TWI_FREQUENCY_100K,
					.mode = TWI_DRV_XFER,
		},
		.xfer = {	.data_addr = 0x10,
					.tx_len = 40,
					.rx_len = 40,
					.rx_buf = NULL,
					.tx_buf = NULL,
		},
		.tpara = {	.timer = HAL_HRTIMER8,
					.period_ms = 200,
					.cycle = 10,
					.addr_chg_num = 0,
		},
	},
#endif
#ifdef TWI_TEST_PORT1
	{	/*port 1*/	/*num 2*/
		.cfg = {	.port = 1,
					.addr = 0x50,
					.freq = TWI_FREQUENCY_200K,
					.mode = TWI_DRV_XFER,
		},
		.xfer = {	.data_addr = 0x10,
					.tx_len = 40,
					.rx_len = 40,
					.rx_buf = NULL,
					.tx_buf = NULL,
		},
		.tpara = {	.timer = HAL_HRTIMER10,
					.period_ms = 10,
					.cycle = 1,
					.addr_chg_num = 0,
		},
	},
#endif
#ifdef TWI_TEST_PORT2
	{	/*port 6*/ /*num 3*/
		.cfg = {	.port = 6,
					.addr = 0x50,
					.freq = TWI_FREQUENCY_200K,
					.mode = ENGINE_XFER,
		},
		.xfer = {	.data_addr = 0x10,
					.tx_len = 50,
					.rx_len = 50,
					.rx_buf = NULL,
					.tx_buf = NULL,
		},
		.tpara = {	.timer = HAL_HRTIMER13,
					.period_ms = 10,
					.cycle = 1,
					.addr_chg_num = 1,
		},
	},
#endif
};

/******************************************************************************/
static int robot_twi_rwcheck(robot_twi_test_config_t *config)
{
	int ret = 0;
	int i;

	for (i = 0; i < config->xfer.tx_len; i++) {
		config->xfer.tx_buf[i]++;
		config->xfer.tx_buf[i] = config->xfer.tx_buf[i] % 256;
	}

	ret = hal_twi_write(config->cfg.port, config->xfer.data_addr,
			config->xfer.tx_buf, config->xfer.tx_len);
	if (ret) {
		test_err("[twi][%s][%d]: twi%d write error\n", __func__, __LINE__,
				config->cfg.port);
		return -1;
	}

	ret = hal_twi_read(config->cfg.port, config->xfer.data_addr,
			config->xfer.rx_buf, config->xfer.rx_len);
	if (ret) {
		test_err("[twi][%s][%d]: twi%d read error\n", __func__, __LINE__,
				config->cfg.port);
		return -1;
	}

	if (memcmp(config->xfer.rx_buf, config->xfer.tx_buf, config->xfer.tx_len)) {
		test_err("[%s][%d]: twi%d read data error!!\n ", __func__, __LINE__,
				config->cfg.port);
		test_log("tx_msg:\n");
		dump_msg(config->xfer.tx_buf, config->xfer.tx_len);
		test_log("rx_msg:\n");
		dump_msg(config->xfer.rx_buf, config->xfer.rx_len);
		ret = -1;
	} else {
		ret = 0;
	}

	return ret;
}

static uint64_t twi_timediff;

static void robot_test_twi_thread(void *param)
{
	robot_twi_test_config_t *config = (robot_twi_test_config_t*) param;

	int i, j;
	int ret = 0;
	char *w_data = NULL;
	char *r_data = NULL;
	uint64_t transfer_count = 0;
	uint64_t time_tmp1, time_tmp2;

	w_data = hal_malloc(config->xfer.tx_len);
	r_data = hal_malloc(config->xfer.rx_len);

	if ((w_data != NULL) && (r_data != NULL)) {
		config->xfer.tx_buf = w_data;
		config->xfer.rx_buf = r_data;
	} else {
		test_err("memory error!");
	}

	while (1) {
		if (hal_sem_timedwait(config->tpara.timer_sem,
				pdMS_TO_TICKS(config->tpara.period_ms * 10)) == HAL_OK) {
			time_tmp1 = hal_get_timestamp();

			for (i = 0; i < config->tpara.cycle; i++) {
				if (config->tpara.addr_chg_num != 0) {
					for (j = 0; j < config->tpara.addr_chg_num + 1; j++) {
						hal_twi_control(config->cfg.port, I2C_SLAVE,
								&robot_test_slave_addr[j % 8]);
						ret = robot_twi_rwcheck(config);
					}
				} else {
					ret = robot_twi_rwcheck(config);
				}
			}

			if (ret == 0) {
				if (transfer_count++ % 10000 == 0) {
					test_log("[twi%d] test successful:%lld \n",
							config->cfg.port, transfer_count);
				}
			} else {
				test_err("[twi%d] transfer fail:%lld \n", config->cfg.port,
						transfer_count);
				test_err("tx_msg:\n");
				test_err(w_data, config->xfer.tx_len);
				test_err("rx_msg:\n");
				test_err(r_data, config->xfer.rx_len);
				break;
			}
			time_tmp2 = hal_get_timestamp();
			twi_timediff = time_tmp2 - time_tmp1;
		} else {
			test_err("[twi%d]time out in %lld \n", config->cfg.port,
					transfer_count);
			test_err("[twi%d]irq_cnt:%d\n", config->cfg.port,
					config->tpara.irq_cnt);
			break;
		}

		if (robot_status.twi_flag)
			break;
	}
	hal_free(w_data);
	hal_free(r_data);
	hal_htimer_stop(config->tpara.timer);
	robot_htimer_deinit(config->tpara.timer);
	hal_sem_delete(config->tpara.timer_sem);
	hal_thread_stop(NULL);
}

static int robot_twi_init(void)
{
	robot_twi_config_t config;
	int i;
	int ret = 0;

	for (i = 0; i < TWI_TEST_PORT_NUM; i++) {
		config = robot_twi_test_cfg_default[i].cfg;

		ret = hal_twi_init(config.port, config.freq);

		hal_twi_control(config.port, I2C_SLAVE, &config.addr);
	}

	return ret;
}

static void robot_twi_timer_cb(void *param)
{
	int index = ((int) param);
	robot_twi_test_cfg_default[index].tpara.irq_cnt++;
	hal_sem_post(robot_twi_test_cfg_default[index].tpara.timer_sem);
}

static int robot_twi_test(int argc, const char **argv)
{
	int i;
	int ret = 0;

	ret = robot_twi_init();
	if (ret != 0) {
		test_err("robot_test twi init fail!!\n");
		return ret;
	}

	for (i = 0; i < TWI_TEST_PORT_NUM; i++) {
		robot_twi_test_cfg_default[i].tpara.timer_sem = hal_sem_create(0);

		if (robot_twi_test_cfg_default[i].tpara.timer_sem == NULL) {
			ret = -1;
			test_err("robot semphore create fail!!\n");
			return ret;
		}

		twi_thread_cfg[i].handle = hal_thread_create(robot_test_twi_thread,
				(void*) &robot_twi_test_cfg_default[i],
				(twi_thread_cfg[i].name), 8 * 1024, twi_thread_cfg[i].priority);

		if (twi_thread_cfg[i].handle != NULL)
			hal_thread_start(twi_thread_cfg[i].handle);
		else
			return -1;

		robot_htimer_init(robot_twi_test_cfg_default[i].tpara.timer);

		hal_htimer_set_periodic(robot_twi_test_cfg_default[i].tpara.timer,
				1000 * robot_twi_test_cfg_default[i].tpara.period_ms,
				robot_twi_timer_cb, (void*) i);
	}
	robot_status.twi_flag = 0;
	return ret;
}

FINSH_FUNCTION_EXPORT_CMD(robot_twi_test, robot_twi_test, robot twi 0 1 6 tests)
#endif

/******************** SPI TEST **********************/
#ifdef ROBOT_TEST_SPI

/****************** SPI port Num******************/
#define SPI_TEST_PORT0		0
#define SPI_TEST_PORT_NUM	1

/*************************************************************************
*	SPI3: master mode, frequency is 10M, CPOL = 0, CPHA = 0,
*	HAL_SPI_CS_AUTO: cs signal is automatically pulled before and after sending data
*	The packet length is 24 bytes and the read/write address is 0xAA
*	Use timer14 to set the period of transmission, the period is 20ms
			(including one read, one write, and the interval between 10ms)
**************************************************************************/
robot_spi_config_t robot_spi_test_cfg_default = {
#ifdef SPI_TEST_PORT0
	.port = 3,
	.cs_polarity = 0,
	.cfg = {
		.clock_frequency = 10000000,
		.mode = SPI_MODE_0,
		.bus_mode = HAL_SPI_BUS_MASTER,
		.cs_mode = HAL_SPI_CS_AUTO,
	},
	.xfer = {
		.data_addr = 0xAA,
		.tx_len = 24,
		.rx_len = 24,
	},
	.tpara = {
		.timer = HAL_HRTIMER14,
		.timer_sem = NULL,
		.period_ms = 20,
		.irq_cnt = 0,
	},
	.rwcheck_cnt = 0,
#endif
};

char spi_thraed_name_table[SPI_TEST_PORT_NUM][64] = {
#ifdef SPI_TEST_PORT0
	"robot_spi3_thread",
#endif
};

thread_create_para_t spi_thread_cfg[SPI_TEST_PORT_NUM] = {
	/*			[name]					[handle]		[priority]		*/
#ifdef SPI_TEST_PORT0
	{ (char*) &spi_thraed_name_table[0],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
};

static int robot_spi_rwcheck(robot_spi_config_t *config)
{
	int ret, i;
	hal_spi_master_transfer_t tr[2];
	/* head_buf for linux slave test */
	char head_buf[SPI_TEST_PORT0_HEAD_LEN];

	memset(tr, 0, sizeof(tr));
	/* clear and create data */
	memset(config->xfer.tx_buf, 0, config->xfer.tx_len);
	memset(config->xfer.rx_buf, 0, config->xfer.rx_len);
	for (i = 0; i < config->xfer.tx_len; i++) {
		config->xfer.tx_buf[i] = (i + config->rwcheck_cnt) % 256;
	}

	/* write 3 times just for linux slave test*/
	/* 1 times create head and send */
	head_buf[OP_MASK] = SUNXI_OP_WRITE;
	head_buf[BITS_MASK] = SPI_NBITS_SINGLE;
	head_buf[ADDR_MASK_0] = (config->xfer.data_addr >> 8) & 0xff;
	head_buf[ADDR_MASK_1] = config->xfer.data_addr & 0xff;
	head_buf[LEN_MASK_0] = (config->xfer.tx_len >> 8) & 0xff;
	head_buf[LEN_MASK_1] = config->xfer.tx_len & 0xff;
	tr[0].tx_buf = (uint8_t*) head_buf;
	tr[0].tx_nbits = SPI_NBITS_SINGLE;
	tr[0].tx_len = sizeof(head_buf);
	tr[0].tx_single_len = sizeof(head_buf);
	tr[0].rx_buf = NULL;
	tr[0].rx_nbits = 0;
	tr[0].rx_len = 0;
	hal_spi_xfer(config->port, &tr[0], 1);
	hal_usleep(5000);
	/* 2 times create data and send */
	tr[0].tx_buf = (uint8_t*) config->xfer.tx_buf;
	tr[0].tx_nbits = SPI_NBITS_SINGLE;
	tr[0].tx_len = config->xfer.tx_len;
	tr[0].tx_single_len = config->xfer.tx_len;
	tr[0].rx_buf = NULL;
	tr[0].rx_nbits = 0;
	tr[0].rx_len = 0;
	hal_spi_xfer(config->port, &tr[0], 1);
	/* give some time to slave */
	hal_usleep(5000);
	/* 3 times create head and send */
	head_buf[OP_MASK] = SUNXI_OP_READ;
	head_buf[BITS_MASK] = SPI_NBITS_SINGLE;
	head_buf[ADDR_MASK_0] = (config->xfer.data_addr >> 8) & 0xff;
	head_buf[ADDR_MASK_1] = config->xfer.data_addr & 0xff;
	head_buf[LEN_MASK_0] = (config->xfer.rx_len >> 8) & 0xff;
	head_buf[LEN_MASK_1] = config->xfer.rx_len & 0xff;
	tr[0].tx_buf = (uint8_t*) head_buf;
	tr[0].tx_nbits = SPI_NBITS_SINGLE;
	tr[0].tx_len = sizeof(head_buf);
	tr[0].tx_single_len = sizeof(head_buf);
	tr[0].rx_buf = NULL;
	tr[0].rx_nbits = 0;
	tr[0].rx_len = 0;
	hal_spi_xfer(config->port, &tr[0], 1);
	hal_usleep(5000);
	/* read data */
	tr[1].tx_buf = NULL;
	tr[1].tx_nbits = 0;
	tr[1].tx_len = 0;
	tr[1].tx_single_len = 0;
	tr[1].rx_buf = (uint8_t*) config->xfer.rx_buf;
	tr[1].rx_nbits = config->xfer.rx_len;
	tr[1].rx_len = config->xfer.rx_len;
	hal_spi_xfer(config->port, &tr[1], 1);
	/* check data */
	if (memcmp(config->xfer.tx_buf, config->xfer.rx_buf, config->xfer.tx_len)) {
		ret = -1;
	} else
		ret = 0;

	return ret;
}

void robot_spi_test_thread(void *param)
{
	robot_spi_config_t *config = (robot_spi_config_t*) param;
	int i;

	config->xfer.tx_buf = hal_malloc(config->xfer.tx_len);
	config->xfer.rx_buf = hal_malloc(config->xfer.rx_len);

	while (1) {
		if (hal_sem_timedwait(config->tpara.timer_sem,
				pdMS_TO_TICKS(config->tpara.period_ms * 5)) == HAL_OK) {
			config->rwcheck_cnt++;
			if (robot_spi_rwcheck(config) != 0) {

				test_err("spi[%d] rx/tx buffer is not same and test cnt:%d!\n",
						config->port, config->rwcheck_cnt);
				/* dump data */
				for (i = 0; i < config->xfer.tx_len; i++)
					test_err("index:%d tx_buf:%x rx_buf:%x\n", i,
							config->xfer.tx_buf[i], config->xfer.rx_buf[i]);

				break;
			}

			if (config->rwcheck_cnt == config->tpara.irq_cnt) {
				/* debug */
				if (config->rwcheck_cnt % 10000 == 0)
					test_log("[spi%d] test %d times ok!\n", config->port,
							config->rwcheck_cnt);
			} else {
				test_err("[spi%d] test %d late and lost timer irq %d\n",
						config->port, config->rwcheck_cnt,
						config->tpara.irq_cnt);
				break;
			}
		} else {
			test_err("[spi %d]time out in %d \n", config->port,
					config->rwcheck_cnt);
			test_err("[spi %d]irq_cnt:%d \n", config->port,
					config->tpara.irq_cnt);
			break;
		}

		if (robot_status.spi_flag)
			break;
	}
	/* time realated */
	hal_htimer_stop(config->tpara.timer);
	robot_htimer_deinit(config->tpara.timer);
	hal_sem_delete(config->tpara.timer_sem);
	/* memeory related */
	hal_free(config->xfer.tx_buf);
	hal_free(config->xfer.rx_buf);
	// hal_spi_deinit(config->port);
	hal_thread_stop(NULL);
}

static void robot_spi_timer_cb(void *param)
{
	robot_spi_config_t *config = (robot_spi_config_t*) param;

	config->tpara.irq_cnt++;
	hal_sem_post(config->tpara.timer_sem);

	return;
}

int robot_spi_test(int argc, const char **argv)
{
	int ret = 0;
	int i;
	robot_spi_config_t *config;

	for (i = 0; i < SPI_TEST_PORT_NUM; i++) {
		config = &robot_spi_test_cfg_default;

		config->tpara.timer_sem = hal_sem_create(0);

		if (config->tpara.timer_sem == NULL) {
			test_err("[spi%d] timer_sem create fail!", config->port);
		}

		/* init SPI 3*/
		if (config->cs_polarity) {
			config->cfg.mode |= SPI_CS_HIGH;
		} else {
			config->cfg.mode &= ~SPI_CS_HIGH;
		}

		ret = hal_spi_init(config->port, &config->cfg);
		if (ret < 0) {
			test_err("spi[%d] init failed", config->port);
			return ret;
		}

		spi_thread_cfg[i].handle = hal_thread_create(robot_spi_test_thread,
				(void*) config, "robot_spi_test_thread", 8 * 1024,
				spi_thread_cfg[i].priority);

		/* init time related resource */
		hal_htimer_base_init(config->tpara.timer);
		hal_htimer_init(config->tpara.timer);

		if (spi_thread_cfg[i].handle != NULL)
			hal_thread_start(spi_thread_cfg[i].handle);

		hal_htimer_set_periodic(config->tpara.timer,
				1000 * config->tpara.period_ms, robot_spi_timer_cb,
				(void*) config);
	}
	robot_status.spi_flag = 0;

	return ret;
}
FINSH_FUNCTION_EXPORT_CMD(robot_spi_test, robot_spi_test, robot used APIs spi apply tests)
#endif


/********************************** PWM-GPADC TEST ****************************/
#ifdef ROBOT_TEST_PWM

#define GPADC_PORT_MAX GPADC_PORT
/********************************** PWM port Num******************************/
#define PWM_TEST_PORT0		0
#define PWM_TEST_PORT1		1
#define PWM_TEST_PORT2		2
#define PWM_TEST_PORT3		3

#define PWM_TEST_PORT_NUM	4


robot_pwm_test_config_t robot_pwm_test_config_default[PWM_TEST_PORT_NUM] = {
/*************************************************************************
*	Set PWM 1-0: period 4000ns, initial high level width 1000ns
			set polarity as default, single channel output.
*	Use GPADC 1-2 to sample the voltage after convergence.
*	Change PWM duty cycle every 20ms, GPADC sampling after comparison.
**************************************************************************/
#ifdef PWM_TEST_PORT0
		{
		.index = 0,
		.port = 1,
		.channel = 0,
		.cfg = {
			.duty_ns = 1000,
			.period_ns = 4000,
			.polarity = PWM_POLARITY_NORMAL,
			.pulse_num = 0,
			.output_mode = 0,
		},
		.gpadc = {
			.port = 1,
			.channel = 2,
			.cb_sem = NULL,
			.delay_ms = 20,
			.error_cnt = 0,
			.irq_cnt = 0,
			},
		.max_level = REFERENCE_VOLTAGE,
		.detect_cnt = 0,
		.pwm_direction = 0,
	},
#endif
#ifdef PWM_TEST_PORT1
	{
		.index = 1,
		.port = 1,
		.channel = 3,
		.cfg = {
			.duty_ns = 3500,
			.period_ns = 4000,
			.polarity = PWM_POLARITY_NORMAL,
			.pulse_num = 0,
			.output_mode = 0,
		},
		.gpadc = {
			.port = 2,
			.channel = 6,
			.cb_sem = NULL,
			.delay_ms = 20,
			.error_cnt = 0,
			.irq_cnt = 0,
		},
		.max_level = REFERENCE_VOLTAGE,
		.detect_cnt = 0,
		.pwm_direction = 0,
	},
#endif
#ifdef PWM_TEST_PORT2
	{
		.index = 2,
		.port = 1,
		.channel = 1,
		.cfg = {
			.duty_ns = 2000,
			.period_ns = 4000,
			.polarity = PWM_POLARITY_NORMAL,
			.pulse_num = 0,
			.output_mode = 0,
		},
		.gpadc = {
			.port = 3,
			.channel = 0,
			.cb_sem = NULL,
			.delay_ms = 20,
			.error_cnt = 0,
			.irq_cnt = 0,
		},
		.max_level = REFERENCE_VOLTAGE,
		.detect_cnt = 0,
		.pwm_direction = 0,
	},
#endif
#ifdef PWM_TEST_PORT3
	{
		.index = 3,
		.port = 1,
		.channel = 2,
		.cfg = {
			.duty_ns = 3000,
			.period_ns = 4000,
			.polarity = PWM_POLARITY_NORMAL,
			.pulse_num = 0,
			.output_mode = 0,
		},
		.gpadc = {
			.port = 2,
			.channel = 3,
			.cb_sem = NULL,
			.delay_ms = 20,
			.error_cnt = 0,
			.irq_cnt = 0,
		},
		.max_level = REFERENCE_VOLTAGE,
		.detect_cnt = 0,
		.pwm_direction = 0,
	},
#endif
};

char pwm_thraed_name_table[PWM_TEST_PORT_NUM][64] = {
#ifdef PWM_TEST_PORT0
	"robot_pwm0_thread",
#endif
#ifdef PWM_TEST_PORT1
	"robot_pwm1_thread",
#endif
#ifdef PWM_TEST_PORT2
	"robot_pwm2_thread",
#endif
#ifdef PWM_TEST_PORT3
	"robot_pwm3_thread",
#endif
};

thread_create_para_t pwm_thread_cfg[PWM_TEST_PORT_NUM] = {
	/*			[name]					[handle]		[priority]		*/
#ifdef PWM_TEST_PORT0
	{ (char*) &pwm_thraed_name_table[0],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef PWM_TEST_PORT1
	{ (char*) &pwm_thraed_name_table[1],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef PWM_TEST_PORT2
	{ (char*) &pwm_thraed_name_table[2],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef PWM_TEST_PORT3
	{ (char*) &pwm_thraed_name_table[3],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
};

void robot_pwm_test_thread(void *param)
{
	robot_pwm_test_config_t *config_pwm = (robot_pwm_test_config_t*) param;
	robot_pwm_test_config_t *config;
	int i, j;

	while (1) {
		int port;
		int ret = 0;
		int temp_offset;
		uint32_t volt_data;
		double val_real, dvat_avg;
		uint64_t devi_sum;

		port = config_pwm->gpadc.port;
		for (j = 0; j < PWM_TEST_PORT_NUM; j++) {
			config = &robot_pwm_test_config_default[j];
			if (config->gpadc.port != port)
				continue;

			if (hal_sem_timedwait(config->gpadc.cb_sem,
					pdMS_TO_TICKS(10 * config->gpadc.delay_ms)) == HAL_OK) {
				devi_sum = 0;
				val_real = (double) config->max_level * config->cfg.duty_ns
						/ config->cfg.period_ns;
				for (i = 0; i < config->gpadc.data_len; i++) {
					volt_data = *(config->gpadc.data_buf + i);
					devi_sum += volt_data;
				}

				if (config->detect_cnt == 0) {
					/*The max voltage needs to be calibrated when the test begins*/
					config->max_level = devi_sum / i;
					test_err("[PWM%d]max_level:%d\n", config->index,
							config->max_level);
				} else {
					dvat_avg = (double) devi_sum / (i);

					if (abs(dvat_avg - val_real) > (val_real * 0.002 + 6)) {
						config->gpadc.error_cnt++;
						ret = -1;
					} else {
						ret = 0;
					}

					if (ret == -1) {
						test_err(
								"[pwm-gpadc %d] fail | val_real:%f |vol_data:%f |\n",
								config->index, val_real, dvat_avg);
						test_err("gpadc.irq_cnt:%d| detect_cnt:%lld \n",
								config->gpadc.irq_cnt, config->detect_cnt);
						test_err("gpadc%d_error_cnt:%d\n", config->index,
								config->gpadc.error_cnt);
					}
				}
				config->detect_cnt++;

				if (config->detect_cnt % 10000 == 0) {
					test_log("[pwm%d] test:%lld ok\n", config->channel,
							config->detect_cnt);
				}

				if (robot_status.gpadc_flag) {
					goto stop;
				}

				temp_offset = (int) (config->cfg.period_ns * 0.01);
				if (config->pwm_direction == 0) {
					if (config->cfg.duty_ns + temp_offset
							>= config->cfg.period_ns * 0.8) {
						config->pwm_direction = 1;
						config->cfg.duty_ns -= temp_offset;
					} else {
						config->cfg.duty_ns += temp_offset;
					}
				} else {
					if (config->cfg.duty_ns <= temp_offset) {
						config->pwm_direction = 0;
						config->cfg.duty_ns += temp_offset;
					} else {
						config->cfg.duty_ns -= temp_offset;
					}
				}
				hal_pwm_control(config->port, config->channel, &config->cfg);
			} else {
				test_err("[pwm-timer%d] time out!\n", config_pwm->channel);
				break;
			}
		}
		hal_msleep(config->gpadc.delay_ms);
		hal_gpadc_start(port);
	}

	stop: for (j = 0; j < PWM_TEST_PORT_NUM; j++) {
		config = &robot_pwm_test_config_default[j];
		if (config->gpadc.port != config_pwm->gpadc.port)
			continue;
		hal_sem_delete(config->gpadc.cb_sem);
		hal_gpadc_channel_exit(config->gpadc.port, config->gpadc.channel, 0);
		// hal_pwm_deinit(config->port);
	}
	// hal_gpadc_deinit(config->gpadc.port);
	hal_thread_stop(NULL);
}

static int sunxi_gpadc_dma_irq_callback(void *param)
{
	robot_pwm_test_config_t *config = (robot_pwm_test_config_t*) param;

	hal_gpadc_stop(config->gpadc.port);

	config->gpadc.irq_cnt++;

	memset(config->gpadc.data_buf, 0, FIFO_TRIGER * sizeof(uint16_t));
	config->gpadc.data_len = hal_gpadc_fifo_read_channel_data(
			config->gpadc.port, config->gpadc.channel, config->gpadc.data_buf);

	hal_sem_post(config->gpadc.cb_sem);

	return 0;
}

static int robot_gpadc_init(robot_pwm_test_config_t *cfg)
{
	/* gpadc init with dma */
	hal_gpadc_init(cfg->gpadc.port);
	hal_gpadc_fifo_init(cfg->gpadc.port, FIFO_TRIGER, true);
	hal_gpadc_channel_init(cfg->gpadc.port, cfg->gpadc.channel, 0);
	hal_gpadc_register_callback(cfg->gpadc.port, cfg->gpadc.channel,
			sunxi_gpadc_dma_irq_callback, (void*) cfg);

	return 0;
}

int robot_pwm_test(int argc, const char **argv)
{
	robot_pwm_test_config_t *config;
	struct pwm_config pwm_cfg;
	int i, j;

	robot_status.gpadc_flag = 0;

	for (i = 0; i < PWM_TEST_PORT_NUM; i++) {
		config = &robot_pwm_test_config_default[i];

		config->gpadc.data_buf = hal_malloc(FIFO_TRIGER * sizeof(uint16_t) * 2);
		if (config->gpadc.data_buf == NULL) {
			test_err("[pwm%d] gpadc data_buf create fail!", config->port);
			break;
		}

		config->gpadc.cb_sem = hal_sem_create(0);
		if (config->gpadc.cb_sem == NULL) {
			test_err("[pwm%d] timer_sem create fail!", config->port);
			break;
		}

		/*    pwm output init    */
		hal_pwm_init(config->port);
		/*The max voltage needs to be calibrated before the test begins*/
		pwm_cfg.duty_ns = config->cfg.period_ns;
		pwm_cfg.period_ns = config->cfg.period_ns;
		pwm_cfg.polarity = config->cfg.polarity;
		pwm_cfg.pulse_num = config->cfg.pulse_num;
		pwm_cfg.output_mode = config->cfg.output_mode;
		hal_pwm_control(config->port, config->channel, &pwm_cfg);

		robot_gpadc_init(config);
	}

	/*    gpadc input init    */
	for (i = 0; i < GPADC_PORT_MAX; i++) {
		for (j = 0; j < PWM_TEST_PORT_NUM; j++) {
			config = &robot_pwm_test_config_default[j];
			if (config->gpadc.port == i)
				break;
		}
		if (j == PWM_TEST_PORT_NUM)
			continue;

		pwm_thread_cfg[j].handle = hal_thread_create(robot_pwm_test_thread,
				(void*) config, (pwm_thread_cfg[j].name), 8 * 1024,
				pwm_thread_cfg[j].priority);

		if (pwm_thread_cfg[j].handle != NULL)
			hal_thread_start(pwm_thread_cfg[i].handle);

		hal_gpadc_start(config->gpadc.port);
	}

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(robot_pwm_test, robot_pwm_test, robot used APIs pwm apply tests)
#endif

/********************************* GPIO TEST *********************************/
#ifdef ROBOT_TEST_GPIO
/******************************* GPIO port Num********************************/
#define GPIO_TEST_PORT0		0
#define GPIO_TEST_PORT1		1
#define GPIO_TEST_PORT2		2
#define GPIO_TEST_PORT_NUM	3

/* please check gpio-pin which in used in the share-irq */
robot_gpio_config_t robot_gpio_cfg_default[GPIO_TEST_PORT_NUM] = {
/*************************************************************************
*	GPIO-PJ10, set to rising edge interrupt and count in rising edge interrupt.
*	Set PWM 2-3: period 100000ns, initial high level width 50000ns,
			set polarity as default, single channel output.
*	Timer6 is used to control the time period of each test.
*	Change the PWM period, start sampling 3ms after 2ms, compare with the period.
			Continue the next cycle, the whole process period is 5ms(2ms+3ms)
**************************************************************************/
	{
		.gpio_pin = GPIO_PJ10,
		.gpio_irq = 0,
		.gpio_irq_dir = IRQ_TYPE_EDGE_RISING,
		.gpio_irq_cnt = 0,
		.period_irq_cnt = 0,
		.pwm_output={
			.port = 2,
			.channel = 3,
			.cfg = {
				.duty_ns = 50000,
				.period_ns = 100000,
				.polarity = PWM_POLARITY_NORMAL,
				.pulse_num = 0,
				.output_mode = 0,
			},
			.dir = 0,
			.chg_level = 1,
			.level_max = 6,
		},
	},
	{
		.gpio_pin = GPIO_PJ23,
		.gpio_irq = 0,
		.gpio_irq_dir = IRQ_TYPE_EDGE_RISING,
		.gpio_irq_cnt = 0,
		.period_irq_cnt = 0,
		.pwm_output={
			.port = 2,
			.channel = 0,
			.cfg = {
				.duty_ns = 50000,
				.period_ns = 100000,
				.polarity = PWM_POLARITY_NORMAL,
				.pulse_num = 0,
				.output_mode = 0,
			},
			.dir = 0,
			.chg_level = 1,
			.level_max = 6,
		},
	},
	{
		.gpio_pin = GPIO_PJ22,
		.gpio_irq = 0,
		.gpio_irq_dir = IRQ_TYPE_EDGE_RISING,
		.gpio_irq_cnt = 0,
		.period_irq_cnt = 0,
		.pwm_output={
			.port = 2,
			.channel = 1,
			.cfg = {
				.duty_ns = 50000,
				.period_ns = 100000,
				.polarity = PWM_POLARITY_NORMAL,
				.pulse_num = 0,
				.output_mode = 0,
			},
			.dir = 0,
			.chg_level = 1,
			.level_max = 6,
		},
	},
};

robot_gpio_timer_t robot_gpio_timer = {
	.timer = HAL_HRTIMER6,
	.period_us = 3000,
	.delay_us = 2000,
	.dir = 0,
	.check_cnt = 0,
};

static int pwm_io_period_check(int channel, uint32_t period)
{
	int period_input;

	period_input = robot_gpio_timer.period_us * 1000
			/ (robot_gpio_cfg_default[channel].period_irq_cnt);
	if (abs(period - period_input) < (period * 0.01))
		return 0;

	period_input = robot_gpio_timer.period_us * 1000
			/ (robot_gpio_cfg_default[channel].period_irq_cnt + 1);
	if (abs(period - period_input) < (period * 0.01))
		return 0;

	period_input = robot_gpio_timer.period_us * 1000
			/ (robot_gpio_cfg_default[channel].period_irq_cnt - 1);
	if (abs(period - period_input) < (period * 0.01))
		return 0;
	else
		return -1;
}

static hal_irqreturn_t gpio_sta_irq_handle(void *data)
{
	robot_gpio_config_t *cfg = (robot_gpio_config_t*) data;

	cfg->gpio_irq_cnt++;
	return 0;
}

static void robot_gpio_timer_cb(void *param)
{
	robot_gpio_config_t *cfg;
	int i;
	int ret;

	for (i = 0; i < GPIO_TEST_PORT_NUM; i++) {
		cfg = &robot_gpio_cfg_default[i];

		if (robot_gpio_timer.dir == 1) {
			cfg->period_irq_cnt = cfg->gpio_irq_cnt;
			cfg->gpio_irq_cnt = 0;
			hal_gpio_irq_disable(cfg->gpio_irq);

			ret = pwm_io_period_check(i, cfg->pwm_output.cfg.period_ns);
			if (ret != 0) {
				robot_gpio_timer.dir = -1;
				test_err(
						"[gpio-count%d] %llu fail | io_period_ns:%d |current period_ns:%u |period_irq_cnt:%d \n",
						i, robot_gpio_timer.check_cnt,
						(robot_gpio_timer.period_us * 1000 / cfg->period_irq_cnt),
						cfg->pwm_output.cfg.period_ns, cfg->period_irq_cnt);
				break;
			} else {
				if (robot_gpio_timer.check_cnt % 100000 == 1) {
					test_log("[gpio-count%d] check %d ok  |", i,
							robot_gpio_timer.check_cnt);
					test_log("period_ns:%d |cnt_period:%d\n",
							cfg->pwm_output.cfg.period_ns,
							robot_gpio_timer.period_us * 1000
									/ robot_gpio_cfg_default[i].period_irq_cnt);
				}

				if (cfg->pwm_output.chg_level < cfg->pwm_output.level_max)
					cfg->pwm_output.chg_level++;
				else
					cfg->pwm_output.chg_level = 2;

				cfg->pwm_output.cfg.period_ns = cfg->pwm_output.cfg.duty_ns
						* cfg->pwm_output.chg_level;

				hal_pwm_control(cfg->pwm_output.port, cfg->pwm_output.channel,
						&cfg->pwm_output.cfg);
			}
		} else if (robot_gpio_timer.dir == 0) {
			if (cfg->gpio_irq > 0) {
				ret = hal_gpio_irq_enable(cfg->gpio_irq);
				if (ret < 0)
					test_err(
							"enable gpio_sta_irq error,gpio_sta_irq num:%d error num: %d\n",
							cfg->gpio_irq, ret);
			} else
				test_err("gpio irq Null!");
		} else {
			break;
		}
	}

	if (robot_status.gpio_flag)
		return;

	if (robot_gpio_timer.dir == 0) {
		robot_gpio_timer.dir = 1;
		hal_htimer_set_oneshot(robot_gpio_timer.timer,
				robot_gpio_timer.period_us, robot_gpio_timer_cb, NULL);
	} else if (robot_gpio_timer.dir == 1) {
		robot_gpio_timer.dir = 0;
		robot_gpio_timer.check_cnt++;
		hal_htimer_set_oneshot(robot_gpio_timer.timer,
				robot_gpio_timer.delay_us, robot_gpio_timer_cb, NULL);
	} else {
		robot_status.gpio_flag = 1;
	}
}

int robot_gpio_test(int argc, const char **argv)
{
	robot_gpio_config_t *config;
	int i;
	int ret;

	/* init gpio */
	for (i = 0; i < GPIO_TEST_PORT_NUM; i++) {
		config = &robot_gpio_cfg_default[i];
		hal_gpio_set_debounce(config->gpio_pin, 1);

		ret = hal_gpio_to_irq(config->gpio_pin, &(config->gpio_irq));
		if (ret < 0) {
			test_log(
					"gpio to gpio_sta_irq error, gpio_sta_irq num:%d error num: %d",
					config->gpio_irq, ret);
		} else {
			test_err("gpio to gpio_sta_irq success!\n");
		}

		ret = hal_gpio_irq_request(config->gpio_irq, gpio_sta_irq_handle,
				config->gpio_irq_dir, (void*) config);
		if (ret < 0) {
			test_err("request gpio_sta_irq %d error, gpio_sta_irq num:%d\n",
					config->gpio_irq, ret);
			test_err("please make sure the share-irq config is ture\n");
		} else {
			test_err("request gpio_sta_irq API success!\n");
		}

		hal_pwm_init(config->pwm_output.port);
		hal_pwm_control(config->pwm_output.port, config->pwm_output.channel,
				&config->pwm_output.cfg);
	}

	/* init time htimer resource */
	robot_gpio_timer.dir = 0, hal_htimer_base_init(robot_gpio_timer.timer);
	hal_htimer_init(robot_gpio_timer.timer);

	hal_htimer_set_oneshot(robot_gpio_timer.timer, robot_gpio_timer.delay_us,
			robot_gpio_timer_cb, NULL);

	robot_status.gpio_flag = 0;

	return ret;
}
FINSH_FUNCTION_EXPORT_CMD(robot_gpio_test, robot_gpio_test, robot used APIs gpio apply tests)
#endif

/******************** UART TEST **********************/
#ifdef ROBOT_TEST_UART

/****************** UART port Num******************/
#define UART_TEST_PORT0      0
#define UART_TEST_PORT1      1
#define UART_TEST_PORT_NUM   2

/******************************** uart port ***********************************
 *  Port 0: uart  |230400bps   |Use as a DTOF
 *  Port 1: uart  |115200bps   |Use as a USS
*******************************************************************************/
static robot_uart_test_config_t robot_uart_test_cfg_default[UART_TEST_PORT_NUM] = {
#ifdef UART_TEST_PORT0
	{
		.index = 0,
		.port = 9,
		.cfg = {
			.baudrate = UART_BAUDRATE_230400,
			.word_length = UART_WORD_LENGTH_8,
			.stop_bit = UART_STOP_BIT_1,
			.parity = UART_PARITY_NONE,
			.uart_rx_trigger_size = 32, //rx_buf_len must be an integer multiple of trigger-size
			.rx_buf_len = UART_RX_MAX_LEN,
		},
		.xfer = {
			.use_dma = USED_YES,
			.rx_len = 12,
			.head_len = 4,
			.md5_len = 16,
			.rwcheck_cnt = 0,
		},
		.recv_sem = NULL,
		.irq_cnt = 0,
		.pos = 0,
		.timeout_ms = 200,
	},
#endif
#ifdef UART_TEST_PORT1
	{
		.index = 1,
		.port = 13,
		.cfg = {
			.baudrate = UART_BAUDRATE_230400,
			.word_length = UART_WORD_LENGTH_8,
			.stop_bit = UART_STOP_BIT_1,
			.parity = UART_PARITY_NONE,
			.uart_rx_trigger_size = 32,
			.rx_buf_len = UART_RX_MAX_LEN,
		},
		.xfer = {
			.use_dma = USED_YES,
			.rx_len = 12,
			.head_len = 4,
			.md5_len = 16,
			.rwcheck_cnt = 0,
		},
		.recv_sem = NULL,
		.irq_cnt = 0,
		.pos = 0,
		.timeout_ms = 200,
	},
#endif
};

char uart_thraed_name_table[UART_TEST_PORT_NUM][64] = {
#ifdef UART_TEST_PORT0
	"robot_uart9_thread",
#endif
#ifdef UART_TEST_PORT1
	"robot_uart13_thread",
#endif
};

thread_create_para_t uart_thread_cfg[UART_TEST_PORT_NUM] = {
	/*			[name]						[handle]		[priority]		*/
#ifdef UART_TEST_PORT0
	{ (char*) &uart_thraed_name_table[0],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
#ifdef UART_TEST_PORT1
	{ (char*) &uart_thraed_name_table[1],	NULL,	HAL_THREAD_PRIORITY_HIGHEST },
#endif
};

static int md5_datacheck(char *data_buf, int rx_len, char *md5_buf, int md5_len)
{
	uint8_t digest[md5_len];

	/* Calculation md5sum of msg data */
	md5((uint8_t*) data_buf, rx_len, digest);

	if (memcmp(&digest, md5_buf, md5_len)) {
		/* md5sum check failed */
		memcpy(md5_buf, &digest, md5_len);
		return MSG_ERR_CHECK_FAILED;
	} else {
		return MSG_OK;
	}
}

static int find_flag(const char *src, int size_src, char *dst, int dst_size)
{
	int i, j;
	for (i = 0; i < size_src; i++) {
		if (src[i] == dst[0]) {
			for (j = 1; j < dst_size; j++) {
				if (src[i + j] != dst[j])
					break;
			}
			if (j == dst_size)
				return i;
		}
	}
	return -1;
}

static int find_msg_head(char *buf, int size, int *pos)
{
	int ret;
	char head_flag[4] = { 0x45, 0x4e, 0x44, 0x0 }; //END

	ret = find_flag(buf, size, head_flag, 4);

	if (ret >= 0) {
		if ((size - ret) < 32) {
			if (size > UART_RX_MAX_LEN) {
				memset(buf, 0, UART_RX_MAX_LEN);
				return MSG_ERR_LOST_HEAD;
			}
			memmove(buf, buf + ret, (size - ret));
			memset(buf + (size - ret), 0, UART_RX_MAX_LEN - (size - ret));
			*pos = size - ret;
			ret = MSG_ERR_LOST_MD5;
		} else if ((size - ret) >= 32) {
			if (ret != 0) {
				memmove(buf, buf + ret, size - ret);
				memset(buf + size - ret, 0, UART_RX_MAX_LEN - size - ret);
				*pos = size - ret;
			} else {
				*pos = 0;
			}
			ret = MSG_OK;
		}
	} else {
		/* head len -1*/
		memmove(buf, buf + size - 3, 3);
		memset(buf + 3, 0, UART_RX_MAX_LEN - 3);
		*pos = 3;
		ret = MSG_ERR_LOST_HEAD;
	}

	return ret;
}

char *md5_buf;

static void robot_uart_recv_cb(void *param)
{
	robot_uart_test_config_t *robot_uart_cfg = (robot_uart_test_config_t*) param;
	int msg_total_len;
	int data_len;

	robot_uart_cfg->irq_cnt++;

	if (robot_uart_cfg->xfer.rx_buf == NULL) {
		test_err("[uart%d error] rx_buf is null!", robot_uart_cfg->port);
		return;
	}
	msg_total_len = robot_uart_cfg->cfg.rx_buf_len;

	data_len = hal_uart_dma_recv(robot_uart_cfg->port,
			(uint8_t*) robot_uart_cfg->xfer.rx_buf + robot_uart_cfg->pos,
			msg_total_len);

	robot_uart_cfg->pos += data_len;

	hal_sem_post(robot_uart_cfg->recv_sem);

	return;
}

static void robot_test_uart_thread(void *param)
{
	robot_uart_test_config_t *config = (robot_uart_test_config_t*) param;

	int i;
	int ret = 0;
	char *md5_buf;
	int data_len;
	int msg_len;

	md5_buf = hal_malloc(config->xfer.md5_len);

	while (1) {
		if (hal_sem_timedwait(config->recv_sem,
				pdMS_TO_TICKS(config->timeout_ms)) == HAL_OK) {
			/* make MSG */
			ret = find_msg_head(config->xfer.rx_buf, config->pos, &config->pos);

			if (ret == MSG_OK) {
				config->xfer.rwcheck_cnt++;
				data_len = (config->xfer.rx_len + config->xfer.head_len);
				memcpy(md5_buf, config->xfer.rx_buf + data_len,
						config->xfer.md5_len);

				ret = md5_datacheck(config->xfer.rx_buf, config->xfer.rx_len,
						(md5_buf), config->xfer.md5_len);

				/* md5sum check failed */
				if (ret == MSG_ERR_CHECK_FAILED) {
					test_log("[uart %d] check error\n", config->port);
					test_log(" rx_buf: ");
					dump_msg(config->xfer.rx_buf, 36);

					test_log("md5_buf:");
					dump_msg(md5_buf, 16);
				} else if (ret == MSG_OK) {
					if (config->xfer.rwcheck_cnt % 10000 == 1)
						test_log("[uart %d] check data %d ok\n", config->port,
								config->xfer.rwcheck_cnt);
#ifdef ROBOT_TEST_RPMSG
					if (hal_sem_timedwait(config->ept->rx_sem,
							pdMS_TO_TICKS(config->timeout_ms)) == HAL_OK) {

						msg_len = config->xfer.rx_len + config->xfer.head_len
								+ config->xfer.md5_len;
						ret = memcmp(config->ept->rx_buffer,
								config->xfer.rx_buf, msg_len);
						if (ret != 0) {
							test_err("[rpmsg%d] Compare Failed with uart\n",
									config->ept->client->id);
							test_err("uart_irq:%d | rpmsg num:%d\n",
									config->irq_cnt, config->ept->recevid_cnt);

							test_err("uart data len:%d | pos:%d", msg_len,
									config->pos);
							for (int i = 0; i < msg_len; i++) {
								if (i % 16 == 0)
									test_err("\n");
								test_err("0x%x  ", *(config->xfer.rx_buf + i));
							}
							test_err("\nrpmsg data len:%d", msg_len);
							for (int i = 0; i < msg_len; i++) {
								if (i % 16 == 0)
									test_err("\n");
								test_err("0x%x  ", config->ept->rx_buffer[i]);
							}
						} else {
							if (config->ept->recevid_cnt % 10000 == 0)
								test_err(
										"[rpmsg%d] Compare successful with uart\n",
										config->ept->client->id);
							ret = rpmsg_send(config->ept->client->ept,
									config->ept->rx_buffer, msg_len);
						}
					} else {
						test_err(
								"[rpmsg%d] time out! rpmsg counter:%d |uart irq_num:%d\n",
								config->ept->client->id,
								config->ept->recevid_cnt, config->irq_cnt);
						break;
					}
#endif
				}
			}
		} else {
			if (config->irq_cnt == 0)
				continue;

			test_err("[uart%d] time out! counter:%d |irq_num:%d\n",
					config->port, config->xfer.rwcheck_cnt, config->irq_cnt);
			test_err(
					"Please confirm that data is being transferred in the correct format\n");
			test_err(" rx_buf: ");
			for (i = 0;
					i
							< (config->xfer.rx_len + config->xfer.head_len
									+ config->xfer.md5_len); i++) {
				test_err("0x%x ", config->xfer.rx_buf[i]);
			}
			test_err("\n");
			break;
		}

		if (robot_status.uart_flag)
			break;
	}

	hal_free(config->xfer.rx_buf);
	hal_free(config->xfer.tx_buf);
	hal_sem_delete(config->recv_sem);
	hal_thread_stop(NULL);
}

static int robot_uart_init()
{
	int ret = 0;
	int i = 0;
	_uart_config_t *uart_config;
	uart_port_t port;

	for (i = 0; i < UART_TEST_PORT_NUM; i++) {
		port = robot_uart_test_cfg_default[i].port;
		uart_config = &(robot_uart_test_cfg_default[i].cfg);

		robot_uart_test_cfg_default[i].xfer.tx_buf = hal_malloc(
				UART_RX_MAX_LEN);
		robot_uart_test_cfg_default[i].xfer.rx_buf = hal_malloc(
				robot_uart_test_cfg_default[i].cfg.rx_buf_len);

		robot_uart_test_cfg_default[i].recv_sem = hal_sem_create(0);

		ret = hal_uart_init(port);
		if (ret)
			return ret;

		ret = hal_uart_control(port, 0, uart_config);
		hal_uart_dma_callback_install(port, robot_uart_recv_cb,
				&robot_uart_test_cfg_default[i]);
		hal_uart_disable_flowcontrol(port);
		hal_uart_set_loopback(port, 0);
	}
	return ret;
}

static int robot_uart_test(int argc, const char **argv)
{
	int ret = 0;
	int i;

	ret = robot_uart_init();
	if (ret != 0) {
		test_err("uart init fail !");
		return ret;
	}

	for (i = 0; i < UART_TEST_PORT_NUM; i++) {
		if (robot_uart_test_cfg_default[i].recv_sem == NULL) {
			ret = -1;
			test_err("robot semphore create fail!!\n");
			return ret;
		}

		md5_buf = hal_malloc(robot_uart_test_cfg_default[i].xfer.md5_len);

		uart_thread_cfg[i].handle = hal_thread_create(robot_test_uart_thread,
				(void*) &robot_uart_test_cfg_default[i],
				(uart_thread_cfg[i].name), 8 * 1024,
				uart_thread_cfg[i].priority);

		if (uart_thread_cfg[i].handle != NULL)
			hal_thread_start(uart_thread_cfg[i].handle);
		else
			return -1;
	}
	robot_status.uart_flag = 0;

	return ret;
}

FINSH_FUNCTION_EXPORT_CMD(robot_uart_test, robot_uart_test, robot uart tests port 9/13)
#endif


#ifdef ROBOT_TEST_RPMSG

static uint16_t ept_num = 0;

static int rpmsg_ept_callback(struct rpmsg_endpoint *ept, void *data,
		size_t len, uint32_t src, void *priv)
{
	robot_test_rpmsg_t *eptdev = ept->priv;

	if (robot_status.rpmsg_flag == 1)
		eptdev->is_exit = 1;

	memcpy(&eptdev->rx_buffer[0], data, len);
	eptdev->rx_len = len;
	hal_sem_post(eptdev->rx_sem);
	return 0;
}

static int rpmsg_bind_cb(struct rpmsg_ept_client *client)
{
	int ret;
	robot_test_rpmsg_t *eptdev;

	eptdev = hal_malloc(sizeof(*eptdev));
	if (!eptdev) {
		test_err("failed to alloc client entry\r\n");
		return -ENOMEM;
	}

	memset(eptdev, 0, sizeof(*eptdev));
	eptdev->client = client;
	client->ept->priv = eptdev;
	robot_uart_test_cfg_default[ept_num].ept = eptdev;
	ept_num++;

	eptdev->rx_sem = hal_sem_create(0);
	if (!eptdev->rx_sem) {
		test_err("Failed to create rpmsg%d rx_sem\n", client->id);
		ret = -ENOMEM;
		goto free_eptdev;
	}

	return 0;

free_eptdev:
	hal_free(eptdev);
	eptdev->is_exit = 1;
	return ret;
}

static int rpmsg_unbind_cb(struct rpmsg_ept_client *client)
{
	robot_test_rpmsg_t *eptdev = client->ept->priv;

	test_log("rpmsg%d: unbinding\r\n", client->id);

	eptdev->stop = 1;

	while (1) {
		hal_msleep(1);
		if (!eptdev->is_exit)
			continue;

		break;
	}

	hal_sem_clear(eptdev->rx_sem);
	hal_sem_delete(eptdev->rx_sem);

	hal_free(eptdev);
	ept_num--;

	return 0;
}

int robot_rpmsg_test (int argc, const char **argv)
{
	int cnt = 10;
	char *name = hal_malloc(64);

	for (int i = 0; i < UART_TEST_PORT_NUM; i++) {
		if (name != NULL) {
			sprintf(name, "robot_uart_ept%d", i);
			test_log("Generated name: %s\n", name);
		}

		rpmsg_client_bind(name, rpmsg_ept_callback, rpmsg_bind_cb,
				rpmsg_unbind_cb, cnt, NULL);
	}
	robot_status.rpmsg_flag = 0;
	free(name);

	return 0;
}
FINSH_FUNCTION_EXPORT_CMD(robot_rpmsg_test, robot_rpmsg_test, robot rpmsg test);
#endif


#ifdef ROBOT_TEST_DEBUG
static void cmd_robot_test_usage(void)
{
	test_err("robot_test [-device] [-command]\n");
	test_err("   [-device] :all, gpadc, pwm, GPIO, TWI, Uart\n");
	test_err("   [-command]:start, stop, debug\n");
}

int robot_test (int argc, const char **argv)
{
	if (argc != 3) {
		cmd_robot_test_usage();
		return -1;
	}

	if (strcmp(argv[1], "all") == 0) {
		test_log("Select [all]\n");
		if (strcmp(argv[2], "start") == 0) {
#ifdef ROBOT_TEST_TWI
			robot_twi_test(argc, argv);
#endif
#ifdef ROBOT_TEST_UART
			robot_uart_test(argc, argv);
#ifdef ROBOT_TEST_RPMSG
			robot_rpmsg_test(argc, argv);
#endif
#endif
#ifdef ROBOT_TEST_SPI
			robot_spi_test(argc, argv);
#endif
#ifdef ROBOT_TEST_PWM
			robot_pwm_test(argc, argv);
#endif
#ifdef ROBOT_TEST_GPIO
			robot_gpio_test(argc, argv);
#endif
			test_log("all test start!");
		} else {

		}
	}
#ifdef ROBOT_TEST_PWM
	else if (strcmp(argv[1], "pwm") == 0) {
		test_log("Select [pwm]\n");
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.gpadc_flag = 1;
			hal_gpadc_stop(1);
			hal_gpadc_stop(2);
			hal_gpadc_stop(3);
		} else if (strcmp(argv[2], "start") == 0) {
			robot_pwm_test(argc, argv);
		}
	}
#endif
#ifdef ROBOT_TEST_GPIO
	else if (strcmp(argv[1], "gpio") == 0) {
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.gpio_flag = 1;
		} else if (strcmp(argv[2], "start") == 0) {
			robot_gpio_test(argc, argv);
		}
	}
#endif
#ifdef ROBOT_TEST_TWI
	else if (strcmp(argv[1], "twi") == 0) {
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.twi_flag = 1;
		} else if (strcmp(argv[2], "start") == 0) {
			robot_twi_test(argc, argv);
		}
	}
#endif
#ifdef ROBOT_TEST_SPI
	else if (strcmp(argv[1], "spi") == 0) {
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.spi_flag = 1;
		} else if (strcmp(argv[2], "start") == 0) {
			robot_spi_test(argc, argv);
		}
	}
#endif
#ifdef ROBOT_TEST_UART
	else if (strcmp(argv[1], "uart") == 0) {
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.uart_flag = 1;
		} else if (strcmp(argv[2], "start") == 0) {
			robot_uart_test(argc, argv);
			robot_rpmsg_test(argc, argv);
		}
	}
#endif
#ifdef ROBOT_TEST_RPMSG
	else if (strcmp(argv[1], "rpmsg") == 0) {
		if (strcmp(argv[2], "stop") == 0) {
			robot_status.rpmsg_flag = 1;
		} else if (strcmp(argv[2], "start") == 0) {
			robot_rpmsg_test(argc, argv);
		}
	}
#endif
	else {
		cmd_robot_test_usage();
		return -1;
	}

	return HAL_OK;
}
FINSH_FUNCTION_EXPORT_CMD(robot_test, robot_test, robot test for gpadc/pwm/GPIO/TWI/Uart/rpmsg)
#endif

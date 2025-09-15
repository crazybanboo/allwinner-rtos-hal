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
#ifndef ROBOT_TEST_H
#define ROBOT_TEST_H

/******************** Define **********************/
#define USED_NO     0
#define USED_YES    1

#define ROBOT_TEST_TWI
#define ROBOT_TEST_UART
#define ROBOT_TEST_SPI
#define ROBOT_TEST_PWM
#define ROBOT_TEST_GPIO
#define ROBOT_TEST_RPMSG

/****************** Debug Log define **************/
#define ROBOT_TEST_DEBUG
#define LOG_AMP

#ifdef ROBOT_TEST_DEBUG

#ifdef LOG_AMP
#define test_log(fmt, arg...) amp_printf(fmt, ##arg)
#else
#define test_log(fmt, arg...) printf(fmt, ##arg)
#endif

#else
#define test_log(fmt, arg...) do {}while(0)
#endif

#define test_err(fmt, arg...) printf(fmt, ##arg)
/****************** Debug Log define **************/

/************************** Define for public ******************************/
/*********************** robot_time_para_t describe ********************
 *  Some general timer related parameters
 *  Timer-period_ms: Timer timing period
 *  Timer-timer_sem: A semaphore given the value in callback
 *  Timer-irq_cnt: A counter that records the number of times interrupt has been triggered
 ************************************************************************/
typedef struct {
	int timer;
	hal_sem_t timer_sem;
	int period_ms;
	uint32_t irq_cnt;
} robot_time_para_t;

/********************* robot_transfer_para_t describe ******************
 *  Some general transfer related parameters
 ************************************************************************/
typedef struct {
	int data_addr;
	int tx_len;
	int rx_len;
	char *tx_buf;
	char *rx_buf;
} robot_transfer_para_t;

/*********************** thread_create_para_t describe ***********************
 *  Some general thread related parameters
 ************************************************************************/
typedef struct {
	char *name;
	void *handle;
	int priority;
} thread_create_para_t;

/*********************** robot_status_t describe ***********************
 *  Represents the status of the test module
 ************************************************************************/
typedef struct {
	uint32_t twi_flag;
	uint32_t spi_flag;
	uint32_t uart_flag;
	uint32_t gpadc_flag;
	uint32_t rpmsg_flag;
	uint32_t gpio_flag;
} robot_status_t;

/***************************************************************************/

/****************************** Define for TWI test*************************/
#ifdef ROBOT_TEST_TWI
/*********************** robot_twi_config_t describe ********************
 *  Twi-Addr: Device address
 *  Twi-Frequency: TWI_FREQUENCY_100K/TWI_FREQUENCY_200K/TWI_FREQUENCY_400K
 *  Twi-Mode: ENGINE_XFER/TWI_DRV_XFER
 * *********************************************************************/
typedef struct {
	twi_port_t port;
	uint16_t addr;
	twi_frequency_t freq;
	twi_mode_t mode;
} robot_twi_config_t;

/************************** twi_transfer_para describe ******************
 *	period: period of transfer, how long does it run (ms)
 *	address_change_number: Number of Slave addr switches required in a single test
 *	cycle：How many repetitions are required in a single test
 *  irq_cnt: A counter that records the number of interrupt trigger
 *	Tip：DMA channels are enabled by default when len>32
 * *********************************************************************/
typedef struct {
	int timer;
	hal_sem_t timer_sem;
	int period_ms;
	int cycle;
	int addr_chg_num;
	uint32_t irq_cnt;
} robot_twi_time_para_t;

/*********************** robot_twi_test_config_t describe **************
 *  Twi-cfg:The configuration of TWI
 *  Twi-xfer:The configuration of transfer
 *  Twi-tpara:The Configuration related to the time period
 ************************************************************************/
typedef struct {
	robot_twi_config_t cfg;
	robot_transfer_para_t xfer;
	robot_twi_time_para_t tpara;
} robot_twi_test_config_t;
#endif
/*************************************************************************/

/************************** Define for SPI test***************************/
#ifdef ROBOT_TEST_SPI
/* for linux spi slave driver */
#define SPI_TEST_PORT0_HEAD_LEN 6
#define OP_MASK			0
#define BITS_MASK		1
#define ADDR_MASK_0		2
#define ADDR_MASK_1		3
#define LEN_MASK_0		4
#define LEN_MASK_1		5
#define SUNXI_OP_WRITE	0x01
#define SUNXI_OP_READ	0x02
#define SUNXI_OP_WR_RD	0x03

/*********************** robot_spi_config_t describe **************
 *  SPI-cfg: The configuration of spi master-mode
 *  SPI-cs_polarity: Configure the cs signal to be active high or low
 *  SPI-xfer: The configuration of transfer
 *  SPI-tpara: The Configuration related to the time period
 *  SPI-rwcheck_cnt: A counter that records the number of successes
 ************************************************************************/
typedef struct {
	/* master */
	int port;
	hal_spi_master_config_t cfg;
	bool cs_polarity;
	robot_transfer_para_t xfer;
	robot_time_para_t tpara;
	uint32_t rwcheck_cnt;
} robot_spi_config_t;
#endif
/*************************************************************************/

/************************ Define for PWM-GPADC test************************/
#ifdef ROBOT_TEST_PWM
#define REFERENCE_VOLTAGE 1758
#define FIFO_TRIGER 24

/*********************** robot_gpadc_config_t describe **************
 *  GPADC-data_buf: An data buffer of GPADC sampled value
 *  GPADC-data_len: The data number of gpadc value
 *  GPADC-delay_ms: The calibrated reference voltage value
 *  GPADC-cb_sem: A semaphore given the value in callback
 *  GPADC-irq_cnt: A counter that records the number of times interrupt has been triggered
 ************************************************************************/
typedef struct {
	uint8_t port;
	uint8_t channel;
	uint16_t *data_buf;
	uint16_t data_len;
	uint32_t delay_ms;
	hal_sem_t cb_sem;
	uint32_t error_cnt;
	uint32_t irq_cnt;
} robot_gpadc_config_t;

/*********************** robot_pwm_test_config_t describe **************
 *  PWM-cfg: The configuration of PWM
 *  PWM-gpadc: The configuration of gpadc
 *  PWM-max_level: The calibrated reference voltage value
 *  PWM-detect_cnt: A counter that records the number of successes
 *  PWM-pwm_direction: The changing trend of PWM duty cycle
 ************************************************************************/
typedef struct {
	uint8_t index;
	uint8_t port;
	uint8_t channel;
	struct pwm_config cfg;
	robot_gpadc_config_t gpadc;
	uint32_t max_level;
	uint64_t detect_cnt;
	bool pwm_direction;
} robot_pwm_test_config_t;
#endif
/*************************************************************************/

/************************ Define for PWM-GPIO test*************************/
#ifdef ROBOT_TEST_GPIO
/*********************** robot_pwm_output_config_t describe **************
 *  PWM-cfg: The configuration of PWM
 *  PWM-dir: The changing trend of PWM period cycle
 *  PWM-chg_level: The level of each PWM change
 *  PWM-level_max: PWM period level (Max. 6)
 ************************************************************************/
typedef struct {
	uint8_t port;
	uint8_t channel;
	struct pwm_config cfg;
	bool dir;
	uint32_t chg_level;
	uint32_t level_max;
} robot_pwm_output_config_t;

/*********************** robot_gpio_config_t describe **************
 *  GPIO-gpio_irq: The irq handle
 *  GPIO-gpio_irq_dir: Set rising edge or falling edge trigger
 *  GPIO-gpio_irq_cnt: A counter that records the number of times interrupt has been triggered
 *  GPIO-pwm_output: The parameter of PWM output
 ************************************************************************/
typedef struct {
	gpio_pin_t gpio_pin;
	uint32_t gpio_irq;
	uint32_t gpio_irq_dir;
	uint32_t gpio_irq_cnt;
	uint32_t period_irq_cnt;
	robot_pwm_output_config_t pwm_output;
} robot_gpio_config_t;

/*********************** robot_gpio_timer_t describe ********************
 *  Some timer related parameters in gpio test
 *  Timer-period_ms: Timer timing period
 *  Timer-delay_us: How long to wait to start sampling after the PWM change
 *  Timer-irq_check_cntcnt: A counter that records the number of times interrupt has been triggered
 ************************************************************************/
typedef struct {
	int timer;
	int period_us;
	int delay_us;
	int dir;
	uint64_t check_cnt;
} robot_gpio_timer_t;
#endif
/*************************************************************************/

/************************** Define for RPMSG test**************************/
#ifdef ROBOT_TEST_RPMSG
/********************** robot_test_rpmsg_t describe ********************
 *  Rpmsg-rx_sem: A semaphore given the value in callback
 *  Rpmsg-rx_buf: the buffer of transfer
 *  Rpmsg-rx_len: the Data length of transfer
 *  Rpmsg-recevid_cnt: A counter that records the number of times interrupt has been triggered
 ***********************************************************************/
typedef struct {
	struct rpmsg_ept_client *client;

	hal_sem_t rx_sem;
	uint16_t stop;
	uint8_t rx_buffer[RPMSG_BUFFER_SIZE];
	uint16_t rx_len;
	int is_exit;
	uint32_t recevid_cnt;
} robot_test_rpmsg_t;

#endif
/*************************************************************************/

/************************** Define for UART test**************************/
#ifdef ROBOT_TEST_UART
/****************** Uart Data Len******************/
#define UART_RX_MAX_LEN 256
/********************** robot_uart_config describe ********************
 *  Uart-use_dma: transfer use dma or no
 *  Uart-tx_buf/rx_buf: the buffer of transfer
 *  Uart-tx_len/rx_len: the Data length of transfer
 *  Uart-head_len: the length of package len
 ***********************************************************************/
typedef struct {
	bool use_dma;
	char *tx_buf;
	char *rx_buf;
	int tx_len;
	int rx_len;
	int head_len;
	int md5_len;
	uint32_t rwcheck_cnt;
} robot_uart_transfer_para_t;
/********************** robot_uart_config describe ********************
 *  Uart-cycle: Test how many times the loop
 *  Uart-config:
 *          uart_baudrate_t baudrate;
 *          uart_word_length_t word_length;
 *          uart_stop_bit_t stop_bit;
 *          uart_parity_t parity;
 * 	Uart-recv_sem: A semaphore that is posted when data is received;
 ***********************************************************************/
typedef struct {
	int index;
	uart_port_t port;
	_uart_config_t cfg;
	robot_uart_transfer_para_t xfer;
	hal_sem_t recv_sem;
	uint32_t irq_cnt;
	int pos;
	uint16_t timeout_ms;
	robot_test_rpmsg_t *ept;
} robot_uart_test_config_t;

enum msg_status {
	MSG_ERR_MAX = -250,
	MSG_ERR_LOST_MD5 = -3,
	MSG_ERR_CHECK_FAILED = -2,
	MSG_ERR_LOST_HEAD = -1,
	MSG_OK = 0,
};
#endif
/*************************************************************************/

#endif

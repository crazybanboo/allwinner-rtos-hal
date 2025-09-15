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
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include <hal_log.h>
#include <hal_cmd.h>
#include <sunxi_hal_twi.h>
#include <hal_timer.h>
#include <hal_mem.h>

#define TEST_READ 0
#define TEST_WRITE 1
#define TEST_RW 2

unsigned char dateRsul[7] = {0};

static unsigned char bcd2bin(unsigned char data)
{
	int i=0;
	uint8_t ret_Val = 0;
	uint8_t mask[4] = {0x01,0x02,0x04,0x08};
    /*LOW*/	
	for(i=0;i<4;i++)
	{
		if(mask[i]&data)
		{
				ret_Val+=mask[i];					
		}
	}
	/*HIGH*/
		for(i=0;i<4;i++)
	{
		if(mask[i]&(data>>4))
		{
			ret_Val+=(mask[i]*10);							
		}
	}
	
	return ret_Val;	
}

static int cmd_test_twi(int argc, const char **argv)
{
    twi_port_t port;
    uint16_t addr;
    /*char reg_addr, reg_val = 0, rw = TEST_READ;*/
	char reg_addr, rw = TEST_READ;
	char reg_val[7];
    int c;

    if (argc < 5)
	{
        hal_log_info("Usage:");
        hal_log_info("\ttwi [port] [slave_addr] [reg] -r");
        hal_log_info("\t                              -w [val]");
        return -1;
    }

	hal_log_info("Run twi test");

    port = strtol(argv[1], NULL, 0);
    addr = strtol(argv[2], NULL, 0);
    reg_addr = strtol(argv[3], NULL, 0);
    /*if (argv[5])
    *	{
    *    	reg_val = strtol(argv[5], NULL, 0);
    *	}
	*/

    while ((c = getopt(argc, (char *const *)argv, "rw")) != -1)
	{
        switch (c)
        {
            case 'r':
				hal_log_info("twi read test");
                rw = TEST_READ;
                break;
            case 'w':
				hal_log_info("twi write test");
                rw = TEST_WRITE;
                //reg_val = strtol(argv[5], NULL, 0);
                break;
	default:
				hal_log_err("invalid param!");
        }
    }

    hal_twi_init(port, TWI_FREQUENCY_100K);
    hal_twi_control(port, I2C_SLAVE, &addr);

    if (rw == TEST_READ)
    {
        /*
		* hal_twi_read(port, reg_addr, &reg_val, 1);
        * hal_log_info("reg_val: 0x%x", reg_val);
		*/
		hal_twi_read(port, reg_addr, &reg_val, 7);
		dateRsul[0] = bcd2bin(reg_val[0] & 0x7f);
		dateRsul[1] = bcd2bin(reg_val[1] & 0x7f);
		dateRsul[2] = bcd2bin(reg_val[2] & 0x3f);
		dateRsul[4] = bcd2bin(reg_val[4] & 0x3f);
		dateRsul[5] = bcd2bin(reg_val[5] & 0x1f);
		dateRsul[6] = bcd2bin(reg_val[6]);
		dateRsul[3] = reg_val[3] & 0x7f;
        // hal_log_info("time: %d-%d-%d %d:%d:%d", bcd2bin(reg_val[6]) + 2000, bcd2bin(reg_val[5] & 0x1f), bcd2bin(reg_val[3] & 0x3f),
        // bcd2bin(reg_val[2] & 0x3f), bcd2bin(reg_val[1] & 0x7f), bcd2bin(reg_val[0] & 0x7f));
		hal_log_info("time: 20%d%d-%d%d-%d%d  %d%d:%d%d:%d%d   \r\n",
        	dateRsul[6]/10,dateRsul[6]%10,dateRsul[5]/10,dateRsul[5]%10,dateRsul[4]/10,dateRsul[4]%10,
				dateRsul[2]/10,dateRsul[2]%10,dateRsul[1]/10,dateRsul[1]%10,dateRsul[0]/10,dateRsul[0]%10);
    }
    else if (rw == TEST_WRITE)
    {
        /*
         * hal_twi_write bug workaround
         */
        hal_twi_write(port, reg_addr, &reg_val, 1);
    }

	hal_log_info("Twi test finish");

	//hal_twi_uninit(port);

	hal_log_info("Twi test1 finish");
    return 0;
}

FINSH_FUNCTION_EXPORT_CMD(cmd_test_twi, hal_twi, twi hal APIs tests)

static int cmd_config_test_twi(int argc, const char **argv)
{
	twi_port_t port;
	twi_mode_t twi_mode;
	twi_frequency_t twi_freq;
	uint16_t addr;
	char reg_addr, reg_val = 0, rw = TEST_READ;
	uint32_t loop  = 1;
	uint16_t mode = 0;
	uint16_t freq = 0;
	uint16_t len = 0;
	char *data = NULL;
	int delay;
	int i = 0, j = 0;
	int ret;

	if (argc < 9)
	{
		hal_log_info("Usage:");
		hal_log_info("\thal_config_twi [port] [mode] [freq] [loop] [slave_addr] [reg] [len] [rw] [reg_val]");
		hal_log_info("\t                              -w [val]");
		hal_log_info("\t <port, the port of twi>");
		hal_log_info("\t <mode, 0: ENGINE_XFER, 1: TWI_DRV_XFER>");
		hal_log_info("\t <freq, 400: TWI_FREQUENCY_400K, 100: TWI_FREQUENCY_100K>");
		hal_log_info("\t <loop: test loop times>");
		hal_log_info("\t <slave_addr:  the slave addr for twi devices>");
		hal_log_info("\t <reg:  reg for read  or  wirte>");
		hal_log_info("\t <len:  len for read  or  wirte>");
		hal_log_info("\t <rw: 0: read, 1: write, 2: read and write>");
		hal_log_info("\t <reg_val: the val you want to write>");
		hal_log_info("\t <delay:  delay us of one loop>");
		return -1;
	}

	hal_log_info("Run twi test");

	port = atoi(argv[1]);
	mode = atoi(argv[2]);
	freq = atoi(argv[3]);
	loop = atoi(argv[4]);
	addr = strtol(argv[5], NULL, 0);
	reg_addr = strtol(argv[6], NULL, 0);
	len = atoi(argv[7]);
	data = hal_malloc(len);
	if(!data) {
		hal_log_info("malloc failed\n>");
		return -1;
	}
	rw = atoi(argv[8]);
	if(argv[9])
		reg_val = strtol(argv[9], NULL, 0);

    delay = atoi(argv[10]);
	printf("[%s][%d]: port %d, mode %d, freq %d, loop %d, addr 0x%x, reg_addr 0x%x, len %d, rw %d, reg_val 0x%x, delay %d\n"
		, __func__, __LINE__, port, mode, freq, loop, addr, reg_addr, len, rw, reg_val, delay);

	if(mode == 0) {
		twi_mode = ENGINE_XFER;
	} else {
		twi_mode = TWI_DRV_XFER;
	}

	if(freq == 400) {
		twi_freq = TWI_FREQUENCY_400K;
	} else if(freq == 200) {
		twi_freq = TWI_FREQUENCY_200K;
	} else if(freq == 100) {
		twi_freq = TWI_FREQUENCY_100K;
	} else {
		twi_freq = TWI_FREQUENCY_400K;
	}

	hal_twi_init_config_mode(port, twi_freq, twi_mode);
	ret = hal_twi_control(port, I2C_SLAVE, &addr);
	if (ret) {
		hal_log_info("%d hal_twi_control ret: %d\n", loop, ret);
	}
	for(i = 0; i< loop; i++) {
		if (rw == TEST_WRITE || rw == TEST_RW)
		{
			//hal_log_info("TEST_WRITE");
			/*
			 * hal_twi_write bug workaround
			 */

			for(j = 0; j < len; j++) {
				data[j] = reg_val;
			}
			ret = hal_twi_write(port, reg_addr, data, len);
			if(ret) {
				hal_log_info("%d write error, ret: %d\n", loop, ret);
			}
		}
		hal_udelay(delay);
		if (rw == TEST_READ || rw == TEST_RW)
		{
			ret = hal_twi_read(port, reg_addr, data, len);
			if(ret) {
				hal_log_info("%d read error, ret: %d\n", loop, ret);
				//break;
			}
			for(j = 0; j < len; j++) {
				hal_log_info("reg_val: 0x%x", data[j]);
			}
		}
	}

	hal_log_info("Twi test finish");

	hal_twi_uninit(port);
	hal_free(data);
	return 0;
}

FINSH_FUNCTION_EXPORT_CMD(cmd_config_test_twi, hal_config_twi, twi hal APIs tests)

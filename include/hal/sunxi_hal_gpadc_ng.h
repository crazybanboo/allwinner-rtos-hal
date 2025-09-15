/*
 * drivers/input/sensor/sunxi_gpadc.h
 *
 * Copyright (C) 2016 Allwinner.
 * fuzhaoke <fuzhaoke@allwinnertech.com>
 *
 * SUNXI GPADC Controller Driver Header
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 of
 * the License, or (at your option) any later version.
 */

#ifndef HAL_GPADC_NG_H
#define HAL_GPADC_NG_H

#include <hal_clk.h>
#include <hal_reset.h>
#include "sunxi_hal_common.h"
#include <hal_log.h>
#include <hal_atomic.h>
#include <interrupt.h>
#include <gpadc-ng/platform_gpadc.h>
#include <gpadc-ng/common_gpadc.h>
#include <hal_dma.h>

#define GPADC_DRIVER_VERSION "v0.2.5"

#ifdef __cplusplus
extern "C" {
#endif

/* define this macro when debugging is required */
/* #define CONFIG_DRIVERS_GPADC_DEBUG */
#ifdef CONFIG_DRIVERS_GPADC_DEBUG
#define GPADC_INFO(fmt, arg...) hal_log_info(fmt, ##arg)
#else
#define GPADC_INFO(fmt, arg...) do {}while(0)
#endif

#define GPADC_ERR(fmt, arg...) hal_log_err(fmt, ##arg)

typedef enum
{
	GPADC_DOWN,
	GPADC_UP,
	GPADC_FIFO_DATA,
	GPADC_OVERRUN,
}hal_gpadc_irq_t;

typedef enum
{
	GP_CH_0,
	GP_CH_1,
	GP_CH_2,
	GP_CH_3,
	GP_CH_4,
	GP_CH_5,
	GP_CH_6,
	GP_CH_7,
	GP_CH_8,
	GP_CH_9,
	GP_CH_A,
	GP_CH_B,
	GP_CH_C,
	GP_CH_D,
	GP_CH_E,
	GP_CH_F,
} hal_gpadc_channel_t;

typedef enum
{
	GPADC_DMA_ERROR = -5,
	GPADC_IRQ_ERROR = -4,
	GPADC_CHANNEL_ERROR = -3,
	GPADC_CLK_ERROR = -2,
	GPADC_ERROR = -1,
	GPADC_OK = 0,
} hal_gpadc_status_t;

typedef enum gp_select_mode
{
	GP_SINGLE_MODE = 0,
	GP_SINGLE_CYCLE_MODE,
	GP_CONTINUOUS_MODE,
	GP_BURST_MODE,
} hal_gpadc_mode_t;

typedef int (*gpadc_callback_t)(void* param);

static uint32_t hal_gpadc_regs_offset[] = {
	GP_SR_REG,
	GP_CTRL_REG,
	GP_CS_EN_REG,
	GP_FIFO_INTC_REG,
	GP_FIFO_DATA_REG,
	GP_CB_DATA_REG,
	GP_DATAL_INTC_REG,
	GP_DATAH_INTC_REG,
	GP_DATA_INTC_REG,
	GP_CH0_CMP_DATA_REG,
	GP_CH1_CMP_DATA_REG,
	GP_CH2_CMP_DATA_REG,
	GP_CH3_CMP_DATA_REG,
	GP_CH4_CMP_DATA_REG,
	GP_CH5_CMP_DATA_REG,
	GP_CH6_CMP_DATA_REG,
	GP_CH7_CMP_DATA_REG,
	GP_CH8_CMP_DATA_REG,
	GP_CH9_CMP_DATA_REG,
	GP_CHA_CMP_DATA_REG,
	GP_CHB_CMP_DATA_REG,
	GP_CHC_CMP_DATA_REG,
	GP_CHD_CMP_DATA_REG,
	GP_CHE_CMP_DATA_REG,
	GP_CNT_LVL_REG,
};

#define GPADC_REG_STATIC_CHECK
#ifdef GPADC_REG_STATIC_CHECK
typedef struct {
    unsigned long base;
} reg_base_t;
#else
typedef unsigned long reg_base_t;
#endif

#define GPADC_LAZY_INIT	1
#define GPADC_THREADED_CALLBACK	1
typedef struct
{
	hal_spinlock_t lock;
	/* base info */
	reg_base_t reg_base;
	uint32_t channel_num;
	uint32_t irq_num;
	struct reset_control *reset;
	hal_clk_id_t bus_clk;
	hal_clk_id_t rst_clk;
	hal_clk_id_t mod_clk;
	hal_clk_t mbus_clk;
	hal_clk_t clk;
	uint32_t regs_backup[ARRAY_SIZE(hal_gpadc_regs_offset)];

	/* user info */
	uint32_t already_init;
	uint32_t irq_need_enable;
	uint32_t channel_used;
	uint32_t compare_used;
	uint32_t sample_rate;
	uint32_t port;
	uint32_t data_num_per_ch;
	uint32_t extern_triger_delay_ns;
	bool extern_triger;
	bool use_dma;
	hal_gpadc_mode_t mode;
	gpadc_callback_t callback[CHANNEL_MAX_NUM];
	void * callback_para[CHANNEL_MAX_NUM];

	/* cached fifo info */
	/* data_buf layout: */
	/* [first ch data u16 x N] ... [last ch data u16 x N] (aligned to 64) [dma_buf u16 x N x CHN] */
	/* N = data_num_per_ch */
	/* CHN = chs_num */
	uint16_t *data_buf;
	uint16_t *dma_buf; // not need to free if exist
	uint32_t dma_buf_size;
	uint32_t req_data_num;
	uint32_t cur_data_num;
	uint32_t chs_num;
	uint32_t triger_level;
	uint32_t cur_triger_level;
	struct sunxi_dma_chan *dma_chan;

	/* internal */
	uint32_t channel_inited;
	uint32_t mode_inited;
	uint32_t changed;
#if GPADC_LAZY_INIT
	unsigned long update_flags;
#endif
} hal_gpadc_t;

typedef struct
{
	hal_gpadc_mode_t mode;
	uint32_t channel_used;
	uint32_t compare_used;
	uint32_t sample_rate;
	uint16_t data_num_per_ch;
	bool use_dma;
}
hal_gpadc_config_t;

int hal_gpadc_init(int port);
hal_gpadc_status_t hal_gpadc_deinit(int port);

void hal_gpadc_set_sample_rate(int port, uint32_t freq);

hal_gpadc_status_t hal_gpadc_channel_init(int port, hal_gpadc_channel_t channel, bool keyadc, ...);
hal_gpadc_status_t hal_gpadc_channel_exit(int port, hal_gpadc_channel_t channal, bool keyadc);

void hal_gpadc_start(int port);
void hal_gpadc_stop(int port);

hal_gpadc_status_t hal_gpadc_register_callback(int port, hal_gpadc_channel_t channel,
		gpadc_callback_t user_callback, void *para);

/* in continuous mode, read data from channel */
uint32_t gpadc_read_channel_data(int port, hal_gpadc_channel_t channal);

/* using burst mode */
int hal_gpadc_fifo_init(int port, uint16_t data_num_per_ch, bool use_dma);

/* in burst mode, read data from fifo */
int hal_gpadc_fifo_read_channel_data(int port, hal_gpadc_channel_t channel, uint16_t *data);

/* triger mode */
int hal_gpadc_external_triger_set(int port, uint32_t delay_ns);

/*
 * hal_gpadc_config =
 * hal_gpadc_set_sample_rate + hal_gpadc_fifo_init(optional) + hal_gpadc_channel_init x N
*/
int hal_gpadc_config(int port, hal_gpadc_config_t *config);
int hal_gpadc_get_config(int port, hal_gpadc_config_t* config);
#ifdef __cplusplus
}
#endif

#endif

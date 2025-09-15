/*
 * config.c for device tree and sensor list parser.
 *
 * Copyright (c) 2017 by Allwinnertech Co., Ltd.  http://www.allwinnertech.com
 *
 * Authors:  Zhao Wei <zhaowei@allwinnertech.com>
 * Yang Feng <yangfeng@allwinnertech.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include "config.h"
#include "../platform/platform_cfg.h"
#include "../vin.h"

#if defined CONFIG_DRIVER_SYSCONFIG && defined CONFIG_VIN_USE_SYSCONFIG
static int get_mname(char *main_name, char *sub_name,
		     int sneor_id)
{
	char str[16] = {0};

	if(hal_cfg_get_keyvalue(main_name, sub_name, (void *)str, sizeof(str))) {
		vin_err("%s error!\n", __func__);
		return -1;
	} else {
		memcpy((void *)&global_sensors[sneor_id].sensor_name, (void *)str, strlen(str) + 1);
	}

	return 0;

}

static int get_twi_addr(char *main_name, char *sub_name,
		     int sneor_id)
{
	if(hal_cfg_get_keyvalue(main_name, sub_name, &global_sensors[sneor_id].sensor_twi_addr, sizeof(int))) {
		vin_err("%s error!\n", __func__);
		return -1;
	}

	return 0;
}

static int get_twi_id(char *main_name, char *sub_name,
		     int sneor_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_sensors[sneor_id].sensor_twi_id, 1)) {
		vin_err("%s error!\n", __func__);
		return -1;
	}
	return 0;
}

static int get_mclk_id(char *main_name, char *sub_name,
		     int sneor_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_sensors[sneor_id].mclk_id, 1)) {
		vin_err("%s error!\n", __func__);
		return -1;
	}
	return 0;
}

static int get_isp_used(char *main_name, char *sub_name,
		     int sneor_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_sensors[sneor_id].use_isp, 1)) {
		vin_err("%s error!\n", __func__);
		return -1;
	}

	return 0;
}

static int get_gpio(char *main_name, char *sub_name,
		     int sneor_id)
{
	int count, i;
	user_gpio_set_t gpio_cfg[MAX_GPIO_NUM];

	count = hal_cfg_get_gpiosec_keycount(main_name);
	if (!count)	{
		vin_warn("%s not config gpio", main_name);
		return 0;
	}

	hal_cfg_get_gpiosec_data(main_name, gpio_cfg, count);

	for (i = 0; i < count; i++) {
		global_sensors[sneor_id].sensor_pin[i] = (gpio_cfg[i].port - 1) * 32 + gpio_cfg[i].port_num;
		global_sensors[sneor_id].sensor_pin_muxsel[i] = gpio_cfg[i].mul_sel;
	}

	return 0;
}

static int get_csi_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].csi_sel, 1)) {
		global_video[video_id].csi_sel = 0;
	}

	return 0;
}

static int get_mipi_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].mipi_sel, 1)) {
		global_video[video_id].mipi_sel = 0;
	}

	return 0;
}

static int get_isp_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].isp_sel, 1)) {
		global_video[video_id].isp_sel = 0;
	}

	return 0;
}

static int get_isp_tx_ch(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].isp_tx_ch, 1)) {
		global_video[video_id].isp_tx_ch = 0;
	}

	return 0;
}

static int get_tdm_rx_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].tdm_rx_sel, 1)) {
		global_video[video_id].tdm_rx_sel = 0;
	}

	return 0;
}

static int get_rear_sensor_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].rear_sensor, 1)) {
		global_video[video_id].rear_sensor = 0;
	}

	return 0;
}

static int get_front_sensor_sel(char *main_name, char *sub_name,
		     int video_id)
{
	if (hal_cfg_get_keyvalue(main_name, sub_name, &global_video[video_id].front_sensor, 1)) {
		global_video[video_id].front_sensor = 1;
	}

	return 0;
}

static int get_width(char *main_name, char *sub_name,
		     int video_id)
{
	int value;

	if (hal_cfg_get_keyvalue(main_name, sub_name, &value, 1)) {
		global_video[video_id].o_width = 640;
	}
	global_video[video_id].o_width = value;

	return 0;
}

static int get_height(char *main_name, char *sub_name,
		     int video_id)
{
	int value;

	if (hal_cfg_get_keyvalue(main_name, sub_name, &value, 1)) {
		global_video[video_id].o_height = 480;
	}
	global_video[video_id].o_height = value;

	return 0;
}

static int get_use_sensor_list(char *main_name, char *sub_name,
		     int video_id)
{
	int value;

	if (hal_cfg_get_keyvalue(main_name, sub_name, &value, 1)) {
		global_video[video_id].use_sensor_list = 0;
	}
	global_video[video_id].use_sensor_list = 0;

	return 0;
}

static int get_sensor_lane(char *main_name, char *sub_name,
		     int video_id)
{
	int value;

	if (hal_cfg_get_keyvalue(main_name, sub_name, &value, 1)) {
		global_video[video_id].sensor_lane = 2;
	}
	global_video[video_id].sensor_lane = value;

	return 0;
}

static int get_work_mode(char *main_name, char *sub_name,
		     int video_id)
{
	int value;

	if (hal_cfg_get_keyvalue(main_name, sub_name, &value, 1)) {
		vin_work_mode = 0;
	}
	vin_work_mode = value;

	return 0;
}

struct fetchfunarr fetch_sensor[] = {
	{"mname", get_mname,},
	{"twi_addr", get_twi_addr,},
	{"twi_cci_id", get_twi_id,},
	{"mclk_id", get_mclk_id,},
	{"isp_used", get_isp_used,},
	{"gpio_get", get_gpio,},
};

struct fetchfunarr fetch_video[] = {
	{"csi_sel", get_csi_sel,},
	{"mipi_sel", get_mipi_sel,},
	{"isp_sel", get_isp_sel,},
	{"isp_tx_ch", get_isp_tx_ch,},
	{"tdm_rx_sel", get_tdm_rx_sel,},
	{"rear_sensor_sel", get_rear_sensor_sel,},
	{"front_sensor_sel", get_front_sensor_sel,},
	{"width", get_width,},
	{"height", get_height,},
	{"use_sensor_list", get_use_sensor_list,},
	{"sensor_lane", get_sensor_lane,},
	{"work_mode", get_work_mode,},
};

int parse_modules_from_sys_config(void)
{
	int i, value, j;
	char main_name[16];
	char sub_name[16];

	for (i = 0; i < VIN_MAX_CSI; i++) {
		sprintf(main_name, "vind/sensor%d", i);
		sprintf(sub_name, "sensor%d_used", i);
		hal_cfg_get_keyvalue(main_name, sub_name, &value, 1);
		if (!value)
			continue;
		for(j = 0; j < ARRAY_SIZE(fetch_sensor); j++) {
			sprintf(sub_name, "sensor%d_%s", i, fetch_sensor[j].sub);
			fetch_sensor[j].fun(main_name, sub_name, i);
		}
	}

	for (i = 0; i < VIN_MAX_VIDEO; i++) {
		sprintf(main_name, "vind/vinc%d", i);
		sprintf(sub_name, "vinc%d_used", i);
		hal_cfg_get_keyvalue(main_name, sub_name, &value, 1);
		global_video[i].used = value;
		if (!value)
			continue;

		for(j = 0; j < ARRAY_SIZE(fetch_video); j++) {
			sprintf(sub_name, "vinc%d_%s", i, fetch_video[j].sub);
			fetch_video[j].fun(main_name, sub_name, i);
		}
	}

	return 0;
}
#else
int parse_modules_from_sys_config(void)
{
	return 0;
}
#endif

/*
 * Allwinner SoCs display driver.
 *
 * Copyright (C) 2016 Allwinner.
 *
 * This file is licensed under the terms of the GNU General Public
 * License version 2.  This program is licensed "as is" without any
 * warranty of any kind, whether express or implied.
 */

#include "MTC_LVDS.h"
#include "../disp_sys_intf.h"

static __hdle lcd_bias_hdl = NULL;

static void LCD_power_on(u32 sel);
static void LCD_power_off(u32 sel);
static void LCD_bl_open(u32 sel);
static void LCD_bl_close(u32 sel);

static void LCD_panel_init(u32 sel);
static void LCD_panel_exit(u32 sel);
static __s32 LCD_user_defined_func(__u32 sel, __u32 para1, __u32 para2, __u32 para3);

// #define LCD_DEBUG
#ifdef LCD_DEBUG
#define DEBUG(fmt, args...) printf("[DEBUG] %s, %s, %d " fmt "\n", __FILE__, __func__, __LINE__, ## args)
#else
#define DEBUG(fmt, args...)
#endif

#define dsi_dcs_wr_0para sunxi_lcd_dsi_dcs_write_0para
#define dsi_dcs_wr_1para sunxi_lcd_dsi_dcs_write_1para
#define dsi_dcs_wr_2para sunxi_lcd_dsi_dcs_write_2para
#define dsi_dcs_wr_3para sunxi_lcd_dsi_dcs_write_3para
#define dsi_dcs_wr_4para sunxi_lcd_dsi_dcs_write_4para
#define dsi_dcs_wr_5para sunxi_lcd_dsi_dcs_write_5para
#define dsi_dcs_wr_6para sunxi_lcd_dsi_dcs_write_6para
#define dsi_dcs_wr_longpara sunxi_lcd_dsi_dcs_write
#define delayms sunxi_lcd_delay_ms

static void lcd_bias_init(__u32 sel,  __u32 bon)
{
	int ret;
	user_gpio_set_t  gpio_info[1];

	memset(gpio_info, 0, sizeof(user_gpio_set_t));
	ret = esCFG_GetKeyValue("lcd0", "lcd_bias", (__s32 *)gpio_info, sizeof(user_gpio_set_t) / sizeof(int));

	if (0 != ret)
	{
		__log("wrn:are you sure not need lcd bias");
		return;
	}
	else
	{
		__log("lcd bias:port=%d, port_num=%d, mul_sel=%d, data=%d", gpio_info->port, gpio_info->port_num, gpio_info->mul_sel, gpio_info->data);
	}

	if (bon)
	{
		if (NULL == lcd_bias_hdl)
		{
			lcd_bias_hdl = esPINS_PinGrpReq(gpio_info, 1);
		}
	}
	else
	{
		if (NULL != lcd_bias_hdl)
		{
			esPINS_PinGrpRel(lcd_bias_hdl, 2);
			lcd_bias_hdl = NULL;
		}
	}
}

static void lcd_bias_write_data(__u32 sel,  __u32 data)
{
	if (NULL == lcd_bias_hdl)
	{
		return;
	}

	if (data)
	{
		esPINS_WritePinData(lcd_bias_hdl, 1, NULL);
	}
	else
	{
		esPINS_WritePinData(lcd_bias_hdl, 0, NULL);
	}
}

static void LCD_cfg_panel_info(struct panel_extend_para *info)
{
	u32 i = 0, j = 0;
	u32 items;
	u8 lcd_gamma_tbl[][2] = {
		/* {input value, corrected value} */
		{0, 0},
		{15, 15},
		{30, 30},
		{45, 45},
		{60, 60},
		{75, 75},
		{90, 90},
		{105, 105},
		{120, 120},
		{135, 135},
		{150, 150},
		{165, 165},
		{180, 180},
		{195, 195},
		{210, 210},
		{225, 225},
		{240, 240},
		{255, 255},
	};

	u32 lcd_cmap_tbl[2][3][4] = {
		{
		 {LCD_CMAP_G0, LCD_CMAP_B1, LCD_CMAP_G2, LCD_CMAP_B3},
		 {LCD_CMAP_B0, LCD_CMAP_R1, LCD_CMAP_B2, LCD_CMAP_R3},
		 {LCD_CMAP_R0, LCD_CMAP_G1, LCD_CMAP_R2, LCD_CMAP_G3},
		 },
		{
		 {LCD_CMAP_B3, LCD_CMAP_G2, LCD_CMAP_B1, LCD_CMAP_G0},
		 {LCD_CMAP_R3, LCD_CMAP_B2, LCD_CMAP_R1, LCD_CMAP_B0},
		 {LCD_CMAP_G3, LCD_CMAP_R2, LCD_CMAP_G1, LCD_CMAP_R0},
		 },
	};

	items = sizeof(lcd_gamma_tbl) / 2;
	for (i = 0; i < items - 1; i++) {
		u32 num = lcd_gamma_tbl[i + 1][0] - lcd_gamma_tbl[i][0];

		for (j = 0; j < num; j++) {
			u32 value = 0;

			value =
			    lcd_gamma_tbl[i][1] +
			    ((lcd_gamma_tbl[i + 1][1] -
			      lcd_gamma_tbl[i][1]) * j) / num;
			info->lcd_gamma_tbl[lcd_gamma_tbl[i][0] + j] =
			    (value << 16) + (value << 8) + value;
		}
	}
	info->lcd_gamma_tbl[255] =
	    (lcd_gamma_tbl[items - 1][1] << 16) +
	    (lcd_gamma_tbl[items - 1][1] << 8) + lcd_gamma_tbl[items - 1][1];

	memcpy(info->lcd_cmap_tbl, lcd_cmap_tbl, sizeof(lcd_cmap_tbl));

}

static s32 LCD_open_flow(u32 sel)
{
	LCD_OPEN_FUNC(sel, LCD_power_on, 15);   //open lcd power, and delay 10ms
	LCD_OPEN_FUNC(sel, LCD_panel_init, 30);   //open lcd power, than delay 50ms
	LCD_OPEN_FUNC(sel, sunxi_lcd_tcon_enable, 30);     //open lcd controller, and delay 50ms
	LCD_OPEN_FUNC(sel, LCD_bl_open, 0);     //open lcd backlight, and delay 0ms

	return 0;
}

static s32 LCD_close_flow(u32 sel)
{
    LCD_CLOSE_FUNC(sel, LCD_bl_close, 0);       //close lcd backlight, and delay 0ms
    LCD_CLOSE_FUNC(sel, sunxi_lcd_tcon_disable, 0);         //close lcd controller, and delay 0ms
    LCD_CLOSE_FUNC(sel, LCD_panel_exit, 20);   //open lcd power, than delay 20ms
    LCD_CLOSE_FUNC(sel, LCD_power_off, 50);   //close lcd power, and delay 50ms
    return 0;
}

static void LCD_power_on(u32 sel)
{
    sunxi_lcd_power_enable(sel, 0);//config lcd_power pin to open lcd power0
    sunxi_lcd_pin_cfg(sel, 1);
    lcd_bias_init(sel, 1);
    lcd_bias_write_data(sel, 1);
}

static void LCD_power_off(u32 sel)
{
    lcd_bias_write_data(sel, 0);
    lcd_bias_init(sel, 0);
    sunxi_lcd_pin_cfg(sel, 0);
    sunxi_lcd_power_disable(sel, 0);//config lcd_power pin to close lcd power0
    sunxi_lcd_dsi_clk_disable(sel);
}

static void LCD_bl_open(u32 sel)
{
    sunxi_lcd_pwm_enable(sel);
    sunxi_lcd_backlight_enable(sel);//config lcd_bl_en pin to open lcd backlight
}

static void LCD_bl_close(u32 sel)
{
    sunxi_lcd_backlight_disable(sel);//config lcd_bl_en pin to close lcd backlight
    sunxi_lcd_pwm_disable(sel);
}

static void LCD_panel_init(u32 sel)
{
	// 有的屏需要初始化，在这里添加。比如hv屏可能需要spi或则iic初始化，
	// dsi屏，用LP_TX模式初始化
	struct disp_panel_para *panel_info = malloc(sizeof(struct disp_panel_para));

	bsp_disp_get_panel_info(sel, panel_info);
	sunxi_lcd_dsi_clk_enable(sel);

#if 0
	sunxi_lcd_dsi_dcs_write_0para(sel,DSI_DCS_EXIT_SLEEP_MODE);
	sunxi_lcd_delay_ms(10);
	sunxi_lcd_dsi_dcs_write_0para(sel,DSI_DCS_SET_DISPLAY_ON);
	sunxi_lcd_delay_ms(10);
#endif

	disp_sys_free(panel_info);
}

static void LCD_panel_exit(u32 sel)
{
#if 0
	sunxi_lcd_dsi_dcs_write_0para(sel, DSI_DCS_SET_DISPLAY_OFF);
	sunxi_lcd_delay_ms(50);
	sunxi_lcd_dsi_dcs_write_0para(sel, DSI_DCS_ENTER_SLEEP_MODE);
	sunxi_lcd_delay_ms(20);
#endif
}

/* sel: 0:lcd0; 1:lcd1 */
static s32 LCD_user_defined_func(u32 sel, u32 para1, u32 para2, u32 para3)
{
	return 0;
}

struct __lcd_panel MTC_LVDS_panel = {
	/* panel driver name, must mach the lcd_drv_name in sys_config.fex */
	.name = "MTC_LVDS",
	.func = {
		 .cfg_panel_info = LCD_cfg_panel_info,
		 .cfg_open_flow = LCD_open_flow,
		 .cfg_close_flow = LCD_close_flow,
		 .lcd_user_defined_func = LCD_user_defined_func,
		 }
	,
};

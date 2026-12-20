/* SPDX-License-Identifier: GPL-3.0-or-later */
/* FT6236 on the CrowPanel 3.5" (touch.h): I2C SDA 38, SCL 39, address 0x38. Pins and the landscape mapping from the
 * tested PC_Info_Panel driver (LovyanGFX rotation 1). */
#include "touch.h"

#include "driver/i2c_master.h"
#include "lcd.h"

static i2c_master_dev_handle_t s_dev;

bool touch_init(void)
{
	const i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = GPIO_NUM_38,
		.scl_io_num = GPIO_NUM_39,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;
	if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return false;
	const i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = 0x38,
		.scl_speed_hz = 400000,
	};
	return i2c_master_bus_add_device(bus, &dev_cfg, &s_dev) == ESP_OK;
}

bool touch_read(bool *down, int *x, int *y)
{
	const uint8_t reg = 0x02; /* TD_STATUS, then P1_XH, P1_XL, P1_YH, P1_YL */
	uint8_t b[5];
	*down = false;
	if (!s_dev || i2c_master_transmit_receive(s_dev, &reg, 1, b, sizeof b, 50) != ESP_OK) return false;
	const int n = b[0] & 0x0f;
	if (n < 1 || n > 2) return true;
	/* raw X runs along the short side (0..319), raw Y along the long side (0..479) */
	const int rx = (b[1] & 0x0f) << 8 | b[2], ry = (b[3] & 0x0f) << 8 | b[4];
	const int sy = LCD_H - 1 - rx;
	*x = ry < 0 ? 0 : ry >= LCD_W ? LCD_W - 1 : ry;
	*y = sy < 0 ? 0 : sy >= LCD_H ? LCD_H - 1 : sy;
	*down = true;
	return true;
}

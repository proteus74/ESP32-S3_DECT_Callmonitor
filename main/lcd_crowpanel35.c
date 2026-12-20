/* SPDX-License-Identifier: GPL-3.0-or-later */
/* CrowPanel 3.5" display (lcd.h). Pins and init sequence from the tested PC_Info_Panel driver (itself from the
 * LovyanGFX CrowPanel_35 profile and Panel_ILI9488). */
#include "lcd.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_i80.h"
#include "esp_lcd_panel_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define PIN_WR GPIO_NUM_18
#define PIN_RD GPIO_NUM_48
#define PIN_DC GPIO_NUM_45
#define PIN_BL GPIO_NUM_46
static const int PIN_DATA[16] = {47, 21, 14, 13, 12, 11, 10, 9, 3, 8, 16, 15, 7, 6, 5, 4};

#define CHUNK_LINES 16
#define CHUNK_BYTES (LCD_W * CHUNK_LINES * 2)

static esp_lcd_panel_io_handle_t s_io;
static uint16_t *s_dma;
static SemaphoreHandle_t s_done;

static bool on_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ev, void *ctx)
{
	(void)io, (void)ev, (void)ctx;
	BaseType_t woken = pdFALSE;
	xSemaphoreGiveFromISR(s_done, &woken);
	return woken == pdTRUE;
}

static void cmd(uint8_t c, const uint8_t *data, size_t len)
{
	ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(s_io, c, data, len));
}

static void set_window(int x, int y, int w, int h)
{
	const int x2 = x + w - 1, y2 = y + h - 1;
	const uint8_t ca[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(x2 >> 8), (uint8_t)x2};
	const uint8_t pa[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y2 >> 8), (uint8_t)y2};
	cmd(0x2A, ca, 4);
	cmd(0x2B, pa, 4);
}

/* the DMA buffer (w*rows pixels) to the window; waits until it is out */
static void push(int x, int y, int w, int rows)
{
	set_window(x, y, w, rows);
	ESP_ERROR_CHECK(esp_lcd_panel_io_tx_color(s_io, 0x2C, s_dma, (size_t)w * rows * 2));
	xSemaphoreTake(s_done, portMAX_DELAY);
}

void lcd_init(void)
{
	s_done = xSemaphoreCreateBinary();

	/* RD is unused (write only) but must idle high */
	const gpio_config_t rd = {.pin_bit_mask = 1ULL << PIN_RD, .mode = GPIO_MODE_OUTPUT};
	gpio_config(&rd);
	gpio_set_level(PIN_RD, 1);

	esp_lcd_i80_bus_config_t bus_cfg = {
		.dc_gpio_num = PIN_DC,
		.wr_gpio_num = PIN_WR,
		.clk_src = LCD_CLK_SRC_DEFAULT,
		.bus_width = 16,
		.max_transfer_bytes = CHUNK_BYTES,
		.dma_burst_size = 64,
	};
	for (int i = 0; i < 16; i++) bus_cfg.data_gpio_nums[i] = PIN_DATA[i];
	esp_lcd_i80_bus_handle_t bus;
	ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_cfg, &bus));

	const esp_lcd_panel_io_i80_config_t io_cfg = {
		.cs_gpio_num = GPIO_NUM_NC,
		.pclk_hz = 20 * 1000 * 1000,
		.trans_queue_depth = 4,
		.on_color_trans_done = on_trans_done,
		.lcd_cmd_bits = 8, /* on a 16-bit bus each command/parameter byte */
		.lcd_param_bits = 8, /* occupies D7..D0 of its own bus cycle */
		.dc_levels = {.dc_data_level = 1},
	};
	ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(bus, &io_cfg, &s_io));

	s_dma = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	assert(s_dma);

	cmd(0x01, NULL, 0); /* software reset */
	vTaskDelay(pdMS_TO_TICKS(150));
	static const uint8_t pwctr1[] = {0x17, 0x15}, pwctr2[] = {0x41}, vmctr[] = {0x00, 0x12, 0x80}, frmctr1[] = {0xA0},
			     invctr[] = {0x02}, dfunctr[] = {0x02, 0x22, 0x3B}, etmod[] = {0xC6},
			     adjctl3[] = {0xA9, 0x51, 0x2C, 0x82};
	cmd(0xC0, pwctr1, sizeof pwctr1);
	cmd(0xC1, pwctr2, sizeof pwctr2);
	cmd(0xC5, vmctr, sizeof vmctr);
	cmd(0xB1, frmctr1, sizeof frmctr1);
	cmd(0xB4, invctr, sizeof invctr);
	cmd(0xB6, dfunctr, sizeof dfunctr);
	cmd(0xB7, etmod, sizeof etmod);
	cmd(0xF7, adjctl3, sizeof adjctl3);
	cmd(0x11, NULL, 0); /* sleep out */
	vTaskDelay(pdMS_TO_TICKS(120));
	cmd(0x38, NULL, 0); /* idle mode off */
	static const uint8_t colmod[] = {0x55}; /* 16 bits per pixel */
	static const uint8_t madctl[] = {0x6C}; /* MV|MX|MH|BGR: landscape */
	cmd(0x3A, colmod, 1);
	cmd(0x36, madctl, 1);
	cmd(0x20, NULL, 0); /* inversion off */
	lcd_fill(0, 0, LCD_W, LCD_H, 0);
	cmd(0x29, NULL, 0); /* display on */
	vTaskDelay(pdMS_TO_TICKS(20));

	const ledc_timer_config_t tcfg = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT,
					  .timer_num = LEDC_TIMER_0, .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK};
	ESP_ERROR_CHECK(ledc_timer_config(&tcfg));
	const ledc_channel_config_t ccfg = {.gpio_num = PIN_BL, .speed_mode = LEDC_LOW_SPEED_MODE,
					    .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0};
	ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
}

static bool inside(int x, int y, int w, int h)
{
	return x >= 0 && y >= 0 && w > 0 && h > 0 && x + w <= LCD_W && y + h <= LCD_H;
}

void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
	if (!inside(x, y, w, h)) return;
	const int lines = CHUNK_LINES * LCD_W / w; /* rows per chunk at this width */
	const int n = w * (lines < h ? lines : h);
	for (int i = 0; i < n; i++) s_dma[i] = color;
	for (int r = 0; r < h; r += lines) push(x, y + r, w, h - r < lines ? h - r : lines);
}

void lcd_blit(int x, int y, int w, int h, const uint16_t *px)
{
	if (!inside(x, y, w, h)) return;
	const int lines = CHUNK_LINES * LCD_W / w;
	for (int r = 0; r < h; r += lines) {
		const int rows = h - r < lines ? h - r : lines;
		if (px != s_dma) memcpy(s_dma, px + (size_t)r * w, (size_t)rows * w * 2);
		push(x, y + r, w, rows);
	}
}

uint16_t *lcd_buf(void)
{
	return s_dma;
}

void lcd_backlight(uint8_t percent)
{
	if (percent > 100) percent = 100;
	ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, percent * 255u / 100u);
	ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

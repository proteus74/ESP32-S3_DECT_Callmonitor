/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The CrowPanel 3.5" display: ILI9488, 480x320 landscape, on a 16-bit i80 bus. Pixels are RGB565 (R in bits 15-11).
 * Call everything from one task; lcd_init() puts the bus interrupt on the core it runs on. */
#pragma once
#include <stdint.h>

#define LCD_W 480
#define LCD_H 320

void lcd_init(void);
void lcd_fill(int x, int y, int w, int h, uint16_t color);
/* px: w*h pixels, row-major, tightly packed */
void lcd_blit(int x, int y, int w, int h, const uint16_t *px);
/* The driver's DMA buffer (LCD_W * 16 pixels): render into it and lcd_blit() it without a copy (at most 16 rows of
 * LCD_W, or the same pixel count at another width). lcd_fill() overwrites it. */
uint16_t *lcd_buf(void);
void lcd_backlight(uint8_t percent);

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
	return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

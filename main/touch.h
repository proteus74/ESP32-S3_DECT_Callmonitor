/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The CrowPanel 3.5" touch (FT6236, I2C), in display coordinates (0..LCD_W-1, 0..LCD_H-1, landscape). */
#pragma once
#include <stdbool.h>

bool touch_init(void);
/* false on an I2C error; *down: a finger is on the panel, then *x / *y */
bool touch_read(bool *down, int *x, int *y);

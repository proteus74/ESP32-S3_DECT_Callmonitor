/* SPDX-License-Identifier: GPL-3.0-or-later */
/* No display on this board (ui.h). */
#include "ui.h"

void ui_start(void) {}
void ui_status(const char *text) { (void)text; }
void ui_call(const char *number, bool withheld, const char *name) { (void)number, (void)withheld, (void)name; }
void ui_alerting(bool on) { (void)on; }
void ui_call_end(void) {}
void ui_time_valid(void) {}

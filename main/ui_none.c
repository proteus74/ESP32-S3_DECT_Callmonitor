/* SPDX-License-Identifier: GPL-3.0-or-later */
/* No display on this board (ui.h). */
#include "ui.h"

void ui_start(const struct ui_store *store) { (void)store; }
void ui_link(bool ok) { (void)ok; }
void ui_pairing(enum ui_pair state) { (void)state; }
void ui_note(const char *text) { (void)text; }
void ui_call(const char *number, bool withheld, const char *name) { (void)number, (void)withheld, (void)name; }
void ui_alerting(bool on) { (void)on; }
void ui_call_end(void) {}
void ui_missed(const char *number, bool withheld, const char *name, time_t t) { (void)number, (void)withheld, (void)name, (void)t; }
void ui_time_valid(void) {}
bool ui_command(const char *line)
{
	(void)line;
	return false;
}
enum ui_req ui_take_request(char pin[9])
{
	(void)pin;
	return UI_REQ_NONE;
}

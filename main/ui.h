/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The display (boards with CONFIG_DECT_PANEL_*; ui_none.c otherwise): a clock, and the caller with a ringing bell
 * while a call rings. The calls only copy the state; a task on core 0 draws. Safe from any task. */
#pragma once
#include <stdbool.h>

void ui_start(void);
/* the line under the clock, e.g. "Suche Basis ..." */
void ui_status(const char *text);
/* a call rings: number ("" if not sent), withheld (CLIR), name ("" if not sent), UTF-8 */
void ui_call(const char *number, bool withheld, const char *name);
/* the base's ring cadence (<<SIGNAL>> alerting on / off): the bell swings while on */
void ui_alerting(bool on);
/* the call is over: back to the clock */
void ui_call_end(void);
/* the system time is now valid (set from the base or by hand): the clock shows it */
void ui_time_valid(void);

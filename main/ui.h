/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The display (boards with CONFIG_DECT_PANEL_*; ui_none.c otherwise): a clock with a link symbol, the caller with a
 * ringing bell while a call rings, a pairing assistant while the handset is not registered, and a touch menu (date
 * and time format, phonebook, unpair). The ui_* state calls only copy state; a task on core 0 draws. Safe from any
 * task. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <time.h>

/* persistent storage for the display's settings and phonebook (NVS blobs; get: false if missing or another size) */
struct ui_store {
	bool (*get)(const char *key, void *v, size_t len);
	bool (*put)(const char *key, const void *v, size_t len);
};
void ui_start(const struct ui_store *store);

/* locked to the base (false: searching; the display shows the link symbol in red and an error line) */
void ui_link(bool ok);

/* registration, for the pairing assistant */
enum ui_pair {
	UI_PAIRED,          /* registered: the clock */
	UI_PAIR_SEARCH,     /* not registered, looking for a base */
	UI_PAIR_WAIT_OPEN,  /* base found, its registration window is closed */
	UI_PAIR_RUNNING,    /* registering */
	UI_PAIR_FAILED,     /* the last attempt failed, the next one waits */
};
void ui_pairing(enum ui_pair state);
/* a line for the pairing assistant, e.g. after unpairing ("" clears it) */
void ui_note(const char *text);

/* a call rings: number ("" if not sent), withheld (CLIR), name ("" if not sent), UTF-8. Again during the same call:
 * the caller is updated (the name may come later). */
void ui_call(const char *number, bool withheld, const char *name);
/* the base's ring cadence (<<SIGNAL>> alerting on / off): the bell swings while on */
void ui_alerting(bool on);
/* the call is over: back to the clock */
void ui_call_end(void);
/* a call nobody answered (the base's missed call notification): into the missed calls list, t: when it rang */
void ui_missed(const char *number, bool withheld, const char *name, time_t t);
/* the system time is now valid (set from the base or by hand): the clock shows it */
void ui_time_valid(void);

/* requests from the touch menu to the DECT task, taken (and cleared) by it */
enum ui_req {
	UI_REQ_NONE,
	UI_REQ_UNPAIR, /* end the registration at the base and forget it here */
	UI_REQ_PIN,    /* the PIN for the next registration: pin */
};
enum ui_req ui_take_request(char pin[9]);

/* a console command for the display's task: "pb" (list), "pb add <number> <name ...>", "pb del <number>"; it logs
 * the result. False: no display on this board. */
bool ui_command(const char *line);

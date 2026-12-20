/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* sdr_console: the USB-Serial-JTAG FIFO, written directly (sdr_os.h). With CONFIG_ESP_CONSOLE_UART: the UART0 FIFO
 * instead (boards whose USB port is a USB-UART bridge); it never loses its host, the packet logic does nothing. */

#include <stdio.h>
#include <stdlib.h>

#include "sdkconfig.h"
#include "sdr_os.h"

#if CONFIG_ESP_CONSOLE_UART
#include "hal/uart_ll.h"
#define CON_UART                         UART_LL_GET_HW(0)
#define usb_serial_jtag_ll_txfifo_writable() (uart_ll_get_txfifo_len(CON_UART) > 0U)
#define usb_serial_jtag_ll_txfifo_flush()    ((void)0)
static inline uint32_t con_uart_write(const uint8_t *b, uint32_t n)
{
	const uint32_t room = uart_ll_get_txfifo_len(CON_UART);
	if (n > room) n = room;
	uart_ll_write_txfifo(CON_UART, b, n);
	return n;
}
static inline uint32_t con_uart_read(uint8_t *b, uint32_t max)
{
	uint32_t n = uart_ll_get_rxfifo_len(CON_UART);
	if (n > max) n = max;
	if (n) uart_ll_read_rxfifo(CON_UART, b, n);
	return n;
}
#define usb_serial_jtag_ll_write_txfifo(b, n) con_uart_write((const uint8_t *)(b), (n))
#define usb_serial_jtag_ll_read_rxfifo(b, n)  con_uart_read((uint8_t *)(b), (n))
#else
#include "hal/usb_serial_jtag_ll.h"
#endif

#define CON_PACKET  64U     /* USB full-speed bulk packet = the FIFO size */
#define CON_GONE_US 500000U /* FIFO full this long: the host is gone */
#define CON_LINE    160U    /* stack buffer of sdr_console_vprintf() */

static SDR_MUTEX_DEFINE(con_mutex);
static bool con_dropped;       /* a byte of the current write was dropped */
static uint32_t con_pkt;       /* bytes in the packet being filled */
static bool con_last_full;     /* the last packet went out full: the transfer needs an empty packet */
static bool con_gone;

/* The log hook may still run from an interrupt or with the scheduler stopped: no lock there. */
static bool con_lock(void)
{
	if (xPortInIsrContext() || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return false;
	sdr_mutex_lock(&con_mutex);
	return true;
}

static void con_unlock(bool locked)
{
	if (locked) sdr_mutex_unlock(&con_mutex);
}

/* Room for one byte; false (host gone) after CON_GONE_US without room. esp_timer clock: a task may change core
 * while it waits. */
static ALWAYS_INLINE bool con_room(void)
{
	int64_t t0;
	uint32_t waited;

	if (usb_serial_jtag_ll_txfifo_writable()) return true;
	if (con_gone) return false;
	t0 = esp_timer_get_time();
	do {
		waited = (uint32_t)(esp_timer_get_time() - t0);
		if (usb_serial_jtag_ll_txfifo_writable()) return true;
	} while (waited < CON_GONE_US);
	con_gone = true;
	return false;
}

static ALWAYS_INLINE void con_flush(void)
{
	usb_serial_jtag_ll_txfifo_flush();
	con_pkt = 0U;
}

static ALWAYS_INLINE void con_put(uint8_t c)
{
	if (!con_room()) {
		con_dropped = true;
		return;
	}
	usb_serial_jtag_ll_write_txfifo(&c, 1);
	/* The hardware sends a full FIFO by itself. */
	con_last_full = ++con_pkt == CON_PACKET;
	if (con_last_full) con_pkt = 0U;
	if (c != '\n') return;
	if (con_pkt > 0U) {
		con_flush();
	} else if (con_last_full) {
		/* The packet before went out full: an empty packet ends the transfer. */
		if (con_room()) con_flush();
		con_last_full = false;
	}
}

IRAM_ATTR int sdr_console_write(const char *buf, size_t len)
{
	bool locked = con_lock();

	if (con_gone && usb_serial_jtag_ll_txfifo_writable()) {
		con_gone = false;
		con_pkt = 0U;
		con_last_full = false;
	}
	for (size_t i = 0; i < len; i++) {
		if (buf[i] == '\n') con_put('\r');
		con_put((uint8_t)buf[i]);
	}
	const bool dropped = con_dropped;
	con_dropped = false;
	con_unlock(locked);
	return dropped ? -1 : 0;
}

void sdr_console_sync(void)
{
	bool locked = con_lock();

	if (con_gone && usb_serial_jtag_ll_txfifo_writable()) con_gone = false;
	if (!con_gone) {
		con_flush();
		if (con_room()) con_flush();
		con_last_full = false;
	}
	con_unlock(locked);
}

int sdr_console_vprintf(const char *fmt, va_list ap)
{
	char line[CON_LINE];
	va_list again;
	int n;

	va_copy(again, ap);
	n = vsnprintf(line, sizeof(line), fmt, ap);
	if (n >= 0 && (size_t)n < sizeof(line)) {
		(void)sdr_console_write(line, (size_t)n);
	} else if (n >= 0) {
		/* Longer than the stack buffer: format it again on the heap, so the line stays whole. */
		char *big = malloc((size_t)n + 1U);

		if (big != NULL) {
			(void)vsnprintf(big, (size_t)n + 1U, fmt, again);
			(void)sdr_console_write(big, (size_t)n);
			free(big);
		} else {
			(void)sdr_console_write(line, sizeof(line) - 1U);
			(void)sdr_console_write("\n", 1U);
		}
	}
	va_end(again);
	return n;
}

int sdr_console_printf(const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = sdr_console_vprintf(fmt, ap);
	va_end(ap);
	return n;
}

int sdr_console_getc(void)
{
	uint8_t c;

	return usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1U ? c : -1;
}

size_t sdr_console_write_raw(const void *buf, size_t len)
{
	bool locked = con_lock();
	size_t n = 0;

	if (usb_serial_jtag_ll_txfifo_writable()) {
		con_gone = false;
		n = (size_t)usb_serial_jtag_ll_write_txfifo(buf, (uint32_t)len);
		usb_serial_jtag_ll_txfifo_flush();
		con_pkt = 0U;
		con_last_full = false;
	}
	con_unlock(locked);
	return n;
}

size_t sdr_console_read(void *buf, size_t max)
{
	return usb_serial_jtag_ll_read_rxfifo(buf, (uint32_t)max);
}

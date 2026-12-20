/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <errno.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "dect_phy.h"
#include "radio_tx.h"
#include "sdr_os.h"

#define TX_AMP  300.0f
#define TX_RAMP 40
#define TX_PAD  256

extern int32_t esp_sdr_fofs_khz;
static int16_t *s_iq;
static uint32_t s_mhz;

void rtx_init(int16_t *iq_scratch)
{
	s_iq = iq_scratch;
}

uint32_t rtx_set_carrier(uint32_t carrier_khz)
{
	const int32_t khz = (int32_t)carrier_khz + RTX_LO_OFS_KHZ;
	s_mhz = (uint32_t)((khz + 500) / 1000);
	esp_sdr_fofs_khz = khz - (int32_t)s_mhz * 1000;
	return s_mhz;
}

size_t rtx_make(const uint8_t a[8], uint32_t *out)
{
	uint8_t bits[DECT_P32_BITS / 8 + 1];
	const unsigned nb = dect_packet_build(bits, false /* PP sync */, a, NULL);
	(void)s_iq;
	return dect_gfsk_mod_packed(bits, nb, RTX_FS, (float)DECT_DEVIATION_HZ, -1e3f * RTX_LO_OFS_KHZ, TX_AMP, TX_RAMP,
				    out, RTX_MAX);
}

size_t rtx_make32(const uint8_t a[8], const uint8_t *b41, uint32_t *out)
{
	uint8_t bits[DECT_P32_BITS / 8 + 1];
	const unsigned nb = dect_packet_build(bits, false /* PP sync */, a, b41);
	return dect_gfsk_mod_packed(bits, nb, RTX_FS, (float)DECT_DEVIATION_HZ, -1e3f * RTX_LO_OFS_KHZ, TX_AMP, TX_RAMP,
				    out, RTX_MAX32);
}

int rtx_fire(const uint32_t *wave, size_t n, uint32_t target, uint32_t *open_us)
{
	const uint32_t t0 = sdr_cycles32();
	int rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, s_mhz);
	if (open_us) *open_us = sdr_cycles_to_us(sdr_cycles32() - t0);
	if (rc != 0 && rc != -ERANGE) return rc;
	size_t cap;
	esp_sdr_tx_cpu_own();
	memcpy(esp_sdr_tx_loop_buf(0, &cap), wave, n * sizeof(uint32_t));
	memset(esp_sdr_tx_loop_buf(1, &cap), 0, TX_PAD * sizeof(uint32_t));
	memset(esp_sdr_tx_loop_buf(2, &cap), 0, TX_PAD * sizeof(uint32_t));
	const size_t counts[3] = {n, TX_PAD, TX_PAD};
	rc = esp_sdr_tx_fire_frame(counts, target);
	esp_sdr_tx_loop_end_on(s_mhz);
	return rc;
}

uint32_t *rtx_bank1(void)
{
	size_t cap;
	return esp_sdr_tx_loop_buf(1, &cap);
}

/* bank 0 lead-in before the first bank-1 sample, in 40 MS/s samples */
#define B1_LEAD_SAMPLES (TX_PAD + 14 + 548) /* + 548: measured with an SDR against a bank-0 burst (13.7 us) */

int rtx_fire_b1(size_t n, uint32_t target)
{
	int rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, s_mhz);
	if (rc != 0 && rc != -ERANGE) return rc;
	size_t cap;
	esp_sdr_tx_cpu_own();
	memset(esp_sdr_tx_loop_buf(0, &cap), 0, TX_PAD * sizeof(uint32_t));
	memset(esp_sdr_tx_loop_buf(2, &cap), 0, TX_PAD * sizeof(uint32_t));
	const size_t counts[3] = {TX_PAD, n, TX_PAD};
	/* 40 MS/s = 6 CPU cycles per sample at 240 MHz */
	rc = esp_sdr_tx_fire_frame(counts, target - B1_LEAD_SAMPLES * 6u);
	esp_sdr_tx_loop_end_on(s_mhz);
	return rc;
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* One DECT burst out of the S3 DAC: waveform making and a timed fire in its own TX session. */
#ifndef RADIO_TX_H_
#define RADIO_TX_H_
#include <stddef.h>
#include <stdint.h>

#define RTX_FS      40e6f
#define RTX_MAX     3600           /* samples of one P00 at 40 MS/s, with margin */
#define RTX_MAX32   15000          /* samples of one P32 + Z (424 bits, full slot) at 40 MS/s, with margin; bank max 16380 */
#define RTX_LO_OFS_KHZ 2000        /* LO 2 MHz above the carrier (RX and TX alike) */

/* iq_scratch: 2 * RTX_MAX int16. */
void rtx_init(int16_t *iq_scratch);
/* Carrier for both directions: sets the LO (whole MHz + kHz) used by rtx_fire and returned for RX tuning. */
uint32_t rtx_set_carrier(uint32_t carrier_khz);
/* A PP P00 packet (handset firmware: PP sync word) with A-field a into out (RTX_MAX words). Returns the sample count. */
size_t rtx_make(const uint8_t a[8], uint32_t *out);
/* A PP P32 packet: A-field a, B+X field b41 (see dect_bfield_make), into out (RTX_MAX32 words). */
size_t rtx_make32(const uint8_t a[8], const uint8_t *b41, uint32_t *out);
/* DAC bank 1: not touched by plain RX captures (only by multi-bank spans), so a wave can be made in place there
 * and fired by rtx_fire_b1 without a copy. */
uint32_t *rtx_bank1(void);
/* Fire the wave already in bank 1 (n words) so that its first sample goes out at target. */
int rtx_fire_b1(size_t n, uint32_t target);
/* Open a TX session, stage, fire the first sample at target (cycle count), close back to RX. */
int rtx_fire(const uint32_t *wave, size_t n, uint32_t target, uint32_t *open_us);
#endif

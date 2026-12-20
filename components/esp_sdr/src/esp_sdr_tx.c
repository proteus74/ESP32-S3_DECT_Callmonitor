/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here.
 *
 * Transmit: power ladder, the DAC session and the staged three-bank frame fired at a CPU cycle.
 */

#include <errno.h>
#include <math.h>

/* Upstream helper, used unmodified. */
#include "rx_lo.h"

#include "esp_sdr_priv.h"

/* One physical LO selector feeds both mixers; named for the transmit side. */
#define tx_lo_select rx_lo_select

/* Vendor TX power ladder (phy_tx_gain.o .rodata): gain memory index, baseband gain code and target power,
 * strongest first. esp_sdr_tx_set_gain() counts the other way, 0 = weakest. */
static const struct {
	uint8_t gain;
	uint16_t bb;
	int16_t power;
} tx_ladder[] = {
	{127, 0x0a0, 48},  {127, 0x020, 40},  {127, 0x100, 32},  {127, 0x080, 24},
	{127, 0x000, 16},  {111, 0x000, 12},  {95, 0x000, 6},    {107, 0x000, 0},
	{119, 0x000, -7},  {87, 0x000, -16},  {115, 0x000, -30}, {82, 0x000, -53},
	{81, 0x000, -63},  {49, 0x000, -78},  {48, 0x000, -99},  {32, 0x000, -110},
	{16, 0x000, -124}, {0, 0x000, -148},
};
#define TX_GAIN_INDEX_MAX ((int)ARRAY_SIZE(tx_ladder) - 1)
/* Weakest step by default; raise deliberately, with the attenuated link connected. */
#define TX_GAIN_DEFAULT_INDEX 0

static int tx_gain_index = TX_GAIN_DEFAULT_INDEX;

/* Ladder step 0 (weakest) .. TX_GAIN_INDEX_MAX into gain memory slot 0. */
static void tx_gain_apply(int step)
{
	force_tx_gain(tx_ladder[TX_GAIN_INDEX_MAX - step].gain,
		      tx_ladder[TX_GAIN_INDEX_MAX - step].bb, 0);
}

void esp_sdr_tx_prepare(void)
{
	uint32_t settle = esp_sdr_fastlock_is_on() ? esp_sdr_retune_settle_us() : esp_sdr_turn_settle_us;

	esp_sdr_tx_front_end();
	sdr_busy_wait_us(settle);
}

void esp_sdr_tx_front_end(void)
{
	if (esp_sdr_turn_retune) esp_sdr_tune();
	rom_pbus_workmode();
	rom_pbus_xpd_rx_on(0);
	rom_pbus_xpd_tx_on(1);
	tx_gain_apply(tx_gain_index);
	/* esp_sdr_tune() leaves the 5/6 LO divider off: select it after TX setup, or the divider band goes out at 6/5. */
	regi2c_enter_critical();
	tx_lo_select(esp_sdr_lo_divided());
	regi2c_exit_critical();
	/* Without a frame in flight the MAC never enables TX on its own. */
	force_txon_mode(1, 0, 0);
}

int esp_sdr_tx_set_gain(int index)
{
	if (index < 0 || index > TX_GAIN_INDEX_MAX) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	tx_gain_index = index;
	sdr_mutex_unlock(&esp_sdr_lock);
	return 0;
}

uint32_t esp_sdr_tx_rate_hz(enum esp_sdr_rate rate)
{
	switch (rate) {
	case ESP_SDR_RATE_80MSPS:
		return 80000000U;
	case ESP_SDR_RATE_40MSPS:
		return 40000000U;
	default:
		return 0U;
	}
}

#define ESP_SDR_TX_BANK_COUNT 3U

static enum esp_sdr_rate dac_rate;
static uint32_t dac_usage, dac_saved;

/* Hand the dump bank back to the CPU: the engine only sees bank writes made while the CPU owns it. */
static inline void dac_cpu_own(void)
{
	REG_WRITE(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG, dac_saved);
}

int esp_sdr_dac_begin(enum esp_sdr_rate rate)
{
	if (esp_sdr_tx_rate_hz(rate) == 0U || esp_sdr_bank_usage(&dac_usage) != 0) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	dac_rate = rate;
	esp_sdr_tx_prepare();
	dac_saved = REG_READ(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG);
	return 0;
}

uint32_t *esp_sdr_dac_buf(int idx, size_t *words)
{
	*words = DUMP_BANK_SIZE / sizeof(uint32_t);
	if (idx == 1) return (uint32_t *)__esp_sdr_bank1_start;
	if (idx == 2) return __esp_sdr_bank0_start;
	return (uint32_t *)__esp_sdr_bank_start;
}

/* Out of line (flash), as the fire code was measured with. */
static SDR_NOINLINE uint32_t dac_bank_select_value(int idx)
{
	uint32_t usage = idx == 0 ? dac_usage :
		(idx == 2 ? BIT(0) : BIT(1)) << SENSITIVE_INTERNAL_SRAM_MAC_DUMP_USAGE_S;

	return (dac_saved & ~SENSITIVE_INTERNAL_SRAM_MAC_DUMP_USAGE_M) | usage;
}

void esp_sdr_dac_end(void)
{
	REG_WRITE(DAC_TRIG_REG, 0);
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG, dac_saved);
	esp_sdr_rx_resume();
	sdr_mutex_unlock(&esp_sdr_lock);
}

uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words)
{
	if (bank < 0 || (unsigned int)bank >= ESP_SDR_TX_BANK_COUNT) return NULL;
	return esp_sdr_dac_buf(bank, words);
}

/* Give the CPU ownership of the DAC banks before filling a bank that is fired later; else only the carrier
 * radiates. */
void esp_sdr_tx_cpu_own(void)
{
	dac_cpu_own();
}

void esp_sdr_tx_loop_end(void)
{
	esp_sdr_dac_end();
}

/* The staged frame fired at computed cycles */

/* The exact wait to t, the trigger write, the cycle after it. */
static ALWAYS_INLINE uint32_t staged_fire(uint32_t t, uint32_t ctrl, uint32_t go)
{
	uint32_t fired;

	sdr_wait_cycle(t);
	REG_WRITE(DAC_TRIG_REG, go);
	fired = sdr_cycles32();
	REG_WRITE(DAC_TRIG_REG, ctrl);
	return fired;
}

/* A seam, interrupts masked: exact wait to arm_at, poll DONE (bounded turns), then bank select and the two arming
 * writes. One asm block so both seams run the same instructions from the wait to the arming end. False after
 * `turns` turns without DONE. */
_Static_assert(DUMP_CTRL_DONE == BIT(18), "staged_rearm tests bit 18");
static ALWAYS_INLINE bool staged_rearm(uint32_t arm_at, uint32_t turns, uint32_t bank, uint32_t ctrl,
				       uint32_t t, uint32_t go)
{
	uint32_t v, w, d = 0U, a = 0U;

	__asm__ __volatile__("rsr.ccount %[w]\n\t"
			     "sub %[w], %[at], %[w]\n\t"
			     "loopgtz %[w], 0f\n\t"
			     "_nop\n"
			     "0:\n"
			     "1:\n\t"
			     "memw\n\t"
			     "l32i %[v], %[trig], 0\n\t"
			     "bbsi %[v], 18, 2f\n\t"
			     "addi %[n], %[n], -1\n\t"
			     "bnez %[n], 1b\n\t"
			     "j 3f\n"
			     "2:\n\t"
			     "rsr.ccount %[d]\n\t"
			     "movi %[v], 0\n\t"
			     "memw\n\t"
			     "s32i %[bank], %[sel], 0\n\t"
			     "memw\n\t"
			     "s32i %[v], %[trig], 0\n\t"
			     "memw\n\t"
			     "s32i %[ctrl], %[trig], 0\n\t"
			     "rsr.ccount %[a]\n"
			     "3:\n\t"
			     : [n] "+a"(turns), [v] "=&a"(v), [w] "=&a"(w), [d] "+a"(d), [a] "+a"(a)
			     : [at] "a"(arm_at), [trig] "a"(DAC_TRIG_REG),
			       [sel] "a"(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG), [bank] "a"(bank), [ctrl] "a"(ctrl),
			       [t] "a"(t), [go] "a"(go)
			     : "memory");
	return turns != 0U;
}

/* Bank 0: the exact wait to arm_at, bank select and the two arming writes; the cycle after them. */
static ALWAYS_INLINE uint32_t staged_arm_at(uint32_t arm_at, uint32_t bank, uint32_t ctrl)
{
	uint32_t v, w, a = 0U;

	__asm__ __volatile__("rsr.ccount %[w]\n\t"
			     "sub %[w], %[at], %[w]\n\t"
			     "loopgtz %[w], 0f\n\t"
			     "_nop\n"
			     "0:\n\t"
			     "memw\n\t"
			     "l32i %[v], %[trig], 0\n\t"
			     "beq %[v], %[v], 2f\n\t"
			     "_nop\n"
			     "2:\n\t"
			     "rsr.ccount %[w]\n\t"
			     "movi %[v], 0\n\t"
			     "memw\n\t"
			     "s32i %[bank], %[sel], 0\n\t"
			     "memw\n\t"
			     "s32i %[v], %[trig], 0\n\t"
			     "memw\n\t"
			     "s32i %[ctrl], %[trig], 0\n\t"
			     "rsr.ccount %[a]\n"
			     : [v] "=&a"(v), [w] "=&a"(w), [a] "+a"(a)
			     : [at] "a"(arm_at), [trig] "a"(DAC_TRIG_REG),
			       [sel] "a"(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG), [bank] "a"(bank), [ctrl] "a"(ctrl)
			     : "memory");
	return a;
}

/* The staged frame: bank i triggers at T_i = target_cycle + 20 us (+ the banks before and their seams) and is
 * armed 20 us before (the DAC starts at the arming write), so the first sample goes out at target_cycle. Each
 * coarse spin ends 2 us early, then interrupts are masked. target_cycle must be more than 2 us ahead. */
__attribute__((noinline, section(".iram1.sdr_fire")))
static int fire_frame_exact(const size_t counts[3], uint32_t target_cycle)
{
	const uint32_t rate_hz = esp_sdr_tx_rate_hz(dac_rate);
	const uint32_t cps = rate_hz != 0U ? sdr_cycles_per_sec() / rate_hz : 0U;
	const uint32_t guard = sdr_us_to_cycles(20), pre = sdr_us_to_cycles(2);
	const uint32_t timeout = sdr_us_to_cycles(DUMP_TIMEOUT_US);
	const uint32_t rate = dac_rate == ESP_SDR_RATE_80MSPS ? DAC_CTRL_80MSPS : 0U;
	uint32_t ctrl[3], bank[3], fired[3], t = target_cycle + guard;
	bool done = true;

	for (size_t i = 0; i < 3U; i++) {
		if (counts[i] < ESP_SDR_SAMPLES_MIN || counts[i] > ESP_SDR_SAMPLES_MAX || cps == 0U) return -EINVAL;
		ctrl[i] = DUMP_CTRL_RUN | rate | FIELD_PREP(DUMP_CTRL_COUNT, counts[i]);
		bank[i] = dac_bank_select_value((int)i);
	}
	if ((int32_t)(target_cycle - pre - sdr_cycles32()) <= 0) return -ETIME;
	for (size_t i = 0; i < 3U; i++) {
		sdr_irq_state_t key;

		while ((int32_t)(t - guard - pre - sdr_cycles32()) > 0) {
		}
		key = sdr_irq_mask();
		if (i == 0U) {
			(void)staged_arm_at(t - guard, bank[0], ctrl[0]);
		} else {
			done = staged_rearm(t - guard, timeout / 8U, bank[i], ctrl[i], t,
					    ctrl[i] | DUMP_CTRL_TRIGGER);
		}
		if (done) fired[i] = staged_fire(t, ctrl[i], ctrl[i] | DUMP_CTRL_TRIGGER);
		sdr_irq_restore(key);
		if (!done) return -ETIMEDOUT;
		t += counts[i] * cps + (i < 2U ? ESP_SDR_SEAM_CYCLES : 0U);
	}
	/* The last bank plays with interrupts on; wait for its DONE. */
	do {
		done = (REG_READ(DAC_TRIG_REG) & DUMP_CTRL_DONE) != 0U;
	} while (!done && (int32_t)(sdr_cycles32() - fired[2] - timeout) < 0);
	return done ? 0 : -ETIMEDOUT;
}

/* The one fire call of the LTE code (in flash, not timed). */
int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t target_cycle)
{
	return fire_frame_exact(counts, target_cycle);
}

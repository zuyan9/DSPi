/*
 * karaoke_mic.h — Concurrent ES8311 3.5mm analog ADC input for XIAO Karaoke 3A
 *
 * Runs alongside Optical S/PDIF RX (PIO2) and Optical S/PDIF TX (PIO0):
 *   - PIO1 SM 3 runs audio_i2s_rx_clkmaster at 2 * audio_base_divider_16_8(Fs),
 *     driving ES8311 SCLK (GPIO 2) and LRCK (GPIO 3) and sampling ASDOUT (GPIO 4).
 *   - Because both PIO1 SM 3 (ES8311 I2S RX) and PIO0 SM 0 (S/PDIF TX) divide
 *     from sys_clk by the exact same 256*Fs factor, and soft_vcxo locks sys_clk
 *     to the incoming Optical S/PDIF stream, the 3.5mm ADC is 100% sample-rate
 *     synchronous with Optical In and Optical Out (zero clock drift, no ASRC).
 *   - When Optical In is absent/unlocked, standalone fallback mode clocks the
 *     DSPi pipeline directly from the ES8311 DMA ring at 48 kHz so 3.5mm ->
 *     Optical Out keeps working even with no optical source connected.
 */

#ifndef KARAOKE_MIC_H
#define KARAOKE_MIC_H

#include <stdbool.h>
#include <stdint.h>
#include "pico.h"

#ifdef DSPI_KARAOKE_3A

// Input channel index assigned to the ES8311 3.5mm mono ADC in the DSPi matrix
#define KARAOKE_MIC_INPUT_CH      2
#define KARAOKE_MIC_AUX_CH        3
#define KARAOKE_ACTIVE_INPUT_CHS  4

// Delay before entering standalone fallback / optical standby when Optical RX is unlocked
#define KARAOKE_FALLBACK_DELAY_US 600000ull
// Silence holdoff before turning Optical Out dark when Optical In is absent and 3.5mm/USB are idle
#define KARAOKE_STANDBY_IDLE_US   5000000ull

// Diagnostic snapshot (RAM-only, safe to read from USB control handlers)
typedef struct {
    bool     es8311_detected;
    uint16_t es8311_chip_id;      // 0x8311 when detected
    uint8_t  es8311_pga_reg;      // REG 0x14
    uint8_t  es8311_scale_reg;    // REG 0x16
    uint8_t  es8311_adc_vol_reg;  // REG 0x17
    uint16_t ring_fill_frames;
    uint32_t underruns;
    uint32_t overruns;
    bool     fallback_active;
} KaraokeMicDiag;

// Initialize PIO1 SM3 + DMA ch10 (BCK/LRCK clocks) and configure ES8311 over I2C1.
void karaoke_mic_init(uint32_t sample_rate);

// Retune PIO1 SM3 clock divider on sample-rate changes (44.1 / 48 / 96 kHz).
void karaoke_mic_set_rate(uint32_t sample_rate);

// Re-anchor the software read pointer to target latency behind the live DMA write pointer.
void karaoke_mic_reanchor(void);

// Discard queued samples right before prefill starts (used in standalone fallback).
void karaoke_mic_discard_queued(void);

// Hot path (RAM-resident): pull `frames` mono samples from ES8311 into
// buf_in_ext[0] (Input 2, scaled by global_preamp_linear[2]) and zero buf_in_ext[1].
void karaoke_mic_fill_input_bufs(uint32_t frames);

// Hot path (RAM-resident): check if the local ES8311 DMA clock has accumulated
// at least min_frames (from producer_block_bounds) and return the block size to
// process (0 if not yet due), guarding against ring overrun. Used to pace both
// standalone fallback and Optical-ASRC locked blocks at exact 0.000 ppm sync to
// Optical Out with zero extra mic latency.
uint32_t karaoke_mic_pace_block(void);

// Hot path (RAM-resident): standalone 3.5mm producer when Optical RX is absent.
// Zeroes buf_l/buf_r, fills buf_in_ext[0..1], and calls process_input_block().
uint32_t karaoke_mic_poll_standalone(void);

// Standalone fallback state, signal activity & unlock timer helpers (called from main.c)
bool karaoke_mic_is_fallback_active(void);
void karaoke_mic_set_fallback_active(bool active);
void karaoke_mic_note_spdif_unlocked(void);
void karaoke_mic_note_spdif_locked(void);
void karaoke_mic_mark_standby(void);
bool karaoke_mic_fallback_delay_elapsed(void);
// Returns true if 3.5mm analog audio above wake threshold (-60 dBFS) was seen recently;
// when Optical Out is in dark standby, passively drains & scans mic_ring.
bool karaoke_mic_has_signal(void);

// Runtime ES8311 control (deferred from USB vendor command to main loop).
// Returns false if the command queue is full.
bool karaoke_mic_queue_es8311_cmd(uint8_t subcmd, uint8_t arg0, uint8_t arg1);
void karaoke_mic_service(void);

// Read diagnostic snapshot (RAM-only, no I2C access)
void karaoke_mic_get_diag(KaraokeMicDiag *out);

// Pin & I2C peripheral reservation checks for validators
bool karaoke_mic_owns_pin(uint8_t pin);
int  karaoke_mic_i2c_instance(void);

#endif // DSPI_KARAOKE_3A

#endif // KARAOKE_MIC_H

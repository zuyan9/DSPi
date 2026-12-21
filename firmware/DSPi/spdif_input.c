/*
 * spdif_input.c — S/PDIF receiver integration for DSPi
 *
 * Integrates the pico_spdif_rx library into the DSPi audio pipeline.
 * Handles:
 *   - RX lifecycle (start/stop tied to input source switching)
 *   - Audio extraction: FIFO → decode → preamp → buf_l/buf_r → process_input_block
 *   - Clock servo: PI controller adjusting output PIO dividers
 *   - Lock/unlock event handling with mute transitions
 *   - Rate change detection
 */

#include "spdif_input.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "karaoke_mic.h"
#include "karaoke_usb_mix.h"
#include "lg_sound_sync.h"
#include "input_capture_arena.h"
#include "config.h"
#include "dsp_pipeline.h"
#include "usb_audio.h"
#include "spdif_rx.h"

#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "pico/audio_spdif.h"
#include "pico/audio_i2s_multi.h"
#include "adat_output.h"
#include "input_servo.h"
#include "soft_vcxo.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

// ============================================================================
// CONFIGURATION
// ============================================================================

// Clock servo: rate-based + proportional fill trim (mirrors USB feedback controller).
// The divider math and PIO/MCK writes live in input_servo.c (shared with the
// ADAT input's slave clock mode); this module owns lock gating, rate limiting
// (INPUT_SERVO_TICK_US), and the library's rate measurement.

// Rate = decoded blocks between two IRQ-timestamped anchors (spdif_rx_get_block_ref);
// the library's samp_freq_actual carries 100+ ppm of IRQ jitter. Outputs only start
// after spdif_input_seed_servo() has stepped the VCXO from a window of at least
// SERVO_LONG_MIN_US, so the servo never runs on a shorter one. See "Clock Servo".
#define SERVO_LONG_MIN_US   500000ull   // min anchor span (~10 ppm at 5 us IRQ jitter)
#define SERVO_LONG_HALF_US  8000000ull  // anchor rotation half-period

// ============================================================================
// STATE
// ============================================================================

static volatile SpdifInputState spdif_state = SPDIF_INPUT_INACTIVE;

// GPIO the RX library was started on.  Recorded at start so stop() releases
// the right pad even if the live pin config changed while running (the RX
// library's teardown does not reset the GPIO function itself).
static uint8_t spdif_active_data_pin = 0xFF;

// Flags set by DMA IRQ callbacks (minimal ISR work — main loop handles)
static volatile bool spdif_rx_stable_flag = false;
static volatile bool spdif_rx_lost_flag = false;
static volatile uint32_t spdif_rx_detected_rate = 0;

// Statistics
static uint8_t spdif_lock_count = 0;
static uint8_t spdif_loss_count = 0;

// Clock servo state
static uint32_t servo_tick_last_us = 0;
// Set by spdif_input_suspend(): the VCXO keeps its trim until the next start or stop.
static bool     spdif_trim_held = false;
#ifdef DSPI_KARAOKE_3A
static bool     spdif_resume_keep_trim = false;
static float    spdif_lg_gain_cur = 0.0f;   // initialized to 1.0f in spdif_input_start()
#endif
static uint64_t servo_long_us[2];       // dual-anchor timestamps
static uint32_t servo_long_blocks[2];   // dual-anchor decoded-block counts
static bool     servo_long_valid = false;
static float    servo_hz_long = 0.0f;   // count-based long-window rate
#if DSPI_CLOCK_DIAG
static uint32_t servo_long_span_ms = 0; // last long-window anchor span (ms)
#endif

// After lock, let the FIFO build before reading it. Timed rather than counted
// in polls: the poll runs at every main-loop delivery point.
#define LOCK_DEBOUNCE_US  2000u
static uint32_t lock_time_us = 0;
static bool     lock_debounced = false;

// Per-frame live-FIFO validation state (spdif_rx_read_fifo_live() returns
// in-flight DMA words before block-end sync/parity verification).
//   - Single-pass sync + even-parity check on every stereo pair eliminates both
//     0 dBFS rate-change/unlock pops and live-FIFO double-read TOCTOU.
//   - Permissive on IEC 60958 Validity bit (V) to match pico_spdif_rx and avoid
//     muting consumer PCM sources that assert V=1.
//   - Requires 16 consecutive clean frames before fading back in over 16 frames.
#define SPDIF_CLEAN_HOLD_FRAMES   16u
#define SPDIF_CLEAN_FADE_FRAMES   16u
#define SPDIF_CLEAN_READY_STREAK  (SPDIF_CLEAN_HOLD_FRAMES + SPDIF_CLEAN_FADE_FRAMES)
static uint8_t spdif_clean_streak = 0;
#if PICO_RP2350
static float spdif_last_l = 0.0f;
static float spdif_last_r = 0.0f;
#else
static int32_t spdif_last_l = 0;
static int32_t spdif_last_r = 0;
#endif

static inline bool spdif_pair_valid(uint32_t wl, uint32_t wr) {
    if (((wl & 0xFu) != 0xBu && (wl & 0xFu) != 0xFu) || (wr & 0xFu) != 0x7u)
        return false;
    uint32_t vl = wl & 0xFFFFFFF0u;
    uint32_t vr = wr & 0xFFFFFFF0u;
    vl ^= vl >> 1; vl ^= vl >> 2; vl = (vl & 0x11111111u) * 0x11111111u;
    vr ^= vr >> 1; vr ^= vr >> 2; vr = (vr & 0x11111111u) * 0x11111111u;
    return ((vl | vr) & (1u << 28)) == 0u;
}

// ============================================================================
// RATE MAPPING
// ============================================================================

static uint32_t spdif_freq_to_hz(spdif_rx_samp_freq_t freq) {
    switch (freq) {
        case SAMP_FREQ_44100:  return 44100;
        case SAMP_FREQ_48000:  return 48000;
        case SAMP_FREQ_88200:  return 88200;
        case SAMP_FREQ_96000:  return 96000;
        case SAMP_FREQ_176400: return 176400;
        case SAMP_FREQ_192000: return 192000;
        default:               return 0;
    }
}

// Check if a detected rate is supported by DSPi
static bool is_supported_rate(uint32_t rate_hz) {
    return (rate_hz == 44100 || rate_hz == 48000 || rate_hz == 96000);
}

// ============================================================================
// CALLBACKS (called from DMA IRQ — must be minimal)
// ============================================================================

static volatile uint32_t dbg_stable_count = 0;
static volatile uint32_t dbg_lost_count = 0;
static volatile spdif_rx_samp_freq_t dbg_last_freq = SAMP_FREQ_NONE;

static void __not_in_flash_func(on_stable_callback)(spdif_rx_samp_freq_t freq) {
    dbg_stable_count++;
    dbg_last_freq = freq;
    spdif_rx_detected_rate = spdif_freq_to_hz(freq);
    __dmb();
    spdif_rx_stable_flag = true;
}

static void __not_in_flash_func(on_lost_stable_callback)(void) {
    dbg_lost_count++;
    spdif_rx_lost_flag = true;
}

// ============================================================================
// CLOCK SERVO HELPERS
// ============================================================================


// Re-anchor the long-window rate measurement. Call when lock is (re)acquired;
// the library republishes the {count, time} pair every block IRQ.
static void servo_meas_arm(void) {
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    servo_long_us[0] = servo_long_us[1] = t_us;
    servo_long_blocks[0] = servo_long_blocks[1] = blocks;
    servo_long_valid = false;
    servo_hz_long = 0.0f;
}

// Rate over [anchor 0, newest block]; false until the span reaches SERVO_LONG_MIN_US.
static bool servo_meas_long(float *hz) {
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    uint64_t span = t_us - servo_long_us[0];
#if DSPI_CLOCK_DIAG
    servo_long_span_ms = (uint32_t)(span / 1000u);
#endif
    if (span < SERVO_LONG_MIN_US) return false;
    *hz = (float)(blocks - servo_long_blocks[0]) * (float)(SPDIF_BLOCK_SIZE / 2) *
          1e6f / (float)span;
    return true;
}

// ============================================================================
// PUBLIC API
// ============================================================================

void spdif_input_init(void) {
    spdif_state = SPDIF_INPUT_INACTIVE;
    // The receiver's DMA IRQ must preempt its own decode-timeout alarm
    // (default priority); see _spdif_rx_common_end.
    irq_set_priority(DMA_IRQ_0 + PICO_SPDIF_RX_DMA_IRQ, PICO_HIGHEST_IRQ_PRIORITY);
}

void spdif_input_start(void) {
    // Guard against double-start (would panic on resource re-claim)
    if (spdif_state != SPDIF_INPUT_INACTIVE) return;

    // The library's FIFO is in the shared input-capture arena.
    input_arena_claim(INPUT_ARENA_SPDIF);

    // PIO SM assignment:
    //   RP2040: PIO1 SM2 (SM0=PDM, SM1=MCK occupied)
    //   RP2350: PIO2 SM0 (dedicated PIO block)
#if PICO_RP2350
    const uint rx_pio_sm = 0;
#else
    const uint rx_pio_sm = 2;
#endif

    // Run on the GPIO of whichever SPDIF input (1/2/3) is the active source
    spdif_active_data_pin = spdif_rx_active_pin();

    spdif_rx_config_t cfg = {
        .data_pin = spdif_active_data_pin,
        .pio_sm = rx_pio_sm,
        .dma_channel0 = PICO_SPDIF_RX_DMA_CH0,
        .dma_channel1 = PICO_SPDIF_RX_DMA_CH1,
        .alarm_pool = alarm_pool_get_default(),
        .flags = SPDIF_RX_FLAGS_ALL,
    };

    // Set callbacks BEFORE start — the library can fire on_stable from DMA
    // IRQ during spdif_rx_start() if a source is connected and locks fast.
    spdif_rx_set_callback_on_stable(on_stable_callback);
    spdif_rx_set_callback_on_lost_stable(on_lost_stable_callback);

    spdif_rx_start(&cfg);

    spdif_state = SPDIF_INPUT_ACQUIRING;
    spdif_lock_count = 0;
    spdif_loss_count = 0;
    spdif_rx_stable_flag = false;
    spdif_rx_lost_flag = false;
    spdif_rx_detected_rate = 0;
    servo_tick_last_us = time_us_32();
    servo_long_valid = false;  // real re-anchor happens at lock (servo_meas_arm)
    // A resume after spdif_input_suspend() keeps the trim; the lock seed replaces it.
#ifdef DSPI_KARAOKE_3A
    spdif_resume_keep_trim = spdif_trim_held;
    spdif_lg_gain_cur = lg_sound_sync_spdif_gain_target;
#endif
    if (!spdif_trim_held) input_servo_reset();
    spdif_trim_held = false;
    lock_debounced = false;
    spdif_clean_streak = 0;
    spdif_last_l = 0;
    spdif_last_r = 0;

    printf("SPDIF RX: started on GPIO %u\n", spdif_active_data_pin);
}

static void spdif_input_halt(void) {
    spdif_rx_end();
    // The library's teardown leaves the pad muxed to PIO input; reset it
    // so a pin/input switch actually frees the old GPIO (mirrors
    // i2s_input_stop).
    if (spdif_active_data_pin != 0xFF) {
        gpio_set_function(spdif_active_data_pin, GPIO_FUNC_NULL);
        gpio_set_dir(spdif_active_data_pin, GPIO_IN);
        spdif_active_data_pin = 0xFF;
    }
    spdif_state = SPDIF_INPUT_INACTIVE;
    spdif_rx_detected_rate = 0;
    input_arena_release(INPUT_ARENA_SPDIF);
    printf("SPDIF RX: stopped\n");
}

void spdif_input_stop(void) {
    bool active = (spdif_state != SPDIF_INPUT_INACTIVE);
    if (active) spdif_input_halt();
    // Also parks a trim an earlier suspend held, so leaving S/PDIF always ends at nominal.
    if (active || spdif_trim_held) input_servo_reset();
    spdif_trim_held = false;
#ifdef DSPI_KARAOKE_3A
    spdif_resume_keep_trim = false;
#endif
}

void spdif_input_suspend(void) {
    if (spdif_state == SPDIF_INPUT_INACTIVE) return;
    spdif_input_halt();
    spdif_trim_held = true;
}

SpdifInputState spdif_input_get_state(void) {
    return spdif_state;
}

uint32_t spdif_input_get_sample_rate(void) {
    return spdif_rx_detected_rate;
}

bool spdif_input_check_rate_change(void) {
    uint32_t rate = spdif_rx_detected_rate;
    if (rate == 0 || !is_supported_rate(rate)) return false;
    if (rate != audio_state.freq) {
        // Signal rate change to main loop (same mechanism as USB rate change)
        pending_rate = rate;
        __dmb();
        rate_change_pending = true;
        return true;
    }
    return false;
}

// ============================================================================
// MAIN-LOOP POLL (called every iteration when SPDIF is active input)
// ============================================================================

void spdif_input_discard_queued(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED) return;
    // Drain up to 4 passes so a full FIFO + in-flight tail (which caps each
    // count query at SPDIF_RX_FIFO_SIZE) is flushed all the way to live tail.
    for (int pass = 0; pass < 4; pass++) {
        uint32_t left = spdif_rx_get_fifo_count_live() & ~1u;
        if (left == 0) break;
        uint32_t *buf;
        while (left) {   // at most two reads per pass: the FIFO wraps once
            uint32_t n = spdif_rx_read_fifo_live(&buf, left);
            if (n == 0) break;
            left -= n;
        }
    }
    spdif_last_l = 0;
    spdif_last_r = 0;
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
uint32_t spdif_input_poll(void) {
    if (spdif_state == SPDIF_INPUT_INACTIVE)
        return 0;

    // --- Handle lock loss event ---
    if (spdif_rx_lost_flag) {
        spdif_rx_lost_flag = false;
        if (spdif_loss_count < 255) spdif_loss_count++;
        spdif_state = SPDIF_INPUT_RELOCKING;
        spdif_rx_detected_rate = 0;
        servo_tick_last_us = time_us_32();
        lock_debounced = false;
        spdif_clean_streak = 0;
        spdif_last_l = 0;
        spdif_last_r = 0;
        // Muting is handled by the main loop (sets preset_loading flag)
        return 0;
    }

    // --- Handle lock acquisition event ---
    if (spdif_rx_stable_flag) {
        spdif_rx_stable_flag = false;

        // Stable-then-lost between polls leaves both flags set, and the lost
        // branch above runs first; do not re-enter LOCKED on a dead receiver.
        if (spdif_rx_get_state() != SPDIF_RX_STATE_STABLE) {
            spdif_state = SPDIF_INPUT_RELOCKING;
            return 0;
        }
        if (spdif_lock_count < 255) spdif_lock_count++;

        // Read the rate from the library, not the IRQ-written copy: a
        // lost-then-stable pair between polls has just zeroed that copy, and
        // a 0 here would hold RELOCKING until the next loss.
        uint32_t rate = spdif_freq_to_hz(spdif_rx_get_samp_freq());
        spdif_rx_detected_rate = rate;
        if (rate == 0 || !is_supported_rate(rate)) {
            // Unsupported rate — stay in relocking, output muted
            spdif_state = SPDIF_INPUT_RELOCKING;
            return 0;
        }

        // Prepare for locked state
        spdif_state = SPDIF_INPUT_LOCKED;
        servo_tick_last_us = time_us_32();
        servo_meas_arm();
        lock_time_us = time_us_32();
        lock_debounced = false;
        spdif_clean_streak = 0;
        spdif_last_l = 0;
        spdif_last_r = 0;

        // Rate change will be handled by main loop via spdif_input_check_rate_change()
        return 0;
    }

    // --- Only process audio when locked ---
    if (spdif_state != SPDIF_INPUT_LOCKED)
        return 0;

#ifdef DSPI_KARAOKE_3A
    // If standalone 3.5mm fallback is still active, let input_service_handshakes()
    // cleanly tear it down before Optical-locked blocks resume.
    if (karaoke_mic_is_fallback_active())
        return 0;
#endif

    if (!lock_debounced) {
        if (time_us_32() - lock_time_us < LOCK_DEBOUNCE_US) return 0;
        lock_debounced = true;
#ifdef DSPI_KARAOKE_3A
        karaoke_mic_reanchor();
#endif
    }

    // --- Read FIFO and feed pipeline ---
    // Live-tail read (ADAT-ring style): count and consume the words the
    // in-flight DMA block transfer has already written, not just completed
    // blocks. Block-granular release (384 subframes = 4 consumer buffers in
    // one poll, every 4 ms at 48 kHz) made the consumer fill sawtooth across
    // 4 buffers at block rate even with a perfectly stable servo; word-
    // granular delivery moves the fill smoothly like the ADAT DMA ring does.
    uint32_t fifo_count = spdif_rx_get_fifo_count_live();

    // Batch per the latency option (process_input_block() has a fixed per-call
    // cost: sliver-sized calls measured 54% CPU0 at 48 kHz, against 9% at 1 ms),
    // and at most one block per call; see producer_block_bounds().
    uint32_t min_frames, max_frames = producer_block_bounds(&min_frames);
    if (max_frames == 0 || fifo_count < min_frames * 2u)
        return 0;
    uint32_t max_subframes = max_frames * 2u;
    uint32_t need = fifo_count;
    if (need > max_subframes) need = max_subframes;
    need &= ~1u;  // Round down to stereo pairs

    // Apply preamp and fill buf_l/buf_r
#if PICO_RP2350
    const float inv_2147483648 = 1.0f / 2147483648.0f;
    float preamp_l = global_preamp_linear[0] * inv_2147483648;
    float preamp_r = global_preamp_linear[1] * inv_2147483648;
#ifdef DSPI_KARAOKE_3A
    float lg_tgt = lg_sound_sync_spdif_gain_target;
    float lg_cur = spdif_lg_gain_cur;
#endif
#else
    int32_t preamp_l = global_preamp_mul[0];
    int32_t preamp_r = global_preamp_mul[1];
#endif

    uint32_t got = 0;
    uint32_t sample_idx = 0;

    while (got < need) {
        uint32_t *buf;
        uint32_t n = spdif_rx_read_fifo_live(&buf, need - got);
        if (n == 0) break;  // Underrun or wrap boundary

        // Single-pass live-FIFO validate + decode: each word is read once from
        // the DMA ring (zero TOCTOU). If any pair fails sync/parity (or n is odd),
        // roll back the whole chunk to a smooth decay to zero.
        uint32_t chunk_start = sample_idx;
        uint32_t pairs = n >> 1u;
        bool chunk_ok = ((n & 1u) == 0u);
#if PICO_RP2350
        float saved_l = spdif_last_l;
        float saved_r = spdif_last_r;
#else
        int32_t saved_l = spdif_last_l;
        int32_t saved_r = spdif_last_r;
#endif
        if (chunk_ok) {
            for (uint32_t i = 0; i < pairs; i++) {
                uint32_t wl = buf[i * 2u];
                uint32_t wr = buf[i * 2u + 1u];
                if (!spdif_pair_valid(wl, wr)) {
                    chunk_ok = false;
                    break;
                }
                int32_t raw_l = (int32_t)((wl & 0x0FFFFFF0u) << 4);
                int32_t raw_r = (int32_t)((wr & 0x0FFFFFF0u) << 4);
#if PICO_RP2350
#ifdef DSPI_KARAOKE_3A
                lg_cur += (lg_tgt - lg_cur) * (1.0f / 256.0f);
                float sl = (float)raw_l * preamp_l * lg_cur;
                float sr = (float)raw_r * preamp_r * lg_cur;
#else
                float sl = (float)raw_l * preamp_l;
                float sr = (float)raw_r * preamp_r;
#endif
                if (spdif_clean_streak < SPDIF_CLEAN_READY_STREAK) {
                    spdif_clean_streak++;
                    if (spdif_clean_streak <= SPDIF_CLEAN_HOLD_FRAMES) {
                        sl = spdif_last_l * 0.75f;
                        sr = spdif_last_r * 0.75f;
                    } else {
                        float g = (float)(spdif_clean_streak - SPDIF_CLEAN_HOLD_FRAMES) *
                                  (1.0f / (float)SPDIF_CLEAN_FADE_FRAMES);
                        sl *= g;
                        sr *= g;
                    }
                }
                spdif_last_l = sl;
                spdif_last_r = sr;
                buf_l[chunk_start + i] = sl;
                buf_r[chunk_start + i] = sr;
#else
                int32_t sl = fast_mul_q28(raw_l >> 2, preamp_l);
                int32_t sr = fast_mul_q28(raw_r >> 2, preamp_r);
                if (spdif_clean_streak < SPDIF_CLEAN_READY_STREAK) {
                    spdif_clean_streak++;
                    if (spdif_clean_streak <= SPDIF_CLEAN_HOLD_FRAMES) {
                        sl = (spdif_last_l >> 2) * 3;
                        sr = (spdif_last_r >> 2) * 3;
                    } else {
                        int32_t step = (int32_t)(spdif_clean_streak - SPDIF_CLEAN_HOLD_FRAMES);
                        sl = (sl >> 4) * step;
                        sr = (sr >> 4) * step;
                    }
                }
                spdif_last_l = sl;
                spdif_last_r = sr;
                buf_l[chunk_start + i] = sl;
                buf_r[chunk_start + i] = sr;
#endif
            }
        }

        if (!chunk_ok) {
            spdif_clean_streak = 0;
            spdif_last_l = saved_l;
            spdif_last_r = saved_r;
            for (uint32_t i = 0; i < pairs; i++) {
#if PICO_RP2350
                spdif_last_l *= 0.75f;
                spdif_last_r *= 0.75f;
#else
                spdif_last_l = (spdif_last_l >> 2) * 3;
                spdif_last_r = (spdif_last_r >> 2) * 3;
#endif
                buf_l[chunk_start + i] = spdif_last_l;
                buf_r[chunk_start + i] = spdif_last_r;
            }
        }

        sample_idx += pairs;
        got += n;
    }

    if (sample_idx > 0) {
#ifdef DSPI_KARAOKE_3A
        spdif_lg_gain_cur = (fabsf(lg_tgt - lg_cur) < 1e-5f) ? lg_tgt : lg_cur;
        karaoke_mic_fill_input_bufs(sample_idx);
        uint32_t eff_rate = (spdif_rx_detected_rate != 0) ? spdif_rx_detected_rate : audio_state.freq;
        karaoke_usb_mix_fill_input_bufs(sample_idx, eff_rate);
#endif
        process_input_block(sample_idx);
    }

    return sample_idx;
}

// ============================================================================
// CLOCK SERVO
// ============================================================================

DSP_TIME_CRITICAL
void spdif_input_update_clock_servo(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED)
        return;

    // Hold off until the deferred rate change has landed: the servo's ppm
    // feed-forward is computed against the nominal divider for the CURRENT
    // pipeline rate, which is wrong until it matches the detected rate.
    if (spdif_rx_detected_rate == 0 || spdif_rx_detected_rate != audio_state.freq)
        return;

    // Signal-loss pending but not yet processed by the poll (the flag is set
    // from IRQ, so it can land between this iteration's poll and servo
    // calls). The newest decoded blocks may then be partial or corrupt and
    // the FIFO is draining; skip rather than servo on either. The poll drops
    // lock on the next iteration.
    if (spdif_rx_lost_flag) return;

    // Rate-limit: crystal drift is slow (ppm), no need to run every iteration.
    if (!input_servo_tick_due(&servo_tick_last_us)) return;

    // Dual-anchor rotation (adat_input.c pattern). A lock drop re-arms the
    // anchors, so counts never span a library block_count reset.
    uint32_t blocks;
    uint64_t t_us;
    spdif_rx_get_block_ref(&blocks, &t_us);
    if (t_us - servo_long_us[1] >= SERVO_LONG_HALF_US) {
        servo_long_us[0] = servo_long_us[1];
        servo_long_blocks[0] = servo_long_blocks[1];
        servo_long_us[1] = t_us;
        servo_long_blocks[1] = blocks;
    }
    float hz;
    if (!servo_meas_long(&hz)) return;
    servo_hz_long = hz;
    servo_long_valid = true;

    // Servo terms and VCXO actuation are shared (input_servo.c).
    input_servo_apply(servo_hz_long, 0);
}

bool spdif_input_seed_ready(void) {
#ifdef DSPI_KARAOKE_3A
    // Instant turn-on: seed divider-compensated nominal rate immediately upon
    // lock (~115 ms Optical In -> Optical Out) so downstream WiiM / speakers
    // lock ~500 ms sooner; Loop A/B still measures over SERVO_LONG_MIN_US
    // (500 ms) and pulls in the crystal residual smoothly at 6.7 ppm/s.
    return spdif_state == SPDIF_INPUT_LOCKED && !spdif_rx_lost_flag &&
           spdif_rx_detected_rate != 0;
#else
    float hz;
    return spdif_state == SPDIF_INPUT_LOCKED && !spdif_rx_lost_flag &&
           spdif_rx_detected_rate != 0 && servo_meas_long(&hz);
#endif
}

void spdif_input_seed_servo(void) {
    float hz;
    if (!spdif_input_seed_ready()) return;
    if (servo_meas_long(&hz)) {
#ifdef DSPI_KARAOKE_3A
        spdif_resume_keep_trim = false;
#endif
        if (!input_servo_seed(hz, spdif_rx_detected_rate)) return;
        servo_hz_long = hz;
        servo_long_valid = true;
    }
#ifdef DSPI_KARAOKE_3A
    else if (spdif_resume_keep_trim && soft_vcxo_current_ppm() != 0.0f) {
        // Post-flash/suspend re-lock: keep the already-converged VCXO trim
        // rather than resetting an off-nominal source back to 0 ppm.
        spdif_resume_keep_trim = false;
    } else {
        spdif_resume_keep_trim = false;
        // Cancel RP2350 PIO divider rounding immediately; true crystal rate
        // takes over once SERVO_LONG_MIN_US elapses in spdif_input_update_clock_servo().
        (void)input_servo_seed((float)spdif_rx_detected_rate, spdif_rx_detected_rate);
    }
#endif
}

uint32_t spdif_input_measured_rate_mhz(void) {
    if (spdif_state != SPDIF_INPUT_LOCKED || !servo_long_valid) return 0;
    return (uint32_t)((double)servo_hz_long * 1000.0 + 0.5);
}

// ============================================================================
// STATUS QUERIES
// ============================================================================

void spdif_input_get_status(SpdifRxStatusPacket *out) {
    memset(out, 0, sizeof(*out));
    out->state = (uint8_t)spdif_state;
    out->input_source = active_input_source;
    out->lock_count = spdif_lock_count;
    out->loss_count = spdif_loss_count;
    out->sample_rate = spdif_rx_detected_rate;

    if (spdif_state != SPDIF_INPUT_INACTIVE) {
        out->parity_errors = spdif_rx_get_parity_err_count();
        // Live count: with live-tail consumption the completed-block count
        // reads ~0 permanently, which would make this stat meaningless. Only
        // probe the DMA while LOCKED; during acquisition the channels may be
        // running the library's capture phase into a different buffer and the
        // in-flight probe would report garbage.
        uint32_t fifo_count = (spdif_state == SPDIF_INPUT_LOCKED)
                                  ? spdif_rx_get_fifo_count_live()
                                  : spdif_rx_get_fifo_count();
        out->fifo_fill_pct = (uint16_t)((fifo_count * 100u) / SPDIF_RX_FIFO_SIZE);
    }

    // DEBUG: pack diagnostic info into reserved + sample_rate fields.
    // Byte 14 (low): library internal state (0=NO_SIGNAL, 1=WAITING_STABLE, 2=STABLE)
    // Byte 15 (high): bits [7:4]=stable_cb count (0-15), bits [3:0]=lost_cb count (0-15)
    {
        spdif_rx_state_t lib_state = spdif_rx_get_state();
        uint8_t lo = (uint8_t)lib_state;
        uint8_t hi = ((dbg_stable_count & 0xF) << 4) | (dbg_lost_count & 0xF);
        out->reserved = (uint16_t)lo | ((uint16_t)hi << 8);
    }
    // When not locked, report the library's detected frequency in sample_rate
    // (overrides the 0 from spdif_rx_detected_rate when we haven't processed on_stable)
    if (spdif_state != SPDIF_INPUT_LOCKED) {
        spdif_rx_samp_freq_t lib_freq = spdif_rx_get_samp_freq();
        out->sample_rate = (uint32_t)lib_freq;  // raw enum value (44100/48000/96000 or 0)
    }
}

void spdif_input_get_channel_status(uint8_t *out_24_bytes) {
    if (spdif_state != SPDIF_INPUT_INACTIVE) {
        spdif_rx_get_c_bits(out_24_bytes, 24, 0);
    } else {
        memset(out_24_bytes, 0, 24);
    }
}

#if DSPI_CLOCK_DIAG
void spdif_input_get_servo_diag(SpdifServoDiag *out) {
    out->hz_long    = servo_hz_long;
    out->which_long = servo_long_valid;
    out->span_ms    = servo_long_span_ms;
}
#endif

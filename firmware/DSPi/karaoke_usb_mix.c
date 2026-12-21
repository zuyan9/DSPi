/*
 * karaoke_usb_mix.c — On-demand USB Audio + 24-tap Kaiser-sinc ASRC mixer
 *
 * Only runs when USB audio packets are actively arriving while in Optical/SPDIF
 * mode (0% ASRC CPU while USB is idle). Supports all 9 combinations of
 * {44.1, 48, 96 kHz} Optical x {44.1, 48, 96 kHz} USB with automatic
 * critically-damped fill-tracking across crystal drift and click-free fading.
 */

#include "pico.h"

#ifdef DSPI_KARAOKE_3A

#include "karaoke_usb_mix.h"
#include "audio_pipeline.h"
#include "config.h"
#include "dsp_pipeline.h"
#include "flash_storage.h"
#include "usb_audio.h"

#include "hardware/sync.h"
#include "hardware/timer.h"

#include <math.h>
#include <string.h>

// ============================================================================
// CONFIGURATION & POLYPHASE WINDOWED-SINC TABLES (.bss, built once at boot)
// ============================================================================

#define USB_PCM_RING_FRAMES     2048u               // 42.6 ms @ 48k, 21.3 ms @ 96k
#define USB_PCM_RING_MASK       (USB_PCM_RING_FRAMES - 1u)

#define ASRC_TAPS               24u
#define ASRC_HALF               (ASRC_TAPS / 2u)    // 12
#define ASRC_PHASES             64u                 // 64 phases + linear interp
#define ASRC_PROFILES           4u

// Idle timeout: if no USB packet arrives for 3.5 ms (3.5 missed 1 ms frames),
// start the 4 ms fade-out while ~6.5 ms of buffered audio still remains in the
// 10 ms target ring — guaranteeing click-free fade-out even without alt=0.
#define USB_IDLE_TIMEOUT_US     3500ull

// SPSC stereo float PCM ring + state (in .bss; single struct base keeps hot RAM tight)
static float usb_pcm_l[USB_PCM_RING_FRAMES];
static float usb_pcm_r[USB_PCM_RING_FRAMES];

// 4 Kaiser-windowed sinc cutoff profiles built in .bss (0 bytes .data / flash):
//   0: fc=0.94  (Fs_in <= Fs_out: same-rate or upsampling)
//   1: fc=0.85  (48 -> 44.1 kHz)
//   2: fc=0.45  (96 -> 48 kHz)
//   3: fc=0.41  (96 -> 44.1 kHz)
static float asrc_tbl[ASRC_PROFILES][ASRC_PHASES + 1u][ASRC_TAPS];

static struct {
    // Producer-written fields (volatile where read across IRQ/consumer)
    volatile uint32_t wr_idx;
    volatile uint32_t push_seq;
    volatile uint32_t isr_rate_hz;
    volatile uint32_t stream_gen;
    volatile float    host_gain_tgt;
    volatile uint32_t mix_overruns;
    uint32_t          sig_scan_idx;
    volatile bool     stop_requested;

    // Consumer / ASRC state (Core 0 audio path)
    volatile bool     active;
    bool              fading_out;
    volatile uint8_t  cur_profile;
    volatile uint16_t last_fill;
    float             fade_gain;
    float             host_gain_cur;
    float             last_out_l;
    float             last_out_r;
    uint32_t          seen_gen;
    uint32_t          seen_seq;
    uint64_t          last_act_us;
    uint32_t          cur_rate_hz;
    volatile uint32_t rd_int;          // integer ring index (mod 2^32)
    uint32_t          rd_frac;         // Q0.32 fractional phase
    float             fill_smooth;
    float             fill_int;
    uint32_t          cached_in_hz;
    uint32_t          cached_out_hz;
    uint64_t          cached_step;
    volatile uint32_t mix_underruns;
} um;

#define usb_wr_idx         (um.wr_idx)
#define usb_push_seq       (um.push_seq)
#define usb_isr_rate_hz    (um.isr_rate_hz)
#define usb_stream_gen     (um.stream_gen)
#define usb_stop_requested (um.stop_requested)
#define usb_host_gain_tgt  (um.host_gain_tgt)
#define usb_sig_scan_idx   (um.sig_scan_idx)
#define usb_mix_overruns   (um.mix_overruns)
#define usb_active         (um.active)
#define usb_fading_out     (um.fading_out)
#define usb_fade_gain      (um.fade_gain)
#define usb_host_gain_cur  (um.host_gain_cur)
#define usb_last_out_l     (um.last_out_l)
#define usb_last_out_r     (um.last_out_r)
#define usb_seen_gen       (um.seen_gen)
#define usb_seen_seq       (um.seen_seq)
#define usb_last_act_us    (um.last_act_us)
#define usb_cur_rate_hz    (um.cur_rate_hz)
#define usb_rd_int         (um.rd_int)
#define usb_rd_frac        (um.rd_frac)
#define usb_fill_smooth    (um.fill_smooth)
#define usb_fill_int       (um.fill_int)
#define usb_cached_in_hz   (um.cached_in_hz)
#define usb_cached_out_hz  (um.cached_out_hz)
#define usb_cached_step    (um.cached_step)
#define usb_cur_profile    (um.cur_profile)
#define usb_last_fill      (um.last_fill)
#define usb_mix_underruns  (um.mix_underruns)

// ============================================================================
// BOOT-TIME TABLE GENERATION (cold path, runs once from flash)
// ============================================================================

static float bessel_i0(float x) {
    float sum = 1.0f;
    float term = 1.0f;
    float half_x = 0.5f * x;
    for (int k = 1; k <= 16; k++) {
        float r = half_x / (float)k;
        term *= r * r;
        sum += term;
        if (term < 1e-8f * sum) break;
    }
    return sum;
}

static void build_sinc_profile(uint8_t prof, float fc) {
    const float beta = 7.5f;
    const float inv_i0_beta = 1.0f / bessel_i0(beta);
    const float pi = 3.14159265358979323846f;

    for (uint32_t p = 0; p <= ASRC_PHASES; p++) {
        float f = (float)p / (float)ASRC_PHASES;
        float sum = 0.0f;
        for (uint32_t k = 0; k < ASRC_TAPS; k++) {
            float x = (float)((int32_t)k - (int32_t)(ASRC_HALF - 1u)) - f;
            float u = x / (float)ASRC_HALF;
            float w = 0.0f;
            float u2 = u * u;
            if (u2 < 1.0f) {
                w = bessel_i0(beta * sqrtf(1.0f - u2)) * inv_i0_beta;
            }
            float t = fc * x;
            float s = (fabsf(t) < 1e-6f) ? 1.0f : (sinf(pi * t) / (pi * t));
            float h = fc * s * w;
            asrc_tbl[prof][p][k] = h;
            sum += h;
        }
        // Normalize each phase row to exact unity DC gain (zero passband ripple)
        if (sum > 0.0f) {
            float inv_sum = 1.0f / sum;
            for (uint32_t k = 0; k < ASRC_TAPS; k++) {
                asrc_tbl[prof][p][k] *= inv_sum;
            }
        }
    }
}

void karaoke_usb_mix_init(void) {
    static const float cutoffs[ASRC_PROFILES] = { 0.94f, 0.85f, 0.45f, 0.41f };
    for (uint8_t p = 0; p < ASRC_PROFILES; p++) {
        build_sinc_profile(p, cutoffs[p]);
    }
    memset(usb_pcm_l, 0, sizeof(usb_pcm_l));
    memset(usb_pcm_r, 0, sizeof(usb_pcm_r));
    usb_isr_rate_hz   = 48000u;
    usb_cur_rate_hz   = 48000u;
    usb_host_gain_tgt = 1.0f;
    usb_host_gain_cur = 1.0f;
    karaoke_usb_mix_reset();
}

void karaoke_usb_mix_reset(void) {
    uint32_t f = save_and_disable_interrupts();
    usb_active         = false;
    usb_fading_out     = false;
    usb_fade_gain      = 0.0f;
    usb_last_out_l     = 0.0f;
    usb_last_out_r     = 0.0f;
    usb_wr_idx         = 0;
    usb_rd_int         = 0;
    usb_rd_frac        = 0;
    usb_stop_requested = false;
    usb_sig_scan_idx   = 0;
    usb_fill_smooth    = 0.0f;
    usb_fill_int       = 0.0f;
    usb_last_fill      = 0;
    usb_last_act_us    = 0;
    usb_stream_gen++;
    usb_seen_gen       = usb_stream_gen;
    usb_seen_seq       = usb_push_seq;
    restore_interrupts(f);
}

// ============================================================================
// USB PRODUCER (RAM-resident: decodes incoming UAC1 packet to unity float ring)
// ============================================================================

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
void karaoke_usb_mix_push_packet(const uint8_t *data, uint16_t data_len,
                                 uint8_t bit_depth, uint32_t usb_rate_hz,
                                 float host_gain) {
    if (!data || data_len == 0) return;

    uint32_t bytes_per_frame = (bit_depth == 24u) ? 6u : 4u;
    uint32_t count = data_len / bytes_per_frame;
    if (count == 0 || count > AUDIO_BUFFER_SAMPLES) return;

    usb_host_gain_tgt = host_gain;

    if (usb_rate_hz != usb_isr_rate_hz && usb_rate_hz != 0) {
        usb_isr_rate_hz = usb_rate_hz;
        __dmb();
        usb_stream_gen++;
    }

    uint32_t wr = usb_wr_idx;
    // Soft overrun guard: keep slack so producer never overwrites unread FIR history
    if (usb_active && (uint32_t)(wr - usb_rd_int) + count >= (USB_PCM_RING_FRAMES - 32u)) {
        if (!preset_loading) usb_mix_overruns++;
        usb_push_seq++;
        return;
    }

    if (bit_depth == 24u) {
        const float scale = 1.0f / 8388608.0f;
        const uint8_t *p = data;
        for (uint32_t i = 0; i < count; i++) {
            uint32_t rl = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
            uint32_t rr = (uint32_t)p[3] | ((uint32_t)p[4] << 8) | ((uint32_t)p[5] << 16);
            int32_t sl = (int32_t)(rl ^ 0x800000u) - 0x800000;
            int32_t sr = (int32_t)(rr ^ 0x800000u) - 0x800000;
            uint32_t slot = wr & USB_PCM_RING_MASK;
            usb_pcm_l[slot] = (float)sl * scale;
            usb_pcm_r[slot] = (float)sr * scale;
            wr++;
            p += 6;
        }
    } else {
        const float scale = 1.0f / 32768.0f;
        const uint8_t *p = data;
        for (uint32_t i = 0; i < count; i++) {
            int16_t sl = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
            int16_t sr = (int16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
            uint32_t slot = wr & USB_PCM_RING_MASK;
            usb_pcm_l[slot] = (float)sl * scale;
            usb_pcm_r[slot] = (float)sr * scale;
            wr++;
            p += 4;
        }
    }

    __dmb();
    usb_wr_idx = wr;
    usb_stop_requested = false;
    usb_push_seq++;
}

DSP_TIME_CRITICAL
void karaoke_usb_mix_notify_stop(void) {
    usb_stop_requested = true;
}

// ============================================================================
// AUDIO HOT PATH CONSUMER (RAM-resident: 0% ASRC CPU when USB is idle!)
// ============================================================================

static inline uint32_t target_fill_for_rate(uint32_t usb_rate_hz) {
    // 10 ms target depth (~441 @ 44.1k, ~480 @ 48k, ~960 @ 96k): leaves ~6.5 ms
    // of audio after the 3.5 ms idle timeout so the 4 ms fade-out always completes.
    return (usb_rate_hz * 10u) / 1000u;
}

static inline uint8_t select_asrc_profile(uint32_t in_rate, uint32_t out_rate) {
    if (in_rate <= out_rate) return 0u;  // Same rate or upsampling (fc=0.94)
    uint32_t ratio_milli = (out_rate * 1000u) / in_rate;
    if (ratio_milli >= 880u) return 1u;  // 48 -> 44.1 kHz (0.919)
    if (ratio_milli >= 480u) return 2u;  // 96 -> 48 kHz   (0.500)
    return 3u;                           // 96 -> 44.1 kHz (0.459)
}

static void __attribute__((noinline, optimize("Os"))) DSP_TIME_CRITICAL
usb_mix_zero_history(uint32_t rd) {
    for (uint32_t h = 1; h <= ASRC_HALF; h++) {
        uint32_t s = (rd - h) & USB_PCM_RING_MASK;
        usb_pcm_l[s] = 0.0f;
        usb_pcm_r[s] = 0.0f;
    }
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
void karaoke_usb_mix_fill_input_bufs(uint32_t frames, uint32_t out_rate_hz) {
    if (frames == 0) return;
    if (frames > AUDIO_BUFFER_SAMPLES) frames = AUDIO_BUFFER_SAMPLES;

    float *dst_l = buf_in_ext[KARAOKE_USB_MIX_CH_L - NUM_STEREO_INPUTS];
    float *dst_r = buf_in_ext[KARAOKE_USB_MIX_CH_R - NUM_STEREO_INPUTS];

    // Atomic snapshot of producer state (no wraparound or timestamp-inversion races)
    uint32_t irq_f     = save_and_disable_interrupts();
    uint32_t wr        = usb_wr_idx;
    uint32_t seq       = usb_push_seq;
    uint32_t gen       = usb_stream_gen;
    uint32_t in_rate   = usb_isr_rate_hz;
    bool     stop_req  = usb_stop_requested;
    float    host_tgt  = usb_host_gain_tgt;
    restore_interrupts(irq_f);

    uint64_t now_us = time_us_64();
    if (seq != usb_seen_seq) {
        usb_seen_seq    = seq;
        usb_last_act_us = now_us;
    }
    bool recent = (usb_last_act_us != 0) && ((now_us - usb_last_act_us) < USB_IDLE_TIMEOUT_US);

    if (in_rate == 0) in_rate = 48000u;
    if (out_rate_hz == 0) out_rate_hz = 48000u;

    // Handle USB stream sample-rate change cleanly (reset phase & re-prefill)
    if (gen != usb_seen_gen) {
        usb_seen_gen   = gen;
        usb_active     = false;
        usb_fading_out = false;
        usb_fade_gain  = 0.0f;
        usb_last_out_l = 0.0f;
        usb_last_out_r = 0.0f;
        usb_rd_int     = wr;
        usb_rd_frac    = 0;
        usb_fill_int   = 0.0f;
    }

    // ---- IDLE FAST PATH: 0% ASRC CPU when USB is not streaming ----
    if (!usb_active) {
        if (!recent || stop_req) {
            usb_rd_int        = wr;
            usb_last_fill     = 0;
            usb_host_gain_cur = host_tgt;
            goto idle_zero;
        }

        uint32_t avail = wr - usb_rd_int;
        if (avail > (USB_PCM_RING_FRAMES - 64u)) {
            usb_rd_int    = wr;
            usb_last_fill = 0;
            goto idle_zero;
        }

        uint32_t target = target_fill_for_rate(in_rate);
        if (avail < target) {
            usb_last_fill = (uint16_t)avail;
idle_zero:
            memset(dst_l, 0, frames * sizeof(float));
            memset(dst_r, 0, frames * sizeof(float));
            return;
        }

        // If excess packets accumulated while paused/idle, anchor cleanly at target
        if (avail > target + 128u) {
            usb_rd_int = wr - target;
            avail = target;
        }

        // Zero the 12-sample FIR history behind usb_rd_int so frame 0 starts from silence
        usb_mix_zero_history(usb_rd_int);
        usb_cur_rate_hz   = in_rate;
        usb_rd_frac       = 0;
        usb_fill_smooth   = (float)avail;
        usb_fill_int      = 0.0f;
        usb_fade_gain     = 0.0f;
        usb_host_gain_cur = host_tgt;
        usb_fading_out    = false;
        __dmb();
        usb_active        = true;
    }

    // ---- ACTIVE ASRC PATH (runs ONLY while USB is actively streaming) ----
    if (!recent || stop_req) {
        usb_fading_out = true;
    }

    uint32_t target = target_fill_for_rate(usb_cur_rate_hz);
    uint32_t avail = wr - usb_rd_int;

    // Catch runaway backlog (e.g., after a 45 ms flash write blackout)
    if (avail > (USB_PCM_RING_FRAMES - 128u)) {
        if (!preset_loading) usb_mix_overruns++;
        uint32_t new_rd = wr - target;
        usb_mix_zero_history(new_rd);
        usb_rd_int      = new_rd;
        usb_rd_frac     = 0;
        usb_fill_smooth = (float)target;
        usb_fill_int    = 0.0f;
        usb_fade_gain   = 0.0f;   // fade back in cleanly instead of popping
        avail           = target;
    }

    // Time-normalized, critically-damped PI fill controller (wn=1 rad/s, zeta=1.0)
    // with conditional anti-windup — invariant across sample rates & latency modes.
    float dt = (float)frames / (float)out_rate_hz;
    float alpha = dt / (0.05f + dt);
    usb_fill_smooth += alpha * ((float)avail - usb_fill_smooth);
    float err_sec = (usb_fill_smooth - (float)target) / (float)usb_cur_rate_hz;
    float prop = err_sec * 2.0f;
    float trim_raw = prop + usb_fill_int;
    if ((trim_raw <= 0.001f || err_sec < 0.0f) &&
        (trim_raw >= -0.001f || err_sec > 0.0f)) {
        usb_fill_int += err_sec * dt;
        if (usb_fill_int >  0.0008f) usb_fill_int =  0.0008f;
        if (usb_fill_int < -0.0008f) usb_fill_int = -0.0008f;
    }
    float trim = prop + usb_fill_int;
    if (trim >  0.001f) trim =  0.001f;
    if (trim < -0.001f) trim = -0.001f;

    // Cache Q32.32 nominal ratio so we avoid 64-bit division on every audio block;
    // trim_q32 is bounded by +-2.2 * 0.001 * 2^32 = +-9.5e6, fitting easily in int32_t.
    if (usb_cur_rate_hz != usb_cached_in_hz || out_rate_hz != usb_cached_out_hz) {
        usb_cached_in_hz  = usb_cur_rate_hz;
        usb_cached_out_hz = out_rate_hz;
        usb_cached_step   = (((uint64_t)usb_cur_rate_hz << 32) + (out_rate_hz / 2u)) / out_rate_hz;
    }
    int32_t  trim_q32 = (int32_t)((float)usb_cached_step * trim);
    uint64_t step_q32 = (uint64_t)((int64_t)usb_cached_step + (int64_t)trim_q32);

    uint8_t prof = select_asrc_profile(usb_cur_rate_hz, out_rate_hz);
    usb_cur_profile = prof;

    // Rate-invariant ~4 ms fade & host-volume slew step
    const float fade_step = 1.0f / ((float)out_rate_hz * 0.004f);
    const float gain_l = global_preamp_linear[KARAOKE_USB_MIX_CH_L];
    const float gain_r = global_preamp_linear[KARAOKE_USB_MIX_CH_R];

    uint32_t rd_i = usb_rd_int;
    uint32_t rd_f = usb_rd_frac;
    float fade    = usb_fade_gain;
    float hgain   = usb_host_gain_cur;
    float last_l  = usb_last_out_l;
    float last_r  = usb_last_out_r;

    for (uint32_t i = 0; i < frames; i++) {
        // Ensure the 12 lookahead taps [rd_i .. rd_i + 12] exist in the ring
        uint32_t rem = wr - rd_i;
        if (rem <= (ASRC_HALF + 1u) || rem > (USB_PCM_RING_FRAMES - 16u)) {
            if (!usb_fading_out) {
                if (!preset_loading && usb_last_act_us != 0 &&
                    (now_us - usb_last_act_us) <= 3000ull) {
                    usb_mix_underruns++;
                }
                usb_fading_out = true;
            }
            // Smooth exponential decay instead of 1-sample snap to zero
            for (uint32_t j = i; j < frames; j++) {
                last_l *= 0.75f;
                last_r *= 0.75f;
                dst_l[j] = last_l;
                dst_r[j] = last_r;
            }
            fade = 0.0f;
            break;
        }

        // Decompose Q0.32 fractional phase into polyphase row [0..63] + sub-phase alpha [0..1)
        uint32_t ph_idx = rd_f >> 26u;
        float    sub_a  = (float)((rd_f >> 10u) & 0xFFFFu) * (1.0f / 65536.0f);
        const float *c0 = asrc_tbl[prof][ph_idx];
        const float *c1 = asrc_tbl[prof][ph_idx + 1u];

        // 24-tap windowed-sinc convolution
        uint32_t base = rd_i - (ASRC_HALF - 1u);
        float acc_l = 0.0f;
        float acc_r = 0.0f;
        for (uint32_t k = 0; k < ASRC_TAPS; k++) {
            float h = c0[k] + sub_a * (c1[k] - c0[k]);
            uint32_t s = (base + k) & USB_PCM_RING_MASK;
            acc_l += h * usb_pcm_l[s];
            acc_r += h * usb_pcm_r[s];
        }

        // Smooth start/stop fade envelope + per-sample host volume/mute ramp
        if (usb_fading_out) {
            fade -= fade_step;
            if (fade <= 0.0f) {
                fade = 0.0f;
                last_l = 0.0f;
                last_r = 0.0f;
                memset(&dst_l[i], 0, (frames - i) * sizeof(float));
                memset(&dst_r[i], 0, (frames - i) * sizeof(float));
                break;
            }
        } else if (fade < 1.0f) {
            fade += fade_step;
            if (fade > 1.0f) fade = 1.0f;
        }

        float dg = host_tgt - hgain;
        if (dg > fade_step)       hgain += fade_step;
        else if (dg < -fade_step) hgain -= fade_step;
        else                      hgain  = host_tgt;

        float eff = fade * hgain;
        last_l = acc_l * eff * gain_l;
        last_r = acc_r * eff * gain_r;
        dst_l[i] = last_l;
        dst_r[i] = last_r;

        // Advance Q32.32 phase accumulator
        uint64_t next_f = (uint64_t)rd_f + (step_q32 & 0xFFFFFFFFull);
        rd_i += (uint32_t)(step_q32 >> 32) + (uint32_t)(next_f >> 32);
        rd_f  = (uint32_t)next_f;
    }

    usb_rd_int        = rd_i;
    usb_rd_frac       = rd_f;
    usb_fade_gain     = fade;
    usb_host_gain_cur = hgain;
    usb_last_out_l    = last_l;
    usb_last_out_r    = last_r;

    if (usb_fading_out && fade <= 0.0f) {
        usb_active     = false;
        usb_fading_out = false;
        usb_rd_int     = wr;
        usb_last_fill  = 0;
    } else {
        uint32_t rem = wr - rd_i;
        usb_last_fill = (rem < USB_PCM_RING_FRAMES) ? (uint16_t)rem : 0u;
    }
}

void karaoke_usb_mix_get_diag(KaraokeUsbMixDiag *out) {
    if (!out) return;
    out->active       = usb_active;
    out->asrc_profile = usb_cur_profile;
    out->ring_fill    = usb_last_fill;
    out->usb_rate_hz  = usb_audio_get_selected_rate();
    out->underruns    = usb_mix_underruns;
    out->overruns     = usb_mix_overruns;
}

bool karaoke_usb_mix_has_signal(void) {
    // Cold-path check (flash-resident, 0 bytes .data): scan newly pushed USB PCM
    // frames for non-silent audio (> -60 dBFS) when unmuted, so silent host
    // streams never wake Optical Out from dark standby.
    uint32_t f = save_and_disable_interrupts();
    uint32_t wr = usb_wr_idx;
    float hgain = usb_host_gain_tgt;
    restore_interrupts(f);

    uint32_t avail = wr - usb_sig_scan_idx;
    if (avail == 0) {
        return usb_active &&
               (global_status.peaks[KARAOKE_USB_MIX_CH_L] > 32u ||
                global_status.peaks[KARAOKE_USB_MIX_CH_R] > 32u);
    }
    if (avail > USB_PCM_RING_FRAMES) {
        usb_sig_scan_idx = wr - USB_PCM_RING_FRAMES;
        avail = USB_PCM_RING_FRAMES;
    }

    bool active = false;
    if (hgain > 0.0f) {
        uint32_t idx = usb_sig_scan_idx;
        for (uint32_t i = 0; i < avail; i++) {
            uint32_t s = (idx + i) & USB_PCM_RING_MASK;
            if (fabsf(usb_pcm_l[s]) * hgain > 0.001f ||
                fabsf(usb_pcm_r[s]) * hgain > 0.001f) {
                active = true;
                break;
            }
        }
    }
    usb_sig_scan_idx = wr;
    return active;
}

#endif // DSPI_KARAOKE_3A

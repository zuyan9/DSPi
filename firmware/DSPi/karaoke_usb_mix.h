/*
 * karaoke_usb_mix.h — On-demand USB Audio + ASRC overlay mixer for XIAO Karaoke 3A
 *
 * Allows true 3-way simultaneous mixing (Optical In + 3.5mm In + USB In -> Optical Out)
 * at ANY sample rate combination (44.1 / 48 / 96 kHz Optical x 44.1 / 48 / 96 kHz USB):
 *
 *   - When USB audio is NOT streaming to DSPi Karaoke, this module stays completely
 *     idle (0% ASRC CPU, zero impact on Optical + 3.5mm latency or noise floor).
 *   - As soon as the host starts sending USB audio packets, incoming 16/24-bit stereo
 *     USB frames are buffered into a lock-free SPSC float ring (with Windows UAC1 host
 *     volume/mute applied ONLY to the USB stream) and resampled into the live Optical
 *     clock domain via a 24-tap Kaiser-windowed polyphase sinc ASRC onto matrix inputs
 *     4 & 5 (buf_in_ext[2] / buf_in_ext[3]).
 *   - When USB stops streaming, a short fade-out returns cleanly to idle with no click.
 */

#ifndef KARAOKE_USB_MIX_H
#define KARAOKE_USB_MIX_H

#include <stdbool.h>
#include <stdint.h>
#include "pico.h"

#ifdef DSPI_KARAOKE_3A

#define KARAOKE_USB_MIX_CH_L      4
#define KARAOKE_USB_MIX_CH_R      5
#define KARAOKE_SPDIF_ACTIVE_CHS  6   // In 0/1=Optical, In 2/3=3.5mm/Aux, In 4/5=USB L/R

typedef struct {
    bool     active;          // True while USB audio is actively streaming & mixing
    uint8_t  asrc_profile;    // Active sinc cutoff profile (0..3)
    uint16_t ring_fill;       // Current USB PCM ring fill (input frames)
    uint32_t usb_rate_hz;     // Host-selected USB sample rate (44100/48000/96000)
    uint32_t underruns;
    uint32_t overruns;
} KaraokeUsbMixDiag;

// Precompute polyphase Kaiser-windowed sinc tables into RAM (.bss). Call once at boot.
void karaoke_usb_mix_init(void);

// Reset buffer and fade state (e.g. on input source switch away from SPDIF).
void karaoke_usb_mix_reset(void);

// Called from USB alt=0 handler (RAM-resident): trigger click-free fade-out.
void karaoke_usb_mix_notify_stop(void);

// Called from USB packet handler (RAM-resident): decode a stereo 16/24-bit UAC1 packet
// into the SPSC float PCM ring when active_input_source is SPDIF. `host_gain` is smoothed
// per sample on the consumer side (zero zipper clicks, instant mute response).
void karaoke_usb_mix_push_packet(const uint8_t *data, uint16_t data_len,
                                 uint8_t bit_depth, uint32_t usb_rate_hz,
                                 float host_gain);

// Called from audio hot path (RAM-resident): when USB is active, resample `frames`
// stereo samples into buf_in_ext[2..3] (Inputs 4 & 5); when USB is idle, zero them
// with 0% ASRC CPU cost.
void karaoke_usb_mix_fill_input_bufs(uint32_t frames, uint32_t out_rate_hz);

// Diagnostic snapshot.
void karaoke_usb_mix_get_diag(KaraokeUsbMixDiag *out);

// Returns true if non-silent USB audio (> -60 dBFS) arrived since the last poll
// (used to wake Optical Out from dark standby without waking on silent host streams).
bool karaoke_usb_mix_has_signal(void);

#endif // DSPI_KARAOKE_3A

#endif // KARAOKE_USB_MIX_H

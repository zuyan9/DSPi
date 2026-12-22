/*
 * karaoke_mic.c — Concurrent ES8311 3.5mm analog ADC input for XIAO Karaoke 3A
 *
 * Hardware (XIAO_DSPi_Karaoke_3A Rev 3.0):
 *   - Everest ES8311 QFN-20 (I2C addr 0x18, CE=GND)
 *   - I2C1: SDA = GPIO 26 (D0), SCL = GPIO 27 (D1), 5.1k pull-ups to 3V3_OPT
 *   - PIO1 SM 3 (audio_i2s_rx_clkmaster):
 *       BCK   = GPIO 2 (D8)  -> ES8311 SCLK (also internal MCLK: Reg 0x01[7]=1)
 *       LRCK  = GPIO 3 (D10) -> ES8311 LRCK
 *       DOUT  = GPIO 4 (D9)  <- ES8311 ASDOUT (+ 5.1k pull-down R7)
 *   - DMA ch 10 (RP2350 ENDLESS mode, IRQ-less wrap ring, permanently unused in DSPi)
 *   - 3.5mm TRS jack J5: Tip -> 47k bleed + 100R + 1uF -> MIC1P;
 *                        Sleeve GND -> 1uF -> MIC1N (pseudo-differential mono).
 */

#include "pico.h"

#ifdef DSPI_KARAOKE_3A

#include "karaoke_mic.h"
#include "karaoke_usb_mix.h"
#include "audio_clock_div.h"
#include "audio_pipeline.h"
#include "config.h"
#include "dsp_pipeline.h"
#include "flash_storage.h"
#include "usb_audio.h"
#include "i2s_input.pio.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

#include <stdio.h>
#include <string.h>

#if !PICO_RP2350
#error "DSPI_KARAOKE_3A requires RP2350"
#endif
_Static_assert(PICO_FLASH_SIZE_BYTES == 2 * 1024 * 1024,
               "XIAO RP2350 Karaoke 3A has 2 MB flash; never build with 4 MB geometry");
_Static_assert(KARAOKE_SPDIF_ACTIVE_CHS <= NUM_INPUT_CHANNELS,
               "Karaoke 3A input channel count exceeds NUM_INPUT_CHANNELS");

// ============================================================================
// HARDWARE RESOURCES (non-overlapping with SPDIF TX/RX, PDM, Soft VCXO, ADAT)
// ============================================================================

#define KARAOKE_MIC_PIO             pio1
#define KARAOKE_MIC_SM              3u      // SM0=PDM, SM1=ADAT TX, SM2=ADAT RX, SM3=FREE
#define KARAOKE_MIC_DMA_CH          10u     // 0-3=outs, 4=PDM, 5-8=RX, 9-10=FREE, 11-12=VCXO, 13-15=ADAT

// Dedicated DMA ring (never overlaps input_capture_arena owned by SPDIF RX):
// 2048 words = 1024 stereo frames (~21.3 ms @ 48 kHz, ~10.7 ms @ 96 kHz).
#define KARAOKE_MIC_RING_WORDS      2048u
#define KARAOKE_MIC_RING_BYTES      (KARAOKE_MIC_RING_WORDS * 4u)
#define KARAOKE_MIC_RING_BITS       13u     // log2(8192)

// Steady-state buffer depth in Optical-locked mix mode:
// 128 frames = 2.67 ms @ 48 kHz. Conservation law keeps fill within target +-15 frames.
#define KARAOKE_MIC_TARGET_FRAMES   128u
#define KARAOKE_MIC_HIGH_WATER      512u    // Re-anchor if backlog exceeds half-ring (e.g. after flash op)

static uint32_t __attribute__((aligned(KARAOKE_MIC_RING_BYTES)))
    mic_ring[KARAOKE_MIC_RING_WORDS];

// ============================================================================
// ES8311 REGISTER MAP
// ============================================================================

#define ES8311_REG00_RESET          0x00u
#define ES8311_REG01_CLKMGR1        0x01u
#define ES8311_REG02_CLKMGR2        0x02u
#define ES8311_REG03_CLKMGR3        0x03u
#define ES8311_REG04_CLKMGR4        0x04u
#define ES8311_REG05_CLKMGR5        0x05u
#define ES8311_REG06_CLKMGR6        0x06u
#define ES8311_REG07_CLKMGR7        0x07u
#define ES8311_REG08_CLKMGR8        0x08u
#define ES8311_REG09_SDP_IN         0x09u
#define ES8311_REG0A_SDP_OUT        0x0Au
#define ES8311_REG0B_SYS1           0x0Bu
#define ES8311_REG0C_SYS2           0x0Cu
#define ES8311_REG0D_SYS3           0x0Du
#define ES8311_REG0E_SYS4           0x0Eu
#define ES8311_REG10_SYS6           0x10u
#define ES8311_REG11_SYS7           0x11u
#define ES8311_REG12_SYS8           0x12u
#define ES8311_REG13_SYS9           0x13u
#define ES8311_REG14_SYS10          0x14u
#define ES8311_REG15_ADC1           0x15u
#define ES8311_REG16_ADC2           0x16u
#define ES8311_REG17_ADC3           0x17u
#define ES8311_REG18_ADC4           0x18u
#define ES8311_REG19_ADC5           0x19u
#define ES8311_REG1A_ADC6           0x1Au
#define ES8311_REG1B_ADC7           0x1Bu
#define ES8311_REG1C_ADC8           0x1Cu
#define ES8311_REG44_GPIO           0x44u
#define ES8311_REG45_GP             0x45u
#define ES8311_REGFD_CHIPID1        0xFDu
#define ES8311_REGFE_CHIPID2        0xFEu

// ============================================================================
// MODULE STATE (grouped in .bss to keep hot .data literal pools minimal)
// ============================================================================

static struct {
    bool              hw_running;
    volatile bool     detected;
    volatile bool     fallback_active;
    volatile bool     gate_enabled;
    uint8_t           wake_hits;
    uint8_t           gate_hits;
    volatile uint16_t chip_id;
    volatile uint16_t last_fill;
    uint32_t          cur_rate_hz;
    uint32_t          rd_word;
    uint32_t          gate_hold_rem;
    float             gate_gain;
    float             last_sample;
    volatile uint32_t underruns;
    volatile uint32_t overruns;
} km;

#define mic_hw_running      (km.hw_running)
#define mic_es_detected     (km.detected)
#define mic_fallback_active (km.fallback_active)
#define mic_wake_hits       (km.wake_hits)
#define mic_es_chip_id      (km.chip_id)
#define mic_last_fill       (km.last_fill)
#define mic_cur_rate_hz     (km.cur_rate_hz)
#define mic_rd_word         (km.rd_word)
#define mic_last_sample     (km.last_sample)
#define mic_underruns       (km.underruns)
#define mic_overruns        (km.overruns)

static int              mic_pio_offset      = -1;
static volatile uint8_t es8311_pga_reg      = 0x16u;  // MIC1P-MIC1N, +18 dB analog PGA (calibrated for mic/aux receivers like Bietrun WXM08)
static volatile uint8_t es8311_scale_reg    = 0x24u;  // ADC_SYNC=1 + 24 dB digital scale (ES8311 OSR=16 unity reference; +18 dB net gain)
static volatile uint8_t es8311_adc_vol_reg  = 0xBFu;  // 0.0 dB ADC digital volume

// Software mic noise gate + standalone wake thresholds:
//   - Threshold: -47 dBFS (37749 << 8 raw24 / 147 Q15) with 8-sample streak (~0.17 ms)
//     sits >4 dB above worst-case unplugged open-jack EMI (-51.2 dBFS) and >20 dB
//     above plugged-in idle (-67.4 dBFS), while opening instantly on soft speech.
//   - Attack:  ~1 ms (0.021/sample @ 48 kHz) click-free fade-in (never clips consonants)
//   - Hold:    30 s continuous hold so pauses mid-sentence / between songs stay open
//   - Release: ~150 ms smooth fade to true 0.0f (-inf dB) after 30 s of silence
#define KARAOKE_MIC_WAKE_RAW24      (37749 << 8)  // -47.0 dBFS in left-aligned 24-bit int32
#define KARAOKE_MIC_WAKE_PEAK       147u          // -47.0 dBFS in Q15 peak meter
#define KARAOKE_MIC_WAKE_HITS       8u
#define KARAOKE_MIC_GATE_HOLD_SEC   30u
static uint64_t          spdif_unlock_since_us = 0;
static bool              spdif_unlock_armed    = false;

// Deferred ES8311 I2C write queue (1 reg write serviced per main-loop tick to
// keep worst-case I2C latency well below the 0.67 ms low-latency audio budget)
#define ES_CMD_Q_SIZE 8u
#define ES_CMD_Q_MASK (ES_CMD_Q_SIZE - 1u)
typedef struct { uint8_t reg; uint8_t val; } EsRegWrite;
static EsRegWrite        es_cmd_q[ES_CMD_Q_SIZE];
static volatile uint8_t  es_cmd_head = 0;
static volatile uint8_t  es_cmd_tail = 0;

// ============================================================================
// I2C HELPERS (cold path only — NEVER called from hot audio or USB ISR!)
// ============================================================================

static bool es8311_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    int rc = i2c_write_timeout_us(KARAOKE_ES8311_I2C_INST,
                                  KARAOKE_ES8311_I2C_ADDR,
                                  buf, 2, false, 1500);
    return (rc == 2);
}

static bool es8311_read_reg(uint8_t reg, uint8_t *val) {
    int rc = i2c_write_timeout_us(KARAOKE_ES8311_I2C_INST,
                                  KARAOKE_ES8311_I2C_ADDR,
                                  &reg, 1, true, 1500);
    if (rc != 1) return false;
    rc = i2c_read_timeout_us(KARAOKE_ES8311_I2C_INST,
                             KARAOKE_ES8311_I2C_ADDR,
                             val, 1, false, 1500);
    return (rc == 1);
}

static bool es8311_probe_and_init(void) {
    // Fast-mode 400 kHz (supported per ES8311 datasheet p.5/10; ~70 us per 2-byte write).
    // External 5.1k pull-ups R5/R6 go to clean TPS7A2033 /3V3_OPT; disable RP2350
    // internal pull-ups to avoid coupling XIAO switching 3.3V buck noise into /3V3_OPT.
    i2c_init(KARAOKE_ES8311_I2C_INST, 400u * 1000u);
    gpio_set_function(KARAOKE_ES8311_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(KARAOKE_ES8311_I2C_SCL, GPIO_FUNC_I2C);
    gpio_disable_pulls(KARAOKE_ES8311_I2C_SDA);
    gpio_disable_pulls(KARAOKE_ES8311_I2C_SCL);

    busy_wait_ms(5);

    uint8_t id1 = 0, id2 = 0;
    bool ok = false;
    for (int attempt = 0; attempt < 5; attempt++) {
        if (es8311_read_reg(ES8311_REGFD_CHIPID1, &id1) &&
            es8311_read_reg(ES8311_REGFE_CHIPID2, &id2) &&
            id1 == 0x83u && id2 == 0x11u) {
            ok = true;
            break;
        }
        busy_wait_ms(5);
    }

    mic_es_chip_id = ((uint16_t)id1 << 8) | id2;
    if (!ok) {
        printf("Karaoke ES8311: probe failed (id=0x%04X)\n", mic_es_chip_id);
        mic_es_detected = false;
        return false;
    }

    // Soft reset -> release -> enable I2C noise immunity (written twice per ESP-ADF)
    ok = es8311_write_reg(ES8311_REG00_RESET, 0x1Fu);
    busy_wait_ms(20);
    ok &= es8311_write_reg(ES8311_REG00_RESET, 0x00u);
    ok &= es8311_write_reg(ES8311_REG44_GPIO,  0x08u);
    ok &= es8311_write_reg(ES8311_REG44_GPIO,  0x08u);

    // Clock Manager & startup timers before powering on CSM (slave mode, MSC=0):
    // SCLK (64*Fs) as internal MCLK -> *4 = 256*Fs (valid for 44.1/48/96 kHz)
    // Reg 0x01: MCLK_SEL=1 (SCLK), MCLK_ON=0 (pin 2 grounded), BCLK_ON=1, CLKADC_ON=1, ANACLKADC_ON=1
    ok &= es8311_write_reg(ES8311_REG01_CLKMGR1, 0x9Au);
    ok &= es8311_write_reg(ES8311_REG02_CLKMGR2, 0x10u);  // DIV_PRE=/1, MULT_PRE=4x
    ok &= es8311_write_reg(ES8311_REG03_CLKMGR3, 0x10u);  // single-speed, ADC OSR=16
    ok &= es8311_write_reg(ES8311_REG04_CLKMGR4, 0x10u);  // DAC OSR=16
    ok &= es8311_write_reg(ES8311_REG05_CLKMGR5, 0x00u);  // ADC/DAC clk div=/1
    ok &= es8311_write_reg(ES8311_REG06_CLKMGR6, 0x03u);  // normal BCLK polarity
    ok &= es8311_write_reg(ES8311_REG07_CLKMGR7, 0x00u);  // ASDOUT driven (not tri-stated)
    ok &= es8311_write_reg(ES8311_REG08_CLKMGR8, 0xFFu);
    ok &= es8311_write_reg(ES8311_REG0B_SYS1,    0x00u);  // minimal power-up timers
    ok &= es8311_write_reg(ES8311_REG0C_SYS2,    0x00u);
    ok &= es8311_write_reg(ES8311_REG10_SYS6,    0x1Fu);  // analog bias trim
    ok &= es8311_write_reg(ES8311_REG11_SYS7,    0x7Fu);
    ok &= es8311_write_reg(ES8311_REG00_RESET,   0x80u);  // CSM power-on (slave mode)

    // Serial Digital Port: 24-bit Standard I2S on ASDOUT, DAC SDP_IN muted
    ok &= es8311_write_reg(ES8311_REG09_SDP_IN,  0x40u);  // DAC SDP muted
    ok &= es8311_write_reg(ES8311_REG0A_SDP_OUT, 0x00u);  // ADC SDP unmuted, 24-bit I2S
    ok &= es8311_write_reg(ES8311_REG45_GP,      0x00u);

    // System & Analog Power-Up (ADC path only; DAC stays powered down since OUTP/OUTN are NC)
    ok &= es8311_write_reg(ES8311_REG0D_SYS3,    0x03u);  // power up analog/bias/vref, fast VMID charge
    ok &= es8311_write_reg(ES8311_REG0E_SYS4,    0x02u);  // power up PGA + ADC modulator
    ok &= es8311_write_reg(ES8311_REG12_SYS8,    0x02u);  // keep DAC powered down
    ok &= es8311_write_reg(ES8311_REG13_SYS9,    0x40u);  // keep reset default (HP/line driver off)

    // Analog input & ADC digital path:
    //   REG 0x14 = 0x16: MIC1P-MIC1N differential, PGA = +18 dB
    //   REG 0x15 = 0x00: ADC soft ramp off (software gate provides 1 ms attack / 30 s hold / 150 ms release)
    //   REG 0x16 = 0x24: ADC_SYNC=1 (standard audio clock) + 24 dB digital scale (OSR=16 unity -> +18 dB net)
    //   REG 0x17 = 0xBF: ADC digital volume = 0.0 dB (override reset default -95.5 dB!)
    //   REG 0x18 = 0x00: ALC off, ES8311 HW automute off (replaced by 30 s hold SW gate to true 0.0f)
    //   REG 0x1B = 0x0A: HPFS1=0x0A (no HW automute attenuation)
    //   REG 0x1C = 0x6A: ADC EQ bypass + digital DC-offset cancellation HPF enabled
    ok &= es8311_write_reg(ES8311_REG14_SYS10,   es8311_pga_reg);
    ok &= es8311_write_reg(ES8311_REG15_ADC1,    0x00u);
    ok &= es8311_write_reg(ES8311_REG16_ADC2,    es8311_scale_reg);
    ok &= es8311_write_reg(ES8311_REG17_ADC3,    es8311_adc_vol_reg);
    ok &= es8311_write_reg(ES8311_REG18_ADC4,    0x00u);
    ok &= es8311_write_reg(ES8311_REG19_ADC5,    0x00u);
    ok &= es8311_write_reg(ES8311_REG1A_ADC6,    0x00u);
    ok &= es8311_write_reg(ES8311_REG1B_ADC7,    0x0Au);
    ok &= es8311_write_reg(ES8311_REG1C_ADC8,    0x6Au);  // EQ bypass + DC HPF on

    // Let VMID/ADCVREF (1uF caps) and AC coupling caps settle, then switch to
    // normal VMID operation with unused DACVREF powered down.
    busy_wait_ms(30);
    ok &= es8311_write_reg(ES8311_REG0D_SYS3,    0x0Au);

    mic_es_detected = ok;
    printf("Karaoke ES8311: %s (id=0x%04X, PGA=0x%02X, SCALE=0x%02X, VOL=0x%02X)\n",
           ok ? "ready" : "init error", mic_es_chip_id,
           es8311_pga_reg, es8311_scale_reg, es8311_adc_vol_reg);
    return ok;
}

// ============================================================================
// PIO + DMA HELPERS
// ============================================================================

static inline __attribute__((always_inline)) uint32_t mic_write_word(void) {
    return (uint32_t)((dma_hw->ch[KARAOKE_MIC_DMA_CH].write_addr -
                       (uint32_t)(uintptr_t)mic_ring) >> 2u) &
           (KARAOKE_MIC_RING_WORDS - 1u);
}

static uint32_t mic_clkdiv_24_8(uint32_t sample_rate) {
    if (sample_rate == 0) sample_rate = 48000u;
    return audio_base_divider_16_8(sample_rate) * 2u;
}

static void mic_start_pio_dma(uint32_t sample_rate) {
    pio_sm_claim(KARAOKE_MIC_PIO, KARAOKE_MIC_SM);
    dma_channel_claim(KARAOKE_MIC_DMA_CH);

    // Ensure no stale DMA IRQ enable on our channel
    dma_irqn_set_channel_enabled(PICO_SPDIF_RX_DMA_IRQ, KARAOKE_MIC_DMA_CH, false);
    dma_irqn_acknowledge_channel(PICO_SPDIF_RX_DMA_IRQ, KARAOKE_MIC_DMA_CH);

    // Route BCK (GPIO 2), LRCK (GPIO 3), and DOUT (GPIO 4) to PIO1
    pio_gpio_init(KARAOKE_MIC_PIO, KARAOKE_MIC_BCK_PIN);
    pio_gpio_init(KARAOKE_MIC_PIO, KARAOKE_MIC_BCK_PIN + 1u);
    pio_gpio_init(KARAOKE_MIC_PIO, KARAOKE_MIC_DOUT_PIN);
    gpio_set_input_enabled(KARAOKE_MIC_DOUT_PIN, true);

    mic_pio_offset = pio_add_program(KARAOKE_MIC_PIO, &audio_i2s_rx_clkmaster_program);
    audio_i2s_rx_clkmaster_program_init(KARAOKE_MIC_PIO, KARAOKE_MIC_SM,
                                        (uint)mic_pio_offset,
                                        KARAOKE_MIC_DOUT_PIN, KARAOKE_MIC_BCK_PIN);

    uint32_t div = mic_clkdiv_24_8(sample_rate);
    pio_sm_set_clkdiv_int_frac(KARAOKE_MIC_PIO, KARAOKE_MIC_SM,
                               (uint16_t)(div >> 8u), (uint8_t)(div & 0xFFu));

    memset(mic_ring, 0, sizeof(mic_ring));
    mic_rd_word = 0;

    // RP2350 ENDLESS-mode DMA ring (IRQ-less, survives flash blackouts)
    dma_channel_config ca = dma_channel_get_default_config(KARAOKE_MIC_DMA_CH);
    channel_config_set_transfer_data_size(&ca, DMA_SIZE_32);
    channel_config_set_read_increment(&ca, false);
    channel_config_set_write_increment(&ca, true);
    channel_config_set_ring(&ca, true, KARAOKE_MIC_RING_BITS);
    channel_config_set_dreq(&ca, pio_get_dreq(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, false));
    dma_channel_set_config(KARAOKE_MIC_DMA_CH, &ca, false);
    dma_channel_set_read_addr(KARAOKE_MIC_DMA_CH, &KARAOKE_MIC_PIO->rxf[KARAOKE_MIC_SM], false);
    dma_channel_set_write_addr(KARAOKE_MIC_DMA_CH, mic_ring, false);
    dma_channel_set_trans_count(KARAOKE_MIC_DMA_CH,
                                dma_encode_endless_transfer_count(), true);

    // Preload bit counter and enter at start of a Left frame
    pio_sm_exec(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, pio_encode_set(pio_x, 29));
    pio_sm_exec(KARAOKE_MIC_PIO, KARAOKE_MIC_SM,
                pio_encode_jmp((uint)mic_pio_offset + audio_i2s_rx_clkmaster_wrap_target));
    pio_sm_set_enabled(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, true);

    mic_cur_rate_hz = sample_rate;
    mic_hw_running = true;
}

// ============================================================================
// PUBLIC API
// ============================================================================

void karaoke_mic_init(uint32_t sample_rate) {
    if (mic_hw_running) return;
    if (sample_rate == 0) sample_rate = 48000u;

    km.gate_enabled  = true;
    km.gate_hold_rem = 0;
    km.gate_gain     = 0.0f;
    km.gate_hits     = 0;

    // Start I2S BCK/LRCK clocks BEFORE powering up ES8311 CSM so SCLK (used as
    // internal MCLK via Reg 0x01[7]=1) is already stable when ES8311 wakes up.
    mic_start_pio_dma(sample_rate);
    (void)es8311_probe_and_init();
    karaoke_mic_reanchor();
}

void karaoke_mic_set_rate(uint32_t sample_rate) {
    if (!mic_hw_running) return;
    if (sample_rate == 0) sample_rate = 48000u;
    if (sample_rate == mic_cur_rate_hz) {
        karaoke_mic_reanchor();
        return;
    }

    // Pause SM, abort DMA, clear FIFO, update divider, restart at Left boundary.
    // ES8311 clock ratios (64*Fs SCLK -> *4 = 256*Fs) are identical across
    // 44.1 / 48 / 96 kHz, so no I2C writes are needed on rate changes.
    pio_sm_set_enabled(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, false);
    dma_channel_abort(KARAOKE_MIC_DMA_CH);
    dma_channel_hw_addr(KARAOKE_MIC_DMA_CH)->transfer_count = 0;

    pio_sm_clear_fifos(KARAOKE_MIC_PIO, KARAOKE_MIC_SM);
    pio_sm_restart(KARAOKE_MIC_PIO, KARAOKE_MIC_SM);

    uint32_t div = mic_clkdiv_24_8(sample_rate);
    pio_sm_set_clkdiv_int_frac(KARAOKE_MIC_PIO, KARAOKE_MIC_SM,
                               (uint16_t)(div >> 8u), (uint8_t)(div & 0xFFu));

    memset(mic_ring, 0, sizeof(mic_ring));
    mic_rd_word = 0;

    dma_channel_set_write_addr(KARAOKE_MIC_DMA_CH, mic_ring, false);
    dma_channel_set_trans_count(KARAOKE_MIC_DMA_CH,
                                dma_encode_endless_transfer_count(), true);

    pio_sm_exec(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, pio_encode_set(pio_x, 29));
    pio_sm_exec(KARAOKE_MIC_PIO, KARAOKE_MIC_SM,
                pio_encode_jmp((uint)mic_pio_offset + audio_i2s_rx_clkmaster_wrap_target));
    pio_sm_set_enabled(KARAOKE_MIC_PIO, KARAOKE_MIC_SM, true);
    mic_cur_rate_hz = sample_rate;

    // Let target frames accumulate so the first mixed block has fresh data
    busy_wait_us((uint64_t)KARAOKE_MIC_TARGET_FRAMES * 1000000ull / sample_rate + 500u);
    karaoke_mic_reanchor();
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
void karaoke_mic_reanchor(void) {
    if (!mic_hw_running) return;
    uint32_t wr = mic_write_word() & ~1u;
    mic_rd_word = (wr - (KARAOKE_MIC_TARGET_FRAMES * 2u)) & (KARAOKE_MIC_RING_WORDS - 1u);
    mic_last_fill = KARAOKE_MIC_TARGET_FRAMES;
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
void karaoke_mic_discard_queued(void) {
    if (!mic_hw_running) return;
    mic_rd_word = mic_write_word() & ~1u;
    mic_last_fill = 0;
}

// ============================================================================
// HOT PATH (RAM-resident: called per audio block from SPDIF/USB/standalone)
// ============================================================================

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
void karaoke_mic_fill_input_bufs(uint32_t frames) {
    if (frames == 0) return;
    if (frames > AUDIO_BUFFER_SAMPLES) frames = AUDIO_BUFFER_SAMPLES;

    float *dst_mic = buf_in_ext[KARAOKE_MIC_INPUT_CH - NUM_STEREO_INPUTS];
    float *dst_aux = buf_in_ext[KARAOKE_MIC_AUX_CH - NUM_STEREO_INPUTS];

    // Auxiliary channel 3 is unused (mono ADC lives on Input 2)
    memset(dst_aux, 0, frames * sizeof(float));

    if (!mic_hw_running || !mic_es_detected) {
        memset(dst_mic, 0, frames * sizeof(float));
        if (mic_hw_running) {
            mic_rd_word = (mic_rd_word + frames * 2u) & (KARAOKE_MIC_RING_WORDS - 1u);
            mic_last_fill = 0;
        }
        return;
    }

    uint32_t wr = mic_write_word();
    __dmb();
    uint32_t avail_words = (wr - mic_rd_word) & (KARAOKE_MIC_RING_WORDS - 1u);
    uint32_t avail_frames = avail_words >> 1u;

    // Recover cleanly if a flash blackout or transient built excess backlog
    if (avail_frames > KARAOKE_MIC_HIGH_WATER) {
        if (!preset_loading) mic_overruns++;
        mic_rd_word = ((wr & ~1u) - (KARAOKE_MIC_TARGET_FRAMES * 2u)) &
                      (KARAOKE_MIC_RING_WORDS - 1u);
        avail_frames = KARAOKE_MIC_TARGET_FRAMES;
    }

    bool had_underrun = false;
    uint32_t take = frames;
    if (avail_frames < frames) {
        if (!preset_loading) mic_underruns++;
        take = avail_frames;
        had_underrun = true;
    }

    const float scale = (1.0f / 2147483648.0f) * global_preamp_linear[KARAOKE_MIC_INPUT_CH];
    const uint32_t hold_reset = (mic_cur_rate_hz ? mic_cur_rate_hz : 48000u) * KARAOKE_MIC_GATE_HOLD_SEC;
    uint32_t idx   = mic_rd_word;
    uint32_t ghold = km.gate_hold_rem;
    uint8_t  ghits = km.gate_hits;
    float    ggain = km.gate_gain;
    bool     gen   = km.gate_enabled;
    float    last  = mic_last_sample;

    for (uint32_t i = 0; i < take; i++) {
        // ES8311 outputs mono ADC on both L & R; bit[31:8] = 24-bit signed audio
        int32_t raw = (int32_t)(mic_ring[idx] & 0xFFFFFF00u);
        idx = (idx + 2u) & (KARAOKE_MIC_RING_WORDS - 1u);
        uint32_t araw = (raw < 0) ? (uint32_t)(-raw) : (uint32_t)raw;
        if (araw > (uint32_t)KARAOKE_MIC_WAKE_RAW24) {
            if (++ghits >= KARAOKE_MIC_WAKE_HITS) {
                ghits = KARAOKE_MIC_WAKE_HITS;
                ghold = hold_reset;
            }
        } else if (ghits > 0u) {
            ghits--;
        }
        if (gen) {
            if (ghold > 0u) {
                ghold--;
                ggain += 0.021f;           // ~1 ms ultra-fast click-free attack
                if (ggain > 1.0f) ggain = 1.0f;
            } else if (ggain > 0.0f) {
                ggain -= 0.00014f;         // ~150 ms smooth fade to true 0.0f
                if (ggain < 0.0f) ggain = 0.0f;
            }
        } else {
            ggain = 1.0f;
        }
        last = (float)raw * scale * ggain;
        dst_mic[i] = last;
    }
    km.gate_hold_rem = ghold;
    km.gate_hits     = ghits;
    km.gate_gain     = ggain;

    // Smoothly decay tail on any rare transient underrun and re-anchor back to
    // target cushion (since ES8311 runs at 0 ppm drift, leaving fill at 0 would
    // otherwise keep underrunning on every subsequent block).
    if (had_underrun) {
        for (uint32_t i = take; i < frames; i++) {
            last *= 0.85f;
            dst_mic[i] = last;
        }
        mic_rd_word = ((wr & ~1u) - (KARAOKE_MIC_TARGET_FRAMES * 2u)) &
                      (KARAOKE_MIC_RING_WORDS - 1u);
        mic_last_fill = KARAOKE_MIC_TARGET_FRAMES;
    } else {
        mic_rd_word = idx;
        mic_last_fill = (uint16_t)(avail_frames - take);
    }
    mic_last_sample = last;
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
uint32_t karaoke_mic_pace_block(void) {
    if (!mic_hw_running) return 0;

    uint32_t wr = mic_write_word();
    __dmb();
    uint32_t avail_frames = ((wr - mic_rd_word) & (KARAOKE_MIC_RING_WORDS - 1u)) >> 1u;

    uint32_t min_frames, max_frames = producer_block_bounds(&min_frames);
    if (max_frames == 0 || avail_frames < min_frames) return 0;
    if (max_frames > AUDIO_BUFFER_SAMPLES) max_frames = AUDIO_BUFFER_SAMPLES;

    // Overrun / lap guard: keep below KARAOKE_MIC_HIGH_WATER so the shared
    // consumer never double-triggers a 128-frame backlog re-anchor.
    if (avail_frames > KARAOKE_MIC_HIGH_WATER) {
        if (!preset_loading) mic_overruns++;
        mic_rd_word = ((wr & ~1u) - (max_frames * 2u)) & (KARAOKE_MIC_RING_WORDS - 1u);
        avail_frames = max_frames;
    }

    return (avail_frames > max_frames) ? max_frames : avail_frames;
}

DSP_TIME_CRITICAL __attribute__((optimize("Os")))
uint32_t karaoke_mic_poll_standalone(void) {
    uint32_t frames = karaoke_mic_pace_block();
    if (frames == 0) return 0;

    // Optical input is absent/unlocked -> silence on Optical L/R
    memset(buf_l, 0, frames * sizeof(float));
    memset(buf_r, 0, frames * sizeof(float));

    karaoke_mic_fill_input_bufs(frames);
    karaoke_usb_mix_fill_input_bufs(frames, audio_state.freq);
    process_input_block(frames);
    return frames;
}

// ============================================================================
// STANDALONE FALLBACK STATE & DIAGNOSTICS
// ============================================================================

bool DSP_TIME_CRITICAL karaoke_mic_is_fallback_active(void) {
    return mic_fallback_active;
}

void karaoke_mic_set_fallback_active(bool active) {
    mic_fallback_active = active;
    if (!active) mic_wake_hits = 0;
}

void karaoke_mic_note_spdif_unlocked(void) {
    if (!spdif_unlock_armed) {
        spdif_unlock_since_us = time_us_64();
        spdif_unlock_armed = true;
    }
}

void karaoke_mic_note_spdif_locked(void) {
    spdif_unlock_armed = false;
    mic_wake_hits = 0;
}

void karaoke_mic_mark_standby(void) {
    uint64_t now = time_us_64();
    spdif_unlock_since_us = (now >= KARAOKE_FALLBACK_DELAY_US)
                                ? (now - KARAOKE_FALLBACK_DELAY_US)
                                : 0ull;
    spdif_unlock_armed = true;
    mic_wake_hits = 0;
}

bool karaoke_mic_fallback_delay_elapsed(void) {
    if (!spdif_unlock_armed) return false;
    return (time_us_64() - spdif_unlock_since_us) >= KARAOKE_FALLBACK_DELAY_US;
}

bool karaoke_mic_has_signal(void) {
    if (!mic_hw_running || !mic_es_detected) return false;

    // While fallback is active, keep Optical Out alive for the full 30 s mic gate hold
    // (or above wake threshold when software gate is manually disabled).
    if (mic_fallback_active) {
        return km.gate_enabled
                   ? (km.gate_hold_rem > 0u)
                   : (global_status.peaks[KARAOKE_MIC_INPUT_CH] > KARAOKE_MIC_WAKE_PEAK);
    }

    // In dark standby (fallback inactive, Optical unlocked), passively drain & scan
    // fresh DMA words so mic_ring stays fresh and wakes Optical TX on real audio.
    bool active = false;
    uint32_t wr = mic_write_word() & ~1u;
    __dmb();
    uint32_t avail_frames = ((wr - mic_rd_word) & (KARAOKE_MIC_RING_WORDS - 1u)) >> 1u;
    uint32_t idx = mic_rd_word;
    uint8_t hits = mic_wake_hits;
    for (uint32_t i = 0; i < avail_frames; i++) {
        int32_t raw = (int32_t)(mic_ring[idx] & 0xFFFFFF00u);
        idx = (idx + 2u) & (KARAOKE_MIC_RING_WORDS - 1u);
        if (raw > KARAOKE_MIC_WAKE_RAW24 || raw < -KARAOKE_MIC_WAKE_RAW24) {
            if (hits < (KARAOKE_MIC_WAKE_HITS * 2u)) hits++;
            if (hits >= KARAOKE_MIC_WAKE_HITS) active = true;
        } else if (hits > 0u) {
            hits--;
        }
    }
    mic_wake_hits = hits;
    mic_rd_word = idx;
    mic_last_fill = 0;
    if (active) {
        km.gate_hold_rem = (mic_cur_rate_hz ? mic_cur_rate_hz : 48000u) * KARAOKE_MIC_GATE_HOLD_SEC;
    }
    return active;
}

// ============================================================================
// RUNTIME ES8311 CONTROL (deferred to main loop; 1 I2C write per tick)
// ============================================================================

static bool es_cmd_push_locked(uint8_t reg, uint8_t val) {
    uint8_t next = (uint8_t)((es_cmd_head + 1u) & ES_CMD_Q_MASK);
    if (next == es_cmd_tail) return false;
    es_cmd_q[es_cmd_head].reg = reg;
    es_cmd_q[es_cmd_head].val = val;
    es_cmd_head = next;
    return true;
}

bool karaoke_mic_queue_es8311_cmd(uint8_t subcmd, uint8_t arg0, uint8_t arg1) {
    uint32_t f = save_and_disable_interrupts();
    bool ok = false;
    uint8_t free_slots = (uint8_t)((es_cmd_tail - es_cmd_head - 1u) & ES_CMD_Q_MASK);

    switch (subcmd) {
        case 0: {
            uint8_t step = arg0 / 3u;
            if (step > 10u) step = 10u;
            ok = es_cmd_push_locked(ES8311_REG14_SYS10, (uint8_t)(0x10u | step));
            break;
        }
        case 1: {
            uint8_t step = arg0 / 6u;
            if (step > 7u) step = 7u;
            ok = es_cmd_push_locked(ES8311_REG16_ADC2, (uint8_t)(0x20u | step));
            break;
        }
        case 2:
            ok = es_cmd_push_locked(ES8311_REG17_ADC3, arg0);
            break;
        case 3:
            ok = es_cmd_push_locked(arg0, arg1);
            break;
        case 4: {
            km.gate_enabled = (arg0 != 0u);
            if (!km.gate_enabled) {
                km.gate_gain = 1.0f;
            } else if (km.gate_hold_rem == 0u) {
                km.gate_gain = 0.0f;
            }
            (void)arg1;
            (void)free_slots;
            ok = true;
            break;
        }
        default:
            break;
    }

    restore_interrupts(f);
    return ok;
}

void karaoke_mic_service(void) {
    if (es_cmd_head == es_cmd_tail) return;

    uint32_t f = save_and_disable_interrupts();
    if (es_cmd_head == es_cmd_tail) {
        restore_interrupts(f);
        return;
    }
    EsRegWrite cmd = es_cmd_q[es_cmd_tail];
    es_cmd_tail = (uint8_t)((es_cmd_tail + 1u) & ES_CMD_Q_MASK);
    restore_interrupts(f);

    if (!mic_es_detected) return;

    if (es8311_write_reg(cmd.reg, cmd.val)) {
        if (cmd.reg == ES8311_REG14_SYS10)      es8311_pga_reg     = cmd.val;
        else if (cmd.reg == ES8311_REG16_ADC2)  es8311_scale_reg   = cmd.val;
        else if (cmd.reg == ES8311_REG17_ADC3)  es8311_adc_vol_reg = cmd.val;
    }
}

void karaoke_mic_get_diag(KaraokeMicDiag *out) {
    if (!out) return;
    out->es8311_detected    = mic_es_detected;
    out->es8311_chip_id     = mic_es_chip_id;
    out->es8311_pga_reg     = es8311_pga_reg;
    out->es8311_scale_reg   = es8311_scale_reg;
    out->es8311_adc_vol_reg = es8311_adc_vol_reg;
    out->ring_fill_frames   = mic_last_fill;
    out->underruns          = mic_underruns;
    out->overruns           = mic_overruns;
    out->fallback_active    = mic_fallback_active;
}

bool karaoke_mic_owns_pin(uint8_t pin) {
    return pin == KARAOKE_ES8311_I2C_SDA ||
           pin == KARAOKE_ES8311_I2C_SCL ||
           pin == KARAOKE_MIC_BCK_PIN ||
           pin == (uint8_t)(KARAOKE_MIC_BCK_PIN + 1u) ||
           pin == KARAOKE_MIC_DOUT_PIN;
}

int karaoke_mic_i2c_instance(void) {
    return KARAOKE_ES8311_I2C_IDX;
}

#endif // DSPI_KARAOKE_3A

/*
 * Seeed Studio XIAO RP2350 board header for XIAO DSPi Karaoke 3A Rev 3.0
 * (Hardware/hardware_xiao_karaoke_3a: Dual-TOSLINK + Everest ES8311 + 3.5mm TRS).
 *
 * Uses the 2 MB flash sizing from seeed_xiao_rp2350_2mb.h (NEVER 4 MB!) and
 * enables the concurrent ES8311 3.5mm + Optical S/PDIF mixer (DSPI_KARAOKE_3A).
 */

#ifndef _BOARDS_SEEED_XIAO_RP2350_KARAOKE_3A_H
#define _BOARDS_SEEED_XIAO_RP2350_KARAOKE_3A_H

// Repeated directly here because Pico SDK's CMake parser scans only the top-level
// board header for pico_board_cmake_set* directives.
pico_board_cmake_set(PICO_PLATFORM, rp2350)
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)

#ifndef DSPI_USB_PRODUCT_NAME
#define DSPI_USB_PRODUCT_NAME "DSPi Karaoke"
#endif

#ifndef DSPI_USB_STEREO_ONLY
#define DSPI_USB_STEREO_ONLY 1
#endif

#ifndef USB_BCD_DEVICE
#define USB_BCD_DEVICE 0x0205
#endif

#ifndef DSPI_KARAOKE_3A
#define DSPI_KARAOKE_3A 1
#endif

// Hardware Option 3A Rev 3.0 fixed pin contract (verified against netlist.xml):
//   I2C1 (ES8311 ctrl, addr 0x18, CE=GND): SDA = D0/GPIO26, SCL = D1/GPIO27
//   PIO1 I2S (ES8311 ADC, MCLK=GND -> SCLK as MCLK):
//     BCK  = D8/GPIO2, LRCK = D10/GPIO3 (BCK+1), ASDOUT = D9/GPIO4
//   Optical TOSLINK:
//     RX (J1 ORJ-8) = D3/GPIO5 (DSPi default PICO_SPDIF_RX_PIN_DEFAULT)
//     TX (J4 OTJ-8) = D4/GPIO6 (DSPi default PICO_AUDIO_SPDIF_PIN)
#define KARAOKE_ES8311_I2C_INST   i2c1
#define KARAOKE_ES8311_I2C_IDX    1
#define KARAOKE_ES8311_I2C_SDA    26u
#define KARAOKE_ES8311_I2C_SCL    27u
#define KARAOKE_ES8311_I2C_ADDR   0x18u
#define KARAOKE_MIC_BCK_PIN       2u
#define KARAOKE_MIC_DOUT_PIN      4u

// Keep default I2S slave BCK/LRCK pair off ES8311 I2C1 (GPIO 26/27) and master BCK (14/15)
#ifndef PICO_I2S_BCK_PIN_SLAVE
#define PICO_I2S_BCK_PIN_SLAVE    12
#endif

#include "seeed_xiao_rp2350_2mb.h"

#endif

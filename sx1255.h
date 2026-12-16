#ifndef SX1255_H
#define SX1255_H

// SX1255 IQ transceiver control over Linux spidev, with the reset line on a
// GPIO (libgpiod v2).
//
// The library drives one chip and keeps its state (SPI file descriptor,
// reset line) in globals. It is not thread safe: call it from one thread,
// or serialize the calls.
//
// Return values: functions returning int give 0 on success and -1 on error
// (SPI or GPIO failure, library not initialized, invalid argument), unless
// noted otherwise. Errors are also printed to stderr.
//
// Typical start-up: sx1255_init(), sx1255_reset(), sx1255_set_rate(), the
// frequencies and gains, then sx1255_enable_rx() and/or sx1255_enable_tx().
// The reset restores the register defaults, so configure after it.

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Configuration constants
#ifndef SX1255_CLK_FREQ
#define SX1255_CLK_FREQ 32000000ULL // reference clock in Hz (LinHT: 32 MHz TCXO)
#endif

#define SX1255_MAX_SEQ_RW 16 // how many registers can be written to / read from in a sequence

// PLL lock wait used by the frequency and path enable functions.
// Datasheet Rev 3.1 worst case: crystal oscillator wake-up 500 us,
// PLL wake-up 150 us. The timeout leaves a wide margin on top of that.
#ifndef SX1255_PLL_LOCK_TIMEOUT_US
#define SX1255_PLL_LOCK_TIMEOUT_US 5000U
#endif
#define SX1255_PLL_POLL_US 20U // interval between lock status reads

// Manual reset, datasheet Rev 3.1 section 6.2.2: hold RESET high for more
// than 100 us, then wait 5 ms before using the chip. Both values doubled or more.
#ifndef SX1255_RESET_PULSE_US
#define SX1255_RESET_PULSE_US 1000U
#endif
#ifndef SX1255_RESET_WAIT_US
#define SX1255_RESET_WAIT_US 10000U
#endif

// Wait before reading the I2S status flag after a sample rate change
#ifndef SX1255_RATE_SETTLE_US
#define SX1255_RATE_SETTLE_US 10000U
#endif

// SX1255 sample rate options
typedef enum
{
    SX1255_RATE_125K,
    SX1255_RATE_250K,
    SX1255_RATE_500K
} sx1255_rate_t;

// ---- Initialization and cleanup ----

// Open the SPI device (e.g. "/dev/spidev0.0") and request the reset line
// ('reset_pin_offset' on 'gpio_chip_path', e.g. "/dev/gpiochip0", 22).
// Calling it again releases the previous setup first.
int sx1255_init(const char* spi_device, const char* gpio_chip_path, int reset_pin_offset);

// Release the SPI device and the reset line. Safe to call more than once.
void sx1255_cleanup(void);

// Pulse the reset line and wait until the chip is ready. All registers
// return to their defaults.
int sx1255_reset(void);

// ---- Low-level register access ----

int sx1255_write_reg(uint8_t addr, uint8_t val);
int sx1255_write_reg_seq(uint8_t start_addr, const uint8_t* inp_seq, uint8_t seq_len); // seq_len <= SX1255_MAX_SEQ_RW

// Read one register into *val. Use this when a read error must be noticed.
int sx1255_read_reg_checked(uint8_t addr, uint8_t *val);

// Read one register. Returns 0 on error, which is also a valid register
// value, prefer sx1255_read_reg_checked() where that matters.
uint8_t sx1255_read_reg(uint8_t addr);

int sx1255_read_reg_seq(uint8_t start_addr, uint8_t* out_seq, uint8_t seq_len); // seq_len <= SX1255_MAX_SEQ_RW

// ---- Frequency control ----

// Set the RX or TX carrier frequency in Hz. Frequencies above the 24-bit
// register range (about 512 MHz with the 32 MHz reference) are rejected.
// The datasheet range is 400-510 MHz. If the PLL is running, waits for it
// to lock and returns -1 when it does not lock in time.
int sx1255_set_rx_freq(uint32_t freq);
int sx1255_set_tx_freq(uint32_t freq);

// ---- Sample rate ----

// Set the I/Q sample rate and the RX and TX filter bandwidths that go with
// it. Unknown values select 125 kSa/s.
// Returns 0 when the I2S interface runs, 1 when the chip reports an I2S
// error (I2S off), -1 on an SPI error.
int8_t sx1255_set_rate(sx1255_rate_t rate);

// ---- Gains ----
// Out of range values select the default noted for each function.

int sx1255_set_lna_gain(uint8_t gain_db);  // RX LNA, 0..48 dB in 6 steps (above 48: maximum)
int sx1255_set_pga_gain(uint8_t gain_db);  // RX PGA, 0..30 dB in 2 dB steps (above 30: 30 dB)
int sx1255_set_dac_gain(int8_t gain_db);   // TX DAC: -9, -6, -3 or 0 dB (default -3 dB)
int sx1255_set_mixer_gain(float gain_db);  // TX mixer, -37.5..-7.5 dB in 2 dB steps (default -9.5 dB)

// ---- PLL bandwidth ----

int sx1255_set_rx_pll_bw(uint16_t bw_khz); // 75, 150, 225 or 300 kHz (default 75 kHz)
int sx1255_set_tx_pll_bw(uint16_t bw_khz); // 75, 150, 225 or 300 kHz (default 75 kHz)

// ---- Path enable/disable ----

// TX path: front end and PLL, then, once the TX PLL is locked, the PA
// driver. Returns -1 and leaves the PA driver off if the PLL does not lock.
int sx1255_enable_tx(bool enable);
int sx1255_enable_tx_pa(bool enable);        // PA driver only
int sx1255_enable_tx_frontend(bool enable);  // front end and PLL only, waits for the TX PLL lock

// RX path, waits for the RX PLL lock when enabling
int sx1255_enable_rx(bool enable);

int sx1255_enable_rf_loopback(bool enable);  // internal TX to RX loopback

// ---- Fast T/R switching ----

// Bits of the mode register (RegMode, 0x00)
#define SX1255_MODE_REF    (1 << 0) // PDS and oscillator
#define SX1255_MODE_RX     (1 << 1) // RX front end and RX PLL
#define SX1255_MODE_TX     (1 << 2) // TX front end and TX PLL
#define SX1255_MODE_DRIVER (1 << 3) // PA driver

// Write the whole mode register: one SPI transfer, no read back and no
// wait. The RX and TX parts have their own PLLs, so a half-duplex radio
// can keep the TX PLL locked all the time (SX1255_MODE_TX set in receive)
// and switch with one write each way:
//
//   receive:  SX1255_MODE_REF | SX1255_MODE_RX | SX1255_MODE_TX
//   transmit: SX1255_MODE_REF | SX1255_MODE_TX | SX1255_MODE_DRIVER
//             (add SX1255_MODE_RX to keep the receiver running)
//
// The caller is responsible for the PLL lock: check sx1255_get_pll_status()
// once after the set-up, or call sx1255_wait_pll_lock() after the write.
int sx1255_set_mode(uint8_t mode);
int sx1255_get_mode(uint8_t *mode);

// SPI clock in Hz for all later transfers. The default is 500 kHz; the
// chip accepts up to 10 MHz (datasheet Rev 3.1, section 2.4.5).
int sx1255_set_spi_speed(uint32_t hz);

// ---- Status ----

// Current PLL lock flags. On a read error both are reported unlocked and
// the function returns -1.
int sx1255_get_pll_status(bool* tx_locked, bool* rx_locked);

// Wait up to timeout_us for the selected PLLs to lock: 0 = locked, -1 = timeout or read error
int sx1255_wait_pll_lock(bool tx, bool rx, uint32_t timeout_us);

uint8_t sx1255_get_chip_version(void); // 0x11 for V1A

#ifdef __cplusplus
}
#endif

#endif // SX1255_H

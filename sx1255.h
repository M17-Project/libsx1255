#ifndef SX1255_H
#define SX1255_H

#include <stdint.h>
#include <stdbool.h>

// Configuration constants
#ifndef SX1255_CLK_FREQ
#define SX1255_CLK_FREQ 32000000ULL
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

// Library initialization and cleanup
int sx1255_init(const char* spi_device, const char* gpio_chip_path, int reset_pin_offset);
void sx1255_cleanup(void);

// Reset functionality
int sx1255_reset(void);

// Low-level register access
int sx1255_write_reg(uint8_t addr, uint8_t val);
int sx1255_write_reg_seq(uint8_t start_addr, const uint8_t* inp_seq, uint8_t seq_len);
uint8_t sx1255_read_reg(uint8_t addr);
int sx1255_read_reg_seq(uint8_t start_addr, uint8_t* out_seq, uint8_t seq_len);

// Frequency control
int sx1255_set_rx_freq(uint32_t freq);
int sx1255_set_tx_freq(uint32_t freq);

// Sample rate configuration
int8_t sx1255_set_rate(sx1255_rate_t rate);

// Gain controls
void sx1255_set_lna_gain(uint8_t gain_db);
void sx1255_set_pga_gain(uint8_t gain_db);
void sx1255_set_dac_gain(int8_t gain_db);
void sx1255_set_mixer_gain(float gain_db);

// PLL bandwidth configuration
void sx1255_set_rx_pll_bw(uint16_t bw_khz);
void sx1255_set_tx_pll_bw(uint16_t bw_khz);

// Path enable/disable
void sx1255_enable_tx(bool enable);
void sx1255_enable_tx_pa(bool enable);
void sx1255_enable_tx_frontend(bool enable);
void sx1255_enable_rx(bool enable);
void sx1255_enable_rf_loopback(bool enable);

// Status functions
void sx1255_get_pll_status(bool* tx_locked, bool* rx_locked);
int sx1255_wait_pll_lock(bool tx, bool rx, uint32_t timeout_us); // 0 = locked, -1 = timeout
uint8_t sx1255_get_chip_version(void);

#endif // SX1255_H
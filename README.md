# libsx1255

A C library for controlling the SX1255 radio transceiver chip via SPI interface with GPIO reset functionality.

## Building

```bash
# Build static and shared libraries
make

# Build example program
make example

# Clean build artifacts
make clean
```

## Usage

```c
#include "sx1255.h"

// Initialize library
sx1255_init("/dev/spidev0.0", "/dev/gpiochip0", 22);

// Reset device
sx1255_reset();

// Configure frequencies
sx1255_set_rx_freq(433475000);  // 433.475 MHz
sx1255_set_tx_freq(438000000);  // 438 MHz

// Set sample rate
sx1255_set_rate(SX1255_RATE_500K);

// Configure gains
sx1255_set_lna_gain(48);
sx1255_set_pga_gain(30);

// Enable paths
sx1255_enable_rx(true);
sx1255_enable_tx(true);

// Cleanup
sx1255_cleanup();
```

## API Functions

The header (`sx1255.h`) documents every function with its units, ranges and
return values. Functions returning `int` give 0 on success and -1 on an error
(SPI or GPIO failure, library not initialized, frequency out of range). The
setters read a register before changing some of its bits and write nothing if
that read fails. The library drives one chip and is not thread safe.

### Initialization
- `sx1255_init()` - Initialize SPI and GPIO
- `sx1255_cleanup()` - Release resources
- `sx1255_reset()` - Hardware reset

### Frequency Control
- `sx1255_set_rx_freq()` - Set RX frequency
- `sx1255_set_tx_freq()` - Set TX frequency

### Configuration
- `sx1255_set_rate()` - Set sample rate (125K/250K/500K) and the matching RX ADC, RX roofing and TX FIR-DAC filter bandwidths
- `sx1255_set_lna_gain()` - Set LNA gain (0-48 dB)
- `sx1255_set_pga_gain()` - Set PGA gain (0-30 dB)
- `sx1255_set_dac_gain()` - Set DAC gain (-9/-6/-3/0 dB)
- `sx1255_set_mixer_gain()` - Set mixer gain (-37.5 to -7.5 dB)

### PLL Control
- `sx1255_set_rx_pll_bw()` - Set RX PLL bandwidth
- `sx1255_set_tx_pll_bw()` - Set TX PLL bandwidth

### Path Control
- `sx1255_enable_rx()` - Enable/disable RX path
- `sx1255_enable_tx()` - Enable/disable TX path (PA driver only after the TX PLL locks)
- `sx1255_enable_tx_frontend()`, `sx1255_enable_tx_pa()` - TX front end and PA driver separately
- `sx1255_enable_rf_loopback()` - Internal TX to RX loopback

### Fast T/R Switching
- `sx1255_set_mode()` - Write the whole mode register in one SPI transfer (`SX1255_MODE_REF`, `_RX`, `_TX`, `_DRIVER`), without read back or wait
- `sx1255_get_mode()` - Read the mode register
- `sx1255_set_spi_speed()` - SPI clock for later transfers (default 500 kHz, the chip accepts up to 10 MHz)

The RX and TX parts have their own PLLs. A half-duplex radio can keep the TX PLL
locked all the time and switch with one write each way:

```c
// receive: TX front end stays on, PA driver off
sx1255_set_mode(SX1255_MODE_REF | SX1255_MODE_RX | SX1255_MODE_TX);
sx1255_wait_pll_lock(false, true, SX1255_PLL_LOCK_TIMEOUT_US);

// transmit: receiver off, PA driver on (check the TX PLL lock first)
sx1255_set_mode(SX1255_MODE_REF | SX1255_MODE_TX | SX1255_MODE_DRIVER);
```

Measured on LinHT (i.MX93, spidev): one transfer takes 65 us at 500 kHz and 34 us at
4 MHz, and the RX PLL reports lock about 80 us after the mode write (worst 200 us).

### Low-level Access
- `sx1255_read_reg_checked()` - Read register, reports read errors
- `sx1255_read_reg()` - Read register (returns 0 on an error)
- `sx1255_write_reg()` - Write register
- `sx1255_read_reg_seq()`, `sx1255_write_reg_seq()` - Read or write consecutive registers

### Status
- `sx1255_get_pll_status()` - Get PLL lock status
- `sx1255_wait_pll_lock()` - Wait for TX and/or RX PLL lock, with a timeout in microseconds
- `sx1255_get_chip_version()` - Get chip version

## Timing

Register read and write functions do not add any delay. Waits happen only where
the chip needs time to settle:

- `sx1255_enable_rx(true)`, `sx1255_enable_tx(true)` and `sx1255_enable_tx_frontend(true)`
  return once the corresponding PLL reports lock.
- `sx1255_set_rx_freq()` and `sx1255_set_tx_freq()` wait for lock if that PLL is
  running, and return -1 if it does not lock in time (for example, a frequency
  outside the PLL range).
- `sx1255_set_rate()` waits `SX1255_RATE_SETTLE_US` before reading the I2S status flag.
- `sx1255_reset()` holds the reset line high for `SX1255_RESET_PULSE_US` (1 ms) and then
  waits `SX1255_RESET_WAIT_US` (10 ms), per datasheet Rev 3.1 section 6.2.2.

The lock timeout is `SX1255_PLL_LOCK_TIMEOUT_US` (5 ms by default) and can be
overridden at compile time.

## Installation

```bash
make install    # Install to /usr/
make uninstall  # Remove from /usr/
```

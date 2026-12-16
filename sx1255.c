#include "sx1255.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <string.h>
#include <fcntl.h>
#include <math.h>
#include <errno.h>
#include <time.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>
#include <gpiod.h>

// SPI configuration
static uint8_t bits = 8;
static uint32_t speed = 500000;
static uint8_t mode = SPI_MODE_0;

// Device paths and configuration
static const char *spi_device = NULL;
static const char *gpio_chip_path = NULL;
static int fd = -1;
static int rst_pin_offset = 22;

// Global libgpiod handles
static struct gpiod_chip *chip_v2 = NULL;
static struct gpiod_line_request *rst_line_request = NULL;

// true when sx1255_init() has opened the SPI device, prints an error otherwise
// (errno is meaningless here, so no perror())
static bool spi_ready(const char *fn)
{
    if (fd < 0)
    {
        fprintf(stderr, "%s: SX1255 not initialized\n", fn);
        return false;
    }
    return true;
}

// Internal SPI initialization, leaves fd at -1 on failure
static int spi_init(const char *dev)
{
    int ret;

    // O_CLOEXEC: programs using the library fork flowgraphs and other
    // children, which must not inherit the SPI device
    fd = open(dev, O_RDWR | O_CLOEXEC);
    if (fd < 0)
    {
        perror("Can't open SPI device");
        return -1;
    }

    ret = ioctl(fd, SPI_IOC_WR_MODE, &mode);
    if (ret == -1)
    {
        perror("Can't set SPI write mode");
        close(fd);
        fd = -1;
        return -1;
    }
    ret = ioctl(fd, SPI_IOC_RD_MODE, &mode);
    if (ret == -1)
    {
        perror("Can't set SPI read mode");
        close(fd);
        fd = -1;
        return -1;
    }

    ret = ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits);
    if (ret == -1)
    {
        perror("Can't set SPI write bits per word");
        close(fd);
        fd = -1;
        return -1;
    }
    ret = ioctl(fd, SPI_IOC_RD_BITS_PER_WORD, &bits);
    if (ret == -1)
    {
        perror("Can't set SPI read bits per word");
        close(fd);
        fd = -1;
        return -1;
    }

    ret = ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed);
    if (ret == -1)
    {
        perror("Can't set SPI write max speed");
        close(fd);
        fd = -1;
        return -1;
    }
    ret = ioctl(fd, SPI_IOC_RD_MAX_SPEED_HZ, &speed);
    if (ret == -1)
    {
        perror("Can't set SPI read max speed");
        close(fd);
        fd = -1;
        return -1;
    }

    return 0;
}

int sx1255_write_reg(uint8_t addr, uint8_t val)
{
    if (!spi_ready(__func__))
        return -1;
    uint8_t tx[2] = {addr | (1 << 7), val};
    struct spi_ioc_transfer tr = {
        .tx_buf = (unsigned long)tx,
        .rx_buf = 0,
        .len = 2,
    };

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 0)
    {
        perror("sx1255_write_reg: ioctl");
        return -1;
    }

    return 0;
}

int sx1255_write_reg_seq(uint8_t start_addr, const uint8_t* inp_seq, uint8_t seq_len)
{
    if (seq_len > SX1255_MAX_SEQ_RW)
    {
        fprintf(stderr, "sx1255_write_reg_seq: sequence too long (%u > %u)\n", seq_len, SX1255_MAX_SEQ_RW);
        return -1;
    }
    if (!spi_ready(__func__))
        return -1;
    uint8_t tx[1 + SX1255_MAX_SEQ_RW] = {start_addr | (1 << 7)};
    memcpy(&tx[1], inp_seq, seq_len);
    struct spi_ioc_transfer tr = {
        .tx_buf = (unsigned long)tx,
        .rx_buf = 0,
        .len = 1 + seq_len,
    };

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 0)
    {
        perror("sx1255_write_reg_seq: ioctl");
        return -1;
    }

    return 0;
}

int sx1255_read_reg_checked(uint8_t addr, uint8_t *val)
{
    if (!spi_ready(__func__) || val == NULL)
        return -1;

    uint8_t tx[2] = {addr & ~(1 << 7), 0};
    uint8_t rx[2] = {0, 0};
    struct spi_ioc_transfer tr = {
        .tx_buf = (unsigned long)tx,
        .rx_buf = (unsigned long)rx,
        .len = 2,
    };

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 0)
    {
        perror("sx1255_read_reg: ioctl");
        return -1;
    }

    *val = rx[1];
    return 0;
}

uint8_t sx1255_read_reg(uint8_t addr)
{
    uint8_t val;
    return (sx1255_read_reg_checked(addr, &val) == 0) ? val : 0;
}

// Read-modify-write of the bits in 'mask'. Nothing is written when the read
// fails, a failed read must not turn into a register full of zeros.
static int update_reg(uint8_t addr, uint8_t mask, uint8_t set)
{
    uint8_t val;

    if (sx1255_read_reg_checked(addr, &val) != 0)
        return -1;

    return sx1255_write_reg(addr, (uint8_t)((val & ~mask) | (set & mask)));
}

int sx1255_read_reg_seq(uint8_t start_addr, uint8_t* out_seq, uint8_t seq_len)
{
    if (seq_len > SX1255_MAX_SEQ_RW)
    {
        fprintf(stderr, "sx1255_read_reg_seq: sequence too long (%u > %u)\n", seq_len, SX1255_MAX_SEQ_RW);
        return -1;
    }
    if (!spi_ready(__func__))
        return -1;
    uint8_t tx[1 + SX1255_MAX_SEQ_RW] = {start_addr & ~(1 << 7)};
    uint8_t rx[1 + SX1255_MAX_SEQ_RW] = {0};
    struct spi_ioc_transfer tr = {
        .tx_buf = (unsigned long)tx,
        .rx_buf = (unsigned long)rx,
        .len = 1 + seq_len,
    };

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 0)
    {
        perror("sx1255_read_reg_seq: ioctl");
        return -1;
    }

    memcpy(out_seq, &rx[1], seq_len);
    return 0;
}

// frequency register value for 'freq' in Hz, -1 when it does not fit the
// 24-bit register (above about 512 MHz with the 32 MHz reference)
static int32_t sx1255_freq_to_reg(uint32_t freq)
{
    uint64_t val = ((uint64_t)freq * 1048576ULL + SX1255_CLK_FREQ / 2) / SX1255_CLK_FREQ; // 1048576 = 2^20

    if (val > 0xFFFFFF)
    {
        fprintf(stderr, "sx1255: frequency %u Hz is above the frequency register range\n", freq);
        return -1;
    }
    return (int32_t)val;
}

int sx1255_set_rx_freq(uint32_t freq)
{
    int32_t val = sx1255_freq_to_reg(freq);
    if (val < 0)
        return -1;

    uint8_t seq[3] = {(val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF};
    if (sx1255_write_reg_seq(0x01, seq, 3) != 0)
        return -1;

    // wait for the new frequency only if the RX PLL is running
    uint8_t reg_mode;
    if (sx1255_read_reg_checked(0x00, &reg_mode) != 0)
        return -1;
    if (reg_mode & (1 << 1))
        return sx1255_wait_pll_lock(false, true, SX1255_PLL_LOCK_TIMEOUT_US);

    return 0;
}

int sx1255_set_tx_freq(uint32_t freq)
{
    int32_t val = sx1255_freq_to_reg(freq);
    if (val < 0)
        return -1;

    uint8_t seq[3] = {(val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF};
    if (sx1255_write_reg_seq(0x04, seq, 3) != 0)
        return -1;

    // wait for the new frequency only if the TX PLL is running
    uint8_t reg_mode;
    if (sx1255_read_reg_checked(0x00, &reg_mode) != 0)
        return -1;
    if (reg_mode & (1 << 2))
        return sx1255_wait_pll_lock(true, false, SX1255_PLL_LOCK_TIMEOUT_US);

    return 0;
}

// The RX and TX filters follow the baseband bandwidth of the sample rate
// (datasheet Rev 3.1, registers RXFE2 0x0D and TXFE4 0x0B):
//
//   rate      edge        rx_adc_bw        roofing filter    TX FIR-DAC
//   125 kSa/s +-62.5 kHz  1 (BW<100 kHz)   500 kHz           64 taps, ~290 kHz
//   250 kSa/s +-125 kHz   2 (100-200 kHz)  500 kHz           64 taps, ~290 kHz
//   500 kSa/s +-250 kHz   5 (200-400 kHz)  500 kHz           40 taps, ~360 kHz
int8_t sx1255_set_rate(sx1255_rate_t rate)
{
    uint8_t n, div;
    uint8_t adc_bw, pga_bw, dac_bw;

    switch (rate)
    {
    case SX1255_RATE_250K:
        n = 4;
        div = 1;
        adc_bw = 2;
        pga_bw = 3;
        dac_bw = 5;
        break;

    case SX1255_RATE_500K:
        n = 3;
        div = 0;
        adc_bw = 5;
        pga_bw = 3;
        dac_bw = 2;
        break;

    case SX1255_RATE_125K:
    default: // 125k
        n = 5;
        div = 2;
        adc_bw = 1;
        pga_bw = 3;
        dac_bw = 5;
        break;
    }

    // RX ADC bandwidth (bits 7-5) and analog roofing filter (bits 1-0),
    // the ADC trim (bits 4-2) is kept
    if (update_reg(0x0D, 0xE3, (uint8_t)(adc_bw << 5) | pga_bw) != 0)
        return -1;

    // TX FIR-DAC taps: 24 + 8 * dac_bw
    if (sx1255_write_reg(0x0B, dac_bw) != 0)
        return -1;

    // interpolation/decimation factor = mant * 3^m * 2^n
    if (sx1255_write_reg(0x13, (0 << 7) | (0 << 6) | (n << 3) | (1 << 2)) != 0)
        return -1;

    // mode B2, XTAL/CLK_OUT division factor=2^div
    if (sx1255_write_reg(0x12, (2 << 4) | div) != 0)
        return -1;

    // The settling time of the I2S status flag is not specified in the
    // datasheet. Keep the 10 ms the register functions used to add here.
    usleep(SX1255_RATE_SETTLE_US);

    // I2S status flag: 0 = no error, 1 = error, I2S (IISM) off
    uint8_t stat;
    if (sx1255_read_reg_checked(0x13, &stat) != 0)
        return -1;
    return (stat >> 1) & 1;
}

// Internal GPIO initialization
static int gpio_init(void)
{
    // Open the GPIO chip
    chip_v2 = gpiod_chip_open(gpio_chip_path);
    if (!chip_v2)
    {
        fprintf(stderr, "Error opening GPIO chip '%s': %s\n", gpio_chip_path, strerror(errno));
        return -1;
    }

    // Create line settings object to configure individual lines
    struct gpiod_line_settings *settings = gpiod_line_settings_new();
    if (!settings)
    {
        perror("Error creating line settings");
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
        return -1;
    }
    // Configure the settings for our output pin
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(settings, 0); // Initial value is LOW

    // Create a line config object to hold the settings for lines
    struct gpiod_line_config *line_cfg = gpiod_line_config_new();
    if (!line_cfg)
    {
        perror("Error creating line config");
        gpiod_line_settings_free(settings);
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
        return -1;
    }
    // Add the settings for our specific line (by offset) to the config
    unsigned int offsets[] = {rst_pin_offset};
    if (gpiod_line_config_add_line_settings(line_cfg, offsets, 1, settings) != 0)
    {
        fprintf(stderr, "Error adding line settings to config for pin %d: %s\n",
                rst_pin_offset, strerror(errno));
        gpiod_line_config_free(line_cfg);
        gpiod_line_settings_free(settings);
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
        return -1;
    }

    // Create a request config object for the overall request
    struct gpiod_request_config *req_cfg = gpiod_request_config_new();
    if (!req_cfg)
    {
        perror("Error creating request config");
        gpiod_line_config_free(line_cfg);
        gpiod_line_settings_free(settings);
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
        return -1;
    }
    gpiod_request_config_set_consumer(req_cfg, "sx1255-reset");

    // Request the lines using the 3-argument function signature
    rst_line_request = gpiod_chip_request_lines(chip_v2, req_cfg, line_cfg);

    // Free the config objects as they are no longer needed
    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(settings);

    if (!rst_line_request)
    {
        fprintf(stderr, "Error requesting GPIO lines for pin %d: %s\n",
                rst_pin_offset, strerror(errno));
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
        return -1;
    }
    return 0;
}

// Internal reset control
static int rst(uint8_t state)
{
    // Set value using gpiod V2 API
    enum gpiod_line_value values[] = {state ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE};
    if (gpiod_line_request_set_values(rst_line_request, values) < 0)
    {
        fprintf(stderr, "Error setting GPIO line value for pin %d to state %d: %s\n",
                rst_pin_offset, state, strerror(errno));
        return 1;
    }
    return 0;
}

void sx1255_cleanup(void)
{
    if (rst_line_request)
    {
        gpiod_line_request_release(rst_line_request);
        rst_line_request = NULL;
    }

    if (chip_v2)
    {
        gpiod_chip_close(chip_v2);
        chip_v2 = NULL;
    }

    if (fd >= 0)
    {
        close(fd);
        fd = -1;
    }
}

// Public API implementation
int sx1255_init(const char* spi_dev, const char* gpio_chip, int reset_pin)
{
    // a second init starts from scratch instead of leaking the first one
    sx1255_cleanup();

    spi_device = spi_dev;
    gpio_chip_path = gpio_chip;
    rst_pin_offset = reset_pin;

    if (spi_init(spi_device) != 0)
    {
        return -1;
    }

    if (gpio_init() != 0)
    {
        fprintf(stderr, "Can not initialize RST pin\n");
        sx1255_cleanup();
        return -1;
    }

    // the RX and TX filter bandwidths are set by sx1255_set_rate(), they
    // depend on the sample rate (registers written here were lost anyway,
    // callers reset the chip after init)

    return 0;
}

int sx1255_reset(void)
{
    if (rst_line_request == NULL)
    {
        fprintf(stderr, "sx1255_reset: SX1255 not initialized\n");
        return -1;
    }
    if (rst(1) != 0)
        return -1;
    usleep(SX1255_RESET_PULSE_US);
    if (rst(0) != 0)
        return -1;
    usleep(SX1255_RESET_WAIT_US);
    return 0;
}

uint8_t sx1255_get_chip_version(void)
{
    return sx1255_read_reg(0x07);
}

int sx1255_set_lna_gain(uint8_t gain_db)
{
    uint8_t lna_gain;

    if (gain_db > 45)
    {
        lna_gain = 1;
    }
    else if (gain_db > 39)
    {
        lna_gain = 2;
    }
    else if (gain_db > 30)
    {
        lna_gain = 3;
    }
    else if (gain_db > 18)
    {
        lna_gain = 4;
    }
    else if (gain_db > 6)
    {
        lna_gain = 5;
    }
    else
    {
        lna_gain = 6;
    }

    return update_reg(0x0C, 0xE0, (uint8_t)(lna_gain << 5));
}

int sx1255_set_pga_gain(uint8_t gain_db)
{
    uint8_t pga_gain;

    if (gain_db <= 30)
    {
        pga_gain = gain_db / 2;
    }
    else
    {
        pga_gain = 15;
    }

    return update_reg(0x0C, 0x1E, (uint8_t)(pga_gain << 1));
}

int sx1255_set_dac_gain(int8_t gain_db)
{
    uint8_t dac_gain;

    if (gain_db == 0)
    {
        dac_gain = 3;
    }
    else if (gain_db == -3)
    {
        dac_gain = 2;
    }
    else if (gain_db == -6)
    {
        dac_gain = 1;
    }
    else if (gain_db == -9)
    {
        dac_gain = 0;
    }
    else
    {
        dac_gain = 2; // default -3 dB
    }

    return update_reg(0x08, 0xF0, (uint8_t)(dac_gain << 4));
}

int sx1255_set_mixer_gain(float gain_db)
{
    uint8_t mix_gain;

    if (gain_db >= -37.5 && gain_db <= -7.5)
    {
        float temp = gain_db + 37.5f;
        mix_gain = (uint8_t)roundf(temp / 2.0f);
    }
    else
    {
        mix_gain = 0x0E; // default -9.5 dB
    }

    return update_reg(0x08, 0x0F, mix_gain);
}

int sx1255_set_rx_pll_bw(uint16_t bw_khz)
{
    uint8_t pll_bw;

    if (bw_khz >= 75 && bw_khz <= 300)
    {
        pll_bw = (bw_khz - 75) / 75;
    }
    else
    {
        pll_bw = 0; // default 75 kHz
    }

    return update_reg(0x0E, 0x06, (uint8_t)(pll_bw << 1));
}

int sx1255_set_tx_pll_bw(uint16_t bw_khz)
{
    uint8_t pll_bw;

    if (bw_khz >= 75 && bw_khz <= 300)
    {
        pll_bw = (bw_khz - 75) / 75;
    }
    else
    {
        pll_bw = 0; // default 75 kHz
    }

    return update_reg(0x0A, 0x60, (uint8_t)(pll_bw << 5));
}

int sx1255_enable_tx(bool enable)
{
    if (!enable)
        return update_reg(0x00, (1 << 2) | (1 << 3), 0);

    // TX front-end and PLL first, the PA driver only once the PLL is
    // locked, so nothing is emitted while the PLL is still settling
    if (update_reg(0x00, 1 << 2, 1 << 2) != 0)
        return -1;

    if (sx1255_wait_pll_lock(true, false, SX1255_PLL_LOCK_TIMEOUT_US) != 0)
    {
        fprintf(stderr, "sx1255_enable_tx: TX PLL not locked, PA driver left off\n");
        return -1;
    }

    return update_reg(0x00, 1 << 3, 1 << 3);
}

int sx1255_enable_tx_pa(bool enable)
{
    return update_reg(0x00, 1 << 3, enable ? (1 << 3) : 0);
}

int sx1255_enable_tx_frontend(bool enable)
{
    if (update_reg(0x00, 1 << 2, enable ? (1 << 2) : 0) != 0)
        return -1;

    return enable ? sx1255_wait_pll_lock(true, false, SX1255_PLL_LOCK_TIMEOUT_US) : 0;
}

int sx1255_enable_rx(bool enable)
{
    if (update_reg(0x00, 1 << 1, enable ? (1 << 1) : 0) != 0)
        return -1;

    return enable ? sx1255_wait_pll_lock(false, true, SX1255_PLL_LOCK_TIMEOUT_US) : 0;
}

int sx1255_set_mode(uint8_t mode_bits)
{
    return sx1255_write_reg(0x00, mode_bits & 0x0F);
}

int sx1255_get_mode(uint8_t *mode_bits)
{
    return sx1255_read_reg_checked(0x00, mode_bits);
}

int sx1255_set_spi_speed(uint32_t hz)
{
    if (hz == 0 || hz > 10000000U)
        return -1;
    speed = hz;
    if (fd < 0)
        return 0; // used by the next sx1255_init()
    if (ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) == -1)
    {
        perror("sx1255_set_spi_speed: ioctl");
        return -1;
    }
    return 0;
}

int sx1255_enable_rf_loopback(bool enable)
{
    return update_reg(0x10, 1 << 2, enable ? (1 << 2) : 0);
}

int sx1255_get_pll_status(bool* tx_locked, bool* rx_locked)
{
    uint8_t val = 0;
    int ret = sx1255_read_reg_checked(0x11, &val);

    // reported as unlocked when the read fails
    if (tx_locked) *tx_locked = (val & (1 << 0)) != 0;
    if (rx_locked) *rx_locked = (val & (1 << 1)) != 0;
    return ret;
}

int sx1255_wait_pll_lock(bool tx, bool rx, uint32_t timeout_us)
{
    if (fd < 0)
        return -1;

    struct timespec start, now;
    clock_gettime(CLOCK_MONOTONIC, &start);

    while (1)
    {
        bool tx_locked = false, rx_locked = false;
        if (sx1255_get_pll_status(&tx_locked, &rx_locked) != 0)
            return -1;
        if ((!tx || tx_locked) && (!rx || rx_locked))
            return 0;

        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t elapsed_us = (int64_t)(now.tv_sec - start.tv_sec) * 1000000LL
                           + (now.tv_nsec - start.tv_nsec) / 1000;
        if (elapsed_us >= (int64_t)timeout_us)
            return -1;

        usleep(SX1255_PLL_POLL_US);
    }
}

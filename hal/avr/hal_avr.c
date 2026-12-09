// SPDX-License-Identifier: MIT
#include "hal/hal.h"

#if defined(__AVR__)
#include <avr/io.h>
#include <avr/wdt.h>
#endif

static volatile uint32_t s_ticks = 0u;
static volatile int16_t s_act[5];
static volatile uint8_t s_tx_sink = 0u;
static uint8_t s_rx_pos = 0u;
static const uint8_t s_rx_frame[6] HAL_RODATA_FLASH = {'$', 'M', '<', 0u, 100u, 100u};

void hal_init(void) {
  s_ticks = 100u;
  for (uint8_t i = 0u; i < 5u; ++i) {
    s_act[i] = 0;
  }
}

uint32_t hal_micros(void) {
  s_ticks += 2000u;
  return s_ticks;
}

uint32_t hal_irq_save(void) {
#if defined(__AVR__)
  uint8_t sreg = SREG;
  __asm__ volatile("cli" ::: "memory");
  return (uint32_t)sreg;
#else
  return 0u;
#endif
}

void hal_irq_restore(uint32_t state) {
#if defined(__AVR__)
  SREG = (uint8_t)(state & 0xFFu);
#else
  (void)state;
#endif
}

bool hal_watchdog_init(uint32_t timeout_ms) {
  (void)timeout_ms;
#if defined(__AVR__)
  wdt_enable(WDTO_250MS);
#endif
  return true;
}

void hal_watchdog_kick(void) {
#if defined(__AVR__)
  wdt_reset();
#endif
}

hal_reset_reason_t hal_reset_reason(void) { return HAL_RESET_POWER_ON; }
void hal_reboot_bootloader(void) {}
bool hal_usb_connected(void) { return false; }
void hal_usb_detach(bool detach) { (void)detach; }

void hal_gpio_config(uint8_t pin, bool output, bool pullup) {
  (void)pin;
  (void)output;
  (void)pullup;
}

void hal_gpio_write(uint8_t pin, bool high) {
  s_tx_sink = (uint8_t)(pin ^ (high ? 1u : 0u));
}

bool hal_gpio_read(uint8_t pin) { return (pin & 1u) != 0u; }

bool hal_irq_attach(uint8_t pin, hal_irq_edge_t edge, hal_irq_cb_t cb, void* ctx) {
  (void)pin;
  (void)edge;
  (void)cb;
  (void)ctx;
  return false;
}

void hal_irq_detach(uint8_t pin) { (void)pin; }
uint16_t hal_adc_read_mv(uint8_t ch) { return (uint16_t)(5000u + ch); }

bool hal_i2c_set_freq(uint8_t bus, uint32_t hz) {
  (void)bus;
  (void)hz;
  return true;
}

bool hal_i2c_recover(uint8_t bus) {
  (void)bus;
  return true;
}

bool hal_i2c_write_read(uint8_t bus,
                        uint8_t addr,
                        const uint8_t* tx,
                        uint16_t tx_len,
                        uint8_t* rx,
                        uint16_t rx_len) {
  (void)bus;
  (void)addr;
  if ((tx != 0) && (tx_len > 0u)) {
    s_tx_sink = tx[0];
  }
  for (uint16_t i = 0u; i < rx_len; ++i) {
    rx[i] = (uint8_t)i;
  }
  return true;
}

bool hal_i2c_transfer_async(uint8_t bus,
                            uint8_t addr,
                            const uint8_t* tx,
                            uint16_t tx_len,
                            uint8_t* rx,
                            uint16_t rx_len,
                            hal_bus_cb_t done,
                            void* ctx) {
  bool ok = hal_i2c_write_read(bus, addr, tx, tx_len, rx, rx_len);
  if (done != 0) {
    done(ok, ctx);
  }
  return ok;
}

bool hal_i2c_busy(uint8_t bus) {
  (void)bus;
  return false;
}

bool hal_spi_transfer(const hal_spi_dev_t* dev,
                      const uint8_t* tx,
                      uint8_t* rx,
                      uint16_t len) {
  (void)dev;
  for (uint16_t i = 0u; i < len; ++i) {
    uint8_t v = (tx != 0) ? tx[i] : 0xFFu;
    if (rx != 0) {
      rx[i] = v;
    }
    s_tx_sink ^= v;
  }
  return true;
}

bool hal_spi_transfer_async(const hal_spi_dev_t* dev,
                            const uint8_t* tx,
                            uint8_t* rx,
                            uint16_t len,
                            hal_bus_cb_t done,
                            void* ctx) {
  bool ok = hal_spi_transfer(dev, tx, rx, len);
  if (done != 0) {
    done(ok, ctx);
  }
  return ok;
}

bool hal_spi_busy(uint8_t bus) {
  (void)bus;
  return false;
}

void hal_spi_abort(uint8_t bus) { (void)bus; }

bool hal_serial_config(uint8_t port, uint32_t baud, hal_serial_mode_t mode, bool invert) {
  (void)port;
  (void)baud;
  (void)mode;
  (void)invert;
  return true;
}

uint16_t hal_serial_read_buf(uint8_t port, uint8_t* dst, uint16_t max_len) {
  (void)port;
  uint16_t n = 0u;
  while ((n < max_len) && (s_rx_pos < 6u)) {
#if defined(__AVR__)
    dst[n++] = pgm_read_byte(&s_rx_frame[s_rx_pos++]);
#else
    dst[n++] = s_rx_frame[s_rx_pos++];
#endif
  }
  return n;
}

uint16_t hal_serial_write_buf(uint8_t port, const uint8_t* src, uint16_t len) {
  (void)port;
  for (uint16_t i = 0u; i < len; ++i) {
    s_tx_sink ^= src[i];
  }
  return len;
}

uint16_t hal_serial_tx_free(uint8_t port) {
  (void)port;
  return 32u;
}

bool hal_serial_flush(uint8_t port, uint32_t timeout_ms) {
  (void)port;
  (void)timeout_ms;
  return true;
}

uint32_t hal_serial_rx_errors(uint8_t port) {
  (void)port;
  return 0u;
}

void hal_serial_rx_clear(uint8_t port) {
  (void)port;
  s_rx_pos = 0u;
}

bool hal_actuator_config(uint8_t ch, hal_actuator_proto_t proto, uint16_t rate_hz) {
  (void)ch;
  (void)proto;
  (void)rate_hz;
  return ch < 5u;
}

void hal_actuator_arm(bool armed) {
  if (!armed) {
    for (uint8_t i = 0u; i < 5u; ++i) {
      s_act[i] = 0;
    }
  }
}

void hal_actuator_write(uint8_t ch, int16_t val) {
  if (ch < 5u) {
    s_act[ch] = val;
  }
}

void hal_actuator_commit(void) {}
void hal_actuator_enter_flash_safe(bool enter) { (void)enter; }

uint16_t hal_storage_capacity(void) { return 512u; }

bool hal_storage_read(uint16_t offset, void* dst, uint16_t len) {
  (void)offset;
  (void)dst;
  (void)len;
  return false;
}

bool hal_storage_write(uint16_t offset, const void* src, uint16_t len) {
  (void)offset;
  (void)src;
  (void)len;
  return true;
}

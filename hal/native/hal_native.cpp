// SPDX-License-Identifier: MIT
#include "hal/hal.h"

#include <stddef.h>

namespace {

uint32_t g_micros = 0u;
uint32_t g_irq_state = 0u;
bool g_usb_connected = true;
bool g_armed = false;
bool g_flash_safe = false;
bool g_gpio_state[64] = {};
int16_t g_actuators[16] = {};
uint8_t g_storage[256] = {};
uint32_t g_rx_errors = 0u;
uint8_t g_rx_buf[64] = {'$', 'M', '<', 0, 100, 100};
uint16_t g_rx_len = 6u;
uint16_t g_rx_pos = 0u;
uint8_t g_tx_sink = 0u;

}  // namespace

extern "C" {

void hal_init(void) {
  g_micros = 1000u;
  g_armed = false;
  g_flash_safe = false;
  for (size_t i = 0; i < 16u; ++i) {
    g_actuators[i] = 0;
  }
}

uint32_t hal_micros(void) {
  g_micros += 2000u;
  return g_micros;
}

uint32_t hal_irq_save(void) { return g_irq_state; }
void hal_irq_restore(uint32_t state) { g_irq_state = state; }
bool hal_watchdog_init(uint32_t timeout_ms) { (void)timeout_ms; return true; }
void hal_watchdog_kick(void) {}
hal_reset_reason_t hal_reset_reason(void) { return HAL_RESET_POWER_ON; }
void hal_reboot_bootloader(void) {}
bool hal_usb_connected(void) { return g_usb_connected; }
void hal_usb_detach(bool detach) { g_usb_connected = !detach; }

void hal_gpio_config(uint8_t pin, bool output, bool pullup) {
  (void)pin;
  (void)output;
  (void)pullup;
}

void hal_gpio_write(uint8_t pin, bool high) {
  if (pin < 64u) {
    g_gpio_state[pin] = high;
  }
}

bool hal_gpio_read(uint8_t pin) {
  return (pin < 64u) ? g_gpio_state[pin] : false;
}

bool hal_irq_attach(uint8_t pin, hal_irq_edge_t edge, hal_irq_cb_t cb, void* ctx) {
  (void)pin;
  (void)edge;
  (void)cb;
  (void)ctx;
  return true;
}

void hal_irq_detach(uint8_t pin) { (void)pin; }

uint16_t hal_adc_read_mv(uint8_t ch) {
  return static_cast<uint16_t>(3300u + ch);
}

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
  if ((tx != nullptr) && (tx_len > 0u)) {
    g_tx_sink ^= tx[0];
  }
  if (rx != nullptr) {
    for (uint16_t i = 0; i < rx_len; ++i) {
      rx[i] = static_cast<uint8_t>(i);
    }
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
  const bool ok = hal_i2c_write_read(bus, addr, tx, tx_len, rx, rx_len);
  if (done != nullptr) {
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
  if (dev == nullptr) {
    return false;
  }
  for (uint16_t i = 0; i < len; ++i) {
    const uint8_t v = (tx != nullptr) ? tx[i] : 0xFFu;
    if (rx != nullptr) {
      rx[i] = v;
    }
    g_tx_sink ^= v;
  }
  return true;
}

bool hal_spi_transfer_async(const hal_spi_dev_t* dev,
                            const uint8_t* tx,
                            uint8_t* rx,
                            uint16_t len,
                            hal_bus_cb_t done,
                            void* ctx) {
  const bool ok = hal_spi_transfer(dev, tx, rx, len);
  if (done != nullptr) {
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
  while ((n < max_len) && (g_rx_pos < g_rx_len)) {
    dst[n++] = g_rx_buf[g_rx_pos++];
  }
  return n;
}

uint16_t hal_serial_write_buf(uint8_t port, const uint8_t* src, uint16_t len) {
  (void)port;
  for (uint16_t i = 0; i < len; ++i) {
    g_tx_sink ^= src[i];
  }
  return len;
}

uint16_t hal_serial_tx_free(uint8_t port) {
  (void)port;
  return 64u;
}

bool hal_serial_flush(uint8_t port, uint32_t timeout_ms) {
  (void)port;
  (void)timeout_ms;
  return true;
}

uint32_t hal_serial_rx_errors(uint8_t port) {
  (void)port;
  return g_rx_errors;
}

void hal_serial_rx_clear(uint8_t port) {
  (void)port;
  g_rx_pos = 0u;
  g_rx_errors = 0u;
}

bool hal_actuator_config(uint8_t ch, hal_actuator_proto_t proto, uint16_t rate_hz) {
  (void)ch;
  (void)proto;
  (void)rate_hz;
  return true;
}

void hal_actuator_arm(bool armed) {
  g_armed = armed;
  if (!armed) {
    for (size_t i = 0; i < 16u; ++i) {
      g_actuators[i] = 0;
    }
  }
}

void hal_actuator_write(uint8_t ch, int16_t val) {
  if (ch < 16u) {
    g_actuators[ch] = g_armed ? val : 0;
  }
}

void hal_actuator_commit(void) {}
void hal_actuator_enter_flash_safe(bool enter) { g_flash_safe = enter; }

uint16_t hal_storage_capacity(void) { return static_cast<uint16_t>(sizeof(g_storage)); }

bool hal_storage_read(uint16_t offset, void* dst, uint16_t len) {
  if ((dst == nullptr) || (static_cast<size_t>(offset) + len > sizeof(g_storage))) {
    return false;
  }
  uint8_t* out = static_cast<uint8_t*>(dst);
  for (uint16_t i = 0; i < len; ++i) {
    out[i] = g_storage[offset + i];
  }
  return true;
}

bool hal_storage_write(uint16_t offset, const void* src, uint16_t len) {
  if ((src == nullptr) || (static_cast<size_t>(offset) + len > sizeof(g_storage))) {
    return false;
  }
  const uint8_t* in = static_cast<const uint8_t*>(src);
  for (uint16_t i = 0; i < len; ++i) {
    g_storage[offset + i] = in[i];
  }
  return true;
}

}  // extern "C"

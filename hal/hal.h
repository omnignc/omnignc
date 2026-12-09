// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define HAL_ABI_VERSION_MAJOR 2
#define HAL_ABI_VERSION_MINOR 0

#ifndef HAL_FAST_CODE
#define HAL_FAST_CODE
#endif

#ifndef HAL_NOINLINE_COLD
#define HAL_NOINLINE_COLD __attribute__((noinline))
#endif

#ifndef HAL_DMA_BUF
#define HAL_DMA_BUF __attribute__((aligned(4)))
#endif

#ifndef HAL_RODATA_FLASH
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define HAL_RODATA_FLASH PROGMEM
#else
#define HAL_RODATA_FLASH
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*hal_irq_cb_t)(void* ctx);
typedef void (*hal_bus_cb_t)(bool ok, void* ctx);

typedef enum {
  HAL_RESET_POWER_ON = 0,
  HAL_RESET_WATCHDOG = 1,
  HAL_RESET_BROWNOUT = 2,
  HAL_RESET_SOFTWARE = 3,
  HAL_RESET_EXTERNAL = 4,
  HAL_RESET_UNKNOWN  = 5
} hal_reset_reason_t;

typedef enum {
  HAL_IRQ_RISING  = 0,
  HAL_IRQ_FALLING = 1,
  HAL_IRQ_BOTH    = 2
} hal_irq_edge_t;

typedef enum {
  HAL_SERIAL_8N1 = 0,
  HAL_SERIAL_8E2 = 1
} hal_serial_mode_t;

typedef enum {
  HAL_SPI_MODE0 = 0,
  HAL_SPI_MODE1 = 1,
  HAL_SPI_MODE2 = 2,
  HAL_SPI_MODE3 = 3
} hal_spi_mode_t;

typedef enum {
  HAL_ACT_PWM_50HZ   = 0,
  HAL_ACT_PWM_400HZ  = 1,
  HAL_ACT_ONESHOT125 = 2,
  HAL_ACT_DSHOT150   = 3,
  HAL_ACT_DSHOT300   = 4,
  HAL_ACT_DSHOT600   = 5
} hal_actuator_proto_t;

typedef struct {
  uint8_t  bus;
  uint8_t  cs_pin;
  uint8_t  mode;
  uint8_t  reserved;
  uint32_t freq_hz;
} hal_spi_dev_t;

/* Lifecycle, timing, critical sections, watchdog, USB */
void               hal_init(void);
uint32_t           hal_micros(void);
uint32_t           hal_irq_save(void);
void               hal_irq_restore(uint32_t state);
bool               hal_watchdog_init(uint32_t timeout_ms);
void               hal_watchdog_kick(void);
hal_reset_reason_t hal_reset_reason(void);
void               hal_reboot_bootloader(void);
bool               hal_usb_connected(void);
void               hal_usb_detach(bool detach);

/* GPIO, external IRQ, ADC */
void     hal_gpio_config(uint8_t pin, bool output, bool pullup);
void     hal_gpio_write(uint8_t pin, bool high);
bool     hal_gpio_read(uint8_t pin);
bool     hal_irq_attach(uint8_t pin, hal_irq_edge_t edge, hal_irq_cb_t cb, void* ctx);
void     hal_irq_detach(uint8_t pin);
uint16_t hal_adc_read_mv(uint8_t ch);

/* I2C bus */
bool hal_i2c_set_freq(uint8_t bus, uint32_t hz);
bool hal_i2c_recover(uint8_t bus);
bool hal_i2c_write_read(uint8_t bus, uint8_t addr, const uint8_t* tx, uint16_t tx_len, uint8_t* rx, uint16_t rx_len);
bool hal_i2c_transfer_async(uint8_t bus, uint8_t addr, const uint8_t* tx, uint16_t tx_len, uint8_t* rx, uint16_t rx_len, hal_bus_cb_t done, void* ctx);
bool hal_i2c_busy(uint8_t bus);

/* SPI bus */
bool hal_spi_transfer(const hal_spi_dev_t* dev, const uint8_t* tx, uint8_t* rx, uint16_t len);
bool hal_spi_transfer_async(const hal_spi_dev_t* dev, const uint8_t* tx, uint8_t* rx, uint16_t len, hal_bus_cb_t done, void* ctx);
bool hal_spi_busy(uint8_t bus);
void hal_spi_abort(uint8_t bus);

/* Serial / UART */
bool     hal_serial_config(uint8_t port, uint32_t baud, hal_serial_mode_t mode, bool invert);
uint16_t hal_serial_read_buf(uint8_t port, uint8_t* dst, uint16_t max_len);
uint16_t hal_serial_write_buf(uint8_t port, const uint8_t* src, uint16_t len);
uint16_t hal_serial_tx_free(uint8_t port);
bool     hal_serial_flush(uint8_t port, uint32_t timeout_ms);
uint32_t hal_serial_rx_errors(uint8_t port);
void     hal_serial_rx_clear(uint8_t port);

/* Actuators (PWM / OneShot / DShot) */
bool hal_actuator_config(uint8_t ch, hal_actuator_proto_t proto, uint16_t rate_hz);
void hal_actuator_arm(bool armed);
void hal_actuator_write(uint8_t ch, int16_t val);
void hal_actuator_commit(void);
void hal_actuator_enter_flash_safe(bool enter);

/* Persistent storage */
uint16_t hal_storage_capacity(void);
bool     hal_storage_read(uint16_t offset, void* dst, uint16_t len);
bool     hal_storage_write(uint16_t offset, const void* src, uint16_t len);

#ifdef __cplusplus
}
#endif

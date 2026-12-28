/*
 * ESPHome / ESP-IDF platform layer for the ST VL53L0X API v1.0.4.
 *
 * Replaces the Windows/serial platform layer shipped with the ST driver.
 * All I2C transfers go through the generic ESPHome I2CBus interface.
 */

#include "vl53l0x_platform.h"
#include "vl53l0x_i2c_platform.h"

#include "esphome/core/hal.h"
#include "esphome/components/i2c/i2c_bus.h"

#include <cstring>

using esphome::i2c::ERROR_OK;
using esphome::i2c::I2CBus;

#ifndef VL53L0X_MAX_I2C_XFER_SIZE
#define VL53L0X_MAX_I2C_XFER_SIZE 64
#endif

namespace {

inline I2CBus *get_bus(VL53L0X_DEV Dev) {
  return static_cast<I2CBus *>(Dev->platform);
}

inline uint8_t get_i2c_addr7(VL53L0X_DEV Dev) {
  // ST API stores the 8-bit I2C address (e.g. 0x52); ESPHome uses 7-bit (0x29).
  return static_cast<uint8_t>(Dev->I2cDevAddr >> 1);
}

int32_t write_multi_dev(VL53L0X_DEV Dev, uint8_t index, const uint8_t *pdata, uint32_t count) {
  I2CBus *bus = get_bus(Dev);
  if (bus == nullptr || count >= VL53L0X_MAX_I2C_XFER_SIZE)
    return 1;

  uint8_t buffer[VL53L0X_MAX_I2C_XFER_SIZE];
  buffer[0] = index;
  if (count > 0)
    std::memcpy(&buffer[1], pdata, count);

  return bus->write(get_i2c_addr7(Dev), buffer, count + 1) == ERROR_OK ? 0 : 1;
}

int32_t read_multi_dev(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count) {
  I2CBus *bus = get_bus(Dev);
  if (bus == nullptr || count >= VL53L0X_MAX_I2C_XFER_SIZE)
    return 1;

  return bus->write_readv(get_i2c_addr7(Dev), &index, 1, pdata, count) == ERROR_OK ? 0 : 1;
}

}  // namespace

extern "C" {

/* ------------------------------------------------------------------------- */
/* High level ST PAL register access (vl53l0x_platform.h)                    */
/* ------------------------------------------------------------------------- */

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev) { return VL53L0X_ERROR_NONE; }

VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev) { return VL53L0X_ERROR_NONE; }

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count) {
  if (count >= VL53L0X_MAX_I2C_XFER_SIZE)
    return VL53L0X_ERROR_INVALID_PARAMS;
  return write_multi_dev(Dev, index, pdata, count) == 0 ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count) {
  if (count >= VL53L0X_MAX_I2C_XFER_SIZE)
    return VL53L0X_ERROR_INVALID_PARAMS;
  return read_multi_dev(Dev, index, pdata, count) == 0 ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data) {
  return VL53L0X_WriteMulti(Dev, index, &data, 1);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data) {
  uint8_t buffer[BYTES_PER_WORD];
  buffer[0] = static_cast<uint8_t>(data >> 8);
  buffer[1] = static_cast<uint8_t>(data & 0xFF);
  return VL53L0X_WriteMulti(Dev, index, buffer, BYTES_PER_WORD);
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data) {
  uint8_t buffer[BYTES_PER_DWORD];
  buffer[0] = static_cast<uint8_t>(data >> 24);
  buffer[1] = static_cast<uint8_t>((data >> 16) & 0xFF);
  buffer[2] = static_cast<uint8_t>((data >> 8) & 0xFF);
  buffer[3] = static_cast<uint8_t>(data & 0xFF);
  return VL53L0X_WriteMulti(Dev, index, buffer, BYTES_PER_DWORD);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data) {
  return VL53L0X_ReadMulti(Dev, index, data, 1);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data) {
  uint8_t buffer[BYTES_PER_WORD];
  VL53L0X_Error status = VL53L0X_ReadMulti(Dev, index, buffer, BYTES_PER_WORD);
  if (status == VL53L0X_ERROR_NONE)
    *data = (static_cast<uint16_t>(buffer[0]) << 8) | buffer[1];
  return status;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data) {
  uint8_t buffer[BYTES_PER_DWORD];
  VL53L0X_Error status = VL53L0X_ReadMulti(Dev, index, buffer, BYTES_PER_DWORD);
  if (status == VL53L0X_ERROR_NONE) {
    *data = (static_cast<uint32_t>(buffer[0]) << 24) | (static_cast<uint32_t>(buffer[1]) << 16) |
            (static_cast<uint32_t>(buffer[2]) << 8) | buffer[3];
  }
  return status;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData) {
  uint8_t data;
  VL53L0X_Error status = VL53L0X_RdByte(Dev, index, &data);
  if (status != VL53L0X_ERROR_NONE)
    return status;
  data = (data & AndData) | OrData;
  return VL53L0X_WrByte(Dev, index, data);
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev) {
  esphome::delay(1);
  return VL53L0X_ERROR_NONE;
}

/* ------------------------------------------------------------------------- */
/* Low level platform functions (vl53l0x_i2c_platform.h)                     */
/* ------------------------------------------------------------------------- */

int32_t VL53L0X_comms_initialise(uint8_t comms_type, uint16_t comms_speed_khz) { return 0; }

int32_t VL53L0X_comms_close(void) { return 0; }

int32_t VL53L0X_cycle_power(void) { return 0; }

int32_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, int32_t count) {
  // Low level API has no device context; not used by the ESPHome component.
  (void) address;
  (void) index;
  (void) pdata;
  (void) count;
  return 1;
}

int32_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, int32_t count) {
  (void) address;
  (void) index;
  (void) pdata;
  (void) count;
  return 1;
}

int32_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data) {
  return VL53L0X_write_multi(address, index, &data, 1);
}

int32_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data) {
  uint8_t buffer[BYTES_PER_WORD];
  buffer[0] = static_cast<uint8_t>(data >> 8);
  buffer[1] = static_cast<uint8_t>(data & 0xFF);
  return VL53L0X_write_multi(address, index, buffer, BYTES_PER_WORD);
}

int32_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data) {
  uint8_t buffer[BYTES_PER_DWORD];
  buffer[0] = static_cast<uint8_t>(data >> 24);
  buffer[1] = static_cast<uint8_t>((data >> 16) & 0xFF);
  buffer[2] = static_cast<uint8_t>((data >> 8) & 0xFF);
  buffer[3] = static_cast<uint8_t>(data & 0xFF);
  return VL53L0X_write_multi(address, index, buffer, BYTES_PER_DWORD);
}

int32_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *pdata) {
  return VL53L0X_read_multi(address, index, pdata, 1);
}

int32_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *pdata) {
  uint8_t buffer[BYTES_PER_WORD];
  int32_t status = VL53L0X_read_multi(address, index, buffer, BYTES_PER_WORD);
  if (status == 0)
    *pdata = (static_cast<uint16_t>(buffer[0]) << 8) | buffer[1];
  return status;
}

int32_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *pdata) {
  uint8_t buffer[BYTES_PER_DWORD];
  int32_t status = VL53L0X_read_multi(address, index, buffer, BYTES_PER_DWORD);
  if (status == 0) {
    *pdata = (static_cast<uint32_t>(buffer[0]) << 24) | (static_cast<uint32_t>(buffer[1]) << 16) |
             (static_cast<uint32_t>(buffer[2]) << 8) | buffer[3];
  }
  return status;
}

int32_t VL53L0X_platform_wait_us(int32_t wait_us) {
  if (wait_us > 0)
    esphome::delayMicroseconds(static_cast<uint32_t>(wait_us));
  return 0;
}

int32_t VL53L0X_wait_ms(int32_t wait_ms) {
  if (wait_ms > 0)
    esphome::delay(static_cast<uint32_t>(wait_ms));
  return 0;
}

int32_t VL53L0X_set_gpio(uint8_t level) { return 0; }

int32_t VL53L0X_get_gpio(uint8_t *plevel) {
  if (plevel != nullptr)
    *plevel = 0;
  return 0;
}

int32_t VL53L0X_release_gpio(void) { return 0; }

int32_t VL53L0X_get_timer_frequency(int32_t *ptimer_freq_hz) {
  if (ptimer_freq_hz != nullptr)
    *ptimer_freq_hz = 1000000;
  return 0;
}

int32_t VL53L0X_get_timer_value(int32_t *ptimer_count) {
  if (ptimer_count != nullptr)
    *ptimer_count = static_cast<int32_t>(esphome::micros());
  return 0;
}

}  // extern "C"

#pragma once

#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"

#include "vl53l0x_api.h"
#include "vl53l0x_platform.h"

#include <cstdint>

namespace esphome {
namespace vl53l0x_st {

class VL53L0XSTSensor : public sensor::Sensor, public PollingComponent, public i2c::I2CDevice {
 public:
  VL53L0XSTSensor();
  void setup() override;
  void update() override;
  void dump_config() override;

  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_boot_timeout_ms(uint32_t timeout_ms) { this->boot_timeout_ms_ = timeout_ms; }
  void set_long_range(bool long_range) { this->long_range_ = long_range; }
  void set_signal_rate_limit(float limit) { this->signal_rate_limit_ = limit; }
  void set_timing_budget_us(uint32_t budget_us) { this->timing_budget_us_ = budget_us; }
  void set_offset_calibration_um(int32_t offset_um);
  void set_crosstalk_compensation(float rate_mcps);
  bool apply_calibration();
  void set_xtalk_calibration_distance_mm(uint32_t distance_mm) { this->xtalk_calibration_distance_mm_ = distance_mm; }
  void set_offset_calibration_distance_mm(uint32_t distance_mm) { this->offset_calibration_distance_mm_ = distance_mm; }
  void set_enable_pin(GPIOPin *pin) { this->enable_pin_ = pin; }

 protected:
  bool configure_sensor_();
  bool apply_offset_calibration_();
  bool apply_crosstalk_compensation_();

  VL53L0X_Dev_t dev_{};
  GPIOPin *enable_pin_{nullptr};
  uint32_t boot_timeout_ms_{10};
  uint32_t timing_budget_us_{0};
  uint32_t xtalk_calibration_distance_mm_{0};
  uint32_t offset_calibration_distance_mm_{0};
  int32_t offset_calibration_um_{0};
  float signal_rate_limit_{0.25f};
  float crosstalk_compensation_{0.0f};
  bool long_range_{false};
  bool initialized_{false};
  char product_id_[VL53L0X_MAX_STRING_LENGTH]{};
  char revision_[16]{};
};

}  // namespace vl53l0x_st
}  // namespace esphome

#include "vl53l0x_st_sensor.h"

#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace esphome {
namespace vl53l0x_st {

static const char *const TAG = "vl53l0x_st";

static std::vector<VL53L0XSTSensor *> &all_sensors() {
  static std::vector<VL53L0XSTSensor *> sensors;
  return sensors;
}

VL53L0XSTSensor::VL53L0XSTSensor() { all_sensors().push_back(this); }

static void get_pal_error_string(VL53L0X_Error status, char *buffer, size_t len) {
  if (len == 0)
    return;
  buffer[0] = '\0';
  char tmp[VL53L0X_MAX_STRING_LENGTH];
  if (VL53L0X_GetPalErrorString(status, tmp) == VL53L0X_ERROR_NONE) {
    strncpy(buffer, tmp, len - 1);
    buffer[len - 1] = '\0';
  } else {
    snprintf(buffer, len, "error %d", static_cast<int>(status));
  }
}

bool VL53L0XSTSensor::apply_offset_calibration_() {
  char err[VL53L0X_MAX_STRING_LENGTH];
  VL53L0X_Error status = VL53L0X_SetOffsetCalibrationDataMicroMeter(&this->dev_, this->offset_calibration_um_);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': Setting offset calibration failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }
  ESP_LOGD(TAG, "'%s': Offset calibration set to %d um", LOG_STR_ARG(this->get_log_name()),
           static_cast<int>(this->offset_calibration_um_));
  return true;
}

bool VL53L0XSTSensor::apply_crosstalk_compensation_() {
  char err[VL53L0X_MAX_STRING_LENGTH];
  VL53L0X_Error status;
  if (this->crosstalk_compensation_ > 0.0f) {
    status = VL53L0X_SetXTalkCompensationEnable(&this->dev_, 1);
    if (status == VL53L0X_ERROR_NONE) {
      status = VL53L0X_SetXTalkCompensationRateMegaCps(
          &this->dev_, static_cast<FixPoint1616_t>(this->crosstalk_compensation_ * 65536.0f));
    }
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': Setting crosstalk compensation failed: %s", LOG_STR_ARG(this->get_log_name()), err);
      return false;
    }
    ESP_LOGD(TAG, "'%s': Crosstalk compensation enabled at %.6f MCPS", LOG_STR_ARG(this->get_log_name()),
             this->crosstalk_compensation_);
  } else {
    status = VL53L0X_SetXTalkCompensationEnable(&this->dev_, 0);
    if (status == VL53L0X_ERROR_NONE) {
      status = VL53L0X_SetXTalkCompensationRateMegaCps(&this->dev_, 0);
    }
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': Disabling crosstalk compensation failed: %s", LOG_STR_ARG(this->get_log_name()), err);
      return false;
    }
    ESP_LOGD(TAG, "'%s': Crosstalk compensation disabled", LOG_STR_ARG(this->get_log_name()));
  }
  return true;
}

void VL53L0XSTSensor::set_offset_calibration_um(int32_t offset_um) {
  this->offset_calibration_um_ = offset_um;
  if (this->initialized_) {
    if (this->apply_offset_calibration_()) {
      ESP_LOGI(TAG, "'%s': Offset calibration updated to %d um", LOG_STR_ARG(this->get_log_name()),
               static_cast<int>(this->offset_calibration_um_));
    }
  }
}

void VL53L0XSTSensor::set_crosstalk_compensation(float rate_mcps) {
  this->crosstalk_compensation_ = rate_mcps;
  if (this->initialized_) {
    if (this->apply_crosstalk_compensation_()) {
      ESP_LOGI(TAG, "'%s': Crosstalk compensation updated to %.6f MCPS", LOG_STR_ARG(this->get_log_name()),
               this->crosstalk_compensation_);
    }
  }
}

bool VL53L0XSTSensor::apply_calibration() {
  if (!this->initialized_)
    return false;
  bool ok = this->apply_offset_calibration_();
  ok = this->apply_crosstalk_compensation_() && ok;
  return ok;
}

bool VL53L0XSTSensor::configure_sensor_() {
  VL53L0X_Error status = VL53L0X_ERROR_NONE;
  char err[VL53L0X_MAX_STRING_LENGTH];

  memset(&this->dev_, 0, sizeof(this->dev_));
  this->dev_.I2cDevAddr = 0x29 << 1;  // ST API uses 8-bit I2C addresses
  this->dev_.comms_type = I2C;
  this->dev_.comms_speed_khz = 400;
  this->dev_.platform = this->bus_;

  // The sensor has been powered up from XSHUT by setup(). After a hardware
  // reset it always answers on 0x29; re-address it if configured differently.
  if (this->enable_pin_ != nullptr) {
    if (this->address_ != 0x29) {
      status = VL53L0X_SetDeviceAddress(&this->dev_, static_cast<uint8_t>(this->address_ << 1));
      if (status != VL53L0X_ERROR_NONE) {
        get_pal_error_string(status, err, sizeof(err));
        ESP_LOGE(TAG, "'%s': Setting I2C address 0x%02X failed: %s", LOG_STR_ARG(this->get_log_name()), this->address_, err);
        return false;
      }
    }
  } else if (this->address_ != 0x29) {
    ESP_LOGW(TAG, "'%s': No enable_pin configured; expecting sensor already at address 0x%02X",
             LOG_STR_ARG(this->get_log_name()), this->address_);
  }
  this->dev_.I2cDevAddr = static_cast<uint8_t>(this->address_ << 1);

  status = VL53L0X_DataInit(&this->dev_);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': VL53L0X_DataInit failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }

  VL53L0X_DeviceInfo_t device_info{};
  status = VL53L0X_GetDeviceInfo(&this->dev_, &device_info);
  if (status == VL53L0X_ERROR_NONE) {
    strncpy(this->product_id_, device_info.ProductId, sizeof(this->product_id_) - 1);
    this->product_id_[sizeof(this->product_id_) - 1] = '\0';
    snprintf(this->revision_, sizeof(this->revision_), "%u.%u",
             static_cast<unsigned>(device_info.ProductRevisionMajor),
             static_cast<unsigned>(device_info.ProductRevisionMinor));
  } else {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGW(TAG, "'%s': VL53L0X_GetDeviceInfo failed: %s", LOG_STR_ARG(this->get_log_name()), err);
  }

  status = VL53L0X_StaticInit(&this->dev_);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': VL53L0X_StaticInit failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }

  uint8_t vhv_settings = 0;
  uint8_t phase_cal = 0;
  status = VL53L0X_PerformRefCalibration(&this->dev_, &vhv_settings, &phase_cal);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': VL53L0X_PerformRefCalibration failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }

  uint32_t ref_spad_count = 0;
  uint8_t is_aperture_spads = 0;
  status = VL53L0X_PerformRefSpadManagement(&this->dev_, &ref_spad_count, &is_aperture_spads);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': VL53L0X_PerformRefSpadManagement failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }
  ESP_LOGD(TAG, "'%s': Ref spad count: %u, aperture: %u", LOG_STR_ARG(this->get_log_name()),
           static_cast<unsigned>(ref_spad_count), static_cast<unsigned>(is_aperture_spads));

  status = VL53L0X_SetDeviceMode(&this->dev_, VL53L0X_DEVICEMODE_SINGLE_RANGING);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': VL53L0X_SetDeviceMode failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }

  // Cover glass / window calibration options.
  // Always write the configured values, including 0, so a previous configuration
  // stored in the sensor registers does not persist across ESP32 resets.
  if (!this->apply_offset_calibration_())
    return false;
  if (!this->apply_crosstalk_compensation_())
    return false;

  VL53L0X_SetLimitCheckEnable(&this->dev_, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1);
  VL53L0X_SetLimitCheckEnable(&this->dev_, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1);

  if (this->long_range_) {
    VL53L0X_SetLimitCheckValue(&this->dev_, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE,
                               static_cast<FixPoint1616_t>(0.1 * 65536));
    VL53L0X_SetLimitCheckValue(&this->dev_, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE,
                               static_cast<FixPoint1616_t>(60 * 65536));
    status = VL53L0X_SetVcselPulsePeriod(&this->dev_, VL53L0X_VCSEL_PERIOD_PRE_RANGE, 18);
    if (status == VL53L0X_ERROR_NONE)
      status = VL53L0X_SetVcselPulsePeriod(&this->dev_, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 14);
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': Setting long range VCSEL periods failed: %s", LOG_STR_ARG(this->get_log_name()), err);
      return false;
    }
  } else {
    VL53L0X_SetLimitCheckValue(&this->dev_, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE,
                               static_cast<FixPoint1616_t>(this->signal_rate_limit_ * 65536.0f));
    VL53L0X_SetLimitCheckValue(&this->dev_, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE,
                               static_cast<FixPoint1616_t>(18 * 65536));
    status = VL53L0X_SetVcselPulsePeriod(&this->dev_, VL53L0X_VCSEL_PERIOD_PRE_RANGE, 14);
    if (status == VL53L0X_ERROR_NONE)
      status = VL53L0X_SetVcselPulsePeriod(&this->dev_, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 10);
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': Setting default VCSEL periods failed: %s", LOG_STR_ARG(this->get_log_name()), err);
      return false;
    }
  }

  uint32_t budget = this->timing_budget_us_ != 0 ? this->timing_budget_us_ : 33000U;
  status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(&this->dev_, budget);
  if (status != VL53L0X_ERROR_NONE) {
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGE(TAG, "'%s': Setting timing budget failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return false;
  }

  // Optional one-shot cover glass calibration using ST's calibration routines.
  // These need a target at the configured distance while the device boots.
  if (this->xtalk_calibration_distance_mm_ > 0) {
    FixPoint1616_t distance = static_cast<FixPoint1616_t>(this->xtalk_calibration_distance_mm_ * 65536ULL);
    FixPoint1616_t xtalk_rate = 0;
    status = VL53L0X_PerformXTalkCalibration(&this->dev_, distance, &xtalk_rate);
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': XTalk calibration at %u mm failed: %s", LOG_STR_ARG(this->get_log_name()),
               static_cast<unsigned>(this->xtalk_calibration_distance_mm_), err);
      return false;
    }
    ESP_LOGI(TAG, "'%s': XTalk calibration at %u mm done -> crosstalk_compensation: %.6f MCPS",
             LOG_STR_ARG(this->get_log_name()), static_cast<unsigned>(this->xtalk_calibration_distance_mm_),
             static_cast<float>(xtalk_rate) / 65536.0f);
  }

  if (this->offset_calibration_distance_mm_ > 0) {
    FixPoint1616_t distance = static_cast<FixPoint1616_t>(this->offset_calibration_distance_mm_ * 65536ULL);
    int32_t offset_um = 0;
    status = VL53L0X_PerformOffsetCalibration(&this->dev_, distance, &offset_um);
    if (status != VL53L0X_ERROR_NONE) {
      get_pal_error_string(status, err, sizeof(err));
      ESP_LOGE(TAG, "'%s': Offset calibration at %u mm failed: %s", LOG_STR_ARG(this->get_log_name()),
               static_cast<unsigned>(this->offset_calibration_distance_mm_), err);
      return false;
    }
    ESP_LOGI(TAG, "'%s': Offset calibration at %u mm done -> offset_calibration: %d um",
             LOG_STR_ARG(this->get_log_name()), static_cast<unsigned>(this->offset_calibration_distance_mm_),
             static_cast<int>(offset_um));
  }

  ESP_LOGD(TAG, "'%s': Initialized ST VL53L0X API, VHV=0x%02X, phase_cal=0x%02X", LOG_STR_ARG(this->get_log_name()),
           vhv_settings, phase_cal);
  return true;
}

void VL53L0XSTSensor::setup() {
  // ESPHome calls setup() once per configured sensor. The first call performs
  // a coordinated bring-up of all VL53L0X instances so that every sensor is
  // held in reset (XSHUT low) until it gets its own address.
  static bool coordinated_setup_done = false;
  if (coordinated_setup_done)
    return;
  coordinated_setup_done = true;

  auto &sensors = all_sensors();
  const bool multiple = sensors.size() > 1;

  // Put every sensor behind its own enable_pin into shutdown first.
  for (auto *sensor : sensors) {
    sensor->initialized_ = false;
    if (sensor->enable_pin_ != nullptr) {
      sensor->enable_pin_->setup();
      sensor->enable_pin_->digital_write(false);
    }
  }
  delay(5);

  // Re-address non-default sensors first while the default-address sensor is
  // still held in reset. Initialize default-address sensors last.
  std::vector<VL53L0XSTSensor *> order;
  for (auto *sensor : sensors) {
    if (sensor->address_ != 0x29)
      order.push_back(sensor);
  }
  for (auto *sensor : sensors) {
    if (sensor->address_ == 0x29)
      order.push_back(sensor);
  }

  std::vector<uint8_t> used_addresses;
  for (auto *sensor : order) {
    if (multiple && sensor->enable_pin_ == nullptr) {
      ESP_LOGE(TAG, "'%s': Multiple VL53L0X sensors require a separate enable_pin on every sensor",
               LOG_STR_ARG(sensor->get_log_name()));
      sensor->mark_failed();
      continue;
    }
    if (sensor->bus_ == nullptr) {
      ESP_LOGE(TAG, "'%s': I2C bus is not configured", LOG_STR_ARG(sensor->get_log_name()));
      sensor->mark_failed();
      continue;
    }
    if (std::find(used_addresses.begin(), used_addresses.end(), sensor->address_) != used_addresses.end()) {
      ESP_LOGE(TAG, "'%s': Duplicate I2C address 0x%02X configured", LOG_STR_ARG(sensor->get_log_name()), sensor->address_);
      sensor->mark_failed();
      continue;
    }
    used_addresses.push_back(sensor->address_);

    if (sensor->enable_pin_ != nullptr) {
      sensor->enable_pin_->digital_write(true);
      delay(std::max<uint32_t>(sensor->boot_timeout_ms_, 2));
    }

    if (!sensor->configure_sensor_()) {
      sensor->mark_failed();
      continue;
    }

    sensor->initialized_ = true;
    ESP_LOGI(TAG, "'%s': VL53L0X initialized (Product ID: %s, revision: %s)", LOG_STR_ARG(sensor->get_log_name()),
             sensor->product_id_, sensor->revision_);
  }
}

void VL53L0XSTSensor::update() {
  if (!this->initialized_) {
    return;
  }

  VL53L0X_RangingMeasurementData_t measurement{};
  VL53L0X_Error status = VL53L0X_PerformSingleRangingMeasurement(&this->dev_, &measurement);
  if (status != VL53L0X_ERROR_NONE) {
    char err[VL53L0X_MAX_STRING_LENGTH];
    get_pal_error_string(status, err, sizeof(err));
    ESP_LOGW(TAG, "'%s': Ranging failed: %s", LOG_STR_ARG(this->get_log_name()), err);
    return;
  }

  if (measurement.RangeStatus != 0) {
    char range_status[VL53L0X_MAX_STRING_LENGTH];
    if (VL53L0X_GetRangeStatusString(measurement.RangeStatus, range_status) != VL53L0X_ERROR_NONE)
      snprintf(range_status, sizeof(range_status), "status %u", measurement.RangeStatus);
    ESP_LOGV(TAG, "'%s': Invalid range measurement (status %u: %s, range %u mm, signal %.3f MCPS, ambient %.3f MCPS)",
             LOG_STR_ARG(this->get_log_name()), static_cast<unsigned>(measurement.RangeStatus), range_status,
             static_cast<unsigned>(measurement.RangeMilliMeter),
             static_cast<float>(measurement.SignalRateRtnMegaCps) / 65536.0f,
             static_cast<float>(measurement.AmbientRateRtnMegaCps) / 65536.0f);
    this->publish_state(NAN);
    return;
  }

  this->publish_state(static_cast<float>(measurement.RangeMilliMeter) / 1000.0f);
}

void VL53L0XSTSensor::dump_config() {
  ESP_LOGCONFIG(TAG, "ST VL53L0X (API v1.0.4):");
  LOG_I2C_DEVICE(this);
  ESP_LOGCONFIG(TAG, "  Boot timeout: %" PRIu32 " ms", this->boot_timeout_ms_);
  ESP_LOGCONFIG(TAG, "  Long range: %s", this->long_range_ ? "YES" : "NO");
  ESP_LOGCONFIG(TAG, "  Signal rate limit: %.3f MCPS", this->signal_rate_limit_);
  if (this->timing_budget_us_ != 0) {
    ESP_LOGCONFIG(TAG, "  Timing budget: %" PRIu32 " us", this->timing_budget_us_);
  }
  ESP_LOGCONFIG(TAG, "  Offset calibration: %d um", static_cast<int>(this->offset_calibration_um_));
  ESP_LOGCONFIG(TAG, "  Crosstalk compensation: %.3f MCPS", this->crosstalk_compensation_);
  if (this->xtalk_calibration_distance_mm_ > 0) {
    ESP_LOGCONFIG(TAG, "  XTalk calibration distance: %u mm",
                  static_cast<unsigned>(this->xtalk_calibration_distance_mm_));
  }
  if (this->offset_calibration_distance_mm_ > 0) {
    ESP_LOGCONFIG(TAG, "  Offset calibration distance: %u mm",
                  static_cast<unsigned>(this->offset_calibration_distance_mm_));
  }
  if (this->product_id_[0] != '\0') {
    ESP_LOGCONFIG(TAG, "  Product ID: %s (revision %s)", this->product_id_, this->revision_);
  }
  if (this->enable_pin_ != nullptr) {
    char pin_buf[64];
    this->enable_pin_->dump_summary(pin_buf, sizeof(pin_buf));
    ESP_LOGCONFIG(TAG, "  Enable pin: %s", pin_buf);
  }
  if (!this->initialized_) {
    ESP_LOGCONFIG(TAG, "  Sensor not initialized");
  }
}

}  // namespace vl53l0x_st
}  // namespace esphome

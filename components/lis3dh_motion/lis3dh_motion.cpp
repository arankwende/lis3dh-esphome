// LIS3DH accelerometer + motion-wake component for ESPHome
// Based on gschorcht/lis3dh-esp-idf driver (BSD-3-Clause)
// Provides accel_x/y/z and temperature sensors, configures INT1 for
// motion-wake from deep sleep, plus hardware double-tap and face-down detection.

#include "lis3dh_motion.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>

namespace esphome::lis3dh_motion {

static const char *const TAG = "lis3dh_motion";

static_assert(detail::accel_mg_per_digit(LIS3DH_RANGE_2G) == 1);
static_assert(detail::accel_mg_per_digit(LIS3DH_RANGE_16G) == 12);
static_assert(detail::decode_accel_raw(0xF0, 0x7F) == 2047);
static_assert(detail::decode_accel_raw(0x00, 0x80) == -2048);
static_assert(detail::decode_temperature_celsius(0x00, 0x01) == 26.0f);
static_assert(detail::decode_temperature_celsius(0x00, 0xFF) == 24.0f);

bool LIS3DHMotionComponent::reset_() {
  // CTRL_REG5: set BOOT bit to reboot memory content
  if (!this->write_byte(REG_CTRL5, CTRL5_BOOT))
    return false;
  delay(10);

  // Set all CTRL registers to default
  if (!this->write_byte(REG_CTRL1, 0x07))
    return false;
  if (!this->write_byte(REG_CTRL2, 0x00))
    return false;
  if (!this->write_byte(REG_CTRL3, 0x00))
    return false;
  if (!this->write_byte(REG_CTRL4, 0x00))
    return false;
  if (!this->write_byte(REG_CTRL5, 0x00))
    return false;
  if (!this->write_byte(REG_CTRL6, 0x00))
    return false;

  // Clear FIFO and CLICK config
  if (!this->write_byte(REG_FIFO_CTRL, 0x00))
    return false;
  if (!this->write_byte(REG_CLICK_CFG, 0x00))
    return false;

  // Clear interrupt config
  if (!this->write_byte(REG_INT1_CFG, 0x00))
    return false;
  if (!this->write_byte(REG_INT1_THS, 0x00))
    return false;
  if (!this->write_byte(REG_INT1_DUR, 0x00))
    return false;

  // Clear any latched interrupt
  uint8_t dummy;
  return this->read_byte(REG_INT1_SRC, &dummy);
}

uint16_t LIS3DHMotionComponent::threshold_mg_per_lsb_() const {
  // INT1_THS LSB weight per full-scale range (datasheet Table 4).
  switch (this->range_) {
    case LIS3DH_RANGE_4G:
      return 32;
    case LIS3DH_RANGE_8G:
      return 62;
    case LIS3DH_RANGE_16G:
      return 186;
    case LIS3DH_RANGE_2G:
    default:
      return 16;
  }
}

bool LIS3DHMotionComponent::already_configured_() {
  const uint8_t want_ctrl1 = static_cast<uint8_t>((this->data_rate_ << 4) | CTRL1_XYZ_EN);
  const uint8_t want_ctrl2 = static_cast<uint8_t>(CTRL2_HPIS1 | (this->double_tap_enabled_ ? CTRL2_HPCLICK : 0x00));
  const uint8_t want_ctrl3 = CTRL3_I1_AOI1;
  const uint8_t want_ctrl4 = static_cast<uint8_t>(CTRL4_BDU | CTRL4_HR | (this->range_ << 4));
  const uint8_t want_ctrl5 = CTRL5_LIR_INT1;
  const uint8_t want_ctrl6 = this->interrupt_active_low_ ? CTRL6_INT_POLARITY : 0x00;
  const uint8_t want_temp  = this->temperature_sensor_ != nullptr ? TEMP_CFG_ADC_TEMP_EN : 0x00;

  uint8_t c1, c2, c3, c4, c5, c6, tc;
  if (!this->read_byte(REG_CTRL1, &c1) || !this->read_byte(REG_CTRL2, &c2) ||
      !this->read_byte(REG_CTRL3, &c3) || !this->read_byte(REG_CTRL4, &c4) ||
      !this->read_byte(REG_CTRL5, &c5) || !this->read_byte(REG_CTRL6, &c6) ||
      !this->read_byte(REG_TEMP_CFG, &tc)) {
    return false;
  }
  if (c1 != want_ctrl1 || c2 != want_ctrl2 || c3 != want_ctrl3 ||
      c4 != want_ctrl4 || c5 != want_ctrl5 || c6 != want_ctrl6 || tc != want_temp) {
    return false;
  }
  if (this->double_tap_enabled_) {
    uint8_t cc = 0;
    if (!this->read_byte(REG_CLICK_CFG, &cc) || cc != CLICK_CFG_DOUBLE_Z)
      return false;
  }
  return true;
}

bool LIS3DHMotionComponent::configure_double_tap_() {
  if (!this->double_tap_enabled_)
    return true;
  const uint16_t odr = detail::odr_hz(this->data_rate_);
  const uint8_t time_limit   = static_cast<uint8_t>(std::max<uint16_t>(2, odr / 8));
  const uint8_t time_latency = static_cast<uint8_t>(std::max<uint16_t>(2, odr / 12));
  const uint8_t time_window  = static_cast<uint8_t>(std::min<uint16_t>(255, std::max<uint16_t>(6, odr / 2)));

  bool ok = true;
  ok = this->write_byte(REG_CLICK_THS, CLICK_THS_LIR | (this->double_tap_threshold_ & 0x7F)) && ok;
  ok = this->write_byte(REG_TIME_LIMIT, time_limit) && ok;
  ok = this->write_byte(REG_TIME_LATENCY, time_latency) && ok;
  ok = this->write_byte(REG_TIME_WINDOW, time_window) && ok;
  ok = this->write_byte(REG_CLICK_CFG, CLICK_CFG_DOUBLE_Z) && ok;
  uint8_t dummy = 0;
  ok = this->read_byte(REG_CLICK_SRC, &dummy) && ok;
  return ok;
}

bool LIS3DHMotionComponent::arm_motion_interrupt_() {
  bool ok = true;
  ok = this->write_byte(REG_INT1_THS, this->threshold_) && ok;
  ok = this->write_byte(REG_INT1_DUR, this->duration_) && ok;
  ok = this->write_byte(REG_INT1_CFG, INT1_CFG_MOTION) && ok;
  return ok;
}

void LIS3DHMotionComponent::setup() {
  ESP_LOGD(TAG, "Setting up LIS3DH...");

  this->accel_g_per_digit_ = detail::accel_mg_per_digit(this->range_) * 0.001f;
  this->accel_scale_ = this->accel_g_per_digit_ * GRAVITY_EARTH;

  // 1. Verify chip ID
  uint8_t who_am_i;
  if (!this->read_byte(REG_WHO_AM_I, &who_am_i)) {
    ESP_LOGE(TAG, "Failed to read WHO_AM_I!");
    this->mark_failed();
    return;
  }
  if (who_am_i != LIS3DH_CHIP_ID) {
    ESP_LOGE(TAG, "WHO_AM_I=0x%02X, expected 0x%02X", who_am_i, LIS3DH_CHIP_ID);
    this->mark_failed();
    return;
  }
  ESP_LOGD(TAG, "  WHO_AM_I: 0x%02X (OK)", who_am_i);

  // 2. Fast warm-boot path: if the LIS3DH stayed powered across deep sleep and
  //    already holds our exact configuration, skip the ~135ms reset/settle.
  if (this->already_configured_()) {
    uint8_t dummy = 0;
    this->read_byte(REG_INT1_SRC, &dummy);
    if (this->double_tap_enabled_)
      this->read_byte(REG_CLICK_SRC, &dummy);
    ESP_LOGD(TAG, "  LIS3DH already configured (warm boot)");
    return;
  }

  // 3. Reset to known state
  if (!this->reset_()) {
    ESP_LOGE(TAG, "Reset failed!");
    this->mark_failed();
    return;
  }

  // 4. CTRL_REG4: BDU=1, HR=1 (high-resolution 12-bit), FS from config
  if (!this->write_byte(REG_CTRL4, CTRL4_BDU | CTRL4_HR | (this->range_ << 4))) {
    this->mark_failed();
    return;
  }

  // 5. Enable ADC and temperature sensor only if a temperature sensor is used
  //    (the ADC draws extra current, so leave it off otherwise).
  if (!this->write_byte(REG_TEMP_CFG, this->temperature_sensor_ != nullptr ? TEMP_CFG_ADC_TEMP_EN : 0x00)) {
    ESP_LOGE(TAG, "Failed to configure temperature sensor");
    this->mark_failed();
    return;
  }

  // 6. Set INT1 polarity BEFORE routing AOI1 to INT1 so the pin idles at the
  //    right level (HIGH when active-low) instead of glitching during setup.
  if (!this->write_byte(REG_CTRL6, this->interrupt_active_low_ ? CTRL6_INT_POLARITY : 0x00)) {
    this->mark_failed();
    return;
  }

  // 7. Configure high-pass filter for interrupt (and CLICK if double-tap enabled)
  const uint8_t ctrl2 = static_cast<uint8_t>(CTRL2_HPIS1 | (this->double_tap_enabled_ ? CTRL2_HPCLICK : 0x00));
  if (!this->write_byte(REG_CTRL2, ctrl2)) {
    this->mark_failed();
    return;
  }

  // 8. Start briefly at 100Hz to clock in gravity samples, then switch to ODR
  if (!this->write_byte(REG_CTRL1, (LIS3DH_ODR_100HZ << 4) | CTRL1_XYZ_EN)) {
    this->mark_failed();
    return;
  }
  delay(35);

  if (!this->write_byte(REG_CTRL1, (this->data_rate_ << 4) | CTRL1_XYZ_EN)) {
    this->mark_failed();
    return;
  }
  const uint32_t settle_ms = detail::odr_settle_ms(this->data_rate_);
  delay(settle_ms);

  // 9. Reset HPF baseline with the settled current 1g orientation
  uint8_t ref = 0;
  uint8_t int_src = 0;
  bool startup_ok = this->read_byte(REG_REFERENCE, &ref);
  delay(settle_ms);
  startup_ok = this->read_byte(REG_INT1_SRC, &int_src) && startup_ok;
  if (!startup_ok) {
    ESP_LOGE(TAG, "Failed to initialize high-pass filter baseline");
    this->mark_failed();
    return;
  }

  // 10. Configure optional hardware double-tap engine
  if (!this->configure_double_tap_()) {
    ESP_LOGE(TAG, "Failed to configure double-tap");
    this->mark_failed();
    return;
  }

  // 11. Arm motion interrupt on INT1 LAST, after HPF baseline is settled at 0mg.
  bool int_ok = this->arm_motion_interrupt_();
  int_ok = this->write_byte(REG_CTRL5, CTRL5_LIR_INT1) && int_ok;  // latch INT1
  int_ok = this->read_byte(REG_INT1_SRC, &int_src) && int_ok;      // clear any edge latch
  int_ok = this->write_byte(REG_CTRL3, CTRL3_I1_AOI1) && int_ok;   // route AOI1 -> INT1
  if (!int_ok) {
    ESP_LOGE(TAG, "Failed to configure motion interrupt!");
    this->mark_failed();
    return;
  }

  // Verify register readback
  uint8_t ctrl1{0}, ctrl3{0}, ctrl4{0}, int1_cfg{0}, int1_ths{0};
  bool readback_ok = this->read_byte(REG_CTRL1, &ctrl1);
  readback_ok = this->read_byte(REG_CTRL3, &ctrl3) && readback_ok;
  readback_ok = this->read_byte(REG_CTRL4, &ctrl4) && readback_ok;
  readback_ok = this->read_byte(REG_INT1_CFG, &int1_cfg) && readback_ok;
  readback_ok = this->read_byte(REG_INT1_THS, &int1_ths) && readback_ok;
  if (!readback_ok) {
    ESP_LOGE(TAG, "Failed to verify configuration");
    this->mark_failed();
    return;
  }

  ESP_LOGD(TAG, "  CTRL1=0x%02X CTRL3=0x%02X CTRL4=0x%02X INT1_CFG=0x%02X THS=0x%02X",
           ctrl1, ctrl3, ctrl4, int1_cfg, int1_ths);
  ESP_LOGD(TAG, "  LIS3DH configured successfully!");
}

void LIS3DHMotionComponent::loop() {
  const uint32_t now = millis();

#ifdef USE_BINARY_SENSOR
  if (this->motion_binary_sensor_ != nullptr && now - this->last_int_poll_ >= 100) {
    this->last_int_poll_ = now;
    uint8_t src;
    if (!this->read_byte(REG_INT1_SRC, &src)) {
      this->status_set_warning();
      this->int_poll_warned_ = true;
    } else {
      if (this->int_poll_warned_) {
        this->status_clear_warning();
        this->int_poll_warned_ = false;
      }
      this->motion_binary_sensor_->publish_state((src & INT1_SRC_IA) != 0);
    }
  }
#endif

  // Poll latched hardware double-tap register (CLICK_SRC) every 200ms when enabled
  if (this->double_tap_enabled_ && now - this->last_click_poll_ >= 200) {
    this->last_click_poll_ = now;
    uint8_t click_src = 0;
    if (this->read_byte(REG_CLICK_SRC, &click_src) &&
        (click_src & (CLICK_SRC_IA | CLICK_SRC_DCLICK)) == (CLICK_SRC_IA | CLICK_SRC_DCLICK)) {
      ESP_LOGD(TAG, "Hardware double-tap detected (CLICK_SRC=0x%02X)", click_src);
      this->double_tap_callbacks_.call();
    }
  }

  // Poll Z-axis orientation every 250ms when face-down/up callbacks are registered.
  // Require seeing face-up first so a remote booting on a table (or with an
  // inverted PCB Z-axis) never falsely triggers face-down on boot.
  if (this->face_down_enabled_ && now - this->last_face_poll_ >= 250) {
    this->last_face_poll_ = now;
    uint8_t raw_z[2];
    if (this->read_bytes(REG_OUT_Z_L | 0x80, raw_z, 2)) {
      const float z_g = detail::decode_accel_raw(raw_z[0], raw_z[1]) * this->accel_g_per_digit_;
      const bool neg = this->face_down_threshold_ < 0.0f;
      const bool is_down_now = neg ? (z_g <= this->face_down_threshold_)
                                   : (z_g >= this->face_down_threshold_);
      const bool is_up_now = neg ? (z_g >= this->face_down_threshold_ + 0.30f)
                                 : (z_g <= this->face_down_threshold_ - 0.30f);
      if (is_up_now) {
        this->seen_face_up_ = true;
      }
      if (!this->is_face_down_) {
        if (this->seen_face_up_ && is_down_now) {
          if (++this->face_debounce_count_ >= 2) {
            this->is_face_down_ = true;
            this->face_debounce_count_ = 0;
            ESP_LOGI(TAG, "Face-down detected (z=%.2fg)", z_g);
            this->face_down_callbacks_.call();
          }
        } else {
          this->face_debounce_count_ = 0;
        }
      } else {
        if (is_up_now) {
          if (++this->face_debounce_count_ >= 2) {
            this->is_face_down_ = false;
            this->face_debounce_count_ = 0;
            ESP_LOGI(TAG, "Face-up detected (z=%.2fg)", z_g);
            this->face_up_callbacks_.call();
          }
        } else {
          this->face_debounce_count_ = 0;
        }
      }
    }
  }
}

void LIS3DHMotionComponent::update() {
  if (this->accel_x_sensor_ != nullptr || this->accel_y_sensor_ != nullptr ||
      this->accel_z_sensor_ != nullptr) {
    uint8_t raw[6];
    if (!this->read_bytes(REG_OUT_X_L | 0x80, raw, 6)) {
      this->status_set_warning();
      return;
    }

    int16_t raw_x = detail::decode_accel_raw(raw[0], raw[1]);
    int16_t raw_y = detail::decode_accel_raw(raw[2], raw[3]);
    int16_t raw_z = detail::decode_accel_raw(raw[4], raw[5]);

    float accel_x = raw_x * this->accel_scale_;
    float accel_y = raw_y * this->accel_scale_;
    float accel_z = raw_z * this->accel_scale_;

    ESP_LOGD(TAG, "Accel: x=%.2f m/s², y=%.2f m/s², z=%.2f m/s²",
             accel_x, accel_y, accel_z);

    if (this->accel_x_sensor_ != nullptr)
      this->accel_x_sensor_->publish_state(accel_x);
    if (this->accel_y_sensor_ != nullptr)
      this->accel_y_sensor_->publish_state(accel_y);
    if (this->accel_z_sensor_ != nullptr)
      this->accel_z_sensor_->publish_state(accel_z);
  }

  // Read temperature (ADC3 when temp sensor enabled)
  // In 10-bit HR mode: output 0 = 25°C, 1 digit = 0.25°C
  if (this->temperature_sensor_ != nullptr) {
    uint8_t temp_raw[2];
    if (this->read_bytes(REG_OUT_ADC3_L | 0x80, temp_raw, 2)) {
      int16_t temp_val = detail::decode_temperature_raw(temp_raw[0], temp_raw[1]);
      float temperature = detail::decode_temperature_celsius(temp_raw[0], temp_raw[1]);
      ESP_LOGD(TAG, "Temp: %.1f°C (raw=%d)", temperature, temp_val);
      this->temperature_sensor_->publish_state(temperature);
    } else {
      this->status_set_warning();
      return;
    }
  }

  this->status_clear_warning();
}

void LIS3DHMotionComponent::clear_interrupt() {
  if (this->is_failed())
    return;
  uint8_t src;
  if (!this->read_byte(REG_INT1_SRC, &src)) {
    ESP_LOGW(TAG, "Failed to clear INT1 latch");
  }
}

void LIS3DHMotionComponent::disable_motion_interrupt() {
  if (this->is_failed())
    return;
  if (!this->write_byte(REG_INT1_CFG, 0x00)) {
    ESP_LOGW(TAG, "Failed to disable motion interrupt");
    return;
  }
  this->clear_interrupt();
  ESP_LOGD(TAG, "Motion interrupt disabled");
}

void LIS3DHMotionComponent::enable_motion_interrupt() {
  if (this->is_failed())
    return;
  // Disarm while re-baselining the HPF at rest, wait one ODR sample period so
  // the HPF settles to ~0mg, then arm and clear any edge latch.
  this->write_byte(REG_INT1_CFG, 0x00);
  uint8_t ref = 0;
  this->read_byte(REG_REFERENCE, &ref);
  delay(detail::odr_settle_ms(this->data_rate_));
  this->clear_interrupt();
  if (!this->arm_motion_interrupt_()) {
    ESP_LOGW(TAG, "Failed to enable motion interrupt");
    return;
  }
  this->clear_interrupt();
  ESP_LOGD(TAG, "Motion interrupt enabled (ths=%u, dur=%u)", this->threshold_, this->duration_);
}

void LIS3DHMotionComponent::configure_motion(uint8_t threshold, uint8_t duration) {
  this->threshold_ = threshold & 0x7F;
  this->duration_ = duration & 0x7F;
  if (this->is_failed())
    return;
  if (!this->write_byte(REG_INT1_THS, this->threshold_) ||
      !this->write_byte(REG_INT1_DUR, this->duration_)) {
    ESP_LOGW(TAG, "Failed to update motion threshold/duration");
    return;
  }
  ESP_LOGD(TAG, "Motion config updated: ths=%u, dur=%u", this->threshold_, this->duration_);
}

void LIS3DHMotionComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "LIS3DH Accelerometer:");
  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
  static const uint8_t RANGE_G[4] = {2, 4, 8, 16};
  ESP_LOGCONFIG(TAG, "  Range: +/-%ug @ %uHz", RANGE_G[this->range_], detail::odr_hz(this->data_rate_));
  uint16_t mg = this->threshold_mg_per_lsb_();
  ESP_LOGCONFIG(TAG, "  Motion threshold: %u (~%umg)", this->threshold_, this->threshold_ * mg);
  ESP_LOGCONFIG(TAG, "  Motion duration: %u ODR cycles", this->duration_);
  ESP_LOGCONFIG(TAG, "  INT1 polarity: active-%s", this->interrupt_active_low_ ? "low" : "high");
  if (this->double_tap_enabled_) {
    ESP_LOGCONFIG(TAG, "  Double-tap: enabled (ths=%u)", this->double_tap_threshold_);
  }
  if (this->face_down_enabled_) {
    ESP_LOGCONFIG(TAG, "  Face-down: enabled (threshold=%.2fg)", this->face_down_threshold_);
  }
  LOG_SENSOR("  ", "Acceleration X", this->accel_x_sensor_);
  LOG_SENSOR("  ", "Acceleration Y", this->accel_y_sensor_);
  LOG_SENSOR("  ", "Acceleration Z", this->accel_z_sensor_);
  LOG_SENSOR("  ", "Temperature", this->temperature_sensor_);
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "Motion", this->motion_binary_sensor_);
#endif
  if (this->is_failed()) {
    ESP_LOGE(TAG, "  Communication failed!");
  }
}

}  // namespace esphome::lis3dh_motion

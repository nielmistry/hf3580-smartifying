#pragma once

#include <cstdint>
#include <driver/i2c_master.h>
#include "esphome/core/log.h"
#include "esphome/core/hal.h"

namespace hf3580 {

static const char *const TAG = "hf3580";
static constexpr uint8_t kAddr = 0x51;

inline i2c_master_dev_handle_t get_dev() {
  static i2c_master_dev_handle_t dev = nullptr;
  if (dev != nullptr) {
    return dev;
  }

  i2c_master_bus_handle_t bus = nullptr;
  esp_err_t err = i2c_master_get_bus_handle(I2C_NUM_0, &bus);
  if (err != ESP_OK || bus == nullptr) {
    ESP_LOGE(TAG, "i2c_master_get_bus_handle failed: %s", esp_err_to_name(err));
    return nullptr;
  }

  i2c_device_config_t dev_cfg = {};
  dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev_cfg.device_address = I2C_DEVICE_ADDRESS_NOT_USED;
  dev_cfg.scl_speed_hz = 100000;

  err = i2c_master_bus_add_device(bus, &dev_cfg, &dev);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
    dev = nullptr;
    return nullptr;
  }
  return dev;
}

inline void wake() {
  auto dev = get_dev();
  if (dev == nullptr) {
    return;
  }
  uint8_t addr_w = (kAddr << 1) | 0;
  i2c_operation_job_t jobs[3] = {};
  jobs[0].command = I2C_MASTER_CMD_START;
  jobs[1].command = I2C_MASTER_CMD_WRITE;
  jobs[1].write.ack_check = true;
  jobs[1].write.data = &addr_w;
  jobs[1].write.total_bytes = 1;
  jobs[2].command = I2C_MASTER_CMD_STOP;

  // Expected NACK when the lamp controller is asleep
  (void) i2c_master_execute_defined_operations(dev, jobs, 3, 50);
  esphome::delay(5);
}

inline esp_err_t write_reg_repstart_byte(uint8_t reg_hi, uint8_t reg_lo, uint8_t value) {
  auto dev = get_dev();
  if (dev == nullptr) {
    return ESP_FAIL;
  }
  uint8_t addr_w = (kAddr << 1) | 0;
  uint8_t reg[2] = {reg_hi, reg_lo};
  uint8_t val = value;

  i2c_operation_job_t jobs[7] = {};
  // START -> 0x51(W) -> reg_hi, reg_lo
  jobs[0].command = I2C_MASTER_CMD_START;
  jobs[1].command = I2C_MASTER_CMD_WRITE;
  jobs[1].write.ack_check = true;
  jobs[1].write.data = &addr_w;
  jobs[1].write.total_bytes = 1;
  jobs[2].command = I2C_MASTER_CMD_WRITE;
  jobs[2].write.ack_check = true;
  jobs[2].write.data = reg;
  jobs[2].write.total_bytes = 2;
  // REPSTART -> 0x51(W) -> value -> STOP
  jobs[3].command = I2C_MASTER_CMD_START;
  jobs[4].command = I2C_MASTER_CMD_WRITE;
  jobs[4].write.ack_check = true;
  jobs[4].write.data = &addr_w;
  jobs[4].write.total_bytes = 1;
  jobs[5].command = I2C_MASTER_CMD_WRITE;
  jobs[5].write.ack_check = true;
  jobs[5].write.data = &val;
  jobs[5].write.total_bytes = 1;
  jobs[6].command = I2C_MASTER_CMD_STOP;

  return i2c_master_execute_defined_operations(dev, jobs, 7, 100);
}

inline void set_brightness(uint8_t level) {
  wake();
  esp_err_t err1 = write_reg_repstart_byte(0x00, 0x02, level);
  esp_err_t err2 = write_reg_repstart_byte(0x00, 0x04, 0xAA);
  if (err1 == ESP_OK && err2 == ESP_OK) {
    ESP_LOGI(TAG, "Brightness set to 0x%02X (%u)", level, level);
  } else {
    ESP_LOGW(TAG, "Brightness 0x%02X failed: bright=%s, commit=%s",
             level, esp_err_to_name(err1), esp_err_to_name(err2));
  }
}

}  // namespace hf3580

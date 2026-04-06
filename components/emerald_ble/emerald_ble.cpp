#include "emerald_ble.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"

#include <esp_gap_ble_api.h>

#ifdef USE_ESP32

namespace esphome {
namespace emerald_ble {

static const char *const TAG = "emerald_ble";

void Emerald::setup() {
  // Configure BLE security for Emerald's authenticated pairing
  // Emerald requires SC+MITM+Bond with keyboard+display IO capability
  esp_ble_io_cap_t iocap = ESP_IO_CAP_KBDISP;
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(esp_ble_io_cap_t));

  uint8_t key_size = 16;
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));

  esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;
  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(esp_ble_auth_req_t));

  ESP_LOGI(TAG, "BLE security configured (SC+MITM+Bond, KeyboardDisplay, 16-byte key)");
}

void Emerald::dump_config() {
  ESP_LOGCONFIG(TAG, "EMERALD");
  LOG_SENSOR(" ", "Battery", this->battery_);
  LOG_SENSOR(" ", "Power", this->power_sensor_);
  LOG_SENSOR(" ", "Daily Energy", this->daily_energy_sensor_);
  LOG_SENSOR(" ", "Total Energy", this->energy_sensor_);
  ESP_LOGD(TAG, "  Pulses per kWh: %f", this->pulses_per_kwh_);
  ESP_LOGD(TAG, "  Pulse multiplier: %f", this->pulse_multiplier_);
}

std::string Emerald::pkt_to_hex_(const uint8_t *data, uint16_t len) {
  char buf[64];
  memset(buf, 0, sizeof(buf));
  for (int i = 0; i < len && i < 31; i++)
    sprintf(&buf[i * 2], "%02x", data[i]);
  return std::string(buf);
}

uint32_t Emerald::parse_command_header_(const uint8_t *data) {
  uint32_t header = 0;
  for (int i = 0; i < 5; i++) {
    header += (data[i] << (8 * (4 - i)));
  }
  return header;
}

uint32_t Emerald::decode_emerald_date_(const uint8_t *data) {
  uint32_t date_bin = 0;
  for (int i = 5; i < 9; i++) {
    date_bin += (data[i] << (8 * (8 - i)));
  }
  return date_bin;
}

void Emerald::decode_emerald_packet_(const uint8_t *data, uint16_t length) {
  ESP_LOGD(TAG, "Packet(%d): 0x%s", length, this->pkt_to_hex_(data, length).c_str());

  if (length < 5)
    return;

  uint32_t command_header = this->parse_command_header_(data);

  switch (command_header) {
    case RETURN30S_POWER_CONSUMPTION_CMD: {
      if (length != 11) {
        ESP_LOGW(TAG, "Expected 11 bytes for 30s power, got %d", length);
        break;
      }

      uint16_t pulses_within_interval = (data[9] << 8) + data[10];
      float avg_watts = pulses_within_interval * this->pulse_multiplier_;

      ESP_LOGI(TAG, "Pulses: %d, Power: %.0f W", pulses_within_interval, avg_watts);

      if (this->power_sensor_ != nullptr)
        this->power_sensor_->publish_state(avg_watts);

      if (this->energy_sensor_ != nullptr) {
        this->total_pulses_ += pulses_within_interval;
        this->energy_sensor_->publish_state(this->total_pulses_ / this->pulses_per_kwh_);
      }

      if (this->daily_energy_sensor_ != nullptr) {
        this->daily_pulses_ += pulses_within_interval;
        this->daily_energy_sensor_->publish_state(this->daily_pulses_ / this->pulses_per_kwh_);

#ifdef USE_TIME
        auto *time_ = *this->time_;
        esphome::ESPTime now = time_->now();
        if (now.is_valid()) {
          if (this->day_of_last_measurement_ == 0) {
            this->day_of_last_measurement_ = now.day_of_year;
          } else if (this->day_of_last_measurement_ != now.day_of_year) {
            this->daily_pulses_ = 0;
            this->day_of_last_measurement_ = now.day_of_year;
          }
        } else {
#else
        {
#endif
          // Fall back to Emerald device timestamp
          uint32_t date_bin = this->decode_emerald_date_(data);
          uint8_t day = (date_bin >> 17) & 0b11111;
          if (this->day_of_last_measurement_ == 0) {
            this->day_of_last_measurement_ = day;
          } else if (this->day_of_last_measurement_ != day) {
            this->daily_pulses_ = 0;
            this->day_of_last_measurement_ = day;
          }
        }
      }
      break;
    }
    case RETURN_UPDATED_POWER_CMD:
    case RETURN_EVERY30S_POWER_CONSUMPTION_CMD:
    case RETURN_IMPULSE_CMD:
    case RETURN_PAIRING_CODE_CMD:
    case RETURN_DEVICE_TIME_CMD:
      break;
  }
}

void Emerald::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                   esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_DISCONNECT_EVT:
      break;

    case ESP_GATTC_SEARCH_CMPL_EVT:
      break;

    case ESP_GATTC_READ_CHAR_EVT: {
      if (param->read.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Error reading char at handle %d, status=%d", param->read.handle, param->read.status);
        break;
      }
      if (param->read.handle == this->time_read_char_handle_) {
        this->decode_emerald_packet_(param->read.value, param->read.value_len);
      }
      break;
    }

    case ESP_GATTC_WRITE_CHAR_EVT: {
      if (param->write.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Error writing char at handle %d, status=%d", param->write.handle, param->write.status);
      }
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle == this->time_read_char_handle_) {
        this->decode_emerald_packet_(param->notify.value, param->notify.value_len);
      } else if (param->notify.handle == this->battery_char_handle_) {
        if (this->battery_ != nullptr && param->notify.value_len == 1) {
          this->battery_->publish_state(param->notify.value[0]);
        }
      }
      break;
    }

    default:
      break;
  }
}

void Emerald::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_AUTH_CMPL_EVT: {
      if (!param->ble_security.auth_cmpl.success) {
        ESP_LOGW(TAG, "BLE authentication failed, reason=0x%x", param->ble_security.auth_cmpl.fail_reason);
        break;
      }
      ESP_LOGI(TAG, "BLE authenticated, subscribing to notifications");

      // Register for energy data notifications
      auto status = esp_ble_gattc_register_for_notify(
          this->parent()->get_gattc_if(), this->parent()->get_remote_bda(), this->time_read_char_handle_);
      if (status)
        ESP_LOGW(TAG, "register_for_notify (energy) failed, status=%d", status);

      // Enable auto-upload of 30s readings
      auto write_status = esp_ble_gattc_write_char(
          this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
          this->time_write_char_handle_, sizeof(SET_AUTO_UPLOAD_CMD),
          SET_AUTO_UPLOAD_CMD, ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
      if (write_status)
        ESP_LOGW(TAG, "write auto-upload command failed, status=%d", write_status);

      // Read battery level
      auto read_status = esp_ble_gattc_read_char(
          this->parent()->get_gattc_if(), this->parent()->get_conn_id(),
          this->battery_char_handle_, ESP_GATT_AUTH_REQ_NONE);
      if (read_status)
        ESP_LOGW(TAG, "read battery failed, status=%d", read_status);

      // Subscribe to battery notifications
      auto notify_status = esp_ble_gattc_register_for_notify(
          this->parent()->get_gattc_if(), this->parent()->get_remote_bda(), this->battery_char_handle_);
      if (notify_status)
        ESP_LOGW(TAG, "register_for_notify (battery) failed, status=%d", notify_status);

      break;
    }

    case ESP_GAP_BLE_PASSKEY_REQ_EVT: {
      ESP_LOGI(TAG, "Emerald passkey requested, replying with pairing code");
      esp_ble_passkey_reply(param->ble_security.ble_req.bd_addr, true, this->pairing_code_);
      break;
    }

    default:
      break;
  }
}

}  // namespace emerald_ble
}  // namespace esphome

#endif

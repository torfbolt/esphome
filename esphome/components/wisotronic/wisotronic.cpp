#include "wisotronic.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#ifdef USE_API
#include "esphome/components/api/custom_api_device.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cctype>
#include <vector>

namespace esphome {
namespace wisotronic {

ESPHOME_LOG_TAG(TAG, "wisotronic");

namespace {

cover::CoverOperation decode_cover_operation(uint8_t sub_type, bool inverted) {
  // 0x01 and 0x11 move toward raw position 0; 0x02 moves toward raw position 200.
  // 0x00, 0x08, 0x09 (at 0), 0x10, 0x12 (at 200) indicate stopped/limit states.
  if (sub_type == 0x01 || sub_type == 0x11) {
    return inverted ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING;
  }
  if (sub_type == 0x02) {
    return inverted ? cover::COVER_OPERATION_CLOSING : cover::COVER_OPERATION_OPENING;
  }
  return cover::COVER_OPERATION_IDLE;
}

}  // namespace

WisotronicCustomComponent::WisotronicCustomComponent(uart::UARTComponent *parent) : UARTDevice(parent) {}

void WisotronicCustomComponent::setup() {
  for (int i = 0; i < 4; i++) {
    this->setpoints_[i] = CoverState{};
    this->actual_[i] = CoverState{};
    this->cover_published_[i] = false;
  }
#ifdef USE_API
  this->register_service(&WisotronicCustomComponent::send_raw_frame, "send_raw_frame", {"hex"});
#endif
}

void WisotronicCustomComponent::loop() {
  uint8_t byte;
  while (this->available() > 0 && this->read_byte(&byte)) {
    this->last_rx_ms_ = millis();
    this->has_rx_ = true;
    this->stream_to_packet(byte);
  }
}

void WisotronicCustomComponent::write_frame(const uint8_t *frame, uint8_t len) {
  if (len == 0) {
    return;
  }

  // Wait for bus silence (>= 5ms with no incoming bytes) while draining RX so
  // the buffer doesn't stay non-empty and cause false timeouts.
  if (this->has_rx_ || this->available() > 0) {
    uint32_t start_wait = millis();
    uint32_t last_data = this->has_rx_ ? this->last_rx_ms_ : start_wait;
    while (true) {
      uint8_t byte;
      while (this->available() > 0 && this->read_byte(&byte)) {
        last_data = millis();
        this->last_rx_ms_ = last_data;
        this->has_rx_ = true;
        this->stream_to_packet(byte);
      }
      uint32_t now = millis();
      if (now - last_data >= 5) {
        break;
      }
      if (now - start_wait > 100) {
        ESP_LOGW(TAG, "TX bus-idle timeout after 100ms, sending anyway");
        break;
      }
      delay(1);
    }
    delayMicroseconds(2000);
  }

  this->write_array(frame, len);
  char hex[3 * 128 + 1];
  size_t pos = 0;
  uint8_t dump_len = std::min<uint8_t>(len, 128);
  for (uint8_t i = 0; i < dump_len; i++) {
    pos += snprintf(hex + pos, sizeof(hex) - pos, "%02x ", frame[i]);
  }
  ESP_LOGD(TAG, "TX class=0x%02x len=%d: %s", len > 1 ? frame[1] : 0, len, hex);
}

#ifdef USE_API
void WisotronicCustomComponent::send_raw_frame(std::string hex) {
  std::string cleaned;
  for (char c : hex) {
    if (!std::isspace(static_cast<unsigned char>(c))) {
      cleaned.push_back(c);
    }
  }
  if (cleaned.size() < 2 || (cleaned.size() % 2) != 0) {
    ESP_LOGW(TAG, "send_raw_frame: invalid hex length");
    return;
  }
  std::vector<uint8_t> frame;
  frame.reserve(cleaned.size() / 2);
  for (size_t i = 0; i + 2 <= cleaned.size(); i += 2) {
    frame.push_back(static_cast<uint8_t>(std::stoul(cleaned.substr(i, 2), nullptr, 16)));
  }
  ESP_LOGI(TAG, "send_raw_frame: %u bytes", static_cast<unsigned>(frame.size()));
  this->write_frame(frame.data(), static_cast<uint8_t>(frame.size()));
}
#endif

void WisotronicCustomComponent::dump_config() {
  LOG_SENSOR("", "Control Unit Temperature", this->control_unit_temperature_sensor_);
  LOG_SENSOR("", "Outdoor Temperature", this->outdoor_temperature_sensor_);
  LOG_SENSOR("", "Indoor Temperature", this->indoor_temperature_sensor_);
  LOG_SENSOR("", "Indoor Humidity", this->indoor_humidity_sensor_);
  LOG_SENSOR("", "Wind Speed", this->wind_speed_sensor_);
  LOG_SENSOR("", "Rain", this->rain_sensor_);
  LOG_SENSOR("", "Photo1 Brightness", this->photo1_brightness_sensor_);
  LOG_SENSOR("", "Photo2 Brightness", this->photo2_brightness_sensor_);
  LOG_SENSOR("", "Photo3 Brightness", this->photo3_brightness_sensor_);
  LOG_SENSOR("", "Twilight Brightness", this->twilight_brightness_sensor_);
  LOG_TEXT_SENSOR("", "Device Time", this->device_time_);
  LOG_COVER("", "Awning Cover", this->awning_cover_);
  LOG_COVER("", "Window Cover", this->window_cover_);
  LOG_COVER("", "Blind 1 Cover", this->blind1_cover_);
  LOG_COVER("", "Blind 2 Cover", this->blind2_cover_);
}

void WisotronicCustomComponent::stream_to_packet(uint8_t byte) {
  this->buffer_[this->p_buffer_++] = byte;
  if (this->p_buffer_ >= sizeof(this->buffer_)) {
    ESP_LOGD(TAG, "RX buffer overflow, resetting");
    this->p_buffer_ = 0;
    return;
  }

  if (this->p_buffer_ == 1 && this->buffer_[0] != 0x23) {
    this->dropped_unparsed_++;
    if (this->dropped_unparsed_ >= 100) {
      ESP_LOGD(TAG, "Dropped %u unparsed bytes (no 0x23 start)", this->dropped_unparsed_);
      this->dropped_unparsed_ = 0;
    }
    this->p_buffer_ = 0;
    return;
  }

  if (this->p_buffer_ < 9) {
    return;
  }

  uint8_t l = this->buffer_[8];
  uint8_t total_len;

  // Poll frames are 11 bytes fixed length: 23 00 <addr> 10 01 <dataset> 00 00 00 00 CS
  // Data frames use L + 10 where L is the payload length.
  if (this->buffer_[3] == 0x10 && this->buffer_[4] == 0x01 && l == 0) {
    total_len = 11;
  } else {
    total_len = l + 10;
  }

  if (total_len > sizeof(this->buffer_)) {
    this->p_buffer_ = 0;
    return;
  }

  if (this->p_buffer_ < total_len) {
    return;
  }

  uint8_t checksum = this->buffer_[total_len - 1];
  uint8_t sum = 0;
  for (int i = 0; i < total_len - 1; i++) {
    sum += this->buffer_[i];
  }

  if (sum != checksum) {
    ESP_LOGD(TAG, "Checksum mismatch: %d != %d", sum, checksum);
    // Resynchronize: search for next 0x23 start byte in remaining buffer
    int start = -1;
    for (int i = 1; i < this->p_buffer_; i++) {
      if (this->buffer_[i] == 0x23) {
        start = i;
        break;
      }
    }
    if (start < 0) {
      this->p_buffer_ = 0;
    } else {
      std::memmove(this->buffer_, this->buffer_ + start, this->p_buffer_ - start);
      this->p_buffer_ -= start;
    }
    return;
  }

  uint32_t now = millis();
  uint32_t gap = (this->last_frame_end_ms_ == 0) ? 0 : (now - this->last_frame_end_ms_);
  char hex[3 * 128 + 1];
  size_t pos = 0;
  for (uint8_t i = 0; i < total_len; i++) {
    pos += snprintf(hex + pos, sizeof(hex) - pos, "%02x ", this->buffer_[i]);
  }
  ESP_LOGD(TAG, "RX class=0x%02x len=%d gap=%ums: %s", this->buffer_[1], total_len, gap, hex);
  this->last_frame_end_ms_ = now;
  this->parse_wisotronic_packet(total_len);

  int remaining = this->p_buffer_ - total_len;
  if (remaining > 0) {
    std::memmove(this->buffer_, this->buffer_ + total_len, remaining);
  }
  this->p_buffer_ = remaining;
}

void WisotronicCustomComponent::parse_wisotronic_packet(uint8_t len) {
  uint8_t l = this->buffer_[8];
  if (l + 10 > len) {
    return;
  }
  uint8_t class_byte = this->buffer_[1];
  const uint8_t *payload = this->buffer_ + 9;
  uint8_t offset = 0;

  while (offset + 2 <= l) {
    uint8_t tag = payload[offset];
    uint8_t vlen = payload[offset + 1];
    if (offset + 2 + vlen > l) {
      break;
    }
    const uint8_t *val = payload + offset + 2;

    this->process_tlv(class_byte, tag, vlen, val);
    offset += 2 + vlen;
  }
}

void WisotronicCustomComponent::update_cover_state_(uint8_t idx, cover::Cover *cov, uint8_t block_type,
                                                    uint8_t sub_type, uint8_t raw_pos, int8_t raw_tilt, bool inverted,
                                                    bool has_tilt) {
  this->actual_[idx].block_type = block_type;
  this->actual_[idx].sub_type = sub_type;
  this->actual_[idx].position = raw_pos;
  this->actual_[idx].tilt = raw_tilt;

  cover::CoverOperation new_op = decode_cover_operation(sub_type, inverted);
  if (new_op == cover::COVER_OPERATION_IDLE) {
    // Keep idle setpoints aligned with bus reality so controlling one cover
    // in a batch frame doesn't re-trigger stale commands on other covers.
    this->setpoints_[idx].block_type = 0x28;
    this->setpoints_[idx].sub_type = 0x08;
    this->setpoints_[idx].position = raw_pos;
    this->setpoints_[idx].tilt = raw_tilt;
  }

  if (cov == nullptr) {
    return;
  }

  float new_pos = inverted ? (1.0f - raw_pos / 200.0f) : (raw_pos / 200.0f);
  new_pos = std::clamp(new_pos, 0.0f, 1.0f);
  float new_tilt = has_tilt ? (0.5f - raw_tilt / 160.0f) : cov->tilt;

  bool changed = !this->cover_published_[idx] || cov->position != new_pos || cov->current_operation != new_op ||
                 (has_tilt && cov->tilt != new_tilt);
  if (changed) {
    cov->position = new_pos;
    if (has_tilt) {
      cov->tilt = new_tilt;
    }
    cov->current_operation = new_op;
    cov->publish_state();
    this->cover_published_[idx] = true;
  }
}

void WisotronicCustomComponent::process_tlv(uint8_t class_byte, uint8_t tag, uint8_t vlen, const uint8_t *val) {
  if (class_byte == 0x00) {
    if (tag == 0x00 && vlen >= 1 && this->control_unit_temperature_sensor_ != nullptr) {
      this->control_unit_temperature_sensor_->publish_state(val[0] / 2.0f - 25.0f);
    }
    return;
  }

  if (class_byte != 0xfd) {
    return;
  }

  switch (tag) {
    case 0x00:  // awning block (len 6)
      if (vlen >= 6) {
        this->update_cover_state_(0, this->awning_cover_, val[0], val[1], val[2], static_cast<int8_t>(val[3]), true,
                                  false);
      }
      break;
    case 0x01:  // window block (len 6)
      if (vlen >= 6) {
        this->update_cover_state_(1, this->window_cover_, val[0], val[1], val[2], static_cast<int8_t>(val[3]), false,
                                  false);
      }
      break;
    case 0x02:  // blind block (len 6): block_type, sub_type, pos1, tilt1, pos2, tilt2
      if (vlen >= 6) {
        this->update_cover_state_(2, this->blind1_cover_, val[0], val[1], val[2], static_cast<int8_t>(val[3]), true,
                                  true);
        this->update_cover_state_(3, this->blind2_cover_, val[0], val[1], val[4], static_cast<int8_t>(val[5]), true,
                                  true);
      }
      break;
    case 0x03:  // wind speed (len 1)
      if (vlen >= 1) {
        this->last_wind_raw_ = val[0];
        if (this->wind_speed_sensor_ != nullptr) {
          this->wind_speed_sensor_->publish_state(val[0] / 5.0f);
        }
      }
      break;
    case 0x04:  // rain
      if (vlen >= 1 && this->rain_sensor_ != nullptr) {
        this->rain_sensor_->publish_state(static_cast<float>(val[0]));
      }
      break;
    case 0x05:  // indoor temperature
      if (vlen >= 1 && this->indoor_temperature_sensor_ != nullptr) {
        this->indoor_temperature_sensor_->publish_state(val[0] / 2.0f - 25.0f);
      }
      break;
    case 0x08:  // outdoor temperature
      if (vlen >= 1 && this->outdoor_temperature_sensor_ != nullptr) {
        this->outdoor_temperature_sensor_->publish_state(val[0] / 2.0f - 25.0f);
      }
      break;
    case 0x09:  // humidity
      if (vlen >= 1 && this->indoor_humidity_sensor_ != nullptr) {
        this->indoor_humidity_sensor_->publish_state(val[0] / 2.0f);
      }
      break;
    case 0x0a:  // photo1 brightness
      if (vlen >= 1 && this->photo1_brightness_sensor_ != nullptr) {
        this->photo1_brightness_sensor_->publish_state(val[0] / 2.0f * 1e3f);
      }
      break;
    case 0x0b:  // photo2 brightness
      if (vlen >= 1 && this->photo2_brightness_sensor_ != nullptr) {
        this->photo2_brightness_sensor_->publish_state(val[0] / 2.0f * 1e3f);
      }
      break;
    case 0x0c:  // photo3 brightness
      if (vlen >= 1 && this->photo3_brightness_sensor_ != nullptr) {
        this->photo3_brightness_sensor_->publish_state(val[0] / 2.0f * 1e3f);
      }
      break;
    case 0x0d:  // twilight brightness
      if (vlen >= 1 && this->twilight_brightness_sensor_ != nullptr) {
        this->twilight_brightness_sensor_->publish_state(val[0] * 2.0f);
      }
      break;
    case 0x11:  // timestamp (len 7): sec, min, hour|dst|ver, wday, day, month, year-2000
      if (vlen >= 7) {
        std::memcpy(this->last_timestamp_, val, 7);
        if (this->device_time_ != nullptr) {
          char buf[25];
          snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d", 2000 + val[6], val[5], val[4], val[2] & 0x3F,
                   val[1], val[0]);
          if (std::strncmp(buf, this->last_device_time_, sizeof(this->last_device_time_)) != 0) {
            std::strncpy(this->last_device_time_, buf, sizeof(this->last_device_time_) - 1);
            this->last_device_time_[sizeof(this->last_device_time_) - 1] = '\0';
            this->device_time_->publish_state(buf);
          }
        }
      }
      break;
    default:
      break;
  }
}

void WisotronicCustomComponent::send_batch_frame() {
  // Build 46-byte batch frame (class 0xfd, dataset 2, L=36)
  // Header: 23 fd ff 1c 10 01 00 02 24
  // TLVs: tag 0x00 (awning, 6), 0x01 (window, 6), 0x02 (blind1+2, 6), 0x03 (wind, 1), 0x11 (timestamp, 7)

  uint8_t frame[46]{};
  frame[0] = 0x23;  // magic
  frame[1] = 0xfd;  // class (covers)
  frame[2] = 0xff;  // direction (data)
  frame[3] = 0x1c;  // frame type (data)
  frame[4] = 0x10;  // data flag
  frame[5] = 0x01;  // dataset
  frame[6] = 0x00;  // dataset selector
  frame[7] = 0x02;  // dataset id (covers)
  frame[8] = 36;    // L = 36 bytes TLV payload

  uint8_t *payload = frame + 9;
  uint8_t offset = 0;

  // Tag 0x00: Awning (6 bytes)
  payload[offset++] = 0x00;
  payload[offset++] = 0x06;
  payload[offset++] = this->setpoints_[0].block_type;
  payload[offset++] = this->setpoints_[0].sub_type;
  payload[offset++] = this->setpoints_[0].position;
  payload[offset++] = static_cast<uint8_t>(this->setpoints_[0].tilt);
  payload[offset++] = 0x00;
  payload[offset++] = 0x00;

  // Tag 0x01: Window (6 bytes)
  payload[offset++] = 0x01;
  payload[offset++] = 0x06;
  payload[offset++] = this->setpoints_[1].block_type;
  payload[offset++] = this->setpoints_[1].sub_type;
  payload[offset++] = this->setpoints_[1].position;
  payload[offset++] = static_cast<uint8_t>(this->setpoints_[1].tilt);
  payload[offset++] = 0x00;
  payload[offset++] = 0x00;

  // Tag 0x02: Blind 1+2 (6 bytes) - pos1/tilt1 = blind1, pos2/tilt2 = blind2
  bool blind_moving = this->setpoints_[2].block_type != 0x28 || this->setpoints_[3].block_type != 0x28;
  uint8_t blind_sub_type =
      this->setpoints_[2].sub_type != 0x08 ? this->setpoints_[2].sub_type : this->setpoints_[3].sub_type;
  payload[offset++] = 0x02;
  payload[offset++] = 0x06;
  payload[offset++] = blind_moving ? 0x0a : 0x28;
  payload[offset++] = blind_sub_type;
  payload[offset++] = this->setpoints_[2].position;
  payload[offset++] = static_cast<uint8_t>(this->setpoints_[2].tilt);
  payload[offset++] = this->setpoints_[3].position;
  payload[offset++] = static_cast<uint8_t>(this->setpoints_[3].tilt);

  // Tag 0x03: Wind speed (1 byte) - echo last observed value to avoid false alarms
  payload[offset++] = 0x03;
  payload[offset++] = 0x01;
  payload[offset++] = this->last_wind_raw_;

  // Tag 0x11: Timestamp (7 bytes)
  payload[offset++] = 0x11;
  payload[offset++] = 0x07;
  std::memcpy(payload + offset, this->last_timestamp_, 7);
  offset += 7;

  // Calculate checksum
  uint8_t checksum = 0;
  for (int i = 0; i < 45; i++) {
    checksum += frame[i];
  }
  frame[45] = checksum;

  this->write_frame(frame, 46);
  ESP_LOGD(TAG, "Sent batch control frame");
}

cover::CoverTraits WisotronicCover::get_traits() {
  auto traits = cover::CoverTraits();
  traits.set_is_assumed_state(false);
  traits.set_supports_position(true);
  traits.set_supports_tilt(this->tag_ == 2 || this->tag_ == 3);
  return traits;
}

void WisotronicCover::control(const cover::CoverCall &call) {
  if (this->parent_ == nullptr || this->tag_ >= 4) {
    return;
  }

  ESP_LOGD(TAG, "control() called for tag=0x%02x, position=%.2f, tilt=%.2f, stop=%d", this->tag_,
           call.get_position().value_or(-1.0f), call.get_tilt().value_or(-1.0f), call.get_stop());

  auto &sp = this->parent_->setpoints_[this->tag_];
  const auto &act = this->parent_->actual_[this->tag_];
  bool inverted = (this->tag_ != 1);  // window (tag 1) is non-inverted; awning & blinds are inverted

  if (call.get_stop()) {
    sp.block_type = 0x28;
    sp.sub_type = 0x08;
    sp.position = act.position;
    sp.tilt = act.tilt;
  } else {
    if (call.get_position().has_value()) {
      float target = std::clamp(call.get_position().value(), 0.0f, 1.0f);
      float scaled = inverted ? (1.0f - target) * 200.0f : target * 200.0f;
      sp.position = static_cast<uint8_t>(std::lround(scaled));
      sp.block_type = 0x0a;
      if (target >= 1.0f) {
        sp.sub_type = inverted ? 0x09 : 0x01;
      } else if (target <= 0.0f) {
        sp.sub_type = inverted ? 0x01 : 0x09;
      } else {
        sp.sub_type = 0x02;
      }
    }
    if (call.get_tilt().has_value()) {
      float target_tilt = std::clamp(call.get_tilt().value(), 0.0f, 1.0f);
      // Inverse of RX formula: tilt = 0.5f - raw / 160.0f  =>  raw = (0.5f - tilt) * 160.0f
      sp.tilt = static_cast<int8_t>(std::lround((0.5f - target_tilt) * 160.0f));
      if (!call.get_position().has_value()) {
        sp.block_type = 0x28;
        sp.sub_type = 0x08;
      }
    }
  }

  this->parent_->send_batch_frame();
}

}  // namespace wisotronic
}  // namespace esphome

#pragma once

#include "esphome/components/cover/cover.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#ifdef USE_API
#include "esphome/components/api/custom_api_device.h"
#endif

#include <cstdint>

namespace esphome {
namespace wisotronic {

// Macro to define sensors
#define WISOTRONIC_SENSOR(name, value_type) \
 protected: \
  sensor::Sensor *name##_{nullptr}; \
\
 public: \
  void set_##name(sensor::Sensor *name) { this->name##_ = name; }

// Macro to define text sensors
#define WISOTRONIC_TEXT_SENSOR(name) \
 protected: \
  text_sensor::TextSensor *name##_{nullptr}; \
\
 public: \
  void set_##name(text_sensor::TextSensor *name) { this->name##_ = name; }

// Macro to define covers
#define WISOTRONIC_COVER(name) \
 protected: \
  cover::Cover *name##_{nullptr}; \
\
 public: \
  void set_##name(cover::Cover *name) { this->name##_ = name; }

class WisotronicCustomComponent : public uart::UARTDevice,
                                  public Component
#ifdef USE_API
    ,
                                  public api::CustomAPIDevice
#endif
{
 public:
  WisotronicCustomComponent() = default;
  explicit WisotronicCustomComponent(uart::UARTComponent *parent);

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  // --------------------------------------------------------------------------
  // Sensors
  // --------------------------------------------------------------------------
  WISOTRONIC_SENSOR(control_unit_temperature_sensor, float)
  WISOTRONIC_SENSOR(outdoor_temperature_sensor, float)
  WISOTRONIC_SENSOR(indoor_temperature_sensor, float)
  WISOTRONIC_SENSOR(indoor_humidity_sensor, float)
  WISOTRONIC_SENSOR(wind_speed_sensor, float)
  WISOTRONIC_SENSOR(rain_sensor, float)
  WISOTRONIC_SENSOR(photo1_brightness_sensor, float)
  WISOTRONIC_SENSOR(photo2_brightness_sensor, float)
  WISOTRONIC_SENSOR(photo3_brightness_sensor, float)
  WISOTRONIC_SENSOR(twilight_brightness_sensor, float)

  // --------------------------------------------------------------------------
  // Text Sensors
  // --------------------------------------------------------------------------
  WISOTRONIC_TEXT_SENSOR(device_time)

  // --------------------------------------------------------------------------
  // Covers
  // --------------------------------------------------------------------------
  WISOTRONIC_COVER(awning_cover)
  WISOTRONIC_COVER(window_cover)
  WISOTRONIC_COVER(blind1_cover)
  WISOTRONIC_COVER(blind2_cover)

  void set_debug_enabled(bool debug) { this->debug_enabled_ = debug; }

  // TX: send a raw frame or batch cover frame over UART
  void write_frame(const uint8_t *frame, uint8_t len);
  void send_batch_frame();
#ifdef USE_API
  // Service: send a raw hex-encoded frame (spaces allowed)
  void send_raw_frame(std::string hex);
#endif

  // Cover state tracking (index: awning=0, window=1, blind1=2, blind2=3)
  struct CoverState {
    uint8_t block_type{0x28};  // 0x28=stopped, 0x0a/0x32=moving
    uint8_t sub_type{0x08};    // 0x08=stopped/upper-limit
    uint8_t position{0};       // raw 0..200
    int8_t tilt{0};            // raw -80..80
  };
  CoverState setpoints_[4] = {};
  CoverState actual_[4] = {};

 protected:
  void stream_to_packet(uint8_t byte);
  void parse_wisotronic_packet(uint8_t len);
  void process_tlv(uint8_t class_byte, uint8_t tag, uint8_t vlen, const uint8_t *val);
  void update_cover_state_(uint8_t idx, cover::Cover *cov, uint8_t block_type, uint8_t sub_type, uint8_t raw_pos,
                           int8_t raw_tilt, bool inverted, bool has_tilt);

  uint8_t buffer_[128]{};
  uint8_t p_buffer_{0};
  bool debug_enabled_{false};
  bool has_rx_{false};
  uint32_t last_rx_ms_{0};
  uint32_t last_frame_end_ms_{0};
  uint32_t dropped_unparsed_{0};
  bool cover_published_[4]{false, false, false, false};
  uint8_t last_wind_raw_{0};
  uint8_t last_timestamp_[7]{};
  char last_device_time_[25]{};
};

class WisotronicCover : public cover::Cover {
 public:
  void set_parent(WisotronicCustomComponent *parent) { this->parent_ = parent; }
  void set_cover_tag(uint8_t tag) { this->tag_ = tag; }
  cover::CoverTraits get_traits() override;

 protected:
  void control(const cover::CoverCall &call) override;

  WisotronicCustomComponent *parent_{nullptr};
  uint8_t tag_{0x00};
};

}  // namespace wisotronic
}  // namespace esphome

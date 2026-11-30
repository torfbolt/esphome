// Covers the Wisotronic component: TLV framing, checksum validation, tag-driven payload routing, sensor/cover
// handling, and batch TX control frame generation.

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "esphome/components/uart/uart_component.h"
#include "esphome/components/wisotronic/wisotronic.h"
#include "esphome/core/application.h"

namespace esphome::wisotronic::testing {

namespace {

// A UART stand-in that hands the component bytes queued in rx and captures tx writes.
class FakeUART : public uart::UARTComponent {
 public:
  void write_array(const uint8_t *data, size_t len) override { this->tx.insert(this->tx.end(), data, data + len); }
  bool peek_byte(uint8_t *data) override {
    if (this->rx.empty())
      return false;
    *data = this->rx.front();
    return true;
  }
  bool read_array(uint8_t *data, size_t len) override {
    if (this->rx.size() < len)
      return false;
    std::copy(this->rx.begin(), this->rx.begin() + len, data);
    this->rx.erase(this->rx.begin(), this->rx.begin() + len);
    return true;
  }
  size_t available() override { return this->rx.size(); }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }
  void check_logger_conflict() override {}
#if defined(USE_ESP8266) || defined(USE_ESP32)
  void load_settings(bool dump_config) override {}
#endif
  std::vector<uint8_t> rx;
  std::vector<uint8_t> tx;
};

// Probe subclass that exposes the protected stream_to_packet for direct feeding.
class WisotronicProbe : public WisotronicCustomComponent {
 public:
  explicit WisotronicProbe(FakeUART *uart) : WisotronicCustomComponent(uart) {}
  void feed(const std::vector<uint8_t> &bytes) {
    for (uint8_t b : bytes)
      this->stream_to_packet(b);
  }
};

// Frame and TLV builders following the observed wire format:
//   0x23 <class> 0xff 0x1c 0x10 0x01 0x00 <dataset> <L> <payload> <checksum>
// Checksum is the additive sum (low byte) of every byte before the checksum itself.
inline std::vector<uint8_t> build_frame(uint8_t class_byte, const std::vector<uint8_t> &payload,
                                        uint8_t dataset = 0x01) {
  std::vector<uint8_t> frame;
  frame.push_back(0x23);
  frame.push_back(class_byte);
  frame.push_back(0xff);
  frame.push_back(0x1c);
  frame.push_back(0x10);
  frame.push_back(0x01);
  frame.push_back(0x00);
  frame.push_back(dataset);
  frame.push_back(static_cast<uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());
  uint8_t checksum = 0;
  for (uint8_t b : frame)
    checksum += b;
  frame.push_back(checksum);
  return frame;
}

inline std::vector<uint8_t> tlv(uint8_t tag, const std::vector<uint8_t> &val) {
  std::vector<uint8_t> out;
  out.push_back(tag);
  out.push_back(static_cast<uint8_t>(val.size()));
  out.insert(out.end(), val.begin(), val.end());
  return out;
}

inline std::vector<uint8_t> tlv(uint8_t tag, uint8_t v) { return tlv(tag, std::vector<uint8_t>{v}); }

inline uint8_t calc_checksum(const std::vector<uint8_t> &frame) {
  uint8_t sum = 0;
  for (size_t i = 0; i + 1 < frame.size(); i++)
    sum += frame[i];
  return sum;
}

// Expected sensor states, matching the formulas in wisotronic.cpp.
constexpr float expected_control_unit_temp(float raw) { return raw / 2.0f - 25.0f; }
constexpr float expected_outdoor_temp(float raw) { return raw / 2.0f - 25.0f; }
constexpr float expected_indoor_temp(float raw) { return raw / 2.0f - 25.0f; }
constexpr float expected_humidity(float raw) { return raw / 2.0f; }
constexpr float expected_wind_speed(float raw) { return raw / 5.0f; }
constexpr float expected_rain(float raw) { return static_cast<float>(raw); }
constexpr float expected_photo1(float raw) { return raw / 2.0f * 1e3f; }
constexpr float expected_photo2(float raw) { return raw / 2.0f * 1e3f; }
constexpr float expected_photo3(float raw) { return raw / 2.0f * 1e3f; }
constexpr float expected_twilight(float raw) { return raw * 2.0f; }

constexpr float expected_cover_position_awning(float raw) { return 1.0f - raw / 200.0f; }
constexpr float expected_cover_position_window(float raw) { return raw / 200.0f; }
constexpr float expected_cover_position_blind(float raw) { return 1.0f - raw / 200.0f; }
constexpr float expected_cover_tilt_blind(int8_t raw) { return 0.5f - static_cast<int8_t>(raw) / 160.0f; }

}  // namespace

TEST(WisotronicTest, ControlUnitTemperature) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor cu_temp;
  probe.set_control_unit_temperature_sensor(&cu_temp);
  probe.setup();

  probe.feed(build_frame(0x00, tlv(0x00, 0x7E)));

  EXPECT_FLOAT_EQ(cu_temp.state, expected_control_unit_temp(0x7E));
}

TEST(WisotronicTest, OutdoorTemperature) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor out_temp;
  probe.set_outdoor_temperature_sensor(&out_temp);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x08, 0x32), 0x03));

  EXPECT_FLOAT_EQ(out_temp.state, expected_outdoor_temp(0x32));
}

TEST(WisotronicTest, IndoorTemperature) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor in_temp;
  probe.set_indoor_temperature_sensor(&in_temp);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x05, 0x64), 0x03));

  EXPECT_FLOAT_EQ(in_temp.state, expected_indoor_temp(0x64));
}

TEST(WisotronicTest, Humidity) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor humidity_sensor;
  probe.set_indoor_humidity_sensor(&humidity_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x09, 0x64), 0x03));

  EXPECT_FLOAT_EQ(humidity_sensor.state, expected_humidity(0x64));
}

TEST(WisotronicTest, WindSpeed) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor wind_speed_sensor;
  probe.set_wind_speed_sensor(&wind_speed_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x03, 0x11), 0x02));

  EXPECT_FLOAT_EQ(wind_speed_sensor.state, expected_wind_speed(0x11));
}

TEST(WisotronicTest, Rain) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor rain_sensor;
  probe.set_rain_sensor(&rain_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x04, 0x19), 0x03));

  EXPECT_FLOAT_EQ(rain_sensor.state, expected_rain(0x19));
}

TEST(WisotronicTest, Photo1Brightness) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor photo1_sensor;
  probe.set_photo1_brightness_sensor(&photo1_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x0a, 0xc8), 0x03));

  EXPECT_FLOAT_EQ(photo1_sensor.state, expected_photo1(0xc8));
}

TEST(WisotronicTest, Photo2Brightness) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor photo2_sensor;
  probe.set_photo2_brightness_sensor(&photo2_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x0b, 0x12), 0x03));

  EXPECT_FLOAT_EQ(photo2_sensor.state, expected_photo2(0x12));
}

TEST(WisotronicTest, Photo3Brightness) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor photo3_sensor;
  probe.set_photo3_brightness_sensor(&photo3_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x0c, 0xf0), 0x03));

  EXPECT_FLOAT_EQ(photo3_sensor.state, expected_photo3(0xf0));
}

TEST(WisotronicTest, TwilightBrightness) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor twilight_sensor;
  probe.set_twilight_brightness_sensor(&twilight_sensor);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x0d, 0x1f), 0x03));

  EXPECT_FLOAT_EQ(twilight_sensor.state, expected_twilight(0x1f));
}

TEST(WisotronicTest, DeviceTime) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  text_sensor::TextSensor device_time;
  probe.set_device_time(&device_time);
  probe.setup();

  // sec=10, min=22, hour=15 | version_bit(0x40) -> 0x4F, wday=4, day=19, month=11, year-2000=26
  probe.feed(build_frame(0xfd, tlv(0x11, {10, 22, 0x4F, 4, 19, 11, 26}), 0x02));

  EXPECT_EQ(device_time.state, "2026-11-19T15:22:10");
}

TEST(WisotronicTest, AwningCover) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  // tag 0x00, len 6: block_type=0x28, sub_type=0x08, pos=0x64 (100), tilt=0, pos2=0, tilt2=0
  probe.feed(build_frame(0xfd, tlv(0x00, {0x28, 0x08, 0x64, 0x00, 0x00, 0x00}), 0x02));

  EXPECT_FLOAT_EQ(awning.position, expected_cover_position_awning(0x64));
  EXPECT_EQ(awning.current_operation, cover::COVER_OPERATION_IDLE);
  EXPECT_FALSE(awning.get_traits().get_supports_tilt());
}

TEST(WisotronicTest, WindowCover) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover window;
  window.set_parent(&probe);
  window.set_cover_tag(1);
  probe.set_window_cover(&window);
  probe.setup();

  // tag 0x01, len 6: block_type=0x32, sub_type=0x02 (moving toward 200 = opening), pos=0x64
  probe.feed(build_frame(0xfd, tlv(0x01, {0x32, 0x02, 0x64, 0x00, 0xC8, 0x00}), 0x02));

  EXPECT_FLOAT_EQ(window.position, expected_cover_position_window(0x64));
  EXPECT_EQ(window.current_operation, cover::COVER_OPERATION_OPENING);
  EXPECT_FALSE(window.get_traits().get_supports_tilt());
}

TEST(WisotronicTest, Blind1AndBlind2Covers) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover blind1;
  WisotronicCover blind2;
  blind1.set_parent(&probe);
  blind1.set_cover_tag(2);
  blind2.set_parent(&probe);
  blind2.set_cover_tag(3);
  probe.set_blind1_cover(&blind1);
  probe.set_blind2_cover(&blind2);
  probe.setup();

  // tag 0x02, len 6: block_type=0x32, sub_type=0x02 (closing), pos1=0x64, tilt1=0x00, pos2=0xC8, tilt2=0xB0 (-80)
  probe.feed(build_frame(0xfd, tlv(0x02, {0x32, 0x02, 0x64, 0x00, 0xC8, 0xB0}), 0x02));

  EXPECT_FLOAT_EQ(blind1.position, expected_cover_position_blind(0x64));
  EXPECT_FLOAT_EQ(blind1.tilt, expected_cover_tilt_blind(0));
  EXPECT_EQ(blind1.current_operation, cover::COVER_OPERATION_CLOSING);
  EXPECT_TRUE(blind1.get_traits().get_supports_tilt());

  EXPECT_FLOAT_EQ(blind2.position, expected_cover_position_blind(0xC8));
  EXPECT_FLOAT_EQ(blind2.tilt, expected_cover_tilt_blind(static_cast<int8_t>(0xB0)));
  EXPECT_EQ(blind2.current_operation, cover::COVER_OPERATION_CLOSING);
  EXPECT_TRUE(blind2.get_traits().get_supports_tilt());
}

TEST(WisotronicTest, CoverSkipsRedundantPublishWhenUnchanged) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  int publish_count = 0;
  awning.add_on_state_callback([&publish_count]() { publish_count++; });

  auto frame = build_frame(0xfd, tlv(0x00, {0x28, 0x08, 0x64, 0x00, 0x00, 0x00}), 0x02);
  probe.feed(frame);
  probe.feed(frame);

  EXPECT_EQ(publish_count, 1);
}

TEST(WisotronicTest, BadChecksumDropsFrameAndResynchronizes) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor cu_temp;
  probe.set_control_unit_temperature_sensor(&cu_temp);
  probe.setup();

  std::vector<uint8_t> bad_frame = build_frame(0x00, tlv(0x00, 0x7E));
  bad_frame.back() = (bad_frame.back() + 1) & 0xFF;
  probe.feed(bad_frame);
  EXPECT_TRUE(std::isnan(cu_temp.state));

  // Feed leading garbage followed by a valid frame; parser must resync on 0x23.
  probe.feed({0x01, 0x02, 0x03});
  probe.feed(build_frame(0x00, tlv(0x00, 0x7E)));
  EXPECT_FLOAT_EQ(cu_temp.state, expected_control_unit_temp(0x7E));
}

TEST(WisotronicTest, MultipleTagsInOneFrame) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor in_temp;
  probe.set_indoor_temperature_sensor(&in_temp);
  sensor::Sensor rain_sensor;
  probe.set_rain_sensor(&rain_sensor);
  probe.setup();

  std::vector<uint8_t> payload;
  std::vector<uint8_t> temp_tlv = tlv(0x05, 0x64);
  std::vector<uint8_t> rain_tlv = tlv(0x04, 0x19);
  payload.insert(payload.end(), temp_tlv.begin(), temp_tlv.end());
  payload.insert(payload.end(), rain_tlv.begin(), rain_tlv.end());

  probe.feed(build_frame(0xfd, payload, 0x03));

  EXPECT_FLOAT_EQ(in_temp.state, expected_indoor_temp(0x64));
  EXPECT_FLOAT_EQ(rain_sensor.state, expected_rain(0x19));
}

TEST(WisotronicTest, EmptyPayloadFrameIsIgnored) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  probe.setup();

  probe.feed(build_frame(0xfd, {}));

  SUCCEED();
}

TEST(WisotronicTest, PollFrameIsAcceptedWithoutChecksumMismatch) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  probe.setup();

  // Poll frame: 23 00 <addr> 10 01 <dataset> 00 00 00 00 CS (11 bytes total)
  std::vector<uint8_t> poll_frame = {0x23, 0x00, 0x00, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00};
  uint8_t checksum = 0;
  for (uint8_t b : poll_frame)
    checksum += b;
  poll_frame.push_back(checksum);

  probe.feed(poll_frame);

  SUCCEED();
}

// --------------------------------------------------------------------------
// Cover control (TX) tests
// --------------------------------------------------------------------------

TEST(WisotronicTest, AwningCoverCloseTransmitsBatchFrame) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  cover::CoverCall call = awning.make_call();
  call.set_position(0.0f);  // fully closed -> raw position 200
  call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[0], 0x23);
  EXPECT_EQ(uart.tx[1], 0xfd);
  EXPECT_EQ(uart.tx[8], 36);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));

  // Tag 0x00 (awning): offset 9..16
  EXPECT_EQ(uart.tx[9], 0x00);
  EXPECT_EQ(uart.tx[10], 0x06);
  EXPECT_EQ(uart.tx[11], 0x0a);  // moving
  EXPECT_EQ(uart.tx[12], 0x01);  // close
  EXPECT_EQ(uart.tx[13], 200);   // closed raw position
  EXPECT_EQ(uart.tx[14], 0x00);
  EXPECT_EQ(uart.tx[15], 0x00);
  EXPECT_EQ(uart.tx[16], 0x00);

  // Tag 0x01 (window, idle): offset 17..24
  EXPECT_EQ(uart.tx[17], 0x01);
  EXPECT_EQ(uart.tx[18], 0x06);
  EXPECT_EQ(uart.tx[19], 0x28);
  EXPECT_EQ(uart.tx[20], 0x08);

  // Tag 0x02 (blinds, idle): offset 25..32
  EXPECT_EQ(uart.tx[25], 0x02);
  EXPECT_EQ(uart.tx[26], 0x06);
  EXPECT_EQ(uart.tx[27], 0x28);
  EXPECT_EQ(uart.tx[28], 0x08);

  // Tag 0x03 (wind) & Tag 0x11 (timestamp)
  EXPECT_EQ(uart.tx[33], 0x03);
  EXPECT_EQ(uart.tx[34], 0x01);
  EXPECT_EQ(uart.tx[36], 0x11);
  EXPECT_EQ(uart.tx[37], 0x07);
}

TEST(WisotronicTest, AwningCoverOpenAndIntermediate) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  cover::CoverCall open_call = awning.make_call();
  open_call.set_position(1.0f);  // fully open -> raw position 0
  open_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[11], 0x0a);
  EXPECT_EQ(uart.tx[12], 0x09);
  EXPECT_EQ(uart.tx[13], 0);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));

  uart.tx.clear();
  cover::CoverCall mid_call = awning.make_call();
  mid_call.set_position(0.25f);  // 25% open -> raw position 150
  mid_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[11], 0x0a);
  EXPECT_EQ(uart.tx[12], 0x02);
  EXPECT_EQ(uart.tx[13], 150);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));
}

TEST(WisotronicTest, WindowCoverOpenAndClose) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover window;
  window.set_parent(&probe);
  window.set_cover_tag(1);
  probe.set_window_cover(&window);
  probe.setup();

  cover::CoverCall open_call = window.make_call();
  open_call.set_position(1.0f);  // window open -> raw position 200
  open_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[19], 0x0a);
  EXPECT_EQ(uart.tx[20], 0x01);
  EXPECT_EQ(uart.tx[21], 200);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));

  uart.tx.clear();
  cover::CoverCall close_call = window.make_call();
  close_call.set_position(0.0f);  // window closed -> raw position 0
  close_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[19], 0x0a);
  EXPECT_EQ(uart.tx[20], 0x09);
  EXPECT_EQ(uart.tx[21], 0);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));
}

TEST(WisotronicTest, BlindCoverPositionAndTilt) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover blind1;
  WisotronicCover blind2;
  blind1.set_parent(&probe);
  blind1.set_cover_tag(2);
  blind2.set_parent(&probe);
  blind2.set_cover_tag(3);
  probe.set_blind1_cover(&blind1);
  probe.set_blind2_cover(&blind2);
  probe.setup();

  cover::CoverCall close_call = blind1.make_call();
  close_call.set_position(0.0f);
  close_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[27], 0x0a);
  EXPECT_EQ(uart.tx[28], 0x01);
  EXPECT_EQ(uart.tx[29], 200);  // blind1 pos
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));

  uart.tx.clear();
  cover::CoverCall tilt_call = blind2.make_call();
  tilt_call.set_tilt(1.0f);  // tilt 1.0 -> raw -80 (0xB0)
  tilt_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[27], 0x0a);  // blind1 still moving (target preserved)
  EXPECT_EQ(uart.tx[28], 0x01);
  EXPECT_EQ(uart.tx[32], static_cast<uint8_t>(static_cast<int8_t>(-80)));  // blind2 tilt
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));
}

TEST(WisotronicTest, CoverStopUsesActualPosition) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  probe.feed(build_frame(0xfd, tlv(0x00, {0x32, 0x02, 0x50, 0x00, 0xC8, 0x00}), 0x02));

  cover::CoverCall stop_call = awning.make_call();
  stop_call.set_stop(true);
  stop_call.perform();

  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[11], 0x28);
  EXPECT_EQ(uart.tx[12], 0x08);
  EXPECT_EQ(uart.tx[13], 0x50);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));
}

TEST(WisotronicTest, WriteFrameDrainsRxBeforeSending) {
  FakeUART uart;
  WisotronicProbe probe(&uart);
  sensor::Sensor cu_temp;
  probe.set_control_unit_temperature_sensor(&cu_temp);
  WisotronicCover awning;
  awning.set_parent(&probe);
  awning.set_cover_tag(0);
  probe.set_awning_cover(&awning);
  probe.setup();

  uart.rx = build_frame(0x00, tlv(0x00, 0x7E));

  cover::CoverCall call = awning.make_call();
  call.set_position(1.0f);
  call.perform();

  EXPECT_TRUE(uart.rx.empty());
  EXPECT_FLOAT_EQ(cu_temp.state, expected_control_unit_temp(0x7E));
  ASSERT_EQ(uart.tx.size(), 46u);
  EXPECT_EQ(uart.tx[45], calc_checksum(uart.tx));
}

}  // namespace esphome::wisotronic::testing

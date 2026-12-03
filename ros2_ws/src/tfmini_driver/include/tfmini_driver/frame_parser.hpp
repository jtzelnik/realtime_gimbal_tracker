// Byte-stream parser for the Benewake TFmini Plus serial output. No ROS in here, so it can
// be unit-tested on its own (test/test_frame_parser.cpp).
//
// In UART mode the sensor sends one 9-byte frame per measurement (100 per second by
// default), back to back, with nothing marking where one frame ends and the next begins
// other than the two header bytes:
//
//   byte 0-1  0x59 0x59   header
//   byte 2-3  distance    little-endian (low byte first); centimetres by default
//   byte 4-5  strength    little-endian; signal strength of the return
//   byte 6-7  temperature little-endian; chip temperature, degC = raw / 8 - 256
//   byte 8    checksum    low 8 bits of the sum of bytes 0-7
//
// The sensor itself sets distance to 0 when strength < 100 or == 65535 (its "unreliable"
// cases, per the datasheet). The parser doesn't judge readings; the node does.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace tfmini_driver {

struct Frame {
  uint16_t distance;         // raw units (cm unless the sensor was reconfigured to mm)
  uint16_t strength;
  uint16_t temperature_raw;  // degC = temperature_raw / 8.0 - 256
};

class FrameParser {
public:
  static constexpr std::size_t kFrameSize = 9;
  static constexpr uint8_t kHeader = 0x59;

  // Feed one received byte. Returns the measurement when this byte completes a valid frame,
  // nothing otherwise. Bytes that aren't part of a valid frame (starting mid-frame, line
  // noise, wrong baud rate) are skipped, and the parser locks back on at the next header.
  std::optional<Frame> push(uint8_t byte) {
    if (count_ < 2) {  // still looking for the two 0x59 header bytes
      if (byte == kHeader) {
        buf_[count_++] = byte;
      } else {
        count_ = 0;
      }
      return std::nullopt;
    }
    buf_[count_++] = byte;
    if (count_ < kFrameSize) {
      return std::nullopt;
    }
    count_ = 0;
    uint8_t sum = 0;
    for (std::size_t i = 0; i + 1 < kFrameSize; ++i) {
      sum = static_cast<uint8_t>(sum + buf_[i]);
    }
    if (sum != buf_[kFrameSize - 1]) {
      ++checksum_errors_;
      // The 0x59 0x59 we locked onto was probably data, and the real header may be inside
      // these 9 bytes. Re-scan bytes 1..8. (8 bytes can never complete a 9-byte frame, so
      // nothing is lost by ignoring what these pushes return.)
      const auto rest = buf_;
      for (std::size_t i = 1; i < kFrameSize; ++i) {
        push(rest[i]);
      }
      return std::nullopt;
    }
    return Frame{le16(2), le16(4), le16(6)};
  }

  // Frames whose checksum didn't match. A steadily rising count usually means the wrong
  // baud rate or a noisy wire.
  uint64_t checksum_errors() const { return checksum_errors_; }

private:
  uint16_t le16(std::size_t i) const {
    return static_cast<uint16_t>(buf_[i] | (buf_[i + 1] << 8));
  }

  std::array<uint8_t, kFrameSize> buf_{};
  std::size_t count_ = 0;
  uint64_t checksum_errors_ = 0;
};

}  // namespace tfmini_driver

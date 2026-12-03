// Parser tests, no hardware needed. Run by `colcon test --packages-select tfmini_driver`,
// or directly: ./build/tfmini_driver/test_frame_parser

#include "tfmini_driver/frame_parser.hpp"

#include <cstdlib>
#include <iostream>
#include <vector>

using tfmini_driver::Frame;
using tfmini_driver::FrameParser;

namespace {

int failures = 0;

void check(bool ok, const char *what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << "\n";
    ++failures;
  }
}

std::vector<Frame> feed(FrameParser &p, const std::vector<uint8_t> &bytes) {
  std::vector<Frame> out;
  for (uint8_t b : bytes) {
    if (auto f = p.push(b)) out.push_back(*f);
  }
  return out;
}

std::vector<uint8_t> make_frame(uint16_t dist, uint16_t strength, uint16_t temp) {
  std::vector<uint8_t> f = {0x59, 0x59,
                            uint8_t(dist & 0xFF), uint8_t(dist >> 8),
                            uint8_t(strength & 0xFF), uint8_t(strength >> 8),
                            uint8_t(temp & 0xFF), uint8_t(temp >> 8)};
  uint8_t sum = 0;
  for (uint8_t b : f) sum = uint8_t(sum + b);
  f.push_back(sum);
  return f;
}

std::vector<uint8_t> concat(std::vector<std::vector<uint8_t>> parts) {
  std::vector<uint8_t> out;
  for (auto &p : parts) out.insert(out.end(), p.begin(), p.end());
  return out;
}

}  // namespace

int main() {
  {  // the worked example from Benewake's TFmini Plus manual: 169 cm, strength 15887, 44 degC
    FrameParser p;
    auto f = feed(p, {0x59, 0x59, 0xA9, 0x00, 0x0F, 0x3E, 0x60, 0x09, 0x11});
    check(f.size() == 1, "manual example parses");
    check(f.size() == 1 && f[0].distance == 169, "manual example distance");
    check(f.size() == 1 && f[0].strength == 15887, "manual example strength");
    check(f.size() == 1 && f[0].temperature_raw / 8.0 - 256 == 44.0, "manual example temp");
  }
  {  // started listening mid-frame: garbage first, then frames back to back
    FrameParser p;
    auto f = feed(p, concat({{0x00, 0x3E, 0x59, 0x09}, make_frame(100, 500, 2400),
                             make_frame(101, 501, 2400)}));
    check(f.size() == 2 && f[0].distance == 100 && f[1].distance == 101, "resync after garbage");
  }
  {  // a corrupted frame is rejected and counted, the next one still parses
    FrameParser p;
    auto bad = make_frame(200, 500, 2400);
    bad[3] ^= 0x01;
    auto f = feed(p, concat({bad, make_frame(201, 500, 2400)}));
    check(f.size() == 1 && f[0].distance == 201, "frame after a bad checksum");
    check(p.checksum_errors() == 1, "checksum error counted");
  }
  {  // a false header (data bytes 0x59 0x59) right before a real frame
    FrameParser p;
    auto f = feed(p, concat({{0x59, 0x59, 0x01}, make_frame(300, 500, 2400)}));
    check(f.size() == 1 && f[0].distance == 300, "real frame found inside a false start");
  }
  {  // 0x59 0x59 inside the data (distance 0x5959) doesn't confuse an aligned stream
    FrameParser p;
    auto f = feed(p, concat({make_frame(0x5959, 0x5959, 2400), make_frame(7, 500, 2400)}));
    check(f.size() == 2 && f[0].distance == 0x5959 && f[1].distance == 7, "0x59 in payload");
  }
  if (failures == 0) {
    std::cout << "frame parser tests passed\n";
    return EXIT_SUCCESS;
  }
  return EXIT_FAILURE;
}

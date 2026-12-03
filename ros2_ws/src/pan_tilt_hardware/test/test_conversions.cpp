#include "pan_tilt_hardware/conversions.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  using namespace pan_tilt_hardware;
  assert(radians_to_ticks(0.0, 2047, 1) == 2047);
  for (int sign : {-1, 1}) {
    for (int tick : {1847, 2047, 2247}) {
      const double q = ticks_to_radians(tick, 2047, sign);
      assert(radians_to_ticks(q, 2047, sign) == tick);
    }
  }
  std::cout << "conversion tests passed\n";
}

#pragma once

#include <cstdint>

struct WheelState {
  int32_t count;
  float speed_rps;
  float power;  // the last one set
};

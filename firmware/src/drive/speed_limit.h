#pragma once

#include <algorithm>
#include <cmath>

// At most 1: brings the faster wheel down to max_rps. Scaling both wheels by it
// keeps a turn's curvature.
inline float limit_scale(float first_rps, float second_rps, float max_rps) {
  const float fastest_rps =
      std::max(std::fabs(first_rps), std::fabs(second_rps));
  return fastest_rps > max_rps ? max_rps / fastest_rps : 1.0f;
}

#pragma once

#include <cmath>

namespace amphibious {
inline bool parkingAllowed(bool configured, bool contact, bool driving, bool armed,
                           double state_age) {
  return configured && contact && !driving && !armed && std::isfinite(state_age) &&
         state_age >= 0.0 && state_age < 2.0;
}
}

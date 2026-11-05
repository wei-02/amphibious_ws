#include <amphibious_description/parking_policy.h>
#include <cassert>
#include <limits>

int main() {
  using amphibious::parkingAllowed;
  assert(parkingAllowed(true, true, false, false, 0.1));
  assert(!parkingAllowed(false, true, false, false, 0.1));
  assert(!parkingAllowed(true, false, false, false, 0.1));
  assert(!parkingAllowed(true, true, true, false, 0.1));
  assert(!parkingAllowed(true, true, false, true, 0.1));
  assert(!parkingAllowed(true, true, false, false, -1));
  assert(!parkingAllowed(true, true, false, false, 2.0));
  assert(!parkingAllowed(true, true, false, false, std::numeric_limits<double>::quiet_NaN()));
}

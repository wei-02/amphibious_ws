#pragma once

#include <array>
#include <cmath>

namespace fast_planner {

inline double groundSearchMargin(double requested_margin, double distance_from_start) {
  return distance_from_start <= .3 ? 0.0 : requested_margin;
}

template <typename Occupied>
bool groundColumnBlocked(double position_x, double position_y,
                         const std::array<double, 3>& origin, double resolution,
                         Occupied occupied, double extra_margin = 0.0) {
  if (!std::isfinite(position_x) || !std::isfinite(position_y) ||
      !std::isfinite(resolution) || resolution <= 0 || !std::isfinite(extra_margin) || extra_margin < 0 || extra_margin > .5) return true;
  const int neighbor_radius = 1 + static_cast<int>(std::ceil(extra_margin / .15));
  const int cell_x = static_cast<int>(std::floor(position_x / .15));
  const int cell_y = static_cast<int>(std::floor(position_y / .15));
  const int first_x = static_cast<int>(std::floor(((cell_x - neighbor_radius) * .15 - origin[0]) / resolution));
  const int last_x = static_cast<int>(std::floor(((cell_x + neighbor_radius + 1) * .15 - origin[0]) / resolution));
  const int first_y = static_cast<int>(std::floor(((cell_y - neighbor_radius) * .15 - origin[1]) / resolution));
  const int last_y = static_cast<int>(std::floor(((cell_y + neighbor_radius + 1) * .15 - origin[1]) / resolution));
  const int first_z = static_cast<int>(std::floor((-.14 - origin[2]) / resolution));
  const int last_z = static_cast<int>(std::floor((.35 - origin[2]) / resolution));
  for (int column = first_x; column <= last_x; ++column) {
    const int projected_x = static_cast<int>(std::floor((origin[0] + (column + .5) * resolution) / .15));
    if (std::abs(projected_x - cell_x) > neighbor_radius) continue;
    for (int row = first_y; row <= last_y; ++row) {
      const int projected_y = static_cast<int>(std::floor((origin[1] + (row + .5) * resolution) / .15));
      if (std::abs(projected_y - cell_y) > neighbor_radius) continue;
      for (int level = first_z; level <= last_z; ++level) {
        const double height = origin[2] + (level + .5) * resolution;
        if (height >= -.14 && height <= .35 && occupied(column, row, level)) return true;
      }
    }
  }
  return false;
}

}

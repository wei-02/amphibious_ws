#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace amphibious_control {

constexpr std::uint8_t kGround = 0;
constexpr std::uint8_t kAir = 1;

using HybridPoint = std::array<double, 3>;

struct ModeRun {
  std::uint8_t mode;
  std::size_t start;
  std::size_t end;
  std::size_t samples;
  double distance;
};

struct ModeTransition {
  std::size_t index;
  std::uint8_t from_mode;
  std::uint8_t to_mode;
  HybridPoint point;
};

struct HybridPlan {
  std::vector<HybridPoint> points;
  std::vector<std::uint8_t> modes;
  std::vector<ModeRun> runs;
  std::vector<ModeTransition> transitions;
  std::size_t ground_samples;
  std::size_t air_samples;
};

HybridPlan analyzeHybridPlan(const std::vector<HybridPoint>& points,
                             const std::vector<std::uint8_t>& modes,
                             std::size_t minimum_samples,
                             double minimum_distance,
                             double maximum_ground_height,
                             double minimum_air_peak,
                             bool require_ground_goal);

}  // namespace amphibious_control

#include "amphibious_control/hybrid_trajectory.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace amphibious_control {
namespace {

double pointDistance(const HybridPoint& first, const HybridPoint& second) {
  const double x = first[0] - second[0];
  const double y = first[1] - second[1];
  const double z = first[2] - second[2];
  return std::sqrt(x * x + y * y + z * z);
}

std::vector<ModeRun> modeRuns(const std::vector<HybridPoint>& points,
                              const std::vector<std::uint8_t>& modes) {
  std::vector<ModeRun> runs;
  std::size_t start = 0;
  for (std::size_t index = 1; index <= modes.size(); ++index) {
    if (index < modes.size() && modes[index] == modes[start]) {
      continue;
    }
    double distance = 0.0;
    for (std::size_t sample = start + 1; sample < index; ++sample) {
      distance += pointDistance(points[sample - 1], points[sample]);
    }
    runs.push_back({modes[start], start, index - 1, index - start, distance});
    start = index;
  }
  return runs;
}

std::vector<std::uint8_t> stabilizeModes(const std::vector<HybridPoint>& points,
                                         const std::vector<std::uint8_t>& modes,
                                         std::size_t minimum_samples,
                                         double minimum_distance) {
  std::vector<std::uint8_t> stabilized = modes;
  while (true) {
    const auto runs = modeRuns(points, stabilized);
    bool changed = false;
    for (std::size_t index = 1; index + 1 < runs.size(); ++index) {
      const auto& run = runs[index];
      if (runs[index - 1].mode == runs[index + 1].mode &&
          (run.samples < minimum_samples || run.distance < minimum_distance)) {
        std::fill(stabilized.begin() + run.start, stabilized.begin() + run.end + 1,
                  runs[index - 1].mode);
        changed = true;
        break;
      }
    }
    if (!changed) {
      return stabilized;
    }
  }
}

}  // namespace

HybridPlan analyzeHybridPlan(const std::vector<HybridPoint>& points,
                             const std::vector<std::uint8_t>& modes,
                             std::size_t minimum_samples,
                             double minimum_distance,
                             double maximum_ground_height,
                             double minimum_air_peak,
                             bool require_ground_goal) {
  if (points.empty() || points.size() != modes.size()) {
    throw std::invalid_argument("Hybrid trajectory points and modes must be non-empty and equal length");
  }
  if (minimum_samples == 0 || !std::isfinite(minimum_distance) || minimum_distance < 0.0) {
    throw std::invalid_argument("Invalid hybrid mode stabilization thresholds");
  }
  for (const auto& point : points) {
    if (!std::all_of(point.begin(), point.end(), [](double value) { return std::isfinite(value); })) {
      throw std::invalid_argument("Hybrid trajectory contains a non-finite point");
    }
  }
  if (std::any_of(modes.begin(), modes.end(), [](std::uint8_t mode) { return mode != kGround && mode != kAir; })) {
    throw std::invalid_argument("Hybrid trajectory modes must be 0 (ground) or 1 (air)");
  }
  if (!std::isfinite(maximum_ground_height) || maximum_ground_height <= 0.0) {
    throw std::invalid_argument("Invalid maximum ground height");
  }
  if (!std::isfinite(minimum_air_peak) || minimum_air_peak <= maximum_ground_height) {
    throw std::invalid_argument("Invalid minimum air peak");
  }

  HybridPlan plan;
  plan.points = points;
  plan.modes = stabilizeModes(points, modes, minimum_samples, minimum_distance);
  if (plan.modes.front() != kGround) {
    throw std::invalid_argument("Hybrid execution must start in ground mode");
  }
  if (require_ground_goal && plan.modes.back() != kGround) {
    throw std::invalid_argument("Ground goal requires the hybrid plan to end in ground mode");
  }
  for (std::size_t index = 0; index < plan.points.size(); ++index) {
    if (plan.modes[index] == kGround && std::abs(plan.points[index][2]) > maximum_ground_height) {
      throw std::invalid_argument("Ground-mode sample exceeds the ground height limit");
    }
  }

  plan.runs = modeRuns(plan.points, plan.modes);
  for (const auto& run : plan.runs) {
    if (run.mode != kAir) {
      continue;
    }
    double peak = plan.points[run.start][2];
    for (std::size_t index = run.start + 1; index <= run.end; ++index) {
      peak = std::max(peak, plan.points[index][2]);
    }
    if (peak < minimum_air_peak) {
      throw std::invalid_argument("Air-mode run never reaches the minimum flight height");
    }
  }
  for (std::size_t index = 1; index < plan.runs.size(); ++index) {
    const auto sample = plan.runs[index].start;
    plan.transitions.push_back({sample, plan.runs[index - 1].mode, plan.runs[index].mode,
                                plan.points[sample]});
  }
  plan.ground_samples = std::count(plan.modes.begin(), plan.modes.end(), kGround);
  plan.air_samples = std::count(plan.modes.begin(), plan.modes.end(), kAir);
  return plan;
}

}  // namespace amphibious_control

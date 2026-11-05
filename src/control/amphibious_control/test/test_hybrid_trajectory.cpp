#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "amphibious_control/hybrid_trajectory.h"

namespace amphibious_control {
namespace {

std::vector<HybridPoint> mixedPoints() {
  return {{{0.0, 0.0, 0.0}}, {{0.2, 0.0, 0.0}}, {{0.4, 0.0, 0.0}},
          {{0.6, 0.0, 0.2}}, {{0.8, 0.0, 0.6}}, {{1.0, 0.0, 0.7}},
          {{1.2, 0.0, 0.2}}, {{1.4, 0.0, 0.0}}, {{1.6, 0.0, 0.0}}};
}

TEST(HybridTrajectory, AcceptsGroundAirGroundPlan) {
  const auto plan = analyzeHybridPlan(mixedPoints(), {0, 0, 0, 1, 1, 1, 1, 0, 0}, 3, 0.2, 0.18, 0.45, true);
  ASSERT_EQ(plan.runs.size(), 3u);
  EXPECT_EQ(plan.runs[0].mode, kGround);
  EXPECT_EQ(plan.runs[1].mode, kAir);
  EXPECT_EQ(plan.runs[2].mode, kGround);
  ASSERT_EQ(plan.transitions.size(), 2u);
  EXPECT_EQ(plan.transitions[0].to_mode, kAir);
  EXPECT_EQ(plan.transitions[1].to_mode, kGround);
}

TEST(HybridTrajectory, StabilizesShortModeIsland) {
  std::vector<HybridPoint> points;
  for (int index = 0; index < 7; ++index) points.push_back({index * 0.1, 0.0, 0.0});
  const auto plan = analyzeHybridPlan(points, {0, 0, 1, 0, 0, 0, 0}, 2, 0.2, 0.18, 0.45, true);
  EXPECT_EQ(plan.air_samples, 0u);
  ASSERT_EQ(plan.runs.size(), 1u);
}

TEST(HybridTrajectory, RejectsUnsafeModeGeometry) {
  auto points = mixedPoints();
  EXPECT_THROW(analyzeHybridPlan(points, {1, 1, 1, 1, 1, 1, 1, 0, 0}, 3, 0.2, 0.18, 0.45, true),
               std::invalid_argument);
  EXPECT_THROW(analyzeHybridPlan(points, {0, 0, 0, 1, 1, 1, 1, 1, 1}, 3, 0.2, 0.18, 0.45, true),
               std::invalid_argument);
  points[1][2] = 0.4;
  EXPECT_THROW(analyzeHybridPlan(points, {0, 0, 0, 1, 1, 1, 1, 0, 0}, 3, 0.2, 0.18, 0.45, true),
               std::invalid_argument);
}

TEST(HybridTrajectory, RejectsInvalidData) {
  auto points = mixedPoints();
  points[0][0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(analyzeHybridPlan(points, {0, 0, 0, 1, 1, 1, 1, 0, 0}, 3, 0.2, 0.18, 0.45, true),
               std::invalid_argument);
  EXPECT_THROW(analyzeHybridPlan(mixedPoints(), {0, 0}, 3, 0.2, 0.18, 0.45, true), std::invalid_argument);
}

}  // namespace
}  // namespace amphibious_control

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

#include <gtest/gtest.h>
#include <tabv_bspline_opt/curvature_penalty.h>

using fast_planner::curvaturePenalty;

TEST(CurvaturePenalty, MatchesFiniteDifferences) {
  for (double turn : {-0.4, 0.2, 1.0}) {
    std::array<Eigen::Vector2d, 3> points = {{Eigen::Vector2d(1.0, 2.0), Eigen::Vector2d(1.3, 2.0), Eigen::Vector2d(1.5, 2.0 + turn)}};
    const auto result = curvaturePenalty(points[0], points[1], points[2], 2.0);
    for (int point = 0; point < 3; ++point) {
      for (int axis = 0; axis < 2; ++axis) {
        auto plus = points;
        auto minus = points;
        plus[point][axis] += 1e-6;
        minus[point][axis] -= 1e-6;
        const double numeric = (curvaturePenalty(plus[0], plus[1], plus[2], 2.0).cost
            - curvaturePenalty(minus[0], minus[1], minus[2], 2.0).cost) / 2e-6;
        EXPECT_NEAR(result.gradient[point][axis], numeric, 1e-4);
      }
    }
  }
}

TEST(CurvaturePenalty, TranslationInvariant) {
  const Eigen::Vector2d first(0.0, 0.0), middle(0.3, 0.0), last(0.4, 0.2), offset(-4.0, 3.0);
  const auto original = curvaturePenalty(first, middle, last, 2.0);
  const auto moved = curvaturePenalty(first + offset, middle + offset, last + offset, 2.0);
  EXPECT_NEAR(original.cost, moved.cost, 1e-9);
  for (int point = 0; point < 3; ++point) EXPECT_LT((original.gradient[point] - moved.gradient[point]).norm(), 1e-8);
  EXPECT_LT((original.gradient[0] + original.gradient[1] + original.gradient[2]).norm(), 1e-9);
}

TEST(CurvaturePenalty, DegenerateAndStraightSegmentsRemainFinite) {
  for (const Eigen::Vector2d last : {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.6, 0.0), Eigen::Vector2d(-0.3, 1e-9)}) {
    const auto result = curvaturePenalty(Eigen::Vector2d::Zero(), Eigen::Vector2d(0.3, 0.0), last, 2.0);
    EXPECT_TRUE(std::isfinite(result.cost));
    for (const auto& gradient : result.gradient) EXPECT_TRUE(gradient.allFinite());
  }
  EXPECT_DOUBLE_EQ(curvaturePenalty(Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(), Eigen::Vector2d::Ones(), 2.0).cost, 0.0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

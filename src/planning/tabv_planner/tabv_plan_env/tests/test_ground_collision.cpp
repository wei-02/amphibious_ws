#include <gtest/gtest.h>
#include <tabv_plan_env/ground_collision.h>
#include <limits>

TEST(GroundColumn, DetectsObstacleAboveGroundSlice) {
  const std::array<double, 3> origin = {{-8.0, -8.0, -.075}};
  const auto occupied = [](int column, int row, int level) {
    return column == 64 && row == 57 && level == 2;
  };
  EXPECT_TRUE(fast_planner::groundColumnBlocked(1.6, .6, origin, .15, occupied));
  EXPECT_FALSE(fast_planner::groundColumnBlocked(.5, .6, origin, .15, occupied));
}

TEST(GroundColumn, MatchesExecutorProjectionOnOffsetMap) {
  const std::array<double, 3> origin = {{-8.0, -8.0, -.075}};
  for (double position_x : {-1.51, -.15, .0, 1.29, 1.36, 1.6}) {
    for (double position_y : {-.4, .0, .87}) {
      for (int column = 40; column < 68; ++column) {
        for (int row = 49; row < 62; ++row) {
          const double center_x = origin[0] + (column + .5) * .15;
          const double center_y = origin[1] + (row + .5) * .15;
          const bool expected = std::abs(std::floor(center_x / .15) - std::floor(position_x / .15)) <= 1
              && std::abs(std::floor(center_y / .15) - std::floor(position_y / .15)) <= 1;
          EXPECT_EQ(expected, fast_planner::groundColumnBlocked(position_x, position_y, origin, .15,
              [=](int query_column, int query_row, int level) {
                return query_column == column && query_row == row && level == 2;
              }));
        }
      }
    }
  }
}

TEST(GroundColumn, ExcludesObstaclesAboveBodyHeight) {
  const std::array<double, 3> origin = {{-8.0, -8.0, -.075}};
  EXPECT_FALSE(fast_planner::groundColumnBlocked(1.6, .6, origin, .15,
      [](int column, int row, int level) { return level == 5; }));
}

TEST(GroundColumn, RejectsInvalidPosition) {
  EXPECT_TRUE(fast_planner::groundColumnBlocked(std::numeric_limits<double>::quiet_NaN(), 0,
      {{-8.0, -8.0, -.075}}, .15, [](int, int, int) { return false; }));
}

int main(int argument_count, char** arguments) {
  testing::InitGoogleTest(&argument_count, arguments);
  return RUN_ALL_TESTS();
}


TEST(GroundColumn, SearchMarginIsStricterThanExecutionClearance) {
  const std::array<double, 3> origin = {{-8.0, -8.0, -.075}};
  const auto occupied = [](int column, int row, int level) {
    return column == 64 && row == 57 && level == 2;
  };
  EXPECT_FALSE(fast_planner::groundColumnBlocked(1.36, .6, origin, .15, occupied));
  EXPECT_TRUE(fast_planner::groundColumnBlocked(1.36, .6, origin, .15, occupied, .15));
}

TEST(GroundSearch, ExtraBufferDoesNotTrapMeasuredStart) {
  EXPECT_DOUBLE_EQ(fast_planner::groundSearchMargin(.15, .0), .0);
  EXPECT_DOUBLE_EQ(fast_planner::groundSearchMargin(.15, .3), .0);
  EXPECT_DOUBLE_EQ(fast_planner::groundSearchMargin(.15, .31), .15);
  EXPECT_DOUBLE_EQ(fast_planner::groundSearchMargin(.0, .6), .0);
}

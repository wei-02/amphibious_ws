#include <gtest/gtest.h>
#include <tabv_bspline/exact_start.h>

TEST(CubicStart, PreservesPositionVelocityAndAcceleration) {
  Eigen::MatrixXd points = Eigen::MatrixXd::Random(10, 3);
  const Eigen::Vector3d position(3.1, 1.2, 1.4), velocity(.12, -.03, .02), acceleration(.02, .01, 0);
  fast_planner::anchorCubicStart(points, .7, position, velocity, acceleration);
  fast_planner::NonUniformBspline trajectory(points, 3, .7);
  EXPECT_LT((trajectory.evaluateDeBoorT(0) - position).norm(), 1e-12);
  EXPECT_LT((trajectory.getDerivative().evaluateDeBoorT(0) - velocity).norm(), 1e-12);
  EXPECT_LT((trajectory.getDerivative().getDerivative().evaluateDeBoorT(0) - acceleration).norm(), 1e-12);
}

TEST(CubicStart, UniformRetimePreservesGeometryAndEnforcesLimits) {
  Eigen::MatrixXd points = Eigen::MatrixXd::Random(10, 3);
  fast_planner::anchorCubicStart(points, .7, Eigen::Vector3d(3.1, 1.2, 1.4), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  fast_planner::NonUniformBspline original(points, 3, .7);
  auto retimed = fast_planner::retimeCubicUniformly(points, .7, .35, .4);
  for (int index = 0; index <= 100; ++index) {
    EXPECT_LT((original.evaluateDeBoorT(original.getTimeSum() * index / 100.0) -
        retimed.evaluateDeBoorT(retimed.getTimeSum() * index / 100.0)).norm(), 1e-10);
  }
  EXPECT_LE(retimed.getDerivative().getControlPoint().rowwise().norm().maxCoeff(), .35);
  EXPECT_LE(retimed.getDerivative().getDerivative().getControlPoint().rowwise().norm().maxCoeff(), .4);
}

TEST(CubicStart, RejectsInvalidBoundary) {
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(4, 3);
  EXPECT_THROW(fast_planner::anchorCubicStart(points, .7, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()), std::invalid_argument);
}

int main(int argument_count, char** arguments) {
  testing::InitGoogleTest(&argument_count, arguments);
  return RUN_ALL_TESTS();
}

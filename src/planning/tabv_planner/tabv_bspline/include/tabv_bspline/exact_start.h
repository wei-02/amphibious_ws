#pragma once

#include <cmath>
#include <stdexcept>
#include <tabv_bspline/non_uniform_bspline.h>

namespace fast_planner {

inline void anchorCubicStart(Eigen::MatrixXd& points, double interval,
                             const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
                             const Eigen::Vector3d& acceleration) {
  if (points.rows() < 6 || points.cols() != 3 || !points.allFinite() ||
      !std::isfinite(interval) || interval <= 0 || !position.allFinite() ||
      !velocity.allFinite() || !acceleration.allFinite()) {
    throw std::invalid_argument("Invalid cubic boundary");
  }
  points.row(0) = (position - interval * velocity + interval * interval * acceleration / 3.0).transpose();
  points.row(1) = (position - interval * interval * acceleration / 6.0).transpose();
  points.row(2) = (position + interval * velocity + interval * interval * acceleration / 3.0).transpose();
}

inline NonUniformBspline retimeCubicUniformly(const Eigen::MatrixXd& points, double interval,
                                             double maximum_velocity, double maximum_acceleration) {
  if (!std::isfinite(maximum_velocity) || maximum_velocity <= 0 ||
      !std::isfinite(maximum_acceleration) || maximum_acceleration <= 0) {
    throw std::invalid_argument("Invalid cubic dynamic limits");
  }
  NonUniformBspline trajectory(points, 3, interval);
  const Eigen::MatrixXd velocity = trajectory.getDerivative().getControlPoint();
  const Eigen::MatrixXd acceleration = trajectory.getDerivative().getDerivative().getControlPoint();
  const double scale = std::max(1.0, std::max(velocity.rowwise().norm().maxCoeff() / maximum_velocity,
      std::sqrt(acceleration.rowwise().norm().maxCoeff() / maximum_acceleration)));
  return NonUniformBspline(points, 3, interval * scale * 1.001);
}

}

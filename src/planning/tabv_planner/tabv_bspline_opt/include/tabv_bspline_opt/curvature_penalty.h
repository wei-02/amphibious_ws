#pragma once

#include <Eigen/Core>
#include <array>
#include <cmath>

namespace fast_planner {
struct CurvaturePenalty {
  double cost = 0.0;
  std::array<Eigen::Vector2d, 3> gradient = {{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}};
};

inline CurvaturePenalty curvaturePenalty(const Eigen::Vector2d& first,
                                         const Eigen::Vector2d& middle,
                                         const Eigen::Vector2d& last, double maximum) {
  CurvaturePenalty result;
  const Eigen::Vector2d incoming = middle - first;
  const Eigen::Vector2d outgoing = last - middle;
  const double incoming_squared = incoming.squaredNorm();
  const double outgoing_squared = outgoing.squaredNorm();
  if (incoming_squared < 1e-12 || outgoing_squared < 1e-12) return result;
  const double length = std::sqrt(incoming_squared);
  const double signed_angle = std::atan2(incoming.x() * outgoing.y() - incoming.y() * outgoing.x(), incoming.dot(outgoing));
  const double angle = std::abs(signed_angle);
  const double excess = angle / length - maximum;
  if (excess <= 0.0) return result;
  const double direction = signed_angle >= 0.0 ? 1.0 : -1.0;
  const Eigen::Vector2d incoming_gradient = direction * Eigen::Vector2d(incoming.y(), -incoming.x()) / (incoming_squared * length)
      - angle * incoming / (incoming_squared * length);
  const Eigen::Vector2d outgoing_gradient = direction * Eigen::Vector2d(-outgoing.y(), outgoing.x()) / (outgoing_squared * length);
  result.cost = excess * excess;
  result.gradient[0] = -2.0 * excess * incoming_gradient;
  result.gradient[1] = 2.0 * excess * (incoming_gradient - outgoing_gradient);
  result.gradient[2] = 2.0 * excess * outgoing_gradient;
  return result;
}
}

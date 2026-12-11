#pragma once

// Scout_ws LQR: world-frame pose error, differential-drive v/w inputs.
#include <Eigen/Dense>
#include <cmath>

namespace scout_lqr
{
inline double angle(double value) { return std::atan2(std::sin(value), std::cos(value)); }

inline bool solve(const Eigen::Vector3d & state, const Eigen::Vector3d & reference,
                  const Eigen::Vector2d & feedforward, const Eigen::Vector3d & q,
                  const Eigen::Vector2d & r, double dt, int iterations, double tolerance,
                  Eigen::Vector2d & command)
{
  command.setZero();
  if (!state.allFinite() || !reference.allFinite() || !feedforward.allFinite() ||
      !q.allFinite() || !r.allFinite() || (q.array() <= 0).any() ||
      (r.array() <= 0).any() || !std::isfinite(dt) || dt <= 0 ||
      iterations < 1 || !std::isfinite(tolerance) || tolerance <= 0) return false;
  Eigen::Matrix3d a = Eigen::Matrix3d::Identity();
  a(0, 2) = -feedforward[0] * std::sin(reference[2]) * dt;
  a(1, 2) = feedforward[0] * std::cos(reference[2]) * dt;
  Eigen::Matrix<double, 3, 2> b = Eigen::Matrix<double, 3, 2>::Zero();
  b(0, 0) = std::cos(reference[2]) * dt;
  b(1, 0) = std::sin(reference[2]) * dt;
  b(2, 1) = dt;
  const Eigen::Matrix3d Q = q.asDiagonal();
  const Eigen::Matrix2d R = r.asDiagonal();
  Eigen::Matrix3d p = Q;
  bool converged = false;
  for (int i = 0; i < iterations; ++i) {
    Eigen::LDLT<Eigen::Matrix2d> factor(R + b.transpose() * p * b);
    if (factor.info() != Eigen::Success || !factor.isPositive()) return false;
    Eigen::Matrix3d next = Q + a.transpose() * p * a -
      a.transpose() * p * b * factor.solve(b.transpose() * p * a);
    next = (0.5 * (next + next.transpose())).eval();
    if (!next.allFinite()) return false;
    const double residual = (next - p).cwiseAbs().maxCoeff();
    p = next;
    if (residual < tolerance) { converged = true; break; }
  }
  if (!converged) return false;
  Eigen::LDLT<Eigen::Matrix2d> factor(R + b.transpose() * p * b);
  if (factor.info() != Eigen::Success || !factor.isPositive()) return false;
  Eigen::Vector3d error = state - reference;
  error[2] = angle(error[2]);
  command = feedforward - factor.solve(b.transpose() * p * a) * error;
  return command.allFinite();
}
}  // namespace scout_lqr

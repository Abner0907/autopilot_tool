// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/bspline.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vio::calib {
namespace {

double Binomial(int n, int k) {
  if (k < 0 || k > n) return 0;
  double value = 1;
  for (int i = 1; i <= k; ++i) value = value * (n - k + i) / i;
  return value;
}

double Factorial(int n) {
  double value = 1;
  for (int i = 2; i <= n; ++i) value *= i;
  return value;
}

}  // namespace

Eigen::MatrixXd UniformBSpline::BasisMatrix(int order) {
  const int k = order;
  Eigen::MatrixXd M(k, k);
  for (int i = 0; i < k; ++i) {
    for (int j = 0; j < k; ++j) {
      double sum = 0;
      for (int m = j; m < k; ++m) {
        sum += ((m - j) % 2 ? -1.0 : 1.0) * Binomial(k, m - j) *
               std::pow(static_cast<double>(k - 1 - m), k - 1 - i);
      }
      M(i, j) = Binomial(k - 1, i) / Factorial(k - 1) * sum;
    }
  }
  return M;
}

UniformBSpline::UniformBSpline(int order, int dim, double t0, double dt, int num_coefficients)
    : order_(order), dim_(dim), t0_(t0), dt_(dt), basis_(BasisMatrix(order)) {
  if (order < 2 || dim < 1 || dt <= 0 || num_coefficients < order) {
    throw std::invalid_argument("UniformBSpline: bad order, dimension, spacing or size");
  }
  coefficients_.assign(num_coefficients, Eigen::VectorXd::Zero(dim));
}

UniformBSpline UniformBSpline::Spanning(int order, int dim, double t_begin, double t_end,
                                        double dt) {
  const int segments = std::max(1, static_cast<int>(std::ceil((t_end - t_begin) / dt - 1e-9)));
  return UniformBSpline(order, dim, t_begin, dt, segments + order - 1);
}

int UniformBSpline::Segment(double t) const {
  const int last = NumCoefficients() - order_;
  const int s = static_cast<int>(std::floor((t - t0_) / dt_));
  return std::clamp(s, 0, last);
}

Eigen::VectorXd UniformBSpline::Weights(double t, int derivative) const {
  const int s = Segment(t);
  const double u = (t - t0_) / dt_ - s;
  // d^n/du^n of [1 u ... u^{k-1}], then d/dt = (1 / dt) d/du.
  Eigen::RowVectorXd powers = Eigen::RowVectorXd::Zero(order_);
  for (int i = derivative; i < order_; ++i) {
    double factor = 1;
    for (int d = 0; d < derivative; ++d) factor *= i - d;
    powers(i) = factor * std::pow(u, i - derivative);
  }
  return (powers * basis_).transpose() / std::pow(dt_, derivative);
}

Eigen::VectorXd UniformBSpline::Evaluate(double t, int derivative) const {
  const int s = Segment(t);
  const Eigen::VectorXd w = Weights(t, derivative);
  Eigen::VectorXd value = Eigen::VectorXd::Zero(dim_);
  for (int j = 0; j < order_; ++j) value += w(j) * coefficients_[s + j];
  return value;
}

}  // namespace vio::calib

// Copyright (c) 2026 hybrid_vio
#pragma once

#include <vector>

#include <Eigen/Core>

namespace vio::calib {

/// Uniform B-spline of order k (degree k - 1) over R^dim, the representation Kalibr uses for
/// the IMU trajectory and biases.  On segment s, with u = (t - t0) / dt - s in [0, 1):
///
///   x(t) = sum_{j < k} B_j(u) c_{s + j},   [B_0 ... B_{k-1}] = [1 u ... u^{k-1}] M_k
///
/// Being linear in the coefficients, every derivative is a weighted sum of the same k
/// coefficients, which is how the calibration residuals reach them.
class UniformBSpline {
 public:
  UniformBSpline() = default;
  UniformBSpline(int order, int dim, double t0, double dt, int num_coefficients);

  /// The smallest spline of this knot spacing whose domain covers [t_begin, t_end].
  static UniformBSpline Spanning(int order, int dim, double t_begin, double t_end, double dt);

  int order() const { return order_; }
  int dim() const { return dim_; }
  double dt() const { return dt_; }
  int NumCoefficients() const { return static_cast<int>(coefficients_.size()); }
  double TMin() const { return t0_; }
  double TMax() const { return t0_ + (NumCoefficients() - order_ + 1) * dt_; }
  bool Contains(double t) const { return t >= TMin() && t <= TMax(); }

  /// Segment holding `t` (clamped to the domain): its first coefficient index.
  int Segment(double t) const;

  /// The k weights of the `derivative`-th time derivative at `t`, applied to the
  /// coefficients Segment(t) ... Segment(t) + k - 1.
  Eigen::VectorXd Weights(double t, int derivative) const;

  Eigen::VectorXd Evaluate(double t, int derivative = 0) const;

  std::vector<Eigen::VectorXd>& coefficients() { return coefficients_; }
  const std::vector<Eigen::VectorXd>& coefficients() const { return coefficients_; }

  /// M_k: row i holds the coefficients of u^i.
  static Eigen::MatrixXd BasisMatrix(int order);

 private:
  int order_{0};
  int dim_{0};
  double t0_{0};
  double dt_{1};
  Eigen::MatrixXd basis_;
  std::vector<Eigen::VectorXd> coefficients_;
};

}  // namespace vio::calib

// Copyright (c) 2026 hybrid_vio
#pragma once

#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <sym/pose3.h>

namespace vio::calib {

using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;

/// One unknown of a calibration problem.  Only the entries marked active become columns of
/// the Jacobian; the rest keep their value.
class Block {
 public:
  virtual ~Block() = default;
  /// Full tangent dimension, active or not.
  virtual int TangentDim() const = 0;
  virtual void Retract(const VecX& delta) = 0;
  virtual void Save() = 0;
  virtual void Restore() = 0;

  void SetActive(bool active) { mask_.assign(TangentDim(), active); }
  void SetActive(int index, bool active) { Mask()[index] = active; }
  bool Active(int index) const { return mask_.empty() || mask_[index]; }
  int ActiveDim() const;

  /// Column of each tangent coordinate in the problem, -1 when inactive.  Set by `Solve`.
  std::vector<int> columns;

 private:
  std::vector<bool>& Mask();
  std::vector<bool> mask_;
};

class PoseBlock final : public Block {
 public:
  explicit PoseBlock(sym::Pose3d* pose) : pose_(pose) {}
  int TangentDim() const override { return 6; }
  void Retract(const VecX& delta) override;
  void Save() override { saved_ = *pose_; }
  void Restore() override { *pose_ = saved_; }

 private:
  sym::Pose3d* pose_;
  sym::Pose3d saved_;
};

class RotationBlock final : public Block {
 public:
  explicit RotationBlock(sym::Rot3d* rotation) : rotation_(rotation) {}
  int TangentDim() const override { return 3; }
  void Retract(const VecX& delta) override;
  void Save() override { saved_ = *rotation_; }
  void Restore() override { *rotation_ = saved_; }

 private:
  sym::Rot3d* rotation_;
  sym::Rot3d saved_;
};

class VectorBlock final : public Block {
 public:
  /// `on_change` runs after every update, for derived quantities that must follow the
  /// parameters (a lens's validity cutoff, for instance).
  explicit VectorBlock(VecX* value, std::function<void()> on_change = {})
      : value_(value), on_change_(std::move(on_change)) {}
  int TangentDim() const override { return static_cast<int>(value_->size()); }
  void Retract(const VecX& delta) override;
  void Save() override { saved_ = *value_; }
  void Restore() override;

 private:
  VecX* value_;
  VecX saved_;
  std::function<void()> on_change_;
};

/// A residual over some blocks.  `evaluate` fills the residual and, when `jacobians` is
/// non-null, one (dim x TangentDim) matrix per block, in block order.  Returning false
/// drops the term for this evaluation (e.g. the point projects outside the lens).
struct Residual {
  std::vector<Block*> blocks;
  int dim{0};
  std::function<bool(VecX* residual, std::vector<MatX>* jacobians)> evaluate;
  /// Huber threshold on the whitened residual norm; 0 disables it.
  double huber{0};
};

struct SolverOptions {
  int max_iterations{100};
  double initial_lambda{1e-3};
  /// Stop when the relative cost decrease of an accepted step falls below this.
  double relative_tolerance{1e-10};
  bool verbose{false};
};

struct SolverSummary {
  double initial_cost{0};
  double final_cost{0};
  int iterations{0};
  int residuals_used{0};
  bool converged{false};
};

class Problem {
 public:
  Block* AddPose(sym::Pose3d* pose);
  Block* AddRotation(sym::Rot3d* rotation);
  Block* AddVector(VecX* value, std::function<void()> on_change = {});
  void AddResidual(Residual residual) { residuals_.push_back(std::move(residual)); }

  SolverSummary Solve(const SolverOptions& options);

  /// Marginal covariance of the active coordinates of `blocks`, in the order given, from
  /// the Gauss-Newton Hessian at the current estimate.  Empty if the Hessian is singular.
  MatX Covariance(const std::vector<Block*>& blocks);

  const std::vector<Residual>& residuals() const { return residuals_; }

 private:
  struct Linearization {
    Eigen::SparseMatrix<double> hessian;  // J^T W J
    VecX gradient;                        // J^T W r
    double cost{0};
    int used{0};
  };

  int AssignColumns();
  double Cost(int* used = nullptr) const;
  Linearization Linearize(int num_columns) const;

  std::vector<std::unique_ptr<Block>> blocks_;
  std::vector<Residual> residuals_;
};

}  // namespace vio::calib

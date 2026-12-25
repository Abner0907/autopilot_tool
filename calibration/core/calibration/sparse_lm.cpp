// Copyright (c) 2026 octopus_hybrid (adapted from hybrid_vio, OpenMP accelerated)
#include "vio/calibration/sparse_lm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <Eigen/SparseCholesky>

namespace vio::calib {

namespace {

/// Huber weight and robustified cost of one whitened residual.
inline void Robustify(double huber, double squared_norm, double* weight, double* cost) {
  if (huber <= 0 || squared_norm <= huber * huber) {
    *weight = 1.0;
    *cost = squared_norm;
    return;
  }
  const double norm = std::sqrt(squared_norm);
  *weight = huber / norm;
  *cost = 2.0 * huber * norm - huber * huber;
}

/// Fixed lower-triangular CSC sparsity pattern of H = J^T J (column-major: row >= col).
/// Built once per Solve()/Covariance() so:
///   1. SimplicialLDLT::analyzePattern runs ONCE instead of on every LM iteration.
///   2. Linearization accumulates J^T J directly into H.valuePtr() in parallel without
///      building a giant sparse J or running sparse J^T * J matrix multiplication.
///   3. Damping H + lambda * diag(H) is an O(N) vector write via `diag_pos`.
struct HessianPattern {
  Eigen::SparseMatrix<double> lower;  // compressed, lower triangle (row >= col)
  std::vector<int> diag_pos;          // valuePtr() index for diagonal (i, i)
  int num_columns{0};

  static HessianPattern Build(int num_columns, const std::vector<Residual>& residuals) {
    HessianPattern pat;
    pat.num_columns = num_columns;
    pat.diag_pos.assign(num_columns, -1);

    // Collect row indices (row >= col) for every column.
    // Every column gets at least its own diagonal entry so damping never changes sparsity.
    std::vector<std::vector<int>> col_rows(num_columns);
    for (int c = 0; c < num_columns; ++c) {
      col_rows[c].push_back(c);
    }

    // Parallel per-thread pair collection is fast and avoids locks; for moderate problems
    // direct sequential scan is already a few milliseconds, and we deduplicate in parallel.
    std::vector<int> active_cols;
    active_cols.reserve(128);
    for (const Residual& res : residuals) {
      active_cols.clear();
      for (const Block* block : res.blocks) {
        for (int col : block->columns) {
          if (col >= 0) active_cols.push_back(col);
        }
      }
      if (active_cols.empty()) continue;
      std::sort(active_cols.begin(), active_cols.end());
      active_cols.erase(std::unique(active_cols.begin(), active_cols.end()), active_cols.end());

      const std::size_t m = active_cols.size();
      for (std::size_t a = 0; a < m; ++a) {
        const int col = active_cols[a];
        auto& rows = col_rows[col];
        for (std::size_t b = a; b < m; ++b) {
          rows.push_back(active_cols[b]);
        }
      }
    }

    // Sort & deduplicate each column in parallel.
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 64)
#endif
    for (int c = 0; c < num_columns; ++c) {
      auto& rows = col_rows[c];
      std::sort(rows.begin(), rows.end());
      rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
    }

    // Assemble compressed CSC SparseMatrix directly.
    pat.lower.resize(num_columns, num_columns);
    int total_nnz = 0;
    for (int c = 0; c < num_columns; ++c) total_nnz += static_cast<int>(col_rows[c].size());
    pat.lower.reserve(total_nnz);

    int* outer = pat.lower.outerIndexPtr();
    int offset = 0;
    for (int c = 0; c < num_columns; ++c) {
      outer[c] = offset;
      offset += static_cast<int>(col_rows[c].size());
    }
    outer[num_columns] = offset;

    pat.lower.data().resize(offset);
    int* inner = pat.lower.innerIndexPtr();
    double* values = pat.lower.valuePtr();

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int c = 0; c < num_columns; ++c) {
      const auto& rows = col_rows[c];
      const int base = outer[c];
      for (std::size_t k = 0; k < rows.size(); ++k) {
        inner[base + static_cast<int>(k)] = rows[k];
        values[base + static_cast<int>(k)] = 0.0;
        if (rows[k] == c) pat.diag_pos[c] = base + static_cast<int>(k);
      }
    }

    return pat;
  }

  /// Binary search for (row >= col) inside column `col`.
  inline int FindPos(int row, int col) const {
    const int* outer = lower.outerIndexPtr();
    const int* inner = lower.innerIndexPtr();
    int lo = outer[col];
    int hi = outer[col + 1];
    while (lo < hi) {
      const int mid = lo + ((hi - lo) >> 1);
      if (inner[mid] < row) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    return lo;
  }
};

struct FastLinearization {
  std::vector<double> hessian_values;  // aligns 1-to-1 with HessianPattern::lower.valuePtr()
  VecX gradient;
  double cost{0.0};
  int used{0};
};

/// Parallel direct assembly of H = J^T J (lower triangle) and g = J^T r into `pattern`.
FastLinearization LinearizeFast(const HessianPattern& pattern,
                                const std::vector<Residual>& residuals) {
  const int num_columns = pattern.num_columns;
  const int nnz = static_cast<int>(pattern.lower.nonZeros());

  FastLinearization out;
  out.hessian_values.assign(nnz, 0.0);
  out.gradient = VecX::Zero(num_columns);

  const int n_res = static_cast<int>(residuals.size());
  if (n_res == 0) return out;

  int n_threads = 1;
#ifdef _OPENMP
  if (!omp_in_parallel() && n_res >= 128) {
    n_threads = omp_get_max_threads();
  }
#endif

  // Decide between lock-free thread-local full value buffers (fast when total <= ~256 MB)
  // vs shared-buffer atomic accumulation for very large problems.
  const bool use_local_hessian =
      (n_threads == 1) || (static_cast<std::size_t>(n_threads) * static_cast<std::size_t>(nnz) <=
                           32'000'000ULL);

  double total_cost = 0.0;
  int total_used = 0;

  if (use_local_hessian) {
    std::vector<std::vector<double>> thread_vals(n_threads);
    std::vector<VecX> thread_grads(n_threads);
    for (int t = 0; t < n_threads; ++t) {
      thread_vals[t].assign(nnz, 0.0);
      thread_grads[t] = VecX::Zero(num_columns);
    }

#ifdef _OPENMP
#pragma omp parallel if (n_threads > 1) num_threads(n_threads) reduction(+ : total_cost, total_used)
#endif
    {
      int tid = 0;
#ifdef _OPENMP
      if (n_threads > 1) tid = omp_get_thread_num();
#endif
      double* local_h = thread_vals[tid].data();
      double* local_g = thread_grads[tid].data();

      VecX r;
      std::vector<MatX> jacobians;
      // Flattened non-zero active columns of one residual: (col, value[0..dim-1]).
      struct ActiveEntry {
        int col;
        double vals[8];
      };
      std::vector<ActiveEntry> entries;
      entries.reserve(96);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
      for (int idx = 0; idx < n_res; ++idx) {
        const Residual& res = residuals[idx];
        const int dim = res.dim;
        r.resize(dim);
        const std::size_t nb = res.blocks.size();
        if (jacobians.size() < nb) jacobians.resize(nb);
        for (std::size_t b = 0; b < nb; ++b) {
          jacobians[b].setZero(dim, res.blocks[b]->TangentDim());
        }
        if (!res.evaluate(&r, &jacobians) || !r.allFinite()) continue;

        double weight = 1.0, rho = 0.0;
        Robustify(res.huber, r.squaredNorm(), &weight, &rho);
        total_cost += 0.5 * rho;
        ++total_used;

        entries.clear();
        for (std::size_t b = 0; b < nb; ++b) {
          const Block& block = *res.blocks[b];
          const MatX& Jb = jacobians[b];
          const int td = block.TangentDim();
          for (int k = 0; k < td; ++k) {
            const int col = block.columns[k];
            if (col < 0) continue;
            bool nonzero = false;
            ActiveEntry e;
            e.col = col;
            for (int i = 0; i < dim; ++i) {
              const double v = Jb(i, k);
              e.vals[i] = v;
              if (v != 0.0) nonzero = true;
            }
            if (nonzero) entries.push_back(e);
          }
        }

        // Accumulate gradient and lower-triangular H += weight * J^T J.
        const std::size_t m = entries.size();
        for (std::size_t a = 0; a < m; ++a) {
          const int ca = entries[a].col;
          double dot_r = 0.0;
          for (int i = 0; i < dim; ++i) dot_r += entries[a].vals[i] * r(i);
          local_g[ca] += weight * dot_r;

          for (std::size_t b = a; b < m; ++b) {
            double dot = 0.0;
            for (int i = 0; i < dim; ++i) dot += entries[a].vals[i] * entries[b].vals[i];
            if (dot == 0.0) continue;
            const int cb = entries[b].col;
            const int c_lo = ca <= cb ? ca : cb;
            const int c_hi = ca <= cb ? cb : ca;
            const int pos = pattern.FindPos(c_hi, c_lo);
            local_h[pos] += weight * dot;
          }
        }
      }
    }

    if (n_threads == 1) {
      out.hessian_values = std::move(thread_vals[0]);
      out.gradient = std::move(thread_grads[0]);
    } else {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
      for (int k = 0; k < nnz; ++k) {
        double s = 0.0;
        for (int t = 0; t < n_threads; ++t) s += thread_vals[t][k];
        out.hessian_values[k] = s;
      }
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
      for (int c = 0; c < num_columns; ++c) {
        double s = 0.0;
        for (int t = 0; t < n_threads; ++t) s += thread_grads[t](c);
        out.gradient(c) = s;
      }
    }
  } else {
    // Low-RAM path for giant problems: shared H values with OpenMP atomic updates
    // (contiguous static partitioning gives ~99.9% disjoint spline columns across threads)
    // plus thread-local gradient accumulation.
    std::vector<VecX> thread_grads(n_threads);
    for (int t = 0; t < n_threads; ++t) thread_grads[t] = VecX::Zero(num_columns);
    double* shared_h = out.hessian_values.data();

#ifdef _OPENMP
#pragma omp parallel num_threads(n_threads) reduction(+ : total_cost, total_used)
#endif
    {
      int tid = 0;
#ifdef _OPENMP
      tid = omp_get_thread_num();
#endif
      double* local_g = thread_grads[tid].data();

      VecX r;
      std::vector<MatX> jacobians;
      struct ActiveEntry {
        int col;
        double vals[8];
      };
      std::vector<ActiveEntry> entries;
      entries.reserve(96);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
      for (int idx = 0; idx < n_res; ++idx) {
        const Residual& res = residuals[idx];
        const int dim = res.dim;
        r.resize(dim);
        const std::size_t nb = res.blocks.size();
        if (jacobians.size() < nb) jacobians.resize(nb);
        for (std::size_t b = 0; b < nb; ++b) {
          jacobians[b].setZero(dim, res.blocks[b]->TangentDim());
        }
        if (!res.evaluate(&r, &jacobians) || !r.allFinite()) continue;

        double weight = 1.0, rho = 0.0;
        Robustify(res.huber, r.squaredNorm(), &weight, &rho);
        total_cost += 0.5 * rho;
        ++total_used;

        entries.clear();
        for (std::size_t b = 0; b < nb; ++b) {
          const Block& block = *res.blocks[b];
          const MatX& Jb = jacobians[b];
          const int td = block.TangentDim();
          for (int k = 0; k < td; ++k) {
            const int col = block.columns[k];
            if (col < 0) continue;
            bool nonzero = false;
            ActiveEntry e;
            e.col = col;
            for (int i = 0; i < dim; ++i) {
              const double v = Jb(i, k);
              e.vals[i] = v;
              if (v != 0.0) nonzero = true;
            }
            if (nonzero) entries.push_back(e);
          }
        }

        const std::size_t m = entries.size();
        for (std::size_t a = 0; a < m; ++a) {
          const int ca = entries[a].col;
          double dot_r = 0.0;
          for (int i = 0; i < dim; ++i) dot_r += entries[a].vals[i] * r(i);
          local_g[ca] += weight * dot_r;

          for (std::size_t b = a; b < m; ++b) {
            double dot = 0.0;
            for (int i = 0; i < dim; ++i) dot += entries[a].vals[i] * entries[b].vals[i];
            if (dot == 0.0) continue;
            const int cb = entries[b].col;
            const int c_lo = ca <= cb ? ca : cb;
            const int c_hi = ca <= cb ? cb : ca;
            const int pos = pattern.FindPos(c_hi, c_lo);
            const double contrib = weight * dot;
#ifdef _OPENMP
#pragma omp atomic
#endif
            shared_h[pos] += contrib;
          }
        }
      }
    }

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int c = 0; c < num_columns; ++c) {
      double s = 0.0;
      for (int t = 0; t < n_threads; ++t) s += thread_grads[t](c);
      out.gradient(c) = s;
    }
  }

  out.cost = total_cost;
  out.used = total_used;
  return out;
}

}  // namespace

int Block::ActiveDim() const {
  int count = 0;
  for (int i = 0; i < TangentDim(); ++i) count += Active(i) ? 1 : 0;
  return count;
}

std::vector<bool>& Block::Mask() {
  if (mask_.empty()) mask_.assign(TangentDim(), true);
  return mask_;
}

void PoseBlock::Retract(const VecX& delta) {
  *pose_ = pose_->Retract(Eigen::Matrix<double, 6, 1>(delta), 1e-12);
}

void RotationBlock::Retract(const VecX& delta) {
  *rotation_ = rotation_->Retract(Eigen::Vector3d(delta), 1e-12);
}

void VectorBlock::Retract(const VecX& delta) {
  *value_ += delta;
  if (on_change_) on_change_();
}

void VectorBlock::Restore() {
  *value_ = saved_;
  if (on_change_) on_change_();
}

Block* Problem::AddPose(sym::Pose3d* pose) {
  blocks_.push_back(std::make_unique<PoseBlock>(pose));
  return blocks_.back().get();
}

Block* Problem::AddRotation(sym::Rot3d* rotation) {
  blocks_.push_back(std::make_unique<RotationBlock>(rotation));
  return blocks_.back().get();
}

Block* Problem::AddVector(VecX* value, std::function<void()> on_change) {
  blocks_.push_back(std::make_unique<VectorBlock>(value, std::move(on_change)));
  return blocks_.back().get();
}

int Problem::AssignColumns() {
  int next = 0;
  for (auto& block : blocks_) {
    block->columns.assign(block->TangentDim(), -1);
    for (int i = 0; i < block->TangentDim(); ++i) {
      if (block->Active(i)) block->columns[i] = next++;
    }
  }
  return next;
}

double Problem::Cost(int* used) const {
  double cost = 0.0;
  int count = 0;
  const int n_res = static_cast<int>(residuals_.size());

#ifdef _OPENMP
#pragma omp parallel reduction(+ : cost, count)
#endif
  {
    VecX r;
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
    for (int idx = 0; idx < n_res; ++idx) {
      const Residual& residual = residuals_[idx];
      r.resize(residual.dim);
      if (!residual.evaluate(&r, nullptr) || !r.allFinite()) continue;
      double weight = 1.0, rho = 0.0;
      Robustify(residual.huber, r.squaredNorm(), &weight, &rho);
      cost += 0.5 * rho;
      ++count;
    }
  }
  if (used) *used = count;
  return cost;
}

Problem::Linearization Problem::Linearize(int num_columns) const {
  const HessianPattern pattern = HessianPattern::Build(num_columns, residuals_);
  const FastLinearization fast = LinearizeFast(pattern, residuals_);
  Linearization out;
  out.hessian = pattern.lower;
  std::copy(fast.hessian_values.begin(), fast.hessian_values.end(), out.hessian.valuePtr());
  out.gradient = fast.gradient;
  out.cost = fast.cost;
  out.used = fast.used;
  return out;
}

SolverSummary Problem::Solve(const SolverOptions& options) {
  SolverSummary summary;
  const int num_columns = AssignColumns();
  if (num_columns == 0) {
    summary.initial_cost = summary.final_cost = Cost(&summary.residuals_used);
    summary.converged = true;
    return summary;
  }

  // Build sparsity pattern and run symbolic LDLT ordering ONCE for all iterations.
  HessianPattern pattern = HessianPattern::Build(num_columns, residuals_);
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> solver;
  solver.analyzePattern(pattern.lower);

  Eigen::SparseMatrix<double> damped = pattern.lower;
  double* damped_vals = damped.valuePtr();
  const int nnz = static_cast<int>(damped.nonZeros());

  double lambda = options.initial_lambda;
  FastLinearization linear = LinearizeFast(pattern, residuals_);
  summary.initial_cost = linear.cost;
  double cost = linear.cost;

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    summary.iterations = iteration + 1;

    // Marquardt damping in O(nnz) copy + O(N) diagonal update (no reallocation or binary search).
    std::copy(linear.hessian_values.begin(), linear.hessian_values.end(), damped_vals);
    for (int i = 0; i < num_columns; ++i) {
      const int dp = pattern.diag_pos[i];
      const double d = linear.hessian_values[dp] > 0.0 ? linear.hessian_values[dp] : 1.0;
      damped_vals[dp] += lambda * d + 1e-12;
    }
    (void)nnz;

    solver.factorize(damped);
    if (solver.info() != Eigen::Success) {
      lambda *= 10.0;
      continue;
    }
    const VecX step = -solver.solve(linear.gradient);
    if (!step.allFinite()) {
      lambda *= 10.0;
      continue;
    }

    for (auto& block : blocks_) {
      block->Save();
      if (block->ActiveDim() == 0) continue;
      VecX delta = VecX::Zero(block->TangentDim());
      for (int k = 0; k < block->TangentDim(); ++k) {
        if (block->columns[k] >= 0) delta(k) = step(block->columns[k]);
      }
      block->Retract(delta);
    }

    const double new_cost = Cost();
    if (options.verbose) {
      std::printf("  iter %3d  cost %.6g -> %.6g  lambda %.2g\n", iteration, cost, new_cost,
                  lambda);
      std::fflush(stdout);
    }

    if (new_cost < cost) {
      const double decrease = (cost - new_cost) / std::max(cost, 1e-300);
      cost = new_cost;
      lambda = std::max(lambda / 3.0, 1e-12);
      linear = LinearizeFast(pattern, residuals_);
      if (decrease < options.relative_tolerance) {
        summary.converged = true;
        break;
      }
    } else {
      for (auto& block : blocks_) block->Restore();
      lambda *= 10.0;
      if (lambda > 1e12) {
        summary.converged = true;
        break;
      }
    }
  }

  summary.final_cost = Cost(&summary.residuals_used);
  return summary;
}

MatX Problem::Covariance(const std::vector<Block*>& blocks) {
  const int num_columns = AssignColumns();
  const HessianPattern pattern = HessianPattern::Build(num_columns, residuals_);
  const FastLinearization linear = LinearizeFast(pattern, residuals_);

  std::vector<int> wanted;
  for (const Block* block : blocks) {
    for (int column : block->columns) {
      if (column >= 0) wanted.push_back(column);
    }
  }
  if (wanted.empty()) return MatX();

  Eigen::SparseMatrix<double> hessian = pattern.lower;
  std::copy(linear.hessian_values.begin(), linear.hessian_values.end(), hessian.valuePtr());

  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> solver(hessian);
  if (solver.info() != Eigen::Success || !solver.vectorD().allFinite() ||
      solver.vectorD().minCoeff() <= 0) return MatX();

  MatX covariance(wanted.size(), wanted.size());
  bool ok = true;
  const int nw = static_cast<int>(wanted.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
  for (int j = 0; j < nw; ++j) {
    VecX unit = VecX::Zero(num_columns);
    unit(wanted[j]) = 1.0;
    const VecX column = solver.solve(unit);
    if (!column.allFinite()) {
#ifdef _OPENMP
#pragma omp critical(athena_covariance_error)
#endif
      { ok = false; }
      continue;
    }
    for (int i = 0; i < nw; ++i) covariance(i, j) = column(wanted[i]);
  }
  return ok ? covariance : MatX();
}

}  // namespace vio::calib

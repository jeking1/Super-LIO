#ifndef SLIDING_WINDOW_OPTIMIZER_H_
#define SLIDING_WINDOW_OPTIMIZER_H_

#include <deque>

#include "basic/alias.h"
#include "basic/Manifold.h"
#include "common/ds.h"
#include "lio/params.h"

namespace LI2Sup {

struct WindowState {
  double timestamp = 0.0;
  BASIC::SE3 pose;
  BASIC::SE3 lio_pose;
  BASIC::SE3 vo_pose;
  bool has_vo = false;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class SlidingWindowOptimizer {
public:
  using Ptr = std::shared_ptr<SlidingWindowOptimizer>;

  struct Options {
    int window_size = 10;
    double imu_position_weight = 1.0;
    double imu_rotation_weight = 1.0;
    double vo_position_weight = 5.0;
    double vo_rotation_weight = 5.0;
    int max_iterations = 5;
    double convergence_thresh = 1e-4;
  };

  SlidingWindowOptimizer(Options options = Options()) : options_(options) {}

  void AddKeyframe(const TrajectoryPoint& lio_tp,
                   const VOData* vo = nullptr);

  bool Optimize();

  BASIC::SE3 GetOptimizedPose() const;

  BASIC::SE3 GetInterpolatedOptimizedPose(double timestamp) const;

  NavState GetOptimizedNavState() const;

  size_t Size() const { return window_.size(); }

  void Reset();

  static BASIC::SE3 InterpolateSE3(const BASIC::SE3& T0, double t0,
                                   const BASIC::SE3& T1, double t1,
                                   double t_query);

private:
  void ComputeRelativeConstraint(
      const BASIC::SE3& T_i, const BASIC::SE3& T_j,
      const BASIC::SE3& T_meas_i, const BASIC::SE3& T_meas_j,
      double p_weight, double r_weight,
      BASIC::V6& residual, BASIC::M6& J_i, BASIC::M6& J_j);

  Options options_;
  std::deque<WindowState> window_;
};

}

#endif
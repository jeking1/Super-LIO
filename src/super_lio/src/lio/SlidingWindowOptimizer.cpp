#include "lio/SlidingWindowOptimizer.h"

using namespace BASIC;

namespace LI2Sup {

void SlidingWindowOptimizer::AddState(const NavState& state) {
  WindowState ws;
  ws.timestamp = state.timestamp;
  ws.pose = state.GetSE3();

  for (auto it = vo_buffer_.rbegin(); it != vo_buffer_.rend(); ++it) {
    if (std::abs(it->timestamp - state.timestamp) < 0.1) {
      ws.vo_pose = SE3(SO3(it->q.toRotationMatrix()), it->p);
      ws.has_vo = true;
      break;
    }
  }

  window_.push_back(ws);

  while ((int)window_.size() > options_.window_size) {
    window_.pop_front();
  }
}

void SlidingWindowOptimizer::AddVOObservation(const VOData& vo) {
  vo_buffer_.push_back(vo);

  for (auto& ws : window_) {
    if (!ws.has_vo && std::abs(ws.timestamp - vo.timestamp) < 0.1) {
      ws.vo_pose = SE3(SO3(vo.q.toRotationMatrix()), vo.p);
      ws.has_vo = true;
    }
  }

  while (vo_buffer_.size() > options_.window_size * 3) {
    vo_buffer_.pop_front();
  }
}

void SlidingWindowOptimizer::ComputeRelativeConstraint(
    const SE3& T_i, const SE3& T_j,
    const SE3& T_meas_i, const SE3& T_meas_j,
    double p_weight, double r_weight,
    V6& residual, M6& J_i, M6& J_j) {

  SE3 dT_meas = T_meas_i.inverse() * T_meas_j;
  SE3 dT_pred = T_i.inverse() * T_j;

  SE3 error_SE3 = dT_meas.inverse() * dT_pred;
  V6 error_vec = error_SE3.log_vee();

  V6 weighted_residual;
  weighted_residual.head<3>() = r_weight * error_vec.head<3>();
  weighted_residual.tail<3>() = p_weight * error_vec.tail<3>();
  residual = weighted_residual;

  M6 Ad_Tj_inv_Ti = (dT_pred.inverse()).adjoint();

  J_i.topLeftCorner<3,3>() = -r_weight * Ad_Tj_inv_Ti.topLeftCorner<3,3>();
  J_i.topRightCorner<3,3>() = -r_weight * Ad_Tj_inv_Ti.topRightCorner<3,3>();
  J_i.bottomLeftCorner<3,3>() = -p_weight * Ad_Tj_inv_Ti.bottomLeftCorner<3,3>();
  J_i.bottomRightCorner<3,3>() = -p_weight * Ad_Tj_inv_Ti.bottomRightCorner<3,3>();

  J_j = M6::Identity();
  J_j.topLeftCorner<3,3>() *= r_weight;
  J_j.topRightCorner<3,3>() *= r_weight;
  J_j.bottomLeftCorner<3,3>() *= p_weight;
  J_j.bottomRightCorner<3,3>() *= p_weight;
}

bool SlidingWindowOptimizer::Optimize() {
  int n = (int)window_.size();
  if (n < 2) return false;

  int dim = n * 6;
  bool converged = false;

  for (int iter = 0; iter < options_.max_iterations && !converged; ++iter) {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(dim, dim);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);
    double total_cost = 0.0;

    for (int i = 0; i < n - 1; ++i) {
      V6 residual;
      M6 J_i, J_j;
      int idx_i = i * 6;
      int idx_j = (i + 1) * 6;

      ComputeRelativeConstraint(
          window_[i].pose, window_[i + 1].pose,
          window_[i].pose, window_[i + 1].pose,
          options_.imu_position_weight, options_.imu_rotation_weight,
          residual, J_i, J_j);

      total_cost += residual.squaredNorm();

      Eigen::Matrix<double, 6, 6> J_i_d = J_i.template cast<double>();
      Eigen::Matrix<double, 6, 6> J_j_d = J_j.template cast<double>();
      Eigen::Matrix<double, 6, 1> r_d = residual.template cast<double>();

      H.block<6, 6>(idx_i, idx_i) += J_i_d.transpose() * J_i_d;
      H.block<6, 6>(idx_i, idx_j) += J_i_d.transpose() * J_j_d;
      H.block<6, 6>(idx_j, idx_i) += J_j_d.transpose() * J_i_d;
      H.block<6, 6>(idx_j, idx_j) += J_j_d.transpose() * J_j_d;

      b.segment<6>(idx_i) -= J_i_d.transpose() * r_d;
      b.segment<6>(idx_j) -= J_j_d.transpose() * r_d;

      if (window_[i].has_vo && window_[i + 1].has_vo) {
        V6 vo_residual;
        M6 vo_J_i, vo_J_j;

        ComputeRelativeConstraint(
            window_[i].pose, window_[i + 1].pose,
            window_[i].vo_pose, window_[i + 1].vo_pose,
            options_.vo_position_weight, options_.vo_rotation_weight,
            vo_residual, vo_J_i, vo_J_j);

        total_cost += vo_residual.squaredNorm();

        Eigen::Matrix<double, 6, 6> vo_J_i_d = vo_J_i.template cast<double>();
        Eigen::Matrix<double, 6, 6> vo_J_j_d = vo_J_j.template cast<double>();
        Eigen::Matrix<double, 6, 1> vo_r_d = vo_residual.template cast<double>();

        H.block<6, 6>(idx_i, idx_i) += vo_J_i_d.transpose() * vo_J_i_d;
        H.block<6, 6>(idx_i, idx_j) += vo_J_i_d.transpose() * vo_J_j_d;
        H.block<6, 6>(idx_j, idx_i) += vo_J_j_d.transpose() * vo_J_i_d;
        H.block<6, 6>(idx_j, idx_j) += vo_J_j_d.transpose() * vo_J_j_d;

        b.segment<6>(idx_i) -= vo_J_i_d.transpose() * vo_r_d;
        b.segment<6>(idx_j) -= vo_J_j_d.transpose() * vo_r_d;
      }
    }

    int idx_0 = 0;
    double prior_weight = 100.0;
    H.block<6, 6>(idx_0, idx_0) += prior_weight * Eigen::Matrix<double, 6, 6>::Identity();

    double lambda = 0.1;
    for (int i = 0; i < dim; ++i) {
      H(i, i) += lambda;
    }

    Eigen::VectorXd dx = H.ldlt().solve(b);

    double max_dx = dx.lpNorm<Eigen::Infinity>();
    if (max_dx < options_.convergence_thresh) {
      converged = true;
    }

    for (int i = 0; i < n; ++i) {
      V6 update = dx.segment<6>(i * 6).cast<scalar>();
      window_[i].pose.update(update);
    }
  }

  return converged;
}

SE3 SlidingWindowOptimizer::GetOptimizedPose() const {
  if (window_.empty()) return SE3();
  return window_.back().pose;
}

NavState SlidingWindowOptimizer::GetOptimizedNavState() const {
  NavState state;
  if (window_.empty()) return state;
  const auto& last = window_.back();
  state.timestamp = last.timestamp;
  state.R = last.pose.so3();
  state.p = last.pose.t();
  return state;
}

void SlidingWindowOptimizer::Reset() {
  window_.clear();
  vo_buffer_.clear();
}

}
#pragma once

#include "drake/common/drake_copyable.h"
#include "drake/common/eigen_types.h"
#include <atomic>
#include <map>
#include <mutex>
#include <string>

namespace kalki {

class EstimatorContext {
public:
  EstimatorContext() = default;
  ~EstimatorContext() = default;

  void initialize(int position_size, int velocity_size, int actuator_size) {
    DRAKE_DEMAND(position_size > 0);
    DRAKE_DEMAND(velocity_size > 0);
    DRAKE_DEMAND(actuator_size > 0);
    estimated_positions_.setZero(position_size);
    estimated_velocities_.setZero(velocity_size);
    estimated_actuated_positions_.setZero(actuator_size);
    estimated_actuated_velocities_.setZero(actuator_size);
    estimated_external_torques_.setZero(velocity_size);
    estimated_cartesian_wrenches_.clear();
    valid_ = false;
  }

  void set_joint_state_estimates(const Eigen::VectorXd &q,
                                 const Eigen::VectorXd &v,
                                 const Eigen::VectorXd &q_actuated,
                                 const Eigen::VectorXd &v_actuated) {
    std::lock_guard<std::mutex> lock(mutex_);
    estimated_positions_ = q;
    estimated_velocities_ = v;
    estimated_actuated_positions_ = q_actuated;
    estimated_actuated_velocities_ = v_actuated;
    valid_ = true;
  }

  [[nodiscard]] const Eigen::VectorXd &positions() const noexcept {
    return estimated_positions_;
  }
  [[nodiscard]] const Eigen::VectorXd &velocities() const noexcept {
    return estimated_velocities_;
  }
  [[nodiscard]] const Eigen::VectorXd &actuated_positions() const noexcept {
    return estimated_actuated_positions_;
  }
  [[nodiscard]] const Eigen::VectorXd &actuated_velocities() const noexcept {
    return estimated_actuated_velocities_;
  }
  [[nodiscard]] const Eigen::VectorXd &external_torques() const noexcept {
    return estimated_external_torques_;
  }
  [[nodiscard]] bool valid() const noexcept { return valid_; }

  void set_external_torque_estimates(const Eigen::VectorXd &tau_ext) {
    std::lock_guard<std::mutex> lock(mutex_);
    estimated_external_torques_ = tau_ext;
  }

  /// Get the Cartesian wrench estimate at a specific frame (end-effector frame).
  /// @param frame_name Scoped frame name (e.g., "gen3::wrist_link").
  /// @return Wrench vector [τ_x, τ_y, τ_z, f_x, f_y, f_z] or zeros if not found.
  [[nodiscard]] Eigen::Matrix<double, 6, 1>
  cartesian_wrench(const std::string &frame_name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = estimated_cartesian_wrenches_.find(frame_name);
    if (it != estimated_cartesian_wrenches_.end()) {
      return it->second;
    }
    return Eigen::Matrix<double, 6, 1>::Zero();
  }

  /// Get all Cartesian wrench estimates (keyed by scoped frame name).
  [[nodiscard]] const std::map<std::string, Eigen::Matrix<double, 6, 1>> &
  cartesian_wrenches() const noexcept {
    return estimated_cartesian_wrenches_;
  }

  /// Set the Cartesian wrench estimates for all frames.
  void set_cartesian_wrench_estimates(
      const std::map<std::string, Eigen::Matrix<double, 6, 1>> &wrenches) {
    std::lock_guard<std::mutex> lock(mutex_);
    estimated_cartesian_wrenches_ = wrenches;
  }

private:
  Eigen::VectorXd estimated_positions_;
  Eigen::VectorXd estimated_velocities_;
  Eigen::VectorXd estimated_actuated_positions_;
  Eigen::VectorXd estimated_actuated_velocities_;
  Eigen::VectorXd estimated_external_torques_;
  std::map<std::string, Eigen::Matrix<double, 6, 1>> estimated_cartesian_wrenches_;
  std::atomic<bool> valid_{false};
  mutable std::mutex mutex_;
};

} // namespace kalki

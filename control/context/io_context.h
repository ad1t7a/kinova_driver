#pragma once

#include <map>
#include <string>
#include <vector>

#include "drake/common/eigen_types.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/math/spatial_algebra.h"
#include "drake/multibody/plant/multibody_plant.h"

namespace kalki {

enum class ControlMode { POSITION, VELOCITY, TORQUE };

class RobotSensorContext {
public:
  RobotSensorContext() = default;
  ~RobotSensorContext() = default;

  void
  initialize(std::map<drake::multibody::ModelInstanceIndex, int> default_size) {
    positions_.clear();
    velocities_.clear();
    accelerations_.clear();
    torques_.clear();
    control_modes_.clear();
    for (auto const &pair : default_size) {
      positions_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      velocities_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      accelerations_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      torques_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      control_modes_[pair.first] =
          std::vector<ControlMode>(pair.second, ControlMode::POSITION);
    }
    base_spatial_velocity_ =
        drake::multibody::SpatialVelocity<double>(drake::Vector6d::Zero());
    base_pose_ = drake::math::RigidTransformd::Identity();
    force_sensor_data_.setZero();
  }

  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> positions_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> velocities_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      accelerations_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> torques_;
  std::map<drake::multibody::ModelInstanceIndex, std::vector<ControlMode>>
      control_modes_;

  drake::math::RigidTransformd base_pose_;
  drake::multibody::SpatialVelocity<double> base_spatial_velocity_;

  drake::Vector6d force_sensor_data_;
  double timestamp_{0.0};
  // TODO(Aditya.Bhat): Maybe add GPIO and EStop related information here?
};

class ActuatorContext {
public:
  ActuatorContext() = default;
  ~ActuatorContext() = default;

  void
  initialize(std::map<drake::multibody::ModelInstanceIndex, int> default_size, int pos_size, int vel_size) {
    command_positions_.clear();
    command_velocities_.clear();
    command_accelerations_.clear();
    command_torques_.clear();
    command_gravity_torques_.clear();
    command_control_modes_.clear();
    for (auto const &pair : default_size) {
      command_positions_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      command_velocities_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      command_accelerations_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      command_torques_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      command_gravity_torques_[pair.first] = Eigen::VectorXd::Zero(pair.second);
      command_control_modes_[pair.first] =
          std::vector<ControlMode>(pair.second, ControlMode::POSITION);
    }
    commanded_positions_ = Eigen::VectorXd::Zero(pos_size);
    commanded_velocities_ = Eigen::VectorXd::Zero(vel_size);
  }

  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      command_positions_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      command_velocities_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      command_accelerations_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      command_torques_;
  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      command_gravity_torques_;
  std::map<drake::multibody::ModelInstanceIndex, std::vector<ControlMode>>
      command_control_modes_;
  Eigen::VectorXd commanded_positions_;
  Eigen::VectorXd commanded_velocities_;
};

class ActionChunkContext {
public:
  ActionChunkContext() = default;
  ~ActionChunkContext() = default;
  std::vector<drake::math::RigidTransformd> pose_chunks_;
  std::vector<double> gripper_width_chunks_;
};

class UserInputContext {
public:
  UserInputContext() = default;
  ~UserInputContext() = default;
  void initialize() {
    desired_poses_.clear();
    desired_gripper_widths_.clear();
  }
  void SetDesiredPose(const std::string& name,
                      const drake::math::RigidTransformd& X_WT) {
    desired_poses_[name] = X_WT;
  }
  std::string GetDesiredPlan() const {
    return desired_plan_;
  }
  void SetDesiredPlan(const std::string& plan_name) {
    desired_plan_ = plan_name;
  }
  std::string desired_plan_;
  std::map<std::string, ActionChunkContext> desired_action_chunk_poses_;
  std::map<std::string, drake::math::RigidTransformd> desired_poses_;
  std::map<std::string, double> desired_gripper_widths_;
};

class IOContext {
public:
  IOContext() = default;
  ~IOContext() = default;

  void initialize(
      std::map<drake::multibody::ModelInstanceIndex, int> default_sizes, int pos_size, int vel_size) {
    sensor_context_.initialize(default_sizes);
    actuator_context_.initialize(default_sizes, pos_size, vel_size);
    user_input_context_.initialize();
  }

  RobotSensorContext sensor_context_;
  ActuatorContext actuator_context_;
  UserInputContext user_input_context_;
};

} // namespace kalki
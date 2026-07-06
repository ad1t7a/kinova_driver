#pragma once

#include "control/context/estimator_context.h"
#include "control/context/io_context.h"
#include "drake/common/drake_copyable.h"
#include "drake/geometry/scene_graph.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/analysis/simulator.h"

namespace kalki {

class Controller {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(Controller);

  // Constructor
  Controller() = default;

  virtual ~Controller() = default;

  virtual void initialize(drake::multibody::MultibodyPlant<double> *plant,
                          drake::geometry::SceneGraph<double> *scene_graph);
  virtual void run_controller(const RobotSensorContext &sensors,
                              const EstimatorContext &estimator_context,
                              ActuatorContext *actuators) = 0;

  [[nodiscard]] const std::map<std::string, drake::math::RigidTransformd> &
  get_desired_poses() const noexcept {
    return desired_poses_;
  }

  [[nodiscard]] const std::map<std::string, drake::Vector6d> &
  get_desired_twists() const noexcept {
    return desired_twists_;
  }

  void set_desired_poses(
      std::map<std::string, drake::math::RigidTransformd> desired_poses) {
    desired_poses_ = desired_poses;
  }

  void
  set_desired_twists(std::map<std::string, drake::Vector6d> desired_twists) {
    desired_twists_ = desired_twists;
  }

  [[nodiscard]] std::optional<drake::math::RigidTransformd>
  get_desired_pose(std::string_view frame_name) const {
    const auto it = desired_poses_.find(std::string(frame_name));
    if (it != desired_poses_.end())
      return it->second;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<drake::Vector6d>
  get_desired_twist(std::string_view frame_name) const {
    const auto it = desired_twists_.find(std::string(frame_name));
    if (it != desired_twists_.end())
      return it->second;
    return std::nullopt;
  }

  void set_desired_pose(std::string frame_name,
                        drake::math::RigidTransformd X_WF) {
    desired_poses_[frame_name] = X_WF;
  }

  void set_desired_twist(std::string frame_name, drake::Vector6d V_WF) {
    desired_twists_[frame_name] = V_WF;
  }

  [[nodiscard]] const std::map<std::string, drake::math::RigidTransformd> &
  get_current_poses() const noexcept {
    return current_poses_;
  }
  [[nodiscard]] const std::map<std::string, drake::Vector6d> &
  get_current_twists() const noexcept {
    return current_twists_;
  }

  [[nodiscard]] std::optional<drake::math::RigidTransformd>
  get_current_pose(std::string_view frame_name) const {
    const auto it = current_poses_.find(std::string(frame_name));
    if (it != current_poses_.end())
      return it->second;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<drake::Vector6d>
  get_current_twist(std::string_view frame_name) const {
    const auto it = current_twists_.find(std::string(frame_name));
    if (it != current_twists_.end())
      return it->second;
    return std::nullopt;
  }

  void set_control_mode(ControlMode mode) { mode_ = mode; }

  void update_state();

  drake::math::RigidTransformd GetCurrentPose(const std::string &frame_name);
  drake::Vector6d GetCurrentTwist(const std::string &frame_name);

  [[nodiscard]] long long get_timestamp() const noexcept { return timestamp_; }

  [[nodiscard]] drake::multibody::MultibodyPlant<double>* get_plant() noexcept {
    return plant_;
  }

  [[nodiscard]] drake::geometry::SceneGraph<double>* get_scene_graph() noexcept {
    return scene_graph_;
  }

protected:
  void ComputeForwardDynamics(
      const EstimatorContext &estimator_context,
      std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> &torques_,
      std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
          &velocities_,
      std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
          &positions_,
      Eigen::VectorXd &full_positions, Eigen::VectorXd &full_velocities,
      const double timestep = 0.005);

  drake::multibody::MultibodyPlant<double> *plant_;
  drake::geometry::SceneGraph<double> *scene_graph_;
  std::unique_ptr<drake::systems::Simulator<double>> simulator_;
  ControlMode mode_;

  std::map<std::string, drake::math::RigidTransformd> desired_poses_;
  std::map<std::string, drake::Vector6d> desired_twists_;
  std::map<std::string, drake::math::RigidTransformd> current_poses_;
  std::map<std::string, drake::Vector6d> current_twists_;

  long long timestamp_;
  int num_q_;
  int num_v_;
  int num_u_;
};
} // namespace kalki
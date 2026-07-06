#include "control/controllers/controller.h"

namespace kalki {
void Controller::initialize(drake::multibody::MultibodyPlant<double> *plant,
                            drake::geometry::SceneGraph<double> *scene_graph) {
  plant_ = plant;
  scene_graph_ = scene_graph;
  num_q_ = plant_->num_positions();
  num_v_ = plant_->num_velocities();
  num_u_ = plant_->num_actuators();
  simulator_ = std::make_unique<drake::systems::Simulator<double>>(
      *plant_, plant_->CreateDefaultContext());
  ;
  simulator_->Initialize();
  simulator_->set_publish_every_time_step(true);
}

void Controller::update_state() {
  const drake::systems::Context<double> &root = simulator_->get_context();
  const drake::systems::Context<double> &plant_context =
      plant_->GetMyContextFromRoot(root);
  for (auto &[model_instance_frame_name, pose] : desired_poses_) {
    drake::multibody::ScopedName scoped_name =
        drake::multibody::ScopedName::Parse(model_instance_frame_name);
    const auto &F = plant_->GetFrameByName(
        scoped_name.get_element(),
        plant_->GetModelInstanceByName(scoped_name.get_namespace()));
    current_poses_[model_instance_frame_name] =
        plant_->CalcRelativeTransform(plant_context, plant_->world_frame(), F);
    
    Eigen::Matrix<double, 6, Eigen::Dynamic> J_F(6, plant_->num_velocities());
    plant_->CalcJacobianSpatialVelocity(
        plant_context,
        drake::multibody::JacobianWrtVariable::kV,
        F,
        Eigen::Vector3d::Zero(),
        plant_->world_frame(),
        plant_->world_frame(),
        &J_F);
    const Eigen::Matrix<double, 6, 1> V_F_W = J_F * plant_->GetVelocities(plant_context);
    current_twists_[model_instance_frame_name] = V_F_W;
  }
}

drake::math::RigidTransformd
Controller::GetCurrentPose(const std::string &frame_name) {
  drake::systems::Context<double> &root = simulator_->get_mutable_context();
  drake::systems::Context<double> &plant_context =
      plant_->GetMyMutableContextFromRoot(&root);
  drake::multibody::ScopedName scoped_name =
      drake::multibody::ScopedName::Parse(frame_name);
  const auto &F = plant_->GetFrameByName(
      scoped_name.get_element(),
      plant_->GetModelInstanceByName(scoped_name.get_namespace()));
  return plant_->CalcRelativeTransform(plant_context, plant_->world_frame(), F);
}

drake::Vector6d Controller::GetCurrentTwist(const std::string &frame_name) {
  drake::systems::Context<double> &root = simulator_->get_mutable_context();
  drake::systems::Context<double> &plant_context =
      plant_->GetMyMutableContextFromRoot(&root);
  drake::multibody::ScopedName scoped_name =
      drake::multibody::ScopedName::Parse(frame_name);
  const auto &F = plant_->GetFrameByName(
      scoped_name.get_element(),
      plant_->GetModelInstanceByName(scoped_name.get_namespace()));
  Eigen::Matrix<double, 6, Eigen::Dynamic> J_F(6, plant_->num_velocities());
  plant_->CalcJacobianSpatialVelocity(
      plant_context,
      drake::multibody::JacobianWrtVariable::kV,
      F,
      Eigen::Vector3d::Zero(),
      plant_->world_frame(),
      plant_->world_frame(),
      &J_F);
  const Eigen::Matrix<double, 6, 1> V_F_W = J_F * plant_->GetVelocities(plant_context);
  return V_F_W;
}
void Controller::ComputeForwardDynamics(
    const EstimatorContext &estimator_context,
    std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> &torques_,
    std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> &velocities,
    std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd> &positions,
    Eigen::VectorXd &full_positions, Eigen::VectorXd &full_velocities,
    const double timestep) {
  // Reset the simulator with a fresh context to avoid time accumulation issues
  // that can confuse the contact solver.
  simulator_ = std::make_unique<drake::systems::Simulator<double>>(
      *plant_, plant_->CreateDefaultContext());
  simulator_->Initialize();

  drake::systems::Context<double> &root = simulator_->get_mutable_context();
  drake::systems::Context<double> &plant_context =
      plant_->GetMyMutableContextFromRoot(&root);

  // Set plant state first
  plant_->SetPositions(&plant_context, estimator_context.positions());
  plant_->SetVelocities(&plant_context, estimator_context.velocities());

  // Connect plant geometry poses to scene graph for contact queries
  auto sim_scene_ctx = scene_graph_->CreateDefaultContext();
  const auto& poses_port = plant_->get_geometry_pose_output_port();
  auto poses_value = poses_port.Allocate();
  poses_port.Calc(plant_context, poses_value.get());
  scene_graph_->get_source_pose_port(plant_->get_source_id().value())
      .FixValue(sim_scene_ctx.get(), *poses_value);

  const auto &query_object =
      scene_graph_->get_query_output_port()
          .Eval<drake::geometry::QueryObject<double>>(*sim_scene_ctx);
  plant_->get_geometry_query_input_port().FixValue(&plant_context,
                                                   query_object);

  Eigen::VectorXd u(num_u_);
  u.setZero();
  for (auto &pair : torques_) {
    plant_->SetActuationInArray(pair.first, pair.second, &u);
  }

  const Eigen::MatrixXd B = plant_->MakeActuationMatrix();
  const Eigen::VectorXd tau_g =
      plant_->CalcGravityGeneralizedForces(plant_context);
  Eigen::VectorXd Cv = Eigen::VectorXd::Zero(num_v_);
  plant_->CalcBiasTerm(plant_context, &Cv);
  const Eigen::VectorXd u_comp = u - B.transpose() * tau_g - B.transpose() * Cv;

  plant_->get_actuation_input_port().FixValue(&plant_context, u_comp);
  simulator_->AdvanceTo(timestep);

  Eigen::VectorXd q_next = plant_->GetPositions(plant_context);
  Eigen::VectorXd v_next = plant_->GetVelocities(plant_context);

  full_positions = q_next;
  full_velocities = v_next;

  Eigen::VectorXd v_act = B.transpose() * v_next;
  Eigen::VectorXd q_act(plant_->num_actuators());
  for (int i = 0; i < plant_->num_actuators(); ++i) {
    const auto &act =
        plant_->get_joint_actuator(drake::multibody::JointActuatorIndex(i));
    const auto &joint = act.joint();
    q_act[i] = q_next[joint.position_start()];
  }
  for (drake::multibody::ModelInstanceIndex i(0);
       i < plant_->num_model_instances(); ++i) {
    auto model_name = plant_->GetModelInstanceName(i);
    if (model_name == "WorldModelInstance" ||
        model_name == "DefaultModelInstance" ||
        plant_->num_actuated_dofs(i) == 0) {
      continue;
    }
    positions[i] = plant_->GetActuationFromArray(i, q_act);
    velocities[i] = plant_->GetActuationFromArray(i, v_act);
  }
}

} // namespace kalki
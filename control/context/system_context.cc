
#include "control/context/system_context.h"

#include "drake/common/text_logging.h"

#include <iostream>

namespace kalki {
namespace {

void AddGround(drake::multibody::MultibodyPlant<double> *plant) {
  using drake::geometry::Box;
  using drake::geometry::ProximityProperties;
  using drake::math::RigidTransformd;

  constexpr double kSize = 100.0;
  constexpr double kThick = 0.05;
  // Use a large, thin box (top surface at z = 0) rather than a HalfSpace.
  // ComputeSignedDistancePairwiseClosestPoints() does not support HalfSpace
  // geometry, so the floor must be a finite shape for the controller to
  // avoid it.
  const RigidTransformd X_WG(Eigen::Vector3d(0, 0, -kThick / 2.0));
  ProximityProperties props; // empty is fine for point contact
  plant->RegisterCollisionGeometry(plant->world_body(), X_WG,
                                   Box(kSize, kSize, kThick), "ground_collision",
                                   props);

  // Use the overload taking Vector4<double> (r,g,b,a).
  plant->RegisterVisualGeometry(plant->world_body(), X_WG,
                                Box(kSize, kSize, kThick), "ground_visual",
                                Eigen::Vector4d(0.6, 0.6, 0.6, 1.0));
}
} // namespace

SystemContext& SystemContext::instance() noexcept {
    static SystemContext instance;
    return instance;
}

void SystemContext::initialize(std::string package_xml_path,
                               std::string model_yaml_path, bool simulated) {
  // Load the multibody plant and scene graph.
  plant_.RegisterAsSourceForSceneGraph(&scene_graph_);
  drake::multibody::Parser parser(&plant_, &scene_graph_);
  parser.package_map().AddPackageXml(package_xml_path);

  drake::yaml::LoadYamlOptions opts;
  opts.allow_yaml_with_no_cpp = true;
  opts.allow_cpp_with_no_yaml = true;
  const drake::multibody::parsing::ModelDirectives directives =
      drake::yaml::LoadYamlFile<drake::multibody::parsing::ModelDirectives>(
          std::string(model_yaml_path),
          /*child_name=*/std::nullopt,
          /*defaults=*/std::nullopt,
          /*options=*/std::optional{opts});

  drake::multibody::parsing::ProcessModelDirectives(directives, &parser);

  AddGround(&plant_);
  plant_.Finalize();

  std::map<drake::multibody::ModelInstanceIndex, int> default_sizes_;
  for (drake::multibody::ModelInstanceIndex i(0);
       i < plant_.num_model_instances(); ++i) {
    auto model_name = plant_.GetModelInstanceName(i);
    if (model_name == "WorldModelInstance" ||
        model_name == "DefaultModelInstance") {
      continue;
    }
    if (plant_.num_actuated_dofs(i) == 0) {
      continue;
    }
    default_sizes_[i] = plant_.num_actuated_dofs(i);
  }
  io_context_.initialize(default_sizes_, plant_.num_positions(),
                         plant_.num_velocities());

  estimator_context_.initialize(plant_.num_positions(), plant_.num_velocities(),
                                plant_.num_actuators());

  // Detect the base: find the joint attached to the world and check whether
  // it is welded (fixed base) or not (floating base).
  for (int i = 0; i < plant_.num_joints(); ++i) {
    const auto& joint = plant_.get_joint(drake::multibody::JointIndex(i));
    if (&joint.parent_body() == &plant_.world_body()) {
      base_model_instance_name_ =
          plant_.GetModelInstanceName(joint.model_instance());
      base_frame_name_ = joint.child_body().name();
      floating_base_ = (joint.type_name() != "weld");
      break;
    }
  }

  // Initialize positions from plant's default context (includes default_free_body_pose).
  auto default_context = plant_.CreateDefaultContext();
  Eigen::VectorXd default_positions = plant_.GetPositions(*default_context);
  Eigen::VectorXd default_velocities = plant_.GetVelocities(*default_context);

  experimental_full_positions_ = default_positions;
  experimental_full_velocities_ = default_velocities;

  // Compute actuated positions for estimator initialization.
  Eigen::MatrixXd B = plant_.MakeActuationMatrix();
  Eigen::VectorXd v_act = B.transpose() * default_velocities;
  Eigen::VectorXd q_act(plant_.num_actuators());
  for (int i = 0; i < plant_.num_actuators(); ++i) {
    const auto& act =
        plant_.get_joint_actuator(drake::multibody::JointActuatorIndex(i));
    const auto& joint = act.joint();
    q_act[i] = default_positions[joint.position_start()];
  }
  estimator_context_.set_joint_state_estimates(default_positions,
                                               default_velocities, q_act, v_act);

  // Initialize base pose for floating base robots.
  if (floating_base_) {
    const auto& body = plant_.GetBodyByName(
        base_frame_name_, plant_.GetModelInstanceByName(base_model_instance_name_));
    io_context_.sensor_context_.base_pose_ =
        plant_.GetFreeBodyPose(*default_context, body);
    io_context_.sensor_context_.base_spatial_velocity_ =
        drake::multibody::SpatialVelocity<double>(drake::Vector6d::Zero());
  }

  // Initialize sensor context positions/velocities per model instance.
  for (const auto& [mi, size] : default_sizes_) {
    Eigen::VectorXd mi_positions = plant_.GetActuationFromArray(mi, q_act);
    Eigen::VectorXd mi_velocities = plant_.GetActuationFromArray(mi, v_act);
    io_context_.sensor_context_.positions_[mi] = mi_positions;
    io_context_.sensor_context_.velocities_[mi] = mi_velocities;
  }

  simulated_ = simulated;
}
}

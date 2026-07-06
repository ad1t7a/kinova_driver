// Single Kinova Gen3 arm torque control.
//
// Threads:
//   robot      - 1 kHz hardware exchange with the arm (or simulator thread
//                when --simulated).
//   estimator  - assembles plant-ordered joint state estimates from the raw
//                per-model-instance sensor data.
//   controller - primitive runner + multi-objective controller producing
//                joint torque commands.
//   visualize  - meshcat visualization.
//   console    - minimal keyboard interface.
//
// Once all subsystems report ready, the arm is switched to low-level torque
// control and torque commands (minus the gravity component, which the arm
// compensates internally) are streamed.

#include "control/context/system_context.h"

#include "control/controllers/multiobjective_controller.h"
#include "control/primitives/primitive_runner.h"

#include "control/drivers/kinova_gen3_arm.h"
#include "drake/geometry/meshcat.h"
#include "drake/geometry/meshcat_params.h"
#include "drake/systems/analysis/simulator.h"
#include "tools/cpp/runfiles/runfiles.h"

#include <gflags/gflags.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <poll.h>
#include <ranges>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>
#include <unordered_set>
#include <vector>

#include <cerrno>
#include <cstring>
#include <pthread.h>
#include <sched.h>

DEFINE_bool(simulated, true,
            "Run against the Drake simulator instead of real hardware. Pass "
            "--nosimulated to control physical hardware.");

DEFINE_string(ip, "192.168.2.40", "IP address of the Kinova Gen3 arm.");

// Conversion between the gripper actuator position in the URDF (meters) and
// the Kinova gripper command scale (0 = open, 100 = closed).
constexpr double kGripperUrdfPerKinova = 0.007246;

void SignalHandler(int signal) {
  if (signal == SIGINT || signal == SIGTERM) {
    drake::log()->info("Received signal {}, shutting down...", signal);
    kalki::SystemContext::instance().set_running(false);
  }
}

constexpr int kRobotCpu = 1;
constexpr int kRobotPrio = 80;
constexpr int kCtrlPrio  = 70;
constexpr int kEstPrio   = 65;

void SetThreadRealtimePriority(std::jthread& t,
                               int policy,
                               int priority,
                               std::string_view name) {
#if defined(__linux__)
  pthread_t handle = t.native_handle();

  sched_param sch{};
  sch.sched_priority = priority;
  int ret = pthread_setschedparam(handle, policy, &sch);
  if (ret != 0) {
    drake::log()->warn(
        "Failed to set RT priority for thread '{}': {} ({})",
        name, strerror(ret), ret);
  } else {
    drake::log()->info(
        "Set RT priority for thread '{}' to policy={}, priority={}",
        name, policy, priority);
  }
#else
  drake::log()->info(
      "SetThreadRealtimePriority: not supported on this OS for thread '{}'",
      name);
  (void)t;
  (void)policy;
  (void)priority;
#endif
}

void SetThreadCpuAffinity(std::jthread& t, int cpu, std::string_view name) {
#if defined(__linux__)
  pthread_t handle = t.native_handle();

  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  CPU_SET(cpu, &cpuset);  // cpu is 0-based index

  int ret = pthread_setaffinity_np(handle, sizeof(cpu_set_t), &cpuset);
  if (ret != 0) {
    drake::log()->warn(
        "Failed to set CPU affinity for thread '{}' to CPU {}: {} ({})",
        name, cpu, strerror(ret), ret);
  } else {
    drake::log()->info(
        "Pinned thread '{}' to CPU {}",
        name, cpu);
  }
#else
  drake::log()->info(
      "SetThreadCpuAffinity: not supported on this OS for thread '{}' (cpu={})",
      name, cpu);
  (void)t;
  (void)cpu;
#endif
}

[[nodiscard]]
auto CollectGeometryIds(
    const drake::geometry::SceneGraphInspector<double> &inspector,
    drake::geometry::Role role)
    -> std::unordered_set<drake::geometry::GeometryId> {
  using drake::geometry::GeometryId;
  using drake::geometry::Role;

  const auto has_role = [&](GeometryId id) {
    switch (role) {
    case Role::kIllustration:
      return inspector.GetIllustrationProperties(id) != nullptr;
    case Role::kProximity:
      return inspector.GetProximityProperties(id) != nullptr;
    default:
      return false;
    }
  };
  auto id_view = inspector.GetAllGeometryIds() | std::views::filter(has_role);
  std::unordered_set<GeometryId> out;
  out.reserve(inspector.GetAllGeometryIds().size());
  for (GeometryId i : id_view)
    out.insert(i);
  return out;
}

void SendGeometryOnceToMeshcat(
    const drake::geometry::SceneGraphInspector<double> &inspector,
    const std::unordered_set<drake::geometry::GeometryId> &geom_ids,
    drake::geometry::Role role, drake::geometry::Meshcat *meshcat,
    const std::string &root_path) {
  for (const drake::geometry::GeometryId id : geom_ids) {
    const std::string path = root_path + "/" + std::to_string(id.get_value());
    if (meshcat->HasPath(path))
      continue;

    const drake::geometry::Shape &shape = inspector.GetShape(id);
    drake::geometry::Rgba rgba{0.8, 0.8, 0.8, 1.0};
    if (role == drake::geometry::Role::kIllustration) {
      if (const auto *props = inspector.GetIllustrationProperties(id)) {
        if (props->HasProperty("phong", "diffuse")) {
          rgba = props->GetProperty<drake::geometry::Rgba>("phong", "diffuse");
        }
      }
    } else if (role == drake::geometry::Role::kProximity) {
      // Semi-transparent orange for collision geometry
      rgba = drake::geometry::Rgba{1.0, 0.6, 0.0, 0.7};
    }
    meshcat->SetObject(path, shape, rgba);
  }
}

void UpdateTransformsToMeshcat(
    const drake::geometry::QueryObject<double> &query_object,
    const std::unordered_set<drake::geometry::GeometryId> &geom_ids,
    drake::geometry::Meshcat *meshcat, std::string_view root_path) {
  using drake::geometry::GeometryId;
  for (const GeometryId id : geom_ids) {
    const auto X_WG = query_object.GetPoseInWorld(id);
    const std::string path =
        std::string(root_path) + "/" + std::to_string(id.get_value());
    if (meshcat->HasPath(path))
      meshcat->SetTransform(path, X_WG);
  }
}

void thread_visualize(int thread_id) {
    drake::log()->info(" Thread {} for visualization created.", thread_id);
    kalki::SystemContext& sys_ctx = kalki::SystemContext::instance();

    drake::geometry::MeshcatParams params;
    params.port = 1024;
    drake::geometry::Meshcat meshcat(params);
    drake::log()->info("Meshcat URL: {}", meshcat.web_url());
    auto plant_context = sys_ctx.plant_.CreateDefaultContext();
    auto scene_context = sys_ctx.scene_graph_.CreateDefaultContext();

    const auto &poses_port = sys_ctx.plant_.get_geometry_pose_output_port();
    auto poses_value = poses_port.Allocate();
    poses_port.Calc(*plant_context, poses_value.get());
    sys_ctx.scene_graph_
        .get_source_pose_port(sys_ctx.plant_.get_source_id().value())
        .FixValue(scene_context.get(), *poses_value);

    // Inspector + send shapes.
    const auto &query_object =
        sys_ctx.scene_graph_.get_query_output_port()
            .Eval<drake::geometry::QueryObject<double>>(*scene_context);
    const auto &inspector = query_object.inspector();
    auto geom_ids =
        CollectGeometryIds(inspector, drake::geometry::Role::kIllustration);
    SendGeometryOnceToMeshcat(inspector, geom_ids,
                              drake::geometry::Role::kIllustration, &meshcat,
                              {"illustration"});
    while (sys_ctx.running() && sys_ctx.estimator_context_.valid() == false) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    auto wall_start = std::chrono::steady_clock::now();
    double sim_time_start = sys_ctx.sim_time_.load(std::memory_order_relaxed);
    while (sys_ctx.running()) {
      // Visualization loop
      if (sys_ctx.simulated()) {
        sys_ctx.plant_.SetPositions(plant_context.get(),
                                    sys_ctx.experimental_full_positions_);
      } else {
        sys_ctx.plant_.SetPositions(plant_context.get(),
                                    sys_ctx.estimator_context_.positions());
      }

      poses_port.Calc(*plant_context, poses_value.get());
      sys_ctx.scene_graph_
          .get_source_pose_port(sys_ctx.plant_.get_source_id().value())
          .FixValue(scene_context.get(), *poses_value);
      const auto &query_object =
          sys_ctx.scene_graph_.get_query_output_port()
              .Eval<drake::geometry::QueryObject<double>>(*scene_context);

      UpdateTransformsToMeshcat(query_object, geom_ids, &meshcat,
                                {"illustration"});

      // Compute and publish realtime rate.
      auto wall_now = std::chrono::steady_clock::now();
      double wall_elapsed =
          std::chrono::duration<double>(wall_now - wall_start).count();
      double sim_elapsed =
          sys_ctx.sim_time_.load(std::memory_order_relaxed) - sim_time_start;
      if (wall_elapsed > 0.0) {
        meshcat.SetRealtimeRate(sim_elapsed / wall_elapsed);
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(32));
    }
}

void thread_controller(int thread_id) {
    drake::log()->info(" Thread {} for controller created.", thread_id);

    kalki::SystemContext &sys_ctx = kalki::SystemContext::instance();

    kalki::StateContext state_context;
    state_context.sensors_ = &(sys_ctx.io_context_.sensor_context_);
    state_context.estimator_ = &(sys_ctx.estimator_context_);
    state_context.user_inputs_ = &(sys_ctx.io_context_.user_input_context_);
    state_context.scene_graph_ = &(sys_ctx.scene_graph_);

    kalki::CommandContext command_context;
    command_context.actuators_ = &(sys_ctx.io_context_.actuator_context_);
    while (sys_ctx.running() && !sys_ctx.robot_initialized_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    while (sys_ctx.running() && sys_ctx.estimator_context_.valid() == false) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    while (sys_ctx.running()) {
      {
        std::lock_guard lk_io(sys_ctx.io_mutex);
        sys_ctx.primitive_runner_->execute(state_context, &command_context);
        dynamic_cast<kalki::MultiObjectiveController *>(
            sys_ctx.primitive_runner_->GetController())
            ->run_controller(sys_ctx.io_context_.sensor_context_,
                             sys_ctx.estimator_context_,
                             &sys_ctx.io_context_.actuator_context_);
      }
      sys_ctx.controller_initialized_ = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Assembles plant-ordered joint state estimates from per-model-instance
// sensor data. The Robotiq gripper is underactuated (1 actuator, 6 joints),
// so its actuator value fans out to all of its joint positions.
void thread_estimator(int thread_id) {
  drake::log()->info(" Thread {} for estimator created.", thread_id);
  kalki::SystemContext &sys_ctx = kalki::SystemContext::instance();

  while (sys_ctx.running() && !sys_ctx.robot_initialized_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  auto plant_context = sys_ctx.plant_.CreateDefaultContext();

  while (sys_ctx.running()) {
    {
      std::lock_guard lk(sys_ctx.io_mutex);
      const auto &sensors = sys_ctx.io_context_.sensor_context_;
      for (const auto &[mi, positions] : sensors.positions_) {
        const auto &mi_name = sys_ctx.plant_.GetModelInstanceName(mi);
        const auto &velocities = sensors.velocities_.at(mi);
        if (mi_name == "gripper") {
          const int nq = sys_ctx.plant_.num_positions(mi);
          const int nv = sys_ctx.plant_.num_velocities(mi);
          sys_ctx.plant_.SetPositions(
              plant_context.get(), mi,
              Eigen::VectorXd::Constant(nq, positions[0]));
          sys_ctx.plant_.SetVelocities(
              plant_context.get(), mi,
              Eigen::VectorXd::Constant(nv, velocities[0]));
        } else {
          sys_ctx.plant_.SetPositions(plant_context.get(), mi, positions);
          sys_ctx.plant_.SetVelocities(plant_context.get(), mi, velocities);
        }
      }
    }

    Eigen::VectorXd q_full = sys_ctx.plant_.GetPositions(*plant_context);
    Eigen::VectorXd v_full = sys_ctx.plant_.GetVelocities(*plant_context);
    Eigen::MatrixXd B = sys_ctx.plant_.MakeActuationMatrix();
    Eigen::VectorXd v_act = B.transpose() * v_full;
    Eigen::VectorXd q_act(sys_ctx.plant_.num_actuators());
    for (int i = 0; i < sys_ctx.plant_.num_actuators(); ++i) {
      const auto &act = sys_ctx.plant_.get_joint_actuator(
          drake::multibody::JointActuatorIndex(i));
      const auto &joint = act.joint();
      q_act[i] = q_full[joint.position_start()];
    }
    sys_ctx.estimator_context_.set_joint_state_estimates(q_full, v_full, q_act,
                                                         v_act);

    sys_ctx.estimator_initialized_ = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

// Helper to check if stdin has data available (with timeout)
bool StdinHasData(int timeout_ms) {
  struct pollfd fds;
  fds.fd = STDIN_FILENO;
  fds.events = POLLIN;
  return poll(&fds, 1, timeout_ms) > 0 && (fds.revents & POLLIN);
}

void thread_console(int thread_id) {
    drake::log()->info(" Thread {} for console created.", thread_id);
    kalki::SystemContext &sys_ctx = kalki::SystemContext::instance();
    while (sys_ctx.running()) {
      drake::log()->info(" Input command ('c' hold, 'h' home): ");

      // Wait for input with timeout so we can check running() periodically
      while (sys_ctx.running() && !StdinHasData(500)) {
        // Keep waiting
      }
      if (!sys_ctx.running()) break;

      std::string input;
      getline(std::cin, input);
      if (!sys_ctx.running()) break;

      if (input == "c") {
        drake::log()->info("Cancelling; returning to Hold...");
        {
          std::lock_guard lk(sys_ctx.io_mutex);
          sys_ctx.primitive_runner_->TerminateCurrentPrimitive();
          sys_ctx.primitive_runner_->ClearPrimitiveSequence();
          sys_ctx.primitive_runner_->AddToSequence("Hold");
        }
      } else if (input == "h") {
        drake::log()->info("Enqueueing Home...");
        {
          std::lock_guard lk(sys_ctx.io_mutex);
          sys_ctx.primitive_runner_->AddToSequence("Home");
        }
      } else {
        drake::log()->info(" Unknown command.");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
}

void thread_robot(int thread_id, kalki::hardware::KinovaGen3Arm* arm,
                  drake::multibody::ModelInstanceIndex arm_mi,
                  std::optional<drake::multibody::ModelInstanceIndex> gripper_mi) {
  try {
    drake::log()->info(" Thread {} for robot created.", thread_id);
    DRAKE_DEMAND(arm != nullptr);

    kalki::SystemContext& sys_ctx = kalki::SystemContext::instance();
    Eigen::VectorXd q_meas(arm->num_actuators());
    Eigen::VectorXd v_meas(arm->num_actuators());
    Eigen::VectorXd q_cmd(arm->num_actuators());
    Eigen::VectorXd tau_cmd(arm->num_actuators());

    while (sys_ctx.running()) {
      double gripper_pos_meas{0.0};
      arm->GetJointPositions(&q_meas, &gripper_pos_meas);
      arm->GetJointVelocities(&v_meas);
      Eigen::VectorXd tau_meas(arm->num_actuators());
      arm->GetJointTorques(&tau_meas);
      {
        std::lock_guard lk(sys_ctx.io_mutex);
        sys_ctx.io_context_.sensor_context_.positions_[arm_mi]  = q_meas;
        sys_ctx.io_context_.sensor_context_.velocities_[arm_mi] = v_meas;
        sys_ctx.io_context_.sensor_context_.torques_[arm_mi]    = tau_meas;
      }

      if (gripper_mi.has_value()) {
        double gripper_pos = 0.0;
        double gripper_vel = 0.0;
        double gripper_current = 0.0;
        arm->GetGripperState(&gripper_pos, &gripper_vel);
        arm->GetGripperCurrent(&gripper_current);

        gripper_vel = 0.0;
        const double converted_pos = kGripperUrdfPerKinova * gripper_pos;
        {
          std::lock_guard lk(sys_ctx.io_mutex);
          sys_ctx.io_context_.sensor_context_.positions_[*gripper_mi] =
              Eigen::VectorXd::Constant(1, converted_pos);
          sys_ctx.io_context_.sensor_context_.velocities_[*gripper_mi] =
              Eigen::VectorXd::Constant(1, gripper_vel);
          // Gripper current in Amps - used as torque proxy for force-based grasping
          sys_ctx.io_context_.sensor_context_.torques_[*gripper_mi] =
              Eigen::VectorXd::Constant(1, gripper_current);
        }
      }
      sys_ctx.robot_initialized_ = true;

      if (!sys_ctx.estimator_context_.valid() ||
          !sys_ctx.controller_initialized_ ||
          !sys_ctx.estimator_initialized_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }

      bool has_cmd = false;
      double gripper_cmd = 0.0;
      {
        std::lock_guard lk(sys_ctx.io_mutex);
        auto& cmd_map =
            sys_ctx.io_context_.actuator_context_.command_positions_;
        auto& cmd_map_gravity =
            sys_ctx.io_context_.actuator_context_.command_gravity_torques_;
        auto& cmd_map_torques =
            sys_ctx.io_context_.actuator_context_.command_torques_;
        if (cmd_map_torques.find(arm_mi) != cmd_map_torques.end()) {
          tau_cmd = cmd_map_torques.find(arm_mi)->second - cmd_map_gravity[arm_mi];
          q_cmd = cmd_map.find(arm_mi)->second;
          has_cmd = true;
        }

        // Get commanded gripper position and convert to Kinova scale
        if (gripper_mi.has_value()) {
          auto it = cmd_map.find(*gripper_mi);
          if (it != cmd_map.end() && it->second.size() > 0) {
            double urdf_pos = it->second[0];
            gripper_cmd = urdf_pos / kGripperUrdfPerKinova;
            gripper_cmd = std::clamp(gripper_cmd, 0.0, 100.0);
          }
        }
      }
      if (has_cmd) {
        if (sys_ctx.torque_ctrl_initialized_) {
          arm->SetJointTorques(tau_cmd, q_cmd, gripper_cmd);
        } else {
          arm->SetJointPositions(q_cmd, gripper_cmd);
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  } catch (const std::exception& e) {
    drake::log()->error(
        "thread_robot({}): Unhandled exception: {}. Exiting robot thread.",
        thread_id, e.what());
  } catch (...) {
    drake::log()->error(
        "thread_robot({}): Unknown exception. Exiting robot thread.",
        thread_id);
  }
}

void thread_simulator(int thread_id) {
  drake::log()->info(" Thread {} for simulator created.", thread_id);
  kalki::SystemContext &sys_ctx = kalki::SystemContext::instance();
  auto sim_ctx = sys_ctx.plant_.CreateDefaultContext();
  drake::systems::Simulator<double> simulator(sys_ctx.plant_,
                                              std::move(sim_ctx));
  auto &sim_plant_context = simulator.get_mutable_context();
  simulator.Initialize();
  simulator.set_target_realtime_rate(1.0);
  simulator.set_publish_every_time_step(true);

  const auto &poses_out = sys_ctx.plant_.get_geometry_pose_output_port();
  const auto source_id = sys_ctx.plant_.get_source_id().value();
  const auto &sg_pose_in = sys_ctx.scene_graph_.get_source_pose_port(source_id);
  const auto &sg_query_out = sys_ctx.scene_graph_.get_query_output_port();
  auto poses_value = poses_out.Allocate();

  auto sim_scene_ctx = sys_ctx.scene_graph_.CreateDefaultContext();
  while (sys_ctx.running()) {
    // 1) Push plant’s geometry poses → SceneGraph
    poses_out.Calc(sim_plant_context, poses_value.get());
    sg_pose_in.FixValue(sim_scene_ctx.get(), *poses_value);

    // 2) Pull QueryObject from SceneGraph
    const auto &query_object =
        sg_query_out.Eval<drake::geometry::QueryObject<double>>(*sim_scene_ctx);

    // 3) Feed QueryObject → plant’s query input
    sys_ctx.plant_.get_geometry_query_input_port().FixValue(&sim_plant_context,
                                                            query_object);
    // Simulation loop
    Eigen::VectorXd commanded_torques =
        Eigen::VectorXd::Zero(sys_ctx.plant_.num_actuators());
    Eigen::VectorXd gravity_torques =
        Eigen::VectorXd::Zero(sys_ctx.plant_.num_actuators());
    {
      std::lock_guard lk_io(sys_ctx.io_mutex);
      for (const auto &[mi, values] :
           sys_ctx.io_context_.actuator_context_.command_torques_) {
        sys_ctx.plant_.SetActuationInArray(mi, values, &commanded_torques);

        sys_ctx.plant_.SetActuationInArray(
            mi,
            sys_ctx.io_context_.actuator_context_.command_gravity_torques_.at(
                mi),
            &gravity_torques);
      }
      sys_ctx.plant_.get_actuation_input_port().FixValue(
          &sim_plant_context, commanded_torques - gravity_torques);
    }
    simulator.AdvanceTo(sim_plant_context.get_time() + 0.001);
    sys_ctx.sim_time_.store(sim_plant_context.get_time(),
                            std::memory_order_relaxed);
    {
      std::lock_guard lk_io(sys_ctx.io_mutex);
      Eigen::VectorXd q_full = sys_ctx.plant_.GetPositions(sim_plant_context);
      Eigen::VectorXd v_full = sys_ctx.plant_.GetVelocities(sim_plant_context);
      sys_ctx.experimental_full_positions_ = q_full;
      sys_ctx.experimental_full_velocities_ = v_full;
      Eigen::MatrixXd B = sys_ctx.plant_.MakeActuationMatrix();
      Eigen::VectorXd v_act = B.transpose() * v_full;
      Eigen::VectorXd q_act(sys_ctx.plant_.num_actuators());
      for (int i = 0; i < sys_ctx.plant_.num_actuators(); ++i) {
        const auto &act = sys_ctx.plant_.get_joint_actuator(
            drake::multibody::JointActuatorIndex(i));
        const auto &joint = act.joint();
        q_act[i] = q_full[joint.position_start()];
      }

      for (auto const &pair : sys_ctx.io_context_.sensor_context_.positions_) {
        Eigen::VectorXd q_actuated =
            sys_ctx.plant_.GetActuationFromArray(pair.first, q_act);
        Eigen::VectorXd v_actuated =
            sys_ctx.plant_.GetActuationFromArray(pair.first, v_act);
        sys_ctx.io_context_.sensor_context_.positions_[pair.first] = q_actuated;
        sys_ctx.io_context_.sensor_context_.velocities_[pair.first] =
            v_actuated;
        // Feed commanded torques as measured torques in simulation
        Eigen::VectorXd tau_actuated =
            sys_ctx.plant_.GetActuationFromArray(pair.first, commanded_torques);
        Eigen::VectorXd tau_gravity =
            sys_ctx.plant_.GetActuationFromArray(pair.first, gravity_torques);
        sys_ctx.io_context_.sensor_context_.torques_[pair.first] = tau_actuated + tau_gravity;
      }
    }
    sys_ctx.robot_initialized_ = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

int main(int argc, char** argv) {
    gflags::ParseCommandLineFlags(&argc, &argv, true);

    // Register signal handlers for clean shutdown
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    drake::log()->info("===============================================================");
    drake::log()->info(" Kinova Torque Control Main Starting...");
    drake::log()->info("===============================================================");
    std::string error;
    std::unique_ptr<bazel::tools::cpp::runfiles::Runfiles> runfiles(
        bazel::tools::cpp::runfiles::Runfiles::Create(argv[0], &error));
    if (!runfiles) {
      std::cerr << "Failed to create Bazel runfiles: " << error << std::endl;
      return 1;
    }
    const auto rloc = [&](const std::string& p) {
      return runfiles->Rlocation("kinova_driver/" + p);
    };

    const std::string model =
        rloc("control/robots/kinova_gen3/add_gen3_sim.dmd.yaml");
    const std::string package_xml =
        rloc("control/robots/kinova_gen3/package.xml");
    const std::string primitive_config = rloc("control/configs/gen3.yaml");
    const bool simulated = FLAGS_simulated;
    drake::log()->info("Kinova Gen3 ({})",
                       simulated ? "simulated" : "real hardware");
    kalki::SystemContext& sys_ctx = kalki::SystemContext::instance();
    sys_ctx.initialize(package_xml, model, simulated);
    auto primitive_parameters = drake::yaml::LoadYamlFile<
        std::map<std::string, kalki::PrimitiveConfigurationParameters>>(
        primitive_config);

    const auto arm_mi = sys_ctx.plant_.GetModelInstanceByName("self");
    std::optional<drake::multibody::ModelInstanceIndex> gripper_mi;
    if (sys_ctx.plant_.HasModelInstanceNamed("gripper")) {
      gripper_mi = sys_ctx.plant_.GetModelInstanceByName("gripper");
    }

    kalki::hardware::KinovaGen3Arm arm;
    if (!sys_ctx.simulated()) {
      drake::log()->info("Connecting to Kinova Gen3 at {}...", FLAGS_ip);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      arm.Connect(FLAGS_ip);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      arm.Start();
    }

    auto controller = std::make_unique<kalki::MultiObjectiveController>();
    controller->initialize(&sys_ctx.plant_, &sys_ctx.scene_graph_);
    controller->set_control_mode(kalki::ControlMode::POSITION);

    sys_ctx.primitive_runner_ =
        std::make_unique<kalki::PrimitiveRunner>(std::move(controller));
    sys_ctx.primitive_runner_->initialize(primitive_parameters);
    sys_ctx.primitive_runner_->AddToSequence("Hold");

    std::vector<std::jthread> threads;
    threads.reserve(5);
    if (sys_ctx.simulated()) {
      threads.emplace_back(thread_simulator, 0);
      SetThreadRealtimePriority(threads.back(), SCHED_FIFO, kRobotPrio, "simulator");
      SetThreadCpuAffinity(threads.back(), kRobotCpu, "simulator");
    } else {
      threads.emplace_back(thread_robot, 0, &arm, arm_mi, gripper_mi);
      SetThreadRealtimePriority(threads.back(), SCHED_FIFO, kRobotPrio, "robot");
      SetThreadCpuAffinity(threads.back(), kRobotCpu, "robot");
    }

    threads.emplace_back(thread_estimator, 1);
    SetThreadRealtimePriority(threads.back(), SCHED_FIFO, kEstPrio, "estimator");

    threads.emplace_back(thread_controller, 2);
    SetThreadRealtimePriority(threads.back(), SCHED_FIFO, kCtrlPrio, "controller");

    threads.emplace_back(thread_visualize, 3);

    threads.emplace_back(thread_console, 4);

    if (!sys_ctx.simulated()) {
      while (sys_ctx.running() &&
             (!sys_ctx.robot_initialized_ ||
              !sys_ctx.estimator_initialized_ ||
              !sys_ctx.estimator_context_.valid() ||
              !sys_ctx.controller_initialized_)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }

      if (sys_ctx.running()) {
        drake::log()->info(
            "All subsystems ready; switching Kinova arm to torque control.");
        arm.StartTorqueControl();
        sys_ctx.torque_ctrl_initialized_ = true;
      }
    }

    // Block main thread until shutdown (threads remain alive until
    // SystemContext::running() becomes false)
    while (sys_ctx.running()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Wait for all threads to finish by clearing the vector
    // (std::jthread destructor joins automatically)
    drake::log()->info("Waiting for all threads to finish...");
    threads.clear();
    drake::log()->info("All threads finished.");

    if (!sys_ctx.simulated()) {
      drake::log()->info("Shutting down hardware driver...");
      try {
        arm.StopTorqueControl();
        arm.Stop();
        arm.Disconnect();
      } catch (const std::exception& e) {
        drake::log()->warn("Exception during arm shutdown: {}", e.what());
      }
    }

    drake::log()->info("Kinova torque control main shutdown complete.");
    return 0;
}

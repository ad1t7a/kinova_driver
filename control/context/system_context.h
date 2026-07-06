#pragma once

#include "drake/common/drake_copyable.h"
#include "drake/common/eigen_types.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/scene_graph.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/plant/multibody_plant.h"

#include "control/controllers/controller.h"

#include "drake/multibody/parsing/model_directives.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/parsing/process_model_directives.h"

#include "control/context/estimator_context.h"
#include "control/context/io_context.h"
#include "control/primitives/primitive_runner.h"

#include <atomic>
#include <map>
#include <mutex>
#include <string>

namespace kalki {

class SystemContext {
 public:
    static SystemContext& instance() noexcept;
    DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(SystemContext);

    [[nodiscard]] bool running() const noexcept {
        return flag_run_.load(std::memory_order_relaxed);
    }

    void set_running(bool v) noexcept {
        flag_run_.store(v, std::memory_order_relaxed);
    }

    [[nodiscard]] bool paused() const noexcept {
        return flag_pause_.load(std::memory_order_relaxed);
    }
    void set_paused(bool v) noexcept {
        flag_pause_.store(v, std::memory_order_relaxed);
    }

    drake::multibody::MultibodyPlant<double> plant_{0.001};
    drake::geometry::SceneGraph<double> scene_graph_;

    std::unique_ptr<kalki::PrimitiveRunner> primitive_runner_;

    IOContext io_context_;
    EstimatorContext estimator_context_;
    std::mutex io_mutex;

    void initialize(std::string package_xml_path, std::string model_yaml_path,
                    bool simulated);

    bool is_floating_base() const noexcept { return floating_base_; }
    const std::string &base_frame_name() const noexcept {
      return base_frame_name_;
    }
    const std::string &base_model_instance_name() const noexcept {
      return base_model_instance_name_;
    }

    bool simulated() const noexcept { return simulated_; }

    long long control_cycle_count_{0};
    std::atomic<double> sim_time_{0.0};

    // experimental sim values
    Eigen::VectorXd experimental_full_positions_;
    Eigen::VectorXd experimental_full_velocities_;

    // flags to initialize only once
    bool estimator_initialized_{false};
    bool controller_initialized_{false};
    bool robot_initialized_{false};
    bool torque_ctrl_initialized_{false};

  private:
    SystemContext() noexcept = default;
    ~SystemContext() = default;

    std::atomic<bool> flag_run_{true};
    std::atomic<bool> flag_pause_{false};

    bool floating_base_{false};
    std::string base_frame_name_{""};
    std::string base_model_instance_name_{""};
    bool simulated_{false};
};
}

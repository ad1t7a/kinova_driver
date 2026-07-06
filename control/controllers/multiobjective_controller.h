#pragma once

#include "control/controllers/controller.h"
#include "control/controllers/objective.h"
#include "control/controllers/objective_posture.h"
#include "control/controllers/objective_joint_limit.h"

namespace kalki {

class MultiObjectiveController : public Controller {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(MultiObjectiveController);

  // Constructor
  MultiObjectiveController() = default;

  virtual ~MultiObjectiveController() = default;

  virtual void
  initialize(drake::multibody::MultibodyPlant<double> *plant,
             drake::geometry::SceneGraph<double> *scene_graph) override;
  virtual void run_controller(const RobotSensorContext &sensors,
                              const EstimatorContext &estimator_context,
                              ActuatorContext *actuators) override;

  Objective *GetActiveTask(std::string taskName);

  const std::vector<Objective *> &GetAllActiveTasks() const {
    return active_objectives_;
  }

  void ClearAllTasks() { active_objectives_.clear(); };

  void AddActiveObjective(Objective *task);

  std::unique_ptr<Objective>
  CreateObjective(const ObjectiveParameters &task_params);

protected:
  void ComputeDynamics(const RobotSensorContext &sensors,
                       const EstimatorContext &estimator_context);
  void ComputeJointTorques(const EstimatorContext &estimator_context,
                           ActuatorContext *actuators);

  std::vector<Objective *> active_objectives_;
};
} // namespace kalki

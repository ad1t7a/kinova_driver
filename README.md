# kinova_driver

Minimal torque control stack for a single Kinova Gen3 arm, extracted from
`kalki`. Contains only the pieces needed to bring the arm up in low-level
torque mode:

- `control/drivers` — `KinovaGen3Arm` hardware driver (Kortex API) with
  position and low-level torque control.
- `control/controllers` — `MultiObjectiveController` with the posture and
  joint-limit objectives.
- `control/primitives` — primitive runner with the joint-space primitives:
  `Hold`, `Home`, `MoveJoints`.
- `control/context` — system / IO / estimator contexts (joint state
  estimation is done inline in the app; no observers).
- `control/robots/kinova_gen3` — Gen3 + Robotiq 2F-85 model.
- `control/apps` — `kinova_torque_control_main`.

Not moved from kalki (by design): observers (momentum / cartesian force
estimation), cartesian / grasp / whole-body primitives, ROS 2 communication,
other robots and drivers (bimanual, TZK, G1, DSP402, Dynamixel, cameras).

## Run

Simulation (Drake + meshcat on port 1024):

```sh
bazel run //control/apps:kinova_torque_control_main
```

Real hardware:

```sh
bazel run //control/apps:kinova_torque_control_main -- --nosimulated --ip 192.168.2.40
```

On hardware the app streams position commands until all subsystems are
initialized, then switches the arm to low-level torque control and streams
torque commands (gravity component subtracted; the arm compensates gravity
internally).

Console commands: `c` = cancel and hold, `h` = go to home posture.

# ROS Control Generator Plugin

`ros_control_generator` creates a `ros2_control` controller package (ROS 2 Humble and Jazzy, the same package for both) around the C++ robot produced by `robot_generator`: a MACT joint controller (Modified Adaptive Computed Torque) with the robot model linked in, for any robot whose `ros2_control` hardware interface has an `effort` command. It must run after `robot_generator` and needs the dynamic regressors of `reg_builder`.

```yaml
pipeline:
  loaders: [urdf_loader]
  builders: [kin_builder, dyn_builder, reg_builder]   # reg_builder: Yr, Y, reg_G, par_REG
  generators: [robot_generator, ros_control_generator]

robot_generator:
  gen_robot: true     # needed by ros_control_generator

ros_control_generator:
  copy_gen: false     # also copy the package into src/thunder_ros_control_test/src
  # joints: [...]     # URDF joint of each entry of q; not needed with urdf_loader
  parameters:         # defaults of the controller's ROS parameters (below)
    k_p: [30.0, 30.0, 30.0, 30.0, 10.0, 10.0, 4.0]
    k_v: [5.0, 5.0, 5.0, 5.0, 1.0, 1.0, 0.4]
    robot_adds_gravity: true
```

The joint limits are not configured here: they are parameters of the robot class (see [Joint limits](#joint-limits)).

A complete example is `src/thunder/robots/debug/franka_ros_control.yaml`. The package is written to `<robot>_generatedFiles/<robot>_controller`; the robot name must give a valid ROS 2 package name (lowercase letters, digits, underscores).

## The controller

The control law and the update law, with `e = q_d - q`:

```
tau        = Yr(q, dq, dq_d, ddq_d) pi_hat + K_v e_dot + K_p e
pi_hat_dot = R_p ( Yr^T e_dot + gamma Y(q, dq, ddq)^T R_t (tau_applied - Y pi_hat) )
```

`pi_hat` is the estimate of `par_REG` (10 parameters per Thunder node, see [`reg_builder`](reg_builder_plugin.md#par_reg)); it starts from the generated `par_REG` at every activation. `K_p`, `K_v`, `R_t`, `R_p` are diagonal. The update law runs only when adaptation is enabled.

One cycle of `update()`, in this order:

1. read `q`, `dq` (and the measured torque if the update law uses it);
2. filter `dq`; `ddq` is the filtered difference of the raw `dq`;
3. sample the reference `q_d, dq_d, ddq_d` from the active trajectory;
4. `Yr` from the generated library; the law;
5. the update law: `Y` is evaluated only when adaptation is on and `gamma > 0`;
6. the command: if the robot adds its own gravity, `G = reg_G(q) par_REG_0` with the generated parameters is removed, so that the robot applies `Yr pi_hat + (G_robot - G)`; then saturation at `tau_max` and rate limiting at `dtau_max`; write.

The algorithm is in plain headers without ROS (`mact.hpp`, `trajectory.hpp`, `filter.hpp`), tested by `test/test_algorithm.cpp` (quintic, trajectory sampling, limit check, cubic spline, filter, MACT terms; it does not use the robot model, so it is the same for every robot), written in the package with `gen_test: true` and run with `colcon test`. Nothing in `update()` allocates or logs; trajectories are handed over with `realtime_tools::RealtimeBuffer`, topics are published with `realtime_tools::RealtimePublisher`.

### Interfaces

| | name | type |
| --- | --- | --- |
| command | `<joint>/effort` | |
| state | `<joint>/position`, `<joint>/velocity` | |
| state | `<joint>/effort`, only with `adaptation.torque_source: measured` and `gamma > 0` | |
| subscription | `~/joint_trajectory` | `trajectory_msgs/JointTrajectory` |
| action | `~/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` (used by MoveIt) |
| service | `~/set_adaptation` | `std_srvs/SetBool` |
| publisher | `~/controller_state` | `control_msgs/JointTrajectoryControllerState` (reference, feedback, error, output effort) |
| publisher | `~/par_REG` | `std_msgs/Float64MultiArray`, `pi_hat` |

### Trajectories

Each segment of a `JointTrajectory` is a quintic polynomial that matches position, velocity and acceleration at both ends; the first segment starts from the current reference. The velocities and accelerations of the waypoints:

- No point has `velocities` (positions only): those of the cubic spline through the positions, which has continuous acceleration (the quintics then are the spline itself; `accelerations` given without velocities are replaced). The spline starts from the current reference with its velocity and ends with zero acceleration and free velocity, so a trajectory sent one or a few points at a time keeps moving between messages; at the last point the reference stops (see below). Zero velocities instead would stop the reference at every waypoint: on waypoints every 10 ms that means accelerations of hundreds of rad/s².
- Otherwise as given, and a missing `velocities` or `accelerations` of a point is zero. A final state at rest is therefore a point with `velocities` all zero.

- The trajectory replaces the current one when the control loop takes it. Its first segment starts from the reference the controller is following then, so the reference is continuous.
- `header.stamp`, as in `joint_trajectory_controller`: zero means the times count from the cycle that takes the trajectory; otherwise they count from the stamp, on the controller manager's clock (simulation time in Gazebo). With the current time as stamp, the first segment is shorter by the delivery delay. A stamp in the future does not delay the start: the first segment is longer.
- A trajectory that ends in the past is rejected. If only its first point is past, it is accepted with a warning and the reference jumps onto the trajectory at the current time. A first point that becomes past between reception and the cycle that takes it (a few ms) gives the same jump without the warning.
- A trajectory received while the controller is not running is rejected.
- It must name all the joints, in any order; any number of points (they are kept in vectors, filled and copied outside the loop; the loop only swaps pointers); `time_from_start` increasing. A first point at `time_from_start` 0 is the start state, as in `joint_trajectory_controller`: the reference starts there (MoveIt sends the measured state, so the reference steps by the tracking error at rest). To start from the current reference, send it as that point (`~/controller_state`, `reference`). A trajectory with only one point at 0 is rejected (nothing to reach).
- Every segment is sampled (100 samples) against the limits of the robot class, except a first segment that will not run (first point past, or a first point at time 0). Above `q_min`/`q_max` or `dq_max` the trajectory is rejected with a warning and the current one continues. Above `ddq_max` it is accepted with a warning (the largest acceleration, its joint and time): the loop clamps the reference acceleration `ddq_d` to `ddq_max`, while `q_d` and `dq_d` stay as planned. The clamp limits the feedforward (`Yr` uses `ddq_d`); the feedback covers the difference, so the robot's actual acceleration is not bounded by it. The first segment is checked from the last reference and time reported by the loop, a few cycles before the loop takes the trajectory: it will start from a slightly later reference and be slightly shorter. The loop also clamps `q_d` to the position limits.
- After the last point the reference holds its position at rest, also when the last point has a velocity (for a sender that streams the trajectory, the next message continues it). At activation the reference is the measured position at rest.

### FollowJointTrajectory action

The goal's trajectory follows the same rules as the topic; a goal that the topic would reject is rejected. As in `joint_trajectory_controller` 4.43.1:

- A new goal, or a message on the topic, preempts the active goal: aborted, `INVALID_GOAL`.
- A cancel stops the reference where it is: it keeps its position, at rest (`joint_trajectory_controller` holds the measured position instead). The goal ends `CANCELED`.
- After the last point the goal succeeds when the error is within `goal_tolerance` (position and velocity, per joint). If it is not, it waits up to `goal_time_tolerance` after the last point, then aborts with `GOAL_TOLERANCE_VIOLATED`.
- A deactivation aborts the active goal.

Differences: tolerances come from the goal only; a value `<= 0` is not checked, and there are no default tolerances among the parameters (`joint_trajectory_controller` has `constraints.*`, e.g. a stopped-velocity tolerance of 0.01 rad/s). `goal_time_tolerance <= 0` waits indefinitely. `path_tolerance` is not supported (a warning). There is no feedback. The loop only reports the outcome of the trajectory (two atomics); a 50 ms timer outside the loop completes the goal.

## Configuration

| Key | Default | Meaning |
| --- | --- | --- |
| `parameters` | required | Values of the controller's ROS parameters written in `config/<robot>_controller.yaml`. Unknown names, wrong sizes and missing required ones are errors at generation |
| `joints` | from `urdf_loader` | URDF joint of each entry of `q`. With `urdf_loader` they are the nodes of the property `jointsUrdfName` that move; with other loaders this list is required |
| `copy_gen` | `false` | Also copy the package into `src/thunder_ros_control_test/src` (inside the Thunder dev container) |
| `gen_test` | `false` | Write `test/test_algorithm.cpp`, the unit test of the algorithm headers. With `false`, a test left by an earlier generation is removed |
| `template_path` | `/usr/share/thunder_dynamics/templates/ros_control_generator` | Folder of the templates, installed with thunder (`make install`) |
| `services` | none | Model quantities served on `~/get_<name>` and `~/set_<name>`, see [below](#model-services-and-topics) |
| `topics` | none | Model quantities published on `~/<name>` |
| `topics_frequency` | required with `topics` | Rate of the topics [Hz] |

### Model services and topics

The controller can answer model requests like the [Robot Server](ros_server_plugin.md): the same `services` and `topics` keys, the same message types (`thunder_<robot>_interfaces`) and the same generated code (`common/ros_model_interface`). Unlike the server, none is exposed unless listed. Names are under the controller's node: `/<robot>_controller/get_M`, `/<robot>_controller/G`.

- They run outside the loop, in the controller node's executor, on a **second robot** (`model_`). Before every request and every topic publication it takes, from the last snapshot of the loop: `q`, `dq` (filtered), `ddq` (filtered), `dqr`, `ddqr` (the reference velocity and acceleration) and `par_REG` = the current estimate `pi_hat`. The loop writes the snapshot with a `try_lock` (it never waits). The Robot Server is independent: one model for the whole graph is a separate `<robot>_server`.
- `q`, `dq`, `ddq`, `dqr`, `ddqr` are set by the loop every cycle: they have `get_` only.
- `set_<parameter>` changes the model of the loop: the loop applies it at its next cycle (one at a time; the service waits for it, at most 100 ms) and `model_` takes the same value. `set_par_REG` sets the estimate `pi_hat` (e.g. an identified model, or to reset the adaptation); the nominal `par_REG` that removes the robot's gravity stays as generated. A limit (`set_q_max`, ...) applies to the next trajectories and to the loop's clamps. The set fails while the controller is not running.
- The trajectory check reads the limits from `model_`, the loop from its own robot: a set reaches both.

### Controller parameters

The required ones depend on the robot and have no default in the controller; the others default to "do nothing" (no adaptation, no filtering). Sizes: `n` joints, `N` Thunder nodes (the generated YAML lists them in order).

| Parameter | Required | Size | Meaning |
| --- | --- | --- | --- |
| `joints` | | `n` | Joint names; default from generation |
| `k_p`, `k_v` | yes | `n` | Diagonal gains. They are not scaled by the mass matrix |
| `robot_adds_gravity` | yes | bool | The hardware adds its own gravity to the effort command (libfranka, Flexiv): remove the model's |
| `adaptation.enabled` | | bool | Value at every activation; switched by `~/set_adaptation`. Default `false` |
| `adaptation.gamma` | | scalar | Weight of the prediction-error term. Default `0` |
| `adaptation.torque_source` | | `measured` / `commanded` | `tau_applied`: the effort state, or the command of the previous cycle plus the removed `G`. Default `measured` |
| `adaptation.R_t` | | `n` | Default ones |
| `adaptation.R_p_link`, `adaptation.R_p_param` | | `N`, 10 | `R_p = R_p_link[node] R_p_param[k]`, `k` over `[m, m c_x, m c_y, m c_z, Ixx, Ixy, Ixz, Iyy, Iyz, Izz]`. Default zeros |
| `filters.dq_cutoff_hz`, `filters.ddq_cutoff_hz` | | scalar | First-order low-pass [Hz]; `<= 0` means no filtering. Default `0` |
| `robot_parameters` | | string | `<robot>_par.yaml` loaded at configure (see [Robot parameters](#robot-parameters)). Default empty: `config/<robot>_par.yaml` of this package |

The rate of the loop is the controller manager's `update_rate`; the loop uses the measured period.

### Joint limits

The controller uses the limits of the robot class, the parameters `q_min`, `q_max`, `dq_max`, `ddq_max`, `tau_max`, `dtau_max` added by the loaders (see [`urdf_loader`](urdf_loader_plugin.md#joint-limits)): from the URDF `<limit>` with `urdf_loader`, from the `limits` key of the loader configuration otherwise. A limit not given is infinite: no limit. They are read from the robot object where they are used (in every cycle and when a trajectory arrives), not copied at configuration, since they are runtime parameters: they come from the parameter file at configure and can be changed by `set_` services. The controller does not read the URDF.

### Robot parameters

At configure the controller loads the robot's parameter file (`<robot>_par.yaml`, written by `robot_generator`) into its robot and into the robot of the model services: limits, `par_REG`, `par_DYN`, kinematics, gravity. They can then change without regenerating.

- The file: the ROS parameter `robot_parameters`; empty (default) means the copy the generator puts in `config/<robot>_par.yaml` of the controller package (installed in its share folder: with `colcon build --symlink-install` the installed file is a link to the source one, so an edit needs only a reconfigure of the controller; without it, a rebuild. A regeneration overwrites the copy: keep your own file and point `robot_parameters` to it).
- The file is checked before loading: every parameter of the class present, with its size. Otherwise a warning names the file and the parameter, and the values compiled in the class are used.
- `par_DYN` (mass, centre of mass, inertia per link) and `par_REG` (the regressor parameters) are independent parameters of the class and both are loaded. The controller uses `par_REG` (the nominal `pi_0` and the start of the estimate). With `dyn_builder` in the pipeline, a warning says when `par_REG` differs from `dyn2reg(par_DYN)`.
- The state entries of the file (`q`, `dq`, ...) are loaded too, and overwritten by the loop.
- A configure after a cleanup reloads the file.

### ROS 2 distribution

The same generated package builds on Humble and Jazzy (tested with ros2_control 2.51.0 and 4.50.0). The only difference in the code is how a state interface is read: `get_optional()` from ros2_control 4.27 (Jazzy), `get_value()` before; `CMakeLists.txt` chooses from the version of `hardware_interface` (`THUNDER_GET_OPTIONAL`). Parameters are declared only if not declared yet, since Humble declares the ones in the YAML automatically.

### Robot-specific setup

The controller does nothing specific to a robot beyond the configuration above. Settings of the robot itself have to be configured manually.

An end effector or payload with unknown inertia: keep its link symbolic in `urdf_loader` (`symbolic_dynamics`) and give its node a non-zero `adaptation.R_p_link`.

## Generated package

```
<robot>_controller/
  CMakeLists.txt, package.xml, <robot>_controller.xml     # pluginlib: <robot>_controller/MactController
  include/<robot>_controller/  controller.hpp, mact.hpp, trajectory.hpp, filter.hpp
  src/  controller.cpp
  test/ test_algorithm.cpp                                  # only with gen_test: true
  config/ <robot>_controller.yaml, <robot>_par.yaml          # ROS parameters; robot parameters loaded at configure
thunder_<robot>/                                            # the robot library, linked by the controller
thunder_<robot>_interfaces/                                       # messages of the model services and topics
```

The robot is written as its own package `thunder_<robot>` (a shared library), the same one `ros_server_generator` writes and links; see the [ROS Server docs](ros_server_plugin.md) for its content. `copy_gen` copies the three packages.

`config/<robot>_controller.yaml` has the controller type in the controller manager's section and in the controller's own, so it works loaded into the controller manager or with `spawner <robot>_controller -p <file>`. Sizes (`n`, `N`, size of `par_REG`) and the joint names are compile-time constants of the package: the code uses fixed-size Eigen types.

## Build and run

`src/thunder_ros_control_test` is a Jazzy workspace with its dev container and a Gazebo test of the generated Franka controller, also run on Humble; see its [README](../../src/thunder_ros_control_test/README.md).

## Notes

- `tau_applied` must be the full joint torque, gravity included, since it is compared with `Y pi_hat`. `commanded` is the torque written in the previous cycle (after saturation and rate limit; in the first cycle after activation there is none, and the prediction-error term is skipped) plus, when `robot_adds_gravity` is set, `reg_G(q) par_REG_0`: the gravity the robot adds, approximated with the nominal parameters (their difference biases the estimate). `measured` is the effort state as the driver reports it, which must then be the full joint torque. Checked on 2026-11-23: FR3 `franka_hardware` reports `tau_J`, the link-side torque sensors (libfranka: `tau_J_d`, the desired one, is the one "without gravity"); Flexiv reports the RDK `tau`, "measured joint torques" (0 for a joint without torque sensor); UR reports `actual_current_as_torque` (what it includes not verified), or currents in A with the driver parameter `use_currents_as_efforts`, which are not torques. A hardware interface whose effort state echoes the gravity-free command cannot be used with `measured`.
- With `adaptation.torque_source: measured` the update law needs a meaningful effort state. The controller does not change its configuration, but warns once per joint and activation (from a 1 s timer, outside the loop) when the effort state has been exactly 0 for 100 consecutive cycles while the command was not: the hardware interface probably does not update it. This happens in simulation with `gz_ros2_control` 0.7.x (Humble), which never updates it (`gz_system.cpp`, `read()`, the line is commented out, ign-physics#124); there adaptation diverges, use `commanded`. `gz_ros2_control` 1.2 (Jazzy) reports the transmitted joint torque.

## Not yet

- Cartesian reference.
- First real-time cycle: the generated getters use `thread_local` buffers; their first use in the control thread happens in the first `update()`. Whether that allocates is not measured yet.

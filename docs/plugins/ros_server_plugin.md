# ROS Server Generator Plugin

`ros_server_generator` creates a standard ROS 2 C++ package around the C++ robot produced by `robot_generator`. It must run after `robot_generator`. The robot is not copied into the server package: it is written as its own package `thunder_<robot>` (a shared library, the same one [`ros_control_generator`](ros_control_plugin.md) uses), which the server node links.

```yaml
pipeline:
  loaders: [...]
  builders: [...]
  generators: [robot_generator, ros_server_generator]

robot_generator:
  gen_robot: true     # needed by ros_server_generator

ros_server_generator: # plugin configuration
  frequency: 1000     # frequency of the server node
  real_time: false    # enable node RT features
  copy_gen: true      # copy the packages into thunder_ros_test
  inputs:             # topics where inputs are taken
    q: /robot/q
    dq: /robot/dq
  services: [M, q]    # exposed services (default all)
  topics: [M, q]      # exposed topics (default no one)
```

The packages are written to `<robot>_generatedFiles/`. `copy_gen: true` also copies the three packages to `$WORKSPACE/src/thunder_ros_test/src/` (`$WORKSPACE` is set in the Docker containers; the copy is skipped if that folder
does not exist), ready for a colcon build. Lowercase is enforced in the robot name to be a valid ROS 2 package-name prefix: lowercase letters, digits, and underscores.

```
<robot>_server/                 # the node: src/<robot>_server_node.cpp, launch/, CMakeLists.txt, package.xml
thunder_<robot>/                # the robot library, linked as thunder_<robot>::thunder_<robot>
thunder_<robot>_interfaces/           # msg/Float32Array.msg, srv/GetValue.srv, srv/SetValue.srv
  include/thunder_<robot>/ thunder_<robot>.h, <robot>_gen.h
  src/ thunder_<robot>.cpp, <robot>_gen.cpp
  config/ <robot>_conf.yaml, <robot>_par.yaml
  CMakeLists.txt, package.xml
```

The message types are in `thunder_<robot>_interfaces` (e.g. `thunder_rrr_interfaces/srv/GetValue`), shared with the model services of [`ros_control_generator`](ros_control_plugin.md#model-services-and-topics); the code that writes the services and topics is shared too (`common/ros_model_interface`). Until 2026-12 they were in `<robot>_server` (`<robot>_server/srv/GetValue`): update the clients. They cannot be in `thunder_<robot>`: its C++ namespace would clash with the robot class `thunder_<robot>`.

`thunder_<robot>` has the structure of `thunder_franka` in [test_robot_server](https://github.com/CentroEPiaggio/test_robot_server). Other packages can use the robot with `find_package(thunder_<robot>)`, `target_link_libraries(<target> thunder_<robot>::thunder_<robot>)` and `#include <thunder_<robot>/thunder_<robot>.h>`. The generated `<robot>_gen.cpp` is compiled with `-O2`, set by the cache variable `THUNDER_GEN_OPTIONS` (e.g. `colcon build --cmake-args "-DTHUNDER_GEN_OPTIONS=-O3;-march=native"`).

## Configuration

`frequency` is the node update frequency in Hz and defaults to `1000`.
`real_time` defaults to `false`. When enabled, the node requests `SCHED_FIFO`
priority `25`; it logs a warning and continues normally if the process lacks permission. Incoming topics always use `realtime_tools::RealtimeBuffer`, even when real-time scheduling is disabled.

`inputs` maps a runtime Thunder parameter to the topic used to update it:

```yaml
inputs:
  q: /robot/q
```

Input messages are float32[] (`thunder_<robot>_interfaces/msg/Float32Array`). Runtime parameters are normally vectors. If a matrix parameter is added in a future model, its data is also accepted as a flattened row-major array. A parameter must have symbolic entries in the configuration yaml file to appear in `inputs`, `services`, or `topics`.

`services` is a list of function and parameter names. When omitted, every function and every runtime parameter is exposed. An explicitly empty list creates no services. `topics` is a list of function and parameter names and defaults to no publishers. Unknown, duplicate, or non-runtime parameter names are rejected during generation. Functions marked `ignore` (see [`robot_generator`](robot_generator_plugin.md)) have no getter in the robot class, so they are left out and count as unknown.

Generated service and topic names are relative to the current ROS namespace (the root namespace by default):

| Selected item | Service(s) | Topic |
| --- | --- | --- |
| Function `M` | `get_M` (`GetVale`) | `M` (`Float32Array`) |
| Parameter `q` | `get_q` (`GetValue`), `set_q` (`SetValue`) | `q` (`Float32Array`) |

A function and parameter get service uses the reusable `GetValue.srv`:

```srv
float32[] input
---
float32[] value
```

The request contains the function's explicit arguments (if any), concatenated in the order declared by Thunder. Most Thunder functions have no explicit arguments; their `input` field must therefore be an empty array (`[]`). Regular Thunder function dependencies are robot parameters and are therefore set through their parameter services or `inputs` topics. Function output, parameter values, and topic messages are all flattened in row-major order. Callers know the dimensions from the robot model; the interfaces intentionally do not transmit shape metadata.

Parameter set services use these reusable definitions:

```srv
# SetValue.srv
float32[] value
---
bool success
string message
```

## Build and run

For direct ROS integration testing, open `src/thunder_ros_test` as a VS Code devcontainer. It uses ROS 2 Humble and provides a colcon workspace. After a package has been copied there:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch <robot>_server <robot>_server.launch.py
```

The generated Python launch file starts `<robot>_server_node` with the node name `<robot>_server`.

The test workspace also includes `rrr_server_test`, a small manual client for the RRR example. It sets `q`, reads `q`, then calls `M` with an empty GetValue request. See `src/thunder_ros_test/README.md` for the command.

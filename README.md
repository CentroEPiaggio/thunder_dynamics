# ⚡ Thunder Dynamics (v1.2.3)

Thunder Dynamics is a modular C++ and Python framework for generating fast, optimized code for robot kinematics and dynamics computations. It uses [CasADi](https://web.casadi.org/) for symbolic differentiation and code generation, providing high-performance C++ libraries and Python bindings for control and simulation. It can be easily expanded and customized through a plugin architecture.

Robots can be defined from URDF, DH parameters, or manually using an internal joint-link representation.

---

##  Basic Usage

### Running Thunder CLI
Generate your robot library using a single configuration file:
```bash
thunder gen [-n <robot_name>] <path>/<robot>.yaml
```
This generates a `<robot>_generatedFiles/` directory containing:
- `<robot>_gen.h` is the C-generated library from CasADi associated with the source file `<robot>_gen.cpp`.
- `thunder_<robot>.h`, `thunder_<robot>.cpp` is the wrapper class for the generated files.
- `<robot>_conf` is a copy of the configuration file used to generate the robot.
- `<robot>_par` is the parameters' file that can be used to load parameters from the class `thunder_<robot>`.

For example:
```bash
thunder gen robots/RRR/RRR.yaml
```


### 🤖  Configuration (YAML)
Thunder uses YAML files to define the execution pipeline and plugin parameters.

Example configuration loading a robot from URDF, computing kinematics & dynamics, and generating a C++ library with Python bindings:

```yaml
pipeline:
  loaders: ["urdf_loader"]
  builders: ["kin_builder", "dyn_builder"]
  generators: ["robot_generator"]

urdf_loader:
  urdf_path: "robots/panda/panda.urdf"
  base_link: "base"
  ee_link: "ee_link"

robot_generator:
  gen_robot: true
  gen_python: true
```

Example configurations can be found in the `robots/` directory.
Each of the elements in the `pipeline` section is a plugin that will be executed in the specified order. To get a list of all available plugins:
```bash
thunder plugin list --verbose
```



## 📚 Documentation
- 📐 [Architecture Overview](docs/architecture.md)
- ⚙️ [Configuration Guide](docs/configuration.md)
- 🧩 [Plugin Development Guide](docs/plugin_guide.md)
- 📝 [Plugin Reference](docs/plugins.md)
- 🧪 [Tests](src/thunder/tests/README.md)
---

## Using Generated Libraries

### In C++
```cpp
#include "thunder_<robot>.h"
#include <eigen3/Eigen/Dense>

int main() {
    Eigen::VectorXd q, dq;
    // Instantiate generated robot wrapper
    thunder_<robot> my_robot;
    my_robot.set_q(q);
    my_robot.set_dq(dq);

    int ndof = my_robot.ndof;

    // Compute kinematic and dynamic quantities
    Eigen::MatrixXd T  = my_robot.get_T_w_ee_link(); // End-effector (ee_link) transformation matrix
    Eigen::MatrixXd J  = my_robot.get_J_ee_link();   // End-effector Jacobian
    Eigen::MatrixXd M  = my_robot.get_M();       // Mass matrix
    Eigen::MatrixXd C  = my_robot.get_C();       // Coriolis matrix
    Eigen::MatrixXd G  = my_robot.get_G();       // Gravity vector
}
```

### In Python
If `gen_python: true` is set in the configuration, build the generated Python module:
```bash
cd <robot>_generatedFiles
pip install .
```
Then import and use in Python:
```python
import numpy as np
from thunder_<robot>_py import thunder_<robot>

robot = thunder_<robot>()
robot.set_q(np.zeros(ndof))
robot.set_dq(np.random.rand(ndof))

T = robot.get_T_w_ee_link()
J = robot.get_J_ee_link()
M = robot.get_M()
C = robot.get_C()
G = robot.get_G()

help(robot)
```

---

## Plugin Architecture

Thunder features a 3-stage pipeline architecture:
1. **Loaders**: Initialize the robot model (from URDF, DH parameters, etc.).
2. **Builders**: Perform symbolic computations (kinematics, dynamics, regressors).
3. **Generators**: Output C++ source code, Python bindings, or parameters.

Plugins can be written in **C++** or directly in **Python** (prefixed with `py.`).

### Built-in Plugins
To inspect all available C++ plugins:
```bash
thunder plugin list --verbose
```

| Type | Plugin Name | Description |
| :--- | :--- | :--- |
| **Loader** | `urdf_loader` | Load robot model from URDF file |
| **Loader** | `dh_loader` | Build robot structure from DH parameters |
| **Loader** | `kin_loader` | Initialize basic kinematic structures |
| **Loader** | `dyn_loader` | Load dynamic inertia parameters |
| **Loader** | `soft_loader` | Load elastic joint structures  |
| **Builder** | `kin_builder` | Build FK, Jacobians, and transformations |
| **Builder** | `dyn_builder` | Build M, C, G matrices and dynamic derivatives |
| **Builder** | `reg_builder` | Build kinematic and dynamic regressors |
| **Builder** | `soft_builder` | Build elastic joint dynamics |
| **Generator** | `robot_generator` | Generate standalone C++ library and Python bindings |
| **Generator** | `ros_server_generator` | Generate a ROS 2 service and topic server package |

Docs for each plugin can be found in the [Plugin Reference](docs/plugins.md).

---

## Symbolic Parameters & URDF Masking

Parameters can be configured as symbolic or numeric.

When using `urdf_loader`, enable symbolic kinematic or dynamic parameters globally or per link:

```yaml
symbolic_kinematics:
  base_link: [0, 0, 0, 0, 0, 0] # symbolic flag can be expressed in a compact way
  link1:                        # or explicitly
    xyz: [1, 1, 1]
    rpy: [0, 0, 0]

symbolic_dynamics:
  base_link: [1,0,1,0,1,1,1,0,0,0]
  link1:
    mass: 1
    com: [0, 1, 0]
    inertia: [1, 1, 1, 0, 0, 0]
```

A kinematic key `<link>` sets the frame of the thunder node `<link>`, i.e. the origin of the joint that leaves `<link>` (see the [URDF loader docs](docs/plugins/urdf_loader_plugin.md#symbolic-masks)).

The same masks can also be embedded directly in the URDF (used if YAML does not override): kinematic masks in a `<joint>` (they apply to its origin), dynamic masks in a `<link>`:

```xml
<joint name="joint1" type="revolute">
  <!-- Values can be 0/1 or true/false -->
  <symbolic_kinematics xyz="1 1 1" rpy="0 0 0" />
  ...
</joint>
<link name="base_link">
  <symbolic_dynamics mass="1" com="0 1 0" inertia="1 1 1 0 0 0" />
  ...
</link>
```

---

## 📦 Installation & Setup

### Docker (Recommended)
Build the image once (it compiles the dependencies and installs `thunder` from the current sources):
```bash
./build.bash
```

**`thunder` from any folder.** Install the host command once:
```bash
./install.sh            # writes ~/.local/bin/thunder (~/.local/bin must be in PATH)
cd ~/my_robots && thunder gen RRR/RRR.yaml
```
Each call runs in a throw-away container with the current folder mounted at its own path, as on the host: paths
must be inside that folder (no `../`; absolute paths inside it work), the output (`<robot>_generatedFiles/`) is
written there and the paths stored in the generated files are valid on the host. From a folder that would cover
part of the container (system folders such as `/usr`, your home folder itself or `/home`), it is mounted at
`/workspace/<folder name>` instead, with a warning.
It runs the `thunder` installed in the image: after changing the sources, run `./build.bash` again. The command
depends only on the image, so it keeps working if this repository is moved.
`thunder` alone (no arguments) opens a shell in one throw-away container on the current folder: run `thunder`
there as many times as needed (e.g. for many robots) without starting a container each time; `exit` removes it.

**Development in VS Code.** Open the repository and run **Dev Containers: Reopen in Container**
(container `thunder_dynamics_code`, stopped when the window closes).

**Development from a terminal.**

| Command | What it does |
|---|---|
| `./run.bash` | throw-away shell, removed on exit (`./run.bash -- <cmd>` runs a command) |
| `./run.bash -p` | permanent container `thunder_dynamics_dev`: created once, reused, kept running after exit |
| `./run.bash -r` | recreate `thunder_dynamics_dev` (e.g. after `./build.bash`) |
| `./attach.bash [-t\|-c]` | shell in the running terminal (`-t`) or VS Code (`-c`) container |
| `./stop.bash [-c] [-d]` | stop the terminal (or VS Code, `-c`) container; `-d` also removes it |

Every script prints its help with `-h`. The repository is mounted at `/workspace` (also in `$WORKSPACE`), whatever
its name or location on the host, so `build/` folders stay valid if it is moved or renamed.

Notes:
- After `./build.bash`, existing containers keep the old image: recreate them with `./run.bash -r` or
  **Dev Containers: Rebuild Container**. Things installed by hand outside the workspace (e.g. `sudo make install`
  from the `makeThunder` task) are lost on recreate: put permanent changes in `docker/Dockerfile`.
- All containers share the workspace (`build/` folders): do not build in two of them at once. They use the
  host network.
- Background processes left in the permanent container keep running; `./stop.bash` ends them.



---

## 📝 Citation & Research

If you use Thunder in your research, please cite our paper:

```bibtex
@Article{baracca_2025_thunder,
    AUTHOR = {Baracca, Marco and Simonini, Giorgio and Tolomei, Simone and De Santis, Yuri and Rosa Brusin, Paolo and Angeli, Stefano and Gabiccini, Marco and Bicchi, Antonio and Salaris, Paolo},
    TITLE = {Thunder Dynamics: A C++ Tool for Adaptive Control of Serial Manipulators},
    JOURNAL = {Robotics},
    VOLUME = {14},
    YEAR = {2025},
    NUMBER = {9},
    ARTICLE-NUMBER = {126},
    URL = {https://www.mdpi.com/2218-6581/14/9/126},
    ISSN = {2218-6581},
    DOI = {10.3390/robotics14090126}
}
```

### Sponsors
![DARKO Project](docs/assets/darko_logo.png)  
[DARKO Project](https://darko-project.eu/)

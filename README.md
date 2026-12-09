<div align="center">

# UR5e Intelligent Conveyor Sorting System

**Automated color-based product sorting with ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2**

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-6A9A32)](https://gazebosim.org/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-3C78D8)](https://moveit.ros.org/)

</div>

---

## Overview

This project is a ROS 2-based simulation of an automated conveyor sorting cell. A **UR5e six-axis robotic arm** equipped with a **Robotiq 2F-85 gripper** works with conveyor equipment, a camera-based color detection pipeline, sorting bins and an HMI dashboard.

The system is launched through the project's integrated **HMI Dashboard**. The dashboard provides simulation controls and an overview of operating status, product counts, conveyor speeds, camera monitoring, robot joint plots and operation logs.

> This repository contains a simulation project. The screenshots and demonstration recording below are from the project running in the author's environment.

## Demo

### Simulation recording

[▶ Watch the simulation demonstration](assets/simulation-demo.webm)

The recording shows the Gazebo conveyor cell and the HMI, including the camera view and system monitoring interface.

### HMI dashboard

![UR5e HMI dashboard](assets/hmi-dashboard.webp)

### Camera view

![Conveyor camera view](assets/camera-view.webp)

### Gazebo simulation scene

![Gazebo simulation scene](assets/gazebo-scene.webp)

## Main features

- UR5e 6-DOF robot arm simulation.
- Robotiq 2F-85 gripper integration.
- Conveyor-based workpiece handling.
- Camera image and color-detection pipeline.
- Color-based sorting workflow and sorting bins.
- MoveIt 2 motion planning and trajectory execution.
- ROS 2 communication between simulation, perception, conveyor and robot-control components.
- HMI dashboard for starting/stopping the simulation, selecting Auto/Manual mode, monitoring camera images, viewing joint plots, product statistics and operation logs.

## Technology stack

| Component | Technology |
|---|---|
| Operating system | Ubuntu 24.04 LTS |
| Robotics middleware | ROS 2 Jazzy |
| Simulation | Gazebo Harmonic |
| Motion planning | MoveIt 2 |
| Robot | Universal Robots UR5e |
| Gripper | Robotiq 2F-85 |
| Programming | C++ / Python |
| Visualization and operation | RViz 2 / HMI Dashboard |

## Prerequisites

The project was built and tested in the author's environment with:

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Gazebo Harmonic and the ROS-Gazebo integration packages used by the project
- MoveIt 2 and the required ROS 2 control packages
- `colcon` and `rosdep`

The required ROS packages and system dependencies must be installed before building. Package availability can vary depending on the ROS 2 installation and the machine.

## Installation

Clone the repository:

```bash
git clone https://github.com/thoitrinh/UR5e_Sorting_System.git
cd UR5e_Sorting_System
```

Source ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
```

Install resolvable dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Build the workspace:

```bash
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

**Dependency note:** In the author's clean-clone test, `rosdep` printed unresolved-key messages for `ament_python` and `cartesian_controller_simulation`, but continued installing resolvable dependencies and the subsequent build completed successfully. If `rosdep` reports unresolved keys on another machine, review those package manifests and install the corresponding dependencies available for that ROS 2 installation before building.

## Run the complete system

The simulation is integrated with the HMI Dashboard. After building and sourcing the workspace, start the system with this single command:

```bash
ros2 run ur5e_dashboard dashboard
```

Use the dashboard controls to start, pause, reset or shut down the simulation and to select Auto or Manual mode.

**Important:** For the integrated workflow, start the system through the dashboard command above. Do not separately launch `simulation.launch.py` unless you are intentionally debugging or running the simulation independently.

## Workspace structure

```text
UR5e_Sorting_System/
├── src/
│   ├── cartesian_controllers/
│   ├── color_detection/
│   ├── conveyor_manager/
│   ├── runtime_link_attacher/
│   ├── ur5e_dashboard/
│   ├── ur5e_pick_control/
│   ├── ur5e_simulation/
│   ├── ur_gripper_gz/
│   ├── ur_gripper_gz_moveit_config/
│   └── ur_python_utilities/
├── build/       # generated locally by colcon
├── install/     # generated locally by colcon
└── log/         # generated locally by colcon
```

The `build/`, `install/` and `log/` directories are generated locally when the workspace is built and are not required in the source repository.

## Verification

The published GitHub revision was cloned into a separate test workspace and checked by the author:

- Git commit tested: `6e74f83`
- `colcon list`: 18 packages detected
- `colcon build --symlink-install`: 18 packages finished
- The integrated HMI dashboard command was run from the cloned workspace.

Runtime behavior may depend on the host computer, graphics drivers, installed ROS 2 packages and simulation environment.

## Troubleshooting

### `ros2: command not found` or packages are not found

Open a new terminal and source both environments:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/UR5e_Sorting_System
source install/setup.bash
```

### Build fails

Check that ROS 2 Jazzy and the required simulation, MoveIt 2 and ROS 2 control dependencies are installed. Then review the first actual compiler or CMake error in the build output.

### Dashboard command is not found

Confirm that the workspace build completed and that `install/setup.bash` was sourced:

```bash
source /opt/ros/jazzy/setup.bash
source ~/UR5e_Sorting_System/install/setup.bash
ros2 pkg executables ur5e_dashboard
```

## Author

**Vo Thoi Trinh**

Project: UR5e Intelligent Conveyor Sorting System  
Repository: https://github.com/thoitrinh/UR5e_Sorting_System

---

<div align="center">

**Built with ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2**

</div>

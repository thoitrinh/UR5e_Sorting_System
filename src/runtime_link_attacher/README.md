# runtime_link_attacher

Gazebo Harmonic system plugin for ROS 2 Jazzy that exposes services to attach and detach links during simulation runtime.

This package is useful when you need to create or remove rigid connections between entities dynamically (for example payload pick-up/release workflows, temporary constraints, or simulation-only coupling logic).

## What this repository contains

```text
runtime_link_attacher/
├── CMakeLists.txt
├── package.xml
├── include/runtime_link_attacher/runtime_link_attacher.hpp
├── src/runtime_link_attacher.cpp
├── srv/
│   ├── AttachLink.srv
│   └── DetachLink.srv
└── models/cable_chain.sdf
```

## Features

- Gazebo system plugin loaded at world level.
- ROS 2 services for runtime operations:
  - `attach` (`runtime_link_attacher/srv/AttachLink`)
  - `detach` (`runtime_link_attacher/srv/DetachLink`)
- Thread-safe request queue from ROS callbacks to Gazebo simulation update loop.
- Fixed-joint attachment implemented with Gazebo `DetachableJoint` components.
- Internal cleanup of stale attachment records when entities are removed.

## Requirements

- ROS 2 Jazzy
- Gazebo Harmonic (or a compatible setup with `gz-sim7` or `gz-sim8` development packages)
- `ament_cmake`, `rclcpp`, `rosidl_default_generators`

## Build

From your ROS 2 workspace root:

```bash
colcon build --packages-select runtime_link_attacher
source install/setup.bash
```

## Plugin configuration (SDF)

Load the plugin under the `<world>` tag in your world SDF:

```xml
<plugin filename="libruntime_link_attacher.so"
        name="runtime_link_attacher::RuntimeLinkAttacher">
  <ros_namespace>/runtime_link_attacher</ros_namespace>
  <service_timeout_sec>2.0</service_timeout_sec>
</plugin>
```

### Plugin parameters

- `ros_namespace` (string, default: `/runtime_link_attacher`)
  - Namespace where services are created.
- `service_timeout_sec` (double, default: `2.0`)
  - Maximum wait time for a request to be consumed by the simulation update step.
  - If the simulation is paused or not stepping, calls can time out.

## Service API

### `runtime_link_attacher/srv/AttachLink`

Request:

```text
string parent_link
string child_link
```

Response:

```text
bool success
string message
```

Behavior:

- Resolves both names to Gazebo link entities.
- Creates a fixed detachable joint between parent and child.
- Returns an error if links cannot be resolved or are already attached.

### `runtime_link_attacher/srv/DetachLink`

Request/response fields are the same as `AttachLink`.

Behavior:

- Searches tracked attachments and matches by scoped name.
- Supports suffix matching (for convenience), but rejects ambiguous requests.
- Removes the corresponding detachable joint entity.

## Usage examples

### Attach links

```bash
ros2 service call /runtime_link_attacher/attach runtime_link_attacher/srv/AttachLink \
  "{parent_link: 'model_a::base_link', child_link: 'model_b::payload_link'}"
```

### Detach links

```bash
ros2 service call /runtime_link_attacher/detach runtime_link_attacher/srv/DetachLink \
  "{parent_link: 'model_a::base_link', child_link: 'model_b::payload_link'}"
```

## Naming recommendations

- Prefer fully scoped link names (`model::link`) to avoid ambiguity.
- If detach returns an ambiguity error, retry with more specific scoped names.

## Troubleshooting

- `Timed out waiting for simulation update...`
  - Ensure Gazebo is running and simulation is not paused.
- `Failed to resolve parent/child link`
  - Verify model and link names in the world.
- `Links are already attached`
  - Detach first, then attach again if needed.

## Standalone repository usage

If you keep this package in its own Git repository, this folder is already self-contained and can be used directly as `src/runtime_link_attacher` inside any ROS 2 workspace.


# UR5e + Robotiq 2F-85 — source audit and corrected patch

Date: 2026-12-06

## Confirmed runtime source path

`ur5e_simulation/launch/simulation.launch.py` obtains the installed `ur5e_simulation` package share directory and passes `<share>/models/workpiece` to `conveyor_manager`. `ConveyorManager::SpawnProduct()` selects `model_red.sdf`, `model_green.sdf`, or `model_blue.sdf` from that directory. Therefore, those three files—not `ur_gripper_gz/models/workpiece/model.sdf`—are the actual workpiece models used by the conveyor.

The earlier patch changed the package-local `ur_gripper_gz/models/workpiece/model.sdf` but did not change the active colored models. It therefore did not correct the workpiece geometry used by the live conveyor path.

## Findings

1. **Workpiece/gripper geometry:** active colored workpieces were `100 x 70 x 50 mm`; the Robotiq 2F-85 has a nominal maximum opening of `85 mm`. The 100 mm side cannot fit between the jaws. The pick planner chooses a feasible IK orientation; it does not explicitly score the object dimension against the jaw axis. To remove this orientation dependency, the active workpieces are changed to square `70 x 70 x 50 mm`.
2. **Mass/inertia consistency:** original active workpieces were 0.45 kg at `100 x 70 x 50 mm`. The patch preserves the original density and recalculates mass/inertia for `70 x 70 x 50 mm`: mass `0.315 kg`, Ixx=Iyy `0.00019425 kg m^2`, Izz `0.00025725 kg m^2`.
3. **Gripper stall detection:** the supplied `/joint_states` diagnostic shows the primary knuckle moving at about `0.008 rad/s` during the near-contact state. The configured stall threshold was `0.001 rad/s`, below that observed residual motion, so the controller may fail to classify a physically blocked gripper as stalled. The patch changes the threshold to `0.01 rad/s` and stall timeout to `0.5 s`. This is evidence-based tuning from the supplied trace, but still requires runtime confirmation in Gazebo.
4. **Mimic synchronization:** the five dependent joint signs in the synchronizer agree with the joint-state signs in the supplied trace. The source starts the mimic controller and synchronizer after the primary gripper controller. No mimic-sign change was made.
5. **Pick/lift behavior:** `moveit_connection.cpp` closes the physical gripper and relies on finger/workpiece contact and friction for lifting. It does not call the `runtime_link_attacher` service. The lift is planned from the current state; the dynamic workpiece is not added to MoveIt's planning scene. This is intentional in the current source because earlier notes document DART detachable-joint/contact-filtering problems. Physical retention still must be confirmed in the target simulator.
6. **Package discovery:** nested duplicate `ur_gripper_gz` and `ur_gripper_gz_moveit_config` copies under `ur_python_utilities` have `COLCON_IGNORE` markers, so they are not active colcon packages in this archive.

## Files changed in this corrected patch

- `src/ur5e_simulation/models/workpiece/model.sdf`
- `src/ur5e_simulation/models/workpiece/model_red.sdf`
- `src/ur5e_simulation/models/workpiece/model_green.sdf`
- `src/ur5e_simulation/models/workpiece/model_blue.sdf`
- `src/ur_gripper_gz/config/ur_gz_2f85_controllers.yaml`
- `src/ur_gripper_gz/models/workpiece/model.sdf` (kept consistent; not the conveyor's active model path)

The previously applied adapter-collision cleanup in `src/ur_gripper_gz/urdf/ur_gripper_2f85_gz_software_sync.urdf.xacro` is retained.

## Static validation performed

- Parsed 49 SDF/URDF/Xacro XML files successfully.
- Parsed the gripper controller YAML successfully.
- Compiled 102 Python source files with `py_compile` (only pre-existing invalid-escape SyntaxWarnings in upstream `ur_control/transformations.py`).
- Verified all four active workpiece SDFs have matching 70 x 70 x 50 mm collision and visual geometry, 0.315 kg mass, and recalculated box inertia.

## Not yet verified

This audit container does not provide the user's ROS 2 Jazzy / Gazebo Harmonic runtime or `colcon`. Therefore no ROS build, Gazebo launch, GripperCommand action test, physical contact test, or lift/place test was run. The patch corrects confirmed source-path/geometry and stall-threshold mismatches; it is not honest to claim the complete grasp-and-sort cycle is runtime-proven until the patched workspace is built and tested on the user's machine.

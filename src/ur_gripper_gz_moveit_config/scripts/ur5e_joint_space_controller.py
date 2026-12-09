#!/usr/bin/env python3
"""
UR5e + Robotiq 2F-85 joint-space waypoint controller (ROS 2 Jazzy / MoveItPy).

Safety-first first version:
- Plans one small joint-space test waypoint near the current Gazebo start state.
- Does NOT move unless --execute is supplied.
- Plans each waypoint from the robot's latest joint state.
- Uses MoveItPy/OMPL for planning and /execute_trajectory for execution.
- Does not bypass MoveIt or send raw joint commands.

After the first test succeeds, add verified waypoints to WAYPOINTS.
Do not add guessed joint angles for the conveyor approach until collision geometry
has been added to the MoveIt Planning Scene and validated.
"""

import argparse
import os
import numpy as np
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.logging import get_logger

from moveit_msgs.action import ExecuteTrajectory
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.utils import create_params_file_from_dict
from ament_index_python.packages import get_package_share_directory


# ---------------------------------------------------------------------------
# Packages and robot configuration
# ---------------------------------------------------------------------------

MOVEIT_PACKAGE = "ur_gripper_gz_moveit_config"
ROBOT_PACKAGE = "ur_gripper_gz"

UR_TYPE = "ur5e"
GRIPPER = "robotiq_2f85"

PLANNING_GROUP = "ur_manipulator"
ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

EXECUTE_ACTION = "/execute_trajectory"

# The existing SRDF test_configuration is intentionally very close to the
# measured Gazebo start state. It is a low-amplitude smoke test, NOT a pick pose.
# Values are radians and ordered by the joint names above.
WAYPOINTS = [
    {
        "name": "TEST_NEAR_START",
        "joints": {
            "shoulder_pan_joint": 1.54,
            "shoulder_lift_joint": -1.62,
            "elbow_joint": 1.40,
            "wrist_1_joint": -1.20,
            "wrist_2_joint": -1.60,
            "wrist_3_joint": -0.11,
        },
    },
]

PLANNING_TIME = 8.0
PLANNING_ATTEMPTS = 8
VELOCITY_SCALE = 0.10
ACCELERATION_SCALE = 0.10


def create_moveit_parameters():
    moveit_share = get_package_share_directory(MOVEIT_PACKAGE)
    robot_share = get_package_share_directory(ROBOT_PACKAGE)

    urdf_file = os.path.join(
        robot_share, "urdf", "ur_gripper_2f85_gz.urdf.xacro"
    )
    controllers_file = os.path.join(
        robot_share, "config", "ur_gz_2f85_controllers.yaml"
    )
    srdf_file = os.path.join(
        moveit_share, "srdf", "ur_gripper_gz.srdf.xacro"
    )
    moveit_controllers_file = os.path.join(
        moveit_share, "config", "moveit_controllers_robotiq_2f85.yaml"
    )

    config = (
        MoveItConfigsBuilder(
            robot_name="ur",
            package_name=MOVEIT_PACKAGE,
        )
        .robot_description(
            file_path=urdf_file,
            mappings={
                "name": UR_TYPE,
                "ur_type": UR_TYPE,
                "simulation_controllers": controllers_file,
            },
        )
        .robot_description_semantic(
            file_path=srdf_file,
            mappings={
                "name": UR_TYPE,
                "gripper": GRIPPER,
                "load_gripper": "true",
            },
        )
        .robot_description_kinematics(
            file_path=os.path.join(moveit_share, "config", "kinematics.yaml")
        )
        .joint_limits(
            file_path=os.path.join(moveit_share, "config", "joint_limits.yaml")
        )
        .trajectory_execution(file_path=moveit_controllers_file)
        .planning_pipelines(
            pipelines=["ompl"],
            default_planning_pipeline="ompl",
        )
        .to_moveit_configs()
    )

    parameters = config.to_dict()
    parameters["use_sim_time"] = True
    parameters["planning_scene_monitor_options"] = {
        "name": "planning_scene_monitor",
        "robot_description": "robot_description",
        "joint_state_topic": "/joint_states",
        "attached_collision_object_topic": "/moveit_cpp/planning_scene_monitor",
        "publish_planning_scene_topic": "/moveit_cpp/publish_planning_scene",
        "monitored_planning_scene_topic": "/moveit_cpp/monitored_planning_scene",
        "wait_for_initial_state_timeout": 10.0,
    }
    parameters["planning_pipelines"] = {"pipeline_names": ["ompl"]}
    parameters["plan_request_params"] = {
        "planning_attempts": PLANNING_ATTEMPTS,
        "planning_pipeline": "ompl",
        "planner_id": "RRTConnectkConfigDefault",
        "planning_time": PLANNING_TIME,
        "max_velocity_scaling_factor": VELOCITY_SCALE,
        "max_acceleration_scaling_factor": ACCELERATION_SCALE,
    }
    return parameters


def make_goal_state(robot, joint_values):
    """Build a joint-space goal for the UR5e arm."""
    joint_order = [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]

    positions = np.array(
        [joint_values[name] for name in joint_order],
        dtype=float
    )

    robot_state = RobotState(robot.get_robot_model())
    robot_state.set_joint_group_positions("ur_manipulator", positions)
    return robot_state

def plan_waypoint(arm, robot, waypoint, logger):
    # Lấy trạng thái hiện tại của robot
    arm.set_start_state_to_current_state()

    start_state = arm.get_start_state()
    current_positions = start_state.get_joint_group_positions(
        "ur_manipulator"
    )

    logger.info(
        f"MoveIt start joint positions: {current_positions}"
    )

    # Thiết lập trạng thái đích
    goal_state = make_goal_state(robot, waypoint["joints"])
    arm.set_goal_state(robot_state=goal_state)

    logger.info(f"Planning waypoint: {waypoint['name']}")

    # Lập kế hoạch
    result = arm.plan()

    if not result:
        logger.error(
            f"Planning failed at waypoint: {waypoint['name']}"
        )
        return None

    # Lấy trajectory
    trajectory_msg = result.trajectory.get_robot_trajectory_msg()
    jt = trajectory_msg.joint_trajectory

    # Kiểm tra điểm đầu trajectory
    if jt.points:
        first = jt.points[0]

        logger.info("========== TRAJECTORY START STATE ==========")

        for name, value in zip(jt.joint_names, first.positions):
            logger.info(
                f"START {name}: {value:.6f} rad"
            )

    point_count = len(jt.points)

    logger.info(
        f"Planning succeeded: {waypoint['name']} | "
        f"{point_count} trajectory points"
    )

    return result.trajectory
def execute_trajectory(robot, trajectory, logger):
    logger.info("Starting trajectory execution through MoveItPy...")

    try:
        success = robot.execute(trajectory, controllers=[])

        logger.info(f"MoveItPy execution result: {success}")

        if success:
            logger.info("Waypoint execution succeeded.")
            return True

        logger.error("Trajectory execution failed.")
        return False

    except Exception as exc:
        logger.error(f"MoveItPy execution error: {exc}")
        return False



def main():
    parser = argparse.ArgumentParser(
        description="Plan and optionally execute UR5e joint-space waypoints."
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually execute the planned trajectory. Without this flag, plan only.",
    )
    args = parser.parse_args()

    rclpy.init()
    logger = get_logger("ur5e_joint_space_controller")
    exit_code = 0
    executor_node = None

    try:
        params = create_moveit_parameters()
        params_file = create_params_file_from_dict(params, "/**")

        robot = MoveItPy(
            node_name="ur5e_joint_space_moveit",
            launch_params_filepaths=[params_file],
        )
        arm = robot.get_planning_component(PLANNING_GROUP)
        logger.info("MoveItPy initialized.")

        # Allow the planning-scene monitor to receive the current robot state.
        time.sleep(1.0)

        executor_node = rclpy.create_node(
            "ur5e_joint_space_trajectory_executor"
        )

        for index, waypoint in enumerate(WAYPOINTS, start=1):
            logger.info(
                f"========== WAYPOINT {index}/{len(WAYPOINTS)}: "
                f"{waypoint['name']} =========="
            )
            trajectory = plan_waypoint(arm, robot, waypoint, logger)
            if trajectory is None:
                exit_code = 1
                break

            if not args.execute:
                logger.info(
                    "PLAN-ONLY mode: trajectory was not executed. "
                    "Re-run with --execute after reviewing the plan."
                )
                continue

            if not execute_trajectory(robot, trajectory, logger):
                exit_code = 1
                break

            # Let joint_states and the planning-scene monitor settle before
            # planning the next waypoint from the actual current state.
            time.sleep(0.5)

    except Exception as exc:
        logger.error(f"Controller error: {exc}")
        exit_code = 1

    finally:
        if executor_node is not None:
            executor_node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        sys.stdout.flush()
        sys.stderr.flush()

    # Retain the teardown workaround used by the existing working planner.
    os._exit(exit_code)


if __name__ == "__main__":
    main()

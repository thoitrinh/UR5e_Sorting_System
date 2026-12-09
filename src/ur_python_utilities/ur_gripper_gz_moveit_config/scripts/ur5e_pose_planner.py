#!/usr/bin/env python3

import os
import sys
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import ExecuteTrajectory
from rclpy.logging import get_logger
from geometry_msgs.msg import PoseStamped

from ament_index_python.packages import get_package_share_directory
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.utils import create_params_file_from_dict

# =========================================================
# PACKAGE CONFIGURATION
# =========================================================

MOVEIT_PACKAGE = "ur_gripper_gz_moveit_config"
ROBOT_PACKAGE = "ur_gripper_gz"

UR_TYPE = "ur5e"
GRIPPER = "robotiq_2f85"

PLANNING_GROUP = "ur_manipulator"
TCP_LINK = "gripper_tip_link"

BASE_FRAME = "base_link"


# =========================================================
# TARGET POSE - APPROACH ABOVE PRODUCT
# =========================================================

TARGET_X = 0.40
TARGET_Y = -0.28
TARGET_Z = 0.60

# TCP points downward.
# Gripper closing direction is parallel to world Y.
TARGET_QX = 1.0
TARGET_QY = 0.0
TARGET_QZ = 0.0
TARGET_QW = 0.0


def create_moveit_config():

    moveit_share = get_package_share_directory(MOVEIT_PACKAGE)
    robot_share = get_package_share_directory(ROBOT_PACKAGE)

    urdf_file = os.path.join(
        robot_share,
        "urdf",
        "ur_gripper_2f85_gz.urdf.xacro"
    )

    controllers_file = os.path.join(
        robot_share,
        "config",
        "ur_gz_2f85_controllers.yaml"
    )

    srdf_file = os.path.join(
        moveit_share,
        "srdf",
        "ur_gripper_gz.srdf.xacro"
    )
    moveit_controllers_file = os.path.join(
        moveit_share,
        "config",
        "moveit_controllers_robotiq_2f85.yaml"
    )
    # Generate the same robot description used by Gazebo.
    config = (
        MoveItConfigsBuilder(
            robot_name="ur",
            package_name=MOVEIT_PACKAGE
        )
        .robot_description(
            file_path=urdf_file,
            mappings={
                "name": UR_TYPE,
                "ur_type": UR_TYPE,
                "simulation_controllers": controllers_file
            }
        )
        .robot_description_semantic(
            file_path=srdf_file,
            mappings={
                "name": UR_TYPE,
                "gripper": GRIPPER,
                "load_gripper": "true"
            }
        )
        .robot_description_kinematics(
            file_path=os.path.join(
                moveit_share, "config", "kinematics.yaml"
            )
        )
        .joint_limits(
            file_path=os.path.join(
                moveit_share, "config", "joint_limits.yaml"
            )
        )
        .trajectory_execution(
            file_path=moveit_controllers_file
        )
        .planning_pipelines(
            pipelines=["ompl"],
            default_planning_pipeline="ompl"
        )
        .to_moveit_configs()
    )

    parameters = config.to_dict()

    parameters["use_sim_time"] = True

    parameters["planning_scene_monitor_options"] = {
        "name": "planning_scene_monitor",
        "robot_description": "robot_description",
        "joint_state_topic": "/joint_states",
        "attached_collision_object_topic":
            "/moveit_cpp/planning_scene_monitor",
        "publish_planning_scene_topic":
            "/moveit_cpp/publish_planning_scene",
        "monitored_planning_scene_topic":
            "/moveit_cpp/monitored_planning_scene",
        "wait_for_initial_state_timeout": 10.0
    }

    parameters["planning_pipelines"] = {
        "pipeline_names": ["ompl"]
    }

    parameters["plan_request_params"] = {
        "planning_attempts": 5,
        "planning_pipeline": "ompl",
        "planner_id": "RRTConnectkConfigDefault",
        "planning_time": 5.0,
        "max_velocity_scaling_factor": 0.2,
        "max_acceleration_scaling_factor": 0.2
    }

    return parameters


def main():

    rclpy.init()

    logger = get_logger("ur5e_pose_planner")
    exit_code = 0
    node = None

    try:
        moveit_config = create_moveit_config()

        params_file = create_params_file_from_dict(
            moveit_config,
            "/**"
        )

        robot = MoveItPy(
            node_name="ur5e_moveit_py",
            launch_params_filepaths=[params_file]
        )

        arm = robot.get_planning_component(PLANNING_GROUP)

        logger.info("MoveItPy initialized successfully.")

        # Lấy trạng thái robot hiện tại
        arm.set_start_state_to_current_state()

        # Tạo vị trí mục tiêu
        target = PoseStamped()
        target.header.frame_id = BASE_FRAME

        target.pose.position.x = TARGET_X
        target.pose.position.y = TARGET_Y
        target.pose.position.z = TARGET_Z

        target.pose.orientation.x = TARGET_QX
        target.pose.orientation.y = TARGET_QY
        target.pose.orientation.z = TARGET_QZ
        target.pose.orientation.w = TARGET_QW

        logger.info(
            f"Planning target: "
            f"x={TARGET_X}, y={TARGET_Y}, z={TARGET_Z}"
        )

        arm.set_goal_state(
            pose_stamped_msg=target,
            pose_link=TCP_LINK
        )

        # Lập kế hoạch
        plan_result = arm.plan()

        if not plan_result:
            logger.error("PLANNING FAILED")
            exit_code = 1

        else:
            trajectory_msg = (
                plan_result.trajectory.get_robot_trajectory_msg()
            )

            logger.info(
                f"PLANNING SUCCESS - "
                f"{len(trajectory_msg.joint_trajectory.points)} points"
            )

            # Tạo node thực thi
            node = rclpy.create_node("ur5e_trajectory_executor")

            action_client = ActionClient(
                node,
                ExecuteTrajectory,
                "/execute_trajectory"
            )

            logger.info("Waiting for execution server...")

            if not action_client.wait_for_server(timeout_sec=10.0):
                logger.error("Execution server unavailable.")
                exit_code = 1

            else:
                goal = ExecuteTrajectory.Goal()
                goal.trajectory = trajectory_msg

                logger.info("Sending trajectory to UR5e...")

                send_future = action_client.send_goal_async(goal)

                rclpy.spin_until_future_complete(
                    node,
                    send_future,
                    timeout_sec=15.0
                )

                if not send_future.done():
                    logger.error("Goal response timeout.")
                    exit_code = 1

                else:
                    goal_handle = send_future.result()

                    if not goal_handle.accepted:
                        logger.error("Trajectory rejected.")
                        exit_code = 1

                    else:
                        logger.info("Trajectory accepted. Executing...")

                        result_future = goal_handle.get_result_async()

                        rclpy.spin_until_future_complete(
                            node,
                            result_future,
                            timeout_sec=60.0
                        )

                        if not result_future.done():
                            logger.error("Execution timeout.")
                            exit_code = 1

                        else:
                            result = result_future.result().result
                            error_code = result.error_code.val

                            logger.info(
                                f"MoveIt error code: {error_code}"
                            )

                            if error_code == 1:
                                logger.info("UR5e MOVEMENT SUCCESS!")
                            else:
                                logger.error("UR5e MOVEMENT FAILED.")
                                exit_code = 1

    except Exception as error:
        logger.error(f"MoveItPy error: {error}")
        exit_code = 1

    finally:
        if node is not None:
            node.destroy_node()

        try:
            rclpy.shutdown()
        except Exception:
            pass

        sys.stdout.flush()
        sys.stderr.flush()

        # Workaround cho lỗi teardown plugin C++ đã gặp trước đó
        os._exit(exit_code)


if __name__ == "__main__":
    main()

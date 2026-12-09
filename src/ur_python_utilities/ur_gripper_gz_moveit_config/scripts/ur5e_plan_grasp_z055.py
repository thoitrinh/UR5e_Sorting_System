#!/usr/bin/env python3

import sys
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from geometry_msgs.msg import Pose, Point
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.msg import (
    RobotState,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
)
from moveit_msgs.srv import GetPositionFK, GetMotionPlan


class PlanPregrasp(Node):

    def __init__(self):
        super().__init__("ur5e_plan_pregrasp")

        self.joint_state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            10
        )

        self.fk_client = self.create_client(
            GetPositionFK, "/compute_fk"
        )

        self.plan_client = self.create_client(
            GetMotionPlan, "/plan_kinematic_path"
        )

    def joint_callback(self, msg):
        self.joint_state = msg

    def get_joint_state(self):
        self.get_logger().info("Waiting for robot joint states...")

        deadline = self.get_clock().now().nanoseconds + 15_000_000_000

        while self.joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.2)

            if self.get_clock().now().nanoseconds > deadline:
                raise RuntimeError("Joint state timeout")

        return self.joint_state

    def get_current_orientation(self, joint_state):

        request = GetPositionFK.Request()
        request.header.frame_id = "base_link"
        request.fk_link_names = ["gripper_tip_link"]

        request.robot_state = RobotState()
        request.robot_state.joint_state = joint_state

        future = self.fk_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None or result.error_code.val != 1:
            raise RuntimeError("Forward kinematics failed")

        return result.pose_stamped[0].pose.orientation

    def create_goal_constraints(self, orientation):

        constraints = Constraints()
        constraints.name = "PREGRASP_HIGH"

        # Position constraint
        position = PositionConstraint()
        position.header.frame_id = "base_link"
        position.link_name = "gripper_tip_link"
        position.weight = 1.0

        region = BoundingVolume()

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.005]

        sphere_pose = Pose()
        sphere_pose.position.x = 0.40
        sphere_pose.position.y = -0.28
        sphere_pose.position.z = 0.55
        sphere_pose.orientation.w = 1.0

        region.primitives.append(sphere)
        region.primitive_poses.append(sphere_pose)
        position.constraint_region = region

        # Orientation constraint
        orient = OrientationConstraint()
        orient.header.frame_id = "base_link"
        orient.link_name = "gripper_tip_link"
        orient.orientation = orientation

        orient.absolute_x_axis_tolerance = 0.05
        orient.absolute_y_axis_tolerance = 0.05
        orient.absolute_z_axis_tolerance = 0.05
        orient.weight = 1.0

        constraints.position_constraints.append(position)
        constraints.orientation_constraints.append(orient)

        return constraints

    def run(self):

        if not self.fk_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("/compute_fk unavailable")

        if not self.plan_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("/plan_kinematic_path unavailable")

        joint_state = self.get_joint_state()
        orientation = self.get_current_orientation(joint_state)

        request = GetMotionPlan.Request()
        plan_request = request.motion_plan_request

        plan_request.group_name = "ur_manipulator"

        plan_request.start_state = RobotState()
        plan_request.start_state.joint_state = joint_state

        plan_request.goal_constraints = [
            self.create_goal_constraints(orientation)
        ]

        plan_request.allowed_planning_time = 10.0
        plan_request.num_planning_attempts = 5
        plan_request.max_velocity_scaling_factor = 0.15
        plan_request.max_acceleration_scaling_factor = 0.15

        plan_request.pipeline_id = "ompl"
        plan_request.planner_id = ""

        self.get_logger().info(
            "Planning path to PREGRASP_HIGH..."
        )

        future = self.plan_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None:
            raise RuntimeError("Planning service returned no result")

        response = result.motion_plan_response
        code = response.error_code.val

        print("\n========== MOTION PLAN RESULT ==========")
        print(f"MoveIt error code: {code}")
        print(f"MoveIt error message: {response.error_code.message}")
        print(f"Planning time: {response.planning_time:.3f} s")

        if code != 1:
            print("PLANNING FAILED")
            print("No trajectory will be executed.")
            return

        trajectory = response.trajectory
        points = trajectory.joint_trajectory.points
        names = trajectory.joint_trajectory.joint_names

        if not points:
            raise RuntimeError("Planner returned an empty trajectory")

        final_time = points[-1].time_from_start.sec
        final_time += points[-1].time_from_start.nanosec / 1e9

        print("Planning: SUCCESS")
        print(f"Planning time: {response.planning_time:.3f} s")
        print(f"Trajectory points: {len(points)}")
        print(f"Trajectory duration: {final_time:.3f} s")
        print("\nJoint names:")
        for name in names:
            print("  ", name)

        print("\nStart joint positions:")
        for name, value in zip(names, points[0].positions):
            print(f"  {name}: {value:.5f} rad")

        print("\nFinal joint positions:")
        for name, value in zip(names, points[-1].positions):
            print(f"  {name}: {value:.5f} rad")

        print("\nSUCCESS: MoveIt generated a trajectory.")
        print("NOTE: Trajectory has NOT been executed.")
        print("========================================")


def main():

    rclpy.init()
    node = PlanPregrasp()
    exit_code = 0

    try:
        node.run()
    except Exception as error:
        node.get_logger().error(str(error))
        exit_code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == "__main__":
    main()

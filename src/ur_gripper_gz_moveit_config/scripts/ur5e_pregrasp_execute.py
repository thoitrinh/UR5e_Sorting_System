#!/usr/bin/env python3

import sys
import copy
import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.msg import (
    RobotState,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
)

from moveit_msgs.srv import (
    GetPositionFK,
    GetMotionPlan,
    GetStateValidity,
)

from control_msgs.action import FollowJointTrajectory


class PregraspExecute(Node):

    def __init__(self):
        super().__init__("ur5e_pregrasp_execute")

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

        self.validity_client = self.create_client(
            GetStateValidity, "/check_state_validity"
        )

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/scaled_joint_trajectory_controller/follow_joint_trajectory"
        )

    def joint_callback(self, msg):
        self.joint_state = msg

    def wait_service(self, client, name):
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError(f"Service unavailable: {name}")

    def get_state(self):
        deadline = time.monotonic() + 15

        while self.joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.2)

            if time.monotonic() > deadline:
                raise RuntimeError("Joint state timeout")

        return copy.deepcopy(self.joint_state)

    def get_orientation(self, state):

        request = GetPositionFK.Request()
        request.header.frame_id = "base_link"
        request.fk_link_names = ["gripper_tip_link"]
        request.robot_state = RobotState()
        request.robot_state.joint_state = state

        future = self.fk_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None or result.error_code.val != 1:
            raise RuntimeError("FK failed")

        return result.pose_stamped[0].pose.orientation

    def make_constraints(self, orientation):

        constraints = Constraints()
        constraints.name = "PREGRASP_HIGH"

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
        sphere_pose.position.z = 0.62
        sphere_pose.orientation.w = 1.0

        region.primitives.append(sphere)
        region.primitive_poses.append(sphere_pose)
        position.constraint_region = region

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

    def plan_once(self, state, orientation):

        request = GetMotionPlan.Request()
        plan = request.motion_plan_request

        plan.group_name = "ur_manipulator"

        plan.start_state = RobotState()
        plan.start_state.joint_state = state

        plan.goal_constraints = [
            self.make_constraints(orientation)
        ]

        plan.allowed_planning_time = 10.0
        plan.num_planning_attempts = 5
        plan.max_velocity_scaling_factor = 0.15
        plan.max_acceleration_scaling_factor = 0.15

        # Same pipeline and planner selection as the
        # previously successful ur5e_plan_pregrasp.py.
        plan.pipeline_id = "ompl"
        plan.planner_id = ""

        future = self.plan_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None:
            return None, "No response from MoveIt"

        response = result.motion_plan_response

        if response.error_code.val != 1:
            return None, f"MoveIt error {response.error_code.val}"

        if not response.trajectory.joint_trajectory.points:
            return None, "Empty trajectory"

        return response.trajectory.joint_trajectory, None

    def plan_with_retry(self):

        print("\n========== PLANNING ==========")

        for attempt in range(1, 6):

            print(f"\nPlanning attempt {attempt}/5")

            state = self.get_state()
            orientation = self.get_orientation(state)

            trajectory, error = self.plan_once(
                state, orientation
            )

            if trajectory is not None:
                print("Planning SUCCESS")
                print(f"Trajectory points: {len(trajectory.points)}")
                print(
                    "Trajectory duration: "
                    f"{trajectory.points[-1].time_from_start.sec + trajectory.points[-1].time_from_start.nanosec / 1e9:.3f} s"
                )
                return trajectory, state

            print(f"Planning attempt failed: {error}")

            if attempt < 5:
                time.sleep(0.5)

        raise RuntimeError(
            "All 5 planning attempts failed. Robot will NOT move."
        )

    def validate_trajectory(self, trajectory, start_state):

        print("\n========== COLLISION VALIDATION ==========")

        names = list(start_state.name)

        if len(names) != len(start_state.position):
            raise RuntimeError("Invalid current joint state")

        index = {name: i for i, name in enumerate(names)}

        for joint in trajectory.joint_names:
            if joint not in index:
                raise RuntimeError(
                    f"Missing joint in current state: {joint}"
                )

        # Ensure the planned trajectory starts close to
        # the actual robot state.
        first = trajectory.points[0]

        for joint, planned_position in zip(
            trajectory.joint_names, first.positions
        ):
            actual_position = start_state.position[index[joint]]

            if abs(planned_position - actual_position) > 0.05:
                raise RuntimeError(
                    f"Start-state mismatch at {joint}. "
                    "Replanning required; robot will NOT move."
                )

        for i, point in enumerate(trajectory.points):

            state = copy.deepcopy(start_state)

            for joint, position in zip(
                trajectory.joint_names, point.positions
            ):
                state.position[index[joint]] = position

            request = GetStateValidity.Request()
            request.robot_state = RobotState()
            request.robot_state.joint_state = state
            request.group_name = "ur_manipulator"

            future = self.validity_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)

            result = future.result()

            if result is None:
                raise RuntimeError(
                    f"No validity response at point {i + 1}"
                )

            if not result.valid:
                raise RuntimeError(
                    f"Collision detected at trajectory point {i + 1}. "
                    "Robot will NOT move."
                )

            if (i + 1) % 10 == 0 or i == len(trajectory.points) - 1:
                print(
                    f"Validated {i + 1}/{len(trajectory.points)} points"
                )

        print("All sampled trajectory states are valid.")

    def execute(self, trajectory):

        print("\n========== EXECUTION ==========")

        if not self.action_client.wait_for_server(timeout_sec=15):
            raise RuntimeError(
                "Trajectory controller unavailable. Robot will NOT move."
            )

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        print("Sending trajectory to UR5e...")

        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        handle = future.result()

        if handle is None or not handle.accepted:
            raise RuntimeError("Controller rejected trajectory")

        print("Controller accepted trajectory. Waiting for completion...")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        wrapped_result = result_future.result()

        if wrapped_result is None:
            raise RuntimeError("No controller result received")

        result = wrapped_result.result

        if wrapped_result.status != 4 or result.error_code != 0:
            raise RuntimeError(
                f"Execution failed: status={wrapped_result.status}, "
                f"controller error={result.error_code}"
            )

        print("\nSUCCESS: UR5e reached PREGRASP_HIGH.")
        print("Gripper remains open/unchanged.")

    def run(self):

        self.wait_service(self.fk_client, "/compute_fk")
        self.wait_service(self.plan_client, "/plan_kinematic_path")
        self.wait_service(self.validity_client, "/check_state_validity")

        if not self.action_client.wait_for_server(timeout_sec=15):
            raise RuntimeError(
                "Trajectory controller unavailable. Robot will NOT move."
            )

        trajectory, start_state = self.plan_with_retry()

        self.validate_trajectory(trajectory, start_state)

        print("\nAll checks passed.")
        print("Robot will now move to PREGRASP_HIGH.")

        self.execute(trajectory)


def main():

    rclpy.init()
    node = PregraspExecute()
    code = 0

    try:
        node.run()

    except Exception as error:
        node.get_logger().error(str(error))
        code = 1

    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(code)


if __name__ == "__main__":
    main()

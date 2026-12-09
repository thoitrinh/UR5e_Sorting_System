#!/usr/bin/env python3

import sys
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetPositionFK
from moveit_msgs.msg import RobotState


class TestIK(Node):

    def __init__(self):
        super().__init__("ur5e_test_ik")

        self.joint_state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            10
        )

        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik"
        )

        self.fk_client = self.create_client(
            GetPositionFK, "/compute_fk"
        )

    def joint_callback(self, msg):
        self.joint_state = msg

    def wait_state(self):
        self.get_logger().info("Waiting for joint states...")

        deadline = self.get_clock().now().nanoseconds + 15_000_000_000

        while self.joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.2)

            if self.get_clock().now().nanoseconds > deadline:
                raise RuntimeError("Joint state timeout")

        return self.joint_state

    def get_tcp_orientation(self, state):

        request = GetPositionFK.Request()
        request.header.frame_id = "base_link"
        request.fk_link_names = ["gripper_tip_link"]

        request.robot_state = RobotState()
        request.robot_state.joint_state = state

        future = self.fk_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None or result.error_code.val != 1:
            raise RuntimeError("Could not calculate TCP orientation")

        return result.pose_stamped[0].pose.orientation

    def test_pose(self, state, orientation, z):

        request = GetPositionIK.Request()
        ik = request.ik_request

        ik.group_name = "ur_manipulator"
        ik.robot_state = RobotState()
        ik.robot_state.joint_state = state

        ik.ik_link_name = "gripper_tip_link"
        ik.avoid_collisions = True
        ik.timeout.sec = 3

        ik.pose_stamped = PoseStamped()
        ik.pose_stamped.header.frame_id = "base_link"

        ik.pose_stamped.pose.position.x = 0.40
        ik.pose_stamped.pose.position.y = -0.28
        ik.pose_stamped.pose.position.z = z

        ik.pose_stamped.pose.orientation = orientation

        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        result = future.result()

        if result is None:
            return False, "No response", None

        code = result.error_code.val

        if code != 1:
            return False, result.error_code.message or f"Error {code}", None

        solution = dict(zip(
            result.solution.joint_state.name,
            result.solution.joint_state.position
        ))

        return True, "IK solution found", solution

    def run(self):

        if not self.ik_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("/compute_ik unavailable")

        if not self.fk_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("/compute_fk unavailable")

        state = self.wait_state()
        orientation = self.get_tcp_orientation(state)

        print("\n========== IK TEST ==========")
        print("Target X: 0.40 m")
        print("Target Y: -0.28 m")
        print("Orientation: current TCP orientation")
        print("Collision avoidance: ENABLED")

        # Candidate TCP heights, not execution commands.
        candidates = [
            ("PREGRASP_HIGH", 0.62),
            ("PREGRASP_LOW", 0.57),
            ("GRASP_CANDIDATE", 0.55),
        ]

        for name, z in candidates:

            print(f"\n--- {name}: Z = {z:.3f} m ---")

            success, message, solution = self.test_pose(
                state, orientation, z
            )

            print("Result:", message)

            if success:
                print("Joint solution:")
                for joint in (
                    "shoulder_pan_joint",
                    "shoulder_lift_joint",
                    "elbow_joint",
                    "wrist_1_joint",
                    "wrist_2_joint",
                    "wrist_3_joint",
                ):
                    print(f"  {joint}: {solution.get(joint, float('nan')):.5f}")

                print("IK: SUCCESS")
            else:
                print("IK: FAILED")

        print("\n=============================")
        print("TEST ONLY - NO ROBOT MOTION")


def main():

    rclpy.init()
    node = TestIK()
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

#!/usr/bin/env python3

import sys
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity


ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class CollisionChecker(Node):

    def __init__(self):
        super().__init__("ur5e_collision_check")

        self.latest_state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            10
        )

        self.client = self.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

    def joint_callback(self, msg):
        self.latest_state = msg

    def wait_for_robot_state(self):
        self.get_logger().info("Waiting for current robot state...")

        deadline = time.monotonic() + 15.0
        stable_samples = 0

        while time.monotonic() < deadline:

            rclpy.spin_once(self, timeout_sec=0.2)

            if self.latest_state is None:
                continue

            msg = self.latest_state
            positions = dict(zip(msg.name, msg.position))
            velocities = dict(zip(msg.name, msg.velocity))

            if not all(j in positions for j in ARM_JOINTS):
                continue

            stable = all(
                abs(velocities.get(j, 999.0)) < 0.02
                for j in ARM_JOINTS
            )

            if stable:
                stable_samples += 1
            else:
                stable_samples = 0

            if stable_samples >= 3:
                self.get_logger().info(
                    "Robot arm state is stable."
                )
                return msg

        raise RuntimeError(
            "Could not obtain a stable robot arm state."
        )

    def check(self):

        if not self.client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(
                "/check_state_validity is unavailable."
            )

        msg = self.wait_for_robot_state()

        request = GetStateValidity.Request()
        request.robot_state = RobotState()
        request.robot_state.joint_state = msg
        request.robot_state.is_diff = False
        request.group_name = "ur_manipulator"

        self.get_logger().info(
            "Checking robot collision state in MoveIt..."
        )

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            raise RuntimeError(str(future.exception()))

        result = future.result()

        print("\n========== COLLISION CHECK RESULT ==========")
        print("Planning group:", request.group_name)
        print("Robot state valid:", result.valid)
        print("Number of contacts:", len(result.contacts))

        for index, contact in enumerate(result.contacts, 1):
            print(f"\nContact {index}:")
            print("  Body 1:", contact.contact_body_1)
            print("  Body 2:", contact.contact_body_2)
            print("  Depth:", contact.depth)

        if result.valid:
            print("\nSUCCESS: Current robot state is collision-free.")
        else:
            print("\nWARNING: MoveIt reports an invalid robot state.")
            print("Do not execute robot motion yet.")

        print("============================================\n")

        return result.valid


def main():

    rclpy.init()
    node = CollisionChecker()
    exit_code = 0

    try:
        if not node.check():
            exit_code = 1

    except Exception as error:
        node.get_logger().error(str(error))
        exit_code = 1

    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == "__main__":
    main()

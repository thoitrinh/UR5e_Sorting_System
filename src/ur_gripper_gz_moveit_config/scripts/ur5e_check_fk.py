#!/usr/bin/env python3

import sys
import rclpy

from rclpy.node import Node
from std_msgs.msg import Header
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK


class CheckFK(Node):

    def __init__(self):
        super().__init__("ur5e_check_fk")

        self.joint_state = None

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            10
        )

        self.client = self.create_client(
            GetPositionFK,
            "/compute_fk"
        )

    def joint_callback(self, msg):
        self.joint_state = msg

    def run(self):

        if not self.client.wait_for_service(timeout_sec=15):
            raise RuntimeError("/compute_fk unavailable")

        self.get_logger().info("Waiting for robot joint states...")

        deadline = self.get_clock().now().nanoseconds + 15_000_000_000

        while self.joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.2)

            if self.get_clock().now().nanoseconds > deadline:
                raise RuntimeError("No joint state received")

        request = GetPositionFK.Request()
        request.header = Header()
        request.header.frame_id = "base_link"
        request.fk_link_names = [
            "tool0",
            "gripper_tip_link"
        ]

        from moveit_msgs.msg import RobotState
        request.robot_state = RobotState()
        request.robot_state.joint_state = self.joint_state

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception():
            raise RuntimeError(str(future.exception()))

        result = future.result()

        if result.error_code.val != 1:
            raise RuntimeError(
                f"FK failed: error code {result.error_code.val}"
            )

        print("\n========== FORWARD KINEMATICS ==========")

        for name, pose in zip(
            request.fk_link_names,
            result.pose_stamped
        ):
            p = pose.pose.position
            q = pose.pose.orientation

            print(f"\n{name}")
            print(f"Position: x={p.x:.5f}, y={p.y:.5f}, z={p.z:.5f}")
            print(f"Orientation: x={q.x:.5f}, y={q.y:.5f}, "
                  f"z={q.z:.5f}, w={q.w:.5f}")

        print("\n========================================")


def main():

    rclpy.init()
    node = CheckFK()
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

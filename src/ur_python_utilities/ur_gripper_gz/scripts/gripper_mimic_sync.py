#!/usr/bin/env python3
"""Synchronize the five passive Robotiq 2F-85 joints from the actuated knuckle.

The active Gazebo xacro intentionally exposes position command interfaces for
all six joints. gripper_controller owns the left knuckle; the forward command
controller owns the other five. This node mirrors measured primary-joint state
onto those five command interfaces.
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class GripperMimicSync(Node):
    def __init__(self):
        super().__init__("gripper_mimic_sync")
        self.primary = "robotiq_85_left_knuckle_joint"
        self.mimic_joints = [
            "robotiq_85_right_knuckle_joint",
            "robotiq_85_left_inner_knuckle_joint",
            "robotiq_85_right_inner_knuckle_joint",
            "robotiq_85_left_finger_tip_joint",
            "robotiq_85_right_finger_tip_joint",
        ]
        # Order must exactly match gripper_mimic_controller.joints in YAML.
        self.multipliers = [-1.0, 1.0, -1.0, -1.0, 1.0]
        self.primary_position = None
        self.last_state_time = None
        self.last_missing_log = 0.0
        self.last_stale_log = 0.0
        self.sub = self.create_subscription(
            JointState, "/joint_states", self.on_state, 50)
        self.pub = self.create_publisher(
            Float64MultiArray, "/gripper_mimic_controller/commands", 10)
        self.timer = self.create_timer(0.01, self.publish_targets)
        self.get_logger().info(
            "Robotiq mimic sync ready; primary=%s; mimic joints=%d" %
            (self.primary, len(self.mimic_joints)))

    def on_state(self, msg):
        try:
            idx = msg.name.index(self.primary)
            self.primary_position = float(msg.position[idx])
            self.last_state_time = time.monotonic()
        except (ValueError, IndexError, TypeError):
            now = time.monotonic()
            if now - self.last_missing_log > 5.0:
                self.get_logger().error(
                    "Primary joint %s is missing from /joint_states; mimic outputs paused."
                    % self.primary)
                self.last_missing_log = now

    def publish_targets(self):
        if self.primary_position is None or self.last_state_time is None:
            return
        age = time.monotonic() - self.last_state_time
        if age > 0.5:
            now = time.monotonic()
            if now - self.last_stale_log > 5.0:
                self.get_logger().error(
                    "/joint_states is stale (%.2f s); refusing to send stale mimic targets." % age)
                self.last_stale_log = now
            return
        msg = Float64MultiArray()
        msg.data = [m * self.primary_position for m in self.multipliers]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = GripperMimicSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

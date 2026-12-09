#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

class GripperMimicSync(Node):
    def __init__(self):
        super().__init__("gripper_mimic_sync")
        self.q = None
        self.primary = "robotiq_85_left_knuckle_joint"
        self.multipliers = [-1.0, 1.0, -1.0, -1.0, 1.0]
        self.sub = self.create_subscription(JointState, "/joint_states", self.on_state, 20)
        self.pub = self.create_publisher(Float64MultiArray, "/gripper_mimic_controller/commands", 10)
        self.timer = self.create_timer(0.01, self.publish_targets)
        self.get_logger().info("Robotiq software mimic synchronizer started.")

    def on_state(self, msg):
        try:
            self.q = float(msg.position[msg.name.index(self.primary)])
        except (ValueError, IndexError):
            pass

    def publish_targets(self):
        if self.q is None:
            return
        msg = Float64MultiArray()
        msg.data = [m * self.q for m in self.multipliers]
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = GripperMimicSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

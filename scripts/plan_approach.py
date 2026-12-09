#!/usr/bin/env python3

import sys
import rclpy

from rclpy.node import Node
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    JointConstraint,
    DisplayTrajectory
)


class PlanApproach(Node):

    def __init__(self):
        super().__init__('plan_approach')

        self.client = self.create_client(
            GetMotionPlan,
            '/plan_kinematic_path'
        )

        self.publisher = self.create_publisher(
            DisplayTrajectory,
            '/display_planned_path',
            10
        )

    def plan(self):

        self.get_logger().info('Dang cho MoveIt...')

        if not self.client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                'Khong tim thay /plan_kinematic_path'
            )
            return

        request = GetMotionPlan.Request()
        motion = MotionPlanRequest()

        motion.group_name = 'ur_manipulator'
        motion.start_state.is_diff = True

        motion.pipeline_id = 'ompl'
        motion.planner_id = 'RRTConnect'
        motion.num_planning_attempts = 10
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = 0.10
        motion.max_acceleration_scaling_factor = 0.10

        joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        target_positions = [
            1.5702987755,
            -1.4019998386,
            2.0930640524,
            -2.5714613064,
            -1.5708332574,
            0.0008321470
        ]

        constraints = Constraints()

        for name, position in zip(
            joint_names, target_positions
        ):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = position
            joint.tolerance_above = 0.005
            joint.tolerance_below = 0.005
            joint.weight = 1.0

            constraints.joint_constraints.append(joint)

        motion.goal_constraints.append(constraints)

        request.motion_plan_request = motion

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('Khong nhan duoc ket qua.')
            return

        response = future.result().motion_plan_response

        self.get_logger().info(
            f'MoveIt error code: {response.error_code.val}'
        )

        if response.error_code.val != 1:
            self.get_logger().error(
                'Khong tim duoc duong di an toan.'
            )
            return

        trajectory = response.trajectory

        if not trajectory.joint_trajectory.points:
            self.get_logger().error('Trajectory rong.')
            return

        display = DisplayTrajectory()
        display.trajectory_start = response.trajectory_start
        display.trajectory.append(trajectory)

        self.publisher.publish(display)

        self.get_logger().info(
            f'Lap ke hoach thanh cong! '
            f'So diem: {len(trajectory.joint_trajectory.points)}'
        )

        self.get_logger().info(
            'Da gui duong di len RViz. CHUA di chuyen robot.'
        )


def main():
    rclpy.init()

    node = PlanApproach()

    try:
        node.plan()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

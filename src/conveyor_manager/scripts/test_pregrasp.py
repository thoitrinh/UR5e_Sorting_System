#!/usr/bin/env python3

import sys
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Header
from geometry_msgs.msg import Pose, Quaternion
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
    PlanningOptions
)


class TestPreGrasp(Node):

    def __init__(self):
        super().__init__('test_pregrasp')

        self.client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )

    def run_test(self):

        self.get_logger().info(
            'Dang cho MoveIt 2...'
        )

        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'Khong tim thay MoveIt action /move_action'
            )
            return

        # Tao yeu cau lap ke hoach
        request = MotionPlanRequest()

        request.group_name = 'ur_manipulator'
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.15
        request.max_acceleration_scaling_factor = 0.15
        request.pipeline_id = 'ompl'
        request.planner_id = 'RRTConnectkConfigDefault'

        constraints = Constraints()

        # Diem TCP can tiep can
        position = PositionConstraint()

        position.header.frame_id = 'base_link'
        position.link_name = 'gripper_tip_link'
        position.weight = 1.0

        region = BoundingVolume()

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.015]

        target_pose = Pose()
        target_pose.position.x = -0.133
        target_pose.position.y = 0.552
        target_pose.position.z = 0.479

        region.primitives.append(sphere)
        region.primitive_poses.append(target_pose)

        position.constraint_region = region

        constraints.position_constraints.append(position)

        # Giu nguyen huong dau kep hien tai
        orientation = OrientationConstraint()

        orientation.header.frame_id = 'base_link'
        orientation.link_name = 'gripper_tip_link'

        orientation.orientation = Quaternion(
            x=0.988,
            y=0.0,
            z=0.0,
            w=-0.154
        )

        orientation.absolute_x_axis_tolerance = 0.10
        orientation.absolute_y_axis_tolerance = 0.10
        orientation.absolute_z_axis_tolerance = 0.10
        orientation.weight = 1.0

        constraints.orientation_constraints.append(
            orientation
        )

        request.goal_constraints.append(constraints)

        # Chi lap ke hoach, KHONG di chuyen robot
        options = PlanningOptions()
        options.plan_only = True
        options.replan = False

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = options

        self.get_logger().info(
            'Dang lap ke hoach den diem tiep can...'
        )

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                'MoveIt tu choi yeu cau.'
            )
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future
        )

        result = result_future.result().result
        error_code = result.error_code.val

        if error_code == 1:
            self.get_logger().info(
                'THANH CONG: MoveIt da tim duoc duong di!'
            )
            self.get_logger().info(
                'Robot chua di chuyen. Day chi la ket qua lap ke hoach.'
            )
        else:
            self.get_logger().error(
                f'Lap ke hoach that bai. MoveIt error code: {error_code}'
            )


def main():
    rclpy.init()

    node = TestPreGrasp()

    try:
        node.run_test()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


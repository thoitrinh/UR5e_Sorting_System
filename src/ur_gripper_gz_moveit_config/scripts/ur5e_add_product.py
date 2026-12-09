#!/usr/bin/env python3

import math
import sys
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene, CollisionObject
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive


class AddProduct(Node):

    def __init__(self):
        super().__init__("ur5e_add_product")

        self.apply_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )

        self.get_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

    def create_product(self):

        obj = CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = "product_01"

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.10, 0.07, 0.05]

        pose = Pose()
        pose.position.x = 0.40
        pose.position.y = -0.28
        pose.position.z = 0.4875

        # Product orientation follows conveyor orientation
        yaw = -math.pi / 2.0
        pose.orientation.z = math.sin(yaw / 2.0)
        pose.orientation.w = math.cos(yaw / 2.0)

        obj.primitives.append(box)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD

        return obj

    def run(self):

        if not self.apply_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("apply_planning_scene unavailable")

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(
            self.create_product()
        )

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.apply_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() or not future.result().success:
            raise RuntimeError("Could not add product to MoveIt")

        self.get_logger().info("Product added to Planning Scene.")

        if not self.get_client.wait_for_service(timeout_sec=15):
            raise RuntimeError("get_planning_scene unavailable")

        from moveit_msgs.msg import PlanningSceneComponents

        check = GetPlanningScene.Request()
        check.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        future = self.get_client.call_async(check)
        rclpy.spin_until_future_complete(self, future)

        if future.exception():
            raise RuntimeError(str(future.exception()))

        objects = future.result().scene.world.collision_objects
        product = next(
            (o for o in objects if o.id == "product_01"), None
        )

        if product is None or not product.primitives:
            raise RuntimeError("Product geometry verification failed")

        self.get_logger().info(
            f"Verified product_01: {product.primitives[0].dimensions}"
        )


def main():

    rclpy.init()
    node = AddProduct()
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

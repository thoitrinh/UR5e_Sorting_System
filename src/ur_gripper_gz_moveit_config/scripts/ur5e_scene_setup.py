#!/usr/bin/env python3

import math
import sys

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    PlanningScene,
    CollisionObject,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive


class UR5eSceneSetup(Node):

    def __init__(self):
        super().__init__("ur5e_scene_setup")

        self.apply_client = self.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene"
        )

        self.get_client = self.create_client(
            GetPlanningScene,
            "/get_planning_scene"
        )

    # -------------------------------------------------
    # CREATE BOX
    # -------------------------------------------------
    def make_box(self, name, x, y, z, sx, sy, sz, yaw=-math.pi / 2):

        obj = CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = name

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(sx), float(sy), float(sz)]

        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)

        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = math.sin(yaw / 2.0)
        pose.orientation.w = math.cos(yaw / 2.0)

        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD

        return obj

    # -------------------------------------------------
    # BUILD COMPLETE SCENE
    # -------------------------------------------------
    def build_scene(self):

        objects = []

        # =============================================
        # 1. TWO CONVEYORS
        # =============================================

        conveyor_centers = [
            ("zone1", 0.40, 1.25),
            ("zone2", 0.40, 0.05),
        ]

        for zone, cx, cy in conveyor_centers:

            # Conveyor belt
            objects.append(self.make_box(
                f"{zone}_belt",
                cx, cy, 0.45,
                1.20, 0.45, 0.025
            ))

            # Side frames
            for side in (-1, 1):
                objects.append(self.make_box(
                    f"{zone}_frame_{side}",
                    cx + side * 0.255,
                    cy,
                    0.395,
                    1.25, 0.045, 0.11
                ))

            # Side guards
            for side in (-1, 1):
                objects.append(self.make_box(
                    f"{zone}_guard_{side}",
                    cx + side * 0.222,
                    cy,
                    0.475,
                    1.20, 0.012, 0.05
                ))

            # Four legs
            for sx in (-1, 1):
                for sy in (-1, 1):
                    objects.append(self.make_box(
                        f"{zone}_leg_{sx}_{sy}",
                        cx + sy * 0.19,
                        cy - sx * 0.48,
                        0.225,
                        0.045, 0.045, 0.45,
                        yaw=0.0
                    ))

            # Cross supports
            for side in (-1, 1):
                objects.append(self.make_box(
                    f"{zone}_cross_{side}",
                    cx,
                    cy - side * 0.48,
                    0.23,
                    0.045, 0.43, 0.045
                ))

        # =============================================
        # 2. THREE SORTING BINS
        # =============================================

        bins = [
            ("bin_red",   -0.65,  0.50),
            ("bin_green", -0.65,  0.00),
            ("bin_blue",  -0.65, -0.50),
        ]

        for name, cx, cy in bins:

            # Bottom
            objects.append(self.make_box(
                f"{name}_bottom",
                cx, cy, 0.01,
                0.42, 0.36, 0.02
            ))

            # Left and right walls
            for side in (-1, 1):
                objects.append(self.make_box(
                    f"{name}_side_{side}",
                    cx + side * 0.17,
                    cy,
                    0.135,
                    0.42, 0.02, 0.25
                ))

            # Front and back walls
            for side in (-1, 1):
                objects.append(self.make_box(
                    f"{name}_end_{side}",
                    cx,
                    cy - side * 0.20,
                    0.135,
                    0.02, 0.32, 0.25
                ))


        # =============================================
        # 3. OVERHEAD CAMERA GANTRY
        # World-to-base transform:
        # base_x = world_y + 0.75
        # base_y = -(world_x - 1.25)
        # =============================================

        # Two north-side support posts and their feet
        objects.append(self.make_box(
            "camera_gantry_post_left",
            0.90, 0.63, 0.875, 0.06, 0.06, 1.75, yaw=0.0
        ))
        objects.append(self.make_box(
            "camera_gantry_post_right",
            0.90, -0.53, 0.875, 0.06, 0.06, 1.75, yaw=0.0
        ))

        objects.append(self.make_box(
            "camera_gantry_foot_left",
            0.90, 0.63, 0.04, 0.22, 0.22, 0.08, yaw=0.0
        ))
        objects.append(self.make_box(
            "camera_gantry_foot_right",
            0.90, -0.53, 0.04, 0.22, 0.22, 0.08, yaw=0.0
        ))

        # Top beam: parallel to base Y
        objects.append(self.make_box(
            "camera_gantry_top_beam",
            0.90, 0.05, 1.72, 0.06, 1.22, 0.06, yaw=0.0
        ))

        # Cantilever arm: extends over Zone 2
        objects.append(self.make_box(
            "camera_gantry_cantilever",
            0.65, 0.05, 1.70, 0.56, 0.06, 0.06, yaw=0.0
        ))

        # Camera housing
        objects.append(self.make_box(
            "overhead_rgb_camera_body",
            0.40, 0.05, 1.58, 0.16, 0.12, 0.08, yaw=0.0
        ))

        if len(objects) != 44:
            raise RuntimeError(
                f"Expected 44 objects, got {len(objects)}"
            )

        return objects

    # -------------------------------------------------
    # APPLY SCENE THROUGH MOVEIT SERVICE
    # -------------------------------------------------
    def apply_scene(self, objects):

        self.get_logger().info(
            f"Waiting for /apply_planning_scene..."
        )

        if not self.apply_client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(
                "/apply_planning_scene is unavailable"
            )

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.apply_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            raise RuntimeError(
                f"ApplyPlanningScene failed: {future.exception()}"
            )

        response = future.result()

        if not response.success:
            raise RuntimeError(
                "MoveIt rejected the Planning Scene update"
            )

        self.get_logger().info(
            "MoveIt accepted the Planning Scene update."
        )

    # -------------------------------------------------
    # VERIFY SCENE GEOMETRY
    # -------------------------------------------------
    def verify_scene(self):

        self.get_logger().info(
            "Checking collision geometry in MoveIt..."
        )

        if not self.get_client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(
                "/get_planning_scene is unavailable"
            )

        request = GetPlanningScene.Request()

        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        future = self.get_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            raise RuntimeError(
                f"GetPlanningScene failed: {future.exception()}"
            )

        response = future.result()
        received = response.scene.world.collision_objects

        geometry_count = sum(
            1 for obj in received
            if len(obj.primitives) > 0
            and len(obj.primitive_poses) > 0
        )

        self.get_logger().info(
            f"Objects returned by MoveIt: {len(received)}"
        )

        self.get_logger().info(
            f"Objects containing box geometry: {geometry_count}"
        )

        missing = [
            obj.id for obj in received
            if not obj.primitives or not obj.primitive_poses
        ]

        if len(received) != 44 or geometry_count != 44:
            self.get_logger().error(
                "Planning Scene verification FAILED."
            )

            if missing:
                self.get_logger().error(
                    f"Objects without geometry: {missing}"
                )

            raise RuntimeError(
                "Expected 44 objects with valid box geometry."
            )

        self.get_logger().info(
            "SUCCESS: All 37 collision objects have box geometry."
        )

        # Print dimensions for a few representative objects
        for target in (
            "zone1_belt",
            "zone2_belt",
            "bin_red_bottom",
            "bin_green_bottom",
            "bin_blue_bottom",
        ):
            obj = next(
                (item for item in received if item.id == target),
                None
            )

            if obj is not None and obj.primitives:
                dims = obj.primitives[0].dimensions
                self.get_logger().info(
                    f"{target}: dimensions = {dims}"
                )


def main():

    rclpy.init()
    node = UR5eSceneSetup()

    try:
        objects = node.build_scene()

        node.get_logger().info(
            f"Created {len(objects)} collision objects."
        )

        node.apply_scene(objects)
        node.verify_scene()

    except Exception as error:
        node.get_logger().error(str(error))
        sys.exit_code = 1

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

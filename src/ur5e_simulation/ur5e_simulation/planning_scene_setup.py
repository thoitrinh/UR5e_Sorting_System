#!/usr/bin/env python3
"""Install static Gazebo geometry into MoveIt's planning scene.

Coordinates/dimensions mirror two_conveyor_test.sdf, camera_gantry, conveyors, and sorting_bins models.
Dynamic products are intentionally not represented as a fixed world obstacle.
"""
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import PlanningScene, CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


def box_object(object_id, x, y, z, sx, sy, sz):
    obj = CollisionObject()
    obj.header.frame_id = "world"
    obj.id = object_id
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [sx, sy, sz]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.w = 1.0
    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


class PlanningSceneSetup(Node):
    def __init__(self):
        super().__init__("planning_scene_setup")
        self.client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.success = False
        self.get_logger().info("Waiting for MoveIt /apply_planning_scene...")
        while rclpy.ok() and not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info("Waiting for planning scene service...")
        if not rclpy.ok():
            return
        self.apply_static_environment()

    def apply_static_environment(self):
        objects = []

        # Raised pedestal: 0.35 x 0.35 m footprint, top at z=0.20 m.
        objects.append(box_object(
            "ur5e_pedestal", 1.25, -1.00, 0.10, 0.35, 0.35, 0.20))

        # Camera gantry collision geometry. These dimensions and world poses
        # match the collision elements in models/camera_gantry/model.sdf.
        objects.extend([
            box_object("camera_gantry_post_left", 0.62, 0.15, 0.875,
                       0.06, 0.06, 1.75),
            box_object("camera_gantry_post_right", 1.78, 0.15, 0.875,
                       0.06, 0.06, 1.75),
            box_object("camera_gantry_top_beam", 1.20, 0.15, 1.72,
                       1.22, 0.06, 0.06),
            box_object("camera_gantry_cantilever", 1.20, -0.10, 1.70,
                       0.06, 0.56, 0.06),
            box_object("overhead_rgb_camera_body", 1.20, -0.35, 1.565,
                       0.18, 0.14, 0.09),
        ])

        # Conveyor belt collision surfaces. Side frames/guards are visual-only
        # in the supplied Gazebo models; these boxes represent actual belt solids.
        for name, cx in (("zone1", 0.0), ("zone2", 1.20)):
            objects.append(box_object(
                f"conveyor_{name}_belt", cx, -0.35, 0.45,
                1.20, 0.45, 0.025))

        # Sorting bin: bottom plate and four walls. Dimensions match
        # sorting_bins/model.sdf (0.42 x 0.36 base, 0.25 m wall height).
        # Keep RED and BLUE at their surveyed Gazebo positions. GREEN is
        # intentionally shifted 0.20 m along world -Y in the SDF world.
        # These MoveIt collision boxes must use the exact same model poses.
        bin_poses = (
            ("red", 0.75, -1.55),
            ("green", 1.25, -1.75),
            ("blue", 1.75, -1.55),
        )
        for color, cx, cy in bin_poses:
            objects.append(box_object(
                f"bin_{color}_floor", cx, cy, 0.01, 0.42, 0.36, 0.02))
            wall_z = 0.135
            wall_h = 0.25
            wall_t = 0.02
            inner_x = 0.42 - 2.0 * wall_t
            inner_y = 0.36 - 2.0 * wall_t
            objects.extend([
                box_object(f"bin_{color}_wall_xp", cx, cy + 0.17, wall_z,
                           0.42, wall_t, wall_h),
                box_object(f"bin_{color}_wall_xm", cx, cy - 0.17, wall_z,
                           0.42, wall_t, wall_h),
                box_object(f"bin_{color}_wall_yp", cx + 0.20, cy, wall_z,
                           wall_t, inner_y, wall_h),
                box_object(f"bin_{color}_wall_ym", cx - 0.20, cy, wall_z,
                           wall_t, inner_y, wall_h),
            ])

        if len(objects) != 23:
            raise RuntimeError(
                f"Expected 23 static collision objects, got {len(objects)}"
            )

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.client.call_async(request)
        future.add_done_callback(self.response_callback)

    def response_callback(self, future):
        try:
            result = future.result()
            if result and result.success:
                self.success = True
                self.get_logger().info(
                    "Planning Scene updated: pedestal, camera gantry, both conveyor belts, and all bin walls/floors added. "
                    "Bin centers: RED=(0.75,-1.55), GREEN=(1.25,-1.75), BLUE=(1.75,-1.55).")
            else:
                self.get_logger().error("MoveIt rejected the static environment Planning Scene.")
        except Exception as exc:
            self.get_logger().error(f"Planning Scene update failed: {exc}")
        finally:
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PlanningSceneSetup()
    try:
        if rclpy.ok():
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        success = node.success
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

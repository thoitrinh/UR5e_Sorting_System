#!/usr/bin/env python3

import os
import subprocess
import rclpy

from rclpy.node import Node


class ProductSpawner(Node):

    def __init__(self):
        super().__init__('product_spawner')

        # Cac tham so cau hinh
        self.declare_parameter('world', 'two_conveyor_test')
        self.declare_parameter('model_file', '')
        self.declare_parameter('product_name', 'product_001')

        self.declare_parameter('spawn_x', -0.35)
        self.declare_parameter('spawn_y', -0.35)
        self.declare_parameter('spawn_z', 0.4875)

        self.declare_parameter('spawn_yaw', 0.0)

        # Doc tham so
        self.world = self.get_parameter('world').value
        self.model_file = os.path.expanduser(
            self.get_parameter('model_file').value
        )
        self.product_name = self.get_parameter('product_name').value

        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_z = float(self.get_parameter('spawn_z').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)

        self.get_logger().info('Product Spawner da khoi dong.')

        if not self.model_file:
            self.get_logger().error(
                'Chua khai bao model_file.'
            )
            return

        if not os.path.isfile(self.model_file):
            self.get_logger().error(
                f'Khong tim thay file model: {self.model_file}'
            )
            return

        self.spawn_product()

    def spawn_product(self):

        command = [
            'ros2', 'run', 'ros_gz_sim', 'create',

            '-world', self.world,
            '-file', self.model_file,
            '-name', self.product_name,

            '-x', str(self.spawn_x),
            '-y', str(self.spawn_y),
            '-z', str(self.spawn_z),

            '-R', '0',
            '-P', '0',
            '-Y', str(self.spawn_yaw)
        ]

        self.get_logger().info(
            f'Dang cap phoi: {self.product_name}'
        )

        self.get_logger().info(
            f'Vi tri: x={self.spawn_x}, '
            f'y={self.spawn_y}, z={self.spawn_z}'
        )

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=30
            )

            if result.returncode == 0:

                self.get_logger().info(
                    f'TAO PHOI THANH CONG: {self.product_name}'
                )

                if result.stdout:
                    self.get_logger().info(result.stdout.strip())

            else:

                self.get_logger().error(
                    f'Tao phoi that bai. Ma loi: {result.returncode}'
                )

                if result.stdout:
                    self.get_logger().error(result.stdout.strip())

                if result.stderr:
                    self.get_logger().error(result.stderr.strip())

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                'Het thoi gian cho Gazebo tao phoi sau 30 giay.'
            )

        except Exception as error:
            self.get_logger().error(
                f'Loi khi tao phoi: {error}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = ProductSpawner()

    try:
        rclpy.spin_once(node, timeout_sec=0.5)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

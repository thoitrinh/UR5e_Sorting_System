import json
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_detection_node')

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.image_pub = self.create_publisher(
            Image, '/camera/detection_image', 10
        )

        self.detection_pub = self.create_publisher(
            String, '/camera/detections', 10
        )

        self.color_ranges = {
            'RED': [
                ((0, 100, 70), (10, 255, 255)),
                ((170, 100, 70), (180, 255, 255))
            ],
            'GREEN': [
                ((35, 70, 60), (85, 255, 255))
            ],
            'BLUE': [
                ((90, 70, 60), (135, 255, 255))
            ]
        }

        self.min_area = 300

        self.get_logger().info(
            'COLOR DETECTION READY: RED / GREEN / BLUE'
        )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
        except Exception as error:
            self.get_logger().error(str(error))
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        kernel = np.ones((5, 5), np.uint8)
        detections = []

        draw_colors = {
            'RED': (0, 0, 255),
            'GREEN': (0, 255, 0),
            'BLUE': (255, 0, 0)
        }

        for color, ranges in self.color_ranges.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

            for lower, upper in ranges:
                part = cv2.inRange(
                    hsv,
                    np.array(lower, dtype=np.uint8),
                    np.array(upper, dtype=np.uint8)
                )
                mask = cv2.bitwise_or(mask, part)

            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, kernel
            )
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_CLOSE, kernel
            )

            contours, _ = cv2.findContours(
                mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:
                area = cv2.contourArea(contour)

                if area < self.min_area:
                    continue

                x, y, w, h = cv2.boundingRect(contour)
                cx = x + w // 2
                cy = y + h // 2

                detections.append({
                    'color': color,
                    'center_px': [int(cx), int(cy)],
                    'bbox': [int(x), int(y), int(w), int(h)],
                    'area_px': float(area)
                })

                draw_color = draw_colors[color]

                cv2.rectangle(
                    frame, (x, y), (x + w, y + h),
                    draw_color, 2
                )

                cv2.putText(
                    frame,
                    f'{color} ({cx},{cy})',
                    (x, max(y - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    draw_color,
                    2
                )

        output = String()
        output.data = json.dumps(detections)
        self.detection_pub.publish(output)

        result = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )
        result.header = msg.header
        self.image_pub.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

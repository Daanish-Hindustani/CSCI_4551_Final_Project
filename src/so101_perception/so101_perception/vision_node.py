import json

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from so101_perception.detection import (
    COLOR_RANGES, color_candidates, find_objects, object_geometry, overhead_camera_pose,
)
from so101_perception.wrist_camera import measure_blobs


def is_rectangle(contour: np.ndarray) -> bool:
    approx = cv2.approxPolyDP(
        contour, 0.04 * cv2.arcLength(contour, True), True)
    return len(approx) == 4


def process(frame: np.ndarray) -> np.ndarray:
    annotated = frame.copy()
    for color in COLOR_RANGES:
        for _, contour in color_candidates(frame, color):
            if is_rectangle(contour):
                x, y, w, h = cv2.boundingRect(contour)
                cv2.rectangle(annotated, (x, y),
                              (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(annotated, f'{color} rectangle', (x, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

    cv2.putText(annotated, 'vision_node', (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    return annotated


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        self.publish_debug_image = self.declare_parameter(
            'publish_debug_image', True).value

        self.bridge = CvBridge()
        world = self.declare_parameter('overhead_world', '').value
        self.overhead_pose = overhead_camera_pose(world) if world else None
        self.geometry = object_geometry(world) if world else {}
        self.overhead_k = None

        self.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, 'camera_info', self.on_overhead_info, qos_profile_sensor_data)
        self.create_subscription(
            Image, 'wrist_image', self.on_wrist_image, qos_profile_sensor_data)

        self.overhead_pub = self.create_publisher(String, '~/overhead_objects', 1)
        self.wrist_pub = self.create_publisher(String, '~/wrist_blobs', 1)
        self.debug_pub = self.create_publisher(Image, '~/debug_image', 1)
        self.wrist_debug_pub = self.create_publisher(Image, '~/wrist_debug_image', 1)
        self.get_logger().info('vision_node started')

    def on_overhead_info(self, msg):
        k = np.array(msg.k).reshape(3, 3)
        self.overhead_k = k if k[0, 0] > 0 and k[1, 1] > 0 else None

    def decode(self, msg):
        try:
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().error(f'cv_bridge conversion failed: {error}')
            return None

    def publish_debug(self, publisher, frame, header):
        out = self.bridge.cv2_to_imgmsg(process(frame), encoding='bgr8')
        out.header = header
        publisher.publish(out)

    def on_image(self, msg):
        frame = self.decode(msg)
        if frame is None:
            return
        if self.overhead_pose is not None and self.overhead_k is not None:
            objects = find_objects(frame, self.overhead_k, self.overhead_pose, self.geometry)
            self.overhead_pub.publish(String(data=json.dumps(objects)))
        if self.publish_debug_image and self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(self.debug_pub, frame, msg.header)

    def on_wrist_image(self, msg):
        frame = self.decode(msg)
        if frame is None:
            return
        self.wrist_pub.publish(String(data=json.dumps(measure_blobs(frame))))
        if self.publish_debug_image and self.wrist_debug_pub.get_subscription_count() > 0:
            self.publish_debug(self.wrist_debug_pub, frame, msg.header)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

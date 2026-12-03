import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from so101_perception.detection import COLOR_RANGES, color_candidates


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
        # Topic names are generic; remap them in the launch file.
        self.image_sub = self.create_subscription(
            Image, 'image', self.on_image, qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, '~/debug_image', 1)

        self.get_logger().info('vision_node started')

    def on_image(self, msg: Image):
        try:
            # Convert from rgb8 to bgr8 so OpenCV colors are correct.
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().error(f'cv_bridge conversion failed: {error}')
            return

        annotated = process(frame)

        if self.publish_debug_image and self.debug_pub.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)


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

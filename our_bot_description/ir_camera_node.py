#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


class IRCameraNode(Node):
    def __init__(self):
        super().__init__('ir_camera_node')
        self.bridge = CvBridge()

        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.ir_pub = self.create_publisher(Image, '/camera/ir/image_raw', 10)

        self.get_logger().info("IR camera node ready — publishing to /camera/ir/image_raw")

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Convert to grayscale
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Boost warm/bright regions (fire will be very bright)
        # Normalize and apply gamma to make hot regions stand out
        normalized = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX)

        # Apply COLORMAP_INFERNO — black=cold, white/yellow=hot
        # Fire (bright orange/red in RGB) becomes very bright in this colormap
        ir_frame = cv2.applyColorMap(normalized, cv2.COLORMAP_INFERNO)

        ir_msg = self.bridge.cv2_to_imgmsg(ir_frame, encoding='bgr8')
        ir_msg.header = msg.header
        self.ir_pub.publish(ir_msg)


def main(args=None):
    rclpy.init(args=args)
    node = IRCameraNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""vision_publisher_node: simulated camera. Publishes candidate detections (camera frame) as JSON on
/vision/detections and the static TF base_link -> camera_link (camera 0.9 m above the table, looking down).
Candidates deliberately include bad ones: low confidence, valid=false, out of reach, too close to the base."""
import json
import math
import random

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

CAM_XYZ = (0.40, 0.0, 0.90)  # camera_link in base_link; rotated 180 deg about x so camera z points down


class Vision(Node):
    def __init__(self):
        super().__init__("vision_publisher_node")
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "base_link", "camera_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = CAM_XYZ
        t.transform.rotation.x = 1.0  # quaternion (1,0,0,0) = 180 deg about x
        self.tf = StaticTransformBroadcaster(self)
        self.tf.sendTransform(t)
        self.pub = self.create_publisher(String, "vision/detections", 10)
        self.create_timer(1.0, self.tick)

    @staticmethod
    def det(i, base_xyz, conf, valid=True):
        # base -> camera: x_c = x_b - 0.4, y_c = -y_b, z_c(depth) = 0.9 - z_b (+ pixel-ish noise)
        n = lambda: random.gauss(0, 0.002)
        return {"id": i, "frame_id": "camera_link", "confidence": conf, "valid": valid,
                "pose": {"x": base_xyz[0] - CAM_XYZ[0] + n(), "y": -base_xyz[1] + n(),
                         "z": CAM_XYZ[2] - base_xyz[2], "qx": 1.0, "qy": 0.0, "qz": 0.0, "qw": 0.0}}

    def tick(self):
        dets = [self.det(1, (0.50, -0.05, 0.02), 0.95),                 # good
                self.det(2, (0.45, 0.15, 0.02), 0.31),                  # low confidence
                self.det(3, (0.55, 0.20, 0.02), 0.97, valid=False),     # flagged invalid
                self.det(4, (1.00, 0.00, 0.02), 0.92),                  # out of reach
                self.det(5, (0.05, -0.05, 0.02), 0.90)]                 # inside the base keep-out
        self.pub.publish(String(data=json.dumps(dets)))


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

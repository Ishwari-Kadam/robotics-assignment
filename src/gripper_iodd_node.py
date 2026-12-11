#!/usr/bin/env python3
"""gripper_iodd_node: parses the IODD at startup and bridges the TG-200 over MQTT."""
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8

import iodd
from gripper_core import Bridge, GripperSim


class GripperNode(Node):
    def __init__(self):
        super().__init__("gripper_iodd_node")
        self.declare_parameter("iodd_file", os.environ.get("IODD_FILE", "/app/TwoGrip-TG200-IODD1.1.xml"))
        self.declare_parameter("travel_s", 1.0)  # time for a full open<->close stroke
        io = iodd.load(self.get_parameter("iodd_file").value)
        self.get_logger().info(f"IODD parsed: PDIn={io.pd_in} PDOut={io.pd_out} "
                               f"params={ {n: (p.index, p.access) for n, p in io.params.items()} }")
        self.bridge = Bridge(io, GripperSim(io, self.get_parameter("travel_s").value))
        self.pub = self.create_publisher(UInt8, "gripper/pd_in", 10)  # raw ProcessDataIn byte
        self.create_timer(0.02, self.step)

    def step(self):
        self.bridge.step()
        self.pub.publish(UInt8(data=self.bridge._last_in["raw"] if self.bridge._last_in else 0))


def main():
    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.bridge.c.loop_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""pick_place_node: validates detections, drives the simulated UR5e, and talks to the gripper over MQTT."""
import json
import sys
import threading
import time

import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped with tf2)
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String

import pnp_logic as L
from common import connect, new_client
from gripper_client import GripperClient
from ur5e import JOINTS, SimArm, fk_ros, rot_to_quat

PLACE = (0.35, -0.40, 0.02)
SCENARIOS = ["miss", "ok", "drop"]  # demo: cycle 1 misses the grasp, 2 is clean, 3 drops the part in transit


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place_node")
        for k, v in dict(cycles=3, min_conf=0.6, speed=1.0, demo=True).items():
            self.declare_parameter(k, v)
        self.tfb = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tfb, self)
        self.tfbr = tf2_ros.TransformBroadcaster(self)
        self.js = self.create_publisher(JointState, "joint_states", 10)
        self.create_subscription(String, "vision/detections", self.on_det, 10)
        self.dets = []
        self.mq = new_client("pick_place_state")
        connect(self.mq)
        self.grip = GripperClient(self.log)
        self.arm = SimArm(self.publish_q, speed=self.get_parameter("speed").value)

    def log(self, msg):
        self.get_logger().info(msg)
        self.mq.publish("pickplace/log", msg)

    def on_det(self, msg):
        self.dets = json.loads(msg.data)

    def publish_q(self, q):
        now = self.get_clock().now().to_msg()
        self.js.publish(JointState(header=Header(stamp=now, frame_id="base_link"), name=JOINTS, position=[float(x) for x in q]))
        T = fk_ros(q)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "base_link", "tool0"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, T[:3, 3])
        qx, qy, qz, qw = rot_to_quat(T[:3, :3])
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = qx, qy, qz, qw
        self.tfbr.sendTransform(t)

    def to_base(self, d):
        p = PoseStamped()
        p.header.frame_id = d["frame_id"]  # stamp 0 -> latest available transform
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (d["pose"][k] for k in "xyz")
        p.pose.orientation.x, p.pose.orientation.y = d["pose"]["qx"], d["pose"]["qy"]
        p.pose.orientation.z, p.pose.orientation.w = d["pose"]["qz"], d["pose"]["qw"]
        o = self.tfb.transform(p, "base_link", timeout=Duration(seconds=1.0)).pose.position
        return (o.x, o.y, o.z)

    def state(self, cycle):
        def s(name):
            self.log(f"[cycle {cycle}] {name}")
            self.mq.publish("pickplace/state", json.dumps({"state": name, "cycle": cycle}), retain=True)
        return s

    def run(self):
        n_ok = 0
        end = time.monotonic() + 15
        while time.monotonic() < end and not self.tfb.can_transform("base_link", "camera_link", rclpy.time.Time()):
            time.sleep(0.1)  # wait for the camera's static TF
        total = self.get_parameter("cycles").value
        for cycle in range(1, total + 1):
            end = time.monotonic() + 10
            while not self.dets and time.monotonic() < end:
                time.sleep(0.1)
            good = L.filter_detections(self.dets, self.to_base, self.arm, self.get_parameter("min_conf").value, self.log)
            if not good:
                self.log("no valid detection - skipping cycle")
                continue
            conf, pick = good[0]
            self.log(f"cycle {cycle}: picking detection at base {tuple(round(v, 3) for v in pick)} (conf {conf})")
            sc = SCENARIOS[(cycle - 1) % 3] if self.get_parameter("demo").value else "ok"
            hooks = {  # demo-only fault injection through the gripper's sim topic
                "before_close": lambda a: self.grip.set_object(not (sc == "miss" and a == 0)),
                "on_lift": lambda a: (sc == "drop" and a == 0) and threading.Timer(0.4, self.grip.set_object, [False]).start(),
            }
            ok = L.pick_and_place(self.arm, self.grip, self.state(cycle), pick, PLACE, self.log, hooks)
            n_ok += ok
            self.log(f"cycle {cycle} {'OK' if ok else 'FAILED'}")
        self.mq.publish("pickplace/state", json.dumps({"state": "DONE", "ok": n_ok, "total": total}), retain=True)
        self.log(f"demo finished: {n_ok}/{total} cycles succeeded")
        return n_ok == total


def main():
    rclpy.init()
    node = PickPlace()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.grip.c.loop_stop(); node.mq.loop_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

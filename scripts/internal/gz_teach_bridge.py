#!/usr/bin/env python3
"""Use the Joint State Publisher GUI to teach joints in Gazebo only."""
import math
import sys
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from gz_teach_model import ARM, FINGERS

class TeachBridge(Node):
    def __init__(self, model):
        super().__init__("teach_bridge")
        names = ARM + FINGERS
        self.limits = {}
        for name in names:
            limits = model.find(f"joint[@name='{name}']/limit")
            self.limits[name] = tuple(float(limits.get(k)) for k in ("lower", "upper"))
        self.actual = {}
        self.target = {}
        self.command = {}
        self.arm = self.create_publisher(Float64MultiArray, "/arm_teach_controller/commands", 10)
        self.gripper = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.create_subscription(JointState, "/joint_states", self.on_feedback, 10)
        self.create_subscription(JointState, "/teach_slider_states", self.on_slider, 10)
        self.create_timer(0.05, self.tick)

    def on_feedback(self, msg):
        self.actual.update((n, q) for n, q in zip(msg.name, msg.position) if math.isfinite(q))

    def on_slider(self, msg):
        for name, value in zip(msg.name, msg.position):
            if name in self.limits and math.isfinite(value):
                lo, hi = self.limits[name]
                self.target[name] = min(hi, max(lo, value))

    def tick(self):
        names = ARM + FINGERS
        if not self.target or any(name not in self.actual for name in names):
            return
        for name in names:
            last = self.command.get(name, self.actual[name])
            desired = self.target.get(name, last)
            # Keep large slider moves gradual in the simulated position controller.
            step = 0.018 if name in ARM else 0.00055
            self.command[name] = last + min(step, max(-step, desired - last))
        self.arm.publish(Float64MultiArray(data=[self.command[name] for name in ARM]))
        self.gripper.publish(Float64MultiArray(data=[self.command[name] for name in FINGERS]))

def main():
    model = ET.parse(sys.argv[1]).getroot()
    rclpy.init(args=[])
    node = TeachBridge(model)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()

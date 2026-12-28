#!/usr/bin/env python3
"""End a simulated finger trajectory when it reaches its goal or grips an object."""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import ContactsState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gz_teach_model import FINGERS

CONTROLLER = "/gripper_controller"
GRIPPER_PAIRS = (tuple(FINGERS[:2]), tuple(FINGERS[2:]))
TOLERANCE = .0006
CONTACT_DWELL = .15
CONTACT_FRESH = .15


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class TeachGrasp(Node):
    def __init__(self):
        super().__init__("teach_contact_grasp")
        self.busy = False
        self.joints = None
        self.contacts = {}
        self.output = self.create_publisher(JointTrajectory, f"{CONTROLLER}/joint_trajectory", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        for finger in FINGERS:
            for i in range(2):
                topic = f"{finger}_{i}"
                self.create_subscription(ContactsState, f"/teach/gripper_contact/{topic}",
                                         lambda msg, key=(finger, i): self.on_contact(key, msg),
                                         qos_profile_sensor_data)
        self.callbacks = ReentrantCallbackGroup()
        self.server = ActionServer(self, FollowJointTrajectory, f"{CONTROLLER}/grasp_trajectory",
                                   execute_callback=self.execute, goal_callback=self.accept,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=self.callbacks)

    def on_joints(self, msg):
        self.joints = (seconds(msg.header.stamp), dict(zip(msg.name, msg.position)), time.monotonic())

    def on_contact(self, key, msg):
        finger_link = f"tbd6::{key[0].removesuffix('_slide')}::"
        objects = set()
        for state in msg.states:
            a, b = state.collision1_name, state.collision2_name
            other = b if a.startswith(finger_link) else a if b.startswith(finger_link) else ""
            if other and other.split("::", 1)[0] not in {"tbd6", "table", "ground_plane"}:
                if not other.startswith("valve::valve_stand::"):
                    objects.add(other.rsplit("::", 1)[0])
        self.contacts[key] = time.monotonic(), objects

    def touching(self, joint, now):
        objects = set()
        for i in range(2):
            stamp, names = self.contacts.get((joint, i), (0., ()))
            if now - stamp <= CONTACT_FRESH:
                objects.update(names)
        return objects

    def accept(self, request):
        path = request.trajectory
        names = path.joint_names
        times = [seconds(p.time_from_start) for p in path.points]
        if (self.busy or not names or not times or len(set(names)) != len(names)
                or any(name not in FINGERS for name in names)
                or times[0] < 0 or any(b <= a for a, b in zip(times, times[1:]))
                or any(len(p.positions) != len(names) or not all(map(math.isfinite, p.positions))
                       for p in path.points)):
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def hold(self, targets, actual):
        # Cancellation or failure requests a hold at the latest measured position.
        if actual is not None and all(j in actual[1] for j in targets):
            point = JointTrajectoryPoint(positions=[actual[1][j] for j in targets],
                                         time_from_start=Duration(nanosec=100_000_000))
            self.output.publish(JointTrajectory(joint_names=list(targets), points=[point]))

    def execute(self, handle):
        result = FollowJointTrajectory.Result()
        path = handle.request.trajectory
        targets = dict(zip(path.joint_names, path.points[-1].positions))
        try:
            initial = self.joints
            if (initial is None or not all(j in initial[1] for j in targets)
                    or time.monotonic() - initial[2] > .5 or not self.output.get_subscription_count()):
                result.error_code = result.INVALID_GOAL
                result.error_string = "Gazebo finger controller or joint feedback unavailable"
                handle.abort()
                return result
            closing = [pair for pair in GRIPPER_PAIRS if all(
                j in targets and targets[j] <= initial[1][j] + TOLERANCE for j in pair)
                and any(targets[j] < initial[1][j] - TOLERANCE for j in pair)]
            due = max(initial[0], seconds(path.header.stamp)) + seconds(path.points[-1].time_from_start)
            deadline = time.monotonic() + max(4., 4. * (due - initial[0]) + 2.)
            self.output.publish(path)
            since = {}
            while rclpy.ok() and time.monotonic() < deadline:
                actual = self.joints
                if handle.is_cancel_requested:
                    self.hold(targets, actual)
                    handle.canceled()
                    return result
                if actual is not None and actual[0] >= due and time.monotonic() - actual[2] < .5:
                    now = time.monotonic()
                    remaining = {j for j, goal in targets.items() if abs(goal - actual[1][j]) > TOLERANCE}
                    for a, b in closing:
                        # Two opposed fingers must contact the same external link.
                        contact = self.touching(a, now) & self.touching(b, now)
                        if contact:
                            common = since.setdefault((a, b), now)
                            if now - common >= CONTACT_DWELL:
                                remaining.difference_update((a, b))
                        else:
                            since.pop((a, b), None)
                    if not remaining:
                        # Keep the last position target so the PID continues holding the object.
                        handle.succeed()
                        return result
                    if actual[0] > due + .40:
                        break
                time.sleep(.02)
            self.hold(targets, self.joints)
            result.error_code = result.GOAL_TOLERANCE_VIOLATED
            result.error_string = "Gripper neither reached target nor confirmed an opposing grasp"
            handle.abort()
            return result
        finally:
            self.busy = False


def main():
    rclpy.init()
    node = TeachGrasp()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

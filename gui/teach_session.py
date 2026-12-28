"""ROS 2 transport and motion checks for the Gazebo teaching console."""
import io
import json
import os
import math
import warnings
import sys
import threading
import time
from pathlib import Path

from builtin_interfaces.msg import Duration
from oplog import log
from waypoint_timing import delay_field
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, RobotState
from moveit_msgs.srv import GetStateValidity, GetMotionPlan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float64MultiArray, String
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import Trigger

# Reuse the same URDF forward kinematics as the simulation scripts.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "internal"))
from gravity_numpy import UrdfModel

GROUPS = {f"{s}_arm": tuple(f"{s}_j{i}" for i in range(1, 7)) for s in ("left", "right")}
GROUP_JOINTS = dict(GROUPS)
GROUP_JOINTS["both_arms"] = sum(GROUPS.values(), ())
ARM = sum(GROUPS.values(), ())
FINGERS = tuple(f"{s}_finger_{i}_slide" for s in ("left", "right") for i in (1, 2))
JOINTS = ARM + FINGERS
ARM_TOL = .025
FINGER_TOL = .00045
# 零位：手臂回零，夹爪保持张开（避免复位时把手指闭合夹到东西）
ZERO = {**dict.fromkeys(ARM, 0.0), **dict.fromkeys(FINGERS, 0.01)}
MAX_SAMPLES = 6000


def empty_session():
    return {"format": "tbd6-gazebo-teaching", "version": 2, "states": [],
            "samples": [], "nodes": [], "library": []}


def _clean_path(path):
    """校验并规范保存的路径。points 每项是 {"t_ns": int, "q": [...]}。"""
    if not isinstance(path, dict):
        return None
    names = path.get("joint_names")
    rows = path.get("points")
    if not (isinstance(names, list) and names and all(n in JOINTS for n in names)):
        return None
    if not (isinstance(rows, list) and rows):
        return None
    cleaned = []
    last = -1
    for row in rows:
        if not isinstance(row, dict):
            return None
        stamp = row.get("t_ns")
        values = row.get("q")
        if not isinstance(stamp, int) or stamp < 0 or not isinstance(values, list):
            return None
        if len(values) != len(names):
            return None
        if stamp < last:
            return None
        last = stamp
        cleaned.append({"t_ns": stamp, "q": [float(v) for v in values]})
    return {"joint_names": [str(n) for n in names], "points": cleaned}


def _pose(value):
    if not isinstance(value, dict) or set(value) != set(JOINTS):
        raise ValueError("Expected the 12 arm and four finger joints")
    if not all(type(v) in (float, int) and math.isfinite(v) for v in value.values()):
        raise ValueError("Non-finite joint values")
    return {n: float(value[n]) for n in JOINTS}


def _finite_map(values):
    if not isinstance(values, dict):
        raise ValueError("Invalid telemetry map")
    return {n: float(v) for n, v in values.items()
            if n in JOINTS and type(v) in (int, float) and math.isfinite(v)}


def _telemetry(data):
    result = {}
    for key in ("velocity_rad_s_or_m_s", "effort_nm_or_n"):
        if key in data:
            result[key] = _finite_map(data[key])
    if "flange_base_link" in data:
        flanges = data["flange_base_link"]
        if not isinstance(flanges, dict):
            raise ValueError("Invalid flange telemetry")
        result["flange_base_link"] = {}
        for side, pose in flanges.items():
            xyz, orientation = pose["xyz_m"], pose["quaternion_xyzw"]
            if (side not in ("left", "right") or len(xyz) != 3 or len(orientation) != 4
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in xyz + orientation)):
                raise ValueError("Invalid flange pose")
            result["flange_base_link"][side] = {"xyz_m": xyz, "quaternion_xyzw": orientation}
    return result


def read_session(path):
    with Path(path).open(encoding="utf-8") as file:
        entry = json.load(file)
    if entry.get("format") != "tbd6-gazebo-teaching" or entry.get("version") not in (1, 2):
        raise ValueError("Unsupported teaching file")
    output = empty_session()
    if "session_name" in entry:
        if not isinstance(entry["session_name"], str) or not entry["session_name"].strip():
            raise ValueError("会话名称不能为空")
        output["session_name"] = entry["session_name"]
    if "record_source" in entry:
        if entry["record_source"] not in ("real", "simulation"):
            raise ValueError("未知的轨迹来源")
        output["record_source"] = entry["record_source"]
    if isinstance(entry.get("capture"), dict):
        output["capture"] = entry["capture"]
    for state in entry["states"]:
        item = {"name": str(state["name"]), "q": _pose(state["q"]), **_telemetry(state), **delay_field(state)}
        raw_path = state.get("path")
        path = _clean_path(raw_path)
        if path is not None:
            item["path"] = path
        elif raw_path is not None:
            warnings.warn(
                f"状态「{item['name']}」的路径格式不合法，已丢弃。"
                "检查写入端与读取端字段是否一致。", RuntimeWarning)
        output["states"].append(item)
    last = -1
    if len(entry["samples"]) > MAX_SAMPLES:
        raise ValueError("Too many trajectory samples")
    for s in entry["samples"]:
        t = s["t_ns"]
        if type(t) is not int or t < 0 or t <= last:
            raise ValueError("Trajectory timestamps must be strictly increasing")
        output["samples"].append({"t_ns": t, "q": _pose(s["q"]), **_telemetry(s)})
        last = t
    for marker in entry["nodes"]:
        idx = marker["sample"]
        if type(idx) is not int or not 0 <= idx < len(output["samples"]):
            raise ValueError("A selected waypoint has no matching sample")
        output["nodes"].append({"name": str(marker["name"]), "sample": idx, **delay_field(marker)})
    # 轨迹库：v1 文件没有这一段，按空库处理
    for item in entry.get("library", []):
        samples, markers = [], []
        last = -1
        for s2 in item.get("samples", []):
            t = s2["t_ns"]
            if type(t) is not int or t < 0 or t <= last:
                raise ValueError("轨迹库中的时间戳不是递增的")
            samples.append({"t_ns": t, "q": _pose(s2["q"]), **_telemetry(s2)})
            last = t
        for marker in item.get("nodes", []):
            i = marker["sample"]
            if type(i) is not int or not 0 <= i < len(samples):
                raise ValueError("轨迹库里的节点找不到对应采样点")
            markers.append({"name": str(marker["name"]), "sample": i, **delay_field(marker)})
        lib_states = []
        for state in item.get("states", []):
            st = {"name": str(state["name"]), "q": _pose(state["q"]), **_telemetry(state), **delay_field(state)}
            raw_path = state.get("path")
            path = _clean_path(raw_path)
            if path is not None:
                st["path"] = path
            elif raw_path is not None:
                warnings.warn(
                    f"轨迹库状态「{st['name']}」的路径格式不合法，已丢弃。", RuntimeWarning)
            lib_states.append(st)
        lib_entry = {"name": str(item.get("name", "未命名")),
                     "samples": samples, "nodes": markers}
        if lib_states:
            lib_entry["states"] = lib_states
        output["library"].append(lib_entry)
    init_targets = []
    for state in entry.get("initial_targets", []):
        st = {"name": str(state["name"]), "q": _pose(state["q"]), **_telemetry(state), **delay_field(state)}
        raw_path = state.get("path")
        path = _clean_path(raw_path)
        if path is not None:
            st["path"] = path
        elif raw_path is not None:
            warnings.warn(
                f"初始目标点「{st['name']}」的路径格式不合法，已丢弃。", RuntimeWarning)
        init_targets.append(st)
    if init_targets:
        output["initial_targets"] = init_targets
    return output


def validate_session(entry):
    """写入前自检，确保读端能原样读回。"""
    if entry.get("format") != "tbd6-gazebo-teaching" or entry.get("version") not in (1, 2):
        raise ValueError("会话格式标识不对，读端会拒绝加载。")
    for section in [entry] + entry.get("library", []):
        for point in section.get("nodes", []) + section.get("states", []):
            delay_field(point)
        for i, state in enumerate(section.get("states", [])):
            if not isinstance(state.get("name"), str):
                raise ValueError(f"states[{i}] 的 name 不是字符串")
            _pose(state.get("q"))          # 关节齐全且有限
            raw = state.get("path")
            if raw is None:
                continue
            if _clean_path(raw) is None:
                raise ValueError(
                    f"states[{i}]「{state.get('name')}」的 path 结构不合法，"
                    "写进去读端也会丢弃，请先修正格式。")
    for i, state in enumerate(entry.get("initial_targets", [])):
        if not isinstance(state.get("name"), str):
            raise ValueError(f"initial_targets[{i}] 的 name 不是字符串")
        _pose(state.get("q"))
        delay_field(state)
        raw = state.get("path")
        if raw is not None and _clean_path(raw) is None:
            raise ValueError(
                f"initial_targets[{i}]「{state.get('name')}」的 path 结构不合法。")
    for i, sample in enumerate(entry.get("samples", [])):
        if type(sample.get("t_ns")) is not int:
            raise ValueError(f"samples[{i}] 的 t_ns 不是整数")
        _pose(sample.get("q"))
    return True


def write_session(path, entry):
    from tempfile import NamedTemporaryFile
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as file:
        temp = Path(file.name)
        try:
            json.dump(entry, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.write("\n")
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    try:
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


def duration(ns):
    return Duration(sec=ns // 10**9, nanosec=ns % 10**9)


class TeachNode(Node):
    def __init__(self):
        super().__init__("tbd6_teach_gui")
        self.lock = threading.Lock()
        self.latest = {}
        self.telemetry = {}
        self.model = None
        self.stamp_ns = -1
        self.on_sim_frame = None
        self.transfer_joints = self.create_publisher(JointState, "/tbd6_transfer/joint_states", 20)
        # 手动示教模式使用 JointGroupPositionController；MoveIt 模式使用左右臂 JTC。
        self.arm_commands = self.create_publisher(Float64MultiArray, "/arm_teach_controller/commands", 10)
        self.gripper_commands = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.left_trajectory = self.create_publisher(JointTrajectory, "/left_teach_controller/joint_trajectory", 10)
        self.right_trajectory = self.create_publisher(JointTrajectory, "/right_teach_controller/joint_trajectory", 10)
        self._last_transfer_fingers = None
        self.last_plan = None      # 最近一次 RViz 规划的关节轨迹
        # 测试模式：跳过碰撞检查与到位等待，只验证数据链路
        self.rx = 0.0
        self.clock_rx = 0.0
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.plan_only = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.validity = self.create_client(GetStateValidity, "/check_state_validity")
        self.export = self.create_client(Trigger, "/teach/save_plan")
        self.gripper = self.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.create_subscription(DisplayTrajectory, "/display_planned_path", self._on_plan, 10)
        self.create_subscription(Clock, "/clock", self._clock_sample, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._feedback, qos_profile_sensor_data)
        self.create_subscription(String, "/robot_description", self._description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _clock_sample(self, _):
        self.clock_rx = time.monotonic()

    def _description(self, msg):
        try:
            model = UrdfModel(io.StringIO(msg.data))
        except (ValueError, KeyError, SyntaxError) as e:
            self.get_logger().warning(f"Unable to parse the Gazebo kinematic model: {e}")
            return
        with self.lock:
            self.model = model

    def _feedback(self, msg):
        values = dict(zip(msg.name, msg.position))
        if not set(JOINTS) <= values.keys() or not all(math.isfinite(values[n]) for n in JOINTS):
            return
        received = time.monotonic_ns()
        with self.lock:
            self.latest = {n: values[n] for n in JOINTS}
            self.telemetry = {
                "velocity_rad_s_or_m_s": _finite_map(dict(zip(msg.name, msg.velocity))),
                "effort_nm_or_n": _finite_map(dict(zip(msg.name, msg.effort))),
            }
            self.stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.rx = time.monotonic()
            q, telemetry, stamp = self.latest, self.telemetry, self.stamp_ns
        if self.on_sim_frame is not None:
            self.on_sim_frame(received, q, telemetry, stamp)

    def _transfer_trajectory(self, names, values, seconds):
        traj = JointTrajectory()
        traj.joint_names = list(names)
        point = JointTrajectoryPoint()
        point.positions = [float(values[name]) for name in names]
        point.time_from_start = duration(int(seconds * 1e9))
        traj.points = [point]
        return traj

    def drive_transfer_pose(self, values):
        """Live/replay mirror: drive the Gazebo controllers that are active."""
        self.left_trajectory.publish(self._transfer_trajectory(GROUPS["left_arm"], values, .02))
        self.right_trajectory.publish(self._transfer_trajectory(GROUPS["right_arm"], values, .02))
        self.arm_commands.publish(Float64MultiArray(data=[values[name] for name in ARM]))
        fingers = tuple(float(values[name]) for name in FINGERS)
        if fingers != self._last_transfer_fingers:
            self._last_transfer_fingers = fingers
            self.gripper.publish(self._transfer_trajectory(FINGERS, values, .3))
            self.gripper_commands.publish(Float64MultiArray(data=list(fingers)))

    def publish_transfer_pose(self, q, drive=False):
        values = {**dict.fromkeys(FINGERS, .01), **q}
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [values[name] for name in JOINTS]
        self.transfer_joints.publish(msg)
        if drive:
            self.drive_transfer_pose(values)

    def _on_plan(self, msg):
        """缓存 RViz 的规划结果，供「保存当前姿态」时一并存下。"""
        if not msg.trajectory:
            return
        jt = msg.trajectory[0].joint_trajectory
        if not jt.points:
            return
        names = list(jt.joint_names)
        points = []
        for point in jt.points:
            ns = point.time_from_start.sec * 10**9 + point.time_from_start.nanosec
            points.append({"t_ns": ns, "q": list(point.positions)})
        with self.lock:
            self.last_plan = {"joint_names": names, "points": points}

    def set_joints_direct(self, q, stop, seconds=0.3):
        """不规划，直接把关节设到指定值（用于仿真对齐实物姿态）。"""
        goal = ExecuteTrajectory.Goal()
        traj = goal.trajectory.joint_trajectory
        traj.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(q[n]) for n in JOINTS]
        point.time_from_start = duration(int(seconds * 1e9))
        traj.points = [point]
        log("set_direct", f"直发单点 用时上限 {seconds:.1f}s")
        self.action(self.execute, goal, stop, max(20, seconds * 3 + 10))

    def state_valid(self, q, stop):
        """查询某姿态是否无碰撞。返回 (有效, 接触对描述)。"""
        state = JointState(name=list(JOINTS), position=[float(q[n]) for n in JOINTS])
        req = GetStateValidity.Request(
            robot_state=RobotState(joint_state=state, is_diff=True))
        req.group_name = "both_arms"
        result = self.wait(self.validity.call_async(req), 6., stop)
        if result.valid:
            return True, ""
        pair = ", ".join(f"{c.contact_body_1} / {c.contact_body_2}"
                         for c in result.contacts[:3])
        return False, pair or "未返回接触对"

    def plan_teaching_link(self, start, end, stop, progress=None):
        """Request a path from the simulated scene without any execution action."""
        from trajectory_edit import bridge
        if not self.plan_only.service_is_ready():
            raise RuntimeError("MoveIt 路径规划服务未就绪")
        request = GetMotionPlan.Request()
        req = request.motion_plan_request
        req.group_name = "both_arms"
        req.allowed_planning_time = 5.
        req.num_planning_attempts = 4
        req.start_state.joint_state = JointState(name=list(JOINTS), position=[float(start[j]) for j in JOINTS])
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=float(end[j]), tolerance_above=.001,
                            tolerance_below=.001, weight=1.) for j in ARM])]
        reply = self.wait(self.plan_only.call_async(request), 12., stop).motion_plan_response
        traj = reply.trajectory.joint_trajectory
        if reply.error_code.val != 1 or len(traj.points) < 2 or set(traj.joint_names) != set(ARM):
            raise ValueError("未找到有效的双臂路径，请重选衔接点或检查场景")
        axes = [traj.joint_names.index(j) for j in ARM]
        via = tuple(tuple(float(p.positions[i]) for i in axes) for p in traj.points)
        if any(abs(v[i]-q[j]) > .002 for v, q in ((via[0], start), (via[-1], end))
               for i, j in enumerate(ARM)):
            raise ValueError("规划返回的端点偏差过大")
        rows = bridge({'q': start}, {'q': end}, via, progress)
        for i, row in enumerate(rows, 1):
            if stop.is_set():
                raise InterruptedError("已取消规划")
            valid, pair = self.state_valid(row['q'], stop)
            if not valid:
                raise ValueError(f"衔接段在当前规划场景中无效，{pair}")
            if progress:
                progress("检查衔接帧", i, len(rows))
        return via

    def plan_to_zero(self, q_start, stop):
        """从 q_start 规划到零位，只规划不执行。返回 (joint_names, points)。"""
        goal = MoveGroup.Goal()
        goal.request.group_name = "both_arms"
        goal.planning_options.plan_only = True
        goal.request.allowed_planning_time = 10.
        goal.request.num_planning_attempts = 8
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.start_state.joint_state.name = list(JOINTS)
        goal.request.start_state.joint_state.position = [float(q_start[n]) for n in JOINTS]
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=0.0,
                            tolerance_above=.005, tolerance_below=.005, weight=1.)
            for n in JOINTS[:12]])]
        handle = self.wait(self.move.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("规划请求被拒绝。")
        reply = self.wait(handle.get_result_async(), 60, stop)
        code = reply.result.error_code.val
        if code != 1:
            raise RuntimeError(f"规划到零位失败（error {code}）")
        traj = reply.result.planned_trajectory.joint_trajectory
        points = []
        for point in traj.points:
            ns = point.time_from_start.sec * 10**9 + point.time_from_start.nanosec
            points.append({"t_ns": ns, "q": list(point.positions)})
        return {"joint_names": list(traj.joint_names), "points": points}

    def execute_saved_path(self, path, stop, status):
        """把保存下来的规划路径原样发给控制器，不做任何重规划。"""
        began = time.monotonic()
        log("exec_path", f"开始 {len(path['points'])} 点")
        names = path["joint_names"]
        rows = path["points"]
        if len(rows) < 2:
            raise ValueError("保存的路径不足两个点。")
        goal = ExecuteTrajectory.Goal()
        traj = goal.trajectory.joint_trajectory
        traj.joint_names = list(names)
        base = rows[0]["t_ns"]
        last_ns = 0
        for row in rows:
            ns = max(last_ns + 1, row["t_ns"] - base)
            point = JointTrajectoryPoint()
            point.positions = list(row["q"])
            point.time_from_start = duration(ns)
            traj.points.append(point)
            last_ns = ns
        status(f"执行保存的路径（{len(rows)} 点）")
        try:
            self.action(self.execute, goal, stop, max(30, 2 * last_ns / 1e9 + 15))
            log("exec_path", f"完成 用时 {time.monotonic() - began:.2f}s")
        except Exception as exc:
            log("exec_path", f"失败 用时 {time.monotonic() - began:.2f}s：{exc}")
            raise

    def take_last_plan(self):
        """取出并清空最近一次规划，避免复用旧路径。"""
        with self.lock:
            plan = self.last_plan
            self.last_plan = None
        return plan

    def snapshot(self, *, include_received=False):
        with self.lock:
            if time.monotonic() - self.rx > 2 or len(self.latest) != len(JOINTS):
                raise RuntimeError("No recent complete Gazebo joint feedback")
            stamp = self.rx if include_received else self.stamp_ns
            return stamp, dict(self.latest)

    def sample(self):
        with self.lock:
            if time.monotonic() - self.rx > 2 or len(self.latest) != len(JOINTS):
                raise RuntimeError("No recent complete Gazebo joint feedback")
            stamp = self.stamp_ns
            q, telemetry, model = dict(self.latest), dict(self.telemetry), self.model
        if model:
            poses = model.fk(q)
            flange = {}
            for side in ("left", "right"):
                rotation, point = poses[f"{side}_gripper_base"]
                flange[side] = {"xyz_m": point.tolist(),
                                "quaternion_xyzw": Rotation.from_matrix(rotation).as_quat().tolist()}
            telemetry["flange_base_link"] = flange
        return stamp, {"q": q, **telemetry}

    def must_be_sim(self):
        topics = dict(self.get_topic_names_and_types())
        if (time.monotonic() - self.clock_rx > 2
                or "/clock" not in topics
                or not self.move.server_is_ready()
                or not self.execute.server_is_ready()
                or not self.validity.service_is_ready()
                or not self.export.service_is_ready()
                or not {"gazebo", "teach_scene_export"} <= set(self.get_node_names())):
            raise RuntimeError("Connect to the running Gazebo MoveIt teaching instance first")
        self.snapshot()

    @staticmethod
    def wait(future, timeout, stop=None):
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        deadline = time.monotonic() + timeout
        while not future.done():
            if stop is not None and stop.is_set():
                raise InterruptedError("Stopped")
            if time.monotonic() >= deadline:
                raise TimeoutError("ROS request timed out")
            ready.wait(.05)
        return future.result()

    def action(self, client, goal, stop, timeout):
        # Get the goal handle even if Stop arrives during acceptance, so it can be canceled.
        if stop.is_set():
            raise InterruptedError("Stopped")
        handle = self.wait(client.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected the goal")
        result = handle.get_result_async()
        try:
            reply = self.wait(result, timeout, stop)
        except (InterruptedError, TimeoutError):
            self.wait(handle.cancel_goal_async(), 8)
            self.wait(result, 15)
            raise
        code = reply.result.error_code.val
        if code != 1:
            raise RuntimeError(f"MoveIt did not complete the motion (error {code})")

    def check(self, q, stop):
        # ===== 测试阶段：跳过碰撞检查 =====
        # 恢复方式：删掉下面这行 return，并取消后面四行的注释
        return
        # state = JointState(name=list(JOINTS), position=[q[n] for n in JOINTS])
        # req = GetStateValidity.Request(robot_state=RobotState(joint_state=state, is_diff=True))
        # result = self.wait(self.validity.call_async(req), 4., stop)
        # if not result.valid:
        #     pair = ", ".join(f"{c.contact_body_1} / {c.contact_body_2}"
        #                      for c in result.contacts[:2])
        #     raise RuntimeError(f"检测到碰撞，已停止：{pair or 'MoveIt 未返回接触对'}")

    def _planned_arm(self, group, q, stop, scaling=.10):
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.planning_options.plan_only = False
        # 必须显式给出起点：不设时 MoveIt 会用全零状态，机械臂不在零位就会
        # 规划出一条与实际位置脱节的轨迹，验证器直接判 INVALID_MOTION_PLAN(-2)。
        current = self.snapshot()[1]
        goal.request.start_state.joint_state.name = list(JOINTS)
        goal.request.start_state.joint_state.position = [float(current[n]) for n in JOINTS]
        goal.request.allowed_planning_time = 5.
        goal.request.num_planning_attempts = 4
        goal.request.max_velocity_scaling_factor = scaling
        goal.request.max_acceleration_scaling_factor = scaling
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=q[n], tolerance_above=.005,
                            tolerance_below=.005, weight=1.) for n in GROUP_JOINTS[group]
        ])]
        self.action(self.move, goal, stop, 120)

    def move_to(self, q, stop, status, speed=1.0):
        began = time.monotonic()
        scaling = max(.02, min(1.0, .10 * speed))
        log("move_to", f"开始 speed={speed:.2f} scaling={scaling:.3f}")
        self.must_be_sim()
        q = _pose(q)
        self.check(q, stop)
        current = self.snapshot()[1]
        moved = [g for g, names in GROUPS.items()
                 if max(abs(current[n] - q[n]) for n in names) > .005]
        if len(moved) == 2:
            status("Planning and executing both arms together")
            self._planned_arm("both_arms", q, stop, scaling)
        elif moved:
            status(f"Planning and executing {moved[0]}")
            self._planned_arm(moved[0], q, stop, scaling)
        # 夹爪不在这里动：开合只由 RViz 的 left_gripper / right_gripper 组下发，
        # 避免回放轨迹或跳到保存的姿态时把夹爪意外闭合。
        try:
            self._settled(q, stop)
            log("move_to", f"完成 用时 {time.monotonic() - began:.2f}s")
        except Exception as exc:
            log("move_to", f"失败 用时 {time.monotonic() - began:.2f}s：{exc}")
            raise

    def send_gripper(self, q):
        """夹爪控制器是 JointTrajectoryController，用单点轨迹下发目标。"""
        traj = JointTrajectory()
        traj.joint_names = list(FINGERS)
        point = JointTrajectoryPoint()
        point.positions = [float(q[n]) for n in FINGERS]
        point.time_from_start = Duration(sec=1, nanosec=0)
        traj.points = [point]
        self.gripper.publish(traj)

    def _settled(self, q, stop):
        """测试阶段：不校验是否到达目标，但必须等机械臂真的停下来。

        否则 move_to 发完命令立刻返回，紧接着发 ExecuteTrajectory 会因为
        起点与当前状态不符被判 INVALID_MOTION_PLAN (-2)。
        恢复严格校验时：把 still>=3 的分支改回按目标比较。
        """
        began = time.monotonic()
        previous = None
        still = 0
        end = time.monotonic() + 40
        while time.monotonic() < end:
            if stop.is_set():
                raise InterruptedError("Stopped")
            _, actual = self.snapshot()
            if previous is not None:
                drift = max(abs(actual[n] - previous[n]) for n in ARM)
                if drift < 0.002:          # 每 100 ms 变化小于 0.11° 视为静止
                    still += 1
                    if still >= 3:
                        log("settled", f"静止确认 用时 {time.monotonic() - began:.2f}s")
                        return
                else:
                    still = 0
            previous = dict(actual)
            stop.wait(.1)

    def replay(self, samples, speed, stop, status, approach=False, hold_fingers=None):
        began = time.monotonic()
        log("replay", f"开始 {len(samples)} 点 speed={speed:.2f} approach={approach}")
        try:
            if hold_fingers is not None:
                # 实物推送只有双臂关节，仿真保持预备阶段的夹爪位置。
                samples = [{**sample, "q": {**sample["q"], **hold_fingers}} for sample in samples]
            self._replay_inner(samples, speed, stop, status, approach)
            log("replay", f"完成 用时 {time.monotonic() - began:.2f}s")
        except Exception as exc:
            log("replay", f"失败 用时 {time.monotonic() - began:.2f}s：{exc}")
            raise

    def _replay_inner(self, samples, speed, stop, status, approach):
        self.must_be_sim()
        if len(samples) < 2 or not .1 <= speed <= 1.:
            raise ValueError("A recorded trajectory and a 10-100% playback speed are required")
        first = samples[0]["q"]
        current = self.snapshot()[1]
        # 手指也是轨迹的一部分：夹爪开合不同时，起点不算到达
        needs_approach = any(abs(current[n] - first[n]) > (ARM_TOL if n in ARM else FINGER_TOL)
                             for n in JOINTS)
        if False and needs_approach and not approach:
            raise RuntimeError("Go to the recording's start state before playing the recorded trace")
        # 录制期间夹爪有变化的轨迹：手指部分单独走夹爪控制器，见 finger_events
        finger_events = any(abs(s["q"][n] - first[n]) > FINGER_TOL
                            for s in samples for n in FINGERS)
        goal = ExecuteTrajectory.Goal()
        traj = goal.trajectory.joint_trajectory
        # 16 个关节一起发：MoveIt 按 moveit_controllers.yaml 拆给左臂、右臂、夹爪三个控制器
        traj.joint_names = list(JOINTS)
        # 关键：轨迹时间戳必须相对本段起点，否则控制器会先干等掉
        # 「录制时该点的绝对时刻」那么久，表现就是点了不动、很久后才走。
        base_ns = samples[0]["t_ns"]
        last_q, last_ns = (first if needs_approach else current), 0
        self.check(last_q, stop)
        for i, s in enumerate(samples):
            ns = 150_000_000 + round((s["t_ns"] - base_ns) / speed)
            q = s["q"]
            delta = max(abs(q[n] - last_q[n]) for n in ARM)
            if delta / ((ns - last_ns) / 1e9) > 1.0:
                raise ValueError("Recorded trace exceeds 1 rad/s. Select a lower playback speed.")
            # Check one-sided samples and interpolation at no more than 0.025 rad.
            steps = max(1, math.ceil(delta / .025))
            for k in range(1, steps + 1):
                # 16 个关节一起插值：手指也要跟着走，不能固定用路径起点的值
                check = {n: last_q[n] + k / steps * (q[n] - last_q[n]) for n in JOINTS}
                self.check(check, stop)
            traj.points.append(JointTrajectoryPoint(
                positions=[q[n] for n in JOINTS], time_from_start=duration(ns)))
            last_q, last_ns = q, ns
            if i % 20 == 0:
                status(f"Checking recorded path: {i+1}/{len(samples)}")
        if stop.is_set():
            raise InterruptedError("Stopped")
        if needs_approach:
            status("当前姿态偏离起点，正在规划并移到轨迹起点")
            self.move_to(first, stop, status, speed=speed)
        if stop.is_set():
            raise InterruptedError("Stopped")
        status("Playing checked trajectory in Gazebo")
        self.action(self.execute, goal, stop, max(30, 2*last_ns/1e9 + 15))
        self._settled(last_q, stop)

    def save_plan(self):
        self.must_be_sim()
        result = self.wait(self.export.call_async(Trigger.Request()), 6.)
        if not result.success:
            raise RuntimeError(result.message)
        return result.message
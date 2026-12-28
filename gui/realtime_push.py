#!/usr/bin/env python3
"""按设置周期向工作站发送最新一组仿真关节目标。"""
import math
import socket
import struct
import threading
import time

ARM_ORDER = ("left_j1", "left_j2", "left_j3", "left_j4", "left_j5", "left_j6",
             "right_j1", "right_j2", "right_j3", "right_j4", "right_j5", "right_j6")
PULSE_PER_DEGREE = 364.0889
MIN_SEND_PERIOD_MS = 40
DEFAULT_SEND_PERIOD_MS = 50
MAX_SEND_PERIOD_MS = 1000
SCHEDULER_STEP = 0.001
SYNC_IDLE = b"TBD6-SYNC-IDLE/1"
STALE_SECONDS = 0.5             # 超过这个时间没有新关节状态就不发
FINGER_SIDES = {
    "left": ("left_finger_1_slide", "left_finger_2_slide"),
    "right": ("right_finger_1_slide", "right_finger_2_slide"),
}
GRIPPER_THRESHOLD = .005
GRIPPER_POLL = .10


def build_gripper_frame(arm=1, opening=True):
    """0x84 张开 / 0x83 闭合。对齐厂家 RobotCommand.Gripper：

    request 1=左闭 2=左开 3=右闭 4=右开
    word[0] = 0x83/0x84 + (右臂 ? 0x100 : 0)
    word[1] = 张开 1 / 闭合 0

    之前用了 arm<<8 = 0x200（双臂），厂家没有这个值。
    """
    words = [0] * 14
    words[0] = (0x84 if opening else 0x83) + (0x100 if arm >= 2 else 0)
    words[1] = 1 if opening else 0
    words[13] = sum(words[:13]) % 2 ** 32
    return struct.pack("<14I", *words)


def send_gripper(sock, address, opening=True, arm=2, wait=0.2):
    """连发几帧夹爪命令，抵消 UDP 丢包。"""
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline:
        try:
            sock.sendto(build_gripper_frame(arm, opening), address)
        except OSError:
            pass
        time.sleep(0.05)


def build_stop_frame(start=False):
    """0x80 启停帧。对齐厂家 RobotCommand.Encode：

    word[0]=640(0x280) 固定
    word[1]=1          固定
    word[2]=1 启动 / 0 停止

    之前把 word[1] 当启停标志写成了 0，控制器不认，位置帧也就不会生效。
    """
    words = [0] * 14
    words[0] = 640
    words[1] = 1
    words[2] = 1 if start else 0
    words[13] = sum(words[:13]) % 2 ** 32
    return struct.pack("<14I", *words)


def send_stop(sock, address, wait=0.3):
    """连续发几帧停止命令，抵消 UDP 丢包。"""
    deadline = time.monotonic() + wait
    frame = build_stop_frame(False)
    sent = 0
    while time.monotonic() < deadline:
        try:
            sock.sendto(frame, address)
            sent += 1
        except OSError:
            pass
        time.sleep(0.05)
    return sent


def build_position_frame(angles):
    """angles: {关节名: 弧度} → 56 字节 0x01 双臂位置帧。"""
    words = [0] * 14
    words[0] = 0x01 | (0x02 << 8)          # 功能码 0x01，双臂
    for index, name in enumerate(ARM_ORDER):
        words[1 + index] = int(math.degrees(angles[name]) * PULSE_PER_DEGREE) & 0xFFFFFFFF
    words[13] = sum(words[:13]) % 2 ** 32
    return struct.pack("<14I", *words)


class TrackingGuard:
    """Observe continuous error against the last target sent to the workstation."""
    def __init__(self, read_actual, limit_deg, duration_ms):
        if not all(math.isfinite(value) and value > 0 for value in (limit_deg, duration_ms)):
            raise ValueError("跟踪偏差和持续时间必须为有限正值。")
        self.read_actual = read_actual
        self.limit_rad = math.radians(limit_deg)
        self.duration = duration_ms / 1000
        self.over_since = None

    def check(self, now, target):
        actual = self.read_actual()
        errors = {name: abs(actual[name] - target[name]) for name in ARM_ORDER}
        if not all(math.isfinite(value) for value in errors.values()):
            return "实物跟踪误差无效"
        name, error = max(errors.items(), key=lambda item: item[1])
        if error <= self.limit_rad:
            self.over_since = None
        elif self.over_since is None:
            self.over_since = now
        elif now - self.over_since >= self.duration:
            return f"跟踪超差 · {name} · {math.degrees(error):.2f}°"
        return None


class RealtimePusher:
    """后台线程：读最新关节角，按固定节拍发 UDP。"""

    def __init__(self, host, port, snapshot, status=None,
                 period_ms=DEFAULT_SEND_PERIOD_MS, on_sent=None, *,
                 ready=None, on_interlock=None, tracking=None):
        if not MIN_SEND_PERIOD_MS <= period_ms <= MAX_SEND_PERIOD_MS:
            raise ValueError("位置发送周期超出范围")
        self.send_interval = period_ms / 1000.0
        self.address = (host, port)
        self.snapshot = snapshot            # 返回 (时间戳, {关节名: 弧度}) 的回调
        self.on_sent = on_sent
        self.ready = ready or (lambda: True)
        self.on_interlock = on_interlock
        self.tracking = tracking
        self.status = status or (lambda text: None)
        self.stop_flag = threading.Event()
        self.motion_active = threading.Event()
        self.thread = None
        self.sent = 0
        self.failed = 0
        self.last_error = ""
        self.grippers = {}
        self.gripper_sent = 0

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.grippers = {}
        self.stop_flag.clear()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.status(f"实时推送已启动 → {self.address[0]}:{self.address[1]}")

    def stop(self):
        self.motion_active.clear()
        self.stop_flag.set()
        if self.thread:
            self.thread.join(timeout=2.0)
        self.status(f"实时推送已停止（发送 {self.sent} 帧，失败 {self.failed}）")

    def begin_motion(self):
        if self.stop_flag.is_set() or not self.ready():
            raise RuntimeError("联动已被锁定，请重新检查。")
        self.motion_active.set()

    def end_motion(self):
        self.motion_active.clear()

    def interlock(self, sock, message, moving):
        self.stop_flag.set()
        self.motion_active.clear()
        self.last_error = message
        if self.on_interlock is not None:
            self.on_interlock()
        if moving:
            sent = send_stop(sock, self.address)
            message += "，已向工作站发送停止请求" if sent else "，停止请求发送失败"
        self.status(message)

    @staticmethod
    def gripper_states(angles):
        if not all(name in angles for names in FINGER_SIDES.values() for name in names):
            return None
        return {side: all(angles[name] >= GRIPPER_THRESHOLD for name in names)
                for side, names in FINGER_SIDES.items()}

    def _sync_grippers(self, sock, angles):
        state = self.gripper_states(angles)
        if state is None:
            return
        if not self.grippers:
            self.grippers = state
            return
        for side, opening in state.items():
            if self.grippers.get(side) == opening:
                continue
            frame = build_gripper_frame(1 if side == "left" else 2, opening)
            try:
                for _ in range(3):
                    sock.sendto(frame, self.address)
            except OSError as exc:
                self.last_error = str(exc)
                continue
            self.grippers[side] = opening
            self.gripper_sent += 1
            self.status(f"{'左' if side == 'left' else '右'}夹爪同步：{'张开' if opening else '闭合'}")

    def _loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.05)
        next_time = time.monotonic()
        next_send = 0.0
        next_gripper = 0.0
        was_active = False
        last_target = None
        while not self.stop_flag.is_set():
            now = time.monotonic()
            if now < next_time:
                self.stop_flag.wait(min(next_time - now, SCHEDULER_STEP))
                continue
            next_time += min(0.005, self.send_interval)
            if next_time < now:                     # 落后太多就重新对齐，避免追帧
                next_time = now + min(0.005, self.send_interval)

            if not self.ready():
                self.interlock(sock, "实物反馈或工作站状态不可用，联动已锁定",
                               was_active or self.motion_active.is_set())
                break
            if not self.motion_active.is_set():
                if was_active:
                    # The idle marker ends relay monitoring and is never sent to the robot.
                    try:
                        for _ in range(3):
                            sock.sendto(SYNC_IDLE, self.address)
                    except OSError as exc:
                        self.last_error = str(exc)
                was_active = False
                last_target = None
                if self.tracking is not None:
                    self.tracking.over_since = None
                next_send = 0.0
                if now >= next_gripper:
                    next_gripper = now + GRIPPER_POLL
                    try:
                        stamp, angles = self.snapshot()
                    except (KeyError, RuntimeError, ValueError):
                        pass
                    else:
                        if time.monotonic() - stamp <= STALE_SECONDS:
                            self._sync_grippers(sock, angles)
                continue

            was_active = True
            if self.tracking is not None and last_target is not None:
                try:
                    problem = self.tracking.check(now, last_target)
                except (KeyError, RuntimeError, ValueError) as exc:
                    problem = f"无法核对实物跟踪 · {exc}"
                if problem is not None:
                    self.interlock(sock, f"{problem}，联动已锁定", True)
                    break
            if now < next_send:
                continue
            next_send = now + self.send_interval
            try:
                stamp, angles = self.snapshot()
            except (KeyError, RuntimeError, ValueError) as exc:
                self.interlock(sock, f"无法读取仿真反馈，联动已锁定 · {exc}", True)
                break
            if time.monotonic() - stamp > STALE_SECONDS:
                self.interlock(sock, "仿真关节反馈过期，联动已锁定", True)
                break
            if not self.motion_active.is_set() or self.stop_flag.is_set():
                continue
            self._sync_grippers(sock, angles)
            try:
                frame = build_position_frame(angles)
                if self.stop_flag.is_set() or not self.motion_active.is_set():
                    continue
                if not self.ready():
                    self.interlock(sock, "实物反馈或工作站状态不可用，联动已锁定", True)
                    break
                sock.sendto(frame, self.address)
                self.sent += 1
                if self.on_sent is not None or self.tracking is not None:
                    pulses = struct.unpack_from("<12i", frame, 4)
                    last_target = {name: math.radians(count / PULSE_PER_DEGREE)
                                   for name, count in zip(ARM_ORDER, pulses)}
                    if self.on_sent is not None:
                        self.on_sent(time.monotonic_ns(), last_target)
            except OSError as exc:
                self.failed += 1
                self.last_error = str(exc)
                if self.failed % 50 == 1:      # 每 50 次失败提示一次，避免刷屏
                    self.status(f"实时推送发送失败（第 {self.failed} 次）：{exc}")
        sock.close()
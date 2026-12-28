"""供独立 GUI 检出使用的 CSPACE 状态协议及轨迹预检。

状态帧和预检算法与父项目 ros2_firmware/src/tbd6/tbd6/protocol.py 对齐。
协议布局或轨迹限制变更时，同步两处定义。
"""
import struct
from dataclasses import dataclass
from enum import IntEnum

import numpy as np
from scipy.interpolate import CubicHermiteSpline, CubicSpline

LOCAL, REMOTE = '192.168.1.2', '192.168.1.99'
UDP, WATCH = 25250, 26101
WATCH_TAG = b'TBD6WATCH1'
STATE = 0x31534254
FRAME = struct.Struct('<16I48d12I')
NAMES = [f'{side}_j{i}' for side in ('left', 'right') for i in range(1, 7)]
PERIOD = .100
LIMIT = np.tile([165., 147., 141., 165., 165., 165.], 2)
SPEED, ACC = 10., 60.
MODES = ('待机', '使能中', '保持', '预装', '执行', '减速', '故障')
PT_LEFT, PT_RIGHT, PT_ALL = 63, 4032, 4095
CO_CONTACT = 0xc10f
CO_BOTH = 0xc104
CO_IMPACT = 0xc110
CO_LEGACY_CONTACT = 0xc00f
CONTACT_VERSIONS = (CO_CONTACT, CO_BOTH, CO_LEGACY_CONTACT)
RETIME_MAX_STEPS = 12
RETIME_MAX_SCALE = 8.0


class Op(IntEnum):
    HELLO, PING, ARM, ADD, GO, CANCEL, OFF, RATE, REPLACE = range(1, 10)
    PT_UPDATE = 10
    GRIPPER = 11
    CO_START = 13
    CO_RENEW = 14
    CO_UNLOADED = 16
    PT_PIN = 17
    CO_STREAM_GO = 18
    PT_EXIT = 19
    CO_CONFIG = 20


PT_EXIT = int(Op.PT_EXIT)
CO_CONFIG = int(Op.CO_CONFIG)


@dataclass
class Feedback:
    """q、v、tau、target 的单位分别为度、度每秒、牛米、度。serial 为固件步号。"""
    sid: int
    seq: int
    rc: int
    mode: int
    fault: int
    ident: int
    tick: int
    end: int
    period: int
    csp: int
    valid: int
    serial: int
    settled: int
    drops: int
    version: int
    q: np.ndarray
    v: np.ndarray
    tau: np.ndarray
    target: np.ndarray
    status: tuple

    @classmethod
    def decode(cls, data):
        if len(data) != FRAME.size:
            raise ValueError('状态帧长度错误')
        x = FRAME.unpack(data)
        if x[0] != STATE or x[4] >= len(MODES) or not np.isfinite(x[16:64]).all():
            raise ValueError('状态帧版本或数值错误')
        return cls(*x[1:16], *np.array(x[16:64]).reshape(4, 12), x[64:])

    def summary(self):
        source_note = {10: ' 总线无新收包，当前为缓存反馈',
                       11: ' 总线来源尚未确认或计数不可读'}.get(self.fault, '')
        return (f'{MODES[self.mode]} 有效={self.valid} 故障={self.fault} 轨迹={self.ident} '
                f'剩余={max(0,100*self.end-2*self.tick)} ms 到位={self.settled} '
                f'请求={self.seq} 响应={self.rc} 参数版本={self.version} 发送失败={self.drops}{source_note}')


class RetimingRequired(ValueError):
    """The path needs more time to meet motion or resampling limits."""


class Plan:
    """由预先知道的路径生成带端速度的 100 ms 时间段。拒绝短时越界和非有限值。"""
    def __init__(self, points):
        self.points = np.array(points, dtype=float, copy=True)
        if (self.points.ndim != 2 or self.points.shape[1] != 24 or
                not 2 <= len(points) <= 36001 or not np.isfinite(self.points).all()):
            raise ValueError('轨迹需要 2 至 36001 行有限的 q[12], dq[12]')
        q, v = np.hsplit(self.points, 2)
        if np.any(v[[0, -1]]):
            raise ValueError('整条轨迹首尾速度必须为零')
        # 与固件一致，使用控制点凸包给出连续时间上界，并为失联减速预留距离。
        mid = 3*np.diff(q, axis=0)/PERIOD - v[:-1] - v[1:]
        cap = LIMIT - SPEED**2/(2*ACC) - .02
        if any(np.any(abs(z) > cap) for z in (q, q+v*PERIOD/3, q-v*PERIOD/3)):
            raise ValueError('位置超过预留停车距离后的范围')
        if max(abs(v).max(), abs(mid).max()) > SPEED or max(
                abs(mid-v[:-1]).max(), abs(v[1:]-mid).max())*2/PERIOD > ACC:
            raise RetimingRequired('段内速度或加速度超限，请降低速度或平滑源轨迹')
        self.count = len(points)-1

    @classmethod
    def path(cls, times, degrees, speed=1.):
        """保留各样本相对时序。统一伸长到整段，禁止压短尾段或漏过折返点。"""
        t, q = np.asarray(times, float), np.asarray(degrees, float)
        if (t.ndim != 1 or len(t)<2 or q.shape != (len(t),12) or
                not np.all(np.diff(t)>0) or not np.isfinite(t).all() or not 0<speed<=1):
            raise ValueError('时间必须严格递增，速度比例在 (0,1] 内')
        n = max(5, int(np.ceil((t[-1]-t[0])/speed/PERIOD)))
        if n>36000:
            raise ValueError('轨迹超过一小时')
        scaled = (t-t[0])/(t[-1]-t[0])*n*PERIOD
        fn = CubicSpline(scaled, q, bc_type='clamped')
        ts = np.arange(n+1)*PERIOD
        vel = fn(ts, 1)
        vel[[0,-1]] = 0
        pts = fn(ts)
        pts[[0,-1]] = q[[0,-1]]
        if np.max(abs(CubicHermiteSpline(ts,pts,vel)(scaled)-q)) > .2:
            raise RetimingRequired('重采样误差超过 0.2°，请降低速度')
        return cls(np.hstack((pts, vel)))

    @classmethod
    def retime(cls, stamps_ns, degrees):
        """Stretch time without changing the order or values of recorded angles."""
        stamps = np.asarray(stamps_ns, dtype=np.int64)
        if stamps.ndim != 1 or len(stamps) < 2:
            raise ValueError('轨迹时间戳至少需要 2 个点')
        origin = stamps[0]
        rel = stamps - origin
        scale = 1.
        last_err = None
        for _ in range(RETIME_MAX_STEPS + 1):
            if scale > RETIME_MAX_SCALE + 1e-9:
                break
            times = origin + np.rint(rel * scale).astype(np.int64)
            if not np.all(np.diff(times) > 0):
                times = times.copy()
                for i in range(1, len(times)):
                    if times[i] <= times[i - 1]:
                        times[i] = times[i - 1] + 1
            try:
                return times, cls.path(times * 1e-9, degrees)
            except RetimingRequired as exc:
                last_err = exc
                scale *= 1.25
        raise ValueError(
            f'轨迹时间拉伸达到上限（最多 {RETIME_MAX_STEPS} 次，缩放 ≤ {RETIME_MAX_SCALE:g}x）仍无法满足速度/加速度或重采样误差限制：{last_err}'
        )

"""Real waypoint teaching. Keep pending movement separate from committed waypoints."""
import math
import time

from cspace_protocol import MODES, NAMES
from gui_config import FEEDBACK_TIMEOUT_LABEL, FEEDBACK_TIMEOUT_NS, FEEDBACK_TIMEOUT_S
from real_teach import STEP_NS, STILL_DPS, measurement
from teach_session import MAX_SAMPLES, ZERO


SAMPLE_NS = 50_000_000


class PointTrace:
    def __init__(self, source, stamp, on_interrupt=None, sample_ns=SAMPLE_NS, t_ns=0, count=1):
        self.source = source
        self.stamp = stamp
        self.last_rx = time.monotonic()
        self.sample_ns = sample_ns
        self.last_saved_t_ns = t_ns
        self.moving = False
        self.t_ns = t_ns
        self.count = count
        self.tail = []
        self.error = ''
        self.on_interrupt = on_interrupt
        self.buffer = None
        self.breaks = []
        self.original = None

    def begin_preview(self):
        self.check()
        if self.buffer is not None:
            raise ValueError('已在预览中')
        self.buffer = []

    def resume(self, keep):
        if self.buffer is None:
            return
        if self.error:
            self.tail.clear()
            self.breaks.clear()
        elif self.buffer:
            if keep:
                self.tail.extend(self.buffer)
                self.last_saved_t_ns = self.tail[-1]['t_ns']
            else:
                self.check()
                if self.moving:
                    raise ValueError('请停稳后从当前姿态另起一段')
                # The next sample is an isolated start, never a motion command.
                self.breaks.append(self.count + len(self.tail))
                self.tail.append(self.buffer[-1])
                self.last_saved_t_ns = self.t_ns
        self.buffer = None

    def fail(self, message):
        if self.error:
            return
        self.error = message + '。已保存点保留，请结束示教'
        if self.buffer is None:
            self.tail.clear()
            self.breaks.clear()
        else:
            # Only the frozen, pre-gap rows may still be edited. Never resume across a gap.
            self.buffer.clear()
        if self.on_interrupt is not None:
            self.on_interrupt(self.error)

    def check(self):
        elapsed = time.monotonic() - self.last_rx
        if elapsed > FEEDBACK_TIMEOUT_S:
            self.fail(f'实物反馈中断超过 {FEEDBACK_TIMEOUT_LABEL}（距上一帧 {elapsed * 1000:.1f} ms）')
        if self.error:
            raise ValueError(self.error)

    def ros(self, f, rx):
        if not f.valid or not f.sid or not f.csp or f.fault or f.mode not in (2, 3, 4, 5):
            session = '有效' if f.sid else '缺失'
            self.fail(f'实物反馈或使能失效（模式={MODES[f.mode]}，有效位={f.valid}，'
                      f'CSP 位={f.csp}，故障码={f.fault}，控制会话={session}）')
            return
        self.feed(f.sid, f.serial * STEP_NS, rx, max(abs(f.v)), lambda: measurement(f))

    def udp(self, stamp, data):
        q, v, tau = data
        self.feed('legacy_udp', stamp, stamp / 1e9, math.degrees(max(abs(v[j]) for j in NAMES)),
                  lambda: dict(q={**ZERO, **q}, velocity_rad_s_or_m_s=v, effort_nm_or_n=tau))

    def feed(self, source, stamp, rx, speed, sample):
        if self.error:
            return
        dt = stamp - self.stamp
        if source != self.source:
            self.fail('实物反馈来源或控制会话已变更')
            return
        if dt < 0:
            self.fail(f'实物反馈时间戳倒退 {-dt / 1e6:.1f} ms')
            return
        if not math.isfinite(speed):
            self.fail('实物反馈的关节速度数值无效')
            return
        receive_gap = rx - self.last_rx
        if dt > FEEDBACK_TIMEOUT_NS or receive_gap > FEEDBACK_TIMEOUT_S:
            self.fail(f'实物反馈中断超过 {FEEDBACK_TIMEOUT_LABEL}（帧间隔 {dt / 1e6:.1f} ms，'
                      f'接收间隔 {receive_gap * 1000:.1f} ms）')
            return
        if not dt:
            return
        self.stamp, self.last_rx = stamp, rx
        moving = speed > STILL_DPS
        # Keep motion edges and downsample interior frames; advance clock on every frame.
        if moving or self.moving:
            self.t_ns += dt
            target = self.tail if self.buffer is None else self.buffer
            should_save = (not self.moving or not moving or not target
                           or self.t_ns - self.last_saved_t_ns >= self.sample_ns)
            if should_save:
                longest = max(self.count, len(self.original['samples']) if self.original else 0)
                if longest + len(self.tail) + len(self.buffer or ()) >= MAX_SAMPLES:
                    self.fail('达到轨迹容量上限')
                    return
                target.append(dict(t_ns=self.t_ns, **sample()))
                self.last_saved_t_ns = self.t_ns
        self.moving = moving

    def _append_original(self, entry, size, name=None):
        # The raw and edited clocks agree on intervals after the last committed point.
        raw = self.original
        if raw is None or not size:
            return
        rows = raw['samples']
        offset = rows[-1]['t_ns'] - entry['samples'][-1]['t_ns']
        gaps = [len(rows)+i-self.count for i in self.breaks if i < self.count+size]
        if gaps:
            raw['capture'].setdefault('breaks', []).extend(gaps)
        rows.extend(dict(s, t_ns=s['t_ns']+offset) for s in self.tail[:size])
        if name:
            raw['nodes'].append(dict(name=name, sample=len(rows)-1))

    def apply_preview(self, entry, work, keep):
        """Commit through the last named frame. Leave subsequent motion pending."""
        if self.buffer is None:
            raise ValueError('没有对应的预览缓存')
        if not self.error:
            self.check()
        if not keep and self.moving:
            raise ValueError('请停稳后从当前姿态另起一段')
        rows = work['samples']
        count = max(n['sample'] for n in work['nodes'])+1
        # Every cut ends on a node, so the suffix is still measured and unmodified.
        promoted = len(self.tail) - (len(rows)-count)
        if not 0 <= promoted <= len(self.tail):
            raise ValueError('采集与剪辑帧不一致，请重新预览')
        pending = self.buffer if keep else self.buffer[-1:]
        if len(rows)+len(pending) > MAX_SAMPLES:
            raise ValueError('剪辑与临时移动合计超过 6000 帧，请缩短衔接段')
        if self.original is None:
            self.original = dict(entry, samples=list(entry['samples']), nodes=list(entry['nodes']),
                                 capture={**entry['capture'], 'breaks': list(entry['capture'].get('breaks', ()))})
        self._append_original(entry, promoted)
        gaps = work['capture']['breaks']
        self.breaks = [i for i in gaps if i >= count]
        if not keep and pending:
            self.breaks.append(len(rows))
        offset = rows[-1]['t_ns'] - (self.tail or entry['samples'])[-1]['t_ns']
        self.tail = rows[count:] + [dict(s, t_ns=s['t_ns']+offset) for s in pending]
        if self.error:
            self.breaks.clear()
            self.tail.clear()
        self.t_ns += offset
        self.last_saved_t_ns = self.tail[-1]['t_ns'] if self.tail else rows[count - 1]['t_ns']
        self.count = count
        self.buffer = None
        return dict(work, samples=rows[:count],
                    capture={**work['capture'], 'breaks': [i for i in gaps if i < count]})

    def commit(self, entry, state):
        self.check()
        if self.buffer is not None:
            raise ValueError('请先关闭人工示教')
        if self.moving:
            raise ValueError('请先停下再保存实物姿态')
        if not self.tail:
            raise ValueError('上一点后尚未检测到运动，不重复保存静止点')
        # Use the exact final measurement, retaining the stop edge timestamp.
        self.tail[-1] = dict(t_ns=self.t_ns, **{k: v for k, v in state.items() if k != 'name'})
        self._append_original(entry, len(self.tail), state['name'])
        if self.breaks:
            entry['capture'].setdefault('breaks', []).extend(self.breaks)
            self.breaks.clear()
        entry['samples'].extend(self.tail)
        self.count = len(entry['samples'])
        self.tail = []
        self.last_saved_t_ns = self.t_ns
        entry['nodes'].append(dict(name=state['name'], sample=self.count-1))

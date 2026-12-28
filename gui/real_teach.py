"""Read-only teaching from the direct ROS stream. No command or ROS clients."""
import copy
import hashlib
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np

from cspace_protocol import NAMES, Plan
from gui_config import (FEEDBACK_TIMEOUT_LABEL, FEEDBACK_TIMEOUT_NS,
                        FEEDBACK_TIMEOUT_S, TAIL_MERGE_WINDOW_NS)
from teach_session import FINGERS, ZERO, MAX_SAMPLES, empty_session, read_session, validate_session, write_session

APPROACH = Path(__file__).resolve().parents[2] / 'matlab_simulink/TBD6_Firmware/build-compliance/approach25.npy'
PATH_SHA = '904f949eaac6e37998e4bd3eb398a4815b7808ea5af613df862337db7401b33d'
STEP_NS = 2_000_000
LAST_TICK = 577 * 50
ALIGN_DEG = .2
STILL_DPS = .2


def save_new(directory, stem, entry, *, path=None):
    """Publish only a complete, readable file. link() never replaces the source."""
    validate_session(entry)
    directory.mkdir(parents=True, exist_ok=True)
    path = path or directory / f'{stem}-{time.time_ns()}.json'
    with TemporaryDirectory(dir=directory) as tmp:
        draft = Path(tmp) / 'session.json'
        write_session(draft, entry)
        if read_session(draft) != entry:
            raise ValueError('示教文件读回不一致，未发布')
        os.link(draft, path)
    return path


def measurement(f):
    return dict(q={**ZERO, **dict(zip(NAMES, np.deg2rad(f.q).tolist()))},
                velocity_rad_s_or_m_s=dict(zip(NAMES, np.deg2rad(f.v).tolist())),
                effort_nm_or_n=dict(zip(NAMES, f.tau.tolist())))


def provenance(f):
    return dict(source='/cspace/telemetry', sid=f.sid, trajectory=f.ident, serial=f.serial,
                grippers='both open, operator declared, not measured')


def angles(sample):
    return np.rad2deg([sample['q'][key] for key in NAMES])


def check_path(rows):
    return Plan.path([s['t_ns'] / 1e9 for s in rows], [angles(s) for s in rows], .25)


def pinned_source(entry):
    matches = [x for x in entry['library'] if x['name'] == 'ToValve']
    if len(matches) != 1:
        raise ValueError('请打开原示教文件，轨迹库应有唯一的 ToValve')
    source = matches[0]
    rows = source['samples'][:105]
    if (len(rows) != 105 or rows[0]['t_ns'] != 0 or rows[-1]['t_ns'] != 14_410_000_000
            or any(abs(s['q'][k] - ZERO[k]) > .00045 for s in rows for k in FINGERS)):
        raise ValueError('ToValve 去程的帧数、时间或夹爪状态不匹配')
    if hashlib.sha256(APPROACH.read_bytes()).hexdigest() != PATH_SHA:
        raise ValueError('固件去程文件校验失败')
    if not np.allclose(check_path(rows).points, np.load(APPROACH, allow_pickle=False), rtol=0, atol=1e-9):
        raise ValueError('当前 ToValve 与固件 25% 去程不匹配')
    return copy.deepcopy(source)


def both_pt(f):
    return f.mode == 2 and f.version >> 28 == 13 and (f.version >> 8) & 4095 == 4095


class RealTeach:
    """GUI-thread observer. Firmware resets tick on cancel but retains SID and trajectory ID."""
    def __init__(self):
        self.f = self.event = self.quiet = self.record = None
        self.last = 0.
        self.error = ''

    def invalidate(self, reason):
        if self.record:
            self.error = reason + '，录制作废，请重新对点'
            self.record = None
        self.f = self.quiet = None

    def feed(self, f, stamp):
        if not (f.valid and f.csp and f.sid and not f.fault and f.mode in (2, 4, 5)):
            self.invalidate('反馈或模式无效')
            self.event = None
            return
        if self.event and self.event[:2] != (f.sid, f.ident):
            self.event = None
        if self.f:
            if (f.mode, f.version) != (self.f.mode, self.f.version):
                self.quiet = None
            dt = f.serial - self.f.serial
            if (self.f.sid, self.f.ident) != (f.sid, f.ident) or dt < 0:
                self.invalidate('控制会话改变')
                self.event = None
            elif dt == 0:
                return  # duplicated frames must never refresh the watch
            elif dt * STEP_NS > FEEDBACK_TIMEOUT_NS or stamp - self.last > FEEDBACK_TIMEOUT_S:
                self.invalidate('反馈间断')
        self.f, self.last = f, stamp
        if f.mode == 4:
            axis = f.version & 15
            if (f.version >> 16 == 0xc00f and f.end == 577 and 1 <= axis <= 12
                    and 0 <= f.tick <= LAST_TICK):
                self.event = (f.sid, f.ident, f.tick, axis)
            else:
                self.event = None
        if f.mode != 2 or max(abs(f.v)) > STILL_DPS:
            self.quiet = None
        elif self.quiet is None:
            self.quiet = f.serial
        if self.record:
            r = self.record
            if not both_pt(f) or self.event != r['event']:
                self.invalidate('离开本次双臂 PT')
                return
            ns = (f.serial - r['first']) * STEP_NS
            interval = ns - r['tail'][-1]['t_ns']
            if interval > FEEDBACK_TIMEOUT_NS:
                self.invalidate(f'采样间隔超过 {FEEDBACK_TIMEOUT_LABEL}')
                return
            if interval >= 100_000_000:
                if len(r['tail']) + r['index'] + 1 >= MAX_SAMPLES:
                    self.invalidate('达到示教点数上限')
                else:
                    r['tail'].append(dict(t_ns=ns, **measurement(f)))

    def current(self):
        if not self.f or time.monotonic() - self.last > FEEDBACK_TIMEOUT_S:
            self.invalidate('ROS 直连反馈超时')
            raise ValueError('等待有效的 ROS 直连反馈')
        return self.f

    def waypoint(self):
        f = self.current()
        if f.mode != 2 or max(abs(f.v)) > STILL_DPS:
            raise ValueError(f'等待保持或 PT，十二轴速度须 ≤{STILL_DPS:g}°/s')
        if f.version >> 28 == 13 and (not both_pt(f) or (f.version & 0xe0) not in (0, 0x60)):
            raise ValueError('等待 PT_BOTH 或 POINT_READY，检查保持偏移')
        return f

    def stationary(self):
        f = self.waypoint()
        if self.quiet is None or f.serial - self.quiet < 100:
            raise ValueError('轨迹修正需停稳 200 ms')
        return f

    def point(self, name, opened):
        if not opened or not name.strip():
            raise ValueError('请命名并确认双爪张开')
        f = self.waypoint()
        data = empty_session()
        data["record_source"] = "real"
        data['states'].append(dict(name=name.strip(), **measurement(f)))
        data['capture'] = provenance(f)
        return data

    def candidates(self, source):
        if not self.event:
            return []
        # Plan.path stretches 14.41 s to exactly 577 x 100 ms. Compare integer times.
        cutoff = self.event[2] - 500
        return [i for i, row in enumerate(source['samples'][:105])
                if row['t_ns'] * LAST_TICK <= cutoff * source['samples'][104]['t_ns']]

    def ready(self, source, index):
        f = self.current()
        if not both_pt(f) or f.version & 0xe0:
            raise ValueError('等待 PT_BOTH 自由拖动，勿开启保持')
        if index not in self.candidates(source):
            raise ValueError('无符合 1 秒预留的原采样点')
        if max(abs(f.q - angles(source['samples'][index]))) > ALIGN_DEG:
            raise ValueError('请在 PT 下人工拖回，最大偏差须 ≤0.2°')
        return self.stationary()

    def start(self, source, index, confirmed):
        if self.record or not confirmed:
            raise ValueError('请确认双爪张开、返回点和新路径净空')
        f = self.ready(source, index)
        self.error = ''
        self.record = dict(source=source, index=index, event=self.event, first=f.serial,
                           tail=[dict(t_ns=0, **measurement(f))])

    def finish(self):
        f = self.stationary()
        r = self.record
        if not r or self.event != r['event'] or not both_pt(f):
            raise ValueError('没有本次双臂 PT 的有效录制')
        i, source = r['index'], r['source']
        prefix = copy.deepcopy(source['samples'][:i+1])
        tail = copy.deepcopy(r['tail'])
        if len(tail) < 3 or max(max(abs(angles(s)-angles(tail[0]))) for s in tail) < .02:
            raise ValueError('尚未录到新路径，请拖动后停稳')
        # Avoid a near-zero final interval. Keep the actual final reading.
        ns = (f.serial - r['first']) * STEP_NS
        if ns - tail[-2]['t_ns'] <= TAIL_MERGE_WINDOW_NS:
            tail.pop()
        tail.append(dict(t_ns=ns, **measurement(f)))
        if len(prefix) + len(tail) > MAX_SAMPLES:
            raise ValueError('超过 6000 个采样点，请缩短录制')
        for s in tail:
            s['t_ns'] += prefix[-1]['t_ns'] + 100_000_000
        rows = prefix + tail
        nodes = [dict(n) for n in source['nodes'] if n['sample'] <= i]
        if not any(n['sample'] == i for n in nodes):
            nodes.append(dict(name='PT 拼接点', sample=i))
        nodes.append(dict(name='新抓取点', sample=len(rows)-1))
        data = empty_session()
        data["record_source"] = "real"
        data.update(samples=rows, nodes=nodes, library=[
            dict(name=f'ToValve-修正-{f.serial}', samples=rows, nodes=nodes)])
        data['capture'] = dict(**provenance(f), original='ToValve', approach_sha256=PATH_SHA,
                               contact_tick=self.event[2], contact_axis=NAMES[self.event[3]-1],
                               anchor_sample=i, first_serial=r['first'], preflight='25%',
                               prefix_source='ToValve', suffix_source='PT')
        try:
            check_path(rows)
        except ValueError as exc:
            data['capture']['preflight'] = f'未通过，禁止下发。{exc}'
        self.record = None
        return data

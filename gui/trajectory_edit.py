"""Non-destructive edits of measured joint rows. No actuator transport."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.signal import savgol_filter

from cspace_protocol import ACC, LIMIT, NAMES, SPEED, Plan
from teach_session import FINGERS, MAX_SAMPLES
from teaching_files import draft
from transfer_record import GAP_NS


@dataclass(frozen=True)
class Cut:
    first: int
    last: int
    via: tuple = ()   # Optional MoveIt plan, joint radians in NAMES order.


def snapshot(entry, trace=None):
    rows = list(entry['samples'])
    meta = dict(entry.get('capture', {}))
    gaps = set(meta.get('breaks', []))
    if trace:
        gaps.update(trace.breaks)
        rows.extend(trace.tail)
    if any(type(i) is not int or not 0 < i < len(rows) for i in gaps):
        raise ValueError('待衔接位置超出轨迹范围')
    if trace is not None or (not meta.get('smoothed')
                             and not any(e.get('method') == 'retime' for e in meta.get('edits', []))):
        gaps.update(i for i in range(1, len(rows)) if rows[i]['t_ns']-rows[i-1]['t_ns'] > GAP_NS)
    meta['breaks'] = sorted(gaps)
    return dict(draft('real'), samples=rows, nodes=[dict(n) for n in entry['nodes']], capture=meta)


def bridge(left, right, via=(), progress=None):
    """Rest-to-rest quintic between each pair. Preserve measured endpoints exactly."""
    q0, q1 = left['q'], right['q']
    if any(abs(q0[j] - q1[j]) > 1e-6 for j in FINGERS):
        raise ValueError('两端夹爪状态不同，不能生成衔接段')
    coords = np.array([[q0[j] for j in NAMES], *via, [q1[j] for j in NAMES]], float)
    if not np.isfinite(coords).all() or np.any(abs(np.rad2deg(coords)) > LIMIT):
        raise ValueError('衔接点超出关节范围')
    spans = []
    for a, b in zip(coords, coords[1:]):
        delta = np.max(abs(np.rad2deg(b-a)))
        if delta < 1e-9 and len(coords) > 2:
            continue
        # max |s'|=1.875, max |s''|=10/sqrt(3); leave room for resampling.
        duration = max(.5, 1.875*delta/(.8*SPEED), math.sqrt(5.774*delta/(.8*ACC)))
        steps = math.ceil(duration * 20)
        spans.append((a, b, steps))
    total = sum(steps for _, _, steps in spans)
    if total + 1 > MAX_SAMPLES:
        raise ValueError('衔接段过长，请缩短剪辑区间')
    out = [dict(left, t_ns=0)]
    for a, b, steps in spans:
        for k in range(1, steps+1):
            u = k/steps
            s = u**3*(10+u*(-15+6*u))
            q = {**q0, **dict(zip(NAMES, (a+(b-a)*s).tolist()))}
            out.append(dict(t_ns=out[-1]['t_ns']+50_000_000, q=q))
            if progress and ((len(out)-1) % max(1, total//100) == 0 or len(out)-1 == total):
                progress("生成衔接", len(out)-1, total)
    if len(out) == 1:
        raise ValueError('规划未生成有效衔接点')
    out[-1] = dict(right, t_ns=out[-1]['t_ns'])
    Plan.path([r['t_ns']*1e-9 for r in out], np.rad2deg([[r['q'][j] for j in NAMES] for r in out]))
    return out


def _finalize_motion_approval(entry):
    from smooth_trajectory import validate_trajectory_motion
    ok, reason = validate_trajectory_motion(entry)
    meta = entry['capture']
    if ok:
        meta.pop('review_only', None)
        meta.pop('validation_error', None)
        meta['motion_approved'] = True
    else:
        meta['review_only'] = True
        meta['motion_approved'] = False
        meta['validation_error'] = reason
    return entry


def splice(data, cut, progress=None):
    a, b = cut.first, cut.last
    rows = data['samples']
    if not 0 <= a < b < len(rows):
        raise ValueError('剪辑终点必须在起点之后，且均在已保留的轨迹内')
    link = bridge(rows[a], rows[b], cut.via, progress)
    shift = len(link)-1-(b-a)
    if len(rows)+shift > MAX_SAMPLES:
        raise ValueError('拼接后超过 6000 帧')
    offset = rows[a]['t_ns']
    delta = offset+link[-1]['t_ns']-rows[b]['t_ns']
    samples = (rows[:a+1] + [dict(s, t_ns=offset+s['t_ns']) for s in link[1:-1]]
               + [dict(s, t_ns=s['t_ns']+delta) for s in rows[b:]])
    def remap(i):
        return i if i <= a else i+shift
    nodes = [dict(n, sample=remap(n['sample'])) for n in data['nodes'] if not a < n['sample'] < b]
    names = {n['name'] for n in data['nodes']}
    for index, label in ((a, '衔接起点'), (remap(b), '衔接终点')):
        if any(n['sample'] == index for n in nodes):
            continue
        number = 1
        while f'{label} {number}' in names:
            number += 1
        name = f'{label} {number}'
        names.add(name)
        nodes.append(dict(name=name, sample=index))
    nodes.sort(key=lambda n: n['sample'])
    meta = dict(data['capture'])
    meta['breaks'] = [remap(i) for i in meta['breaks'] if not a < i <= b]
    meta['edits'] = meta.get('edits', []) + [dict(first=a, last=b, inserted=len(link)-2,
                                                 method='moveit' if cut.via else 'quintic')]
    return _finalize_motion_approval(dict(data, samples=samples, nodes=nodes, capture=meta))


def render(data, edits):
    for cut in edits:
        data = splice(data, cut)
    return data


def segments(data):
    """Only adjacent ranges, split at every non-traversable edge."""
    end = len(data['samples'])-1
    if end < 0:
        return []
    labels = {n['sample']: n['name'] for n in data['nodes']}
    labels.setdefault(0, '起点')
    labels.setdefault(end, '末帧')
    gaps = set(data['capture']['breaks'])
    for i in gaps:
        labels.setdefault(i-1, '断点前')
        labels.setdefault(i, '新段起点')
    indexes = sorted(labels)
    return [(a, b, f'{labels[a]} → {labels[b]}' if b not in gaps else f'待衔接  #{a} / #{b}')
            for a, b in zip(indexes, indexes[1:])]


def _recompute_velocities(rows, first, last):
    a = max(0, first)
    b = min(len(rows) - 1, last)
    if b <= a:
        return
    t = np.array([rows[i]['t_ns'] * 1e-9 for i in range(a, b + 1)], dtype=float)
    q = np.array([[rows[i]['q'][j] for j in NAMES] for i in range(a, b + 1)], dtype=float)
    edge_order = 2 if len(t) >= 3 else 1
    vel = np.gradient(q, t, axis=0, edge_order=edge_order)
    for k, i in enumerate(range(a, b + 1)):
        rows[i]['velocity_rad_s_or_m_s'] = dict(zip(NAMES, vel[k].tolist()))


def smooth_range(data, first, last, window=7):
    """Zero-phase SciPy Savitzky-Golay smoothing on samples[first:last + 1]; endpoints stay exact."""
    rows = [dict(r, q=dict(r['q'])) for r in data['samples']]
    if not (0 <= first < last < len(rows)):
        raise ValueError('平滑区间无效，请先设入点 (I) 和出点 (O)')
    count = last - first + 1
    if count < 3:
        raise ValueError('区间至少需要 3 帧才能去抖平滑')
    q_deg = np.rad2deg([[rows[i]['q'][j] for j in NAMES] for i in range(first, last + 1)])
    win = min(int(window), count if count % 2 == 1 else count - 1)
    if win < 3:
        raise ValueError('区间帧数不足以执行 Savitzky-Golay 平滑')
    polyorder = min(3, win - 1)
    smoothed = savgol_filter(q_deg, window_length=win, polyorder=polyorder, axis=0)
    smoothed[0], smoothed[-1] = q_deg[0], q_deg[-1]
    smoothed = np.clip(smoothed, -LIMIT, LIMIT)
    for k, i in enumerate(range(first, last + 1)):
        for j_idx, name in enumerate(NAMES):
            rows[i]['q'][name] = float(math.radians(smoothed[k, j_idx]))
    _recompute_velocities(rows, first, last)
    meta = dict(data['capture'])
    meta['edits'] = meta.get('edits', []) + [dict(first=first, last=last, method='savgol', window=win)]
    return _finalize_motion_approval(dict(data, samples=rows, capture=meta))


def retime_range(data, first, last, speed_scale):
    """Scale time intervals in samples[first:last + 1] by 1/speed_scale and validate limits."""
    if not 0.2 <= speed_scale <= 3.0:
        raise ValueError('变速倍率须在 0.2–3.0 之间')
    rows = [dict(r, q=dict(r['q'])) for r in data['samples']]
    if not (0 <= first < last < len(rows)):
        raise ValueError('变速区间无效，请先设入点 (I) 和出点 (O)')
    old_t = [r['t_ns'] for r in rows]
    new_t = list(old_t)
    cur = old_t[first]
    for i in range(first + 1, last + 1):
        dt = max(1, round((old_t[i] - old_t[i - 1]) / speed_scale))
        cur += dt
        new_t[i] = cur
    shift = new_t[last] - old_t[last]
    for i in range(last + 1, len(rows)):
        new_t[i] = old_t[i] + shift
    for i, r in enumerate(rows):
        r['t_ns'] = int(new_t[i])
    Plan.path([rows[i]['t_ns'] * 1e-9 for i in range(first, last + 1)],
              np.rad2deg([[rows[i]['q'][j] for j in NAMES] for i in range(first, last + 1)]))
    _recompute_velocities(rows, first, last)
    meta = dict(data['capture'])
    meta['edits'] = meta.get('edits', []) + [dict(first=first, last=last, method='retime', scale=speed_scale)]
    return _finalize_motion_approval(dict(data, samples=rows, capture=meta))


def trim_range(data, index, side):
    """Trim trajectory before ('head') or after ('tail') index, keeping at least 2 frames."""
    rows = [dict(r, q=dict(r['q'])) for r in data['samples']]
    if not 0 <= index < len(rows):
        raise ValueError('裁剪帧索引超出范围')
    meta = dict(data['capture'])
    if side == 'head':
        if len(rows) - index < 2:
            raise ValueError('裁剪后至少需保留 2 帧')
        base = rows[index]['t_ns']
        new_rows = [dict(r, t_ns=int(r['t_ns'] - base)) for r in rows[index:]]
        new_nodes = [dict(n, sample=n['sample'] - index) for n in data['nodes'] if n['sample'] >= index]
        # Preserve the initial waypoint marker when trimming between node 0 and node 1.
        if not any(n['sample'] == 0 for n in new_nodes):
            dropped = [n for n in data['nodes'] if n['sample'] < index]
            if dropped:
                anchor = dict(dropped[-1], sample=0)
            else:
                anchor = {'name': '初始点', 'sample': 0}
            new_nodes.insert(0, anchor)
        new_breaks = [b - index for b in meta.get('breaks', []) if b > index]
    elif side == 'tail':
        if index + 1 < 2:
            raise ValueError('裁剪后至少需保留 2 帧')
        new_rows = rows[:index + 1]
        new_nodes = [dict(n) for n in data['nodes'] if n['sample'] <= index]
        new_breaks = [b for b in meta.get('breaks', []) if b <= index]
    else:
        raise ValueError(f'未知裁剪方向：{side}')
    meta['breaks'] = new_breaks
    meta['edits'] = meta.get('edits', []) + [dict(index=index, method=f'trim_{side}')]
    return _finalize_motion_approval(dict(data, samples=new_rows, nodes=new_nodes, capture=meta))


def resmooth_segment(data, first, last, mode='manual'):
    """Re-smooth samples[first:last + 1] using SciPy manual smoothing or unwrap+BPoly shortest path."""
    from smooth_trajectory import smooth_segment_inplace
    if not (0 <= first < last < len(data['samples'])):
        raise ValueError('待重新平滑的区间无效')
    copied = {
        **data,
        'samples': [dict(r, q=dict(r['q'])) for r in data['samples']],
        'nodes': [dict(n) for n in data['nodes']],
        'capture': dict(data.get('capture', {})),
    }
    smooth_segment_inplace(copied, first, last, mode=mode)
    copied['capture']['edits'] = copied['capture'].get('edits', []) + [
        dict(first=first, last=last, method=f'resmooth_{mode}')
    ]
    return _finalize_motion_approval(copied)


def resmooth_all(data, mode='manual'):
    """Re-smooth the entire trajectory segment by segment while preserving all waypoints and dwell_s."""
    from smooth_trajectory import smooth_segment_inplace, smooth_waypoint_session
    if len(data.get('samples', [])) < 2:
        raise ValueError('至少需要 2 个采样点才能重新平滑')
    if data.get('capture', {}).get('breaks'):
        raise ValueError('含未衔接断点的轨迹不能整轨重新平滑')
    if mode == 'manual':
        return smooth_waypoint_session(data)
    copied = {
        **data,
        'samples': [dict(r, q=dict(r['q'])) for r in data['samples']],
        'nodes': [dict(n) for n in data['nodes']],
        'capture': dict(data.get('capture', {})),
    }
    cuts = sorted({0, len(copied['samples']) - 1, *(n['sample'] for n in copied['nodes'])})
    offset = 0
    for a, b in zip(cuts, cuts[1:]):
        start_i = a + offset
        end_i = b + offset
        new_end = smooth_segment_inplace(copied, start_i, end_i, mode=mode)
        offset += new_end - end_i
    cap = copied['capture']
    for blocked in ('review_only', 'edits', 'breaks', 'anchor_sample'):
        cap.pop(blocked, None)
    cap.update(smoothed=True, smooth_period_ms=100, record_mode=mode)
    return copied

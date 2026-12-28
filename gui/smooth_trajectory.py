"""Smooth waypoint trajectories to uniform 100 ms Hermite-ready steps for 2 ms execution."""
import copy
import math

import numpy as np
from scipy.interpolate import BPoly, CubicSpline, PchipInterpolator
from scipy.signal import savgol_filter

from cspace_protocol import ACC, LIMIT, NAMES, PERIOD, SPEED, Plan
from teach_session import FINGERS, MAX_SAMPLES
from waypoint_timing import slice_rows

STEP_NS = round(PERIOD * 1e9)
FILTER_GRID_S = 0.05


def _savgol_smooth(q_deg, window):
    """Zero-phase SciPy Savitzky-Golay filter; endpoints stay exact and within LIMIT."""
    n = len(q_deg)
    if n < 3:
        return q_deg.copy()
    win = min(int(window), n if n % 2 == 1 else n - 1)
    if win < 3:
        return q_deg.copy()
    polyorder = min(3, win - 1)
    out = savgol_filter(q_deg, window_length=win, polyorder=polyorder, axis=0)
    out[0], out[-1] = q_deg[0], q_deg[-1]
    out = np.clip(out, -LIMIT, LIMIT)
    return out


def unwrap_target_deg(q0_deg, q1_deg):
    """Choose the shortest joint-angle branch via numpy.unwrap (no 330 deg flip)."""
    q0 = np.asarray(q0_deg, dtype=float)
    q1 = np.asarray(q1_deg, dtype=float)
    unwrapped = np.unwrap(np.vstack([q0, q1]), axis=0, period=360.0)[1]
    if np.all(np.abs(unwrapped) <= LIMIT):
        return unwrapped
    if np.all(np.abs(q1) <= LIMIT):
        return q1
    raise ValueError('目标关节角超出机械臂软限位')


def smooth_direct_leg(start_row, end_row, safety=0.85):
    """Deterministic minimum-jerk quintic via SciPy BPoly.from_derivatives + numpy.unwrap."""
    q0_deg = np.rad2deg([start_row['q'][j] for j in NAMES])
    raw_q1_deg = np.rad2deg([end_row['q'][j] for j in NAMES])
    if not (np.isfinite(q0_deg).all() and np.isfinite(raw_q1_deg).all()):
        raise ValueError('起止点关节数值无效')
    q1_deg = unwrap_target_deg(q0_deg, raw_q1_deg)
    f0 = np.array([start_row['q'][k] for k in FINGERS], dtype=float)
    f1 = np.array([end_row['q'][k] for k in FINGERS], dtype=float)

    delta = float(np.max(np.abs(q1_deg - q0_deg)))
    duration = max(0.5,
                   1.875 * delta / (safety * SPEED),
                   math.sqrt(5.774 * delta / (safety * ACC)))
    n = max(5, int(math.ceil(duration / PERIOD)))
    ts = np.arange(n + 1, dtype=float) * PERIOD
    total_t = ts[-1]
    z = np.zeros(len(NAMES), dtype=float)
    poly = BPoly.from_derivatives([0.0, total_t], [[q0_deg, z, z], [q1_deg, z, z]])
    pts = poly(ts)
    vel = poly.derivative(1)(ts)
    pts[0], pts[-1] = q0_deg, q1_deg
    vel[0] = vel[-1] = 0.0
    Plan.path(ts, pts)
    u = ts / total_t
    fingers = f0 + (f1 - f0) * u[:, None]
    return pts, vel, fingers


def _peak_metrics(pts, vel):
    mid = 3.0 * np.diff(pts, axis=0) / PERIOD - vel[:-1] - vel[1:]
    v_peak = max(float(np.abs(vel).max()), float(np.abs(mid).max()))
    a_peak = max(float(np.abs(mid - vel[:-1]).max()),
                 float(np.abs(vel[1:] - mid).max())) * 2.0 / PERIOD
    return v_peak, a_peak


def _smooth_leg(leg_rows, safety=0.85):
    """Return (pts_deg, vel_deg_s, fingers) sampled strictly every PERIOD with zero end velocities."""
    t_raw = np.array([(r['t_ns'] - leg_rows[0]['t_ns']) * 1e-9 for r in leg_rows], dtype=float)
    q_deg = np.rad2deg([[r['q'][j] for j in NAMES] for r in leg_rows])
    if len(t_raw) < 2 or not np.all(np.diff(t_raw) > 0) or not np.isfinite(q_deg).all():
        raise ValueError('原始分段时间戳须严格递增且关节数值有效')

    f0 = np.array([leg_rows[0]['q'][k] for k in FINGERS], dtype=float)
    f1 = np.array([leg_rows[-1]['q'][k] for k in FINGERS], dtype=float)

    if len(leg_rows) == 2:
        return smooth_direct_leg(leg_rows[0], leg_rows[1], safety=safety)

    m = max(len(t_raw), int(round(t_raw[-1] / FILTER_GRID_S)) + 1)
    t_grid = np.linspace(0.0, t_raw[-1], m)
    q_grid = PchipInterpolator(t_raw, q_deg, axis=0)(t_grid)
    q_grid[0], q_grid[-1] = q_deg[0], q_deg[-1]
    base_window = 3 if m <= 5 else 7
    u_grid = np.linspace(0.0, 1.0, m)

    last_exc = None
    for attempt in range(11):
        window = base_window + 2 * attempt
        q_s = _savgol_smooth(q_grid, window)
        fn = CubicSpline(u_grid, q_s, axis=0, bc_type='clamped')
        duration = max(t_raw[-1], 0.5)
        n = max(5, int(math.ceil(duration / PERIOD)))
        if attempt > 0:
            n = int(math.ceil(n * (1.15 ** attempt)))
        # Compute analytic stretch factor from Hermite control-point peaks.
        for _ in range(3):
            ts = np.arange(n + 1, dtype=float) * PERIOD
            total_t = ts[-1]
            u = ts / total_t
            pts = fn(u)
            vel = fn(u, 1) / total_t
            pts[0], pts[-1] = q_deg[0], q_deg[-1]
            vel[0] = vel[-1] = 0.0
            v_peak, a_peak = _peak_metrics(pts, vel)
            scale = max(1.0, v_peak / (safety * SPEED),
                        math.sqrt(a_peak / (safety * ACC)) if a_peak > 0 else 1.0)
            new_n = max(5, int(math.ceil(n * scale)))
            if new_n <= n:
                break
            n = new_n
        ts = np.arange(n + 1, dtype=float) * PERIOD
        total_t = ts[-1]
        u = ts / total_t
        pts = fn(u)
        vel = fn(u, 1) / total_t
        pts[0], pts[-1] = q_deg[0], q_deg[-1]
        vel[0] = vel[-1] = 0.0
        try:
            Plan.path(ts, pts)
            fingers = f0 + (f1 - f0) * u[:, None]
            return pts, vel, fingers
        except ValueError as exc:
            last_exc = exc
    raise ValueError(f'平滑重采样无法满足固件速度/加速度约束：{last_exc}')


def _build_smoothed(entry, raw_name, safety):
    samples = entry['samples']
    nodes = entry.get('nodes', [])
    cuts = sorted({0, len(samples) - 1, *(n['sample'] for n in nodes)})
    out_rows = []
    node_map = {0: 0}
    total_raw_s = (samples[-1]['t_ns'] - samples[0]['t_ns']) * 1e-9

    for a, b in zip(cuts, cuts[1:]):
        pts, vel, fingers = _smooth_leg(samples[a:b + 1], safety=safety)
        start_idx = 0 if not out_rows else 1
        for k in range(start_idx, len(pts)):
            q_rad = dict(zip(NAMES, np.deg2rad(pts[k]).tolist()))
            q_rad.update(zip(FINGERS, fingers[k].tolist()))
            v_rad = dict(zip(NAMES, np.deg2rad(vel[k]).tolist()))
            out_rows.append(dict(
                t_ns=len(out_rows) * STEP_NS,
                q=q_rad,
                velocity_rad_s_or_m_s=v_rad,
            ))
            if len(out_rows) > MAX_SAMPLES:
                raise ValueError(f'平滑限速后超过 {MAX_SAMPLES} 帧（{MAX_SAMPLES * PERIOD:.0f} s），请缩短轨迹或分段保存')
        node_map[b] = len(out_rows) - 1

    # Validate the concatenated full trajectory against the 100% firmware preflight.
    Plan.path([r['t_ns'] * 1e-9 for r in out_rows],
              np.rad2deg([[r['q'][j] for j in NAMES] for r in out_rows]))

    new_nodes = [dict(n, sample=node_map[n['sample']]) for n in nodes]
    total_new_s = out_rows[-1]['t_ns'] * 1e-9
    capture = copy.deepcopy(entry.get('capture', {}))
    for blocked in ('review_only', 'edits', 'breaks', 'anchor_sample'):
        capture.pop(blocked, None)
    capture.update(
        smoothed=True,
        smooth_period_ms=round(PERIOD * 1000),
        smooth_time_scale=round(total_new_s / max(total_raw_s, 1e-6), 4),
    )
    if raw_name:
        capture['raw_file'] = raw_name
    result = copy.deepcopy(entry)
    result['samples'] = out_rows
    result['nodes'] = new_nodes
    result['capture'] = capture
    return result


def smooth_waypoint_session(entry, raw_name=None):
    """Smooth an unedited, gap-free waypoint session into uniform 100 ms steps.

    Preserves exact waypoint joint angles and node metadata (including dwell_s).
    Does not set review_only/edits/breaks so the result can be sent directly to firmware.
    """
    samples = entry.get('samples', [])
    if len(samples) < 2:
        raise ValueError('至少需要 2 个采样点才能平滑插值')
    if entry.get('capture', {}).get('breaks'):
        raise ValueError('含未衔接断点的轨迹不能自动平滑')
    try:
        return _build_smoothed(entry, raw_name, safety=0.85)
    except ValueError as exc:
        if '超过' in str(exc):
            raise
        return _build_smoothed(entry, raw_name, safety=0.75)


def append_return_path(entry, node_indices):
    """Append a mirrored return segment for selected trailing nodes, merging the shared last point.

    Returns (new_entry, added_node_names). Return nodes keep original names with 0 s dwell_s.
    """
    samples = entry.get('samples', [])
    nodes = entry.get('nodes', [])
    if len(samples) < 2:
        raise ValueError('当前轨迹采样点不足，无法生成返回路径')
    if entry.get('capture', {}).get('breaks'):
        raise ValueError('含未衔接断点的轨迹不能批量生成返回路径')
    unique = sorted(set(node_indices))
    if len(unique) < 2:
        raise ValueError('请至少选择两个轨迹目标点')
    if any(not (0 <= i < len(nodes)) for i in unique):
        raise ValueError('选中的目标点索引超出范围')
    selected = sorted((nodes[i] for i in unique), key=lambda n: n['sample'])
    last_s = len(samples) - 1
    if selected[-1]['sample'] != last_s:
        raise ValueError('批量复制到回放路径须包含当前轨迹的最后一个目标点，避免产生位置跳变')
    first_s = selected[0]['sample']
    if first_s >= last_s:
        raise ValueError('所选目标点须跨越至少一段轨迹')

    rev = slice_rows(samples, last_s, first_s)
    tail = rev[1:]  # Merge duplicate endpoint (e.g., D & D).
    if len(samples) + len(tail) > MAX_SAMPLES:
        raise ValueError(f'追加返回路径后超过 {MAX_SAMPLES} 帧，请先缩短或分段保存')

    base_t = samples[-1]['t_ns']
    appended_samples = []
    for row in tail:
        new_row = copy.deepcopy(row)
        new_row['t_ns'] = int(base_t + row['t_ns'])
        vel = new_row.get('velocity_rad_s_or_m_s')
        if isinstance(vel, dict):
            new_row['velocity_rad_s_or_m_s'] = {k: -float(v) for k, v in vel.items()}
        appended_samples.append(new_row)

    new_nodes = [dict(n) for n in nodes]
    added_names = []
    for n in reversed(selected[:-1]):
        mirror_sample = last_s + (last_s - n['sample'])
        new_nodes.append({'name': n['name'], 'sample': mirror_sample})
        added_names.append(n['name'])

    result = copy.deepcopy(entry)
    result['samples'] = list(samples) + appended_samples
    result['nodes'] = new_nodes
    return result, added_names


def _rows_from_leg(pts, vel, fingers, start_t_ns):
    rows = []
    for k in range(len(pts)):
        q_rad = dict(zip(NAMES, np.deg2rad(pts[k]).tolist()))
        q_rad.update(zip(FINGERS, fingers[k].tolist()))
        v_rad = dict(zip(NAMES, np.deg2rad(vel[k]).tolist()))
        rows.append(dict(
            t_ns=int(start_t_ns + k * STEP_NS),
            q=q_rad,
            velocity_rad_s_or_m_s=v_rad,
        ))
    return rows


def smooth_segment_inplace(entry, start_idx, end_idx, mode='manual'):
    """Smooth samples[start_idx:end_idx + 1] in place immediately after capturing a waypoint.

    mode='manual' keeps the human-dragged shape via Pchip + Savitzky-Golay + CubicSpline.
    mode='auto_shortest' uses numpy.unwrap + SciPy BPoly.from_derivatives (no 330 deg flip).
    Returns the updated sample index of the leg end waypoint.
    """
    samples = entry['samples']
    if not (0 <= start_idx < end_idx < len(samples)):
        raise ValueError('待平滑区间超出轨迹范围')
    if mode == 'auto_shortest':
        pts, vel, fingers = smooth_direct_leg(samples[start_idx], samples[end_idx])
    elif mode == 'manual':
        pts, vel, fingers = _smooth_leg(samples[start_idx:end_idx + 1])
    else:
        raise ValueError(f'未知轨迹模式：{mode}')
    start_t = samples[start_idx]['t_ns']
    new_leg = _rows_from_leg(pts, vel, fingers, start_t)
    new_total = start_idx + len(new_leg) + (len(samples) - 1 - end_idx)
    if new_total > MAX_SAMPLES:
        raise ValueError(f'平滑后总帧数超过 {MAX_SAMPLES} 帧，请缩短或分段保存')
    new_end_idx = start_idx + len(new_leg) - 1
    shift_ns = new_leg[-1]['t_ns'] - samples[end_idx]['t_ns']
    tail = [dict(r, t_ns=int(r['t_ns'] + shift_ns)) for r in samples[end_idx + 1:]]
    entry['samples'] = samples[:start_idx] + new_leg + tail
    shift_idx = new_end_idx - end_idx
    for node in entry.get('nodes', []):
        if node['sample'] == end_idx:
            node['sample'] = new_end_idx
        elif node['sample'] > end_idx:
            node['sample'] += shift_idx
    return new_end_idx


def build_auto_path_between(samples, nodes, start_idx, target_idx):
    """Build a deterministic, unwrap-protected quintic path between waypoints using SciPy BPoly."""
    if start_idx == target_idx:
        raise ValueError('起点与目标点相同')
    lo, hi = min(start_idx, target_idx), max(start_idx, target_idx)
    inner = sorted({n['sample'] for n in nodes if lo < n['sample'] < hi})
    chain = [lo, *inner, hi]
    if start_idx > target_idx:
        chain.reverse()
    out_rows = []
    for a, b in zip(chain, chain[1:]):
        pts, vel, fingers = smooth_direct_leg(samples[a], samples[b])
        start_t = 0 if not out_rows else out_rows[-1]['t_ns']
        leg_rows = _rows_from_leg(pts, vel, fingers, start_t)
        out_rows.extend(leg_rows if not out_rows else leg_rows[1:])
        if len(out_rows) > MAX_SAMPLES:
            raise ValueError(f'自动插值轨迹超过 {MAX_SAMPLES} 帧')
    return out_rows


def validate_trajectory_motion(entry):
    """Validate joint limits, timestamps, velocity and acceleration against firmware Plan.

    Returns (ok: bool, reason: str). Manual/edited files pass automatically when no
    joint-motion threshold or unresolved break is triggered.
    """
    meta = entry.get('capture', {})
    if meta.get('breaks'):
        return False, '轨迹存在未衔接断点，请先重新平滑或补全'
    samples = entry.get('samples', [])
    if not samples:
        return True, '当前无轨迹采样点'
    try:
        q_deg = np.rad2deg([[r['q'][j] for j in NAMES] for r in samples])
    except (KeyError, TypeError, ValueError) as exc:
        return False, f'关节数据读取失败：{exc}'
    if not np.isfinite(q_deg).all():
        return False, '轨迹包含非有限关节数值（NaN/Inf）'
    for idx, name in enumerate(NAMES):
        col = q_deg[:, idx]
        peak_i = int(np.argmax(np.abs(col)))
        val = float(col[peak_i])
        if abs(val) > LIMIT[idx]:
            return False, f'关节 {name} 第 #{peak_i} 帧角度 {val:.2f}° 超出固件限位 ±{LIMIT[idx]:g}°'
    if len(samples) >= 2:
        try:
            ts = [r['t_ns'] * 1e-9 for r in samples]
            Plan.path(ts, q_deg)
        except ValueError as exc:
            return False, f'关节运动检测未通过：{exc}'
    return True, '关节限位与速度/加速度检测通过，已自动批准实物运行'


def smooth_slice_for_execution(sliced_rows, speed_ratio=1.0):
    """Re-smooth a forward or reversed slice so start/end velocities are 0 and v/a stay within firmware limits.

    Returns (stamps_ns, angles_rad).
    """
    if len(sliced_rows) < 2:
        raise ValueError('待平滑切片至少需要 2 帧')
    speed_ratio = max(0.1, min(1.0, float(speed_ratio)))
    origin_t = sliced_rows[0]['t_ns']
    rel_rows = []
    last_t = -1
    for i, r in enumerate(sliced_rows):
        t_ns = 0 if i == 0 else round(abs(r['t_ns'] - origin_t) / speed_ratio)
        if t_ns <= last_t:
            t_ns = last_t + 1_000_000
        last_t = t_ns
        rel_rows.append({'t_ns': int(t_ns), 'q': dict(r['q'])})
    try:
        pts, _, _ = _smooth_leg(rel_rows, safety=0.85)
    except ValueError:
        pts, _, _ = _smooth_leg(rel_rows, safety=0.75)
    stamps_ns = [k * STEP_NS for k in range(len(pts))]
    angles_rad = np.deg2rad(pts)
    return stamps_ns, angles_rad

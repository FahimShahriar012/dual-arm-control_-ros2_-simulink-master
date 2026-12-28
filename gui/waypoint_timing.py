"""Waypoint waits are wall time, independent of recorded timestamps and speed."""
import math


def delay(item):
    value = item.get("dwell_s", 0.)
    if type(value) not in (int, float) or not 0 <= value <= 2_147_483 or not math.isfinite(value):
        raise ValueError("目标点延时必须为非负有限秒数")
    return float(value)


def delay_field(item):
    return {"dwell_s": delay(item)} if "dwell_s" in item else {}


def delay_text(item):
    value = delay(item)
    return f" · 停留 {value:g} s" if value else ""


def waits(nodes):
    by_frame = {}
    for node in nodes:
        i = node["sample"]
        by_frame[i] = max(by_frame.get(i, 0.), delay(node))
    return {i: seconds for i, seconds in by_frame.items() if seconds}


def legs(nodes, start, end):
    """Each leg starts at a confirmed pose. A terminal pose has no next leg."""
    times = waits(nodes)
    lo, hi = sorted((start, end))
    stops = sorted((i for i in times if lo < i < hi), reverse=start > end)
    return [(a, b, times.get(a, 0.)) for a, b in zip([start] + stops, stops + [end]) if a != b]


def slice_rows(samples, start, end):
    sign = 1 if start < end else -1
    t0 = samples[start]["t_ns"]
    return [dict(samples[i], t_ns=sign * (samples[i]["t_ns"] - t0))
            for i in range(start, end + sign, sign)]

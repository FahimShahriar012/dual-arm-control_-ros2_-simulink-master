"""Read the CSPACE monitor's recorded joint feedback for waveform review."""
import csv
import math
from collections import deque
from pathlib import Path

RECORDS_DIR = Path.home() / ".local" / "share" / "tbd6-monitor" / "records"


def read_curve_record(path, limit, gap_seconds):
    raw = path.with_name('raw_udp.csv')
    invalid = set()
    if raw.exists():
        with raw.open(encoding='utf-8-sig', newline='') as stream:
            reader = csv.reader(stream)
            next(reader, None)
            invalid = {row[1] for row in reader if len(row) >= 5 and row[3] == 'invalid'}

    records = deque(maxlen=limit)
    previous = None
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        header = next(reader, [])
        if len(header) != 38 or header[:2] != ['rx_utc', 'elapsed_s']:
            raise ValueError('请选择直连页生成的 joint_feedback.csv（包含 36 路关节数据）')
        for row in reader:
            if len(row) != 38:
                raise ValueError(f'第 {reader.line_num} 行不是完整的关节反馈')
            timestamp = float(row[1])
            if not math.isfinite(timestamp) or (previous is not None and timestamp < previous):
                raise ValueError(f'第 {reader.line_num} 行的时间无效')
            if previous is not None and timestamp - previous > gap_seconds:
                records.append((timestamp, None, None, None))
            previous = timestamp
            if row[1] in invalid:
                records.append((timestamp, None, None, None))
                continue
            values = [float(value) for value in row[2:]]
            values = [value if math.isfinite(value) else None for value in values]
            records.append((timestamp, values[:6] + values[18:24],
                            values[6:12] + values[24:30], values[12:18] + values[30:36]))
    if not records:
        raise ValueError('记录中没有反馈样本')
    return list(records)

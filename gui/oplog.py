#!/usr/bin/env python3
"""GUI 操作日志：带毫秒时间戳，写 sim/out/gui-ops.log。

用途：复现卡顿时，能看出卡在哪个阶段、每个阶段实际耗时多少。
"""
import threading
import time
from pathlib import Path

LOG_PATH = Path(__file__).resolve().parents[1] / "out" / "gui-ops.log"
_lock = threading.Lock()
_start = time.monotonic()


def log(tag, message=""):
    """写一行日志：相对秒数 + 挂钟时间 + 标签 + 内容。"""
    now = time.time()
    rel = time.monotonic() - _start
    stamp = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int((now % 1) * 1000):03d}"
    line = f"{rel:9.3f}s  {stamp}  [{tag}] {message}"
    with _lock:
        try:
            LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
            with LOG_PATH.open("a", encoding="utf-8") as file:
                file.write(line + "\n")
                file.flush()
        except OSError:
            pass
    print(line, flush=True)


def reset():
    """每次启动清空，避免混入上一轮记录。"""
    with _lock:
        try:
            LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
            LOG_PATH.write_text("", encoding="utf-8")
        except OSError:
            pass

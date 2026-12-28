"""Playback scheduling for the transfer workbench's shared session trajectory."""
from bisect import bisect_right
import math

from gui_config import FEEDBACK_TIMEOUT_NS

REAL_TO_SIM = "real-to-sim"
SIM_TO_REAL = "sim-to-real"
FINGERS = ("left_finger_1_slide", "left_finger_2_slide",
           "right_finger_1_slide", "right_finger_2_slide")
GAP_NS = FEEDBACK_TIMEOUT_NS


class TrajectoryPlayback:
    """Schedule recorded frames in order, independently of rendering and ROS."""
    def __init__(self):
        self.index = 0
        self.target = None
        self.started_ns = 0
        self.origin_ns = 0
        self.rate = 1.

    @property
    def active(self):
        return self.target is not None

    def start(self, rows, target, now, rate):
        self.target = target
        self.started_ns = now
        self.origin_ns = rows[self.index]["t_ns"]
        self.rate = rate

    def pause(self):
        self.target = None

    def advance(self, rows, now, stops=()):
        """Return the newly due indices and whether playback hit a gap."""
        first = self.index + 1
        if not self.active:
            return range(first, first), False
        deadline = self.origin_ns + (now - self.started_ns) * self.rate
        end = bisect_right(rows, deadline, lo=first, hi=self.target+1, key=lambda row: row["t_ns"])
        for index in range(first, end):
            if rows[index].get("gap_before"):
                self.index = index - 1
                self.pause()
                return range(first, index), True
            if index in stops:
                end = index + 1
                break
        self.index = end - 1
        if self.index == self.target:
            self.pause()
        return range(first, end), False

    def delay_ms(self, rows, now):
        elapsed = (rows[self.index+1]["t_ns"] - self.origin_ns) / self.rate
        remaining = self.started_ns + elapsed - now
        return min(2_000_000_000, max(1, math.ceil(remaining / 1_000_000)))

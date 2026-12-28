"""仿真工作台：录制与回放仿真轨迹、管理目标点，并支持实物 → 仿真实时镜像。"""
from collections import deque
import time

from PyQt5 import QtCore as C, QtWidgets as W

from realtime_push import ARM_ORDER
from waypoint_timing import waits
from transfer_record import (FINGERS, GAP_NS, REAL_TO_SIM, TrajectoryPlayback)
from transfer_view import ModelPreview
from transfer_widgets import STYLE, Timeline, make_card, make_divider

NAMES = ("左臂", "右臂")
FINGER_OPEN = .01
MAX_SAMPLES = 6000


class PreviewWindow(W.QDialog):
    closed = C.pyqtSignal()

    def closeEvent(self, event):
        event.ignore()
        self.hide()
        self.closed.emit()


class TransferTab(W.QWidget):
    def __init__(self, host, offline=False):
        super().__init__()
        self.host, self.offline = host, offline
        self.setObjectName("workbench")
        self.setStyleSheet(STYLE)
        self.direction = REAL_TO_SIM
        self.live = True
        self.mirror_active = False
        self.playback = TrajectoryPlayback()
        self.last_real = 0
        self.latest_real = None
        self.live_real_rows = deque(maxlen=600)
        self.live_sim_rows = deque(maxlen=600)
        self.recording_real = False
        self.real_start_ns = None
        self.rows_cache = None
        self.rows_source = None
        self.last_stamp_sim = None
        self.preview = ModelPreview()
        self.preview_window = None
        self.make_layout()
        self.preview.hide()
        host.feedback_tab.frame_received.connect(self.receive)
        host.node.on_sim_frame = self.record_sim
        self.play_timer = C.QTimer(self, singleShot=True, timerType=C.Qt.PreciseTimer)
        self.play_timer.timeout.connect(lambda: self.advance(time.monotonic_ns()))
        self.timer = C.QTimer(self, interval=70)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.refresh()

    def button(self, text, slot, parent, primary=False):
        button = W.QPushButton(text)
        if primary:
            button.setObjectName("primary")
        button.clicked.connect(lambda: self.host.dispatch(slot))
        parent.addWidget(button)
        return button

    def make_layout(self):
        root = W.QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # ---- 顶部工具卡片：仿真状态、实物→仿真镜像、录制 ----
        top_card, top = make_card(self, margins=(10, 6, 10, 6), spacing=8, layout_cls=W.QHBoxLayout)
        self.mirror_button = self.button("实物 → 仿真实时镜像", self.host.toggle_real_to_sim_sync, top)
        self.mirror_button.setCheckable(True)
        self.sync_button = self.button("同步运动", lambda: self.host.monitor.open_legacy(), top)
        self.sync_button.hide()
        self.record_source_box = W.QComboBox()
        self.record_source_box.addItem("录制仿真轨迹", "simulation")
        self.record_source_box.addItem("录制实物轨迹", "real")
        top.addWidget(self.record_source_box)
        self.record_button = self.button("开始连续录制", self.toggle_record, top, True)
        top.addStretch()
        self.status = W.QLabel()
        self.status.setObjectName("muted")
        self.status.setMinimumWidth(135)
        self.status.setAlignment(C.Qt.AlignRight | C.Qt.AlignVCenter)
        top.addWidget(self.status)
        self.inspector_toggle = W.QPushButton("辅助面板")
        self.inspector_toggle.setCheckable(True)
        self.inspector_toggle.setVisible(False)
        top.addWidget(self.inspector_toggle)
        root.addWidget(top_card)

        self.work_area = W.QScrollArea()
        self.work_area.setWidgetResizable(True)
        self.work_area.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff)
        root.addWidget(self.work_area, 1)
        contents = W.QWidget()
        contents.setObjectName("panelSurface")
        self.work_area.setWidget(contents)
        self.body = W.QBoxLayout(W.QBoxLayout.LeftToRight, contents)
        self.body.setContentsMargins(0, 0, 0, 0)
        self.body.setSpacing(8)
        self.operation_column = W.QWidget()
        self.body.addWidget(self.operation_column, 1)
        left = W.QVBoxLayout(self.operation_column)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(8)

        # ---- 时间轴与回放卡片 ----
        tl_card, tl_layout = make_card(self, margins=(10, 8, 10, 8), spacing=6)
        self.timeline = Timeline()
        self.timeline.setRange(0, 0)
        self.timeline.valueChanged.connect(lambda value: self.scrub(self.timeline.frame_for(value)))
        tl_layout.addWidget(self.timeline)
        tl_layout.addWidget(make_divider())
        transport = W.QHBoxLayout()
        tl_layout.addLayout(transport)
        previous = self.button("‹", lambda: self.scrub(self.playback.index - 1), transport)
        previous.setAccessibleName("上一帧")
        previous.setToolTip("上一帧")
        self.play_button = self.button("播放", self.toggle_play, transport, True)
        following = self.button("›", lambda: self.scrub(self.playback.index + 1), transport)
        following.setAccessibleName("下一帧")
        following.setToolTip("下一帧")
        target = self.button("播到下一目标点", self.play_to_mark, transport)
        self.stop_sim_button = self.button("停止仿真", self.host.stop_simulation, transport)
        self.stop_sim_button.setObjectName("stopMotion")
        self.speed = W.QSpinBox()
        self.speed.setRange(10, 100)
        self.speed.setValue(100)
        self.speed.setSuffix("%")
        self.speed.setAccessibleName("轨迹运行速度")
        self.speed.setFixedWidth(92)
        self.host.register_speed_spin(self.speed)
        transport.addWidget(self.speed)
        for control in (previous, self.play_button, following, target, self.stop_sim_button, self.speed):
            control.setProperty("compact", True)
        self.transport_controls = [previous, self.play_button, following, target, self.speed]
        self.summary = W.QLabel()
        self.summary.setObjectName("playbackSummary")
        self.summary.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Preferred)
        self.summary.setMinimumWidth(110)
        self.summary.setAlignment(C.Qt.AlignRight | C.Qt.AlignVCenter)
        transport.addWidget(self.summary, 1)
        left.addWidget(tl_card)

        # ---- 目标点与直连反馈标签卡片 ----
        self.detail_column = W.QTabWidget()
        self.detail_column.setObjectName("panelSurface")
        self.detail_column.tabBar().setExpanding(False)
        self.detail_column.setUsesScrollButtons(False)
        left.addWidget(self.detail_column, 1)

        def inspector_page(label):
            scroll = W.QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff)
            page = W.QWidget()
            page.setObjectName("panelSurface")
            scroll.setWidget(page)
            index = self.detail_column.addTab(scroll, label)
            return index, W.QVBoxLayout(page)

        _, self.goal_layout = inspector_page("目标点与轨迹库")
        scrollbar = self.detail_column.widget(0).verticalScrollBar().sizeHint().width()
        width = self.goal_layout.minimumSize().width()
        self.detail_column.setMinimumWidth(width + scrollbar + 4)
        self.work_area.installEventFilter(self)

    def preview_window_open(self):
        return self.preview_window is not None and self.preview_window.isVisible()

    def show_preview_window(self):
        if self.preview_window is not None:
            self.preview_window.show()
            self.preview_window.raise_()
            self.preview_window.activateWindow()
            return
        dlg = PreviewWindow(self.window())
        dlg.setWindowTitle("TBD6 · 3D 预览")
        dlg.setModal(False)
        layout = W.QVBoxLayout(dlg)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.preview.setParent(dlg)
        layout.addWidget(self.preview)
        self.preview.show()
        dlg.resize(800, 680)
        dlg.closed.connect(self._preview_window_closed)
        self.preview_window = dlg
        dlg.show()

    def hide_preview_window(self):
        dlg = self.preview_window
        if dlg is None:
            self.preview.hide()
            return
        self.preview_window = None
        self.preview.hide()
        self.preview.setParent(None)
        dlg.close()
        dlg.deleteLater()

    def _preview_window_closed(self):
        dlg = self.preview_window
        if dlg is None:
            return
        self.preview_window = None
        self.preview.hide()
        self.preview.setParent(None)
        dlg.deleteLater()
        self.host.feedback_tab.settings.setValue("view/show_preview", False)

    def rows(self):
        samples = self.host.entry.get("samples", [])
        if (self.rows_cache is None or self.rows_source is not samples
                or len(samples) < len(self.rows_cache)):
            self.rows_cache = []
            self.rows_source = samples
        if len(samples) > len(self.rows_cache):
            rows = self.rows_cache
            previous = rows[-1]["t_ns"] if rows else None
            for sample in samples[len(rows):]:
                q = sample["q"]
                row = {"t_ns": int(sample["t_ns"]), "q": [q[name] for name in ARM_ORDER]}
                if all(name in q for name in FINGERS):
                    row["fingers"] = [q[name] for name in FINGERS]
                velocity = sample.get("velocity_rad_s_or_m_s")
                if isinstance(velocity, dict):
                    row["velocity"] = [velocity.get(name) for name in ARM_ORDER]
                effort = sample.get("effort_nm_or_n")
                if isinstance(effort, dict):
                    row["effort"] = [effort.get(name) for name in ARM_ORDER]
                if previous is not None and sample["t_ns"] - previous > GAP_NS:
                    row["gap_before"] = True
                previous = sample["t_ns"]
                rows.append(row)
        return self.rows_cache

    def invalidate_rows(self):
        self.rows_cache = None
        self.rows_source = None

    def real_pose(self, q):
        pose = dict(q)
        states = self.host.feedback_tab.gripper_states()
        for side in ("left", "right"):
            opening = FINGER_OPEN if states.get(side, "open") != "closed" else 0.0
            pose[f"{side}_finger_1_slide"] = opening
            pose[f"{side}_finger_2_slide"] = opening
        return pose

    @staticmethod
    def pose_from_row(row):
        pose = dict(zip(ARM_ORDER, row["q"]))
        fingers = row.get("fingers")
        if fingers is not None:
            pose.update(zip(FINGERS, fingers))
        return pose

    def record_real_sample(self, stamp, pose, velocity, effort):
        samples = self.host.entry["samples"]
        if self.real_start_ns is None:
            self.real_start_ns = stamp
        relative = stamp - self.real_start_ns
        if samples:
            relative = max(relative, samples[-1]["t_ns"] + 1)
        if len(samples) >= MAX_SAMPLES:
            self.recording_real = False
            self.host.recording = False
            self.host.set_notice("实物录制达到 6000 帧，已停止录制")
            self.host.refresh()
            return
        sample = {"t_ns": int(relative), "q": {name: float(pose[name]) for name in pose}}
        for key, values in (("velocity_rad_s_or_m_s", velocity), ("effort_nm_or_n", effort)):
            if isinstance(values, dict):
                sample[key] = {name: float(values[name]) for name in ARM_ORDER if name in values}
        samples.append(sample)
        self.host.dirty = True

    def receive(self, stamp, data):
        if self.host.point_trace and self.host.point_trace.source == "legacy_udp":
            self.host.point_trace.udp(stamp, data)
        q, velocity, effort = data
        pose = self.real_pose(q)
        self.last_real = stamp
        self.latest_real = (pose, velocity, effort)
        self.live_real_rows.append({
            "t_ns": stamp, "q": [q[name] for name in ARM_ORDER],
            "velocity": [velocity.get(name) for name in ARM_ORDER],
            "effort": [effort.get(name) for name in ARM_ORDER],
        })
        if self.recording_real and self.host.recording_source == "real":
            self.record_real_sample(stamp, pose, velocity, effort)
        if self.mirror_active and not self.playback.active:
            self.host.node.publish_transfer_pose(pose, drive=True)

    def record_sim(self, stamp, q, telemetry, source_ns):
        row = {"t_ns": stamp, "q": [q.get(name) for name in ARM_ORDER]}
        for key, source in (("velocity", "velocity_rad_s_or_m_s"),
                            ("effort", "effort_nm_or_n")):
            values = telemetry.get(source) if isinstance(telemetry, dict) else None
            if isinstance(values, dict):
                row[key] = [values.get(name) for name in ARM_ORDER]
        self.live_sim_rows.append(row)

    def playback_locked(self):
        manual = getattr(self.host, 'manual', None)
        return (bool(self.host.point_trace) or bool(manual and manual.previewing)
                or bool(self.host.entry.get('capture', {}).get('breaks')))

    def start_real_record(self):
        if self.host.monitor and not self.host.feedback_tab.link_state()[0]:
            raise RuntimeError("请先连接实物并等待有效反馈")
        if not self.host.begin_recording("real"):
            return False
        self.recording_real = True
        self.real_start_ns = None
        self.host.changed()
        self.host.emit_log("开始录制实物轨迹", tag="实物")
        return True

    def stop_real_record(self, save=True):
        self.recording_real = False
        self.real_start_ns = None
        self.host.end_record()
        if save and self.host.entry["samples"]:
            self.host.save_file()

    def toggle_record(self):
        if self.host.recording:
            if self.host.recording_source == "real":
                self.stop_real_record(save=True)
            else:
                self.host.end_record()
                if self.rows():
                    self.host.save_file()
            self.playback.index = 0
            self.live = self.mirror_active or not self.rows()
            if self.rows() and not self.mirror_active:
                self.scrub(0)
            else:
                self.refresh()
            self.host.refresh()
            return
        source = self.record_source_box.currentData()
        if source == "real":
            self.start_real_record()
        else:
            self.host.start_record()
        self.refresh()

    def scrub(self, index):
        rows = self.rows()
        if self.playback_locked():
            raise RuntimeError("当前处于分段示教、剪辑预览或含断点状态，播放已禁用。")
        if self.host.recording or not rows:
            return
        self.pause()
        self.live = False
        self.playback.index = max(0, min(index, len(rows) - 1))
        q = self.pose_from_row(rows[self.playback.index])
        self.host.node.publish_transfer_pose(q, drive=True)
        self.preview.set_pose(q)
        self.timeline.show_frame(rows, self.playback.index)

    def pause(self):
        self.hold = None
        self.playback.pause()
        self.play_timer.stop()
        self.play_button.setText("播放")

    def play(self, target, restart=False):
        if self.playback_locked():
            raise RuntimeError("当前处于分段示教、剪辑预览或含断点状态，播放已禁用。")
        if self.host.busy():
            raise RuntimeError("请先结束正在执行的仿真动作。")
        rows = self.rows()
        if self.host.recording or len(rows) < 2:
            raise ValueError("请先完成至少两帧的录制。")
        if self.live or restart:
            self.scrub(0)
        if target <= self.playback.index:
            return
        now = time.monotonic_ns()
        self.playback.start(rows, target, now, self.speed.value() / 100.)
        self.play_button.setText("暂停")
        self.stops = waits(self.host.entry["nodes"])
        self.hold = None
        self.schedule(rows, now)
        self.host.emit_log(
            f"仿真回放切片 #{self.playback.index} → #{target}（速度 {self.speed.value()}%）", tag="仿真")

    def toggle_play(self):
        if self.playback.active:
            self.pause()
        elif self.rows():
            last = len(self.rows()) - 1
            self.play(last, restart=self.playback.index == last)
        else:
            raise ValueError("请先录制或打开轨迹。")

    def play_to_mark(self):
        nodes = self.host.entry.get("nodes", [])
        frame = 0 if self.live else self.playback.index
        target = next((mark["sample"] for mark in nodes if mark["sample"] > frame), None)
        if target is None:
            raise ValueError("当前帧之后没有目标点。")
        self.play(target)

    def schedule(self, rows, now):
        seconds = self.stops.pop(self.playback.index, 0.)
        if seconds:
            self.hold = (now, None, round(seconds * 1e9))
            self.play_timer.start(1)
        else:
            self.play_timer.start(self.playback.delay_ms(rows, now))

    def advance(self, now):
        if not self.playback.active:
            return
        if self.playback_locked() or self.host.busy():
            self.pause()
            return
        rows = self.rows()
        if self.hold:
            begin, since, duration = self.hold
            try:
                at_point = self.offline or self.host.sim_at(self.host.entry["samples"][self.playback.index]["q"])
            except RuntimeError:
                at_point = False
            if not at_point and (since is not None or now-begin > 5_000_000_000):
                self.pause()
                self.host.set_notice("仿真未到位或停留时偏离目标，取消后续段")
                return
            if at_point and since is None:
                since = now
                self.hold = begin, since, duration
            if since is None or now-since < duration:
                self.play_timer.start(20)
                return
            self.hold = None
            self.playback.start(rows, self.playback.target, now, self.playback.rate)
        due, gap = self.playback.advance(rows, now, self.stops)
        if due:
            for index in due:
                q = self.pose_from_row(rows[index])
                self.host.node.publish_transfer_pose(q, drive=True)
            self.preview.set_pose(q)
            self.timeline.show_frame(rows, self.playback.index)
        if self.playback.active:
            self.schedule(rows, time.monotonic_ns())
        else:
            self.pause()
        if gap:
            self.host.set_notice("反馈间隔异常，回放已停在缺口前。")

    def refresh(self):
        rows = self.rows()
        if not rows:
            self.playback.index = 0
        elif self.playback.index >= len(rows):
            self.playback.index = len(rows) - 1
        self.timeline.show_frame(rows, len(rows) - 1 if self.host.recording and rows
                                 else self.playback.index)
        nodes = self.host.entry.get("nodes", [])
        self.timeline.marks = [mark["sample"] for mark in nodes]
        self.timeline.update()
        self.record_button.setText("结束并保存" if self.host.recording else "开始连续录制")
        self.mirror_button.setChecked(self.mirror_active)
        self.mirror_button.setText("停止实物镜像" if self.mirror_active else "实物 → 仿真实时镜像")
        locked = self.playback_locked() or self.host.recording or bool(self.host.point_trace)
        for control in [self.timeline] + self.transport_controls[:-1]:
            control.setEnabled(not locked and bool(rows))
        self.stop_sim_button.setEnabled(bool(self.host.busy() or self.playback.active))

    def tick(self):
        now = time.monotonic_ns()
        online = self.last_real and now - self.last_real <= 1_000_000_000
        if self.offline:
            status = "离线预览"
        elif self.mirror_active:
            status = "实物镜像中"
        elif self.host.monitor and self.host.monitor.legacy_compat_enabled:
            status = "旧版 UDP 在线" if online else "等待旧版 UDP"
        elif online:
            status = "直连反馈在线"
        else:
            status = "等待直连反馈"
        self.status.setText(status)
        preview = self.host.manual.previewing
        self.mirror_button.setEnabled(not preview and not self.host.recording and not self.host.busy())
        self.record_source_box.setEnabled(not (preview or self.host.point_trace or self.host.recording or self.host.busy() or self.playback.active))
        self.record_button.setEnabled(not preview and not self.host.point_trace and (not self.host.busy() or self.host.recording))
        rows = self.rows()
        locked = self.playback_locked() or self.host.recording or bool(self.host.point_trace)
        for control in [self.timeline] + self.transport_controls[:-1]:
            control.setEnabled(not locked and bool(rows))
        self.stop_sim_button.setEnabled(bool(self.host.busy() or self.playback.active))
        if self.live and not preview:
            if self.mirror_active and self.latest_real:
                self.preview.set_pose(self.real_pose(self.latest_real[0]))
            elif not self.mirror_active:
                try:
                    stamp, q = self.host.node.snapshot()
                except RuntimeError:
                    pass
                else:
                    if stamp != self.last_stamp_sim:
                        self.last_stamp_sim = stamp
                        self.preview.set_pose(q)
                        self.host.node.publish_transfer_pose(q)
        if self.host.recording and rows:
            self.timeline.show_frame(rows, len(rows) - 1)
        index = self.playback.index if rows and not self.host.recording else -1
        seconds = rows[index]["t_ns"] / 1e9 if rows and index >= 0 else 0.
        summary = f"{len(rows)} 帧 · {seconds:.2f} s"
        self.summary.setText(self.summary.fontMetrics().elidedText(summary, C.Qt.ElideRight, self.summary.width()))
        self.summary.setToolTip(summary)

    def may_close(self):
        if self.recording_real:
            self.recording_real = False
            self.host.recording = False
        elif self.host.recording:
            self.host.end_record()
        return True

    def close_workbench(self):
        self.timer.stop()
        self.play_timer.stop()
        self.hide_preview_window()
        self.host.node.on_sim_frame = None

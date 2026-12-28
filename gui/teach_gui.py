#!/usr/bin/env python3
"""Qt 控制台：仿真轨迹采集与回放、实时曲线、CSPACE 纯 ROS 直连控制。"""
import argparse
import copy
import ipaddress
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from rclpy.executors import SingleThreadedExecutor

from cspace_protocol import CONTACT_VERSIONS, CO_BOTH, NAMES, PT_ALL, PT_LEFT, PT_RIGHT, Plan
from teach_session import (ARM_TOL, FINGER_TOL, FINGERS, JOINTS, MAX_SAMPLES, ZERO, TeachNode, _clean_path,
                           read_session, validate_session, write_session)

from gui_config import FEEDBACK_TIMEOUT_S, FW_ALIGN_DEG, NEAR_WAYPOINT_DEG, STAGE_SETTLE_DELAY_MS
from sim_to_real import POSE_MAX_AGE, FeedbackTab, decode_telemetry
from realtime_push import ARM_ORDER
from real_teach import RealTeach, measurement, pinned_source, STEP_NS, STILL_DPS, save_new
from waypoint_timing import delay, delay_text, delay_field, legs, slice_rows
from point_trace import PointTrace
from trajectory_edit import resmooth_all
from smooth_trajectory import (append_return_path, build_auto_path_between,
                               smooth_segment_inplace, smooth_waypoint_session,
                               validate_trajectory_motion)
from manual_tab import ManualDialog
from teaching_files import (SOURCE_DIRECTORIES, SOURCES, TEACH_ROOT, draft,
                            is_original, review_block_reason, review_only,
                            session_path, source_of, verify_destination)
from transfer_tab import TransferTab
from curve_page import CurvePage
from transfer_widgets import HighContrastListDelegate, STYLE, make_card, make_divider
from log_store import INFO, LOG_LEVEL_CHOICES, WARN, ERROR
from oplog import log, reset as reset_log

DEFAULT_DIR = TEACH_ROOT
ARRIVED_GREEN = "#137333"
ARRIVED_BG = "#e6f4ea"
YELLOW_FG = "#b06000"
YELLOW_BG = "#fef7e0"
YELLOW_DOT = "#f9ab00"
RED_FG = "#c5221f"
RED_BG = "#fce8e6"
BRANCH_FG = "#1967d2"
BRANCH_BG = "#e8f0fe"
BTN_H = 36


def _make_dot_icon(color_hex):
    dot = G.QPixmap(10, 10)
    dot.fill(C.Qt.transparent)
    painter = G.QPainter(dot)
    painter.setRenderHint(G.QPainter.Antialiasing)
    painter.setPen(C.Qt.NoPen)
    painter.setBrush(G.QColor(color_hex))
    painter.drawEllipse(1, 1, 8, 8)
    painter.end()
    return G.QIcon(dot)


class OfflineNode:
    """离线桌面预览桩：不连接 ROS 或控制器。"""
    on_sim_frame = None
    clock_rx = 0.0

    def __init__(self):
        self.last_pose = None

    def snapshot(self):
        raise RuntimeError("离线模式未连接 Gazebo。")

    def publish_transfer_pose(self, q, drive=False):
        self.last_pose = dict(q)

    def must_be_sim(self):
        raise RuntimeError("此操作需要 Gazebo 连接。")


class Window(W.QWidget):
    status_signal = C.pyqtSignal(str)
    finished = C.pyqtSignal(str, bool)
    record_done = C.pyqtSignal()
    auto_node = C.pyqtSignal(str)

    def __init__(self, node, domain, swift_bind=None, swift_port=None, workstation=None, *,
                 offline=False, tracking_limits=None, direct=True):
        super().__init__()
        self.setWindowTitle("TBD6 · 双臂控制与仿真")
        self.setObjectName("workbench")
        self.setStyleSheet(STYLE)
        self.setMinimumSize(360, 480)
        self.resize(1240, 760)
        self.offline = offline
        self.direct = (not offline) if direct is None else (direct and not offline)
        self.monitor = None
        self.real_teach = RealTeach()
        self.point_trace = None
        self.repair = None
        self.collision_state = None
        self._last_contact_event = None
        self._nearby_rows = set()
        self._highlighted_rows = None
        self._interrupt_dialog = None
        self._record_progress_steps = []
        self._real_record_buffer = None
        self._arrived_icon = _make_dot_icon(ARRIVED_GREEN)
        self._yellow_icon = _make_dot_icon(YELLOW_DOT)
        self._red_icon = _make_dot_icon(RED_FG)
        self._branch_icon = _make_dot_icon(BRANCH_FG)
        self.tracking_limits = tracking_limits
        self.node = node
        self.source = "simulation"
        self.drafts = {}
        self.entry = draft(self.source)
        self.path = None
        self.active_library_index = None
        self._speed_spins = []
        self.shared_speed = 100
        self._speed_locked = False
        try:
            recent = [p for p in self.session_dir.glob("teach-*.json")
                      if "backup" not in p.name]
            if recent:
                newest = max(recent, key=lambda p: p.stat().st_mtime)
                entry = read_session(newest)
                if source_of(entry) != self.source:
                    raise ValueError("跳过来源不符的文件")
                if (entry.get("record_source") == "real" and entry.get("samples")
                        and not entry.get("capture", {}).get("breaks")):
                    self._auto_approve_entry(entry)
                self.entry = entry
                self.path = None if is_original(newest) else newest
                if self.entry["library"]:
                    self.active_library_index = 0
                    first_lib = self.entry["library"][0]
                    self.entry["samples"] = copy.deepcopy(first_lib["samples"])
                    self.entry["nodes"] = copy.deepcopy(first_lib["nodes"])
                    self.entry["states"] = copy.deepcopy(first_lib.get("states", []))
                self._ensure_initial_targets(overwrite=False)
                log("INFO:startup", f"自动加载 {newest.name}")
        except Exception as exc:
            log("WARN:startup", f"自动加载失败：{exc}")
        self.dirty = False
        self.recording = False
        self.recording_source = "simulation"
        self.start_ns = 0
        self.stop_flag = threading.Event()
        self.worker = None
        self.actions = []
        self.motion_actions = []
        self.current_sample = None
        self.targets = {"gazebo": True, "rviz": True}

        self.file_label = W.QLabel("未保存的会话")
        self.file_label.setWordWrap(True)
        self.connection = W.QLabel("等待 Gazebo 关节反馈…")
        self.sys_btn = W.QToolButton()
        self.sys_btn.setText("状态 —")
        self.sys_btn.setPopupMode(W.QToolButton.InstantPopup)
        self.sys_btn.setStyleSheet("QToolButton { border: none; color: #5f6368; background: transparent; }")
        self.sys_menu = W.QMenu(self.sys_btn)
        self.sys_btn.setMenu(self.sys_menu)
        self._sys_items = []
        self._sys_digest = None
        self._sys_lock = threading.Lock()
        if not offline:
            threading.Thread(target=self._sys_loop, daemon=True).start()

        self.record_done.connect(self.end_record)
        self.auto_node.connect(self.add_auto_node)
        self.message = W.QLabel("就绪")
        self.message.setObjectName("muted")
        self.message.setWordWrap(True)
        self.message.setTextInteractionFlags(
            C.Qt.TextSelectableByMouse | C.Qt.TextSelectableByKeyboard)
        self.message.setFocusPolicy(C.Qt.StrongFocus)

        root = W.QVBoxLayout(self)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(6)

        header = W.QWidget()
        header.setSizePolicy(W.QSizePolicy.Preferred, W.QSizePolicy.Fixed)
        top = W.QHBoxLayout(header)
        top.setContentsMargins(2, 0, 2, 0)
        title = W.QLabel("TBD6 双臂控制与仿真")
        title.setObjectName("appTitle")
        top.addWidget(title)
        top.addStretch(1)
        settings_btn = self.add(top, "设置", self.open_settings, guarded=False)
        settings_btn.setSizePolicy(W.QSizePolicy.Fixed, W.QSizePolicy.Fixed)
        settings_btn.setMinimumWidth(72)
        settings_btn.setMaximumWidth(96)
        top.setStretchFactor(settings_btn, 0)
        top.addWidget(self.sys_btn)
        root.addWidget(header)
        root.addWidget(make_divider())

        self.feedback_tab = FeedbackTab(
            swift_bind, swift_port, workstation, self.selected_motion,
            lambda: self.dispatch(self.play_selected_motion),
            goto_start=lambda: self.dispatch(self.goto_trace_start),
            run_trace=lambda: self.dispatch(self.run_current_trace),
            toggle_realtime=None,
            listen=False,
        )
        saved_mode = str(self.feedback_tab.settings.value("teach/record_mode", "manual"))
        self.record_mode = saved_mode if saved_mode in ("manual", "auto_shortest") else "manual"
        self.check_initial_zero = str(
            self.feedback_tab.settings.value("teach/check_initial_zero", True)
        ).lower() in ("1", "true")
        self.transfer = TransferTab(self, offline=offline)
        self.curve_page = CurvePage(self.feedback_tab)
        self.pages = W.QTabWidget()
        self.pages.tabBar().setExpanding(False)
        self.pages.setElideMode(C.Qt.ElideNone)
        self.pages.setUsesScrollButtons(False)
        self.pages.addTab(self.transfer, "轨迹记录")
        self.pages.addTab(self.curve_page, "曲线")
        if self.direct:
            from cspace_monitor import Monitor
            self.monitor = Monitor(self)
            self.curve_page.bind_recording(self.monitor)
            self.pages.addTab(self.monitor, "CSPACE 直连")
            self.feedback_tab.direct_status = (False, "等待直连状态")
            self.feedback_tab.local_label.setText("ROS 优先 · TCP 26101 只读旁路")
            self.feedback_tab.details.setText("请在「CSPACE 直连」页上传固件、使能与下发轨迹。")
        self.manual = ManualDialog(self)
        root.addWidget(self.pages, 1)

        # ---- 轨迹记录页目标点与轨迹库面板 ----
        goal = self.transfer.goal_layout
        goal.setContentsMargins(8, 8, 8, 8)
        goal.setSpacing(8)

        file_card, file_box = make_card(spacing=4)
        file_box.addWidget(self.connection)
        file_box.addWidget(self.file_label)
        files = W.QHBoxLayout()
        files.setSpacing(8)
        for label, slot in (("打开文件", self.open_file), ("保存文件", self.save_file),
                            ("另存为", self.save_as), ("保存最近规划", lambda: self.run(lambda status: status(self.node.save_plan())))):
            button = self.add(files, label, slot)
            if label == "保存文件":
                self.save_file_button = button
            elif label == "另存为":
                self.save_as_button = button
            elif label == "保存最近规划":
                self.save_plan_button = button
            button.setProperty("compact", True)
        file_box.addLayout(files)
        self.target_label = W.QLabel(self.target_text())
        self.target_label.setObjectName("muted")
        file_box.addWidget(self.target_label)
        goal.addWidget(file_card)

        # ---- 左右双栏：左侧目标点，右侧轨迹库 ----
        columns = W.QHBoxLayout()
        columns.setSpacing(10)
        goal.addLayout(columns, 1)

        target_card, target_box = make_card(spacing=6)
        self.target_heading = W.QLabel("目标点")
        self.target_heading.setObjectName("heading")
        target_box.addWidget(self.target_heading)
        target_box.addWidget(make_divider())
        target_list_row = W.QHBoxLayout()
        target_list_row.setSpacing(8)
        self.target_list = W.QListWidget()
        self.target_list.setItemDelegate(HighContrastListDelegate(self.target_list))
        self.target_list.setSelectionMode(W.QAbstractItemView.ExtendedSelection)
        self.target_list.setContextMenuPolicy(C.Qt.CustomContextMenu)
        self.target_list.customContextMenuRequested.connect(self.target_menu)
        self.target_list.setMinimumHeight(180)
        target_list_row.addWidget(self.target_list, 1)

        self.record_progress_panel, prog_box = make_card(margins=(8, 6, 8, 6), spacing=4)
        self.record_progress_panel.setMinimumWidth(190)
        self.record_progress_panel.setMaximumWidth(235)
        prog_header = W.QHBoxLayout()
        prog_title = W.QLabel("录制进度")
        prog_title.setObjectName("heading")
        prog_header.addWidget(prog_title)
        prog_header.addStretch(1)
        self.record_progress_close = W.QToolButton()
        self.record_progress_close.setText("×")
        self.record_progress_close.setFixedSize(24, 24)
        self.record_progress_close.setToolTip("关闭录制进度框")
        self.record_progress_close.clicked.connect(self.record_progress_panel.hide)
        self.record_progress_close.hide()
        prog_header.addWidget(self.record_progress_close)
        prog_box.addLayout(prog_header)
        prog_box.addWidget(make_divider())
        self.record_progress_list = W.QListWidget()
        self.record_progress_list.setSelectionMode(W.QAbstractItemView.NoSelection)
        self.record_progress_list.setMinimumHeight(140)
        prog_box.addWidget(self.record_progress_list, 1)
        self.record_progress_status = W.QLabel("")
        self.record_progress_status.setObjectName("muted")
        self.record_progress_status.setWordWrap(True)
        prog_box.addWidget(self.record_progress_status)
        self.record_progress_panel.hide()
        target_list_row.addWidget(self.record_progress_panel)
        target_box.addLayout(target_list_row, 1)
        target_grid = W.QGridLayout()
        target_grid.setHorizontalSpacing(8)
        target_grid.setVerticalSpacing(6)
        target_grid.setColumnStretch(0, 1)
        target_grid.setColumnStretch(1, 1)
        target_grid.setColumnStretch(2, 1)
        target_grid.setColumnStretch(3, 0)
        target_box.addLayout(target_grid)
        self.pose_button = self.add_grid(target_grid, 0, 0, "保存仿真姿态", self.capture_selected_pose)
        self.home_button = self.add_grid(target_grid, 0, 1, "规划复位", self.home, motion=True)
        self.manual_button = self.add_grid(target_grid, 0, 2, "人工示教", self.manual.enter)
        self.manual_button.setToolTip("打开独立 PR 风格预览与轨迹剪辑窗口")
        if self.direct:
            self.repair_button = self.add_grid(target_grid, 1, 0, "碰撞后重教", self.start_collision_reteach)
        self.resume_drag_button = self.add_grid(target_grid, 1, 1, "从当前点拖动示教", self.resume_drag_from_target)
        self.resume_drag_button.setToolTip("机械臂停在某个目标点附近（标绿）时，从该点继续拖动并覆盖其后目标点")
        self.finish_points_button = self.add_grid(target_grid, 1, 2, "结束示教并命名", self.finish_points)
        self.discard_trace_button = self.add_grid(target_grid, 2, 0, "丢弃未保存并续录", self.discard_interrupted_trace)
        self.discard_trace_button.hide()
        self.pose_notice = W.QLabel()
        self.pose_notice.setStyleSheet("color: #c5221f;")
        self.pose_notice.setWordWrap(True)
        self.pose_notice.setTextFormat(C.Qt.PlainText)
        self.pose_notice.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        self.pose_notice.hide()
        target_grid.addWidget(self.pose_notice, 3, 0, 1, 3)
        self.pt_status_row = W.QWidget()
        pt_row = W.QHBoxLayout(self.pt_status_row)
        pt_row.setContentsMargins(0, 0, 0, 0)
        self.pt_status_label = W.QLabel("PT 状态：未激活")
        self.pt_status_label.setObjectName("muted")
        pt_row.addWidget(self.pt_status_label, 1)
        self.expand_pt_button = W.QPushButton("双臂切入 PT")
        self.expand_pt_button.setProperty("compact", True)
        self.expand_pt_button.setMinimumHeight(BTN_H)
        self.expand_pt_button.clicked.connect(lambda: self.dispatch(self.expand_to_dual_pt))
        self.expand_pt_button.hide()
        pt_row.addWidget(self.expand_pt_button)
        self.pt_status_row.setVisible(bool(self.direct))
        target_grid.addWidget(self.pt_status_row, 4, 0, 1, 3)
        self.sim_locked_buttons = [self.home_button]
        target_box.addWidget(make_divider())
        self.record_text = W.QLabel("0 个轨迹样本")
        target_box.addWidget(self.record_text)
        replay_grid = W.QGridLayout()
        replay_grid.setHorizontalSpacing(8)
        replay_grid.setVerticalSpacing(6)
        replay_grid.setColumnStretch(0, 1)
        replay_grid.setColumnStretch(1, 1)
        replay_grid.setColumnStretch(2, 1)
        target_box.addLayout(replay_grid)
        self.execute_states_button = self.add_grid(replay_grid, 0, 0, "顺序执行", self.execute_sequence, motion=True)
        self.record_check = W.QCheckBox("顺序执行录制")
        self.record_check.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        self.record_check.setMinimumHeight(BTN_H)
        self.record_check.toggled.connect(self._style_record_check)
        self._style_record_check(False)
        replay_grid.addWidget(self.record_check, 0, 1)
        self.reverse_button = self.add_grid(replay_grid, 1, 0, "逆序执行", self.execute_reverse_sequence, motion=True)
        self.transfer_traj_button = self.add_grid(replay_grid, 1, 1, "移送轨迹到仿真", self.transfer_trajectory_between_modes, guarded=False)
        self.transfer_traj_button.hide()
        self.sample_text = W.QLabel("暂无采样点")
        self.sample_text.setObjectName("muted")
        target_box.addWidget(self.sample_text)
        self.speed = self.transfer.speed
        columns.addWidget(target_card, 3)

        lib_card, lib_box = make_card(spacing=6)
        lib_title = W.QLabel("轨迹库")
        lib_title.setObjectName("heading")
        lib_box.addWidget(lib_title)
        lib_box.addWidget(make_divider())
        self.library_list = W.QListWidget()
        self.library_list.setItemDelegate(HighContrastListDelegate(self.library_list))
        self.library_list.setMinimumHeight(180)
        self.library_list.currentRowChanged.connect(self.on_library_row_changed)
        lib_box.addWidget(self.library_list, 1)
        library_grid = W.QGridLayout()
        library_grid.setHorizontalSpacing(8)
        library_grid.setVerticalSpacing(6)
        library_grid.setColumnStretch(0, 1)
        library_grid.setColumnStretch(1, 1)
        library_grid.setColumnStretch(2, 1)
        lib_box.addLayout(library_grid)
        self.add_grid(library_grid, 0, 0, "复制选中轨迹", self.duplicate_library_item, guarded=False)
        self.add_grid(library_grid, 0, 1, "重命名轨迹", self.rename_library_item, guarded=False)
        self.add_grid(library_grid, 0, 2, "删除轨迹", self.delete_library_item, guarded=False)
        columns.addWidget(lib_card, 2)

        self.feedback_page = W.QScrollArea()
        self.feedback_page.setWidgetResizable(True)
        self.feedback_page.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff)
        self.feedback_page.setWidget(self.feedback_tab)
        self.transfer.detail_column.addTab(self.feedback_page, "直连反馈")

        root.addWidget(make_divider())
        footer = W.QHBoxLayout()
        footer.setContentsMargins(2, 0, 2, 0)
        footer.addWidget(self.message, 1)
        root.addLayout(footer)

        self.status_signal.connect(self.message.setText)
        self.finished.connect(self.on_finished)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(70)
        self.transfer.record_source_box.currentIndexChanged.connect(self.source_changed)
        self.refresh()
        show_preview = str(self.feedback_tab.settings.value(
            "view/show_preview", False)).lower() in ("1", "true")
        self.apply_preview_visibility(show_preview)
        self.fit_operation_window()
        if self.monitor and self.monitor.saved_legacy:
            try:
                self.monitor.set_legacy_compat(True)
            except RuntimeError as exc:
                self.monitor.settings.setValue("monitor/legacy_elf_compat", False)
                self.set_notice(str(exc), WARN, "设置")

    def register_speed_spin(self, spin):
        spin.setRange(10, 100)
        spin.setValue(self.shared_speed)
        spin.setEnabled(not self._speed_locked)
        if spin not in self._speed_spins:
            self._speed_spins.append(spin)
            spin.valueChanged.connect(self.set_shared_speed)

    def unregister_speed_spin(self, spin):
        if spin in self._speed_spins:
            self._speed_spins.remove(spin)

    def set_shared_speed(self, value):
        value = max(10, min(100, int(value)))
        if value == self.shared_speed:
            return
        if self._speed_locked:
            for spin in list(self._speed_spins):
                if spin.value() != self.shared_speed:
                    spin.blockSignals(True)
                    spin.setValue(self.shared_speed)
                    spin.blockSignals(False)
            return
        self.shared_speed = value
        for spin in list(self._speed_spins):
            if spin.value() != value:
                spin.blockSignals(True)
                spin.setValue(value)
                spin.blockSignals(False)
        self.emit_log(f"轨迹执行速度已同步为 {value}%", tag="参数")

    def set_speed_locked(self, locked):
        locked = bool(locked)
        if locked == self._speed_locked:
            return
        self._speed_locked = locked
        for spin in list(self._speed_spins):
            spin.setEnabled(not locked)

    def emit_log(self, text, level=INFO, tag=""):
        if self.monitor is not None:
            self.monitor.append(text, level, tag)
        else:
            prefix = f"{'ERROR' if level == ERROR else 'WARN' if level == WARN else 'INFO'}"
            log(f"{prefix}:{tag}" if tag else prefix, text)

    def set_notice(self, text, level=INFO, tag="系统"):
        self.message.setText(text)
        self.emit_log(text, level, tag)

    def show_pose_notice(self, reason):
        self.pose_notice.setText(f"保存实物姿态不可用：{reason}" if reason else "")
        self.pose_notice.setVisible(bool(reason))

    def _close_interrupt_dialog(self):
        if self._interrupt_dialog is not None:
            dlg = self._interrupt_dialog
            self._interrupt_dialog = None
            dlg.close()
            dlg.deleteLater()

    def _auto_approve_entry(self, entry):
        ok, reason = validate_trajectory_motion(entry)
        cap = dict(entry.get("capture", {}))
        if ok:
            cap.pop("review_only", None)
            cap.pop("validation_error", None)
            cap["motion_approved"] = True
        else:
            cap["review_only"] = True
            cap["motion_approved"] = False
            cap["validation_error"] = reason
        entry["capture"] = cap
        return ok, reason

    def discard_interrupted_trace(self):
        self._close_interrupt_dialog()
        self.point_trace = None
        if self.collision_state and self.collision_state.get("branch_active"):
            orig = self.collision_state.get("original_entry")
            if orig is not None:
                self.entry = copy.deepcopy(orig)
            self.collision_state["branch_active"] = False
        self.discard_trace_button.hide()
        self.show_pose_notice("")
        count = len(self.entry.get("nodes", []))
        self.refresh()
        self.set_notice(
            f"已丢弃未保存的新段，保留 {count} 个已保存目标点。排障回到目标点附近后可继续拖动示教。",
            tag="人工示教",
        )

    def show_interrupt_dialog(self, reason):
        self._close_interrupt_dialog()
        box = W.QMessageBox(self)
        box.setWindowTitle("人工示教中断")
        box.setIcon(W.QMessageBox.Warning)
        box.setText(f"{reason}\n\n请选择保存已标记的目标点，或丢弃本次未保存段后从已有目标点续录：")
        save_btn = box.addButton("保存已有目标点", W.QMessageBox.AcceptRole)
        discard_btn = box.addButton("丢弃未保存并续录", W.QMessageBox.DestructiveRole)
        box.addButton("仅关闭提示", W.QMessageBox.RejectRole)
        box.setWindowModality(C.Qt.NonModal)

        def on_clicked(button):
            if button is save_btn:
                self.dispatch(self.finish_points)
            elif button is discard_btn:
                self.dispatch(self.discard_interrupted_trace)
            self._interrupt_dialog = None

        box.buttonClicked.connect(on_clicked)
        self._interrupt_dialog = box
        box.show()

    def report_teach_interrupt(self, reason):
        self.pose_button.setEnabled(False)
        self.discard_trace_button.show()
        self.discard_trace_button.setEnabled(True)
        self.show_pose_notice(reason)
        self.emit_log(f"人工示教中断：{reason}", ERROR, "人工示教")
        if self.isVisible():
            self.show_interrupt_dialog(reason)

    def sim_online(self):
        if self.offline:
            return False
        try:
            self.node.snapshot()
            return time.monotonic() - self.node.clock_rx < 2.0
        except RuntimeError:
            return False

    def add(self, row, label, slot, guarded=True, motion=False):
        b = W.QPushButton(label)
        b.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        b.setMinimumHeight(BTN_H)
        b.clicked.connect(lambda: self.dispatch(slot))
        row.addWidget(b, 1)
        if motion:
            self.motion_actions.append(b)
        elif guarded:
            self.actions.append(b)
        return b

    def add_grid(self, layout, row, col, label, slot, guarded=True, motion=False):
        b = W.QPushButton(label)
        b.setProperty("compact", True)
        b.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        b.setMinimumHeight(BTN_H)
        b.clicked.connect(lambda: self.dispatch(slot))
        layout.addWidget(b, row, col)
        if motion:
            self.motion_actions.append(b)
        elif guarded:
            self.actions.append(b)
        return b

    def dispatch(self, slot):
        try:
            slot()
        except (OSError, RuntimeError, InterruptedError, TimeoutError, ValueError, KeyError, TypeError) as e:
            self.set_notice(str(e), ERROR, "仿真")

    @staticmethod
    def _pgrep(pattern, exact):
        args = ["pgrep", "-x", pattern] if exact else ["pgrep", "-f", pattern]
        try:
            out = subprocess.run(args, capture_output=True, text=True, timeout=2)
            items = [p for p in out.stdout.split() if p.isdigit()]
            return items[0] if items else None
        except Exception:
            return None

    def _sys_loop(self):
        env = dict(os.environ)
        while True:
            items = []
            for name, pattern, exact in (
                ("Gazebo", "gzserver", True),
                ("RViz", "rviz2", True),
                ("MoveIt", "lib/moveit_ros_move_group", False),
            ):
                items.append((name, self._pgrep(pattern, exact), False))
            try:
                out = subprocess.run(["ros2", "control", "list_controllers"], env=env,
                                     capture_output=True, text=True, timeout=6)
                lines = [l for l in out.stdout.splitlines()
                         if "active" in l or "inactive" in l]
                active = sum(1 for l in lines if "active" in l)
                items.append(("控制器", f"{active}/{len(lines)}" if lines else "0/0", True))
            except Exception:
                items.append(("控制器", "查询失败", True))
            with self._sys_lock:
                self._sys_items = items
            time.sleep(3)

    def target_text(self):
        on = [name for key, name in (("gazebo", "Gazebo"), ("rviz", "RViz"))
              if self.targets.get(key)]
        return "仿真回放目标 · " + (" + ".join(on) if on else "无")

    def open_settings(self):
        dlg = W.QDialog(self)
        dlg.setWindowTitle("设置")
        box = W.QVBoxLayout(dlg)
        box.setSpacing(8)
        box.addWidget(W.QLabel("仿真操作目标（可多选）"))
        checks = {}
        for key, name, hint in (
            ("gazebo", "Gazebo 仿真", "走 MoveIt 规划并执行"),
            ("rviz", "RViz 显示", "跟随 Gazebo 状态显示"),
        ):
            cb = W.QCheckBox(name)
            cb.setChecked(self.targets[key])
            box.addWidget(cb)
            note = W.QLabel(hint)
            note.setObjectName("muted")
            note.setStyleSheet("margin-left:22px;")
            box.addWidget(note)
            checks[key] = cb
        box.addWidget(make_divider())
        preview_check = W.QCheckBox("显示 3D 预览（独立窗口）")
        preview_check.setChecked(self.transfer.preview_window_open())
        box.addWidget(preview_check)
        preview_note = W.QLabel("勾选后新建窗口显示 3D 模型；默认关闭，主窗口只保留操作区域。")
        preview_note.setObjectName("muted")
        preview_note.setStyleSheet("margin-left:22px;")
        box.addWidget(preview_note)
        box.addWidget(make_divider())
        form = W.QFormLayout()
        log_level_box = W.QComboBox()
        current_level = (self.monitor.log_level if self.monitor is not None
                         else int(self.feedback_tab.settings.value("monitor/log_level", INFO, type=int)))
        selected = 0
        for idx, (label, val) in enumerate(LOG_LEVEL_CHOICES):
            log_level_box.addItem(label, val)
            if val == current_level:
                selected = idx
        log_level_box.setCurrentIndex(selected)
        form.addRow("日志详细等级", log_level_box)
        record_mode_box = W.QComboBox()
        record_mode_box.addItem("跟随人工示教轨迹（默认 · 逐段平滑）", "manual")
        record_mode_box.addItem("目标点间自动移动算法（SciPy 最短角 · 防外翻）", "auto_shortest")
        record_mode_box.setCurrentIndex(1 if self.record_mode == "auto_shortest" else 0)
        form.addRow("轨迹录制/运行模式", record_mode_box)
        box.addLayout(form)
        mode_note = W.QLabel("控制保存实物姿态后的段间插值，以及右键「运行到目标点」的路径来源。自动模式使用 numpy.unwrap + SciPy BPoly 确定性最短角插值，无随机性。")
        mode_note.setObjectName("muted")
        mode_note.setWordWrap(True)
        box.addWidget(mode_note)
        initial_zero_check = W.QCheckBox("初始点检测（初始点与零点各关节差 ≤ 2°）")
        initial_zero_check.setChecked(self.check_initial_zero)
        box.addWidget(initial_zero_check)
        init_note = W.QLabel("默认开启。当机械臂不在任意目标点附近时，要求初始点与零点偏差 ≤ 2° 才允许运动；若已在任意目标点附近则跳过该校验并沿原轨迹运行。")
        init_note.setObjectName("muted")
        init_note.setWordWrap(True)
        init_note.setStyleSheet("margin-left:22px;")
        box.addWidget(init_note)
        box.addWidget(make_divider())
        legacy_check = W.QCheckBox("兼容旧版本 ELF")
        legacy_enabled = (self.monitor.legacy_compat_enabled if self.monitor is not None
                          else str(self.feedback_tab.settings.value(
                              "monitor/legacy_elf_compat", False)).lower() in ("1", "true"))
        legacy_check.setChecked(legacy_enabled)
        legacy_check.setEnabled(self.monitor is not None)
        box.addWidget(legacy_check)
        legacy_note = W.QLabel("勾选后关闭 CSPACE 直连，在轨迹记录页点「同步运动」连接旧版 UDP。不会自动推送仿真动作。")
        legacy_note.setObjectName("muted")
        legacy_note.setStyleSheet("margin-left:22px;")
        box.addWidget(legacy_note)
        buttons = W.QDialogButtonBox(W.QDialogButtonBox.Ok | W.QDialogButtonBox.Cancel)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        box.addWidget(buttons)
        if dlg.exec_() == W.QDialog.Accepted:
            for key, cb in checks.items():
                self.targets[key] = cb.isChecked()
            self.target_label.setText(self.target_text())
            self.message.setText(self.target_text())
            show_preview = preview_check.isChecked()
            self.feedback_tab.settings.setValue("view/show_preview", show_preview)
            self.apply_preview_visibility(show_preview)
            level_val = int(log_level_box.currentData())
            self.feedback_tab.settings.setValue("monitor/log_level", level_val)
            if self.monitor is not None:
                self.monitor.set_log_level(level_val)
            self.record_mode = str(record_mode_box.currentData())
            self.feedback_tab.settings.setValue("teach/record_mode", self.record_mode)
            self.check_initial_zero = initial_zero_check.isChecked()
            self.feedback_tab.settings.setValue("teach/check_initial_zero", self.check_initial_zero)
            self.emit_log(f"轨迹录制/运行模式设置为：{record_mode_box.currentText()}", tag="设置")
            self.emit_log(f"初始点检测：{'已开启' if self.check_initial_zero else '已关闭'}", tag="设置")
            self.emit_log(f"日志详细等级设置为：{log_level_box.currentText()}", tag="设置")
            if self.monitor is not None:
                try:
                    self.monitor.set_legacy_compat(legacy_check.isChecked())
                except RuntimeError as exc:
                    self.set_notice(str(exc), ERROR, "设置")
            else:
                self.feedback_tab.settings.setValue("monitor/legacy_elf_compat", legacy_check.isChecked())

    def apply_preview_visibility(self, visible):
        if visible:
            self.transfer.show_preview_window()
            self.feedback_tab.settings.setValue("view/show_preview", True)
        else:
            self.transfer.hide_preview_window()
            self.feedback_tab.settings.setValue("view/show_preview", False)

    def fit_operation_window(self):
        hint = self.transfer.operation_column.sizeHint().width()
        self.resize(max(960, hint + 40), max(640, self.height()))

    def busy(self):
        return self.worker is not None

    def require_playback_allowed(self):
        if self.point_trace or self.manual.previewing or self.entry.get('capture', {}).get('breaks'):
            raise RuntimeError("请通过「人工示教」预览当前轨迹")
        if self.transfer.playback_locked():
            raise RuntimeError("分段示教、剪辑预览或含断点期间，轨迹播放已禁用。")

    def _has_active_library(self):
        return (self.active_library_index is not None
                and 0 <= self.active_library_index < len(self.entry["library"]))

    def _library_item_from_entry(self, name):
        item = {
            "name": name,
            "samples": copy.deepcopy(self.entry["samples"]),
            "nodes": copy.deepcopy(self.entry["nodes"]),
        }
        if self.entry.get("states"):
            item["states"] = copy.deepcopy(self.entry["states"])
        return item

    def _sync_active_library(self):
        if self._has_active_library():
            item = self.entry["library"][self.active_library_index]
            item["samples"] = copy.deepcopy(self.entry["samples"])
            item["nodes"] = copy.deepcopy(self.entry["nodes"])
            if self.entry.get("states"):
                item["states"] = copy.deepcopy(self.entry["states"])
            else:
                item.pop("states", None)

    def _extract_target_states(self, section):
        states = section.get("states", [])
        nodes = section.get("nodes", [])
        samples = section.get("samples", [])
        result = []
        used = set()
        for st in states:
            row = copy.deepcopy(st)
            node_idx = next((i for i, n in enumerate(nodes)
                             if i not in used and n["name"] == st["name"]), None)
            if node_idx is not None:
                used.add(node_idx)
                row.update(delay_field(nodes[node_idx]))
            result.append(row)
        for node_idx, node in enumerate(nodes):
            if node_idx in used:
                continue
            si = node.get("sample")
            if si is not None and 0 <= si < len(samples):
                s = samples[si]
                row = {k: copy.deepcopy(v) for k, v in s.items() if k != "t_ns"}
                row["name"] = node["name"]
                row.update(delay_field(node))
                result.append(row)
        return result

    def _ensure_initial_targets(self, *, overwrite=False):
        if overwrite or not self.entry.get("initial_targets"):
            extracted = self._extract_target_states(self.entry)
            if extracted:
                self.entry["initial_targets"] = extracted

    def restore_initial_targets(self):
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束当前示教或预览")
        if self.busy() or self.recording or self.transfer.playback.active:
            raise RuntimeError("请先结束当前录制、回放或动作")
        init_targets = self.entry.get("initial_targets", [])
        if not init_targets:
            raise ValueError("当前会话没有保存初始目标点")
        self.invalidate_teach_cursor()
        self.close_teach_dialog()
        self.collision_state = None
        self.active_library_index = None
        self.entry["samples"] = []
        self.entry["nodes"] = []
        self.entry["states"] = copy.deepcopy(init_targets)
        self.dirty = True
        self.transfer.playback.index = 0
        self.transfer.invalidate_rows()
        self.refresh()
        self.set_notice(f"已从会话初始目标点恢复 {len(init_targets)} 个目标点", tag="目标点")

    def _commit_recorded_to_library(self, samples, nodes, *, states=None, prefix="录制轨迹"):
        if len(samples) < 2:
            raise ValueError("录制帧数不足 2 帧，未写入轨迹库")
        existing_names = {it["name"] for it in self.entry["library"]}
        idx = len(self.entry["library"]) + 1
        name = f"{prefix} {idx}"
        while name in existing_names:
            idx += 1
            name = f"{prefix} {idx}"
        item = {
            "name": name,
            "samples": copy.deepcopy(samples),
            "nodes": copy.deepcopy(nodes),
        }
        if states:
            item["states"] = copy.deepcopy(states)
        self.entry["library"].append(item)
        self.active_library_index = len(self.entry["library"]) - 1
        self.entry["samples"] = copy.deepcopy(samples)
        self.entry["nodes"] = copy.deepcopy(nodes)
        if states is not None:
            self.entry["states"] = copy.deepcopy(states)
        if self.source == "real":
            self._auto_approve_entry(self.entry)
        self.dirty = True
        self.transfer.playback.index = 0
        self.transfer.invalidate_rows()
        self.refresh()
        return name

    def _start_record_progress(self, steps):
        self._record_progress_steps = [
            {
                "name": str(s["name"]),
                "q_deg": s.get("q_deg"),
                "status": "done" if i == 0 else ("active" if i == 1 else "pending"),
            }
            for i, s in enumerate(steps)
        ]
        self.record_progress_close.hide()
        self.record_progress_status.setText("正在按目标点顺序录制…")
        self.record_progress_panel.show()
        self._refresh_record_progress()

    def _refresh_record_progress(self):
        self.record_progress_list.clear()
        style_map = {
            "pending": ("○", "等待中", "#5f6368", None),
            "active": ("▶", "录制中…", "#0b57d0", "#e8f0fe"),
            "done": ("✓", "已完成", "#137333", "#e6f4ea"),
            "failed": ("×", "已中断", "#c5221f", "#fce8e6"),
        }
        for step in self._record_progress_steps:
            sym, label, fg, bg = style_map.get(step["status"], style_map["pending"])
            item = W.QListWidgetItem(f"{sym} {step['name']} · {label}")
            item.setForeground(G.QBrush(G.QColor(fg)))
            if bg:
                item.setBackground(G.QBrush(G.QColor(bg)))
            if step["status"] == "active":
                f = item.font()
                f.setBold(True)
                item.setFont(f)
            self.record_progress_list.addItem(item)

    def _advance_record_progress(self, target):
        if not self._record_progress_steps:
            return
        idx = None
        if isinstance(target, int):
            if 0 <= target < len(self._record_progress_steps):
                idx = target
        else:
            for i, step in enumerate(self._record_progress_steps):
                if step["status"] != "done" and step["name"] == target:
                    idx = i
                    break
        if idx is None:
            return
        for i in range(idx + 1):
            self._record_progress_steps[i]["status"] = "done"
        if idx + 1 < len(self._record_progress_steps):
            if self._record_progress_steps[idx + 1]["status"] == "pending":
                self._record_progress_steps[idx + 1]["status"] = "active"
        self._refresh_record_progress()

    def _finish_record_progress(self, ok, summary):
        if not self._record_progress_steps:
            return
        if ok:
            for step in self._record_progress_steps:
                step["status"] = "done"
        else:
            marked = False
            for step in self._record_progress_steps:
                if step["status"] == "active":
                    step["status"] = "failed"
                    marked = True
                    break
            if not marked:
                for step in self._record_progress_steps:
                    if step["status"] == "pending":
                        step["status"] = "failed"
                        break
        self.record_progress_status.setText(summary)
        self.record_progress_close.show()
        self._refresh_record_progress()

    def _selected_library_row(self):
        row = self.library_list.currentRow()
        if row < 0 and self._has_active_library():
            row = self.active_library_index
        if not 0 <= row < len(self.entry["library"]):
            raise ValueError("请先在轨迹库里选中一条。")
        return row

    @property
    def session_dir(self):
        return DEFAULT_DIR / SOURCE_DIRECTORIES[self.source]

    def source_changed(self):
        box = self.transfer.record_source_box
        try:
            self.switch_source(box.currentData())
        except (ValueError, RuntimeError) as exc:
            self.set_notice(str(exc), WARN)
            with C.QSignalBlocker(box):
                box.setCurrentIndex(box.findData(self.source))

    def switch_source(self, source):
        if source == self.source:
            return
        if self.point_trace or self.manual.previewing or self.recording or self.busy() or self.transfer.playback.active:
            raise RuntimeError("结束录制、回放或仿真动作后再切换来源")
        if self.monitor and (self.monitor.active or self.monitor.waiting):
            raise RuntimeError("请先等待直连动作完成")
        self.close_teach_dialog()
        self.drafts[self.source] = (self.entry, self.path, self.dirty,
                                    self.active_library_index, self.transfer.playback.index)
        self.source = source
        (self.entry, self.path, self.dirty, self.active_library_index,
         self.transfer.playback.index) = self.drafts.pop(source, (draft(source), None, False, None, 0))
        self.current_sample = None
        self.collision_state = None
        self.transfer.live = self.transfer.mirror_active or not self.entry["samples"]
        self.transfer.invalidate_rows()
        box = self.transfer.record_source_box
        with C.QSignalBlocker(box):
            box.setCurrentIndex(box.findData(source))
        self.refresh()

    def close_teach_dialog(self):
        if self.monitor and self.monitor.teach_dialog:
            self.monitor.teach_dialog.close()

    def require_source(self, source):
        if self.source != source or self.transfer.record_source_box.currentData() != source:
            raise ValueError(f"请先切换至「录制{SOURCES[source]}轨迹」")
        if source == "simulation" and self.transfer.mirror_active:
            raise ValueError("请先停止实物镜像，避免将镜像姿态存为仿真示教")

    def begin_recording(self, source):
        self.require_source(source)
        if self.point_trace or self.manual.previewing or self.recording or self.busy() or self.transfer.playback.active:
            raise RuntimeError("请先结束录制或回放")
        if self.dirty and not self.may_discard():
            return False
        if source == "simulation":
            self.start_ns, sample = self.node.sample()
        self.invalidate_teach_cursor()
        self.close_teach_dialog()
        keep_library = copy.deepcopy(self.entry.get("library", []))
        keep_init = copy.deepcopy(self.entry.get("initial_targets", []))
        keep_states = copy.deepcopy(self.entry.get("states", []))
        if self.entry.get("capture"):
            self.entry = draft(source)
            self.entry["library"] = keep_library
            self.entry["states"] = keep_states
            if keep_init:
                self.entry["initial_targets"] = keep_init
        self.active_library_index = None
        self.entry["samples"] = [{"t_ns": 0, **sample}] if source == "simulation" else []
        self.entry["nodes"] = []
        self.recording = True
        self.recording_source = source
        self.transfer.live = True
        self.transfer.playback.index = 0
        self.transfer.invalidate_rows()
        return True

    def target_items(self):
        nodes = self.entry["nodes"]
        states = self.entry["states"]
        used = set()
        items = []
        for state_index, state in enumerate(states):
            node_index = next((i for i, node in enumerate(nodes)
                               if i not in used and node["name"] == state["name"]), None)
            if node_index is not None:
                used.add(node_index)
            items.append({"name": state["name"], "state": state_index, "node": node_index,
                          "sample": nodes[node_index]["sample"] if node_index is not None else None})
        for node_index, node in enumerate(nodes):
            if node_index not in used:
                items.append({"name": node["name"], "state": None, "node": node_index,
                              "sample": node["sample"]})
        return items

    def refresh(self):
        self.manual_button.setVisible(self.source == "real")
        self.finish_points_button.setVisible(self.point_trace is not None)
        if self.collision_state and self.collision_state.get("branch_active"):
            self.finish_points_button.setText("合并分支并保存")
        else:
            self.finish_points_button.setText("结束示教并保存" if self.path else "结束示教并命名")
        self.pose_button.setText("保存实物姿态" if self.source == "real" else "保存仿真姿态")
        if hasattr(self, "transfer_traj_button"):
            if self.source == "real":
                self.transfer_traj_button.setText("移送轨迹到仿真")
                self.transfer_traj_button.setToolTip("选择轨迹库中的实物轨迹，转换并移送至「录制仿真轨迹」进行算法实验（不影响实物）")
                self.transfer_traj_button.setVisible(bool(self.transfer.mirror_active))
            else:
                self.transfer_traj_button.setText("移送轨迹到实物")
                self.transfer_traj_button.setToolTip("将仿真中优化完成的轨迹转换并校验后移送至「录制实物轨迹」，以 CSP 模式在实机运行")
                self.transfer_traj_button.setVisible(True)
        self.save_plan_button.setVisible(self.source == "simulation")
        self.connection.setVisible(self.source == "simulation")
        self.target_label.setVisible(self.source == "simulation")
        self.pose_button.setToolTip("首次保存起点，拖动后再次保存目标点并立即按设置模式插值。「人工示教」可打开 PR 风格剪辑。" if self.source == "real"
                                    else "保存 Gazebo 当前姿态和对应的仿真规划")
        if hasattr(self, "target_heading"):
            if self._has_active_library():
                name = self.entry["library"][self.active_library_index]["name"]
                self.target_heading.setText(f"目标点 · {name}")
            else:
                self.target_heading.setText("目标点 · 新建轨迹")
        samples = self.entry["samples"]
        self.target_list.clear()
        cs = self.collision_state
        items = self.target_items()
        anchor_idx = cs["anchor_node_idx"] if cs else None
        branch_active = bool(cs and cs.get("branch_active"))
        for row_idx, target in enumerate(items):
            if target["sample"] is not None and target["sample"] < len(samples):
                sample = samples[target["sample"]]
                base_text = f'{target["name"]} · #{target["sample"]} · {sample["t_ns"]/1e9:.2f} s'
            else:
                base_text = f'{target["name"]} · 姿态'
            base_text += delay_text(self.target_data(target))
            role = "normal"
            if cs is not None:
                if row_idx == anchor_idx:
                    role = "anchor"
                    display_text = f"{base_text}  [碰撞前正常点 · 分支起点]"
                elif row_idx > anchor_idx:
                    if branch_active:
                        role = "branch"
                        is_last = row_idx == len(items) - 1
                        prefix = "└─ ⎇ " if is_last else "├─ ⎇ "
                        display_text = f"{prefix}{base_text}  [新分支]"
                    else:
                        role = "blocked"
                        display_text = f"    ╲ × {base_text}  [受阻目标点]"
                else:
                    display_text = base_text
            else:
                display_text = base_text
            item = W.QListWidgetItem(display_text)
            item.setData(C.Qt.UserRole, dict(target, _role=role))
            self.target_list.addItem(item)
        if cs is not None and branch_active:
            orig_samples = cs["original_entry"].get("samples", [])
            for bn in cs.get("blocked_nodes", []):
                si = bn.get("sample")
                if si is not None and 0 <= si < len(orig_samples):
                    t_s = orig_samples[si]["t_ns"] / 1e9
                    txt = f"    ╲ × {bn['name']} · #{si} · {t_s:.2f} s  [原受阻点 · 保存将合并替换]"
                else:
                    txt = f"    ╲ × {bn['name']}  [原受阻点 · 保存将合并替换]"
                b_item = W.QListWidgetItem(txt)
                b_item.setFlags(C.Qt.ItemIsEnabled)
                b_item.setData(C.Qt.UserRole, {
                    "blocked_preview": True,
                    "_role": "blocked_preview",
                    "name": bn["name"],
                    "sample": None,
                    "state": None,
                    "node": None,
                })
                self.target_list.addItem(b_item)

        if samples:
            span = (samples[-1]["t_ns"] - samples[0]["t_ns"]) / 1e9
            self.sample_text.setText(f"已录制 {len(samples)} 点 · {span:.2f} s")
        else:
            self.sample_text.setText("暂无采样点")
        if hasattr(self, "library_list"):
            self.library_list.blockSignals(True)
            self.library_list.clear()
            for idx, item in enumerate(self.entry["library"]):
                seconds = item["samples"][-1]["t_ns"] / 1e9 if item["samples"] else 0.
                n_targets = len({n["name"] for n in item.get("nodes", [])}
                                | {s["name"] for s in item.get("states", [])})
                prefix = "● " if idx == self.active_library_index else ""
                self.library_list.addItem(
                    f'{prefix}{item["name"]} · {n_targets} 目标点 · {len(item["samples"])} 帧 · {seconds:.1f} s')
            self.library_list.setCurrentRow(
                self.active_library_index if self._has_active_library() else -1)
            self.library_list.blockSignals(False)
        self.file_label.setText(SOURCES[self.source] + " · " + (str(self.path) if self.path else "未保存的会话") + (" *" if self.dirty else ""))
        self._update_nearby_highlights(force=True)
        if hasattr(self, "transfer"):
            self.transfer.refresh()

    def tick(self):
        with self._sys_lock:
            items = list(self._sys_items)
        if items:
            digest = tuple(items)
            if digest != self._sys_digest:
                self._sys_digest = digest
                online = sum(1 for _, pid, _ in items if pid)
                total = len(items)
                mark = "●" if online == total else "×"
                self.sys_btn.setText(f"状态 {mark} {online}/{total}")
                self.sys_menu.clear()
                for name, pid, is_ctrl in items:
                    text = f"{name}   {pid}" if is_ctrl else f'{name}   {"● " + pid if pid else "× 未运行"}'
                    act = self.sys_menu.addAction(text)
                    act.setEnabled(False)
        try:
            stamp, _ = self.node.snapshot()
            connected = time.monotonic() - self.node.clock_rx < 2
            self.connection.setText("Gazebo 关节反馈在线" if connected else "Gazebo 时钟未更新")
            if self.recording and self.recording_source == "simulation":
                t = stamp - self.start_ns
                samples = self.entry["samples"]
                if not connected or t < samples[-1]["t_ns"]:
                    self.end_record()
                    self.set_notice("仿真时钟停止或重置，录制已结束。", WARN, "仿真")
                elif t - samples[-1]["t_ns"] >= 90_000_000:
                    sample_ns, sample = self.node.sample()
                    if sample_ns < stamp:
                        self.end_record()
                        self.set_notice("仿真时钟重置，录制已结束。", WARN, "仿真")
                        return
                    samples.append({"t_ns": sample_ns - self.start_ns, **sample})
                    if len(samples) >= MAX_SAMPLES:
                        self.end_record()
                        self.set_notice("录制达到 6000 点，请保存后开始新一段。", WARN, "仿真")
        except RuntimeError:
            self.connection.setText("等待完整关节反馈…")
            if self.recording and self.recording_source == "simulation":
                self.end_record()
                self.set_notice("关节反馈中断，已保留收到的轨迹。", WARN, "仿真")
        samples = self.entry["samples"]
        span = samples[-1]["t_ns"] / 1e9 if samples else 0
        label = ("实物录制中" if self.recording_source == "real" else "正在录制") if self.recording else "轨迹"
        self.record_text.setText(f'{label} · {len(samples)} 个样本 · {span:.2f} s')
        self.sample_text.setText(f'已录制 {len(samples)} 点 · {span:.2f} s' if samples else "暂无采样点")
        for b in self.actions:
            b.setEnabled(not self.busy() and not self.recording)
        for b in self.motion_actions:
            b.setEnabled(not self.busy())
        for b in self.sim_locked_buttons:
            b.setEnabled(not self.busy() and not self.recording and not self.transfer.playback_locked())
        pose_reason = ""
        if self.point_trace:
            trace = self.point_trace
            try:
                trace.check()
            except ValueError:
                pass
            pose_reason = trace.error
            phase = "示教中断" if pose_reason else ("运动采集中" if trace.moving else "等待运动")
            self.record_text.setText(f"{phase} · 已标记 {len(self.entry['nodes'])} 点 · 待确认 {len(trace.tail)} 帧")
            for button in self.actions + self.motion_actions:
                button.setEnabled(button in (self.pose_button, self.manual_button, self.finish_points_button,
                                             self.discard_trace_button, self.save_file_button, self.save_as_button))
            self.pose_button.setEnabled(not trace.error)
            self.discard_trace_button.setVisible(bool(trace.error))
            self.discard_trace_button.setEnabled(bool(trace.error))
        else:
            self.discard_trace_button.hide()
        if (self.source == "real" and self.monitor and not self.monitor.legacy_compat_enabled
                and self.point_trace is None and len(self.entry.get("nodes", [])) >= 2):
            tf = self.monitor.telemetry
            ver_hi = (tf.version >> 16) if tf is not None else 0
            if tf is not None and tf.valid and tf.mode == 4 and ver_hi in CONTACT_VERSIONS:
                axis_id = tf.version & 15
                ev = (tf.sid, tf.ident, tf.tick, ver_hi, axis_id)
                if ev != self._last_contact_event:
                    self._last_contact_event = ev
                    cur_s = self._nearest_sample_index(np.asarray(tf.q, dtype=float))
                    nodes = self.entry["nodes"]
                    k = 0
                    for idx, n in enumerate(nodes):
                        if n["sample"] <= cur_s:
                            k = idx
                    k = max(0, min(k, len(nodes) - 2))
                    if ver_hi == CO_BOTH:
                        arm_label = "双臂"
                    elif 1 <= axis_id <= 6:
                        arm_label = f"左臂 {NAMES[axis_id - 1]}"
                    elif 7 <= axis_id <= 12:
                        arm_label = f"右臂 {NAMES[axis_id - 1]}"
                    else:
                        arm_label = "未知轴"
                    self.mark_collision_at_node(k, f"柔顺控制阻挡（{arm_label}，0x{ver_hi:04x}）")
        if hasattr(self, "pt_status_label"):
            if self.direct and self.monitor and not self.monitor.legacy_compat_enabled:
                pt_mask, pt_label = self.monitor.is_pt_mask()
                if pt_mask == PT_ALL:
                    self.pt_status_label.setText("PT 状态：双臂 PT（可协作拖动重教）")
                    self.expand_pt_button.hide()
                elif pt_mask in (PT_LEFT, PT_RIGHT):
                    self.pt_status_label.setText(f"PT 状态：{pt_label}（另一臂保持静止，可一键切入双臂 PT）")
                    self.expand_pt_button.show()
                    self.expand_pt_button.setEnabled(not self.monitor.is_motion_locked())
                else:
                    self.pt_status_label.setText("PT 状态：未激活")
                    self.expand_pt_button.hide()
                self.pt_status_row.setVisible(self.source == "real")
            else:
                self.pt_status_row.hide()
        if self._real_record_buffer is not None and self.monitor and not self.monitor.legacy_compat_enabled:
            tf = self.monitor.telemetry
            if tf is not None and tf.valid and time.monotonic() - self.monitor.last_ros <= FEEDBACK_TIMEOUT_S:
                buf = self._real_record_buffer
                t_abs = tf.serial * STEP_NS
                if buf["start_ns"] is None:
                    buf["start_ns"] = t_abs
                    row0 = dict(t_ns=0, **measurement(tf))
                    buf["samples"].append(row0)
                else:
                    t_rel = t_abs - buf["start_ns"]
                    if t_rel > buf["samples"][-1]["t_ns"] and (t_rel - buf["samples"][-1]["t_ns"]) >= 100_000_000:
                        buf["samples"].append(dict(t_ns=int(t_rel), **measurement(tf)))
                next_i = buf["next_step"]
                if next_i < len(buf["steps"]):
                    goal_deg = buf["steps"][next_i].get("q_deg")
                    if goal_deg is not None and float(np.max(np.abs(np.asarray(tf.q, dtype=float) - goal_deg))) <= NEAR_WAYPOINT_DEG:
                        buf["next_step"] = next_i + 1
                        self._advance_record_progress(next_i)
        self.manual.tick()
        if self.manual.previewing:
            for button in self.actions + self.motion_actions:
                button.setEnabled(False)
            pose_reason = pose_reason or "请先关闭人工示教预览窗口。"
        if self.source == "real" and self.offline:
            self.pose_button.setEnabled(False)
            pose_reason = pose_reason or "离线模式，未接收实物反馈。"
        if self.source == "real" and not self.pose_button.isEnabled():
            self.show_pose_notice(pose_reason or "请先等当前动作完成或结束连续录制。")
        else:
            self.show_pose_notice("")
        nearby = self._update_nearby_highlights()
        show_resume = self.source == "real" and self.point_trace is None
        self.resume_drag_button.setVisible(show_resume)
        self.resume_drag_button.setEnabled(
            show_resume and bool(nearby) and not self.manual.previewing and not self.busy()
            and not self.recording and not self.transfer.playback.active and not self.repair
        )
        self.library_list.setEnabled(not self.point_trace and not self.manual.previewing)
        seq_allowed = (not self.point_trace and not self.manual.previewing
                       and not self.busy() and not self.recording and not self.transfer.playback_locked())
        if self.source == "real":
            mon_busy = bool(self.monitor and self.monitor.is_motion_locked())
            self.execute_states_button.setEnabled(seq_allowed and not mon_busy)
            self.reverse_button.setEnabled(seq_allowed and not mon_busy)
            self.record_check.setEnabled(seq_allowed and not mon_busy)
            self.transfer_traj_button.setVisible(bool(self.transfer.mirror_active))
            self.transfer_traj_button.setEnabled(seq_allowed and not mon_busy)
        else:
            self.execute_states_button.setEnabled(seq_allowed)
            self.reverse_button.setEnabled(seq_allowed)
            self.record_check.setEnabled(seq_allowed)
            self.transfer_traj_button.setVisible(True)
            self.transfer_traj_button.setEnabled(seq_allowed)
        link_ok = self.feedback_tab.link_state()[0]
        if self.transfer.mirror_active and not link_ok:
            self.transfer.mirror_active = False
            self.transfer.refresh()
            self.set_notice("直连反馈已断开，实物 → 仿真实时镜像已停止。", WARN, "仿真")
        if self.monitor is None:
            self.set_speed_locked(self.busy())

    def changed(self):
        self.dirty = True
        self.refresh()

    def name(self, title, suggested):
        name, ok = W.QInputDialog.getText(self, title, "名称", text=suggested)
        return name.strip() if ok else ""

    def selected_target(self):
        item = self.target_list.currentItem()
        if item is None:
            raise ValueError("请先在目标点列表里选中一项。")
        data = item.data(C.Qt.UserRole)
        if not data or data.get("blocked_preview"):
            raise ValueError("原受阻节点仅为参考显示，请选中有效目标点。")
        return data

    def show_feedback(self):
        self.transfer.detail_column.setCurrentWidget(self.feedback_page)

    def _current_real_sample_index(self):
        samples = self.entry.get("samples", [])
        if not samples:
            return None
        live = self.live_real_angles_deg()
        if live is None:
            return None
        best_idx, best_err = None, NEAR_WAYPOINT_DEG
        for i, s in enumerate(samples):
            goal = np.rad2deg([s["q"][j] for j in NAMES])
            err = float(np.max(np.abs(live - goal)))
            if err <= best_err:
                best_err, best_idx = err, i
        node_idx, node_err = None, NEAR_WAYPOINT_DEG
        for row in sorted(self.nearby_target_rows()):
            target = self.target_list.item(row).data(C.Qt.UserRole)
            if target and target["sample"] is not None and 0 <= target["sample"] < len(samples):
                goal = np.rad2deg([samples[target["sample"]]["q"][j] for j in NAMES])
                err = float(np.max(np.abs(live - goal)))
                if err < node_err:
                    node_err, node_idx = err, target["sample"]
        if node_idx is not None and (best_idx is None or node_err <= best_err or (node_err <= FW_ALIGN_DEG and best_err > FW_ALIGN_DEG)):
            return node_idx
        return best_idx

    def run_target(self, index=None):
        self.require_playback_allowed()
        target = self.selected_target() if index is None else self.target_items()[index]
        if self.source == "real":
            if self.monitor is None or self.monitor.legacy_compat_enabled:
                raise RuntimeError("实物目标点运行需要 ROS 直连")
            if review_only(self.entry):
                raise ValueError(review_block_reason(self.entry))
            if self.monitor.is_motion_locked():
                raise RuntimeError("当前正在运动，请等待停稳")
            self.monitor.require_ros()
            f = self.monitor.telemetry
            if f is None or not f.valid or f.fault or f.mode != 2:
                raise RuntimeError("请先确认机械臂处于保持态且无故障")
            samples = self.entry.get("samples", [])
            speed_ratio = self.shared_speed / 100.0
            label = f"目标点「{target['name']}」"
            if target["sample"] is not None and 0 <= target["sample"] < len(samples):
                target_idx = target["sample"]
                start_idx = self._current_real_sample_index()
                if start_idx == target_idx:
                    raise ValueError(f"机械臂已在目标点「{target['name']}」附近")
                if start_idx is not None:
                    q_live = self.monitor.fresh()
                    if self.record_mode == "auto_shortest":
                        rows = build_auto_path_between(samples, self.entry.get("nodes", []),
                                                       start_idx, target_idx)
                        s0, s1 = 0, len(rows) - 1
                        run_label = label + "（最短角自动）"
                    else:
                        rows = samples
                        s0, s1 = start_idx, target_idx
                        run_label = label + "（人工轨迹）"
                    q_start = np.rad2deg([rows[s0]["q"][j] for j in NAMES])
                    if float(np.max(np.abs(q_live - q_start))) > FW_ALIGN_DEG:
                        def _after_align(ok, msg):
                            if not ok:
                                self.set_notice(f"微调对准起点失败：{msg}", ERROR, "运行")
                                return
                            C.QTimer.singleShot(STAGE_SETTLE_DELAY_MS, lambda: self.dispatch(
                                lambda: self.monitor.send_trajectory_slice(
                                    rows, s0, s1, speed_ratio, run_label, compliant=True)))
                        self.set_notice("当前距轨迹起点 >0.18°，先微调对准后再沿轨迹运行…", tag="运行")
                        self.monitor.send_goal(q_start, label="微调对准轨迹起点", on_done=_after_align,
                                               compliant=True)
                        return
                    self.monitor.send_trajectory_slice(rows, s0, s1, speed_ratio, run_label, compliant=True)
                    return
                if self.check_initial_zero and target_idx == 0:
                    q_init = np.rad2deg([samples[0]["q"][j] for j in NAMES])
                    init_err = float(np.max(np.abs(q_init)))
                    if init_err > 2.0:
                        raise ValueError(
                            f"初始点检测未通过：初始点与零点最大偏差 {init_err:.2f}°（要求 ≤ 2°），"
                            "且当前不在轨迹/目标点附近。请先使用 PP/CSP 位置模式或 PT 拖动模式自行返回初始点。"
                        )
                elif self.check_initial_zero:
                    raise ValueError(
                        "当前位置不在任意目标点或轨迹上，请先使用 PP/CSP 位置模式或 PT 拖动模式自行返回初始点。"
                    )
            pose = self.target_pose(target)
            if pose is None:
                raise ValueError("目标点没有可运行的轨迹或姿态。")
            deg = np.rad2deg([pose[j] for j in NAMES])
            self.monitor.send_goal(deg, label=label, compliant=True)
            return
        if target["sample"] is not None:
            self.goto_sample(target["sample"])
        elif target["state"] is not None:
            state = self.entry["states"][target["state"]]
            path = _clean_path(state.get("path"))
            if path is None:
                raise RuntimeError("该姿态点没有保存的 RViz 轨迹，不能用运行时规划代替。")
            _, current = self.node.snapshot()
            names = path["joint_names"]
            first = dict(zip(names, path["points"][0]["q"]))
            if any(abs(current[name] - first[name]) > .05 for name in names):
                raise RuntimeError("当前仿真姿态不是该轨迹的起点；请先用 RViz 手动到位。")
            self.emit_log(f"仿真运行姿态「{target['name']}」", tag="仿真")
            self.run(lambda status: self.node.execute_saved_path(path, self.stop_flag, status),
                     allow_during_record=True)
        else:
            raise ValueError("目标点没有可运行的轨迹或姿态。")

    def _nearest_sample_index(self, live_deg):
        samples = self.entry.get("samples", [])
        if not samples:
            return 0
        best_idx, best_err = 0, float("inf")
        for i, s in enumerate(samples):
            goal = np.rad2deg([s["q"][j] for j in NAMES])
            err = float(np.max(np.abs(live_deg - goal)))
            if err < best_err:
                best_err, best_idx = err, i
        return best_idx

    def live_real_angles_deg(self, *, require_hold=False):
        if self.offline or self.monitor is None:
            return None
        if not self.monitor.legacy_compat_enabled:
            f = self.monitor.telemetry
            if f is None or not f.valid:
                return None
            if time.monotonic() - self.monitor.last_ros > FEEDBACK_TIMEOUT_S:
                return None
            if require_hold and (f.fault or f.mode != 2):
                return None
            return np.asarray(f.q, dtype=float)
        latest = self.transfer.latest_real
        if not latest or self.transfer.last_real is None:
            return None
        if abs(time.monotonic_ns() - self.transfer.last_real) > POSE_MAX_AGE * 1e9:
            return None
        pose = latest[0]
        return np.rad2deg([pose[j] for j in NAMES])

    def target_pose(self, target):
        samples = self.entry.get("samples", [])
        states = self.entry.get("states", [])
        if target["sample"] is not None and 0 <= target["sample"] < len(samples):
            return samples[target["sample"]]["q"]
        if target["state"] is not None and 0 <= target["state"] < len(states):
            return states[target["state"]]["q"]
        return None

    def nearby_target_rows(self):
        live = self.live_real_angles_deg()
        if live is None:
            return set()
        rows = set()
        for row in range(self.target_list.count()):
            target = self.target_list.item(row).data(C.Qt.UserRole)
            if not target or target.get("blocked_preview"):
                continue
            q = self.target_pose(target)
            if q is None:
                continue
            goal = np.rad2deg([q[j] for j in NAMES])
            if np.max(np.abs(live - goal)) <= NEAR_WAYPOINT_DEG:
                rows.add(row)
        return rows

    def _update_nearby_highlights(self, force=False):
        nearby = self.nearby_target_rows()
        if force or nearby != self._highlighted_rows:
            for row in range(self.target_list.count()):
                item = self.target_list.item(row)
                data = item.data(C.Qt.UserRole) or {}
                role = data.get("_role", "normal")
                match = row in nearby
                if role == "anchor":
                    item.setForeground(G.QBrush(G.QColor(YELLOW_FG)))
                    item.setBackground(G.QBrush(G.QColor(YELLOW_BG)))
                    item.setIcon(self._yellow_icon)
                elif role in ("blocked", "blocked_preview"):
                    item.setForeground(G.QBrush(G.QColor(RED_FG)))
                    item.setBackground(G.QBrush(G.QColor(RED_BG)))
                    item.setIcon(self._red_icon)
                elif role == "branch":
                    if match:
                        item.setForeground(G.QBrush(G.QColor(ARRIVED_GREEN)))
                        item.setBackground(G.QBrush(G.QColor(ARRIVED_BG)))
                        item.setIcon(self._arrived_icon)
                    else:
                        item.setForeground(G.QBrush(G.QColor(BRANCH_FG)))
                        item.setBackground(G.QBrush(G.QColor(BRANCH_BG)))
                        item.setIcon(self._branch_icon)
                else:
                    if match:
                        item.setForeground(G.QBrush(G.QColor(ARRIVED_GREEN)))
                        item.setBackground(G.QBrush(G.QColor(ARRIVED_BG)))
                        item.setIcon(self._arrived_icon)
                    else:
                        item.setForeground(G.QBrush())
                        item.setBackground(G.QBrush())
                        item.setIcon(G.QIcon())
            self._highlighted_rows = set(nearby)
        self._nearby_rows = set(nearby)
        return nearby

    def selected_target_rows(self):
        rows = []
        for item in self.target_list.selectedItems():
            data = item.data(C.Qt.UserRole) or {}
            if not data.get("blocked_preview"):
                rows.append(self.target_list.row(item))
        rows = sorted(set(rows))
        if not rows and self.target_list.currentRow() >= 0:
            cur_data = self.target_list.item(self.target_list.currentRow()).data(C.Qt.UserRole) or {}
            if not cur_data.get("blocked_preview"):
                rows = [self.target_list.currentRow()]
        return rows

    def delete_targets(self, rows=None):
        if rows is None:
            rows = self.selected_target_rows()
        if not rows:
            raise ValueError("请先在目标点列表里选中一项。")
        items = self.target_items()
        targets = [items[r] for r in sorted(set(rows)) if 0 <= r < len(items)]
        if not targets:
            raise ValueError("选中的目标点无效。")
        self.invalidate_teach_cursor()
        node_indices = sorted({t["node"] for t in targets if t["node"] is not None}, reverse=True)
        state_indices = sorted({t["state"] for t in targets if t["state"] is not None}, reverse=True)
        for idx in node_indices:
            del self.entry["nodes"][idx]
        for idx in state_indices:
            del self.entry["states"][idx]
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        names = "、".join(t["name"] for t in targets)
        self.emit_log(f"已删除目标点「{names}」（共 {len(targets)} 个）", tag=SOURCES[self.source])
        self.changed()

    def delete_target(self):
        self.delete_targets()

    def set_delay_batch(self, rows):
        if self.manual.previewing:
            raise RuntimeError("请先关闭人工示教")
        if self.busy() or self.recording or self.transfer.playback.active or (self.monitor and self.monitor.is_motion_locked()):
            raise RuntimeError("请在回放或录制结束后设置延时")
        items = self.target_items()
        targets = [items[r] for r in sorted(set(rows)) if 0 <= r < len(items)]
        if not targets:
            raise ValueError("请先选中目标点")
        seconds, ok = W.QInputDialog.getDouble(
            self, "批量设置到点延时", f"选中 {len(targets)} 个目标点 · 停留秒数（0 取消）",
            0., 0., 2147483., 3)
        if not ok:
            return
        self.close_teach_dialog()
        for target in targets:
            if target["state"] is not None:
                self.entry["states"][target["state"]]["dwell_s"] = seconds
            if target["node"] is not None:
                self.entry["nodes"][target["node"]]["dwell_s"] = seconds
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.changed()
        self.set_notice(f"已批量设置 {len(targets)} 个目标点停留 {seconds:g} s，保存文件后生效于下次打开")

    def copy_targets_to_return_path(self, rows=None):
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束当前示教或预览")
        if self.busy() or self.recording or self.transfer.playback.active or (self.monitor and self.monitor.is_motion_locked()):
            raise RuntimeError("请先结束录制、回放或运动")
        if rows is None:
            rows = self.selected_target_rows()
        items = self.target_items()
        targets = [items[r] for r in sorted(set(rows)) if 0 <= r < len(items)]
        if any(t["node"] is None for t in targets):
            raise ValueError("批量复制到回放路径仅适用于轨迹节点")
        node_indices = [t["node"] for t in targets]
        updated, added_names = append_return_path(self.entry, node_indices)
        validate_session(updated)
        self.invalidate_teach_cursor()
        self.close_teach_dialog()
        self.entry = updated
        self._sync_active_library()
        self.dirty = True
        self.transfer.invalidate_rows()
        self.refresh()
        self.set_notice(
            f"已生成返回路径（追加 {' → '.join(added_names)}，末点已合并，返回点默认停留 0 s），保存后生效",
            tag="轨迹",
        )

    def resume_drag_from_target(self, row=None):
        self.require_source("real")
        if self.point_trace:
            raise RuntimeError("当前已在分段示教中，请先保存或丢弃中断段")
        if self.manual.previewing or self.busy() or self.recording or self.transfer.playback.active or self.repair:
            raise RuntimeError("请先结束录制、回放或关闭轨迹修正窗口")
        if self.monitor and (self.monitor.active or self.monitor.waiting):
            raise RuntimeError("请先结束直连动作或到点延时")
        nearby = self.nearby_target_rows()
        if not nearby:
            raise ValueError(f"当前未停在任何已保存目标点附近（12 轴偏差须 ≤{NEAR_WAYPOINT_DEG:g}°）")
        if row is None:
            selected = [r for r in self.selected_target_rows() if r in nearby]
            row = selected[-1] if selected else max(nearby)
        if row not in nearby:
            raise ValueError(f"当前姿态不在所选目标点附近（12 轴偏差须 ≤{NEAR_WAYPOINT_DEG:g}°）")
        items = self.target_items()
        target = items[row]
        legacy = self.monitor and self.monitor.legacy_compat_enabled
        if legacy:
            self.monitor.legacy_point()
        else:
            before = self.real_teach.waypoint()

        overwritten = []
        if target["sample"] is not None:
            sample_idx = target["sample"]
            overwritten = [n["name"] for n in self.entry["nodes"] if n["sample"] > sample_idx]
            has_tail_samples = sample_idx < len(self.entry["samples"]) - 1
        else:
            sample_idx = None
            overwritten = [t["name"] for i, t in enumerate(items) if i > row]
            has_tail_samples = bool(self.entry["samples"])

        if overwritten or has_tail_samples:
            detail = f"将覆盖「{target['name']}」之后的 {len(overwritten)} 个目标点（{'、'.join(overwritten) if overwritten else '后续轨迹段'}）。"
            if W.QMessageBox.question(
                    self, "从当前点拖动示教",
                    f"{detail}\n确定从「{target['name']}」开始续录并覆盖后续内容？",
                    W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
                return
        self.require_source("real")
        if row not in self.nearby_target_rows():
            raise ValueError(f"机械臂已偏离目标点附近（>{NEAR_WAYPOINT_DEG:g}°），请重新对点")
        if legacy:
            self.monitor.legacy_point()
            source, stamp = "legacy_udp", self.transfer.last_real
        else:
            now = self.real_teach.waypoint()
            if (before.sid, before.ident) != (now.sid, now.ident):
                raise ValueError("控制会话已变更，请重新操作")
            source, stamp = now.sid, now.serial * STEP_NS

        self.close_teach_dialog()
        self.invalidate_teach_cursor()
        self.active_library_index = None
        if sample_idx is not None:
            samples = [dict(s) for s in self.entry["samples"][:sample_idx + 1]]
            nodes = [dict(n) for n in self.entry["nodes"] if n["sample"] <= sample_idx]
            if not any(n["sample"] == sample_idx for n in nodes):
                nodes.append(dict(name=target["name"], sample=sample_idx))
            capture = dict(self.entry.get("capture", {}))
            for key in ("smoothed", "raw_file", "smooth_time_scale", "smooth_period_ms", "review_only", "edits"):
                capture.pop(key, None)
            if "breaks" in capture:
                capture["breaks"] = [b for b in capture["breaks"] if b < len(samples)]
            capture.setdefault("kind", "waypoints")
            capture.setdefault("trigger_deg_s", STILL_DPS)
        else:
            pose = self.target_pose(target)
            samples = [dict(t_ns=0, q=dict(pose))]
            nodes = [dict(name=target["name"], sample=0)]
            capture = dict(self.entry.get("capture", {}), kind="waypoints", trigger_deg_s=STILL_DPS)
            self.entry["states"] = []

        self.entry["samples"] = samples
        self.entry["nodes"] = nodes
        self.entry["capture"] = capture
        self.current_sample = None
        self.transfer.invalidate_rows()
        self.transfer.playback.index = 0
        self.point_trace = PointTrace(
            source, stamp, self.report_teach_interrupt,
            t_ns=samples[-1]["t_ns"], count=len(samples),
        )
        self.dirty = True
        self.refresh()
        self.target_list.setCurrentRow(len(nodes) - 1)
        self.set_notice(f"已从「{target['name']}」开始续录。拖动到下一点后停稳并点击「保存实物姿态」。", tag="人工示教")

    def replace_target(self, row=None):
        self.require_source("simulation")
        items = self.target_items()
        if row is None:
            row = self.target_list.currentRow()
        if not 0 <= row < len(items):
            raise ValueError("请先选中一个轨迹目标点。")
        target = items[row]
        if target["node"] is None:
            raise ValueError("只有轨迹节点可以用当前姿态替换。")
        _, q = self.node.snapshot()
        self.invalidate_teach_cursor()
        self.entry["samples"][target["sample"]]["q"] = dict(q)
        self._sync_active_library()
        self.dirty = True
        self.transfer.invalidate_rows()
        self.refresh()
        self.set_notice(f'已用当前姿态替换目标点「{target["name"]}」（采样点 #{target["sample"]}）', tag="仿真")

    def target_data(self, target):
        if target["node"] is not None:
            return self.entry["nodes"][target["node"]]
        return self.entry["states"][target["state"]]

    def set_delay(self, row):
        if self.manual.previewing:
            raise RuntimeError("请先关闭人工示教")
        if self.busy() or self.recording or self.transfer.playback.active or (self.monitor and self.monitor.is_motion_locked()):
            raise RuntimeError("请在回放或录制结束后设置延时")
        target = self.target_items()[row]
        current = delay(self.target_data(target))
        seconds, ok = W.QInputDialog.getDouble(self, "设置到点延时", f"{target['name']} · 停留秒数（0 取消）",
                                               current, 0., 2147483., 3)
        if not ok:
            return
        self.close_teach_dialog()
        if target["state"] is not None:
            self.entry["states"][target["state"]]["dwell_s"] = seconds
        if target["node"] is not None:
            for marker in self.entry["nodes"]:
                if marker["sample"] == target["sample"]:
                    marker["dwell_s"] = seconds
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.changed()
        self.target_list.setCurrentRow(row)
        self.set_notice(f"已设置 {target['name']} 停留 {seconds:g} s，保存文件后生效于下次打开")

    def rename_target(self, row):
        if self.manual.previewing:
            raise RuntimeError("请先关闭人工示教")
        items = self.target_items()
        if not 0 <= row < len(items):
            raise ValueError("请先选中一个目标点。")
        target = items[row]
        new_name = self.name("重命名目标点", target["name"])
        if not new_name or new_name == target["name"]:
            return
        if any(i != row and t["name"] == new_name for i, t in enumerate(items)):
            raise ValueError(f"目标点名称「{new_name}」已存在")
        old_name = target["name"]
        if target["node"] is not None:
            self.entry["nodes"][target["node"]]["name"] = new_name
        if target["state"] is not None:
            self.entry["states"][target["state"]]["name"] = new_name
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.emit_log(f"已将目标点「{old_name}」重命名为「{new_name}」", tag=SOURCES[self.source])
        self.changed()
        self.target_list.setCurrentRow(row)

    def target_menu(self, pos):
        item = self.target_list.itemAt(pos)
        if item is None:
            if self.entry.get("initial_targets") and not self.point_trace and not self.manual.previewing:
                menu = W.QMenu(self)
                restore = menu.addAction("从会话初始目标点恢复…")
                restore.triggered.connect(lambda: self.dispatch(self.restore_initial_targets))
                menu.exec_(self.target_list.mapToGlobal(pos))
            return
        data = item.data(C.Qt.UserRole) or {}
        if data.get("blocked_preview"):
            return
        if not item.isSelected():
            self.target_list.clearSelection()
            item.setSelected(True)
            self.target_list.setCurrentItem(item)
        rows = self.selected_target_rows()
        if not rows:
            return
        menu = W.QMenu(self)
        if len(rows) == 1:
            row = rows[0]
            target = self.target_items()[row]
            resume = menu.addAction("从当前点开始拖动示教")
            resume.setEnabled(
                self.source == "real" and self.point_trace is None and not self.manual.previewing
                and not self.busy() and not self.recording and not self.transfer.playback.active
                and not self.repair and row in self.nearby_target_rows()
            )
            resume.triggered.connect(lambda: self.dispatch(lambda: self.resume_drag_from_target(row)))
            if (self.source == "real" and self.point_trace is None and not self.manual.previewing
                    and target["node"] is not None
                    and target["node"] < len(self.entry.get("nodes", [])) - 1):
                mark_col = menu.addAction("标记此点后发生碰撞（黄/红标注）")
                mark_col.triggered.connect(
                    lambda: self.dispatch(lambda: self.mark_collision_at_node(target["node"], "人工标记碰撞点"))
                )
            rename = menu.addAction("重命名目标点…")
            rename.setEnabled(not self.manual.previewing and not self.busy() and not self.recording)
            rename.triggered.connect(lambda: self.dispatch(lambda: self.rename_target(row)))
            timing = menu.addAction("设置到点延时…")
            timing.triggered.connect(lambda: self.dispatch(lambda: self.set_delay(row)))
            run = menu.addAction("运行到目标点")
            run.setEnabled(not self.point_trace and not self.busy() and not self.transfer.playback_locked())
            run.triggered.connect(lambda: self.dispatch(lambda: self.run_target(row)))
            replace = menu.addAction("用当前姿态替换此目标点")
            replace.setEnabled(self.source == "simulation" and not self.busy() and target["node"] is not None)
            replace.triggered.connect(lambda: self.dispatch(lambda: self.replace_target(row)))
            smooth_menu = menu.addMenu("重新平滑生成轨迹")
            smooth_menu.setEnabled(not self.point_trace and not self.manual.previewing
                                   and not self.busy() and len(self.entry.get("samples", [])) >= 2)
            sm_manual = smooth_menu.addAction("保留人工路径重新平滑（SciPy Savitzky-Golay）")
            sm_manual.triggered.connect(lambda: self.dispatch(lambda: self.resmooth_current_trajectory("manual")))
            sm_auto = smooth_menu.addAction("最短角算法重新生成（SciPy BPoly · 防外翻）")
            sm_auto.triggered.connect(lambda: self.dispatch(lambda: self.resmooth_current_trajectory("auto_shortest")))
            menu.addSeparator()
            delete = menu.addAction("删除目标点")
            delete.setEnabled(not self.point_trace and not self.busy() and not self.recording)
            delete.triggered.connect(lambda: self.dispatch(lambda: self.delete_targets([row])))
        else:
            copy_ret = menu.addAction("复制到回放路径（生成返回段）")
            copy_ret.setEnabled(
                not self.point_trace and not self.manual.previewing
                and not self.busy() and not self.recording and not self.transfer.playback.active
            )
            copy_ret.triggered.connect(lambda: self.dispatch(lambda: self.copy_targets_to_return_path(rows)))
            timing = menu.addAction("批量设置到点延时…")
            timing.setEnabled(not self.manual.previewing and not self.busy() and not self.recording)
            timing.triggered.connect(lambda: self.dispatch(lambda: self.set_delay_batch(rows)))
            menu.addSeparator()
            delete = menu.addAction(f"删除选中目标点（共 {len(rows)} 个）")
            delete.setEnabled(not self.point_trace and not self.busy() and not self.recording)
            delete.triggered.connect(lambda: self.dispatch(lambda: self.delete_targets(rows)))
        if self.entry.get("initial_targets") and not self.point_trace and not self.manual.previewing:
            menu.addSeparator()
            restore = menu.addAction("从会话初始目标点恢复…")
            restore.triggered.connect(lambda: self.dispatch(self.restore_initial_targets))
        menu.exec_(self.target_list.mapToGlobal(pos))

    def add_auto_node(self, name):
        samples = self.entry["samples"]
        if not self.recording or not samples:
            return
        state = next((s for s in self.entry["states"] if s["name"] == name), {})
        self.entry["nodes"].append({"name": name, "sample": len(samples) - 1, **delay_field(state)})
        self.entry["nodes"].sort(key=lambda node: node["sample"])
        if self.record_progress_panel.isVisible():
            self._advance_record_progress(name)
        self._sync_active_library()
        self.changed()

    def activate_library_item(self, index, *, mark_dirty=False, log_change=True, sync_preview=True):
        if not 0 <= index < len(self.entry["library"]):
            raise ValueError("轨迹库索引超出范围。")
        self.invalidate_teach_cursor()
        if self.recording:
            raise RuntimeError("正在录制中，请先结束录制再切换轨迹。")
        if self._has_active_library() and self.active_library_index != index:
            self._sync_active_library()
        item = self.entry["library"][index]
        self.active_library_index = index
        self.collision_state = None
        self.entry["samples"] = copy.deepcopy(item["samples"])
        self.entry["nodes"] = copy.deepcopy(item["nodes"])
        self.entry["states"] = copy.deepcopy(item.get("states", []))
        if mark_dirty:
            self.dirty = True
        self.transfer.playback.index = 0
        self.transfer.invalidate_rows()
        if log_change:
            self.emit_log(
                f"已切换到轨迹「{item['name']}」（{len(self.target_items())} 个目标点，{len(item['samples'])} 帧）",
                tag=SOURCES[self.source],
            )
        self.refresh()
        if sync_preview and not self.transfer.playback_locked() and self.transfer.rows():
            self.transfer.scrub(0)

    def on_library_row_changed(self, row):
        if row < 0 or row == self.active_library_index:
            return
        try:
            self.activate_library_item(row, mark_dirty=False, log_change=True)
        except (RuntimeError, ValueError) as exc:
            self.library_list.blockSignals(True)
            self.library_list.setCurrentRow(
                self.active_library_index if self._has_active_library() else -1)
            self.library_list.blockSignals(False)
            self.set_notice(str(exc), ERROR, "仿真")

    def new_trajectory(self):
        self.invalidate_teach_cursor()
        if self.recording:
            raise RuntimeError("请先结束当前录制。")
        # Save current trajectory's target points back into library before creating a new one.
        if self._has_active_library():
            self._sync_active_library()
        elif (self.entry.get("samples") or self.entry.get("nodes") or self.entry.get("states")) and not self.entry["library"]:
            arch_name = self.entry.get("session_name") or (self.path.stem if self.path else "轨迹 1")
            self.entry["library"].append(self._library_item_from_entry(arch_name))
        name = self.name("新建轨迹", f'轨迹 {len(self.entry["library"]) + 1}')
        if not name:
            return
        self.close_teach_dialog()
        self.entry["library"].append({"name": name, "samples": [], "nodes": []})
        new_idx = len(self.entry["library"]) - 1
        self.active_library_index = new_idx
        self.collision_state = None
        self.entry["samples"] = []
        self.entry["nodes"] = []
        self.entry["states"] = []
        self.dirty = True
        self.transfer.playback.index = 0
        self.transfer.live = True
        self.transfer.invalidate_rows()
        self.emit_log(f"已新建轨迹「{name}」（独立目标点列表，原轨迹已保留在轨迹库中）", tag=SOURCES[self.source])
        self.refresh()

    def duplicate_library_item(self):
        row = self._selected_library_row()
        src = self.entry["library"][row]
        name = self.name("复制轨迹", f"{src['name']}-副本")
        if not name:
            return
        dup = {
            "name": name,
            "samples": copy.deepcopy(src["samples"]),
            "nodes": copy.deepcopy(src["nodes"]),
        }
        if src.get("states"):
            dup["states"] = copy.deepcopy(src["states"])
        self.entry["library"].append(dup)
        new_idx = len(self.entry["library"]) - 1
        self.dirty = True
        self.emit_log(f"已复制轨迹「{src['name']}」为「{name}」（{len(src['samples'])} 帧）", tag=SOURCES[self.source])
        self.activate_library_item(new_idx, mark_dirty=True, log_change=False)

    def rename_library_item(self):
        row = self._selected_library_row()
        item = self.entry["library"][row]
        name = self.name("重命名轨迹", item["name"])
        if not name:
            return
        old_name = item["name"]
        item["name"] = name
        self.dirty = True
        self.emit_log(f"已将轨迹「{old_name}」重命名为「{name}」", tag="仿真")
        self.refresh()

    def save_to_library(self):
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束分段示教")
        if not (self.entry.get("samples") or self.entry.get("nodes") or self.entry.get("states")):
            raise ValueError("当前没有可保存的轨迹或目标点。")
        suggested = (self.entry["library"][self.active_library_index]["name"]
                     if self._has_active_library()
                     else f'轨迹 {len(self.entry["library"]) + 1}')
        name = self.name("保存轨迹", suggested)
        if not name:
            return
        if self._has_active_library() and name == self.entry["library"][self.active_library_index]["name"]:
            self._sync_active_library()
            self.dirty = True
            self.emit_log(f"已更新轨迹「{name}」（{len(self.target_items())} 个目标点，{len(self.entry['samples'])} 帧）",
                          tag=SOURCES[self.source])
        else:
            self.entry["library"].append(self._library_item_from_entry(name))
            self.active_library_index = len(self.entry["library"]) - 1
            self.dirty = True
            self.emit_log(f"已保存新轨迹「{name}」（{len(self.target_items())} 个目标点，{len(self.entry['samples'])} 帧）",
                          tag=SOURCES[self.source])
        self.refresh()

    def invalidate_teach_cursor(self):
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束实物示教")
        if self.busy():
            raise RuntimeError("请先结束当前仿真动作，再修改示教轨迹。")
        self.current_sample = None

    def load_from_library(self):
        row = self._selected_library_row()
        self.activate_library_item(row, mark_dirty=False, log_change=True)

    def delete_library_item(self):
        row = self._selected_library_row()
        removed = self.entry["library"][row]
        name = removed["name"]
        if W.QMessageBox.question(self, "删除轨迹", f'删除轨迹「{name}」？') != W.QMessageBox.Yes:
            return
        fallback_targets = self._extract_target_states(removed)
        prev_active = self.active_library_index
        del self.entry["library"][row]
        self.dirty = True
        if self.entry["library"]:
            if prev_active == row:
                next_idx = max(0, row - 1)
                self.emit_log(f"已删除轨迹「{name}」，已切换到上一条轨迹保留目标点", tag=SOURCES[self.source])
                self.activate_library_item(next_idx, mark_dirty=True, log_change=False)
                return
            if prev_active is not None and prev_active > row:
                self.active_library_index = prev_active - 1
            self.emit_log(f"已删除轨迹「{name}」", tag=SOURCES[self.source])
        else:
            preserved = copy.deepcopy(fallback_targets or self.entry.get("initial_targets", []))
            self.active_library_index = None
            self.entry["samples"] = []
            self.entry["nodes"] = []
            self.entry["states"] = preserved
            self.transfer.playback.index = 0
            self.transfer.invalidate_rows()
            self.set_notice(
                f"已删除轨迹「{name}」，保留 {len(preserved)} 个目标点（初始目标点基线仍保存在会话文件中）",
                tag=SOURCES[self.source],
            )
        self.refresh()

    def _style_record_check(self, checked):
        if checked:
            self.record_check.setStyleSheet(
                "QCheckBox { background: #e6f4ea; color: #137333; border: 1px solid #137333; "
                "border-radius: 6px; padding: 4px 10px; font-weight: 600; }"
            )
        else:
            self.record_check.setStyleSheet(
                "QCheckBox { background: #ffffff; color: #202124; border: 1px solid #dadce0; "
                "border-radius: 6px; padding: 4px 10px; }"
            )

    def resmooth_current_trajectory(self, mode="manual"):
        if self.point_trace or self.manual.previewing or self.busy() or self.recording:
            raise RuntimeError("请先结束当前示教、预览、录制或动作")
        updated = resmooth_all(self.entry, mode=mode)
        validate_session(updated)
        ok, reason = self._auto_approve_entry(updated)
        self.invalidate_teach_cursor()
        self.close_teach_dialog()
        self.entry = updated
        self._sync_active_library()
        self.dirty = True
        self.transfer.invalidate_rows()
        self.refresh()
        label = "最短角防外翻" if mode == "auto_shortest" else "保留人工路径"
        status_note = "关节运动检测通过，已自动批准实物运行" if ok else reason
        self.set_notice(f"已按「{label}」重新平滑整条轨迹（共 {len(updated['samples'])} 帧）。{status_note}",
                        INFO if ok else WARN, tag="轨迹")

    def execute_sequence(self):
        if self.source == "real":
            self.execute_real_sequence(record=self.record_check.isChecked())
        elif self.record_check.isChecked():
            self.record_states()
        else:
            self.execute_states()

    def execute_real_sequence(self, record=False):
        self.require_playback_allowed()
        if self.monitor is None or self.monitor.legacy_compat_enabled:
            raise RuntimeError("实物顺序执行需要 ROS 直连")
        if review_only(self.entry):
            raise ValueError(review_block_reason(self.entry))
        samples = self.entry.get("samples", [])
        nodes = self.entry.get("nodes", [])
        if len(samples) < 2:
            raise ValueError("柔顺 CSP 顺序执行需要已保存的实物轨迹采样")
        if self.monitor.is_motion_locked():
            raise RuntimeError("当前正在运动，请等待停稳")
        speed_ratio = self.shared_speed / 100.0
        last_idx = len(samples) - 1
        q_init = np.rad2deg([samples[0]["q"][j] for j in NAMES])
        q_zero = np.zeros(12)
        if record:
            self._ensure_initial_targets(overwrite=not self.entry.get("library"))

        def build_steps_for(run_rows, run_nodes):
            if run_nodes:
                valid = [n for n in run_nodes if 0 <= n["sample"] < len(run_rows)]
                if valid:
                    return [
                        {"name": n["name"],
                         "q_deg": np.rad2deg([run_rows[n["sample"]]["q"][j] for j in NAMES])}
                        for n in valid
                    ]
            return [
                {"name": "起点", "q_deg": np.rad2deg([run_rows[0]["q"][j] for j in NAMES])},
                {"name": "终点", "q_deg": np.rad2deg([run_rows[-1]["q"][j] for j in NAMES])},
            ]

        def start_after_mode():
            try:
                q_live = self.monitor.fresh()
                cur_idx = self._current_real_sample_index()
                started_capture = [False]

                def stop_capture_if_needed():
                    if started_capture[0] and self.monitor.capture is not None:
                        started_capture[0] = False
                        self.monitor.record()

                def on_forward_done(ok, msg):
                    buf = self._real_record_buffer
                    self._real_record_buffer = None
                    stop_capture_if_needed()
                    if ok:
                        if buf is not None:
                            steps = buf["steps"]
                            if buf["start_ns"] is not None and self.monitor and not self.monitor.legacy_compat_enabled:
                                tf = self.monitor.telemetry
                                if tf is not None and tf.valid and buf["samples"]:
                                    t_end = int(tf.serial * STEP_NS - buf["start_ns"])
                                    if t_end > buf["samples"][-1]["t_ns"]:
                                        buf["samples"].append(dict(t_ns=t_end, **measurement(tf)))
                            if len(buf["samples"]) >= max(2, len(steps)):
                                rec_samples = buf["samples"]
                                last_s = len(rec_samples) - 1
                                rec_nodes = []
                                prev_s = -1
                                for k, st in enumerate(steps):
                                    if k == 0:
                                        best_s = 0
                                    elif k == len(steps) - 1:
                                        best_s = last_s
                                    else:
                                        lo = prev_s + 1
                                        hi = max(lo, last_s - (len(steps) - 1 - k))
                                        goal_deg = st.get("q_deg")
                                        if goal_deg is not None and lo <= hi:
                                            best_s = min(
                                                range(lo, hi + 1),
                                                key=lambda idx: float(np.max(np.abs(
                                                    np.rad2deg([rec_samples[idx]["q"][j] for j in NAMES]) - goal_deg
                                                ))),
                                            )
                                        else:
                                            best_s = lo
                                    prev_s = best_s
                                    rec_nodes.append({"name": st["name"], "sample": best_s})
                                cand = dict(draft("real"), samples=rec_samples, nodes=rec_nodes, capture={})
                                ok_val, _ = validate_trajectory_motion(cand)
                                if not ok_val:
                                    try:
                                        smoothed = smooth_waypoint_session(cand)
                                        rec_samples, rec_nodes = smoothed["samples"], smoothed["nodes"]
                                    except ValueError:
                                        rec_samples, rec_nodes = buf["fallback_rows"], buf["fallback_nodes"]
                            else:
                                rec_samples, rec_nodes = buf["fallback_rows"], buf["fallback_nodes"]
                            try:
                                traj_name = self._commit_recorded_to_library(
                                    rec_samples, rec_nodes,
                                    states=self.entry.get("states"),
                                    prefix="实物录制",
                                )
                                self._finish_record_progress(True, f"录制完成，已自动写入轨迹库「{traj_name}」")
                                self.set_notice(
                                    f"顺序执行并录制完成，已自动更新轨迹库「{traj_name}」（{len(rec_samples)} 帧）",
                                    tag="顺序执行",
                                )
                            except Exception as exc:
                                self._finish_record_progress(False, f"写入轨迹库失败：{exc}")
                                self.set_notice(f"顺序执行完成，但写入轨迹库失败：{exc}", ERROR, "顺序执行")
                        else:
                            self.set_notice("顺序执行完成", tag="顺序执行")
                    else:
                        if buf is not None:
                            self._finish_record_progress(False, f"录制中断：{msg}")
                        self.set_notice(f"顺序执行未完成：{msg}", ERROR, "顺序执行")

                def run_forward():
                    if record and self.monitor.capture is None:
                        self.monitor.record()
                        started_capture[0] = True
                    if record:
                        steps = build_steps_for(samples, nodes)
                        self._start_record_progress(steps)
                        self._real_record_buffer = {
                            "start_ns": None,
                            "samples": [],
                            "nodes": [],
                            "next_step": 1,
                            "steps": steps,
                            "fallback_rows": copy.deepcopy(samples),
                            "fallback_nodes": copy.deepcopy(nodes),
                        }
                    self.monitor.send_trajectory_slice(
                        samples, 0, last_idx, speed_ratio, "顺序执行（人工轨迹）",
                        on_done=on_forward_done, compliant=True,
                    )

                def after_return(ok, msg):
                    if not ok:
                        self.set_notice(f"返回初始点未完成：{msg}", ERROR, "顺序执行")
                        return
                    C.QTimer.singleShot(STAGE_SETTLE_DELAY_MS, lambda: self.dispatch(run_forward))

                if cur_idx == 0 or float(np.max(np.abs(q_live - q_init))) <= NEAR_WAYPOINT_DEG:
                    if float(np.max(np.abs(q_live - q_init))) > FW_ALIGN_DEG:
                        self.set_notice("当前距初始点 >0.18°，先微调对准初始点再顺序执行…", tag="顺序执行")
                        self.monitor.send_goal(q_init, label="微调对准初始点", on_done=after_return, compliant=True)
                        return
                    run_forward()
                    return

                if cur_idx is not None:
                    back_label = "返回初始点（人工轨迹）"
                    q_back_start = np.rad2deg([samples[cur_idx]["q"][j] for j in NAMES])
                    if float(np.max(np.abs(q_live - q_back_start))) > FW_ALIGN_DEG:
                        def _send_back(ok, msg):
                            if not ok:
                                self.set_notice(f"微调对准当前轨迹帧失败：{msg}", ERROR, "顺序执行")
                                return
                            C.QTimer.singleShot(STAGE_SETTLE_DELAY_MS, lambda: self.dispatch(
                                lambda: self.monitor.send_trajectory_slice(
                                    samples, cur_idx, 0, speed_ratio, back_label, on_done=after_return,
                                    compliant=True)))
                        self.set_notice(f"当前在轨迹帧 #{cur_idx} 附近（>0.18°），先微调对准后沿轨迹返回初始点…", tag="顺序执行")
                        self.monitor.send_goal(q_back_start, label="微调对准轨迹帧", on_done=_send_back,
                                               compliant=True)
                        return
                    self.set_notice(f"当前在轨迹帧 #{cur_idx}，先沿轨迹返回初始点再顺序执行…", tag="顺序执行")
                    self.monitor.send_trajectory_slice(
                        samples, cur_idx, 0, speed_ratio, back_label, on_done=after_return, compliant=True)
                    return

                init_err = float(np.max(np.abs(q_init - q_zero)))
                at_zero = float(np.max(np.abs(q_live - q_zero))) <= NEAR_WAYPOINT_DEG
                if self.check_initial_zero and init_err > 2.0:
                    raise ValueError(
                        f"初始点检测未通过：初始点与零点最大偏差 {init_err:.2f}°（要求 ≤ 2°），"
                        "且当前不在轨迹或目标点附近。请先使用 PP/CSP 位置模式或 PT 拖动模式自行返回初始点。"
                    )
                if at_zero:
                    self.set_notice("当前在零点，正在前往初始点后顺序执行…", tag="顺序执行")
                    self.monitor.send_goal(q_init, label="零点 → 初始点", on_done=after_return, compliant=True)
                    return
                raise ValueError(
                    "当前位置不在路径点或目标点附近（也不在零点），请先使用 PP/CSP 位置模式或 PT 拖动模式自行返回初始点，或先回零。"
                )
            except Exception as exc:
                self.set_notice(str(exc), ERROR, "顺序执行")

        self.monitor.ensure_position_mode(
            on_ready=start_after_mode,
            on_fail=lambda msg: self.set_notice(msg, ERROR, "模式切换"),
        )

    def execute_reverse_sequence(self):
        if self.source == "real":
            self.execute_real_reverse()
        else:
            self.go_start()

    def execute_real_reverse(self):
        """Return along the original recorded samples in compliant CSP mode."""
        self.require_playback_allowed()
        if self.monitor is None or self.monitor.legacy_compat_enabled:
            raise RuntimeError("实物逆序执行需要 ROS 直连")
        if review_only(self.entry):
            raise ValueError(review_block_reason(self.entry))
        samples = self.entry.get("samples", [])
        if len(samples) < 2:
            raise ValueError("柔顺 CSP 逆序执行需要已保存的实物轨迹采样")
        if self.monitor.is_motion_locked():
            raise RuntimeError("当前正在运动，请等待停稳")
        speed_ratio = self.shared_speed / 100.0
        q_init = np.rad2deg([samples[0]["q"][j] for j in NAMES])
        q_end = np.rad2deg([samples[-1]["q"][j] for j in NAMES])

        def start_reverse():
            try:
                q_live = self.monitor.fresh()
                cur_idx = self._current_real_sample_index()
                if cur_idx == 0 or float(np.max(np.abs(q_live - q_init))) <= NEAR_WAYPOINT_DEG:
                    self.set_notice("机械臂已在轨迹起点附近，无需逆序返回", tag="逆序执行")
                    return
                if cur_idx is None:
                    if float(np.max(np.abs(q_live - q_end))) <= NEAR_WAYPOINT_DEG:
                        cur_idx = len(samples) - 1
                    else:
                        raise ValueError("当前位置不在轨迹或目标点附近，请先移至轨迹终点或轨迹点附近后再逆序执行")
                run_label = "逆序执行（人工轨迹）"

                def on_done(ok, msg):
                    if ok:
                        self.set_notice("逆序执行完成", tag="逆序执行")
                    else:
                        self.set_notice(f"逆序执行未完成：{msg}", ERROR, "逆序执行")

                q_back_start = np.rad2deg([samples[cur_idx]["q"][j] for j in NAMES])
                if float(np.max(np.abs(q_live - q_back_start))) > FW_ALIGN_DEG:
                    def _send_rev(ok, msg):
                        if not ok:
                            self.set_notice(f"微调对准逆序起点失败：{msg}", ERROR, "逆序执行")
                            return
                        C.QTimer.singleShot(STAGE_SETTLE_DELAY_MS, lambda: self.dispatch(
                            lambda: self.monitor.send_trajectory_slice(
                                samples, cur_idx, 0, speed_ratio, run_label, on_done=on_done,
                                compliant=True)))
                    self.set_notice("当前距逆序起点 >0.18°，先微调对准后再沿原轨迹逆序返回…", tag="逆序执行")
                    self.monitor.send_goal(q_back_start, label="微调对准逆序起点", on_done=_send_rev,
                                           compliant=True)
                    return
                self.monitor.send_trajectory_slice(samples, cur_idx, 0, speed_ratio, run_label,
                                                   on_done=on_done, compliant=True)
            except Exception as exc:
                self.set_notice(str(exc), ERROR, "逆序执行")

        self.monitor.ensure_position_mode(
            on_ready=start_reverse,
            on_fail=lambda msg: self.set_notice(msg, ERROR, "模式切换"),
        )

    def _pick_trajectory_for_transfer(self, title):
        lib = self.entry.get("library", [])
        if lib:
            self._sync_active_library()
            labels = [f"{i + 1}. {it['name']}（{len(it.get('samples', []))} 帧）" for i, it in enumerate(lib)]
            default_idx = self.active_library_index if self._has_active_library() else max(0, self.library_list.currentRow())
            if not 0 <= default_idx < len(labels):
                default_idx = 0
            choice, ok = W.QInputDialog.getItem(self, title, "选择要移送的轨迹：", labels, default_idx, False)
            if not ok:
                return None
            idx = labels.index(choice)
            it = lib[idx]
            return (
                it["name"],
                copy.deepcopy(it.get("samples", [])),
                copy.deepcopy(it.get("nodes", [])),
                copy.deepcopy(it.get("states", [])),
            )
        if self.entry.get("samples") or self.entry.get("states"):
            name = self.entry.get("session_name") or (self.path.stem if self.path else "当前轨迹")
            return (
                name,
                copy.deepcopy(self.entry.get("samples", [])),
                copy.deepcopy(self.entry.get("nodes", [])),
                copy.deepcopy(self.entry.get("states", [])),
            )
        raise ValueError("当前没有可移送的轨迹或目标点")

    @staticmethod
    def _normalize_transfer_data(samples, nodes, states):
        norm_samples = []
        if samples:
            base_t = int(samples[0]["t_ns"])
            last_t = -1
            for s in samples:
                t_ns = int(s["t_ns"]) - base_t
                if t_ns <= last_t:
                    t_ns = last_t + 1
                last_t = t_ns
                row = {"t_ns": t_ns, "q": {**ZERO, **dict(s["q"])}}
                for k in ("velocity_rad_s_or_m_s", "effort_nm_or_n"):
                    if k in s:
                        row[k] = copy.deepcopy(s[k])
                norm_samples.append(row)
        norm_nodes = [
            {**copy.deepcopy(n), "sample": int(n["sample"])}
            for n in nodes
            if isinstance(n.get("sample"), int) and 0 <= n["sample"] < len(norm_samples)
        ]
        norm_states = []
        for st in states:
            row = copy.deepcopy(st)
            row["q"] = {**ZERO, **dict(st["q"])}
            norm_states.append(row)
        return norm_samples, norm_nodes, norm_states

    def transfer_trajectory_between_modes(self):
        if self.source == "real":
            self.transfer_real_to_sim()
        else:
            self.transfer_sim_to_real()

    def transfer_real_to_sim(self):
        self.require_source("real")
        if not self.transfer.mirror_active:
            raise RuntimeError("请先开启「实物 → 仿真实时镜像」后再移送轨迹到仿真")
        if self.point_trace or self.manual.previewing or self.busy() or self.recording:
            raise RuntimeError("请先结束当前示教、预览、录制或动作")
        picked = self._pick_trajectory_for_transfer("移送轨迹到仿真")
        if picked is None:
            return
        src_name, raw_samples, raw_nodes, raw_states = picked
        samples, nodes, states = self._normalize_transfer_data(raw_samples, raw_nodes, raw_states)
        if not states:
            states = self._extract_target_states({"samples": samples, "nodes": nodes, "states": []})
        # Stop live mirroring so simulation algorithm work never interferes with the real robot.
        self.transfer.mirror_active = False
        self.transfer.refresh()
        self.switch_source("simulation")
        existing_names = {it["name"] for it in self.entry["library"]}
        base_name = f"{src_name}-仿真"
        new_name = base_name
        suffix = 2
        while new_name in existing_names:
            new_name = f"{base_name}-{suffix}"
            suffix += 1
        item = {"name": new_name, "samples": samples, "nodes": nodes}
        if states:
            item["states"] = states
        self.entry["library"].append(item)
        new_idx = len(self.entry["library"]) - 1
        self.activate_library_item(new_idx, mark_dirty=True, log_change=False)
        self._ensure_initial_targets(overwrite=False)
        self.refresh()
        self.set_notice(
            f"已将实物轨迹「{src_name}」移送至仿真模式并加载为「{new_name}」（共 {len(samples)} 帧，"
            "实时镜像已暂停，仿真实验不影响实物）。",
            tag="移送仿真",
        )

    def transfer_sim_to_real(self):
        self.require_source("simulation")
        if self.point_trace or self.manual.previewing or self.busy() or self.recording:
            raise RuntimeError("请先结束当前仿真动作、预览或录制")
        picked = self._pick_trajectory_for_transfer("移送轨迹到实物")
        if picked is None:
            return
        src_name, raw_samples, raw_nodes, raw_states = picked
        samples, nodes, states = self._normalize_transfer_data(raw_samples, raw_nodes, raw_states)
        if not states:
            states = self._extract_target_states({"samples": samples, "nodes": nodes, "states": []})
        candidate = dict(draft("real"), samples=samples, nodes=nodes, states=states,
                         capture={"source": "sim_transfer", "transferred_from": src_name})
        ok, reason = validate_trajectory_motion(candidate)
        if not ok and len(samples) >= 2 and ("限位" not in reason and "断点" not in reason):
            try:
                candidate = smooth_waypoint_session(candidate)
                samples = candidate["samples"]
                nodes = candidate["nodes"]
                ok, reason = validate_trajectory_motion(candidate)
            except ValueError as exc:
                reason = f"自动重采样未通过：{exc}"
        self.switch_source("real")
        existing_names = {it["name"] for it in self.entry["library"]}
        base_name = f"{src_name}-回传实物"
        new_name = base_name
        suffix = 2
        while new_name in existing_names:
            new_name = f"{base_name}-{suffix}"
            suffix += 1
        item = {"name": new_name, "samples": samples, "nodes": nodes}
        if states:
            item["states"] = states
        self.entry["library"].append(item)
        new_idx = len(self.entry["library"]) - 1
        self.activate_library_item(new_idx, mark_dirty=True, log_change=False)
        self.entry["capture"] = dict(candidate.get("capture", {}), source="sim_transfer", transferred_from=src_name)
        ok, reason = self._auto_approve_entry(self.entry)
        self._ensure_initial_targets(overwrite=False)
        self.refresh()
        tail = "关节运动检测通过，可直接以 CSP 模式顺序/逆序执行。" if ok else reason
        self.set_notice(
            f"已将仿真轨迹「{src_name}」转换并移送至实物模式「{new_name}」（共 {len(samples)} 帧）。{tail}",
            INFO if ok else WARN,
            tag="移送实物",
        )

    def execute_states(self):
        self.require_source("simulation")
        self.require_playback_allowed()
        if self.busy():
            raise RuntimeError("上一个动作还没落定，等它结束再试。")
        if self.recording:
            raise RuntimeError("正在录制中，请先结束录制。")
        states = self.entry["states"]
        if len(states) < 2:
            raise ValueError("至少需要两个状态。")
        missing = [st["name"] for st in states[1:] if "path" not in st]
        if missing:
            raise ValueError(
                "这些状态没有保存过可行路径：" + "、".join(missing)
                + "。请先在 RViz 里 Plan 再 Execute 到该姿态，然后重新保存这个状态。")

        def play(status):
            for index, state in enumerate(states[1:], 1):
                if self.stop_flag.is_set():
                    raise InterruptedError("顺序执行已停止。")
                self.wait_sim(states[index-1], delay(states[index-1]), status)
                status(f"第 {index}/{len(states) - 1} 段 → {state['name']}")
                self.node.execute_saved_path(state["path"], self.stop_flag, status)

        self.emit_log(f"顺序执行状态序列（共 {len(states)} 个状态）", tag="仿真")
        self.run(play, allow_during_record=True)

    def record_states(self):
        self.require_source("simulation")
        self.require_playback_allowed()
        if self.busy():
            raise RuntimeError("上一个动作还没落定，等它结束再试。")
        if self.recording:
            raise RuntimeError("正在录制中，请先结束录制。")
        states = self.entry["states"]
        if len(states) < 2:
            raise ValueError("至少需要两个保存过的状态。")
        missing = [st["name"] for st in states[1:] if "path" not in st]
        if missing:
            raise ValueError(
                "这些状态没有保存过可行路径：" + "、".join(missing)
                + "。请先在 RViz 里 Plan 再 Execute 到该姿态，然后重新保存这个状态。")
        if not self.start_record():
            return
        self._ensure_initial_targets(overwrite=not self.entry.get("library"))
        self.entry["nodes"].append({"name": states[0]["name"], "sample": 0, **delay_field(states[0])})
        self._start_record_progress([{"name": st["name"], "q_deg": None} for st in states])
        self.changed()

        def play(status):
            try:
                for index, state in enumerate(states[1:], 1):
                    if self.stop_flag.is_set():
                        raise InterruptedError("顺序执行已停止。")
                    status(f"第 {index}/{len(states) - 1} 段 → {state['name']}")
                    self.node.execute_saved_path(state["path"], self.stop_flag, status)
                    self.auto_node.emit(state["name"])
            finally:
                self.record_done.emit()

        self.run(play, allow_during_record=True)

    def capture_selected_pose(self):
        if self.transfer.record_source_box.currentData() == "real":
            self.capture_real()
        else:
            self.capture_state()

    def capture_real(self):
        self.require_source("real")
        if self.manual.previewing or self.busy() or self.recording or self.transfer.playback.active or self.repair:
            raise RuntimeError("请先结束录制、回放或关闭轨迹修正窗口")
        if self.monitor and (self.monitor.active or self.monitor.waiting):
            raise RuntimeError("请先结束直连动作或到点延时")
        trace = self.point_trace
        if trace:
            trace.check()
        elif self.dirty and not self.may_discard():
            return
        legacy = self.monitor and self.monitor.legacy_compat_enabled
        if legacy:
            self.monitor.legacy_point()
        else:
            before = self.real_teach.waypoint()
        number = len(self.entry["nodes"]) + 1 if trace else 1
        if trace:
            nodes = self.entry["nodes"] + (trace.original or {}).get("nodes", [])
            while any(n["name"] == f"目标点 {number}" for n in nodes):
                number += 1
        name = self.name("保存实物姿态", f"目标点 {number}")
        if not name:
            return
        if trace and any(n["name"] == name for n in nodes):
            raise ValueError("当前示教或原始记录中已存在同名目标点")
        self.require_source("real")
        if legacy:
            state = dict(name=name, **self.monitor.legacy_point())
            capture = dict(source="legacy_udp", grippers="both open, operator declared, not measured")
            source, stamp = "legacy_udp", self.transfer.last_real
        else:
            now = self.real_teach.waypoint()
            if (before.sid, before.ident) != (now.sid, now.ident):
                raise ValueError("控制会话已变更，请重新保存实物姿态")
            data = self.real_teach.point(name, True)
            state, capture = data["states"][0], data["capture"]
            source, stamp = now.sid, now.serial * STEP_NS
        if not trace:
            self.close_teach_dialog()
            keep_library = copy.deepcopy(self.entry.get("library", []))
            keep_active = self.active_library_index
            if keep_active is not None and not (0 <= keep_active < len(keep_library)):
                keep_active = None
            self.entry = draft("real")
            self.entry["library"] = keep_library
            self.active_library_index = keep_active
            self.path = self.current_sample = None
            self.transfer.invalidate_rows()
            self.transfer.playback.index = 0
            self.point_trace = PointTrace(source, stamp, self.report_teach_interrupt)
            self.entry["capture"] = dict(capture, kind="waypoints", trigger_deg_s=STILL_DPS)
            first_row = dict(t_ns=0, **{k: v for k, v in state.items() if k != "name"})
            self.entry["samples"].append(first_row)
            self.entry["nodes"].append(dict(name=name, sample=0))
            self.point_trace.raw_samples = [copy.deepcopy(first_row)]
            self.point_trace.raw_nodes = [dict(name=name, sample=0)]
            self.set_notice(f"实物起点「{name}」已记入草稿。移动后再保存下一点将立即按当前模式平滑插值")
        else:
            prev_idx = len(self.entry["samples"]) - 1
            raw_tail = copy.deepcopy(trace.tail)
            trace.commit(self.entry, state)
            raw_samples = getattr(trace, "raw_samples", None)
            raw_nodes = getattr(trace, "raw_nodes", None)
            if raw_samples is None:
                raw_samples = copy.deepcopy(self.entry["samples"][:prev_idx + 1])
                raw_nodes = copy.deepcopy([n for n in self.entry["nodes"] if n["sample"] <= prev_idx])
                trace.raw_samples = raw_samples
                trace.raw_nodes = raw_nodes
            if raw_tail:
                raw_base = raw_samples[-1]["t_ns"] - self.entry["samples"][prev_idx]["t_ns"]
                for r in raw_tail[:-1]:
                    raw_samples.append(dict(r, t_ns=int(r["t_ns"] + raw_base)))
                final_raw = dict(t_ns=int(raw_tail[-1]["t_ns"] + raw_base),
                                 **{k: v for k, v in state.items() if k != "name"})
                raw_samples.append(final_raw)
                raw_nodes.append(dict(name=name, sample=len(raw_samples) - 1))
            end_idx = len(self.entry["samples"]) - 1
            new_end_idx = smooth_segment_inplace(self.entry, prev_idx, end_idx, mode=self.record_mode)
            trace.t_ns = self.entry["samples"][new_end_idx]["t_ns"]
            trace.last_saved_t_ns = trace.t_ns
            trace.count = len(self.entry["samples"])
            mode_label = "最短角自动插值" if self.record_mode == "auto_shortest" else "人工轨迹平滑插值"
            self.set_notice(f"实物点「{name}」已保存并完成「{mode_label}」（当前共 {trace.count} 帧）")
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.dirty = True
        self.refresh()
        self.target_list.setCurrentRow(self.target_list.count()-1)

    def apply_manual(self, work, keep):
        """Publish the confirmed draft to the main list without driving either arm."""
        self.require_source("real")
        if not self.manual.previewing or work is not self.manual.work:
            raise RuntimeError("人工示教草稿已失效")
        validate_session(work)
        if self.point_trace:
            edited = self.point_trace.apply_preview(self.entry, work, keep)
        else:
            original = self.path
            if self.dirty or not original:
                name, ok = W.QInputDialog.getText(self.manual, "保留原始轨迹", "原始会话名称",
                                                  text=time.strftime("原始示教-%Y%m%d-%H%M%S"))
                if not ok:
                    return False
                original = session_path(self.session_dir, name)
                save_new(self.session_dir, "raw", dict(self.entry, session_name=original.stem), path=original)
            edited = dict(work, capture={**work["capture"], "edited_from": original.name})
        keep_library = copy.deepcopy(self.entry.get("library", []))
        keep_active = self.active_library_index
        self.entry = edited
        if "library" not in self.entry or not self.entry["library"]:
            self.entry["library"] = keep_library
        ok, reason = self._auto_approve_entry(self.entry)
        self.active_library_index = keep_active if keep_active is not None and 0 <= keep_active < len(self.entry["library"]) else None
        self._sync_active_library()
        self.path = self.current_sample = None
        self.transfer.invalidate_rows()
        self.transfer.playback.index = 0
        self.transfer.live = False
        self.dirty = True
        if ok:
            self.set_notice(f"已同步 {len(edited['nodes'])} 个目标点、{len(edited['samples'])} 帧。关节运动检测通过，已自动批准实物运行。")
        else:
            self.set_notice(f"已同步 {len(edited['nodes'])} 个目标点、{len(edited['samples'])} 帧。{reason}", WARN, "检测")
        return True

    def finish_points(self, *, save_as=False):
        if self.manual.previewing:
            raise RuntimeError("请先关闭人工示教并处理临时移动")
        if not self.point_trace:
            return
        merging_branch = bool(self.collision_state and self.collision_state.get("branch_active"))
        if merging_branch:
            anchor_idx = self.collision_state["anchor_node_idx"]
            if len(self.entry.get("nodes", [])) <= anchor_idx + 1:
                if W.QMessageBox.question(
                        self, "碰撞后重教分支", "分支上尚未记录新目标点，确定仅保留至黄色正常点并截断后续原目标点？",
                        W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
                    return
        existing = (not save_as) and self.path is not None and not is_original(self.path)
        path = self.path if existing else self.named_path()
        if not path:
            return
        if self.point_trace.tail and W.QMessageBox.question(
                self, "结束示教", "最后一个点之后还有运动。放弃未标记的新段，仅保存至最后一个点？",
                W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
            return
        if self.point_trace.moving and not self.point_trace.error:
            raise ValueError("请停稳后结束示教")
        original = self.point_trace.original
        if original is None:
            if len(self.entry["samples"]) >= 2 and not self.entry.get("capture", {}).get("breaks"):
                raw_path = session_path(self.session_dir, path.stem + "-原始")
                raw_samples = getattr(self.point_trace, "raw_samples", None)
                raw_nodes = getattr(self.point_trace, "raw_nodes", None)
                if raw_samples and raw_nodes:
                    raw_base = dict(self.entry, samples=raw_samples, nodes=raw_nodes)
                else:
                    raw_base = self.entry
                try:
                    Plan.path([r["t_ns"] * 1e-9 for r in self.entry["samples"]],
                              np.rad2deg([[r["q"][j] for j in NAMES] for r in self.entry["samples"]]))
                    smoothed = copy.deepcopy(self.entry)
                    cap = dict(smoothed.get("capture", {}))
                    for blocked in ("review_only", "edits", "breaks", "anchor_sample"):
                        cap.pop(blocked, None)
                    cap.update(smoothed=True, smooth_period_ms=100, raw_file=raw_path.name,
                               record_mode=self.record_mode)
                    smoothed["capture"] = cap
                except ValueError:
                    smoothed = smooth_waypoint_session(raw_base, raw_name=raw_path.name)
                ok, reason = self._auto_approve_entry(smoothed)
                raw_entry = dict(raw_base, session_name=raw_path.stem)
                smooth_entry = dict(smoothed, session_name=path.stem)
                validate_session(raw_entry)
                validate_session(smooth_entry)
                verify_destination(DEFAULT_DIR, raw_path, self.source, raw_entry)
                verify_destination(DEFAULT_DIR, path, self.source, smooth_entry,
                                   allow_capture_update=True)
                save_new(self.session_dir, "raw", raw_entry, path=raw_path)
                try:
                    if path.exists():
                        write_session(path, smooth_entry)
                    else:
                        save_new(self.session_dir, "smooth", smooth_entry, path=path)
                except (OSError, ValueError) as exc:
                    raise ValueError(f"原始轨迹已保存到 {raw_path}，平滑草稿保留，请重试。{exc}") from exc
                self.entry, self.path, self.dirty = smooth_entry, path, False
                if merging_branch:
                    action_txt = f"已另存为新轨迹文件 {path.name}" if save_as else f"已合并新分支并覆盖保存 {path.name}"
                else:
                    action_txt = f"已平滑保存 {path.name}"
                self.set_notice(
                    f"{action_txt}（原始备份 {raw_path.name}，{len(smooth_entry['samples'])} 帧）"
                    + ("" if ok else f" · {reason}"),
                    INFO if ok else WARN,
                    tag="文件",
                )
            elif existing:
                current_entry = dict(self.entry, session_name=path.stem)
                self._auto_approve_entry(current_entry)
                validate_session(current_entry)
                verify_destination(DEFAULT_DIR, path, self.source, current_entry,
                                   allow_capture_update=True)
                write_session(path, current_entry)
                self.entry, self.path, self.dirty = current_entry, path, False
                action_txt = "已合并新分支并覆盖保存" if merging_branch else f"已保存{SOURCES[self.source]}会话"
                self.set_notice(f"{action_txt} {path}", tag="文件")
            else:
                self._auto_approve_entry(self.entry)
                self.write_current(path)
        else:
            edited_path = session_path(self.session_dir, path.stem+"-剪辑")
            edited = dict(self.entry, session_name=edited_path.stem,
                          capture={**self.entry["capture"], "edited_from": path.name})
            ok, reason = self._auto_approve_entry(edited)
            validate_session(edited)
            raw_entry = dict(original, session_name=path.stem)
            validate_session(raw_entry)
            verify_destination(DEFAULT_DIR, path, self.source, raw_entry,
                               allow_capture_update=existing)
            if existing and path.exists():
                write_session(path, raw_entry)
            else:
                save_new(self.session_dir, "raw", raw_entry, path=path)
            try:
                save_new(self.session_dir, "edit", edited, path=edited_path)
            except (OSError, ValueError) as exc:
                raise ValueError(f"原始轨迹已保存到 {path}，剪辑草稿保留，请重试。{exc}") from exc
            self.entry, self.path, self.dirty = edited, edited_path, False
            note = "关节运动检测通过，已自动批准实物运行" if ok else reason
            self.set_notice(f"已保存原始示教 {path.name} 和剪辑副本 {edited_path.name}（{note}）",
                            INFO if ok else WARN, tag="文件")
        self.point_trace = None
        self.collision_state = None
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.refresh()

    def mark_collision_at_node(self, anchor_node_idx, contact_info="柔顺控制阻挡"):
        nodes = self.entry.get("nodes", [])
        if not (0 <= anchor_node_idx < len(nodes) - 1):
            raise ValueError("碰撞标注需要至少保留一个后续受阻目标点")
        anchor = nodes[anchor_node_idx]
        blocked = copy.deepcopy(nodes[anchor_node_idx + 1:])
        self.collision_state = {
            "anchor_node_idx": anchor_node_idx,
            "anchor_sample": anchor["sample"],
            "blocked_nodes": blocked,
            "branch_active": False,
            "contact_info": contact_info,
            "original_entry": copy.deepcopy(self.entry),
        }
        self.refresh()
        self.set_notice(
            f"{contact_info}：前一个正常目标点「{anchor['name']}」已标黄，后续 {len(blocked)} 个目标点已标红。"
            "点击「碰撞后重教」将自动切入 PT 拖动模式。",
            WARN,
            tag="碰撞重教",
        )

    def expand_to_dual_pt(self):
        if not self.monitor or self.monitor.legacy_compat_enabled:
            raise RuntimeError("双臂切入 PT 需要 ROS 直连")

        def _done(ok, msg):
            self.set_notice(f"双臂切入 PT：{msg}", INFO if ok else ERROR, "碰撞重教")

        self.monitor.add_other_arm_to_pt(on_done=_done)

    def start_collision_reteach(self):
        self.require_source("real")
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束当前示教或预览")
        if self.busy() or self.recording or self.transfer.playback.active or self.repair:
            raise RuntimeError("请先结束录制、回放或关闭轨迹修正窗口")
        if not self.monitor or self.monitor.legacy_compat_enabled:
            raise RuntimeError("碰撞后重教需要 ROS 直连")
        nodes = self.entry.get("nodes", [])
        if len(nodes) < 2:
            raise ValueError("当前轨迹至少需要 2 个目标点才能建立重教分支")
        if self.collision_state is None:
            selected = self.selected_target_rows()
            if selected and selected[0] < len(nodes) - 1:
                anchor_idx = selected[0]
            else:
                live = self.live_real_angles_deg()
                if live is not None and self.entry.get("samples"):
                    cur_s = self._nearest_sample_index(live)
                    anchor_idx = 0
                    for idx, n in enumerate(nodes):
                        if n["sample"] <= cur_s:
                            anchor_idx = idx
                    anchor_idx = max(0, min(anchor_idx, len(nodes) - 2))
                else:
                    anchor_idx = max(0, len(nodes) - 2)
            self.mark_collision_at_node(anchor_idx, "碰撞后重教")

        def begin_branch_teach():
            try:
                cs = self.collision_state
                if cs is None:
                    return
                f = self.monitor.telemetry
                if f is None or not f.valid or not f.sid:
                    raise RuntimeError("未收到有效的 ROS 遥测帧，无法建立重教分支")
                anchor_idx = cs["anchor_node_idx"]
                anchor_sample = cs["anchor_sample"]
                orig = cs["original_entry"]
                samples = [copy.deepcopy(s) for s in orig["samples"][:anchor_sample + 1]]
                branch_nodes = [copy.deepcopy(n) for n in orig["nodes"][:anchor_idx + 1]]
                cap = dict(orig.get("capture", {}))
                for k in ("smoothed", "raw_file", "smooth_time_scale", "smooth_period_ms",
                          "review_only", "edits", "validation_error"):
                    cap.pop(k, None)
                cap.setdefault("kind", "waypoints")
                cap.setdefault("trigger_deg_s", STILL_DPS)
                self.close_teach_dialog()
                self.invalidate_teach_cursor()
                self.active_library_index = None
                self.entry["samples"] = samples
                self.entry["nodes"] = branch_nodes
                self.entry["capture"] = cap
                self.current_sample = None
                self.transfer.invalidate_rows()
                self.transfer.playback.index = 0
                cs["branch_active"] = True
                self.point_trace = PointTrace(
                    f.sid, f.serial * STEP_NS, self.report_teach_interrupt,
                    t_ns=samples[-1]["t_ns"], count=len(samples),
                )
                self.point_trace.raw_samples = copy.deepcopy(samples)
                self.point_trace.raw_nodes = copy.deepcopy(branch_nodes)
                self.dirty = True
                self.refresh()
                anchor_name = branch_nodes[-1]["name"]
                self.target_list.setCurrentRow(len(branch_nodes) - 1)
                self.set_notice(
                    f"已自动切入 PT 模式，从黄色正常点「{anchor_name}」建立重教分支。"
                    "拖动到新点后点「保存实物姿态」；结束后点「合并分支并保存/保存文件」合并覆盖，或点「另存为」新建文件。",
                    tag="碰撞重教",
                )
            except Exception as exc:
                self.set_notice(str(exc), ERROR, "碰撞重教")

        self.monitor.ensure_pt_mode(
            on_ready=begin_branch_teach,
            on_fail=lambda msg: self.set_notice(msg, ERROR, "碰撞重教"),
        )

    def open_repair(self):
        if self.point_trace or self.manual.previewing:
            raise RuntimeError("请先结束分段示教")
        if not self.monitor or self.monitor.legacy_compat_enabled:
            raise RuntimeError("轨迹修正需要 ROS 直连")
        if self.repair is None or not self.repair.isVisible():
            from repair_dialog import RepairDialog
            source = self.entry if self.source == "simulation" else self.drafts.get("simulation", ({},))[0]
            if not source:
                raise ValueError("请先打开原仿真 ToValve 文件")
            self.repair = RepairDialog(self, pinned_source(source), DEFAULT_DIR / SOURCE_DIRECTORIES["real"])
            self.repair.show()
        if self.repair.isMinimized():
            self.repair.showNormal()
        self.repair.raise_()
        self.repair.activateWindow()

    def capture_state(self):
        self.require_source("simulation")
        _, sample = self.node.sample()
        name = self.name("保存姿态", f'状态 {len(self.entry["states"]) + 1}')
        if not name:
            return
        entry = {"name": name, **sample}
        plan = self.node.take_last_plan()
        previous = self.entry["states"][-1] if self.entry["states"] else None
        if previous is None:
            self.set_notice(f"已保存起点「{name}」（起点不需要路径）", tag="仿真")
        else:
            cleaned = _clean_path(plan)
            if cleaned is None:
                raise RuntimeError(
                    "没有收到 RViz 规划轨迹，未保存该姿态点。"
                    "请先在 RViz 中 Plan 并 Execute 到当前姿态，再保存。")
            names = cleaned["joint_names"]
            first = dict(zip(names, cleaned["points"][0]["q"]))
            last = dict(zip(names, cleaned["points"][-1]["q"]))
            if (any(abs(first[name] - previous["q"][name]) > .05 for name in names) or
                    any(abs(last[name] - entry["q"][name]) > .05 for name in names)):
                raise RuntimeError(
                    "RViz 轨迹的起点或终点与上一个姿态点/当前姿态不一致，未保存该姿态点。"
                    "请重新在 RViz 中从上一个姿态规划到当前姿态后保存。")
            entry["path"] = cleaned
            self.set_notice(f"已保存「{name}」，内含 {len(cleaned['points'])} 点的 RViz 轨迹", tag="仿真")
        self.entry["states"].append(entry)
        self._sync_active_library()
        if not self.entry.get("library"):
            self._ensure_initial_targets(overwrite=True)
        self.changed()

    def dispatch_targets(self, q):
        self.require_playback_allowed()
        if not any(self.targets.get(k) for k in ("gazebo", "rviz")):
            raise ValueError("未勾选任何操作目标，请在设置中选择。")
        if self.targets.get("gazebo"):
            self.run(lambda status: self.node.move_to(q, self.stop_flag, status),
                     allow_during_record=True)
            self.message.setText("仿真执行")
        elif self.targets.get("rviz"):
            self.message.setText("仅 RViz 预览需勾选 Gazebo 才有动画")

    def home(self):
        """仿真规划复位（无弹窗确认），直接执行并记录日志。"""
        self.emit_log("仿真发起规划复位到零位", tag="仿真")
        self.dispatch_targets(dict(ZERO))

    def start_record(self):
        self.require_source("simulation")
        self.node.must_be_sim()
        if not self.begin_recording("simulation"):
            return False
        self.changed()
        self.emit_log("开始录制仿真轨迹", tag="仿真")
        return True

    def end_record(self):
        count = len(self.entry["samples"])
        self.recording = False
        if count >= 2:
            if not self.entry.get("nodes") and self.entry.get("states"):
                self.entry["nodes"] = [{"name": self.entry["states"][0]["name"], "sample": 0,
                                        **delay_field(self.entry["states"][0])}]
            traj_name = self._commit_recorded_to_library(
                self.entry["samples"], self.entry["nodes"],
                states=self.entry.get("states"),
                prefix="仿真录制" if self.recording_source == "simulation" else "实物录制",
            )
            self._finish_record_progress(True, f"录制完成，已自动写入轨迹库「{traj_name}」")
            self.set_notice(f"结束录制（共 {count} 帧），已自动更新轨迹库「{traj_name}」", tag=SOURCES[self.source])
        else:
            self._sync_active_library()
            self._finish_record_progress(False, "采样点不足 2 帧，未写入轨迹库")
            self.changed()
            self.emit_log(f"结束录制，共 {count} 点（不足 2 帧，未写入轨迹库）", tag=SOURCES[self.source])

    def go_start(self):
        self.require_playback_allowed()
        samples = self.entry["samples"]
        if len(samples) < 2:
            raise ValueError("轨迹点不足，无法倒放。")
        speed = self.speed.value() / 100.
        path = legs(self.entry["nodes"], len(samples)-1, 0)

        def play(status):
            status("先移动到录制终点")
            self.node.move_to(samples[-1]["q"], self.stop_flag, status)
            status("按录制路径倒放")
            self.replay_legs(samples, path, speed, status)

        self.emit_log(f"仿真倒放切片 #{len(samples) - 1} → #0（速度 {self.speed.value()}%）", tag="仿真")
        self.run(play, allow_during_record=True)

    def selected_motion(self):
        if self._has_active_library():
            item = self.entry["library"][self.active_library_index]
            return item["name"], item["samples"], item["nodes"]
        row = self.library_list.currentRow()
        if row >= 0:
            item = self.entry["library"][row]
            return item["name"], item["samples"], item["nodes"]
        return "当前录制", self.entry["samples"], self.entry["nodes"]

    def goto_sample(self, target):
        self.require_playback_allowed()
        samples = self.entry["samples"]
        if not 0 <= target < len(samples):
            raise ValueError("采样点序号超出范围。")
        if self.busy():
            raise ValueError("正在执行上一个动作，请等待落定。")
        origin = 0 if self.current_sample is None else self.current_sample
        if self.current_sample is not None and target == origin:
            raise ValueError("仿真机械臂已经在该采样点上。")
        if target == origin:
            path = [dict(samples[target])]
            label = f"移动到采样点 #{target}"
        elif target > origin:
            path = [dict(x) for x in samples[origin:target + 1]]
            label = f"切片范围 #{origin} → #{target}（顺序）"
        else:
            path = [dict(x) for x in reversed(samples[target:origin + 1])]
            total = path[0]["t_ns"]
            for item in path:
                item["t_ns"] = total - item["t_ns"]
            label = f"切片范围 #{origin} → #{target}（逆向）"
        speed = self.speed.value() / 100.
        self.emit_log(f"仿真 {label}（共 {len(path)} 点 · 速度 {self.speed.value()}%）", tag="仿真")

        def play(status):
            if len(path) == 1:
                self.node.move_to(path[-1]["q"], self.stop_flag, status, speed=speed)
            else:
                self.node.replay(path, speed, self.stop_flag, status, approach=True)
            if not self.stop_flag.is_set():
                self.current_sample = target

        self.run(play, allow_during_record=True)
        self.message.setText(label)

    def toggle_real_to_sim_sync(self):
        if self.offline:
            raise RuntimeError("离线模式下不能启用实物 → 仿真镜像。")
        if self.manual.previewing or self.busy() or self.recording:
            raise RuntimeError("请先结束预览、仿真动作或录制。")
        if self.transfer.mirror_active:
            self.transfer.mirror_active = False
            self.transfer.refresh()
            self.set_notice("实物 → 仿真实时镜像已停止。", tag="仿真")
            self.tick()
            return
        if not self.feedback_tab.link_state()[0]:
            raise RuntimeError("等待直连反馈就绪后再开启实物 → 仿真实时镜像。")
        self.transfer.pause()
        self.transfer.live = True
        self.transfer.mirror_active = True
        self.transfer.refresh()
        self.set_notice("实物 → 仿真实时镜像已启动。", tag="仿真")
        self.tick()

    def has_fresh_robot_pose(self):
        tab = self.feedback_tab
        return tab.words is not None and len(tab.words) >= 36 and time.monotonic() - tab.last <= POSE_MAX_AGE

    def live_arm_angles(self):
        words = self.feedback_tab.words
        if words is None or len(words) < 36 or not self.has_fresh_robot_pose():
            raise RuntimeError("实物关节反馈缺失或已过期")
        q, _, _ = decode_telemetry(words)
        return q

    def sync_pose_match(self):
        try:
            real = self.live_arm_angles()
            _, sim = self.node.snapshot()
            differences = [abs(math.degrees(sim[name] - real[name])) for name in ARM_ORDER]
        except (RuntimeError, KeyError, IndexError) as exc:
            return False, f"关节姿态不可用 · {exc}"
        if not all(math.isfinite(value) for value in differences):
            return False, "关节反馈包含无效角度"
        index = max(range(len(differences)), key=differences.__getitem__)
        label = f"{'左臂' if index < 6 else '右臂'} J{index % 6 + 1}"
        worst = differences[index]
        return worst <= 1.0, f"最大角差 {worst:.2f}°（{label}），要求 ≤ 1.0°"

    def align_simulation_to_robot(self):
        target = self.live_arm_angles()
        speed = self.speed.value() / 100.

        def align(status):
            _, current = self.node.snapshot()
            pose = {**current, **target}
            self.node.move_to(pose, self.stop_flag, status, speed=speed)
            matched, detail = self.sync_pose_match()
            if not matched:
                raise RuntimeError(detail)
            self.current_sample = None

        self.emit_log("仿真对齐到实物姿态", tag="仿真")
        self.run(align, allow_during_record=True)

    def goto_trace_start(self):
        samples = self.entry["samples"]
        if not samples:
            raise ValueError("当前没有录制轨迹。")
        self.emit_log("仿真前往当前轨迹起点 #0", tag="仿真")
        self.dispatch_targets(dict(samples[0]["q"]))

    def run_current_trace(self):
        if len(self.entry["samples"]) < 2:
            raise ValueError("当前轨迹不足两个采样点。")
        self.replay_samples(self.entry["samples"], "当前录制", self.entry["nodes"])

    def play_selected_motion(self):
        name, samples, nodes = self.selected_motion()
        self.replay_samples(samples, name, nodes)

    def play_library_trace(self):
        index = self.library_list.currentRow()
        if index < 0:
            raise ValueError("请先在轨迹库里选中一条。")
        item = self.entry["library"][index]
        self.replay_samples(item["samples"], item["name"], item["nodes"])

    def sim_at(self, q):
        _, actual = self.node.snapshot()
        return all(abs(actual[j] - q[j]) <= (FINGER_TOL if j in FINGERS else ARM_TOL)
                   for j in JOINTS)

    def wait_sim(self, row, seconds, status):
        if not seconds:
            return
        start = None
        deadline = time.monotonic() + 5.
        while not self.stop_flag.is_set():
            now = time.monotonic()
            if not self.sim_at(row["q"]):
                if start is not None or now >= deadline:
                    raise RuntimeError("仿真未到位或停留时偏离目标，取消后续段")
            else:
                if start is None:
                    start = now
                    status(f"仿真已到位，停留 {seconds:g} s")
                if now - start >= seconds:
                    return
            self.stop_flag.wait(.02)
        raise InterruptedError("已取消到点等待")

    def replay_legs(self, samples, path, speed, status, approach=False):
        for a, b, seconds in path:
            if approach and seconds and not self.sim_at(samples[a]["q"]):
                self.node.move_to(samples[a]["q"], self.stop_flag, status)
            self.wait_sim(samples[a], seconds, status)
            self.node.replay(slice_rows(samples, a, b), speed, self.stop_flag, status, approach=approach)
            approach = False

    def replay_samples(self, samples, name, nodes=()):
        self.require_playback_allowed()
        samples = list(samples)
        if len(samples) < 2:
            raise ValueError("至少需要两个轨迹采样点才能播放。")
        speed = self.speed.value() / 100.
        self.emit_log(
            f"仿真轨迹「{name}」切片范围 #0 → #{len(samples) - 1}（共 {len(samples)} 点 · 速度 {self.speed.value()}%）",
            tag="仿真",
        )

        path = legs(nodes, 0, len(samples)-1)

        def play(status):
            status(f"检查轨迹「{name}」")
            self.replay_legs(samples, path, speed, status, approach=True)

        self.run(play, allow_during_record=True)

    def run(self, operation, allow_during_record=False):
        if self.offline:
            raise RuntimeError("离线模式只提供工作台预览与轨迹读写。")
        if self.busy() or (self.recording and not allow_during_record):
            raise RuntimeError("请先结束当前操作或录制。")
        self.transfer.pause()
        self.transfer.live = True
        self.current_sample = None
        self.stop_flag.clear()
        def work():
            try:
                operation(self.status_signal.emit)
            except Exception as e:
                self.finished.emit(str(e), False)
            else:
                self.finished.emit("完成。定位和回放已检查 Gazebo 关节反馈。", True)
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def on_finished(self, text, success):
        self.emit_log(text, INFO if success else ERROR, "仿真")
        if not success or not self.message.text().endswith(".json"):
            self.message.setText(text)
        self.worker = None

    def stop_simulation(self):
        self.transfer.pause()
        if self.busy():
            self.stop_flag.set()
            self.set_notice("正在停止仿真动作，等待当前请求退出…", tag="仿真")
        else:
            self.set_notice("已停止仿真回放", tag="仿真")

    def load_session(self, filename, *, manual=False):
        if self.manual.previewing or self.point_trace or self.recording or self.busy() or self.transfer.playback.active or (self.monitor and (self.monitor.active or self.monitor.waiting)):
            raise RuntimeError("请先结束录制、动作或回放")
        entry = read_session(filename)
        source = source_of(entry)
        if manual and source != "real":
            raise ValueError("人工示教仅打开标明实物来源的会话")
        if not source:
            choice, ok = W.QInputDialog.getItem(self, "导入旧文件", "选择来源，原件只读",
                                                list(SOURCES.values()), 0, False)
            if not ok:
                return
            source = next(key for key, label in SOURCES.items() if label == choice)
        path = Path(filename)
        resolved = path.resolve()
        folder = (DEFAULT_DIR / SOURCE_DIRECTORIES[source]).resolve()
        imported = ("record_source" not in entry or is_original(resolved)
                    or not resolved.is_relative_to(folder))
        entry["record_source"] = source
        if self.repair and self.repair.isVisible() and not self.repair.close():
            raise ValueError("请先处理正在修正的 PT 新段")
        self.switch_source(source)
        if not self.may_discard():
            return
        self.close_teach_dialog()
        self.invalidate_teach_cursor()
        self.collision_state = None
        if (source == "real" and entry.get("samples")
                and not entry.get("capture", {}).get("breaks")):
            self._auto_approve_entry(entry)
        self.entry = entry
        self.path, self.dirty = None if imported else path, False
        self.transfer.mirror_active = False
        if self.entry["library"]:
            self.activate_library_item(0, mark_dirty=False, log_change=False, sync_preview=False)
        else:
            self.active_library_index = None
            self.transfer.playback.index = 0
            self.transfer.invalidate_rows()
            self.refresh()
        self._ensure_initial_targets(overwrite=False)
        self.transfer.live = not self.transfer.rows()
        if self.transfer.rows() and not manual and not entry.get("capture", {}).get("breaks"):
            self.transfer.scrub(0)
        else:
            self.transfer.refresh()
        self.set_notice(f"已打开{SOURCES[source]}会话 {path.name}" + ("（只读导入，保存时另建副本）" if imported else ""), tag="文件")

    def open_file(self):
        folder = self.session_dir if self.session_dir.exists() else DEFAULT_DIR
        filename, _ = W.QFileDialog.getOpenFileName(self, "打开示教会话", str(folder), "JSON (*.json)")
        if filename:
            self.load_session(filename)

    def named_path(self):
        self.session_dir.mkdir(parents=True, exist_ok=True)
        proposed = self.session_dir / f"{time.strftime('teach-%Y%m%d-%H%M%S')}.json"
        filename, _ = W.QFileDialog.getSaveFileName(
            self, "保存示教文件（可在窗口内复制/删除/替换）", str(proposed), "JSON (*.json)"
        )
        if not filename:
            return None
        path = Path(filename)
        return path if path.suffix else path.with_suffix(".json")

    def write_current(self, path):
        validate_session(self.entry)
        verify_destination(DEFAULT_DIR, path, self.source, self.entry, allow_capture_update=True)
        name = path.stem if path != self.path else self.entry.get("session_name", path.stem)
        write_session(path, dict(self.entry, session_name=name))
        self.entry["session_name"] = name
        self.path, self.dirty = path, False
        self.refresh()
        self.set_notice(f"已保存{SOURCES[self.source]}会话 {path}", tag="文件")
        return True

    def save_file(self):
        if self.point_trace:
            self.finish_points(save_as=False)
            return not self.point_trace
        path = self.path or self.named_path()
        return self.write_current(path) if path else False

    def save_as(self):
        self.session_dir.mkdir(parents=True, exist_ok=True)
        if self.point_trace:
            self.finish_points(save_as=True)
            return not self.point_trace
        proposed = self.session_dir / Path(self.entry.get("session_name", time.strftime("teach-%Y%m%d-%H%M%S")) + ".json").name
        filename, _ = W.QFileDialog.getSaveFileName(self, "另存为 · 文件名即会话名称", str(proposed), "JSON (*.json)")
        if not filename:
            return False
        path = Path(filename)
        return self.write_current(path if path.suffix else path.with_suffix(".json"))

    def may_discard(self):
        if not self.dirty:
            return True
        reply = W.QMessageBox.question(
            self, "示教会话有未保存内容", f"是否保存{SOURCES[self.source]}会话？",
            W.QMessageBox.Save | W.QMessageBox.Discard | W.QMessageBox.Cancel)
        if reply == W.QMessageBox.Save:
            return self.save_file()
        return reply == W.QMessageBox.Discard

    def closeEvent(self, event):
        if self.manual.previewing:
            self.manual.raise_()
            self.message.setText("请先关闭人工示教，处理剪辑和临时移动")
            event.ignore()
            return
        if self.point_trace:
            self.message.setText("请先点击「结束示教并命名」，或明确放弃本次草稿")
            if W.QMessageBox.question(self, "未存盘的实物示教", "放弃本次分段示教并关闭？",
                                      W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
                event.ignore()
                return
            self.point_trace = None
            self.dirty = False
        if self.repair and (self.real_teach.record or self.repair.pending):
            self.repair.showNormal()
            self.repair.raise_()
            self.message.setText("请先另存或放弃 PT 新段。")
            event.ignore()
            return
        if self.monitor and (self.monitor.uploading or (self.monitor.legacy and self.monitor.started)):
            self.message.setText("请先停止旧协议使能并等待固件上传结束后退出。"
                                 if (self.monitor.legacy and self.monitor.started)
                                 else "请等待固件上传结束后退出。")
            event.ignore()
            return
        if self.busy():
            self.stop_simulation()
            event.ignore()
            return
        try:
            permitted = self.transfer.may_close() and self.may_discard()
            if permitted:
                for source, state in list(self.drafts.items()):
                    if state[2]:
                        self.switch_source(source)
                        permitted = self.may_discard()
        except (RuntimeError, ValueError, OSError) as e:
            self.message.setText(str(e))
            permitted = False
        if not permitted:
            event.ignore()
            return
        self.timer.stop()
        if self.manual:
            self.manual.close()
        if self.monitor:
            self.monitor.shutdown()
        self.feedback_tab.close_link()
        self.curve_page.close_page()
        self.transfer.close_workbench()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=87, choices=range(0, 233), metavar="ID")
    parser.add_argument("--offline", action="store_true", help="纯离线桌面预览，不连 ROS")
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1")
    app = W.QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    if args.offline:
        window = Window(OfflineNode(), args.domain, offline=True, direct=False)
        signal.signal(signal.SIGINT, lambda *_: window.close())
        window.show()
        return app.exec_()
    rclpy.init(args=[])
    reset_log()
    node = TeachNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    window = Window(node, args.domain, offline=False, direct=True)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.show()
    try:
        return app.exec_()
    finally:
        executor.shutdown()
        thread.join(timeout=3.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())

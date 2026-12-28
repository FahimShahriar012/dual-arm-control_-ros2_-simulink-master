"""TBD6 CSPACE 直连页：ROS 优先，TCP 26101 只读旁路；可选旧版本 ELF 兼容（设置中开启，默认隐藏）。"""
from pathlib import Path
import json
import re
import socket
import subprocess
import threading
import time
import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtNetwork as N, QtWidgets as W
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String, UInt8MultiArray
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory as Follow

from cspace_protocol import (CONTACT_VERSIONS, CO_BOTH, CO_CONTACT, CO_LEGACY_CONTACT,
                             LOCAL, REMOTE, UDP, WATCH, WATCH_TAG, FRAME,
                             PT_ALL, PT_LEFT, PT_RIGHT, Feedback, NAMES, Plan)
from display_format import (DEFAULT_SAMPLE_FORMAT, build_formatted_rows, dump_labels_json,
                            load_format_config, load_labels_json)
from gui_config import (FEEDBACK_FRESH_S, FEEDBACK_TIMEOUT_S,
                        MODE_SWITCH_FEEDBACK_TIMEOUT_S, MODE_SWITCH_TOTAL_TIMEOUT_S,
                        ROS_ACTION_DROP_TIMEOUT_S, ROS_FALLBACK_TIMEOUT_S)
from log_store import DEBUG, ERROR, INFO, WARN, LogStore, infer_level, ros_event_level
from sim_to_real import decode_frame, decode_telemetry
from station_diagnostics import StartupReport, inspect_management, inspect_upload, read_semaphores, ssh
from station_io import Capture, INITIAL, LABELS, LIMITS, SCALE, frame, position, upload, upload_image
from station_pose import solve
from teaching_files import review_block_reason, review_only
from transfer_widgets import make_card, make_divider


DEBUG_PORT = 26102
UPLOAD_PROBE_BACKOFF = (0.25, 0.35, 0.5, 0.8, 1.5, 3.0)
FAST_RECOVERY_WINDOW_S = 5.0
FAST_TCP_RETRY_S = 0.3
WATCH_FIRST_FRAME_TIMEOUT_S = 1.5
SEMAPHORE_PAUSE_WINDOW_S = 3.0
UNREADY_RESET_VERIFY_S = 1.5


class SendInput(W.QPlainTextEdit):
    submitted = C.pyqtSignal()

    def keyPressEvent(self, event):
        if event.key() in (C.Qt.Key_Return, C.Qt.Key_Enter):
            self.submitted.emit()
            return
        super().keyPressEvent(event)

    def insertFromMimeData(self, source):
        if source.hasText():
            self.insertPlainText(' '.join(source.text().splitlines()))


class LegacyWindow(W.QDialog):
    """The same controls have one owner, either the direct tab or this window."""
    def __init__(self, monitor):
        super().__init__(monitor.host, C.Qt.Window)
        self.monitor = monitor
        self.setWindowTitle("同步运动 · 旧版 ELF · 独占 UDP")
        self.resize(1130, 720)
        W.QVBoxLayout(self).setContentsMargins(0, 0, 0, 0)

    def reject(self):
        self.close()

    def closeEvent(self, event):
        try:
            self.monitor.close_udp()
        except RuntimeError as exc:
            self.monitor.append(str(exc), WARN, '连接')
            self.monitor.link.setText(str(exc))
            self.monitor.host.message.setText(str(exc))
            event.ignore()
            return
        event.accept()


class Monitor(W.QWidget):
    ros_frame = C.pyqtSignal(bytes, float)
    notice = C.pyqtSignal(str, int, str)
    goal_answered = C.pyqtSignal(object)
    result_answered = C.pyqtSignal(object)
    file_sent = C.pyqtSignal(str, float, object)
    uploaded = C.pyqtSignal(object)
    ssh_result = C.pyqtSignal(str, int)
    diagnostic = C.pyqtSignal(int, object, object)
    semaphore_result = C.pyqtSignal(object)

    def __init__(self, host):
        super().__init__()
        self.host = host
        self.tab = host.feedback_tab
        self.settings = self.tab.settings
        self.last_ros = self.last = self.retry = 0.
        self.telemetry = None
        self.source = ''
        self.legacy = None
        self.legacy_window = LegacyWindow(self)
        self.branch = ''
        self.begin = self.improved = 0.
        self.best = 0.
        self.legacy_compat_enabled = False
        self.saved_legacy = str(
            self.settings.value('monitor/legacy_elf_compat', False)).lower() in ('1', 'true')
        self.started = False
        self.goal = None
        self._action_future = None
        self._action_callback = None
        self._running_follow = None
        self.uploading = False
        self.upload_finished_at = 0.
        self.upload_trace = None
        self.probe_attempt = 0
        self.unready_since = 0.
        self.expected_firmware = None
        self.verified_firmware = False
        self.diagnostic_epoch = 0
        self.diagnostic_busy = False
        self.next_diagnostic = 0.
        self.next_semaphore = 0.
        self.semaphore_busy = False
        self.semaphore_values = (None, None)
        self.semaphore_updated = None
        self.semaphore_failed = False
        self.watch_connected_at = 0.
        self.feedback_ready = False
        self.log_window = None
        self.teach_dialog = None
        self.waiting = False
        self.pending_controls = []
        self.capture = self.folder = None
        self.buf = bytearray()
        self.tcp = N.QTcpSocket(self)
        self.tcp.readyRead.connect(self.read_tcp)
        self.tcp.disconnected.connect(self.on_tcp_disconnected)
        self.tcp.connected.connect(self.on_tcp_connected)

        stored = self.settings.value('monitor/expected_firmware', '', type=str)
        name, _, digest = stored.partition(':')
        if (name and Path(name).name == name and name.lower().endswith('.elf')
                and re.fullmatch(r'[0-9a-f]{64}', digest)):
            self.expected_firmware = (name, digest)

        self.labels = self._load_saved_labels()
        self.log_store = LogStore(max_entries=2000)
        self.log_level = int(self.settings.value('monitor/log_level', INFO, type=int))
        self.format_config = None
        self.format_path = self.settings.value('monitor/format_path', str(DEFAULT_SAMPLE_FORMAT), type=str)
        self.formatted_cells = []
        self._load_initial_format()

        root = W.QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # ---- 卡片 1：链路状态 ----
        status_card, status_layout = make_card(self, margins=(10, 6, 10, 6))
        self.link = W.QLabel('尚无有效状态')
        self.configure_live_label(self.link, 2)
        status_layout.addWidget(self.link)
        root.addWidget(status_card)

        # ---- 卡片 2：控制与轨迹操作 ----
        ctrl_card, ctrl_layout = make_card(self, spacing=6)
        row = W.QHBoxLayout()
        ctrl_layout.addLayout(row)
        self.common_buttons = {}
        for title, slot in (
            ('连接并启动固件', self.download),
            ('启动', self.start),
            ('停止', self.stop),
            ('关节角度', lambda: self.target(False)),
            ('移动到坐标', lambda: self.target(True)),
            ('回零', lambda: self.send_goal(np.zeros(12), label='回零')),
        ):
            button = self.button(row, title, slot)
            self.common_buttons[title] = button
            if title == '启动':
                self.start_button = button
        row.addStretch(1)

        ctrl_layout.addWidget(make_divider())

        self.stack = W.QStackedWidget()
        fixed_page = W.QWidget()
        fixed_layout = W.QVBoxLayout(fixed_page)
        fixed_layout.setContentsMargins(0, 0, 0, 0)
        fixed_layout.setSpacing(6)
        traj_row = W.QHBoxLayout()
        traj_row.setContentsMargins(0, 0, 0, 0)
        self.teach_button = self.button(traj_row, '发送当前示教轨迹', self.open_teach_dialog)
        self.teach_button.setObjectName('primary')
        self.button(traj_row, '取消轨迹并减速', self.cancel)
        traj_row.addSpacing(10)
        traj_row.addWidget(W.QLabel('轨迹速度'))
        self.speed_spin = W.QSpinBox()
        self.speed_spin.setRange(10, 100)
        self.speed_spin.setSuffix('%')
        self.speed_spin.setFixedWidth(90)
        self.host.register_speed_spin(self.speed_spin)
        traj_row.addWidget(self.speed_spin)
        traj_row.addStretch(1)
        hint = W.QLabel('预装 500 ms · 每段 100 ms · 本地采样 2 ms')
        hint.setObjectName('muted')
        traj_row.addWidget(hint)
        fixed_layout.addLayout(traj_row)
        grip_row = W.QHBoxLayout()
        grip_row.setContentsMargins(0, 0, 0, 0)
        grip_row.addWidget(W.QLabel('夹爪'))
        for side, opening, label in (
            ('left', True, '左爪开'),
            ('left', False, '左爪闭'),
            ('right', True, '右爪开'),
            ('right', False, '右爪闭'),
        ):
            self.button(grip_row, label, lambda s=side, o=opening: self.set_gripper(s, o))
        grip_row.addStretch(1)
        grip_hint = W.QLabel('仅待机 / 保持态且已授权时生效')
        grip_hint.setObjectName('muted')
        grip_row.addWidget(grip_hint)
        fixed_layout.addLayout(grip_row)
        self.stack.addWidget(fixed_page)

        legacy_page = W.QWidget()
        legacy_row = W.QHBoxLayout(legacy_page)
        legacy_row.setContentsMargins(0, 0, 0, 0)
        self.button(legacy_row, '轨迹初始姿态', lambda: self.old_action('goto'))
        self.button(legacy_row, '开启轨迹', lambda: self.old_action('play'))
        self.button(legacy_row, 'Jdata', self.jdata)
        for code, label in ((0x84, '左开'), (0x83, '左闭'), (0x184, '右开'), (0x183, '右闭')):
            self.button(legacy_row, label, lambda c=code, n=label: self.grip(c, n))
        legacy_row.addStretch(1)
        legacy_hint = W.QLabel('旧协议独占 UDP 26000/25250 · 兼容出厂 ELF')
        legacy_hint.setObjectName('muted')
        legacy_row.addWidget(legacy_hint)
        self.stack.addWidget(legacy_page)
        self.stack.setCurrentIndex(0)
        ctrl_layout.addWidget(self.stack)
        root.addWidget(ctrl_card)

        # ---- 卡片 3：实时数据表格与录制 ----
        table_card, table_layout = make_card(self, spacing=6)
        tbar = W.QHBoxLayout()
        self.record_button = self.button(tbar, '录制数据', self.record)
        self.button(tbar, '打开本次目录', lambda: self.open_record(False))
        self.button(tbar, '打开 Excel', lambda: self.open_record(True))
        tbar.addWidget(make_divider(vertical=True))
        self.button(tbar, '列名标签', self.edit_labels)
        tbar.addWidget(W.QLabel('显示'))
        self.display_mode = W.QComboBox()
        self.display_mode.addItems(['原始 56 字', '格式化显示'])
        saved_mode = int(self.settings.value('monitor/display_mode', 0, type=int))
        if saved_mode in (0, 1) and (saved_mode == 0 or self.format_config is not None):
            self.display_mode.setCurrentIndex(saved_mode)
        self.display_mode.currentIndexChanged.connect(self.on_display_mode_changed)
        tbar.addWidget(self.display_mode)
        self.format_button = self.button(tbar, '选择格式 JSON', self.choose_format_json)
        self.format_label = W.QLabel(self._format_caption())
        self.format_label.setObjectName('muted')
        tbar.addWidget(self.format_label)
        tbar.addStretch(1)
        table_layout.addLayout(tbar)

        self.table = W.QTableWidget(14, 8)
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.rebuild_table()
        table_layout.addWidget(self.table, 1)
        root.addWidget(table_card, 1)

        # ---- 卡片 4：固件诊断与日志入口 ----
        diag_card, diag_layout = make_card(self, margins=(10, 6, 10, 6), spacing=4)
        log_controls = W.QHBoxLayout()
        diag_title = W.QLabel('固件与连接状态')
        diag_title.setObjectName('heading')
        log_controls.addWidget(diag_title)
        log_controls.addStretch()
        self.expand_log_button = W.QToolButton(self)
        self.expand_log_button.setIcon(self.style().standardIcon(W.QStyle.SP_TitleBarMaxButton))
        self.expand_log_button.setToolTip('放大日志，打开独立窗口')
        self.expand_log_button.setAccessibleName('放大日志')
        self.expand_log_button.clicked.connect(self.show_log_window)
        log_controls.addWidget(self.expand_log_button)
        diag_layout.addLayout(log_controls)
        diag_layout.addWidget(make_divider())
        self.firmware_file = (f'{self.expected_firmware[0]} · 等待重新核验'
                              if self.expected_firmware else '正在查询运行文件')
        self.firmware_status = W.QLabel(
            f'文件：{self.firmware_file}\n进程：未查询\n反馈：尚无数据\n故障原因：—')
        self.configure_live_label(self.firmware_status, 6)
        self.firmware_status.setTextFormat(C.Qt.PlainText)
        diag_layout.addWidget(self.firmware_status)
        root.addWidget(diag_card)

        self.firmware_process = '未查询'
        self.firmware_issue = ''
        self.log = W.QPlainTextEdit(self)
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        self.log.setLineWrapMode(W.QPlainTextEdit.WidgetWidth)
        self.log.setVerticalScrollBarPolicy(C.Qt.ScrollBarAsNeeded)
        self.log.hide()
        self.log_follow_tail = True
        self.log_auto_scroll_box = None
        self.log_view = None
        self._programmatic_scroll = False

        self.ssh_result.connect(self.finish_ssh)
        self.notice.connect(self.append)
        self.goal_answered.connect(self.accepted, C.Qt.QueuedConnection)
        self.result_answered.connect(self.result, C.Qt.QueuedConnection)
        self.file_sent.connect(self.on_file_sent)
        self.uploaded.connect(self.upload_result)
        self.diagnostic.connect(self.apply_diagnostic)
        self.semaphore_result.connect(self.apply_semaphores)
        self.ros_frame.connect(self.from_ros)

        node = host.node
        self.debug_publisher = None
        if hasattr(node, 'create_publisher'):
            self.debug_publisher = node.create_publisher(String, '/cspace/debug_command', 10)
            node.create_subscription(
                String, '/cspace/debug_result',
                lambda msg: self.notice.emit('ROS 接收 < ' + msg.data, DEBUG, '调试'), 10)
            log_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(
                String, '/cspace/elf_log',
                lambda msg: self.notice.emit('ELF | ' + msg.data, DEBUG, 'ELF'), log_qos)
        self.power = node.create_client(SetBool, '/cspace/enable')
        self.drag = node.create_client(SetBool, '/cspace/drag')
        self.drag_add_other = node.create_client(Trigger, '/cspace/drag_add_other')
        self.compliance_unloaded = node.create_client(Trigger, '/cspace/compliance/unloaded')
        self.compliance_join_pt = node.create_client(Trigger, '/cspace/compliance/join_pt')
        self.halt = node.create_client(Trigger, '/cspace/cancel')
        self.gripper_left = node.create_client(SetBool, '/cspace/gripper/left')
        self.gripper_right = node.create_client(SetBool, '/cspace/gripper/right')
        self._mode_switch = None
        self._switch_timer = C.QTimer(self, interval=100)
        self._switch_timer.timeout.connect(self._tick_mode_switch)
        self.follow = ActionClient(node, Follow, '/cspace/follow_joint_trajectory')
        self.compliant_follow = ActionClient(node, Follow, '/cspace/follow_compliant_joint_trajectory')
        node.create_subscription(
            UInt8MultiArray, '/cspace/telemetry',
            lambda msg: self.ros_frame.emit(bytes(msg.data), time.monotonic()), 10)
        node.create_subscription(
            String, '/cspace/events',
            lambda m: self.notice.emit(m.data, ros_event_level(m.data), 'ROS'), 10)

        self.timer = C.QTimer(self, interval=10)
        self.timer.timeout.connect(self.poll)
        self.timer.start()
        self.last_draw = 0.
        self.raw = None
        self.update_start_indicator(False)

    def _load_saved_labels(self):
        raw = self.settings.value('monitor/labels', '', type=str)
        if not raw:
            return list(LABELS)
        try:
            return load_labels_json(raw)
        except Exception:
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, list) and len(parsed) == len(LABELS):
                    return [str(x) for x in parsed]
            except Exception:
                pass
        return list(LABELS)

    def _load_initial_format(self):
        candidate = Path(self.format_path) if self.format_path else DEFAULT_SAMPLE_FORMAT
        if not candidate.is_file():
            candidate = DEFAULT_SAMPLE_FORMAT
        if candidate.is_file():
            try:
                self.format_config = load_format_config(candidate, self.labels)
                self.format_path = str(candidate)
            except Exception:
                self.format_config = None

    def _format_caption(self):
        if not self.format_config:
            return '格式：未加载'
        return f"格式：{self.format_config['name']}"

    def on_display_mode_changed(self, index):
        if index == 1 and self.format_config is None:
            self.display_mode.blockSignals(True)
            self.display_mode.setCurrentIndex(0)
            self.display_mode.blockSignals(False)
            self.append('请先选择有效的格式 JSON 文件', WARN, '显示')
            return
        self.settings.setValue('monitor/display_mode', index)
        self.rebuild_table()
        self.append(f"数据表切换为：{'格式化显示' if index == 1 else '原始 56 字'}", INFO, '显示')
        self.refresh_table_values(self.last > 0 and time.monotonic() - self.last < FEEDBACK_FRESH_S)

    def choose_format_json(self):
        start_dir = str(Path(self.format_path).parent if self.format_path else DEFAULT_SAMPLE_FORMAT.parent)
        name, _ = W.QFileDialog.getOpenFileName(self, '选择格式化显示 JSON', start_dir, 'JSON (*.json)')
        if not name:
            return
        self.load_format_file(name)

    def load_format_file(self, path):
        cfg = load_format_config(path, self.labels)
        self.format_config = cfg
        self.format_path = str(path)
        self.settings.setValue('monitor/format_path', self.format_path)
        self.format_label.setText(self._format_caption())
        self.display_mode.setCurrentIndex(1)
        self.rebuild_table()
        self.refresh_table_values(self.last > 0 and time.monotonic() - self.last < FEEDBACK_FRESH_S)
        self.append(f"已加载格式 JSON：{Path(path).name}（{cfg['name']}）", INFO, '显示')

    def rebuild_table(self):
        self.table.clearSpans()
        self.formatted_cells = []
        if self.display_mode.currentIndex() == 1 and self.format_config is not None:
            pairs = self.format_config['pairs_per_row']
            cols = pairs * 2
            rows = build_formatted_rows(self.format_config, self.labels)
            self.table.setColumnCount(cols)
            self.table.setRowCount(len(rows))
            self.table.setHorizontalHeaderLabels(['字段', '数值'] * pairs)
            for r, (kind, payload) in enumerate(rows):
                if kind == 'group':
                    self.table.setSpan(r, 0, 1, cols)
                    item = W.QTableWidgetItem(payload)
                    item.setBackground(G.QColor('#f1f3f4'))
                    font = item.font()
                    font.setBold(True)
                    item.setFont(font)
                    item.setForeground(G.QColor('#202124'))
                    self.table.setItem(r, 0, item)
                else:
                    for p_idx in range(pairs):
                        c = p_idx * 2
                        if p_idx < len(payload):
                            idx, label = payload[p_idx]
                            li = W.QTableWidgetItem(label)
                            vi = W.QTableWidgetItem('—')
                            self.table.setItem(r, c, li)
                            self.table.setItem(r, c + 1, vi)
                            self.formatted_cells.append((r, c, idx, li, vi))
                        else:
                            self.table.setItem(r, c, W.QTableWidgetItem(''))
                            self.table.setItem(r, c + 1, W.QTableWidgetItem(''))
        else:
            self.table.setRowCount(14)
            self.table.setColumnCount(8)
            self.table.setHorizontalHeaderLabels(['字段', '数值'] * 4)
            for r in range(14):
                for c in range(8):
                    self.table.setItem(r, c, W.QTableWidgetItem('—'))

    def refresh_table_values(self, fresh):
        if self.raw is None:
            return
        if self.display_mode.currentIndex() == 1 and self.format_config is not None:
            for _, _, i, label_item, val_item in self.formatted_cells:
                x = self.raw[i]
                if label_item.text() != self.labels[i]:
                    label_item.setText(self.labels[i])
                val = f'{x*(SCALE if i%18<6 else .001):.3f}' if i < 36 else str(x)
                text = val if fresh or i >= 36 else '—'
                tooltip = f'字 {i+1}  {x}  0x{x&0xffffffff:08X}'
                if val_item.text() != text:
                    val_item.setText(text)
                if val_item.toolTip() != tooltip:
                    val_item.setToolTip(tooltip)
        else:
            for i, x in enumerate(self.raw):
                r, c = i % 14, i // 14 * 2
                label = self.table.item(r, c)
                if label.text() != self.labels[i]:
                    label.setText(self.labels[i])
                item = self.table.item(r, c + 1)
                val = f'{x*(SCALE if i%18<6 else .001):.3f}' if i < 36 else str(x)
                text = val if fresh or i >= 36 else '—'
                tooltip = f'字 {i+1}  {x}  0x{x&0xffffffff:08X}'
                if item.text() != text:
                    item.setText(text)
                if item.toolTip() != tooltip:
                    item.setToolTip(tooltip)

    def open_teach_dialog(self):
        if self.host.point_trace or self.host.manual.previewing:
            raise RuntimeError('请先结束实物分段示教及预览')
        if self.legacy_compat_enabled:
            raise RuntimeError('旧版兼容期间已关闭直连下发')
        from teach_dialog import TeachDialog
        if self.teach_dialog is None:
            self.teach_dialog = TeachDialog(self)
            self.teach_dialog.setAttribute(C.Qt.WA_DeleteOnClose)
            self.teach_dialog.destroyed.connect(lambda: setattr(self, 'teach_dialog', None))
        else:
            self.teach_dialog.reload_trajectories()
        self.teach_dialog.show()
        self.teach_dialog.raise_()
        self.teach_dialog.activateWindow()
        self.append('已打开示教轨迹执行窗口', INFO, '示教页')

    @property
    def active(self):
        return self._action_future is not None

    def is_motion_locked(self):
        return bool(self.active or self.waiting or self.goal is not None
                    or (self.telemetry is not None and self.telemetry.mode in (3, 4, 5)))

    def check_editor_entry(self):
        self.pending_controls = [f for f in self.pending_controls if not f.done()]
        if (self.is_motion_locked() or self.pending_controls or self.uploading
                or (self.legacy and self.started and self.branch in ('goto', 'play', 'jdata'))
                or (self.log_window and not self.ssh_send.isEnabled())):
            raise RuntimeError('请先结束实物运动、延时、固件上传或待应答的控制请求')

    def require_editor_closed(self):
        if self.host.manual.previewing:
            raise RuntimeError('人工示教弹窗已锁定实物操作，请先关闭弹窗')

    def check_switch(self):
        self.require_editor_closed()
        if (self.active or self.started or self.goal is not None or self.uploading or self.capture
                or self.host.transfer.mirror_active or self.host.recording or self.host.point_trace or self.host.busy()
                or self.host.transfer.playback.active or self.host.real_teach.record
                or (self.host.repair and self.host.repair.pending)):
            raise RuntimeError('请先停止运动、解除使能并结束镜像、录制或上传')

    def reset_link(self):
        self.tcp.abort()
        self.buf.clear()
        self.last = self.last_ros = 0.
        self.feedback_ready = self.verified_firmware = False
        self.raw = self.telemetry = self.goal = None
        self.branch = self.source = ''
        self.diagnostic_epoch += 1
        self.next_diagnostic = 0.
        self.firmware_file = self.expected_firmware[0] if self.expected_firmware else '未查询'
        self.firmware_process, self.firmware_issue = '未查询', ''
        self.tab.reset_feedback()
        self.tab.direct_status = (False, '等待旧版 UDP' if self.legacy_compat_enabled else '等待直连反馈')
        self.link.setText(self.tab.direct_status[1])
        self.host.transfer.latest_real = None
        self.host.transfer.last_real = 0
        self.last_draw = 0.
        self.host.real_teach.invalidate('连接模式切换')
        self.host.real_teach.event = None
        self.update_start_indicator(False)

    def set_legacy_compat(self, enabled):
        enabled = bool(enabled)
        if enabled == self.legacy_compat_enabled:
            return
        self.check_switch()
        if enabled:
            if self.host.node.count_publishers('/cspace/telemetry'):
                raise RuntimeError('请先退出 direct.launch.py，旧版需独占 UDP')
            self.host.close_teach_dialog()
            if self.host.repair:
                self.host.repair.close()
            if self.log_window:
                self.debug_tcp.abort()
                self.log_window.hide()
            self.host.pages.setCurrentWidget(self.host.transfer)
            self.host.pages.removeTab(self.host.pages.indexOf(self))
            self.legacy_window.layout().addWidget(self)
        else:
            self.close_udp()
            self.legacy_window.hide()
            self.host.pages.addTab(self, 'CSPACE 直连')
        if enabled:
            self.direct_expected = self.expected_firmware
            self.expected_firmware = None
        else:
            self.expected_firmware = self.direct_expected
        self.upload_finished_at = 0.
        self.upload_trace = None
        self.legacy_compat_enabled = enabled
        self.stack.setCurrentIndex(int(enabled))
        self.host.transfer.sync_button.setVisible(enabled)
        self.host.transfer.detail_column.setTabText(1, '旧版反馈' if enabled else '直连反馈')
        self.host.repair_button.setVisible(not enabled)
        for title, label in [('连接并启动固件', '上传 ELF'), ('关节角度', '关节运动'),
                             ('移动到坐标', '位置运动'), ('回零', '复位（回零）')]:
            self.common_buttons[title].setText(label if enabled else title)
        self.tab.local_label.setText('旧版 ELF · 独占 UDP' if enabled else 'ROS 优先 · TCP 26101 只读旁路')
        self.tab.details.setText('在轨迹记录页点击「同步运动」操作旧版 ELF。' if enabled
                                 else '请在「CSPACE 直连」页上传固件、使能与下发轨迹。')
        self.settings.setValue('monitor/legacy_elf_compat', enabled)
        self.reset_link()
        self.host.set_notice('已关闭直连，请在轨迹记录页打开「同步运动」' if enabled else '已恢复 CSPACE 直连')

    def open_legacy(self):
        self.require_editor_closed()
        if not self.legacy_compat_enabled:
            raise RuntimeError('请先启用旧版兼容')
        if self.legacy is None:
            if self.host.node.count_publishers('/cspace/telemetry'):
                raise RuntimeError('请先退出 direct.launch.py，旧版需独占 UDP')
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.bind((LOCAL, UDP))
                sock.setblocking(False)
            except OSError:
                sock.close()
                raise
            self.legacy = sock
            self.append(f'旧协议独占 UDP {LOCAL}:{UDP}', INFO, '连接')
        self.legacy_window.showNormal()
        self.show()
        self.legacy_window.raise_()
        self.legacy_window.activateWindow()

    def close_udp(self):
        if self.legacy:
            self.check_switch()
            self.legacy.close()
            self.legacy = None
            self.reset_link()

    def show_log_window(self):
        """单控件独占文档以保证滚动与实时刷新，窗口关闭后可再次打开。"""
        if self.log_window is None:
            self.log_window = W.QMainWindow(self, C.Qt.Window)
            self.log_window.setWindowTitle('CSPACE 运行日志')
            self.log_window.setWindowModality(C.Qt.NonModal)
            panel = W.QWidget(self.log_window)
            stack = W.QVBoxLayout(panel)
            splitter = W.QSplitter(C.Qt.Vertical)
            splitter.setChildrenCollapsible(False)
            splitter.setHandleWidth(8)
            log_panel = W.QWidget(splitter)
            log_layout = W.QVBoxLayout(log_panel)
            log_layout.setContentsMargins(0, 0, 0, 0)
            toolbar = W.QHBoxLayout()
            toolbar.addWidget(W.QLabel('实时运行日志'))
            toolbar.addStretch()
            self.log_auto_scroll_box = W.QCheckBox('自动滚动')
            self.log_auto_scroll_box.setChecked(self.log_follow_tail)
            self.log_auto_scroll_box.toggled.connect(self.on_auto_scroll_toggled)
            toolbar.addWidget(self.log_auto_scroll_box)
            self.log_bottom_button = W.QPushButton('跳到底部')
            self.log_bottom_button.clicked.connect(self.jump_log_to_bottom)
            toolbar.addWidget(self.log_bottom_button)
            self.clear_log_button = W.QPushButton('清除日志')
            self.clear_log_button.clicked.connect(self.clear_log)
            toolbar.addWidget(self.clear_log_button)
            log_layout.addLayout(toolbar)
            self.log.setParent(log_panel)
            self.log.show()
            log_layout.addWidget(self.log, 1)
            self.log.verticalScrollBar().valueChanged.connect(self.on_log_scroll)
            splitter.addWidget(log_panel)
            send_panel = W.QWidget()
            row = W.QHBoxLayout(send_panel)
            row.setContentsMargins(0, 0, 0, 0)
            controls = W.QVBoxLayout()
            self.ssh_address = W.QLabel(f'SSH root@{REMOTE}')
            controls.addWidget(self.ssh_address)
            self.ssh_mode = W.QComboBox()
            self.ssh_mode.addItems(['ROS 2 指令', 'TCP 回显测试', 'SSH 命令'])
            controls.addWidget(self.ssh_mode)
            self.debug_tcp = N.QTcpSocket(self.log_window)
            self.debug_tcp.setReadBufferSize(4096)
            self.debug_tcp.readyRead.connect(self.read_debug)
            self.debug_tcp.stateChanged.connect(self.update_debug_state)
            self.debug_tcp.errorOccurred.connect(
                lambda _: self.append('TCP 调试连接：' + self.debug_tcp.errorString(), ERROR, '调试'))
            self.debug_connect = W.QPushButton()
            self.debug_connect.clicked.connect(self.toggle_debug)
            controls.addWidget(self.debug_connect)
            self.ssh_input = SendInput()
            self.ssh_input.setPlaceholderText('输入数据，例如 1')
            self.ssh_mode.currentIndexChanged.connect(self.update_ssh_mode)
            self.ssh_input.submitted.connect(self.send_ssh)
            self.ssh_input.setMinimumHeight(48)
            self.ssh_input.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Expanding)
            row.addWidget(self.ssh_input, 1)
            self.ssh_send = W.QPushButton('发送')
            self.ssh_send.clicked.connect(self.send_ssh)
            controls.addWidget(self.ssh_send)
            controls.addStretch()
            row.addLayout(controls)
            splitter.addWidget(send_panel)
            splitter.setStretchFactor(0, 1)
            splitter.setStretchFactor(1, 0)
            stack.addWidget(splitter)
            self.log_splitter = splitter
            self.update_debug_state()
            self.update_ssh_mode(self.ssh_mode.currentIndex())
            self.log_view = self.log
            self.log_window.setCentralWidget(panel)
        self.log_window.showMaximized()
        if not self.log_splitter.property('initial_height_set'):
            self.log_splitter.setProperty('initial_height_set', True)
            C.QTimer.singleShot(0, self.initialize_send_height)
        if self.log_follow_tail:
            C.QTimer.singleShot(0, self.scroll_log_to_bottom)
        self.log_window.raise_()
        self.log_window.activateWindow()

    def _sync_auto_scroll_box(self, checked):
        if self.log_auto_scroll_box is not None and self.log_auto_scroll_box.isChecked() != checked:
            self.log_auto_scroll_box.blockSignals(True)
            self.log_auto_scroll_box.setChecked(checked)
            self.log_auto_scroll_box.blockSignals(False)

    def on_auto_scroll_toggled(self, checked):
        self.log_follow_tail = bool(checked)
        if self.log_follow_tail:
            self.scroll_log_to_bottom()

    def jump_log_to_bottom(self):
        self.log_follow_tail = True
        self._sync_auto_scroll_box(True)
        self.scroll_log_to_bottom()

    def clear_log(self):
        self.log_store.clear()
        self.log.clear()
        self.log_follow_tail = True
        self._sync_auto_scroll_box(True)

    def set_log_level(self, level):
        self.log_level = int(level)
        self.settings.setValue('monitor/log_level', self.log_level)
        self._programmatic_scroll = True
        try:
            self.log_store.render_to_widget(self.log, self.log_level)
            if self.log_follow_tail:
                bar = self.log.verticalScrollBar()
                bar.setValue(bar.maximum())
        finally:
            self._programmatic_scroll = False

    def on_log_scroll(self, value):
        if self._programmatic_scroll:
            return
        bar = self.log.verticalScrollBar()
        at_bottom = value >= bar.maximum() - 2
        self.log_follow_tail = at_bottom
        self._sync_auto_scroll_box(at_bottom)

    def scroll_log_to_bottom(self):
        self._programmatic_scroll = True
        try:
            bar = self.log.verticalScrollBar()
            bar.setValue(bar.maximum())
            self.log.viewport().update()
        finally:
            self._programmatic_scroll = False

    def initialize_send_height(self):
        available = self.log_splitter.height() - self.log_splitter.handleWidth()
        self.log_splitter.setSizes([max(0, available - 144), 144])

    def update_ssh_mode(self, index):
        self.debug_connect.setVisible(index == 1)
        self.ssh_address.setVisible(index == 2)
        self.ssh_input.setPlaceholderText('输入单条 SSH 命令' if index == 2 else '输入数据，例如 1')

    def update_debug_state(self, *_):
        state = self.debug_tcp.state()
        label = {N.QAbstractSocket.ConnectedState: '断开 TCP',
                 N.QAbstractSocket.ConnectingState: '取消连接'}
        self.debug_connect.setText(label.get(state, f'连接 TCP {REMOTE}:{DEBUG_PORT}'))

    def toggle_debug(self):
        if self.legacy_compat_enabled:
            return
        if self.debug_tcp.state() == N.QAbstractSocket.UnconnectedState:
            self.debug_tcp.connectToHost(REMOTE, DEBUG_PORT)
        else:
            self.debug_tcp.abort()

    def read_debug(self):
        while self.debug_tcp.canReadLine():
            data = bytes(self.debug_tcp.readLine()).rstrip(b'\r\n')
            self.append('接收 < ' + data.decode('utf-8', errors='replace'), DEBUG, '调试')
        if self.debug_tcp.bytesAvailable() >= 4096:
            self.append('TCP 调试连接：响应超过 4096 B 或缺少换行', ERROR, '调试')
            self.debug_tcp.abort()

    def send_ssh(self):
        if self.host.manual.previewing:
            self.append('人工示教期间已禁止调试发送', WARN, '调试')
            return
        if self.legacy_compat_enabled:
            self.append('旧版兼容期间已关闭直连调试发送', WARN, '调试')
            return
        content = self.ssh_input.toPlainText()
        if not content.strip() or not self.ssh_send.isEnabled():
            return
        mode = self.ssh_mode.currentIndex()
        if mode == 0:
            if self.debug_publisher is None or not self.debug_publisher.get_subscription_count():
                self.append('发送失败：未发现 ROS 2 指令订阅者', ERROR, '调试')
                return
            self.debug_publisher.publish(String(data=content))
            self.ssh_input.clear()
            self.append('ROS 发送 > ' + content, DEBUG, '调试')
            return
        if mode == 1:
            if self.debug_tcp.state() != N.QAbstractSocket.ConnectedState:
                self.append('发送失败：请先连接 TCP 调试端口', ERROR, '调试')
                return
            payload = content.encode('utf-8') + b'\n'
            if len(payload) > 256:
                self.append('发送失败：每行最多 256 B（含换行）', ERROR, '调试')
                return
            if self.debug_tcp.write(payload) != len(payload):
                self.append('发送失败：TCP 未接收完整数据', ERROR, '调试')
                self.debug_tcp.abort()
                return
            self.ssh_input.clear()
            self.append('发送 > ' + content, DEBUG, '调试')
            return
        self.ssh_send.setEnabled(False)
        self.ssh_input.clear()
        self.append('发送 > ' + content, DEBUG, 'SSH')

        def run():
            try:
                result = ssh(content, timeout=30)
                output = result.stdout.rstrip()
                if result.stderr:
                    output += '\n' + result.stderr.rstrip()
                message = f'接收 < SSH 退出 {result.returncode}'
                if output:
                    message += '\n' + output
                lvl = DEBUG if result.returncode == 0 else ERROR
            except Exception as exc:
                message = f'SSH 失败：{exc}'
                lvl = ERROR
            self.ssh_result.emit(message, lvl)

        threading.Thread(target=run, daemon=True).start()

    def finish_ssh(self, message, level=DEBUG):
        self.append(message, level, 'SSH')
        self.ssh_send.setEnabled(True)

    @staticmethod
    def configure_live_label(label, lines):
        label.setWordWrap(True)
        label.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
        label.setAlignment(C.Qt.AlignLeft | C.Qt.AlignTop)
        label.setFixedHeight(lines * label.fontMetrics().lineSpacing() + 4)

    @staticmethod
    def update_live_label(label, text):
        if label.text() != text:
            label.setText(text)
            label.setToolTip(text)

    def update_start_indicator(self, fresh):
        """仅以十二轴驱动状态确认使能，发送成功和轨迹模式不能代替反馈。"""
        if self.telemetry is not None:
            status = self.telemetry.status
        elif self.legacy and self.raw is not None and len(self.raw) >= 48:
            status = tuple(self.raw[36:48])
        else:
            status = ()
        enabled = bool(fresh and len(status) == 12 and
                       all((word & 0x6F) == 0x27 for word in status))
        color = '#238636' if enabled else '#ffffff'
        foreground = '#ffffff' if enabled else '#202124'
        style = f'background-color:{color};color:{foreground};border:1px solid #999;border-radius:6px;'
        if self.start_button.styleSheet() != style:
            self.start_button.setStyleSheet(style)
            self.start_button.setToolTip('十二轴反馈确认已使能' if enabled
                                         else '未确认十二轴已使能，反馈缺失或无效时也显示白色')

    def append(self, text, level=None, tag=''):
        if level is None:
            level = infer_level(text)
        entry = self.log_store.add(level, text, tag=tag)
        if level < self.log_level:
            return
        bar = self.log.verticalScrollBar()
        prev_val = bar.value()
        should_follow = self.log_follow_tail and (not self.log.isVisible() or prev_val >= bar.maximum() - 2)
        self._programmatic_scroll = True
        try:
            self.log_store.append_to_widget(self.log, entry)
            if should_follow:
                bar.setValue(bar.maximum())
            else:
                bar.setValue(prev_val)
            self.log.viewport().update()
        finally:
            self._programmatic_scroll = False
        if should_follow:
            C.QTimer.singleShot(0, lambda: self.log_follow_tail and self.scroll_log_to_bottom())

    def button(self, row, title, slot):
        b = W.QPushButton(title)
        b.clicked.connect(lambda _: self.dispatch_action(slot))
        if title == '停止':
            b.setObjectName('stopMotion')
        row.addWidget(b)
        return b

    def dispatch_action(self, slot):
        """在当前监控页保留拒绝原因，下载失败再给出可见提示框。"""
        try:
            slot()
        except (OSError, RuntimeError, InterruptedError, TimeoutError,
                ValueError, KeyError, TypeError) as exc:
            message = str(exc)
            self.append(message, ERROR, '操作')
            self.host.message.setText(message)
            if slot == self.download:
                W.QMessageBox.warning(self, '暂时无法下载 ELF', message)

    def confirm(self, text):
        return W.QMessageBox.question(
            self, '确认操作', text,
            W.QMessageBox.Yes | W.QMessageBox.No,
            W.QMessageBox.No) == W.QMessageBox.Yes

    def from_ros(self, data, stamp):
        if self.uploading or self.legacy_compat_enabled or time.monotonic() - stamp > .2:
            return
        self.last_ros = stamp
        if self.tcp.state() != N.QAbstractSocket.UnconnectedState:
            self.tcp.abort()
        self.fixed(data, 'ROS')

    def on_tcp_connected(self):
        if self.legacy_compat_enabled:
            self.tcp.abort()
            return
        self.watch_connected_at = time.monotonic()
        self.buf.clear()
        self.tcp.write(WATCH_TAG)
        trace = self.upload_trace
        if trace and trace.get('sent_at') is not None and trace.get('tcp_connected_ms') is None:
            ms = (self.watch_connected_at - trace['sent_at']) * 1000
            trace['tcp_connected_ms'] = ms
            self.append(f'步骤5 TCP旁路连上 · 发送后 {ms:.1f} ms', DEBUG, 'ELF上传')

    def on_tcp_disconnected(self):
        self.buf.clear()
        if self.source == 'TCP 只读':
            self.last = 0.
            self.tab.last = 0.
            self.verified_firmware = False
            self.unready_since = 0.
            self.next_diagnostic = 0.

    def probe_semaphores(self, now):
        if (self.uploading or
                (self.upload_finished_at > 0 and not self.verified_firmware
                 and now - self.upload_finished_at < SEMAPHORE_PAUSE_WINDOW_S)):
            return
        if self.semaphore_busy or now < self.next_semaphore:
            return
        self.semaphore_busy = True
        self.next_semaphore = now + 1.

        def worker():
            try:
                values = read_semaphores()
                result = (values, time.monotonic(), time.strftime('%H:%M:%S'))
            except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired):
                result = None
            try:
                self.semaphore_result.emit(result)
            except RuntimeError:
                pass

        threading.Thread(target=worker, daemon=True).start()

    def apply_semaphores(self, report):
        self.semaphore_busy = False
        self.semaphore_failed = report is None
        if report is not None:
            values, stamp, local_time = report
            self.semaphore_values = values
            if any(value is not None for value in values):
                self.semaphore_updated = stamp, local_time

    def semaphore_status(self, now):
        updated = self.semaphore_updated
        stale = updated is not None and (self.semaphore_failed or now - updated[0] > 2.5)
        def display(value):
            if value is None:
                return '不可读' if self.semaphore_failed or not self.semaphore_busy else '查询中'
            return f'{value}（过期）' if stale else str(value)
        first, second = map(display, self.semaphore_values)
        return f'sem_1：{first}   sem_2：{second}   最近更新：{updated[1] if updated else "—"}'

    def probe_management(self, now):
        if self.uploading or self.diagnostic_busy or now < self.next_diagnostic:
            return
        self.diagnostic_busy = True
        if self.upload_finished_at > 0 and not self.verified_firmware:
            delay = UPLOAD_PROBE_BACKOFF[min(self.probe_attempt + 1, len(UPLOAD_PROBE_BACKOFF) - 1)]
            self.probe_attempt += 1
        else:
            delay = 3.0
        self.next_diagnostic = now + delay
        if self.upload_trace is not None and not self.verified_firmware:
            self.upload_trace['next_wait_ms'] = delay * 1000
        epoch, expected = self.diagnostic_epoch, self.expected_firmware

        def worker():
            started_at = time.monotonic()
            try:
                report = inspect_upload(*expected) if expected else inspect_management()
            except Exception as exc:
                report = StartupReport(expected[0] if expected else '运行文件未知',
                                       '未知', f'SSH 管理诊断失败：{exc}')
            ssh_ms = (time.monotonic() - started_at) * 1000
            self.diagnostic.emit(epoch, report, ssh_ms)

        threading.Thread(target=worker, daemon=True).start()

    def _maybe_finish_upload_trace(self, fresh, now=None):
        trace = self.upload_trace
        if not trace or not fresh or not self.verified_firmware or trace.get('sent_at') is None:
            return
        now = time.monotonic() if now is None else now
        if trace.get('fresh_ms') is None:
            trace['fresh_ms'] = (now - trace['sent_at']) * 1000
        total_s = now - trace['start_at']
        send_ms = trace['send_ms'] if trace['send_ms'] is not None else 0.0
        t = trace.get('timings')
        send_detail = (
            f" [建连 {t['connect_ms']:.1f} / 头 {t['header_ms']:.1f} / "
            f"间隔 {t['gap_ms']:.1f} / 体 {t['body_ms']:.1f}]" if t else ''
        )
        verified_ms = trace['verified_ms'] if trace['verified_ms'] is not None else 0.0
        fresh_ms = trace['fresh_ms'] if trace['fresh_ms'] is not None else 0.0
        self.append(
            f"全流程就绪 · 端到端 {total_s:.3f} s"
            f"（校验打包 {trace['pack_ms']:.1f} ms | 本地准备 {trace['prep_ms']:.1f} ms | "
            f"TCP发送 {send_ms:.1f} ms{send_detail} | "
            f"发送→核验通过 {verified_ms:.1f} ms [SSH×{trace['probes']} 共 {trace['ssh_sum_ms']:.1f} ms] | "
            f"发送→首帧有效 {fresh_ms:.1f} ms）",
            INFO, 'ELF上传',
        )
        self.upload_trace = None

    def apply_diagnostic(self, epoch, report, elapsed_ms=None):
        self.diagnostic_busy = False
        if epoch != self.diagnostic_epoch:
            return
        was_verified = self.verified_firmware
        self.firmware_file, self.firmware_process, self.firmware_issue = report[:3]
        self.verified_firmware = report.verified
        now = time.monotonic()
        trace = self.upload_trace
        if trace is not None and trace.get('sent_at') is not None:
            trace['probes'] += 1
            ssh_ms = float(elapsed_ms) if elapsed_ms is not None else 0.0
            trace['ssh_sum_ms'] += ssh_ms
            if report.verified:
                sent_to_verified_ms = (now - trace['sent_at']) * 1000
                trace['verified_ms'] = sent_to_verified_ms
                self.append(
                    f"步骤4 SSH核验 #{trace['probes']} 耗时 {ssh_ms:.1f} ms · "
                    f"通过（{report.process}，发送后 {sent_to_verified_ms:.1f} ms）",
                    DEBUG, 'ELF上传',
                )
            else:
                detail = report.issue or report.process
                next_wait_ms = trace.get('next_wait_ms', 3000.0)
                self.append(
                    f"步骤4 SSH核验 #{trace['probes']} 耗时 {ssh_ms:.1f} ms · "
                    f"未就绪（{detail}）· 下次重试等待 {next_wait_ms:.0f} ms",
                    DEBUG, 'ELF上传',
                )
        if report.verified:
            self.probe_attempt = 0
            self.unready_since = 0.
            if not was_verified and self.upload_finished_at > 0:
                elapsed = now - self.upload_finished_at
                self.upload_finished_at = 0.
                self.append(f'工件核验通过 · 发送后 {elapsed:.3f} s · {report.process}', INFO, 'ELF上传')
            self._maybe_finish_upload_trace(self.last > 0 and now - self.last < FEEDBACK_FRESH_S, now=now)

    def read_tcp(self):
        if self.legacy_compat_enabled:
            return
        self.buf.extend(bytes(self.tcp.readAll()))
        while len(self.buf) >= FRAME.size:
            data = bytes(self.buf[:FRAME.size])
            del self.buf[:FRAME.size]
            if not self.legacy and time.monotonic() - self.last_ros > ROS_FALLBACK_TIMEOUT_S:
                self.fixed(data, 'TCP 只读')

    def fixed(self, data, source):
        if self.legacy_compat_enabled:
            return
        try:
            f = Feedback.decode(data)
        except ValueError as exc:
            self.host.real_teach.invalidate('状态帧无效')
            if self.waiting and self.teach_dialog:
                self.teach_dialog.abort_sequence('状态帧无效，已取消后续段')
            if self.host.point_trace:
                self.host.point_trace.fail(f'状态帧无效（{exc}）')
            self.tcp.abort()
            self.append(str(exc), ERROR, '协议')
            return
        if self.source != source:
            self.append('状态来源切换到 ' + source, DEBUG, '连接')
        if f.fault and (self.telemetry is None or self.telemetry.fault != f.fault):
            if f.csp and f.fault == 15:
                self.append('固件故障码 15：反馈或待发指令超过 CSP 时效限制', ERROR, '故障')
            elif f.csp and f.fault == 14:
                self.append('固件故障码 14：CSP 执行保护触发，触发判据见当拍诊断', ERROR, '故障')
            elif f.csp and f.fault == 13:
                self.append('固件故障码 13：等待主站归还命令槽超时', ERROR, '故障')
            elif f.mode == 0 and not f.valid and f.fault == 11:
                self.append('待机：反馈来源尚未确认或计数不可读（诊断码 11）', WARN, '连接')
            else:
                self.append(f'固件故障码 {f.fault} · 控制状态 {f.mode} · 有效位 {f.valid}', ERROR, '故障')
        previous = self.telemetry
        self.source = source
        self.telemetry = f
        if source == 'ROS':
            self.host.real_teach.feed(f, self.last_ros)
            if self.host.point_trace:
                self.host.point_trace.ros(f, self.last_ros)
        else:
            self.host.real_teach.invalidate('离开 ROS 直连')
            if self.host.point_trace:
                self.host.point_trace.fail(f'已离开 ROS 直连（当前反馈来源：{source}）')
        self.started = bool(f.csp and f.mode in (1, 2, 3, 4, 5))
        words = []
        for k in (0, 6):
            for arr, scale in ((f.q, SCALE), (f.v, .001), (f.tau, .001)):
                words.extend(np.rint(arr[k:k + 6] / scale).astype(int).tolist())
        words += list(f.status) + [f.mode, f.fault, f.ident, f.tick, f.end, f.serial, f.version, f.drops]
        self.accept(data, words, bool(f.valid))
        if self.waiting and self.teach_dialog:
            self.teach_dialog.check_wait()
        if self.active and (source != 'ROS' or previous.sid != f.sid):
            self.finish('ROS 直连会话已结束，上一动作结果未确认', False)

    def accept(self, data, words, valid=True):
        if self.legacy and self.host.point_trace and not valid:
            self.host.point_trace.fail('旧版反馈无效')
        if self.capture:
            try:
                self.capture.write(data, words, valid)
            except OSError as exc:
                self.append('录制异常 ' + str(exc), ERROR, '录制')
                self.capture = None
        if words is not None:
            self.raw = words
        if valid and words is not None:
            self.last = time.monotonic()
            self.tab.consume_frame(words)
        elif not valid:
            self.host.curve_page.mark_feedback_gap()
            self.last = 0.
            self.tab.last = 0.

    def poll(self):
        now = time.monotonic()
        if (self.active and now - self.last_ros > ROS_ACTION_DROP_TIMEOUT_S
                and not (self._running_follow or self.follow).server_is_ready()):
            self.finish('ROS 动作服务已断开，上一动作结果未确认', False)
        if self.legacy_compat_enabled:
            if self.legacy is None:
                return
            if self.host.node.count_publishers('/cspace/telemetry'):
                self.link.setText('检测到 ROS 直连，禁止新动作。请停稳后退出 direct.launch.py')
                self.tab.direct_status = (False, self.link.text())
                self.last = 0.
                self.tab.last = 0.
                return
        if self.legacy:
            try:
                for _ in range(64):
                    data, peer = self.legacy.recvfrom(2048)
                    if peer != (REMOTE, 26000):
                        continue
                    words = decode_frame(data) if len(data) == 232 else None
                    self.accept(data, words, words is not None)
                    self.source = '旧协议 UDP'
            except BlockingIOError:
                pass
            except OSError as exc:
                self.append(str(exc), ERROR, '旧协议')
            self.check_arrival(now)
        elif (not self.uploading and now - self.last_ros > ROS_FALLBACK_TIMEOUT_S and now > self.retry
              and self.tcp.state() == N.QAbstractSocket.UnconnectedState):
            retry_delay = (FAST_TCP_RETRY_S if self.upload_finished_at > 0
                           and now - self.upload_finished_at < FAST_RECOVERY_WINDOW_S else 2.)
            self.retry = now + retry_delay
            if self.tcp.bind(N.QHostAddress(LOCAL), 0):
                self.tcp.connectToHost(REMOTE, WATCH)
            else:
                self.tcp.abort()
        if now - self.last_draw < .1:
            return
        self.last_draw = now
        self.host.set_speed_locked(self.is_motion_locked())
        self.probe_semaphores(now)
        fresh = self.last > 0 and now - self.last < FEEDBACK_FRESH_S
        if not self.legacy and not self.uploading:
            if self.source == 'TCP 只读' or now - self.last_ros > ROS_FALLBACK_TIMEOUT_S:
                if (self.tcp.state() == N.QAbstractSocket.ConnectedState
                        and not fresh and now - self.watch_connected_at > WATCH_FIRST_FRAME_TIMEOUT_S):
                    self.tcp.abort()
            just_reset = False
            if fresh:
                self.unready_since = 0.
                trace = self.upload_trace
                if trace is not None and trace.get('sent_at') is not None:
                    if trace.get('fresh_ms') is None:
                        ms = (now - trace['sent_at']) * 1000
                        trace['fresh_ms'] = ms
                        self.append(f'步骤5 首帧有效反馈到达（{self.source}）· 发送后 {ms:.1f} ms', DEBUG, 'ELF上传')
                    if self.verified_firmware:
                        self._maybe_finish_upload_trace(True, now=now)
            else:
                if self.unready_since == 0.:
                    self.unready_since = now
                if self.verified_firmware and now - self.unready_since >= UNREADY_RESET_VERIFY_S:
                    self.verified_firmware = False
                    self.next_diagnostic = 0.
                    self.append(f'ELF 反馈失效，切回 {REMOTE} 管理诊断', WARN, '连接')
                    just_reset = True
            ready = fresh and (self.expected_firmware is None or self.verified_firmware)
            if self.feedback_ready and not ready and not self.verified_firmware and not just_reset:
                self.next_diagnostic = 0.
                self.append(f'ELF 反馈失效，切回 {REMOTE} 管理诊断', WARN, '连接')
            elif ready and not self.feedback_ready:
                self.append('ELF 反馈就绪 · ' + self.source, INFO, '连接')
            self.feedback_ready = ready
            if self.expected_firmware is None or not self.verified_firmware:
                self.probe_management(now)
        else:
            self.feedback_ready = False
            if self.legacy and not self.uploading and self.expected_firmware:
                if not self.verified_firmware:
                    self.probe_management(now)
                elif fresh:
                    self._maybe_finish_upload_trace(True, now=now)
        self.update_start_indicator(fresh)
        state = self.telemetry.summary() if self.telemetry else ('已发启动请求' if self.started else '未启动')
        _, pt_label = self.is_pt_mask()
        if pt_label:
            state = f'{state} · {pt_label}'
        role = ('' if self.telemetry.csp else '只读') if self.telemetry else ''
        if self.uploading:
            self.update_live_label(self.link, '正在发送固件文件')
        elif not self.legacy and not self.feedback_ready:
            pending = '有效反馈已收到，等待工件核验' if fresh else '等待有效 ELF 反馈'
            self.update_live_label(self.link, f'{REMOTE} 管理诊断 · {pending}')
        else:
            prefix = f'{self.source} {role}'.strip()
            self.update_live_label(self.link, f'{prefix} · 反馈有效 · {state}'
                              if fresh else f'{self.source} · 反馈失效')
        legacy_ready = self.legacy and (not self.expected_firmware or self.verified_firmware)
        self.tab.direct_status = (fresh and bool(legacy_ready or self.feedback_ready), self.link.text())
        feedback = f'{self.source}，有效' if fresh else '缺失或失效'
        fault = getattr(self.telemetry, 'fault', 0)
        issue = self.firmware_issue or (f'固件故障码 {fault}' if fault else '—')
        self.update_live_label(
            self.firmware_status,
            f'文件：{self.firmware_file}\n进程：{self.firmware_process}\n'
            f'反馈：{feedback}\n故障原因：{issue}\n{self.semaphore_status(now)}')
        self.refresh_table_values(fresh)

    def record(self):
        if self.capture:
            owner, self.capture = self.capture, None
            owner.close()
            self.record_button.setText('录制数据')
            self.append('记录已保存到 ' + str(owner.path), INFO, '录制')
            def export():
                try:
                    owner.excel()
                    self.notice.emit('工作簿生成完成', INFO, '录制')
                except Exception as exc:
                    self.notice.emit('Excel 导出失败 ' + str(exc), ERROR, '录制')
            threading.Thread(target=export, daemon=True).start()
        else:
            self.capture = Capture(self.labels)
            self.folder = self.capture.path
            self.record_button.setText('停止录制')
            self.append('开始录制数据：' + str(self.folder), INFO, '录制')

    def open_record(self, excel):
        if not self.folder:
            raise ValueError('本次未录制')
        path = self.folder / '关节反馈.xlsx' if excel else self.folder
        if not path.exists():
            raise ValueError('请结束录制并等待导出完成')
        G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(path)))
        self.append(f"打开{'Excel' if excel else '录制目录'}：{path}", INFO, '录制')

    def edit_labels(self):
        if self.capture:
            raise ValueError('请先结束录制')
        dlg = W.QDialog(self)
        dlg.setWindowTitle('列名标签（JSON 格式 · 共 56 项）')
        box = W.QVBoxLayout(dlg)
        editor = W.QPlainTextEdit(dump_labels_json(self.labels))
        editor.setMinimumSize(460, 420)
        box.addWidget(editor)

        def preset(save):
            choose = W.QFileDialog.getSaveFileName if save else W.QFileDialog.getOpenFileName
            name, _ = choose(dlg, '列名 JSON 预设', '', 'JSON (*.json)')
            if not name:
                return
            path = Path(name)
            if save:
                if path.suffix.lower() != '.json':
                    path = path.with_suffix('.json')
                names = load_labels_json(editor.toPlainText())
                path.write_text(dump_labels_json(names), encoding='utf-8')
                self.append(f'已保存列名 JSON：{path.name}', INFO, '列名')
            else:
                names = load_labels_json(path.read_text(encoding='utf-8'))
                editor.setPlainText(dump_labels_json(names))
                self.append(f'已读取列名 JSON：{path.name}', INFO, '列名')

        btn_row = W.QHBoxLayout()
        for label, fn in (
            ('读取 JSON 预设', lambda: preset(False)),
            ('保存为 JSON', lambda: preset(True)),
            ('恢复标准名称', lambda: editor.setPlainText(dump_labels_json(LABELS))),
            ('保存并应用', dlg.accept),
        ):
            self.button(btn_row, label, fn)
        box.addLayout(btn_row)
        if dlg.exec_():
            names = load_labels_json(editor.toPlainText())
            self.labels = names
            self.settings.setValue('monitor/labels', dump_labels_json(names))
            self.rebuild_table()
            self.refresh_table_values(self.last > 0 and time.monotonic() - self.last < FEEDBACK_FRESH_S)
            self.append('已应用 56 项 JSON 列名标签', INFO, '列名')

    def download(self):
        self.check_upload()
        name, _ = W.QFileDialog.getOpenFileName(self, '手动选择固件', '', 'ELF (*.elf)')
        if not name:
            return
        path = Path(name)
        pack_started = time.monotonic()
        image = upload_image(path)
        pack_ms = (time.monotonic() - pack_started) * 1000
        if not self.confirm(f'发送 {path.name} 到 {REMOTE}:11000，控制器可能立即运行。\n'
                            f'SHA-256 {image[2]}\n请确认已停止、机械臂受支撑、旧程序退出且急停可用。'):
            self.append(f'已取消上传 {path.name}', INFO, 'ELF上传')
            return
        prep_started = time.monotonic()
        self.check_upload()
        self.uploading = True
        self.upload_finished_at = 0.
        self.probe_attempt = 0
        self.unready_since = 0.
        self.diagnostic_epoch += 1
        self.expected_firmware = (path.name, image[2])
        if not self.legacy_compat_enabled:
            self.settings.setValue('monitor/expected_firmware', f'{path.name}:{image[2]}')
        self.settings.sync()
        self.verified_firmware = False
        self.firmware_file = f'{path.name} · 发送中'
        self.firmware_process = '等待核验'
        self.firmware_issue = ''
        self.telemetry = None
        self.last = 0.
        self.tcp.abort()
        prep_ms = (time.monotonic() - prep_started) * 1000
        self.upload_trace = {
            'name': path.name, 'size': len(image[1]), 'start_at': prep_started,
            'pack_ms': pack_ms, 'prep_ms': prep_ms, 'sent_at': None, 'send_ms': None,
            'timings': None, 'probes': 0, 'ssh_sum_ms': 0.0, 'verified_ms': None,
            'tcp_connected_ms': None, 'fresh_ms': None, 'next_wait_ms': UPLOAD_PROBE_BACKOFF[0] * 1000,
        }
        self.append(
            f'开始 {path.name}（{len(image[1])} B）· '
            f'步骤1 校验打包 {pack_ms:.1f} ms · 步骤2 本地准备 {prep_ms:.1f} ms',
            INFO, 'ELF上传',
        )
        def worker():
            timings = {}
            started_at = time.monotonic()
            try:
                try:
                    upload(path, image, timings=timings)
                except TypeError:
                    upload(path, image)
            except Exception as exc:
                self.uploaded.emit(StartupReport(path.name, '未核验', f'发送异常：{exc}'))
                return
            elapsed = time.monotonic() - started_at
            self.file_sent.emit(path.name, elapsed, timings or None)
        threading.Thread(target=worker, daemon=True).start()

    def on_file_sent(self, name, elapsed, timings=None):
        now = time.monotonic()
        self.uploading = False
        self.upload_finished_at = now
        self.probe_attempt = 0
        self.unready_since = 0.
        self.firmware_file = f'{name} · 已发送'
        send_ms = elapsed * 1000
        if self.upload_trace is None:
            self.upload_trace = {
                'name': name, 'size': timings.get('body_bytes', 0) if timings else 0,
                'start_at': now - elapsed, 'pack_ms': 0.0, 'prep_ms': 0.0,
                'sent_at': None, 'send_ms': None, 'timings': None, 'probes': 0,
                'ssh_sum_ms': 0.0, 'verified_ms': None, 'tcp_connected_ms': None,
                'fresh_ms': None, 'next_wait_ms': UPLOAD_PROBE_BACKOFF[0] * 1000,
            }
        self.upload_trace['sent_at'] = now
        self.upload_trace['send_ms'] = send_ms
        self.upload_trace['timings'] = dict(timings) if timings else None
        self.upload_trace['next_wait_ms'] = UPLOAD_PROBE_BACKOFF[0] * 1000
        if timings and all(k in timings for k in ('connect_ms', 'header_ms', 'gap_ms', 'body_ms')):
            header_bytes = timings.get('header_bytes', 0)
            body_bytes = timings.get('body_bytes', 0)
            self.append(
                f"步骤3 TCP发送完成 {send_ms:.1f} ms"
                f"（建连 {timings['connect_ms']:.1f} ms | "
                f"协议头 {header_bytes} B {timings['header_ms']:.1f} ms | "
                f"防粘包间隔 {timings['gap_ms']:.1f} ms | "
                f"文件体 {body_bytes} B {timings['body_ms']:.1f} ms）· "
                f"等待 {UPLOAD_PROBE_BACKOFF[0] * 1000:.0f} ms 后核验",
                DEBUG, 'ELF上传',
            )
        else:
            self.append(
                f'步骤3 TCP发送完成 {send_ms:.1f} ms · 等待 {UPLOAD_PROBE_BACKOFF[0] * 1000:.0f} ms 后核验',
                DEBUG, 'ELF上传',
            )
        self.next_diagnostic = now + UPLOAD_PROBE_BACKOFF[0]
        self.retry = now + FAST_TCP_RETRY_S

    def check_upload(self):
        self.require_editor_closed()
        reasons = []
        if self.started:
            reasons.append('当前反馈显示已使能，请先停稳并解除使能')
        if self.active:
            reasons.append('ROS 动作尚未结束')
        if self.goal is not None:
            reasons.append('旧协议单点目标尚未结束')
        if self.uploading:
            reasons.append('已有 ELF 上传任务')
        if self.capture or self.host.recording or self.host.point_trace or self.host.transfer.mirror_active:
            reasons.append('请先结束录制或镜像')
        if self.host.busy():
            reasons.append('示教或回放任务尚未结束')
        if self.host.node.count_publishers('/cspace/telemetry'):
            reasons.append('ROS 实机服务仍在发布 /cspace/telemetry，请先退出 direct.launch.py；通信超时不会使节点自动退出')
        if reasons:
            raise RuntimeError('\n'.join(reasons))

    def upload_result(self, report):
        self.uploading = False
        detail = ' · '.join(field for field in report[:3] if field)
        if self.upload_trace is not None:
            elapsed_ms = (time.monotonic() - self.upload_trace['start_at']) * 1000
            self.append(f'失败 · 耗时 {elapsed_ms:.1f} ms · {detail}', ERROR, 'ELF上传')
            self.upload_trace = None
        else:
            self.append(detail, ERROR, 'ELF上传')
        self.firmware_file, self.firmware_process, self.firmware_issue = report[:3]
        self.verified_firmware = report.verified
        self.next_diagnostic = time.monotonic() + 3.

    def fresh(self):
        if self.uploading or time.monotonic() - self.last > FEEDBACK_TIMEOUT_S or self.raw is None:
            raise RuntimeError('反馈过期、无效或正在下载固件')
        if self.expected_firmware and not self.verified_firmware:
            raise RuntimeError('运行 ELF 尚未通过工件核验')
        q = np.array([*self.raw[:6], *self.raw[18:24]]) * SCALE
        if np.any(abs(q) > LIMITS):
            raise ValueError('反馈超限')
        return q

    def legacy_point(self):
        from teach_session import ZERO
        from real_teach import STILL_DPS
        if not self.legacy or time.monotonic()-self.last > FEEDBACK_TIMEOUT_S:
            raise ValueError('等待有效旧版反馈')
        self.fresh()
        q, velocity, effort = decode_telemetry(self.raw)
        if max(abs(v) for v in velocity.values()) > np.deg2rad(STILL_DPS):
            raise ValueError(f'十二轴速度须 ≤{STILL_DPS:g}°/s')
        return dict(q={**ZERO, **q}, velocity_rad_s_or_m_s=velocity, effort_nm_or_n=effort)

    def old_send(self, packet, stopping=False):
        if not self.legacy or self.uploading:
            raise RuntimeError('旧协议未连接')
        if not stopping or packet != frame(640, [1, 0]):
            self.require_editor_closed()
            self.fresh()
            if self.host.node.count_publishers('/cspace/telemetry'):
                raise RuntimeError('检测到 ROS 服务端，禁止旧协议控制')
        if self.legacy.sendto(packet, (REMOTE, 26000)) != 56:
            raise OSError('旧协议未完整发送')
        self.append(
            f"旧协议已发出 0x{int.from_bytes(packet[:4], 'little'):08X}（56 B → {REMOTE}:26000），未确认实物动作",
            INFO, '旧协议',
        )

    def require_old(self, branches):
        if not self.legacy or not self.started or self.goal is not None or self.branch not in branches:
            raise RuntimeError('请先停止并重新启动，等待上一动作结束')
        return self.fresh()

    def old_action(self, op):
        q = self.require_old(('',) if op == 'goto' else ('goto',))
        if op == 'play' and max(abs(q - INITIAL)) > .5:
            raise ValueError('反馈未接近已核对的 Costom 首点')
        code = 641 if op == 'goto' else 642
        self.append(f"旧协议下发{'轨迹初始姿态 (goto)' if op == 'goto' else '开启轨迹 (play)'}（功能码 {code}）",
                    INFO, '旧协议')
        self.old_send(frame(code))
        self.branch = op

    def grip(self, code, label):
        val = int((code & 255) == 0x84)
        self.append(f'旧协议下发夹爪指令 {label}（功能码 0x{code:X}，参数 {val}）', INFO, '旧协议')
        self.old_send(frame(code, [val]))

    def jdata(self):
        self.require_old(('', 'jdata'))
        dlg = W.QDialog(self)
        dlg.setWindowTitle('Jdata 有符号整数组')
        form = W.QFormLayout(dlg)
        fields = []
        for i in range(13):
            field = W.QSpinBox()
            field.setRange(*((-2**31, 2**31 - 1) if i else (0, 65535)))
            form.addRow(f'数据 {i}' if i else '组号', field)
            fields.append(field)
        b = W.QPushButton('下发 Jdata')
        b.setObjectName('primary')
        b.clicked.connect(dlg.accept)
        form.addRow(b)
        if dlg.exec_():
            group, *values = [x.value() for x in fields]
            self.require_old(('', 'jdata'))
            code = (group << 16) | 136
            self.append(f'旧协议下发 Jdata（组 {group}，功能码 0x{code:X}，数据 {values}）', INFO, '旧协议')
            self.old_send(frame(code, values))
            self.branch = 'jdata'

    def check_arrival(self, now):
        if self.goal is None:
            return
        try:
            err = max(abs(self.fresh() - self.goal))
        except (RuntimeError, ValueError):
            self.goal = None
            self.host.set_speed_locked(self.is_motion_locked())
            self.append('反馈中断，无法确认到位', ERROR, '旧协议')
            return
        if err <= .05:
            self.goal = None
            self.host.set_speed_locked(self.is_motion_locked())
            self.append('十二轴反馈到位，误差 ≤ 0.05°', INFO, '旧协议')
        elif err + .05 < self.best:
            self.best, self.improved = err, now
        elif now - self.improved > 4 or now - self.begin > 30:
            self.goal = None
            self.host.set_speed_locked(self.is_motion_locked())
            self.append('到位未确认，检查实物。超时不等于停车。', WARN, '旧协议')

    def copy_joint_angles(self):
        angles = np.round(self.fresh(), 6).tolist()
        W.QApplication.clipboard().setText(json.dumps(angles, allow_nan=False))
        self.append('已复制当前 12 轴角度（LJ1 至 RJ6，单位为度）', INFO, '反馈')

    def target(self, xyz):
        q = self.fresh()
        dlg = W.QDialog(self)
        dlg.setWindowTitle('基座坐标逆解' if xyz else '关节目标')
        grid = W.QGridLayout(dlg)
        hints = solve(list(map(str, q))) if xyz else q
        names = ['X mm', 'Y mm', 'Z mm', 'γ °', 'β °', 'α °'] if xyz else [f'J{i} °' for i in range(1, 7)]
        fields = []
        for j, name in enumerate(names):
            grid.addWidget(W.QLabel(name), 0, j + 1)
        for i in range(12):
            if i % 6 == 0:
                grid.addWidget(W.QLabel('左臂' if i == 0 else '右臂'), 1 + i // 6, 0)
            e = W.QLineEdit()
            e.setPlaceholderText(f'{hints[i]:.3f}')
            grid.addWidget(e, 1 + i // 6, 1 + i % 6)
            fields.append(e)
        relative = W.QCheckBox('按角度增量')
        if not xyz:
            grid.addWidget(relative, 3, 0, 1, 2)
            copy = W.QPushButton('复制当前角度')
            copy.setAutoDefault(False)
            copy.setToolTip('复制 LJ1 至 RJ6 的实测角度，单位为度，格式为 JSON 数组')
            copy.clicked.connect(lambda: self.dispatch_action(self.copy_joint_angles))
            grid.addWidget(copy, 3, 2, 1, 2)
        ok = W.QPushButton('下发目标')
        ok.setObjectName('primary')
        ok.clicked.connect(dlg.accept)
        grid.addWidget(ok, 3, 4, 1, 3)
        if not dlg.exec_():
            return
        q = self.fresh()
        values = [e.text().strip() or '_' for e in fields]
        if xyz:
            end = np.array(solve([*map(str, q), *values]))
            label = '坐标逆解目标'
        else:
            end = np.array([a if x == '_' else float(x) + (a if relative.isChecked() else 0)
                            for x, a in zip(values, q)])
            label = '关节角度增量' if relative.isChecked() else '关节角度目标'
        self.send_goal(end, label=label)

    def send_goal(self, end, label='单点目标', on_done=None, *, compliant=True):
        """直发单点目标（无弹窗确认），写入 INFO 日志。"""
        self.require_editor_closed()
        end = np.asarray(end, dtype=float)
        if end.shape != (12,) or not np.isfinite(end).all() or np.any(abs(end) > LIMITS):
            raise ValueError('关节目标超限或无效')
        if self.legacy:
            before = self.require_old(('', 'pos'))
            packet = position(end)
            self.append(f"旧协议下发{label}（°）：{np.round(end, 3).tolist()}", INFO, '旧协议')
            self.old_send(packet)
            self.branch = 'pos'
            self.goal = end
            self.begin = self.improved = time.monotonic()
            self.best = float(max(abs(before - end)))
            self.host.set_speed_locked(self.is_motion_locked())
            return
        self.fresh()
        self.append(f"下发{label}（°）：{np.round(end, 3).tolist()}", INFO, '下发')
        self.action([(0, np.deg2rad(end))], on_done=on_done, compliant=compliant)

    def send_trajectory_slice(self, samples, start_idx, end_idx, speed_ratio, name,
                              *, sync_sim=False, on_done=None, compliant=True):
        """按起止索引切片并重算时间戳下发；日志仅输出切片范围汇总。"""
        self.require_editor_closed()
        if review_only(self.host.entry):
            raise RuntimeError(review_block_reason(self.host.entry))
        if not samples or len(samples) < 2:
            raise ValueError('轨迹点不足 2 个')
        if not (0 <= start_idx < len(samples) and 0 <= end_idx < len(samples)):
            raise ValueError('切片索引超出轨迹范围')
        if start_idx == end_idx:
            raise ValueError('起止索引相同，无需执行')
        if not 0.1 <= speed_ratio <= 1.0:
            raise ValueError('执行速度比例须在 10%–100% 之间')
        if self.host.recording or self.host.busy():
            raise RuntimeError('请先结束录制或仿真回放')
        reverse = end_idx < start_idx
        if reverse:
            sliced = list(reversed(samples[end_idx:start_idx + 1]))
            origin_t = sliced[0]['t_ns']
            stamps = [round((origin_t - x['t_ns']) / speed_ratio) for x in sliced]
        else:
            sliced = list(samples[start_idx:end_idx + 1])
            origin_t = sliced[0]['t_ns']
            stamps = [round((x['t_ns'] - origin_t) / speed_ratio) for x in sliced]
        # 防止浮点/重复时间戳导致严格递增检查失败
        for i in range(1, len(stamps)):
            if stamps[i] <= stamps[i - 1]:
                stamps[i] = stamps[i - 1] + 1_000_000
        angles = np.array([[x['q'][j] for j in NAMES] for x in sliced])
        q = self.fresh()
        if max(abs(q - np.rad2deg(angles[0]))) > .2:
            raise ValueError('起点最大偏差超过 0.2°，请先到达初始点或当前节点')
        try:
            if compliant:
                stamps, plan = Plan.retime(stamps, np.rad2deg(angles))
            else:
                plan = Plan.path(np.array(stamps) * 1e-9, np.rad2deg(angles))
        except ValueError as exc:
            err_msg = str(exc)
            if not compliant and ('速度或加速度超限' in err_msg or '重采样误差' in err_msg):
                from smooth_trajectory import smooth_slice_for_execution
                stamps, angles = smooth_slice_for_execution(sliced, speed_ratio)
                plan = Plan.path(np.array(stamps) * 1e-9, np.rad2deg(angles))
                self.append(
                    f"轨迹「{name}」切片首尾加速度超限，已自动软起停平滑（{plan.count} 段）",
                    WARN, '轨迹下发',
                )
            else:
                raise
        direction = '逆向' if reverse else '顺序'
        timing = f' · 柔顺 CSP · 预检时长 {plan.count / 10:.1f} s' if compliant else ''
        self.append(
            f"轨迹「{name}」切片范围 #{start_idx} → #{end_idx}"
            f"（共 {len(sliced)} 点 / {plan.count} 段 · {direction} · 速度设定 {round(speed_ratio * 100)}%{timing}）",
            INFO, '轨迹下发',
        )
        self.action(zip(stamps, angles), on_done=on_done, compliant=compliant)
        if sync_sim and self.host.sim_online():
            self.host.dispatch_targets(dict(sliced[-1]['q']))

    def action(self, points, on_done=None, *, compliant=False):
        if self.host.point_trace or self.host.manual.previewing:
            raise RuntimeError('请先结束实物分段示教及预览')
        self.require_ros()
        if self.active or self.waiting:
            raise RuntimeError('上一条 ROS 动作或目标点延时尚未结束')
        follow = self.compliant_follow if compliant else self.follow
        if not follow.server_is_ready():
            raise RuntimeError('柔顺 CSP 动作服务未就绪' if compliant else 'ROS 动作服务未就绪')
        f = self.telemetry
        if not f.valid or f.fault or f.mode != 2 or not f.settled:
            raise RuntimeError('等待固件反馈确认已使能并停稳')
        goal = Follow.Goal()
        goal.trajectory.joint_names = NAMES
        for stamp, q in points:
            p = JointTrajectoryPoint(positions=q.tolist())
            p.time_from_start.sec, p.time_from_start.nanosec = divmod(int(stamp), 10**9)
            goal.trajectory.points.append(p)
        future = follow.send_goal_async(goal)
        self._running_follow = follow
        self._action_future = future
        self._action_callback = on_done
        self.host.set_speed_locked(True)
        future.add_done_callback(self.goal_answered.emit)

    def accepted(self, future):
        if future is not self._action_future:
            return
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish('ROS 拒绝了目标', False)
                return
            self.append('ROS 已接收目标，等待反馈停稳', INFO, '下发')
            self._action_future = handle.get_result_async()
            self._action_future.add_done_callback(self.result_answered.emit)
        except Exception as exc:
            self.finish(str(exc), False)

    def result(self, future):
        if future is not self._action_future:
            return
        try:
            result = future.result()
        except Exception as exc:
            self.finish(str(exc), False)
            return
        if result.status == 4:
            self.finish('已确认到位', True)
        else:
            self.finish('动作未完成 ' + result.result.error_string, False)

    def finish(self, msg, ok=False):
        future, self._action_future = self._action_future, None
        self._running_follow = None
        cb, self._action_callback = self._action_callback, None
        if future is not None and not future.done():
            future.cancel()
        self.host.set_speed_locked(self.is_motion_locked())
        self.append(msg, INFO if ok else ERROR, '动作')
        if cb is not None:
            cb(bool(ok), msg)

    def require_ros(self):
        if self.legacy_compat_enabled:
            raise RuntimeError('旧版兼容期间已关闭直连')
        self.fresh()
        if self.source != 'ROS' or not self.telemetry.csp or time.monotonic() - self.last_ros > FEEDBACK_TIMEOUT_S:
            raise RuntimeError('只读状态，运动需要 ROS 直连服务和 CSP 固件')

    def service(self, client, request, label='服务'):
        stopping = (client is self.halt and isinstance(request, Trigger.Request)
                    or client is self.power and isinstance(request, SetBool.Request) and not request.data)
        if not stopping:
            self.require_editor_closed()
        if self.legacy_compat_enabled:
            raise RuntimeError('旧版兼容期间已关闭直连')
        if not client.service_is_ready():
            raise RuntimeError('ROS 服务不可用，未确认执行')
        def answered(f):
            try:
                resp = f.result()
                ok = getattr(resp, 'success', True)
                self.notice.emit(f'{label}：{resp.message}', INFO if ok else ERROR, '下发')
            except Exception as exc:
                self.notice.emit(f'{label}失败：{exc}', ERROR, '下发')
        future = client.call_async(request)
        self.pending_controls = [f for f in self.pending_controls if not f.done()]
        self.pending_controls.append(future)
        future.add_done_callback(answered)

    def start(self):
        """直发使能请求（无弹窗确认），写入 INFO 日志。"""
        self.require_editor_closed()
        if not self.legacy:
            self.require_ros()
        if self.started:
            self.append('当前已处于使能或启动状态', INFO, '旧协议' if self.legacy else '下发')
            return
        if self.legacy:
            self.append('旧协议下发启动 / 使能请求（功能码 640，[1, 1]）', INFO, '旧协议')
            self.old_send(frame(640, [1, 1]))
            self.started = True
            self.branch = ''
            return
        self.append('下发启动 / 使能请求', INFO, '下发')
        self.service(self.power, SetBool.Request(data=True), '启动')

    def set_gripper(self, side, opening):
        self.require_editor_closed()
        self.require_ros()
        client = self.gripper_left if side == 'left' else self.gripper_right
        side_label = '左爪' if side == 'left' else '右爪'
        act_label = '张开' if opening else '闭合'
        label = f'{side_label}{act_label}'
        self.append(f'下发{label}请求', INFO, '下发')
        self.service(client, SetBool.Request(data=bool(opening)), label)

    def is_pt_mask(self, f=None):
        """返回 (mask, side_label)：0/''、63/'左臂 PT'、4032/'右臂 PT'、4095/'双臂 PT'。"""
        if f is None:
            f = self.telemetry
        if f is None or not f.valid or f.fault or f.mode != 2:
            return 0, ''
        version = getattr(f, 'version', 0)
        if (version >> 28) != 13:
            return 0, ''
        mask = (version >> 8) & PT_ALL
        if mask == PT_ALL:
            return mask, '双臂 PT'
        if mask == PT_LEFT:
            return mask, '左臂 PT'
        if mask == PT_RIGHT:
            return mask, '右臂 PT'
        return mask, f'PT(0x{mask:x})' if mask else ''

    def is_pt_active(self):
        f = self.telemetry
        if f is None or not f.valid or f.fault or f.mode != 2:
            return False
        return (f.version >> 28) == 13 or not f.settled

    def add_other_arm_to_pt(self, on_done=None):
        """将另一条静止臂切入 PT 拖动模式，用于碰撞后双臂协作重教。"""
        try:
            self.require_ros()
        except (OSError, RuntimeError, ValueError) as exc:
            if on_done:
                on_done(False, str(exc))
            else:
                self.append(f'双臂切入 PT 失败：{exc}', ERROR, '模式切换')
            return
        mask, label = self.is_pt_mask()
        if mask == PT_ALL:
            if on_done:
                on_done(True, '已处于双臂 PT 模式')
            else:
                self.append('已处于双臂 PT 模式', INFO, '模式切换')
            return
        if mask not in (PT_LEFT, PT_RIGHT):
            msg = '当前未处于单臂 PT 模式'
            if on_done:
                on_done(False, msg)
            else:
                self.append(msg, WARN, '模式切换')
            return
        if not self.drag_add_other.service_is_ready():
            msg = '双臂切入 PT 服务 /cspace/drag_add_other 不可用'
            if on_done:
                on_done(False, msg)
            else:
                self.append(msg, ERROR, '模式切换')
            return
        self.append(f'当前为{label}，请求将另一臂切入 PT…', INFO, '模式切换')
        future = self.drag_add_other.call_async(Trigger.Request())
        self.pending_controls = [x for x in self.pending_controls if not x.done()]
        self.pending_controls.append(future)

        def _answered(res_future):
            try:
                resp = res_future.result()
                ok = bool(getattr(resp, 'success', False))
                msg = str(getattr(resp, 'message', '') or ('已请求切入双臂 PT' if ok else '切入双臂 PT 被拒绝'))
                self.notice.emit(f'双臂切入 PT：{msg}', INFO if ok else ERROR, '模式切换')
                if on_done:
                    on_done(ok, msg)
            except Exception as exc:
                self.notice.emit(f'双臂切入 PT 失败：{exc}', ERROR, '模式切换')
                if on_done:
                    on_done(False, str(exc))

        future.add_done_callback(_answered)

    def _abort_mode_switch(self, message=None):
        state, self._mode_switch = self._mode_switch, None
        self._switch_timer.stop()
        if state and message and state.get('on_fail'):
            state['on_fail'](message)

    def ensure_position_mode(self, on_ready, on_fail):
        """Ensure ROS direct is in settled CSP/PP position hold; auto-exit PT if needed (PT_EXIT=19 or legacy FAULT 17)."""
        try:
            self.require_ros()
        except (OSError, RuntimeError, ValueError) as exc:
            on_fail(str(exc))
            return
        if self._mode_switch is not None:
            on_fail('正在切换控制模式，请稍候')
            return
        f = self.telemetry
        if f.mode == 2 and f.settled and not f.fault and (f.version >> 28) != 13:
            on_ready()
            return
        if f.mode != 2:
            on_fail('机械臂未使能或处于故障态，请先在「CSPACE 直连」启动使能')
            return
        if not self.drag.service_is_ready():
            on_fail('PT 切换所需 ROS 服务 /cspace/drag 不可用，请先手动退出 PT')
            return
        _, pt_label = self.is_pt_mask(f)
        hint = f'（{pt_label}）' if pt_label else ''
        self.append(f'检测到处于 PT 拖动模式{hint}，正在无断电切换回位置保持态…', INFO, '模式切换')
        future = self.drag.call_async(SetBool.Request(data=False))
        self._mode_switch = {
            'step': 'drag_off',
            'future': future,
            'started': time.monotonic(),
            'idle_since': None,
            'retry_at': 0.0,
            'on_ready': on_ready,
            'on_fail': on_fail,
        }
        self._switch_timer.start()

    def ensure_pt_mode(self, on_ready, on_fail):
        """Ensure ROS direct enters PT drag mode (including after 0xc10f/0xc104/0xc00f contact stop)."""
        try:
            self.require_ros()
        except (OSError, RuntimeError, ValueError) as exc:
            on_fail(str(exc))
            return
        if self._mode_switch is not None:
            on_fail('正在切换控制模式，请稍候')
            return
        f = self.telemetry
        mask, pt_label = self.is_pt_mask(f)
        if mask == PT_ALL:
            on_ready()
            return
        if mask in (PT_LEFT, PT_RIGHT):
            expand_client = (self.drag_add_other if self.drag_add_other.service_is_ready()
                             else self.compliance_join_pt if self.compliance_join_pt.service_is_ready()
                             else None)
            if expand_client is None:
                self.append(f'当前已处于{pt_label}（未检测到双臂扩展服务，保持单臂 PT 进入重教）', WARN, '模式切换')
                on_ready()
                return
            self.append(f'检测到已处于{pt_label}，正在将另一臂切入双臂 PT 拖动模式…', INFO, '模式切换')
            future = expand_client.call_async(Trigger.Request())
            self._mode_switch = {
                'mode': 'to_pt',
                'step': 'pt_join_wait',
                'future': future,
                'started': time.monotonic(),
                'idle_since': None,
                'retry_at': 0.0,
                'on_ready': on_ready,
                'on_fail': on_fail,
            }
            self._switch_timer.start()
            return
        if f.fault:
            on_fail(f'机械臂当前有故障码 {f.fault}，请先排查清除故障后再进入 PT 重教')
            return
        ver_hi = f.version >> 16
        if f.mode == 4 and ver_hi in CONTACT_VERSIONS:
            if not self.compliance_unloaded.service_is_ready():
                on_fail('柔顺卸载确认服务 /cspace/compliance/unloaded 不可用')
                return
            tag = ('双臂' if ver_hi == CO_BOTH
                   else '单臂' if ver_hi == CO_CONTACT
                   else '旧版')
            self.append(f'检测到柔顺控制受阻（{tag} CONTACT 0x{ver_hi:04x}），正在确认卸载并切换至 PT 拖动模式…',
                        INFO, '模式切换')
            future = self.compliance_unloaded.call_async(Trigger.Request())
            self._mode_switch = {
                'mode': 'to_pt',
                'step': 'pt_unloaded',
                'future': future,
                'started': time.monotonic(),
                'idle_since': None,
                'retry_at': 0.0,
                'on_ready': on_ready,
                'on_fail': on_fail,
            }
            self._switch_timer.start()
            return
        if not self.drag.service_is_ready():
            on_fail('PT 拖动服务 /cspace/drag 不可用，请确认以 allow_drag:=true 启动')
            return
        if f.mode == 2 and f.settled:
            self.append('正在自动切入 PT 拖动模式…', INFO, '模式切换')
            future = self.drag.call_async(SetBool.Request(data=True))
            self._mode_switch = {
                'mode': 'to_pt',
                'step': 'pt_drag_on',
                'future': future,
                'started': time.monotonic(),
                'idle_since': None,
                'retry_at': 0.0,
                'on_ready': on_ready,
                'on_fail': on_fail,
            }
            self._switch_timer.start()
            return
        on_fail('请先使能机械臂并确保无故障停稳后再进入 PT 重教')

    def _tick_mode_switch(self):
        st = self._mode_switch
        if st is None:
            self._switch_timer.stop()
            return
        now = time.monotonic()
        if now - st['started'] > MODE_SWITCH_TOTAL_TIMEOUT_S:
            label = '自动切入 PT 拖动模式' if st.get('mode') == 'to_pt' else '自动退出 PT 切回位置保持态'
            self._abort_mode_switch(f'{label}超时，请核对实机状态')
            return
        f = self.telemetry
        if f is None or not f.valid or now - self.last_ros > MODE_SWITCH_FEEDBACK_TIMEOUT_S:
            self._abort_mode_switch('反馈中断，已中止自动切换')
            return
        step = st['step']
        fut = st['future']
        if step == 'pt_unloaded':
            if not fut.done():
                return
            try:
                resp = fut.result()
            except Exception as exc:
                self._abort_mode_switch(f'确认卸载失败：{exc}')
                return
            if not getattr(resp, 'success', False):
                self._abort_mode_switch(f'确认卸载被拒绝：{getattr(resp, "message", "")}')
                return
            st['step'] = 'pt_wait_hold'
            return
        if step == 'pt_wait_hold':
            if f.fault:
                self._abort_mode_switch(f'卸载等待期间出现故障码 {f.fault}')
                return
            if f.mode == 2 and (f.version >> 28) == 13:
                st['step'] = 'pt_wait_active'
                return
            if f.mode == 2 and f.settled and not f.fault:
                if not self.drag.service_is_ready():
                    self._abort_mode_switch('PT 拖动服务 /cspace/drag 不可用')
                    return
                st['future'] = self.drag.call_async(SetBool.Request(data=True))
                st['step'] = 'pt_drag_on'
            return
        if step == 'pt_drag_on':
            if not fut.done():
                return
            try:
                resp = fut.result()
            except Exception as exc:
                self._abort_mode_switch(f'切入 PT 失败：{exc}')
                return
            if not getattr(resp, 'success', False):
                self._abort_mode_switch(f'切入 PT 被拒绝：{getattr(resp, "message", "")}')
                return
            st['step'] = 'pt_wait_active'
            return
        if step == 'pt_wait_active':
            if f.fault:
                self._abort_mode_switch(f'进入 PT 期间出现故障码 {f.fault}')
                return
            if f.mode == 2 and (f.version >> 28) == 13:
                mask, _ = self.is_pt_mask(f)
                both = mask == PT_ALL
                expand_client = (self.drag_add_other if self.drag_add_other.service_is_ready()
                                 else self.compliance_join_pt if self.compliance_join_pt.service_is_ready()
                                 else None)
                if not both and expand_client is not None:
                    st['future'] = expand_client.call_async(Trigger.Request())
                    st['step'] = 'pt_join_wait'
                    return
                self.append('已自动切入 PT 拖动模式', INFO, '模式切换')
                cb = st['on_ready']
                self._mode_switch = None
                self._switch_timer.stop()
                cb()
            return
        if step == 'pt_join_wait':
            if not fut.done():
                return
            try:
                fut.result()
            except Exception:
                pass
            if f.mode == 2 and (f.version >> 28) == 13:
                self.append('已自动切入 PT 拖动模式', INFO, '模式切换')
                cb = st['on_ready']
                self._mode_switch = None
                self._switch_timer.stop()
                cb()
            return
        if step == 'drag_off':
            if not fut.done():
                return
            try:
                resp = fut.result()
            except Exception as exc:
                self._abort_mode_switch(f'退出 PT 失败：{exc}')
                return
            if not getattr(resp, 'success', True):
                self._abort_mode_switch(f'退出 PT 被拒绝：{getattr(resp, "message", "")}')
                return
            if f.mode == 2 and f.settled and not f.fault and (f.version >> 28) != 13:
                self.append('已无断电退出 PT 并进入位置保持态', INFO, '模式切换')
                cb = st['on_ready']
                self._mode_switch = None
                self._switch_timer.stop()
                cb()
                return
            st['step'] = 'wait_exit_pt'
            return
        if step == 'wait_exit_pt':
            if f.mode == 2 and f.settled and not f.fault and (f.version >> 28) != 13:
                self.append('已无断电退出 PT 并进入位置保持态', INFO, '模式切换')
                cb = st['on_ready']
                self._mode_switch = None
                self._switch_timer.stop()
                cb()
                return
            if f.mode == 0 and not f.fault:
                st['step'] = 'wait_idle'
                st['idle_since'] = now
                st['retry_at'] = now + 1.1
                return
            if f.fault and f.fault != 17:
                self._abort_mode_switch(f'退出 PT 时出现故障码 {f.fault}，请排查后再执行')
                return
            if f.mode == 6 and f.fault == 17 and max(abs(f.v)) <= 0.2:
                if not self.power.service_is_ready():
                    self._abort_mode_switch('旧版固件返回 FAULT 17，但 /cspace/enable 不可用，请手动复位')
                    return
                self.append('检测到旧版固件退出 PT 触发 FAULT 17，执行下电复位重使能流程…', WARN, '模式切换')
                st['future'] = self.power.call_async(SetBool.Request(data=False))
                st['step'] = 'wait_off'
            return
        if step == 'wait_off':
            if not fut.done():
                return
            try:
                fut.result()
            except Exception as exc:
                self._abort_mode_switch(f'清除故障 17 失败：{exc}')
                return
            st['step'] = 'wait_idle'
            st['idle_since'] = now
            st['retry_at'] = now + 1.1
            return
        if step == 'wait_idle':
            if f.fault:
                self._abort_mode_switch(f'待机时出现故障码 {f.fault}，请排查')
                return
            if f.mode != 0:
                return
            if now < st['retry_at']:
                return
            st['future'] = self.power.call_async(SetBool.Request(data=True))
            st['step'] = 'wait_arm'
            return
        if step == 'wait_arm':
            if not fut.done():
                return
            try:
                resp = fut.result()
            except Exception as exc:
                self._abort_mode_switch(f'重新使能失败：{exc}')
                return
            if resp.success:
                st['step'] = 'wait_hold'
                return
            if 'GOOD_LT_500' in (resp.message or ''):
                st['step'] = 'wait_idle'
                st['retry_at'] = now + 0.3
                return
            self._abort_mode_switch(f'重新使能被拒绝：{resp.message}')
            return
        if step == 'wait_hold':
            if f.fault:
                self._abort_mode_switch(f'使能过程中出现故障码 {f.fault}')
                return
            if f.mode == 2 and f.settled and not f.fault and (f.version >> 28) != 13:
                self.append('已自动退出 PT 并进入位置保持态', INFO, '模式切换')
                cb = st['on_ready']
                self._mode_switch = None
                self._switch_timer.stop()
                cb()

    def cancel(self):
        self._abort_mode_switch('已取消自动模式切换')
        if self.teach_dialog and self.teach_dialog.sequence:
            self.teach_dialog.abort_sequence('已取消后续轨迹段')
        self.append('下发取消轨迹并减速请求', INFO, '下发')
        self.service(self.halt, Trigger.Request(), '取消轨迹')

    def stop(self):
        self._abort_mode_switch('已停止并下电')
        if self.teach_dialog and self.teach_dialog.sequence:
            self.teach_dialog.abort_sequence('已取消后续轨迹段')
        if self.legacy:
            self.append('旧协议下发停止请求（功能码 640，[1, 0]），等待控制器反馈确认物理停车', INFO, '旧协议')
            self.old_send(frame(640, [1, 0]), True)
            self.goal = None
            self.started = False
            self.branch = ''
            self.host.set_speed_locked(self.is_motion_locked())
            return
        self.append('下发停止并下电请求，等待控制器反馈确认物理停车', INFO, '下发')
        self.service(self.power, SetBool.Request(data=False), '停止')

    def shutdown(self):
        self._abort_mode_switch()
        self.timer.stop()
        self.tcp.abort()
        if self.legacy:
            self.legacy.close()
            self.legacy = None
        if self.teach_dialog is not None:
            self.teach_dialog.close()
        if self.capture:
            self.record()

"""Display workstation feedback alongside Gazebo teaching data."""
import ipaddress
import math
import struct
import time

from realtime_push import ARM_ORDER
from PyQt5 import QtCore as C, QtNetwork as N, QtWidgets as W

HELLO = b"TBD6-PUSH/2\n"
TELEMETRY_ONLY = b"TBD6-PUSH/1\n"
READY = b"READY\n"
# 预留：本机以后直连控制器时可改 True，直接监听控制器反馈 UDP。
DIRECT_UDP_ENABLED = False
DIRECT_UDP_PORT = 25250
DIRECT_CONTROLLER_HOST = "192.168.1.99"
FRAME = struct.Struct("<58i")
ANGLE_SCALE = 360 / 131072
POSE_MAX_AGE = 1.0
STATUS_MAX_AGE = 2.0
GRIPPER_LABELS = {"left": "左夹爪", "right": "右夹爪"}


def specific_ipv4(value):
    address = ipaddress.IPv4Address(value.strip())
    if address.is_unspecified or address.is_multicast or int(address) == 0xffffffff:
        raise ValueError("请输入本接口的具体 IPv4 地址。")
    return str(address)


def decode_frame(frame):
    words = FRAME.unpack(frame)
    if words[0] != 90 or (sum(words[:57]) & 0xffffffff) != (words[-1] & 0xffffffff):
        return None
    return words[1:57]


def decode_telemetry(words):
    offsets = [(index // 6) * 18 + index % 6 for index in range(len(ARM_ORDER))]
    return tuple({name: words[offset + field] * scale for name, offset in zip(ARM_ORDER, offsets)}
                 for field, scale in ((0, math.radians(ANGLE_SCALE)),
                                      (6, math.radians(.001)), (12, .001)))


class FeedbackTab(W.QWidget):
    frame_received = C.pyqtSignal(object, object)
    feedback_lost = C.pyqtSignal()

    def __init__(self, bind, port, workstation, selected_motion, play_motion,
                 goto_start=None, run_trace=None, toggle_realtime=None, *, listen=True):
        super().__init__()
        self.listen_enabled = listen
        self.selected_motion = selected_motion
        self.goto_start = goto_start
        self.run_trace = run_trace
        self.toggle_realtime = toggle_realtime
        self.settings = C.QSettings("TBD6", "teach-gui")
        self.port = port if port is not None else self.settings.value("swift/port", 25251, type=int)
        self.bind = str(bind) if bind is not None else self.settings.value("swift/bind", "", type=str)
        self.workstation = (str(workstation) if workstation is not None
                            else self.settings.value("swift/workstation", "", type=str))
        self.client = None
        self.handshake = False
        self.protocol = None
        self.motion_epoch = 0
        self.status_stamp = 0.0
        self.words = None
        self.last = 0.0
        self.valid = self.rejected = 0
        self.armed = False
        self.started = False
        self.status_text = ""
        self.gripper_feedback = {}
        self.gripper_stamp = 0.0
        self.listen_error = ""
        self.endpoint = ""
        self.udp = None
        self.udp_port = DIRECT_UDP_PORT
        self.udp_error = ""

        layout = W.QVBoxLayout(self)

        # 连接设置：仅在显式开启工作站监听时显示（直连模式已隐藏）
        form = W.QFormLayout()
        self.local_label = W.QLabel(self.endpoint_description())
        self.local_label.setStyleSheet("color:#5f6368;")
        self.local_label.setWordWrap(True)
        layout.addWidget(self.local_label)
        self.bind_edit = W.QLineEdit(self.bind)
        self.bind_edit.setPlaceholderText("Swift 的局域网 IPv4")
        self.host_edit = W.QLineEdit(self.workstation)
        self.host_edit.setPlaceholderText("工作站的局域网 IPv4")
        form.addRow("本机监听地址", self.bind_edit)
        form.addRow("工作站", self.host_edit)
        self.apply_button = W.QPushButton("应用连接")
        self.apply_button.setEnabled(listen)
        self.apply_button.clicked.connect(self.apply_endpoint)
        if listen:
            layout.addLayout(form)
            layout.addWidget(self.apply_button, alignment=C.Qt.AlignLeft)
        else:
            self.bind_edit.hide()
            self.host_edit.hide()
            self.apply_button.hide()

        self.status = W.QLabel()
        self.stats = W.QLabel()
        for label in (self.status, self.stats):
            label.setWordWrap(True)
            label.setTextInteractionFlags(
                C.Qt.TextSelectableByMouse | C.Qt.TextSelectableByKeyboard)
            label.setFocusPolicy(C.Qt.StrongFocus)
        layout.addWidget(self.status)
        layout.addWidget(self.stats)
        self.table = W.QTableWidget(12, 4)
        self.table.setHorizontalHeaderLabels(["关节", "角度 (°)", "速度 (°/s)", "估算力矩 (N·m)"])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(self.table.fontMetrics().height()+12)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        for row in range(12):
            side = "左臂" if row < 6 else "右臂"
            for col, text in enumerate((f"{side} J{row % 6 + 1}", "—", "—", "—")):
                self.table.setItem(row, col, W.QTableWidgetItem(text))
        layout.addWidget(self.table, 1)

        grippers = W.QHBoxLayout()
        self.real_grippers = {side: W.QLabel() for side in GRIPPER_LABELS}
        for label in self.real_grippers.values():
            grippers.addWidget(label)
        grippers.addStretch(1)
        layout.addLayout(grippers)

        self.sync_button = None
        if self.toggle_realtime is not None:
            self.sync_button = W.QPushButton("同步运动")
            self.sync_button.clicked.connect(self.toggle_realtime)
            self.sync_button.setEnabled(False)
            layout.addWidget(self.sync_button, alignment=C.Qt.AlignLeft)
        self.details = W.QLabel("当前仅接收反馈" if self.toggle_realtime is None
                                else "同步运动：工作站握手成功后可用。")
        self.details.setWordWrap(True)
        self.details.setTextInteractionFlags(
            C.Qt.TextSelectableByMouse | C.Qt.TextSelectableByKeyboard)
        self.details.setFocusPolicy(C.Qt.StrongFocus)
        layout.addWidget(self.details)

        self.server = N.QTcpServer(self)
        self.server.newConnection.connect(self.accept)
        self.start_listen()
        self.local_label.setText(self.endpoint_description())
        self.timer = C.QTimer(self, interval=200)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()
        self.refresh()

    def set_sync_enabled(self, enabled, active=False):
        if self.sync_button is not None:
            self.sync_button.setEnabled(bool(enabled))
            self.sync_button.setText("停止同步" if active else "同步运动")

    def endpoint_description(self):
        if not self.listen_enabled:
            return "离线模式"
        if self.endpoint:
            return f"本机监听 · {self.endpoint}"
        return f"等待配置本机监听地址 · TCP {self.port}"

    def close_udp(self):
        if self.udp is not None:
            self.udp.close()
            self.udp.deleteLater()
            self.udp = None

    def start_listen(self):
        self.server.close()
        self.close_udp()
        if self.client is not None:
            self.client.abort()
        self.client = None
        self.reset_feedback()
        self.listen_error = ""
        self.udp_error = ""
        self.endpoint = ""
        if not self.listen_enabled:
            self.listen_error = "离线模式 · 未开启工作站监听"
            return
        try:
            bind = specific_ipv4(self.bind)
            self.workstation = specific_ipv4(self.workstation)
        except ValueError:
            self.listen_error = "请先配置 Swift 与工作站的具体 IPv4 地址"
            return
        self.endpoint = f"{bind}:{self.port}"
        if not self.server.listen(N.QHostAddress(bind), self.port):
            self.listen_error = self.server.errorString()
            return
        if DIRECT_UDP_ENABLED:
            self.start_direct_udp(bind)

    def start_direct_udp(self, bind):
        """Future direct-controller path; disabled in this phase."""
        self.udp = N.QUdpSocket(self)
        if self.udp.bind(N.QHostAddress(bind), self.udp_port):
            self.udp_port = self.udp.localPort()
            self.udp.readyRead.connect(self.read_direct_udp)
        else:
            self.udp_error = self.udp.errorString()
            self.udp.close()
            self.udp.deleteLater()
            self.udp = None

    def read_direct_udp(self):
        while self.udp is not None and self.udp.hasPendingDatagrams():
            datagram, host, _port = self.udp.readDatagram(1024)
            if host.toString() != DIRECT_CONTROLLER_HOST:
                continue
            frame = bytes(datagram)
            if len(frame) != FRAME.size:
                self.rejected += 1
                continue
            words = decode_frame(frame)
            if words is None:
                self.rejected += 1
                continue
            self.consume_frame(words)

    def parse_status(self, line):
        """解析工作站状态，夹爪可选字段为 left_gripper/right_gripper=open/closed。"""
        if not line.startswith("STATUS:"):
            return
        body = {}
        for item in line[7:].split(","):
            if "=" in item:
                key, value = item.split("=", 1)
                body[key.strip()] = value.strip()
        self.armed = body.get("armed") == "1"
        self.started = body.get("started") == "1"
        self.status_text = line
        self.status_stamp = time.monotonic()
        if not (self.armed and self.started):
            self.motion_epoch += 1
        self.gripper_feedback = {side: body.get(f"{side}_gripper") for side in GRIPPER_LABELS}
        self.gripper_stamp = time.monotonic()
        self.refresh_grippers()

    def status_state(self):
        """给检查表用：(已启用控制, 已启动, 说明文字)。"""
        if not self.handshake or not self.status_text:
            return False, False, "等待当前连接回传状态"
        if time.monotonic() - self.status_stamp > STATUS_MAX_AGE:
            return False, False, "工作站状态已过期"
        if self.protocol != HELLO:
            return False, False, "当前连接仅提供遥测"
        return self.armed, self.started, self.status_text

    def downlink_ready(self, epoch):
        armed, started, _ = self.status_state()
        return (epoch == self.motion_epoch and armed and started and self.words is not None
                and time.monotonic() - self.last <= POSE_MAX_AGE)

    def reset_feedback(self):
        self.motion_epoch += 1
        self.handshake = False
        self.protocol = None
        self.words = None
        self.last = 0.0
        self.armed = self.started = False
        self.status_stamp = self.gripper_stamp = 0.0
        self.status_text = ""
        self.gripper_feedback.clear()
        self.refresh_grippers()

    def link_state(self):
        """给检查表用：(是否可用, 说明文字)。握手未完成视为未就绪。"""
        if hasattr(self, 'direct_status'):
            return self.direct_status
        if self.client is None:
            return False, f"等待工作站 {self.workstation} 连入 {self.endpoint}"
        if not self.handshake:
            return False, "已连接，等待握手"
        return True, f"已连接 {self.endpoint}，有效帧 {self.valid}"

    def apply_endpoint(self):
        if not self.listen_enabled:
            return
        try:
            bind = specific_ipv4(self.bind_edit.text())
            host = specific_ipv4(self.host_edit.text())
        except ValueError as error:
            self.status.setText(str(error))
            return
        self.bind, self.workstation = bind, host
        self.start_listen()
        if self.server.isListening():
            self.settings.setValue("swift/bind", bind)
            self.settings.setValue("swift/workstation", host)
        self.local_label.setText(self.endpoint_description())
        self.refresh()

    def accept(self):
        while self.server.hasPendingConnections():
            client = self.server.nextPendingConnection()
            if client.peerAddress().toString() != self.workstation or self.client is not None:
                client.abort()
                client.deleteLater()
                continue
            self.client = client
            self.reset_feedback()
            self.valid = self.rejected = 0
            client.setReadBufferSize(64 * FRAME.size)
            client.readyRead.connect(self.read)
            client.disconnected.connect(self.disconnect)
            C.QTimer.singleShot(2000, lambda client=client: self.check_handshake(client))
            self.read()

    def check_handshake(self, client):
        if self.client is client and not self.handshake:
            client.abort()

    def read(self):
        client = self.client
        if client is None:
            return
        if not self.handshake:
            if client.bytesAvailable() < len(HELLO):
                return
            version = bytes(client.read(len(HELLO)))
            if version not in (HELLO, TELEMETRY_ONLY):
                client.abort()
                return
            self.protocol = version
            self.handshake = True
            client.write(READY)
        while client.bytesAvailable() > 0:
            head = bytes(client.peek(1))
            if not head:
                break
            # 'S' 开头是 STATUS 文本行，帧头 0x5A 不会混淆
            if head[0] == 0x53:
                available = bytes(client.peek(client.bytesAvailable()))
                if b"\n" not in available:
                    break
                self.parse_status(bytes(client.readLine()).decode("utf-8", "ignore").strip())
                continue
            if client.bytesAvailable() < FRAME.size:
                break
            words = decode_frame(client.read(FRAME.size))
            if words is None:
                self.rejected += 1
                continue
            self.consume_frame(words)

    def consume_frame(self, words):
        stamp = time.monotonic_ns()
        self.words = words
        self.last = stamp / 1e9
        self.valid += 1
        self.frame_received.emit(stamp, decode_telemetry(words))

    def disconnect(self):
        client = self.client
        self.client = None
        self.reset_feedback()
        self.feedback_lost.emit()
        if client is not None:
            client.deleteLater()

    def gripper_states(self):
        fresh = self.handshake and time.monotonic() - self.gripper_stamp < 2.0
        return {side: "closed" if fresh and self.gripper_feedback.get(side) == "closed" else "open"
                for side in GRIPPER_LABELS}

    def refresh_grippers(self):
        for side, state in self.gripper_states().items():
            text = "闭合" if state == "closed" else "开启"
            self.real_grippers[side].setText(f"{GRIPPER_LABELS[side]} [{text}]")

    def refresh(self):
        fresh = self.words is not None and time.monotonic() - self.last <= POSE_MAX_AGE
        self.refresh_grippers()
        if hasattr(self, 'direct_status'):
            text = self.direct_status[1]
        elif self.listen_error:
            text = f"监听失败 · {self.listen_error}"
        elif not self.handshake:
            text = f"等待工作站 {self.workstation} 主动连接 · {self.endpoint}"
        elif fresh:
            text = f"工作站已连接 · 正在接收机械臂反馈 · {self.endpoint}"
        else:
            text = "工作站已连接 · 暂无新鲜的机械臂反馈"
        self.status.setText(text)
        self.stats.setText(f"有效 {self.valid} 帧   校验失败 {self.rejected} 帧")
        for row in range(12):
            offset = row // 6 * 18 + row % 6
            for col, (shift, scale) in enumerate(((0, ANGLE_SCALE), (6, .001), (12, .001)), 1):
                self.table.item(row, col).setText(f"{self.words[offset + shift] * scale:.3f}" if fresh else "—")

    def close_link(self):
        self.timer.stop()
        self.server.close()
        self.close_udp()
        if self.client is not None:
            self.client.abort()
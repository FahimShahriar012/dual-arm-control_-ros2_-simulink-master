"""同步运动窗口：上半是状态检查，下半是操作区。

【状态判定规则 —— 不可简化】
同步运动开启后，任何一个「运动状态」都必须由双臂实物关节数据与仿真机械臂数据
双向比对得出，两者一致才算成立。只读仿真等于放弃对实物的掌控：
实物卡住、掉线、报警都会被界面掩盖成「已到达」。

例外：同步运动未开启时，只看仿真即可。

当前阶段（测试）：实物到本机的反馈通道尚未接通，因此运动状态暂时只读仿真。
接通后本模块要新增「实物角度」来源，并在 detail 里显示仿真/实物/偏差三列。

"""
from PyQt5 import QtCore as C, QtWidgets as W
from oplog import log

OK_COLOR = "#1f9d3d"
BAD_COLOR = "#c62828"


class CheckRow(W.QWidget):
    def __init__(self, title, hint):
        super().__init__()
        layout = W.QHBoxLayout(self)
        layout.setContentsMargins(0, 2, 0, 2)
        self.dot = W.QLabel("●")
        self.dot.setStyleSheet(f"color:{BAD_COLOR}; font-size:16px;")
        name = W.QLabel(title)
        name.setMinimumWidth(120)
        self.detail = W.QLabel(hint)
        self.detail.setWordWrap(True)
        self.detail.setStyleSheet("color:#777;")
        layout.addWidget(self.dot)
        layout.addWidget(name)
        layout.addWidget(self.detail, 1)

    def set_state(self, ok, detail=None):
        self.dot.setStyleSheet(f"color:{OK_COLOR if ok else BAD_COLOR}; font-size:16px;")
        if detail is not None:
            self.detail.setText(detail)
        return ok


class PreflightDialog(W.QDialog):
    def __init__(self, parent, link_state, status_state, pose_match, retreat,
                 on_start, nodes_provider, goto_sample, on_stop,
                 is_running=None, is_busy=None, align=None, can_align=None, speed_control=None,
                 reached_sample=None):
        super().__init__(parent)
        self.setWindowTitle("同步运动")
        self.setMinimumSize(580, 560)
        self.resize(680, 620)
        self.link_state = link_state
        self.status_state = status_state
        self.pose_match = pose_match
        self.retreat = retreat
        self.on_start = on_start
        self.nodes_provider = nodes_provider
        self.goto_sample = goto_sample
        self.on_stop = on_stop
        self.is_running = is_running
        self.is_busy = is_busy
        self.align = align
        self.can_align = can_align

        self.started = False
        self.pending_goal = None
        self.reached_sample = reached_sample or (lambda: None)
        self.visible_nodes = None
        self._closing = False

        box = W.QVBoxLayout(self)

        # ---- 状态区 ----
        self.row_link = CheckRow("TCP 链接", "等待工作站连入 25251")
        self.row_started = CheckRow("已启动", "等待工作站回传")
        for row in (self.row_link, self.row_started):
            box.addWidget(row)

        home_row = W.QHBoxLayout()
        self.row_pose = CheckRow("仿真 / 实物姿态", "等待两侧 12 轴反馈")
        self.home_bg = W.QPushButton("归零")
        self.home_bg.clicked.connect(self.do_retreat)
        home_row.addWidget(self.row_pose, 1)
        home_row.addWidget(self.home_bg)
        self.align_button = W.QPushButton("仿真同步到实物")
        self.align_button.clicked.connect(self.align_simulation)
        home_row.addWidget(self.align_button)
        box.addLayout(home_row)

        self.summary = W.QLabel("")
        self.summary.setWordWrap(True)
        box.addWidget(self.summary)
        box.addWidget(self._line())

        # ---- 操作区 ----
        self.op_title = W.QLabel("操作")
        box.addWidget(self.op_title)

        row = W.QHBoxLayout()
        self.home_button = W.QPushButton("到达初始位置")
        self.home_button.clicked.connect(self.go_home)
        row.addWidget(self.home_button)
        if speed_control is not None:
            row.addSpacing(12)
            row.addWidget(W.QLabel("运行速度"))
            self.speed = W.QSpinBox()
            self.speed.setRange(speed_control.minimum(), speed_control.maximum())
            self.speed.setValue(speed_control.value())
            self.speed.setSuffix(speed_control.suffix())
            self.speed.valueChanged.connect(speed_control.setValue)
            speed_control.valueChanged.connect(self.speed.setValue)
            row.addWidget(self.speed)
        row.addStretch(1)
        box.addLayout(row)

        self.list = W.QListWidget()
        box.addWidget(self.list, 1)

        row2 = W.QHBoxLayout()
        self.prev_button = W.QPushButton("上一个节点")
        self.prev_button.clicked.connect(lambda: self.step(-1))
        self.next_button = W.QPushButton("下一个节点")
        self.next_button.clicked.connect(lambda: self.step(1))
        self.stop_button = W.QPushButton("停止")
        self.stop_button.clicked.connect(self.stop)
        row2.addWidget(self.prev_button)
        row2.addWidget(self.next_button)
        row2.addWidget(self.stop_button)
        box.addLayout(row2)

        self.detail = W.QLabel("")
        self.detail.setWordWrap(True)
        box.addWidget(self.detail)

        self.timer = C.QTimer(self, interval=500)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()
        self.refresh()

    @staticmethod
    def _line():
        line = W.QFrame()
        line.setFrameShape(W.QFrame.HLine)
        line.setFrameShadow(W.QFrame.Sunken)
        return line

    def do_retreat(self):
        if not self.can_move():
            return
        self.detail.setText("正在同步归零…")
        try:
            self.retreat()
        except Exception as exc:
            self.detail.setText(f"归零失败：{exc}")
        else:
            self.pending_goal = None
            self.refresh()

    def align_simulation(self):
        if not self.align or (self.is_busy and self.is_busy()) or not (self.can_align and self.can_align()):
            return
        try:
            self.align()
        except Exception as exc:
            self.detail.setText(f"仿真对齐失败：{exc}")
        else:
            self.pending_goal = None
            self.detail.setText("正在将仿真移到实物姿态…")
            self.refresh()

    def refresh(self):
        connected, link_text = self.link_state()
        armed, started, status_text = self.status_state()
        matched, pose_text = self.pose_match()

        self.row_link.set_state(connected, link_text)
        self.row_started.set_state(armed and started, "已启用并启动" if armed and started else status_text)
        self.row_pose.set_state(matched, pose_text)

        ready = connected and armed and started and matched
        # 推送线程若已退出（网络断、异常），本地 started 也要归位
        if self.started and self.is_running is not None and not self.is_running():
            self.started = False
            self.pending_goal = None
            self.detail.setText("推送已中断，操作区已锁定。请重新点击「同步运动」。")
        if not self.started:
            if ready:
                self.summary.setText("状态就绪，正在确认急停…")
                self.summary.setStyleSheet(f"color:{OK_COLOR};")
                if not self._closing:
                    self._closing = True
                    C.QTimer.singleShot(400, self.confirm_start)
            else:
                missing = []
                if not connected: missing.append("未连接")
                if not armed: missing.append("控制未启用或状态过期")
                if not started: missing.append("未启动")
                if not matched: missing.append("姿态未对齐")
                self.summary.setText("待完成：" + "、".join(missing))
                self.summary.setStyleSheet(f"color:{BAD_COLOR};")
        elif ready:
            self.summary.setText("同步就绪 · 执行节点时才发送位置。")
            self.summary.setStyleSheet(f"color:{OK_COLOR};")
        else:
            self.summary.setText("控制条件未满足，运动按钮已锁定。")
            self.summary.setStyleSheet(f"color:{BAD_COLOR};")

        nodes = self.nodes_provider()
        if nodes != self.visible_nodes:
            self.visible_nodes = nodes
            self.list.clear()
            self.list.addItems([f"{name} · 帧 {sample+1}" for name, sample in nodes])
        busy = bool(self.is_busy and self.is_busy())
        reached = self.reached_sample()
        index = next((i for i, (_, sample) in enumerate(nodes) if sample == reached), -1)
        self.list.setCurrentRow(index)
        if self.pending_goal is not None and not busy:
            name, sample = self.pending_goal
            self.pending_goal = None
            self.detail.setText(f"已到达「{name}」" if reached == sample else f"未确认到达「{name}」")
        elif not busy and ready and not self.detail.text():
            self.detail.setText("请点「到达初始位置」开始。")

        can_move = self.started and ready and not busy
        self.home_button.setEnabled(can_move)
        self.home_bg.setEnabled(can_move)
        self.align_button.setEnabled(connected and not busy and bool(self.can_align and self.can_align()))
        can_step = can_move and index >= 0
        self.prev_button.setEnabled(can_step)
        self.next_button.setEnabled(can_step)
        self.stop_button.setEnabled(connected or self.started)

    def can_move(self):
        connected, _ = self.link_state()
        armed, started, _ = self.status_state()
        matched, detail = self.pose_match()
        if self.started and connected and armed and started and matched and not (self.is_busy and self.is_busy()):
            return True
        self.refresh()
        self.detail.setText(detail if not matched else "同步条件未满足或正在执行动作。")
        return False

    def confirm_start(self):
        connected, _ = self.link_state()
        armed, started, _ = self.status_state()
        if not (self.isVisible() and connected and armed and started and self.pose_match()[0]):
            self._closing = False
            self.refresh()
            return
        if W.QMessageBox.question(
                self, "确认急停", "急停按钮是否已放在触手可及的位置？",
                W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
            self._closing = False
            return
        self.started = True
        try:
            self.on_start()
        except Exception as exc:
            self.started = False
            self.detail.setText(f"启动失败：{exc}")
        self.refresh()

    def go_home(self):
        if not self.can_move():
            return
        log("preflight", "点击 到达初始位置")
        nodes = self.nodes_provider()
        if not nodes:
            self.detail.setText("没有节点，先在轨迹页录制并按状态打点。")
            return
        self.request_node(nodes[0], initial=True)

    def step(self, direction):
        if not self.can_move():
            return
        nodes = self.nodes_provider()
        reached = self.reached_sample()
        index = next((i for i, (_, sample) in enumerate(nodes) if sample == reached), None)
        if index is None:
            self.detail.setText("请先到达初始位置。")
            return
        index += direction
        if not 0 <= index < len(nodes):
            self.detail.setText("已经到头了。")
            return
        self.request_node(nodes[index])

    def request_node(self, node, *, initial=False):
        name, sample = node
        self.detail.setText(f"正在前往「{name}」…")
        try:
            self.goto_sample(sample, initial=initial)
        except Exception as exc:
            self.detail.setText(f"失败：{exc}")
            return
        self.pending_goal = node
        self.refresh()

    def closeEvent(self, event):
        self.timer.stop()
        if self.started or (self.is_running and self.is_running()):
            try:
                self.on_stop()
            except Exception as exc:
                log("preflight", f"停止通知失败：{exc}")
        self.started = False
        super().closeEvent(event)

    def stop(self):
        try:
            self.on_stop()
        except Exception as exc:
            self.detail.setText(f"停止失败：{exc}")
        else:
            self.started = False
            self.pending_goal = None
            self.detail.setText("已请求停止。")
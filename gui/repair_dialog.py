"""Non-modal PT guidance. Only the existing ROS server controls the arms."""
from PyQt5 import QtCore as C, QtWidgets as W

from cspace_protocol import NAMES
from teaching_files import session_path
from real_teach import LAST_TICK, angles, both_pt, save_new


class RepairDialog(W.QDialog):
    def __init__(self, host, source, directory):
        super().__init__(host, C.Qt.Window)
        self.setWindowTitle('ToValve · 25% 去程轨迹修正')
        self.resize(690, 600)
        self.host, self.source, self.directory = host, source, directory
        self.live = host.real_teach
        self.contact_key = self.pending = self.saved = None
        box = W.QVBoxLayout(self)
        box.addWidget(W.QLabel('碰撞停轨 → 卸载接管 → PT 人工拖回 → 重教并另存  ·  本窗口不发运动指令'))
        self.header = W.QLabel()
        box.addWidget(self.header)
        self.anchor = W.QComboBox()
        self.anchor.currentIndexChanged.connect(self.changed)
        box.addWidget(self.anchor)
        self.table = W.QTableWidget(6, 6)
        self.table.setHorizontalHeaderLabels(['左目标 °', '左实测 °', '左偏差 °', '右目标 °', '右实测 °', '右偏差 °'])
        self.table.setVerticalHeaderLabels([f'J{i}' for i in range(1, 7)])
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.verticalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.setMinimumHeight(210)
        for j in range(6):
            for k in range(6):
                cell = W.QTableWidgetItem('—')
                cell.setTextAlignment(C.Qt.AlignCenter)
                self.table.setItem(j, k, cell)
        box.addWidget(self.table)
        self.delta = W.QLabel()
        self.status = W.QLabel()
        self.status.setWordWrap(True)
        box.addWidget(self.delta)
        box.addWidget(self.status)
        self.confirm = W.QCheckBox('已确认双爪张开、所选点已正常通过、人工返回和新段路径净空')
        box.addWidget(self.confirm)
        row = W.QHBoxLayout()
        self.begin = W.QPushButton('开始录制 PT 新段')
        self.stop = W.QPushButton('结束并另存新轨迹')
        self.discard = W.QPushButton('放弃新段')
        for button, func in ((self.begin, self.start), (self.stop, self.finish), (self.discard, self.reset)):
            row.addWidget(button)
            button.clicked.connect(func)
        box.addLayout(row)
        self.result = W.QLabel()
        self.result.setWordWrap(True)
        self.result.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        box.addWidget(self.result)
        box.addWidget(W.QLabel('仅供复核。修正轨迹未写入接触版固件，旧路径不会自动续行。'))
        self.timer = C.QTimer(self, interval=100)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()
        self.refresh()

    def changed(self):
        self.confirm.setChecked(False)

    def refresh(self):
        if not self.isVisible() and self.contact_key is not None:
            return
        live = self.live
        if self.contact_key != live.event:
            self.contact_key = live.event
            self.anchor.clear()
            self.changed()
            for i in reversed(live.candidates(self.source)):
                t = self.source['samples'][i]['t_ns'] / self.source['samples'][104]['t_ns'] * LAST_TICK * .002
                self.anchor.addItem(f'返回原采样点 #{i}（从 0 计） · 去程 {t:.2f} s · 碰撞前 {self.contact_key[2]*.002-t:.2f} s', i)
        index = self.anchor.currentData()
        goal = None if index is None else angles(self.source['samples'][index])
        if self.contact_key:
            _, ident, tick, axis = self.contact_key
            self.header.setText(f'轨迹 {ident} · {NAMES[axis-1]} · 碰撞第 {tick} 拍 · {tick*.002:.3f} s')
        else:
            self.header.setText('已核对 ToValve · 等待本次 CONTACT，需在 PT 接管前收到停轨反馈')
        live_q = None
        can_start = can_end = False
        try:
            f = live.current()
            live_q = f.q
            if not self.contact_key:
                raise ValueError('未捕获可修正的单臂接触')
            if goal is None:
                raise ValueError('碰撞前不足 1 秒，没有可用的返回点')
            if not both_pt(f):
                raise ValueError('等待 PT_BOTH，当前请勿拖动')
            if live.record:
                live.stationary()
                can_end = True
                self.status.setText('PT 新段录制中 · 已停稳，可以结束并另存')
            else:
                live.ready(self.source, index)
                can_start = True
                self.status.setText('PT_BOTH · 已对点并停稳，请确认后开始录制')
        except ValueError as exc:
            self.status.setText(str(exc))
        if live.error:
            self.result.setText(live.error)
            self.changed()
            live.error = ''
        d = None if goal is None or live_q is None else live_q - goal
        for col, values in enumerate((goal, live_q, d)):
            for j in range(12):
                cell = self.table.item(j % 6, col + 3 * (j // 6))
                cell.setText('—' if values is None else f'{values[j]:+.3f}')
        label = '偏差 = 实测 − 目标'
        if d is not None:
            j = abs(d).argmax()
            label += f'  ·  最大偏差 {NAMES[j]} {d[j]:+.3f}°'
        if live.record:
            label += f'  ·  正在录制 {len(live.record["tail"])} 点'
        self.delta.setText(label)
        locked = bool(live.record or self.pending)
        self.anchor.setEnabled(not locked)
        self.confirm.setEnabled(not locked and goal is not None)
        self.begin.setEnabled(not locked and can_start and self.confirm.isChecked())
        self.stop.setText('重试另存' if self.pending else '结束并另存新轨迹')
        self.stop.setEnabled(bool(self.pending or can_end))
        self.discard.setEnabled(locked)

    def start(self):
        try:
            if self.live.event != self.contact_key or self.pending or self.host.busy() or self.host.recording:
                raise ValueError('请核对本次接触，先结束其他录制或播放')
            self.live.start(self.source, self.anchor.currentData(), self.confirm.isChecked())
            self.result.clear()
        except ValueError as exc:
            self.result.setText(str(exc))
        self.refresh()

    def finish(self):
        try:
            if not self.pending:
                self.pending = self.live.finish()
            name = self.host.name('保存修正会话 · 输入会话名称', 'ToValve-repair')
            if not name:
                self.refresh()
                return
            path = session_path(self.directory, name)
            self.pending['session_name'] = path.stem
            self.pending['library'][0]['name'] = path.stem
            self.saved = save_new(self.directory, 'ToValve-repair', self.pending, path=path)
            check = self.pending['capture']['preflight']
            self.pending = None
            self.changed()
            text = f'已另存 {self.saved}\n' + ('25% 轨迹数值预检通过' if check == '25%' else check)
            self.result.setText(text)
            self.host.set_notice(text, tag='轨迹修正')
        except (OSError, ValueError) as exc:
            self.result.setText(str(exc))
        self.refresh()

    def reset(self):
        if W.QMessageBox.question(self, '放弃录制', '丢弃未保存的新段？PT 状态不变。',
                                  W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) == W.QMessageBox.Yes:
            self.live.record = self.pending = None
            self.changed()
            self.result.setText('已放弃新段')
            self.refresh()

    def reject(self):
        self.close()

    def closeEvent(self, event):
        if self.live.record or self.pending:
            self.result.setText('请先另存或放弃新段，关闭窗口不会退出 PT')
            event.ignore()
        else:
            self.timer.stop()
            self.host.repair = None
            self.deleteLater()
            event.accept()

"""独立非模态示教执行窗口：选轨迹 → 可选连接仿真 → 先到初始点 → 按点/顺序/逆向执行。"""
import math
import time
import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W, sip

from cspace_protocol import NAMES, PT_ALL, PT_LEFT, PT_RIGHT, Plan
from teaching_files import review_block_reason, review_only
from waypoint_timing import delay_text, legs, slice_rows
from log_store import ERROR, INFO, WARN
from transfer_widgets import STYLE, make_card, make_divider

ARRIVED_GREEN = '#137333'


class TeachDialog(W.QDialog):
    def __init__(self, monitor):
        super().__init__(monitor, C.Qt.Window)
        self.monitor = monitor
        self.host = monitor.host
        self.setWindowTitle('TBD6 · 示教轨迹执行')
        self.setModal(False)
        self.setStyleSheet(STYLE)
        self.setMinimumSize(620, 520)
        self.resize(700, 580)

        self.sequence = None
        self.wait_timer = C.QTimer(self, interval=30, timerType=C.Qt.PreciseTimer)
        self.wait_timer.timeout.connect(self.check_wait)
        self.trajectories = []
        self.current_traj = None
        self.current_index = None
        self.at_start = False
        self.pending_target = None
        self._last_sim_online = None
        self._highlighted_index = None
        dot = G.QPixmap(10, 10)
        dot.fill(C.Qt.transparent)
        painter = G.QPainter(dot)
        painter.setRenderHint(G.QPainter.Antialiasing)
        painter.setPen(C.Qt.NoPen)
        painter.setBrush(G.QColor(ARRIVED_GREEN))
        painter.drawEllipse(1, 1, 8, 8)
        painter.end()
        self._arrived_icon = G.QIcon(dot)

        root = W.QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

        # ---- 顶部卡片：轨迹选择、仿真同步、速度 ----
        top_card, top = make_card(self, spacing=8)
        traj_row = W.QHBoxLayout()
        traj_row.addWidget(W.QLabel('选择轨迹'))
        self.trajectory_combo = W.QComboBox()
        self.trajectory_combo.currentIndexChanged.connect(self.on_trajectory_changed)
        traj_row.addWidget(self.trajectory_combo, 1)
        self.refresh_btn = W.QPushButton('刷新列表')
        self.refresh_btn.setProperty('compact', True)
        self.refresh_btn.clicked.connect(self.reload_trajectories)
        traj_row.addWidget(self.refresh_btn)
        top.addLayout(traj_row)

        top.addWidget(make_divider())

        opt_row = W.QHBoxLayout()
        self.sync_sim_check = W.QCheckBox('连接仿真同步')
        self.sync_sim_check.toggled.connect(self.on_sync_toggled)
        opt_row.addWidget(self.sync_sim_check)
        self.sim_status = W.QLabel('检测仿真状态…')
        self.sim_status.setObjectName('muted')
        opt_row.addWidget(self.sim_status, 1)
        opt_row.addWidget(W.QLabel('执行速度'))
        self.speed_spin = W.QSpinBox()
        self.speed_spin.setRange(10, 100)
        self.speed_spin.setSuffix('%')
        self.speed_spin.setFixedWidth(92)
        self.host.register_speed_spin(self.speed_spin)
        opt_row.addWidget(self.speed_spin)
        top.addLayout(opt_row)

        self.pose_row_widget = W.QWidget()
        pose_row = W.QHBoxLayout(self.pose_row_widget)
        pose_row.setContentsMargins(0, 0, 0, 0)
        self.pose_status = W.QLabel('仿真/实物姿态：未检测')
        self.pose_status.setObjectName('muted')
        pose_row.addWidget(self.pose_status, 1)
        self.align_button = W.QPushButton('仿真对齐到实物')
        self.align_button.setProperty('compact', True)
        self.align_button.clicked.connect(self.align_sim)
        pose_row.addWidget(self.align_button)
        self.pose_row_widget.hide()
        top.addWidget(self.pose_row_widget)
        root.addWidget(top_card)

        # ---- 中部卡片：轨迹节点列表 ----
        mid_card, mid = make_card(self, spacing=6)
        head = W.QHBoxLayout()
        title = W.QLabel('轨迹节点与当前进度')
        title.setObjectName('heading')
        head.addWidget(title)
        head.addStretch(1)
        self.cursor_label = W.QLabel('当前位置：尚未到达初始点')
        self.cursor_label.setObjectName('muted')
        head.addWidget(self.cursor_label)
        mid.addLayout(head)
        mid.addWidget(make_divider())
        self.node_list = W.QListWidget()
        mid.addWidget(self.node_list, 1)
        root.addWidget(mid_card, 1)

        # ---- 底部卡片：运动控制 ----
        bot_card, bot = make_card(self, spacing=8)
        row1 = W.QHBoxLayout()
        self.start_initial_button = W.QPushButton('开始 / 到达初始点')
        self.start_initial_button.setObjectName('primary')
        self.start_initial_button.clicked.connect(self.go_initial)
        row1.addWidget(self.start_initial_button)
        self.goto_selected_button = W.QPushButton('运行到选中点')
        self.goto_selected_button.clicked.connect(self.goto_selected)
        row1.addWidget(self.goto_selected_button)
        self.prev_point_button = W.QPushButton('上一点')
        self.prev_point_button.clicked.connect(lambda: self.step_node(-1))
        row1.addWidget(self.prev_point_button)
        self.next_point_button = W.QPushButton('下一点')
        self.next_point_button.clicked.connect(lambda: self.step_node(1))
        row1.addWidget(self.next_point_button)
        bot.addLayout(row1)

        row2 = W.QHBoxLayout()
        self.forward_button = W.QPushButton('顺序执行')
        self.forward_button.clicked.connect(self.run_forward)
        row2.addWidget(self.forward_button)
        self.reverse_button = W.QPushButton('逆向执行')
        self.reverse_button.clicked.connect(self.run_reverse)
        row2.addWidget(self.reverse_button)
        self.reteach_button = W.QPushButton('碰撞后重教')
        self.reteach_button.clicked.connect(lambda: self.host.dispatch(self.host.start_collision_reteach))
        row2.addWidget(self.reteach_button)
        row2.addStretch(1)
        self.cancel_button = W.QPushButton('减速取消')
        self.cancel_button.clicked.connect(self.do_cancel)
        row2.addWidget(self.cancel_button)
        self.stop_button = W.QPushButton('停止并下电')
        self.stop_button.setObjectName('stopMotion')
        self.stop_button.clicked.connect(self.do_stop)
        row2.addWidget(self.stop_button)
        bot.addLayout(row2)

        self.pt_row_widget = W.QWidget()
        pt_row = W.QHBoxLayout(self.pt_row_widget)
        pt_row.setContentsMargins(0, 0, 0, 0)
        self.pt_status_label = W.QLabel('PT 状态：未激活')
        self.pt_status_label.setObjectName('muted')
        pt_row.addWidget(self.pt_status_label, 1)
        self.expand_pt_button = W.QPushButton('双臂切入 PT')
        self.expand_pt_button.setProperty('compact', True)
        self.expand_pt_button.clicked.connect(self.expand_to_dual_pt)
        self.expand_pt_button.hide()
        pt_row.addWidget(self.expand_pt_button)
        bot.addWidget(self.pt_row_widget)

        bot.addWidget(make_divider())
        self.detail = W.QLabel('请先选择轨迹并点击「开始 / 到达初始点」。')
        self.detail.setWordWrap(True)
        self.detail.setObjectName('muted')
        bot.addWidget(self.detail)
        root.addWidget(bot_card)

        self.timer = C.QTimer(self, interval=300)
        self.timer.timeout.connect(self.refresh_state)
        self.timer.start()
        self.reload_trajectories()
        self.refresh_state()

    def _collect_trajectories(self):
        items = []
        entry = self.host.entry
        library = entry.get('library') or []
        cur_samples = entry.get('samples') or []
        if library:
            if self.host.active_library_index is None and cur_samples:
                dur = (cur_samples[-1]['t_ns'] - cur_samples[0]['t_ns']) / 1e9
                items.append({
                    'name': '新建轨迹（未入库）',
                    'samples': list(cur_samples),
                    'nodes': list(entry.get('nodes') or []),
                    'duration': max(0.0, dur),
                    'lib_index': None,
                })
            for idx, lib in enumerate(library):
                samps = lib.get('samples') or []
                dur = (samps[-1]['t_ns'] - samps[0]['t_ns']) / 1e9 if samps else 0.0
                items.append({
                    'name': str(lib.get('name', '未命名轨迹')),
                    'samples': list(samps),
                    'nodes': list(lib.get('nodes') or []),
                    'duration': max(0.0, dur),
                    'lib_index': idx,
                })
        elif cur_samples:
            dur = (cur_samples[-1]['t_ns'] - cur_samples[0]['t_ns']) / 1e9
            src = self.host.path.stem if self.host.path else '未保存会话'
            items.append({
                'name': f'当前录制（{src}）',
                'samples': list(cur_samples),
                'nodes': list(entry.get('nodes') or []),
                'duration': max(0.0, dur),
                'lib_index': None,
            })
        if review_only(entry):
            for item in items:
                item['review_only'] = True
        return items

    def reload_trajectories(self):
        if self.monitor.is_motion_locked():
            self.detail.setText('运动执行中，暂不可切换或刷新轨迹列表。')
            return
        prev_name = self.current_traj['name'] if self.current_traj else None
        self.trajectories = self._collect_trajectories()
        self.trajectory_combo.blockSignals(True)
        self.trajectory_combo.clear()
        select_idx = 0
        for i, item in enumerate(self.trajectories):
            label = f"{item['name']} · {len(item['samples'])} 点 · {item['duration']:.2f} s"
            self.trajectory_combo.addItem(label)
            if prev_name and item['name'] == prev_name:
                select_idx = i
            elif (not prev_name and self.host.active_library_index is not None
                  and item.get('lib_index') == self.host.active_library_index):
                select_idx = i
        self.trajectory_combo.blockSignals(False)
        if self.trajectories:
            self.trajectory_combo.setCurrentIndex(select_idx)
            self.on_trajectory_changed(select_idx)
        else:
            self.current_traj = None
            self.node_list.clear()
            self.at_start = False
            self.current_index = None
            self.detail.setText('当前会话与轨迹库暂无轨迹，请先在「仿真」页录制或打开轨迹文件。')

    def on_trajectory_changed(self, index):
        self.at_start = False
        self.current_index = None
        self._highlighted_index = None
        if not 0 <= index < len(self.trajectories):
            self.current_traj = None
            self.node_list.clear()
            self._refresh_arrival()
            return
        traj = self.trajectories[index]
        self.current_traj = traj
        self.node_list.clear()
        samples = traj['samples']
        nodes = traj['nodes']
        if nodes:
            for n in nodes:
                si = n['sample']
                if 0 <= si < len(samples):
                    t_s = (samples[si]['t_ns'] - samples[0]['t_ns']) / 1e9
                    item = W.QListWidgetItem(f"{n['name']} · 帧 #{si} · {t_s:.2f} s{delay_text(n)}")
                    item.setData(C.Qt.UserRole, si)
                    self.node_list.addItem(item)
        else:
            if samples:
                for label, si in (('起点', 0), ('终点', len(samples) - 1)):
                    if si == 0 or si != 0:
                        t_s = (samples[si]['t_ns'] - samples[0]['t_ns']) / 1e9
                        item = W.QListWidgetItem(f"{label} · 帧 #{si} · {t_s:.2f} s")
                        item.setData(C.Qt.UserRole, si)
                        self.node_list.addItem(item)
        self.detail.setText(f"已选择「{traj['name']}」，共 {len(samples)} 点。请先点击「开始 / 到达初始点」。")
        self.monitor.append(f"已选择轨迹「{traj['name']}」（{len(samples)} 点，{traj['duration']:.2f} s）", INFO, '示教页')
        self.refresh_state()

    def on_sync_toggled(self, checked):
        if checked and not self.host.sim_online():
            self.sync_sim_check.blockSignals(True)
            self.sync_sim_check.setChecked(False)
            self.sync_sim_check.blockSignals(False)
            return
        self.pose_row_widget.setVisible(bool(checked))
        self.monitor.append(f"示教同步仿真：{'已开启' if checked else '已关闭'}", INFO, '示教页')
        self.refresh_state()

    def _node_indices(self):
        return [self.node_list.item(i).data(C.Qt.UserRole)
                for i in range(self.node_list.count())]

    def _require_traj(self):
        if not self.current_traj or not self.current_traj['samples']:
            raise ValueError('请先选择一条有效轨迹')
        if self.current_traj.get('review_only') or review_only(self.host.entry):
            raise ValueError(review_block_reason(self.host.entry))
        return self.current_traj

    def _on_move_done(self, target_index, is_initial, ok, message):
        if sip.isdeleted(self):
            return
        self.pending_target = None
        if ok:
            self.current_index = target_index
            if is_initial:
                self.at_start = True
            msg = f'已到位：帧 #{target_index}' + ('（已解锁按点/顺序/逆向执行）' if is_initial else '')
            self.detail.setText(msg)
            self.monitor.append(msg, INFO, '示教页')
        else:
            self.detail.setText(f'动作未完成：{message}')
            self.monitor.append(f'示教动作未完成：{message}', ERROR, '示教页')
        if self.sequence:
            if not ok or not self.sequence["legs"]:
                self.abort_sequence()
            else:
                self.next_leg()
        self.refresh_state()

    def abort_sequence(self, message=""):
        self.sequence = None
        self.wait_timer.stop()
        self.monitor.waiting = False
        self.host.set_speed_locked(self.monitor.is_motion_locked())
        if message:
            self.detail.setText(message)
            self.monitor.append(message, WARN, '示教页')

    def start_sequence(self, end):
        if self.sequence or self.monitor.is_motion_locked():
            return
        try:
            traj = self._require_traj()
            start = self.current_index
            if not self.at_start or start is None or start == end:
                raise ValueError('请先到初始点，或选择另一方向')
            path = legs(traj['nodes'], start, end)
            if len(path) == 1 and not path[0][2]:
                self._dispatch_slice(end, compliant=True)
                return
            self.monitor.require_ros()
            speed = self.speed_spin.value()/100.
            # A cut creates new zero-velocity endpoints. Preflight each leg before the first GO.
            for a, b, _ in path:
                rows = slice_rows(traj['samples'], a, b)
                Plan.retime([round(r['t_ns']/speed) for r in rows],
                            np.rad2deg([[r['q'][j] for j in NAMES] for r in rows]))
            self.sequence = dict(legs=path, sid=self.monitor.telemetry.sid,
                                 sync=self.sync_sim_check.isChecked())
            self.next_leg()
        except (RuntimeError, ValueError, OSError) as exc:
            self.abort_sequence(str(exc))
        self.refresh_state()

    def next_leg(self):
        start, end, seconds = self.sequence['legs'].pop(0)
        if not seconds:
            self._dispatch_slice(end, compliant=True)
            return
        self.sequence.update(start=start, end=end, seconds=seconds, since=None,
                             serial=None, begin=time.monotonic())
        self.monitor.waiting = True
        self.host.set_speed_locked(True)
        self.wait_timer.start()
        self.check_wait()

    def check_wait(self):
        seq = self.sequence
        if not seq or not self.monitor.waiting:
            return
        try:
            mon = self.monitor
            mon.require_ros()
            f, now = mon.telemetry, time.monotonic()
            if (not f.valid or f.fault or f.sid != seq["sid"] or not mon.compliant_follow.server_is_ready()
                    or self.host.recording):
                raise RuntimeError('直连状态已变化，取消后续段')
            if seq["sync"] and (not self.sync_sim_check.isChecked() or not self.host.sim_online()):
                raise RuntimeError('仿真同步中断，取消后续段')
            if seq["serial"] is not None and (now - seq["rx"] > .2 or f.serial < seq["serial"]):
                raise RuntimeError('反馈中断或序号异常，取消后续段')
            fresh = seq["serial"] != f.serial
            if fresh:
                seq.update(serial=f.serial, rx=now)
            target = self.current_traj['samples'][seq["start"]]['q']
            at_point = (f.mode == 2 and f.settled and max(abs(f.v)) <= .2
                        and max(abs(f.q - np.rad2deg([target[j] for j in NAMES]))) <= .2)
            if seq['sync']:
                at_point = at_point and not self.host.busy() and self.host.sim_at(target)
            if seq["since"] is None:
                if not at_point:
                    if now - seq['begin'] > 5.:
                        raise RuntimeError('未确认到位，取消后续段')
                    self.detail.setText('等待反馈确认到位')
                    return
                seq.update(since=now, ident=f.ident)
            if not at_point or f.ident != seq["ident"]:
                raise RuntimeError('停留期间偏离目标或状态改变，取消后续段')
            remaining = seq["seconds"] - (now - seq["since"])
            if remaining > 0 or not fresh:
                self.detail.setText(f'帧 #{seq["start"]} 已到位 · 剩余 {max(remaining, 0.):.2f} s · 可减速取消')
                return
            self.wait_timer.stop()
            mon.waiting = False
            self._dispatch_slice(seq["end"], compliant=True)
        except (OSError, RuntimeError, ValueError, KeyError) as exc:
            self.abort_sequence(str(exc))

    def go_initial(self):
        try:
            traj = self._require_traj()
            if self.monitor.is_motion_locked():
                raise RuntimeError('当前正在运动，请等待停稳')
            if self.sync_sim_check.isChecked():
                ok, text = self.host.sync_pose_match()
                if not ok:
                    raise RuntimeError(f'已勾选仿真同步，请先对齐姿态：{text}')
            sample0 = traj['samples'][0]
            deg = np.rad2deg([sample0['q'][j] for j in NAMES])
            speed = self.speed_spin.value()
            self.monitor.append(
                f"轨迹「{traj['name']}」前往初始点 #0（速度 {speed}%）", INFO, '轨迹下发')
            self.pending_target = 0
            self.monitor.send_goal(
                deg,
                label=f"轨迹「{traj['name']}」初始点 #0",
                on_done=lambda ok, msg: self._on_move_done(0, True, ok, msg),
                compliant=True,
            )
            if self.sync_sim_check.isChecked():
                self.host.dispatch_targets(dict(sample0['q']))
            self.detail.setText(f"正在前往「{traj['name']}」初始点 #0…")
        except Exception as exc:
            self.pending_target = None
            self.detail.setText(str(exc))
            self.monitor.append(f'前往初始点失败：{exc}', ERROR, '轨迹下发')
        self.refresh_state()

    def _dispatch_slice(self, target_idx, *, compliant=True):
        try:
            traj = self._require_traj()
            if not self.at_start or self.current_index is None:
                raise RuntimeError('请先点击「开始 / 到达初始点」并确认到位')
            if self.monitor.is_motion_locked():
                raise RuntimeError('当前正在运动，请等待停稳')
            samples = traj['samples']
            start_idx = self.current_index
            if target_idx == start_idx:
                raise ValueError(f'机械臂已在帧 #{target_idx}')
            reverse = target_idx < start_idx
            speed_ratio = self.speed_spin.value() / 100.0
            self.pending_target = target_idx
            self.monitor.send_trajectory_slice(
                samples, start_idx, target_idx, speed_ratio, traj['name'],
                sync_sim=self.sync_sim_check.isChecked(),
                on_done=lambda ok, msg: self._on_move_done(target_idx, False, ok, msg),
                compliant=compliant or self.sequence is not None,
            )
            direction = '逆向' if reverse else '顺序'
            self.detail.setText(
                f"正在{direction}执行 #{start_idx} → #{target_idx}（速度 {self.speed_spin.value()}%）…")
        except Exception as exc:
            self.abort_sequence()
            self.pending_target = None
            self.detail.setText(str(exc))
            self.monitor.append(f'轨迹切片下发失败：{exc}', ERROR, '轨迹下发')
        self.refresh_state()

    def goto_selected(self):
        item = self.node_list.currentItem()
        if item is None:
            self.detail.setText('请先在列表中选中一个节点')
            self.monitor.append('未选中目标节点', WARN, '示教页')
            return
        self._dispatch_slice(int(item.data(C.Qt.UserRole)), compliant=True)

    def step_node(self, direction):
        if self.current_index is None:
            self.detail.setText('请先到达初始点')
            return
        indices = sorted(set(self._node_indices()))
        if not indices:
            self.detail.setText('当前轨迹没有可用节点')
            return
        if direction > 0:
            nxt = next((i for i in indices if i > self.current_index), None)
        else:
            nxt = next((i for i in reversed(indices) if i < self.current_index), None)
        if nxt is None:
            self.detail.setText('已到达轨迹边界')
            return
        self._dispatch_slice(nxt, compliant=True)

    def run_forward(self):
        if self.current_traj:
            self.start_sequence(len(self.current_traj['samples']) - 1)

    def run_reverse(self):
        self.start_sequence(0)

    def expand_to_dual_pt(self):
        def _done(ok, msg):
            if sip.isdeleted(self):
                return
            self.detail.setText(f'双臂切入 PT：{msg}')
            self.refresh_state()

        self.monitor.add_other_arm_to_pt(on_done=_done)

    def align_sim(self):
        try:
            self.host.align_simulation_to_robot()
            self.monitor.append('已发起仿真对齐到实物当前姿态', INFO, '示教页')
        except Exception as exc:
            self.detail.setText(f'仿真对齐失败：{exc}')
            self.monitor.append(f'仿真对齐失败：{exc}', ERROR, '示教页')

    def do_cancel(self):
        self.monitor.dispatch_action(self.monitor.cancel)

    def do_stop(self):
        self.monitor.dispatch_action(self.monitor.stop)

    def _refresh_arrival(self):
        index = self.current_index
        feedback = self.monitor.telemetry
        arrived = None
        if (index is not None and self.current_traj and self.pending_target is None
                and not self.monitor.is_motion_locked() and feedback is not None
                and feedback.mode == 2 and feedback.valid and feedback.settled and not feedback.fault):
            sample = self.current_traj['samples'][index]
            target = np.rad2deg([sample['q'][joint] for joint in NAMES])
            try:
                if np.max(abs(self.monitor.fresh()-target)) <= .2:
                    arrived = index
            except (OSError, RuntimeError, ValueError):
                pass

        if arrived != self._highlighted_index:
            for row in range(self.node_list.count()):
                item = self.node_list.item(row)
                current = item.data(C.Qt.UserRole) == arrived
                item.setForeground(G.QBrush(G.QColor(ARRIVED_GREEN)) if current else G.QBrush())
                item.setIcon(self._arrived_icon if current else G.QIcon())
            self._highlighted_index = arrived

        if arrived is not None:
            text = f'当前位置：帧 #{arrived}（已到位）'
        elif index is not None:
            text = f'最近确认：帧 #{index}'
        else:
            text = '当前位置：尚未到达初始点'
        if self.cursor_label.text() != text:
            self.cursor_label.setText(text)
            self.cursor_label.setStyleSheet(f'color: {ARRIVED_GREEN};' if arrived is not None else '')

    def refresh_state(self):
        sim_ok = self.host.sim_online()
        if sim_ok != self._last_sim_online:
            self._last_sim_online = sim_ok
            self.sync_sim_check.setEnabled(sim_ok)
            if not sim_ok and self.sync_sim_check.isChecked():
                self.sync_sim_check.blockSignals(True)
                self.sync_sim_check.setChecked(False)
                self.sync_sim_check.blockSignals(False)
                self.pose_row_widget.hide()
            self.sim_status.setText('仿真在线' if sim_ok else '仿真未启动（已禁用）')
        if self.sync_sim_check.isChecked():
            ok, text = self.host.sync_pose_match()
            self.pose_status.setText(f"姿态匹配：{'通过' if ok else '未对齐'} · {text}")
            self.align_button.setEnabled(not self.monitor.is_motion_locked() and sim_ok)

        locked = self.monitor.is_motion_locked()
        has_traj = bool(self.current_traj and self.current_traj['samples'])
        if has_traj and (self.current_traj.get('review_only') or review_only(self.host.entry)):
            self.detail.setText(review_block_reason(self.host.entry))
            has_traj = False
        self.sync_sim_check.setEnabled(sim_ok and not locked)
        self.trajectory_combo.setEnabled(not locked)
        self.refresh_btn.setEnabled(not locked)
        self.start_initial_button.setEnabled(has_traj and not locked)
        can_exec = has_traj and self.at_start and self.current_index is not None and not locked
        for btn in (self.goto_selected_button, self.prev_point_button, self.next_point_button,
                    self.forward_button, self.reverse_button):
            btn.setEnabled(can_exec)
        self.cancel_button.setEnabled(self.monitor.started or self.monitor.active or self.monitor.waiting)
        self.stop_button.setEnabled(True)
        self.reteach_button.setEnabled(not locked and not self.monitor.legacy_compat_enabled)
        pt_mask, pt_label = self.monitor.is_pt_mask()
        if pt_mask == PT_ALL:
            self.pt_status_label.setText('PT 状态：双臂 PT（可协作拖动重教）')
            self.expand_pt_button.hide()
        elif pt_mask in (PT_LEFT, PT_RIGHT):
            self.pt_status_label.setText(f'PT 状态：{pt_label}（另一臂保持静止，可一键切入双臂 PT）')
            self.expand_pt_button.show()
            self.expand_pt_button.setEnabled(not locked and not self.monitor.legacy_compat_enabled)
        else:
            self.pt_status_label.setText('PT 状态：未激活')
            self.expand_pt_button.hide()
        self._refresh_arrival()

    def closeEvent(self, event):
        self.abort_sequence()
        self.timer.stop()
        self.host.unregister_speed_spin(self.speed_spin)
        super().closeEvent(event)

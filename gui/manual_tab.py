"""PT teaching and PR-style cut review. Playback is local FK only, never a controller client."""
from bisect import bisect_right
import threading
import time

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from smooth_trajectory import validate_trajectory_motion
from trajectory_edit import (Cut, resmooth_all, resmooth_segment, retime_range,
                             segments, smooth_range, snapshot, splice, trim_range)
from transfer_view import ModelPreview
from transfer_widgets import STYLE, make_card, make_divider
from waypoint_timing import waits


class ClipTimeline(W.QWidget):
    """PR-style interactive timeline showing In/Out selection, highlighted segments, waypoints, breaks, and playhead."""
    frameChanged = C.pyqtSignal(int)
    segmentSelected = C.pyqtSignal(int, int)
    segmentContextMenu = C.pyqtSignal(int, int, C.QPoint)
    nodeContextMenu = C.pyqtSignal(int, C.QPoint)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(68)
        self.setMaximumHeight(80)
        self.setCursor(C.Qt.PointingHandCursor)
        self.lo = 0
        self.hi = 0
        self.index = 0
        self.marks = (None, None)
        self.nodes = ()
        self.breaks = ()
        self.selected_segment = None
        self._dragging = False

    def configure(self, lo, hi, index, marks, nodes, breaks, selected_segment=None):
        self.lo, self.hi, self.index = lo, hi, index
        self.marks = tuple(marks)
        self.nodes = tuple(nodes)
        self.breaks = tuple(breaks)
        self.selected_segment = selected_segment
        self.update()

    def _x_for(self, frame):
        pad = 14
        span = max(1, self.hi - self.lo)
        usable = max(1, self.width() - 2 * pad)
        ratio = max(0.0, min(1.0, (frame - self.lo) / span))
        return pad + ratio * usable

    def _frame_for(self, x):
        pad = 14
        usable = max(1, self.width() - 2 * pad)
        ratio = max(0.0, min(1.0, (x - pad) / usable))
        return self.lo + int(round(ratio * (self.hi - self.lo)))

    def _segments(self):
        if self.hi <= self.lo:
            return []
        cuts = sorted({self.lo, self.hi, *(n['sample'] for n in self.nodes if self.lo < n['sample'] < self.hi)})
        return list(zip(cuts, cuts[1:]))

    def _hit_node(self, x):
        best_idx, best_dist = None, 10.0
        for idx, node in enumerate(self.nodes):
            si = node['sample']
            if not (self.lo <= si <= self.hi):
                continue
            dist = abs(x - self._x_for(si))
            if dist <= best_dist:
                best_idx, best_dist = idx, dist
        return best_idx

    def _hit_segment(self, frame):
        for a, b in self._segments():
            if a <= frame <= b:
                return (a, b)
        return None

    def mousePressEvent(self, event):
        if event.button() == C.Qt.LeftButton and self.hi >= self.lo:
            self._dragging = True
            frame = self._frame_for(event.x())
            seg = self._hit_segment(frame)
            if seg is not None:
                self.selected_segment = seg
                self.segmentSelected.emit(seg[0], seg[1])
            self.frameChanged.emit(frame)

    def mouseMoveEvent(self, event):
        if self._dragging and self.hi >= self.lo:
            self.frameChanged.emit(self._frame_for(event.x()))

    def mouseReleaseEvent(self, event):
        if event.button() == C.Qt.LeftButton:
            self._dragging = False

    def contextMenuEvent(self, event):
        if self.hi <= self.lo:
            return
        node_idx = self._hit_node(event.x())
        if node_idx is not None:
            self.nodeContextMenu.emit(node_idx, event.globalPos())
            return
        frame = self._frame_for(event.x())
        seg = self._hit_segment(frame)
        if seg is not None:
            self.selected_segment = seg
            self.segmentSelected.emit(seg[0], seg[1])
            self.segmentContextMenu.emit(seg[0], seg[1], event.globalPos())

    def paintEvent(self, _event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, G.QColor("#ffffff"))
        p.setPen(G.QColor("#dadce0"))
        p.drawRoundedRect(1, 1, w - 2, h - 2, 6, 6)

        track_y, track_h = 28, 24
        pad = 14
        p.setPen(C.Qt.NoPen)
        p.setBrush(G.QColor("#f1f3f4"))
        p.drawRoundedRect(pad, track_y, max(1, w - 2 * pad), track_h, 4, 4)

        if self.hi <= self.lo:
            return

        # Highlighted clicked segment between two waypoints (distinct amber/blue block)
        if self.selected_segment is not None:
            sa, sb = self.selected_segment
            if sa < sb and sb >= self.lo and sa <= self.hi:
                x0 = self._x_for(max(self.lo, sa))
                x1 = self._x_for(min(self.hi, sb))
                if x1 > x0:
                    p.setBrush(G.QColor(251, 188, 4, 95))
                    p.setPen(G.QPen(G.QColor("#f29900"), 2))
                    p.drawRect(C.QRectF(x0, track_y, x1 - x0, track_h))

        # Highlighted In -> Out range
        a, b = self.marks
        if a is not None and b is not None:
            xa = self._x_for(max(self.lo, min(a, b)))
            xb = self._x_for(min(self.hi, max(a, b)))
            if xb > xa:
                p.setBrush(G.QColor(26, 115, 232, 70))
                p.drawRect(C.QRectF(xa, track_y, xb - xa, track_h))
                p.setPen(G.QPen(G.QColor("#1a73e8"), 2))
                p.drawLine(C.QPointF(xa, track_y), C.QPointF(xa, track_y + track_h))
                p.drawLine(C.QPointF(xb, track_y), C.QPointF(xb, track_y + track_h))
        elif a is not None and self.lo <= a <= self.hi:
            xa = self._x_for(a)
            p.setPen(G.QPen(G.QColor("#1a73e8"), 2, C.Qt.DashLine))
            p.drawLine(C.QPointF(xa, track_y), C.QPointF(xa, track_y + track_h))
        elif b is not None and self.lo <= b <= self.hi:
            xb = self._x_for(b)
            p.setPen(G.QPen(G.QColor("#1a73e8"), 2, C.Qt.DashLine))
            p.drawLine(C.QPointF(xb, track_y), C.QPointF(xb, track_y + track_h))

        # Break markers (red vertical dashed lines)
        p.setPen(G.QPen(G.QColor("#d93025"), 2, C.Qt.DashLine))
        for br in self.breaks:
            if self.lo <= br <= self.hi:
                x = self._x_for(br)
                p.drawLine(C.QPointF(x, track_y - 3), C.QPointF(x, track_y + track_h + 3))

        # Waypoint diamonds and labels (green)
        font = p.font()
        font.setPointSize(max(8, font.pointSize() - 2))
        p.setFont(font)
        fm = p.fontMetrics()
        last_label_x = -999
        for node in self.nodes:
            si = node['sample']
            if not (self.lo <= si <= self.hi):
                continue
            x = self._x_for(si)
            p.setPen(G.QPen(G.QColor("#137333"), 1.5))
            p.drawLine(C.QPointF(x, track_y), C.QPointF(x, track_y + track_h))
            diamond = G.QPolygonF([
                C.QPointF(x, track_y - 7),
                C.QPointF(x + 5, track_y - 2),
                C.QPointF(x, track_y + 3),
                C.QPointF(x - 5, track_y - 2),
            ])
            p.setBrush(G.QColor("#137333"))
            p.drawPolygon(diamond)
            label = fm.elidedText(str(node['name']), C.Qt.ElideRight, 72)
            tw = fm.horizontalAdvance(label)
            lx = max(4, min(w - tw - 4, x - tw / 2))
            if lx >= last_label_x + 4:
                p.setPen(G.QColor("#137333"))
                p.drawText(C.QPointF(lx, 15), label)
                last_label_x = lx + tw

        # Playhead (red needle)
        px = self._x_for(self.index)
        p.setPen(G.QPen(G.QColor("#c5221f"), 2))
        p.drawLine(C.QPointF(px, track_y - 8), C.QPointF(px, track_y + track_h + 8))
        head = G.QPolygonF([
            C.QPointF(px - 6, track_y - 10),
            C.QPointF(px + 6, track_y - 10),
            C.QPointF(px, track_y - 2),
        ])
        p.setBrush(G.QColor("#c5221f"))
        p.drawPolygon(head)


class ManualDialog(W.QDialog):
    progress = C.pyqtSignal(str, int, int)
    planned = C.pyqtSignal(object, str)

    def __init__(self, host):
        # Independent top-level non-modal window so moving/resizing never shrinks main window.
        super().__init__(None, C.Qt.Window)
        self.host = host
        self.setWindowTitle("人工示教 · 分段预览与轨迹剪辑")
        self.setWindowModality(C.Qt.NonModal)
        self.setStyleSheet(STYLE)
        self.resize(1160, 720)
        self.work = self.planning = None
        self.selected_segment = None
        self.history = []
        self.redo_stack = []
        self.progress.connect(self.update_progress)
        self.timer = C.QTimer(self, interval=30, timerType=C.Qt.PreciseTimer)
        self.timer.timeout.connect(self.advance)
        self.planned.connect(self.on_plan)

        outer = W.QVBoxLayout(self)
        top = W.QHBoxLayout()
        outer.addLayout(top)
        self.status = W.QLabel()
        self.status.setWordWrap(True)
        if host.monitor:
            self.halt = self.button(top, "减速取消", host.monitor.cancel, stretch=0)
            self.stop = self.button(top, "停止并下电", host.monitor.stop, stretch=0)
            self.stop.setObjectName("stopMotion")
        top.addWidget(self.status, 1)
        self.cancel = self.button(top, "取消生成", self.cancel_generation, stretch=0)
        self.cancel.hide()
        self.mode = self.button(top, "应用并关闭", self.accept, stretch=0)
        self.mode.setObjectName("primary")

        body = W.QHBoxLayout()
        outer.addLayout(body, 1)
        card, self.left = make_card()
        body.addWidget(card, 3)
        self.caption = W.QLabel("模拟机械臂 · 仅预览，不联动实物")
        self.caption.setObjectName("heading")
        self.left.addWidget(self.caption)
        self.model = ModelPreview(host.transfer.preview)
        self.left.addWidget(self.model, 1)

        self.player = W.QWidget()
        self.left.addWidget(self.player)
        layout = W.QVBoxLayout(self.player)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        self.position = W.QLabel()
        layout.addWidget(self.position)
        self.timeline = ClipTimeline()
        self.timeline.frameChanged.connect(self.scrub)
        self.timeline.segmentSelected.connect(self.on_segment_selected)
        self.timeline.segmentContextMenu.connect(self.on_segment_menu)
        self.timeline.nodeContextMenu.connect(self.on_node_menu)
        layout.addWidget(self.timeline)
        self.slider = W.QSlider(C.Qt.Horizontal)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.valueChanged.connect(self.scrub)
        layout.addWidget(self.slider)

        row = W.QHBoxLayout()
        layout.addLayout(row)
        self.prev_node_btn = self.button(row, "|<", lambda: self.jump_node(-1))
        self.prev_frame_btn = self.button(row, "◀", lambda: self.step_frame(-1))
        self.play = self.button(row, "播放", self.toggle_play)
        self.next_frame_btn = self.button(row, "▶", lambda: self.step_frame(1))
        self.next_node_btn = self.button(row, ">|", lambda: self.jump_node(1))
        self.back = self.button(row, "上一段", lambda: self.select(self.combo.currentIndex() - 1))
        self.forward = self.button(row, "下一段", lambda: self.select(self.combo.currentIndex() + 1))
        self.play_all = self.button(row, "完整回放", self.play_full)
        self.loop = W.QCheckBox("循环")
        row.addWidget(self.loop)
        self.rate = W.QComboBox()
        self.rate.addItems(["25%", "50%", "100%", "200%"])
        self.rate.setCurrentIndex(2)
        self.rate.currentIndexChanged.connect(self.pause)
        row.addWidget(self.rate)

        card, side = make_card()
        card.setMinimumWidth(365)
        body.addWidget(card, 2)
        self.panel = W.QWidget()
        side.addWidget(self.panel)
        box = W.QVBoxLayout(self.panel)
        box.setSpacing(6)
        box.addWidget(W.QLabel("预览范围"))
        self.combo = W.QComboBox()
        self.combo.setSizeAdjustPolicy(W.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.combo.currentIndexChanged.connect(self.select)
        box.addWidget(self.combo)
        self.tags = W.QLabel()
        box.addWidget(self.tags)

        mark_grid = W.QGridLayout()
        mark_grid.setColumnStretch(0, 1)
        mark_grid.setColumnStretch(1, 1)
        box.addLayout(mark_grid)
        self.grid_button(mark_grid, 0, 0, "设入点 (I)", lambda: self.tag(0))
        self.grid_button(mark_grid, 0, 1, "设出点 (O)", lambda: self.tag(1))
        self.grid_button(mark_grid, 1, 0, "选当前段", self.tag_range)
        self.grid_button(mark_grid, 1, 1, "清除选区", self.clear_marks)

        box.addWidget(make_divider())
        self.add_point = self.button(box, "剃刀打点（当前帧设为目标点）", self.mark_frame, stretch=0)

        smooth_row = W.QHBoxLayout()
        self.smooth_strength = W.QComboBox()
        self.smooth_strength.addItem("轻度平滑 (5)", 5)
        self.smooth_strength.addItem("中度平滑 (9)", 9)
        self.smooth_strength.addItem("强力平滑 (15)", 15)
        self.smooth_strength.setCurrentIndex(1)
        smooth_row.addWidget(self.smooth_strength, 1)
        self.smooth_btn = self.button(smooth_row, "区间去抖平滑", self.apply_smooth, stretch=1)
        box.addLayout(smooth_row)

        retime_row = W.QHBoxLayout()
        self.retime_scale = W.QComboBox()
        for label, val in (("50%（慢放）", 0.5), ("75%", 0.75), ("125%", 1.25), ("150%", 1.5), ("200%", 2.0)):
            self.retime_scale.addItem(label, val)
        self.retime_scale.setCurrentIndex(1)
        retime_row.addWidget(self.retime_scale, 1)
        self.retime_btn = self.button(retime_row, "区间变速", self.apply_retime, stretch=1)
        box.addLayout(retime_row)

        trim_grid = W.QGridLayout()
        trim_grid.setColumnStretch(0, 1)
        trim_grid.setColumnStretch(1, 1)
        box.addLayout(trim_grid)
        self.trim_head_btn = self.grid_button(trim_grid, 0, 0, "裁去之前 (Trim In)", lambda: self.apply_trim("head"))
        self.trim_tail_btn = self.grid_button(trim_grid, 0, 1, "裁去之后 (Trim Out)", lambda: self.apply_trim("tail"))

        box.addWidget(make_divider())
        self.method = W.QComboBox()
        self.method.addItems(["五次最短角衔接 · SciPy BPoly", "MoveIt 绕障规划 · 仅规划"])
        box.addWidget(self.method)
        self.cut = self.button(box, "波纹删除并衔接", self.apply_cut, stretch=0)

        undo_grid = W.QGridLayout()
        undo_grid.setColumnStretch(0, 1)
        undo_grid.setColumnStretch(1, 1)
        box.addLayout(undo_grid)
        self.undo_button = self.grid_button(undo_grid, 0, 0, "撤销 (Ctrl+Z)", self.undo)
        self.redo_button = self.grid_button(undo_grid, 0, 1, "重做 (Ctrl+Y)", self.redo)

        self.notice = self.tip(box, "")
        box.addStretch()

        self.bar = W.QProgressBar()
        self.bar.setTextVisible(True)
        outer.addWidget(self.bar)
        self.bar.hide()
        self.tip(outer, "快捷键：Space 播放/暂停 · ←/→ 逐帧 · I/O 设入出点 · Ctrl+Z 撤销 · Ctrl+Y 重做。编辑期间锁定实物运动指令。")

        self._bind_shortcuts()

    def _bind_shortcuts(self):
        bindings = (
            ("Space", self.toggle_play),
            ("Left", lambda: self.step_frame(-1)),
            ("Right", lambda: self.step_frame(1)),
            ("I", lambda: self.tag(0)),
            ("O", lambda: self.tag(1)),
            ("Ctrl+Z", self.undo),
            ("Ctrl+Y", self.redo),
            ("Ctrl+Shift+Z", self.redo),
        )
        for seq, fn in bindings:
            sc = W.QShortcut(G.QKeySequence(seq), self)
            sc.setContext(C.Qt.WidgetWithChildrenShortcut)
            sc.activated.connect(lambda f=fn: self.invoke(f))

    @staticmethod
    def tip(layout, text):
        label = W.QLabel(text)
        label.setWordWrap(True)
        label.setObjectName('muted')
        layout.addWidget(label)
        return label

    def button(self, layout, label, fn, stretch=1):
        button = W.QPushButton(label)
        button.setProperty("compact", True)
        button.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        button.setMinimumHeight(32)
        button.setAutoDefault(False)
        button.clicked.connect(lambda: self.invoke(fn))
        if isinstance(layout, W.QHBoxLayout):
            layout.addWidget(button, stretch)
        else:
            layout.addWidget(button)
        return button

    def grid_button(self, layout, row, col, label, fn):
        button = W.QPushButton(label)
        button.setProperty("compact", True)
        button.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        button.setMinimumHeight(32)
        button.setAutoDefault(False)
        button.clicked.connect(lambda: self.invoke(fn))
        layout.addWidget(button, row, col)
        return button

    @property
    def previewing(self):
        return self.work is not None

    def invoke(self, fn):
        try:
            fn()
        except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
            self.notice.setText(str(exc))

    def tick(self):
        if not self.previewing:
            return
        trace = self.host.point_trace
        text = '实物草稿'
        if trace:
            text = trace.error or f'临时缓存 {len(trace.buffer or ())} 帧'
        self.status.setText(f'{text}  ·  {len(self.work["nodes"])} 个目标点  ·  {len(self.history)} 次更改')

    def enter(self):
        h = self.host
        if self.previewing:
            self.raise_()
            self.activateWindow()
            return
        h.require_source('real')
        if h.recording or h.busy() or h.transfer.playback.active or h.repair:
            raise RuntimeError('请结束其他录制、回放或碰撞后重教')
        if h.monitor:
            h.monitor.check_editor_entry()
            self.halt.setVisible(not h.monitor.legacy_compat_enabled)
            self.stop.setVisible(not h.monitor.legacy_compat_enabled or bool(h.monitor.legacy))
        if h.point_trace:
            h.point_trace.check()
        raw = snapshot(h.entry, h.point_trace)
        if len(raw['samples']) < 2:
            raise ValueError('请先保存实物起点并拖动，或打开已有实物轨迹')
        h.close_teach_dialog()
        if h.transfer.mirror_active:
            h.transfer.mirror_active = False
            h.transfer.refresh()
        if h.point_trace:
            h.point_trace.begin_preview()
        self.history.clear()
        self.redo_stack.clear()
        try:
            self.show_data(raw)
            self.tick()
            self.show()
        except Exception:
            self.work = None
            if h.point_trace:
                h.point_trace.resume(True)
            raise

    def accept(self):
        self.invoke(lambda: self.finish(True))

    def reject(self):
        if self.planning:
            self.notice.setText('正在生成衔接，请先取消或等待完成')
            return
        if self.history:
            self.pause()
            choice = W.QMessageBox.question(self, '关闭人工示教', '将本次更改应用到轨迹记录的目标点？',
                W.QMessageBox.Yes | W.QMessageBox.No | W.QMessageBox.Cancel, W.QMessageBox.Cancel)
            if choice == W.QMessageBox.Cancel:
                return
            self.invoke(lambda: self.finish(choice == W.QMessageBox.Yes))
        else:
            self.invoke(lambda: self.finish(False))

    def finish(self, apply):
        if not self.previewing or self.planning:
            return
        self.pause()
        t = self.host.point_trace
        keep = True
        if t and t.buffer:
            box = W.QMessageBox(self)
            box.setWindowTitle("预览期间检测到运动")
            box.setText("保留这段移动，或只保留当前位置并标记待衔接断点？")
            retain = box.addButton("保留移动", W.QMessageBox.AcceptRole)
            split = box.addButton("另起一段", W.QMessageBox.DestructiveRole)
            box.addButton(W.QMessageBox.Cancel)
            box.exec_()
            if box.clickedButton() not in (retain, split):
                return
            keep = box.clickedButton() == retain
        self.leave(keep, apply)

    def leave(self, keep, apply=True):
        if self.planning or not self.previewing:
            return
        self.pause()
        t = self.host.point_trace
        changed = apply and bool(self.history)
        if changed:
            if not self.host.apply_manual(self.work, keep):
                return
        elif t:
            t.resume(keep)
        self.history.clear()
        self.redo_stack.clear()
        self.work = None
        self.rows = []
        self.done(W.QDialog.Accepted if changed else W.QDialog.Rejected)
        self.host.refresh()
        if changed:
            row = next((i for i, n in enumerate(self.host.entry["nodes"]) if n["sample"] == self.index), 0)
            self.host.target_list.setCurrentRow(row)

    def mark_frame(self):
        self.pause()
        nodes = self.work['nodes']
        if any(n['sample'] == self.index for n in nodes):
            raise ValueError('该帧已有目标点，保留原名称')
        name, ok = W.QInputDialog.getText(self, "新建目标点", "名称", text=f'目标点 {len(nodes)+1}')
        if not ok:
            return
        name = name.strip()
        if not name or any(n['name'] == name for n in nodes):
            raise ValueError('请使用未重复的非空目标点名称')
        updated = sorted([*nodes, dict(name=name, sample=self.index)], key=lambda n: n['sample'])
        candidate = dict(self.work, nodes=updated, capture=dict(self.work['capture']))
        ok, reason = validate_trajectory_motion(candidate)
        if ok:
            candidate['capture'].pop('review_only', None)
            candidate['capture'].pop('validation_error', None)
            candidate['capture']['motion_approved'] = True
        else:
            candidate['capture']['review_only'] = True
            candidate['capture']['motion_approved'] = False
            candidate['capture']['validation_error'] = reason
        self.replace(candidate, self.index)

    def show_data(self, data, focus=None):
        self.pause()
        self.work = data
        self.marks = [None, None]
        self.selected_segment = None
        self.ranges = segments(data)
        if self.host.point_trace and self.host.point_trace.tail and self.ranges:
            a, b, name = self.ranges[-1]
            self.ranges[-1] = a, b, name.replace("末帧", "当前姿态")
        self.breaks = set(data['capture']['breaks'])
        self.play_all.setEnabled(not self.breaks)
        self.rows = data['samples']
        self.times = [r['t_ns'] for r in self.rows]
        self.delays = waits(data['nodes'])
        i = len(self.ranges)-1
        with C.QSignalBlocker(self.combo):
            self.combo.clear()
            for a, b, label in self.ranges:
                self.combo.addItem(f'{label}  ·  #{a}–{b}')
            if len(self.ranges) > 1:
                self.ranges.append((0, len(self.rows)-1, '全部'))
                self.combo.addItem("全部轨迹")
                if focus is None and not self.breaks:
                    i = len(self.ranges)-1
        if focus is not None:
            focus = max(0, min(len(self.rows) - 1, focus))
            i = next((j for j, (a, b, _) in enumerate(self.ranges) if a <= focus < b), i)
        self.select(i)
        if focus is not None:
            self.show_frame(focus)
        self.undo_button.setEnabled(bool(self.history))
        self.redo_button.setEnabled(bool(self.redo_stack))
        self.tick()
        self.update_marks()
        self.notice.setText(f'待衔接 {len(self.breaks)} 处。剪辑副本仅供复核。' if self.breaks
                            else '使用 SciPy 确定性算法平滑/衔接；绕障需运行 Gazebo 与 MoveIt。')

    def select(self, i):
        if not self.previewing or not 0 <= i < len(self.ranges):
            return
        self.pause()
        with C.QSignalBlocker(self.combo):
            self.combo.setCurrentIndex(i)
        self.lo, self.hi, _ = self.ranges[i]
        self.blocked = any(self.lo < p <= self.hi for p in self.breaks)
        self.play.setEnabled(not self.blocked)
        self.back.setEnabled(i > 0)
        self.forward.setEnabled(i+1 < len(self.ranges))
        with C.QSignalBlocker(self.slider):
            self.slider.setRange(self.lo, self.hi)
        self.show_frame(self.lo)

    def _sync_timeline(self):
        if self.work is not None:
            self.timeline.configure(self.lo, self.hi, self.index, self.marks,
                                    self.work.get('nodes', ()), self.breaks, self.selected_segment)

    def on_segment_selected(self, a, b):
        self.selected_segment = (a, b)
        self.marks = [a, b]
        self.update_marks()

    def on_segment_menu(self, a, b, global_pos):
        if self.planning or not self.previewing:
            return
        self.pause()
        self.selected_segment = (a, b)
        self.marks = [a, b]
        self.update_marks()
        menu = W.QMenu(self)
        cut_act = menu.addAction(f"波纹删除并衔接此片段（#{a}–#{b}）")
        cut_act.triggered.connect(lambda: self.invoke(self.apply_cut))
        speed_act = menu.addAction("更改此片段速度…")
        speed_act.triggered.connect(lambda: self.invoke(lambda: self._menu_retime_segment(a, b)))
        smooth_menu = menu.addMenu("对此片段去抖平滑（Savitzky-Golay）")
        for label, win in (("轻度平滑 (5)", 5), ("中度平滑 (9)", 9), ("强力平滑 (15)", 15)):
            act = smooth_menu.addAction(label)
            act.triggered.connect(lambda _, w=win: self.invoke(
                lambda: self.replace(smooth_range(self.work, a, b, window=w), a)))
        menu.addSeparator()
        rs_manual = menu.addAction("重新平滑生成此片段（保留人工路径）")
        rs_manual.triggered.connect(lambda: self.invoke(
            lambda: self.replace(resmooth_segment(self.work, a, b, mode='manual'), a)))
        rs_auto = menu.addAction("用最短角算法重生成此片段（SciPy BPoly · 防外翻）")
        rs_auto.triggered.connect(lambda: self.invoke(
            lambda: self.replace(resmooth_segment(self.work, a, b, mode='auto_shortest'), a)))
        menu.exec_(global_pos)

    def _menu_retime_segment(self, a, b):
        val, ok = W.QInputDialog.getDouble(self, "更改片段速度", f"片段 #{a}–#{b} 速度倍率（0.2–3.0，1.0 为原速）",
                                           1.0, 0.2, 3.0, 2)
        if not ok:
            return
        updated = retime_range(self.work, a, b, val)
        self.replace(updated, a)
        self.notice.setText(f"已将片段 #{a}–#{b} 变速为 {val * 100:.0f}%")

    def on_node_menu(self, node_idx, global_pos):
        if self.planning or not self.previewing:
            return
        nodes = self.work.get('nodes', [])
        if not (0 <= node_idx < len(nodes)):
            return
        self.pause()
        node = nodes[node_idx]
        si = node['sample']
        menu = W.QMenu(self)
        all_manual = menu.addAction("重新平滑生成整条轨迹（保留人工路径）")
        all_manual.triggered.connect(lambda: self.invoke(
            lambda: self.replace(resmooth_all(self.work, mode='manual'), 0)))
        all_auto = menu.addAction("重新平滑生成整条轨迹（SciPy 最短角 · 防外翻）")
        all_auto.triggered.connect(lambda: self.invoke(
            lambda: self.replace(resmooth_all(self.work, mode='auto_shortest'), 0)))
        prev_sample = max((n['sample'] for n in nodes if n['sample'] < si), default=0 if si > 0 else None)
        next_sample = min((n['sample'] for n in nodes if n['sample'] > si),
                          default=(len(self.rows) - 1 if si < len(self.rows) - 1 else None))
        if prev_sample is not None and prev_sample < si:
            menu.addSeparator()
            pm = menu.addAction(f"重新平滑前一段（#{prev_sample}–#{si} · 人工）")
            pm.triggered.connect(lambda: self.invoke(
                lambda: self.replace(resmooth_segment(self.work, prev_sample, si, mode='manual'), prev_sample)))
            pa = menu.addAction(f"重新平滑前一段（#{prev_sample}–#{si} · 最短角）")
            pa.triggered.connect(lambda: self.invoke(
                lambda: self.replace(resmooth_segment(self.work, prev_sample, si, mode='auto_shortest'), prev_sample)))
        if next_sample is not None and si < next_sample:
            menu.addSeparator()
            nm = menu.addAction(f"重新平滑后一段（#{si}–#{next_sample} · 人工）")
            nm.triggered.connect(lambda: self.invoke(
                lambda: self.replace(resmooth_segment(self.work, si, next_sample, mode='manual'), si)))
            na = menu.addAction(f"重新平滑后一段（#{si}–#{next_sample} · 最短角）")
            na.triggered.connect(lambda: self.invoke(
                lambda: self.replace(resmooth_segment(self.work, si, next_sample, mode='auto_shortest'), si)))
        menu.addSeparator()
        ren = menu.addAction(f"重命名关键帧「{node['name']}」…")
        ren.triggered.connect(lambda: self.invoke(lambda: self._rename_node(node_idx)))
        rem = menu.addAction("删除此关键帧标记")
        rem.setEnabled(si != 0)
        rem.triggered.connect(lambda: self.invoke(lambda: self._delete_node(node_idx)))
        menu.exec_(global_pos)

    def _rename_node(self, node_idx):
        nodes = list(self.work['nodes'])
        old = nodes[node_idx]['name']
        name, ok = W.QInputDialog.getText(self, "重命名关键帧", "名称", text=old)
        if not ok:
            return
        name = name.strip()
        if not name or name == old:
            return
        if any(i != node_idx and n['name'] == name for i, n in enumerate(nodes)):
            raise ValueError(f"关键帧名称「{name}」已存在")
        nodes[node_idx] = dict(nodes[node_idx], name=name)
        self.replace(dict(self.work, nodes=nodes), nodes[node_idx]['sample'])

    def _delete_node(self, node_idx):
        nodes = list(self.work['nodes'])
        if nodes[node_idx]['sample'] == 0:
            raise ValueError("不能删除初始点标记")
        focus = nodes[node_idx]['sample']
        del nodes[node_idx]
        candidate = dict(self.work, nodes=nodes, capture=dict(self.work['capture']))
        ok, reason = validate_trajectory_motion(candidate)
        if ok:
            candidate['capture'].pop('review_only', None)
            candidate['capture'].pop('validation_error', None)
            candidate['capture']['motion_approved'] = True
        else:
            candidate['capture']['review_only'] = True
            candidate['capture']['motion_approved'] = False
            candidate['capture']['validation_error'] = reason
        self.replace(candidate, focus)

    def show_frame(self, i):
        i = max(self.lo, min(self.hi, int(i)))
        self.index = i
        with C.QSignalBlocker(self.slider):
            self.slider.setValue(i)
        self.model.set_pose(self.rows[i]['q'])
        elapsed = (self.times[i]-self.times[self.lo])/1e9
        span = (self.times[self.hi]-self.times[self.lo])/1e9
        self.position.setText(f'#{i}  ·  {elapsed:.2f} / {span:.2f} s' +
                              ('  ·  有断点，仅可逐帧查看' if self.blocked else ''))
        self._sync_timeline()

    def step_frame(self, delta):
        if not self.previewing:
            return
        self.pause()
        self.show_frame(self.index + delta)

    def jump_node(self, direction):
        if not self.previewing:
            return
        self.pause()
        indices = sorted({self.lo, self.hi, *(n['sample'] for n in self.work['nodes'] if self.lo <= n['sample'] <= self.hi)})
        if direction > 0:
            target = next((k for k in indices if k > self.index), self.hi)
        else:
            target = next((k for k in reversed(indices) if k < self.index), self.lo)
        self.show_frame(target)

    def scrub(self, i):
        self.pause()
        self.show_frame(i)

    def pause(self):
        self.timer.stop()
        self.play.setText("播放")

    def play_full(self):
        if self.breaks:
            raise ValueError("请先处理全部待衔接断点")
        self.select(len(self.ranges)-1)
        self.toggle_play()

    def toggle_play(self):
        if self.timer.isActive():
            self.pause()
            return
        if self.blocked:
            raise ValueError("请先衔接断点")
        if self.index == self.hi:
            self.show_frame(self.lo)
        self.start_clock()

    def start_clock(self):
        self.start_ns = time.monotonic_ns()
        self.play.setText("暂停")
        self.timer.start()
        scale = int(self.rate.currentText().rstrip('%')) / 100.
        self.origin = self.index
        self.schedule = [0]
        for i in range(self.origin, self.hi):
            self.schedule.append(self.schedule[-1] + round(self.delays.get(i, 0)*1e9)
                                 + round((self.times[i+1]-self.times[i])/scale))

    def advance(self):
        i = self.origin+bisect_right(self.schedule, time.monotonic_ns()-self.start_ns)-1
        self.show_frame(i)
        if i == self.hi:
            self.pause()
            if self.loop.isChecked():
                self.toggle_play()

    def tag(self, index):
        self.pause()
        self.marks[index] = self.index
        self.update_marks()

    def tag_range(self):
        self.pause()
        self.marks = [self.lo, self.hi]
        self.update_marks()

    def clear_marks(self):
        self.pause()
        self.selected_segment = None
        self.marks = [None, None]
        self.update_marks()

    def update_marks(self):
        a, b = self.marks
        self.tags.setText("入/出选区   " + "  →  ".join("未标记" if x is None else f"#{x}" for x in self.marks))
        valid_span = a is not None and b is not None and a < b
        self.cut.setEnabled(valid_span)
        self.smooth_btn.setEnabled(valid_span)
        self.retime_btn.setEnabled(valid_span)
        self._sync_timeline()

    def apply_smooth(self):
        if self.planning or not self.previewing:
            return
        self.pause()
        a, b = self.marks
        if a is None or b is None or a >= b:
            raise ValueError("请先设入点 (I) 和出点 (O)")
        window = int(self.smooth_strength.currentData())
        updated = smooth_range(self.work, a, b, window=window)
        self.replace(updated, a)
        self.notice.setText(f"已完成 #{a}–#{b} Savitzky-Golay 去抖平滑（窗口 {window}）")

    def apply_retime(self):
        if self.planning or not self.previewing:
            return
        self.pause()
        a, b = self.marks
        if a is None or b is None or a >= b:
            raise ValueError("请先设入点 (I) 和出点 (O)")
        scale = float(self.retime_scale.currentData())
        updated = retime_range(self.work, a, b, scale)
        self.replace(updated, a)
        self.notice.setText(f"已完成 #{a}–#{b} 变速为 {scale * 100:.0f}%（已通过速度/加速度限幅校验）")

    def apply_trim(self, side):
        if self.planning or not self.previewing:
            return
        self.pause()
        cut_idx = self.index
        updated = trim_range(self.work, cut_idx, side)
        focus = 0 if side == "head" else len(updated["samples"]) - 1
        self.replace(updated, focus)
        label = "之前" if side == "head" else "之后"
        self.notice.setText(f"已裁去原帧 #{cut_idx} {label}内容，共 {len(updated['samples'])} 帧")

    def cancel_generation(self):
        if self.planning:
            self.planning.set()
            self.cancel.setEnabled(False)
            self.notice.setText("正在取消生成…")

    def apply_cut(self):
        if self.planning or not self.previewing:
            return
        self.pause()
        a, b = self.marks
        removed = [n['name'] for n in self.work['nodes'] if a < n['sample'] < b]
        if removed and W.QMessageBox.question(self, '剪辑区间含目标点',
                '副本中将移除这些点及延时，是否继续？\n'+'、'.join(removed),
                W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
            return
        use_moveit = bool(self.method.currentIndex())
        if use_moveit:
            if self.host.offline:
                raise RuntimeError("离线模式可用五次插值。绕障需要运行 Gazebo 和 MoveIt")
            self.host.node.must_be_sim()
        cancel = self.planning = threading.Event()
        self.cancel.setEnabled(True)
        self.cancel.show()
        self.panel.setEnabled(False)
        self.player.setEnabled(False)
        self.mode.setEnabled(False)
        self.update_progress("等待 MoveIt 规划" if use_moveit else "正在生成衔接", 0, 0)
        data = self.work

        def report(stage, n, total):
            if cancel.is_set():
                raise InterruptedError("已取消生成")
            self.progress.emit(stage, n, total)

        def worker():
            try:
                via = ()
                if use_moveit:
                    start, end = data['samples'][a]['q'], data['samples'][b]['q']
                    via = self.host.node.plan_teaching_link(start, end, cancel, report)
                result = splice(data, Cut(a, b, via), None if use_moveit else report)
                self.planned.emit((result, a), '')
            except Exception as exc:
                self.planned.emit(None, str(exc))

        try:
            threading.Thread(target=worker, daemon=True).start()
        except RuntimeError as exc:
            self.on_plan(None, str(exc))

    def update_progress(self, stage, current, total):
        if self.planning is None or self.planning.is_set():
            return
        self.bar.setRange(0, total)
        self.bar.setFormat(stage + '  %v / %m  ·  %p%')
        self.bar.setValue(current)
        self.bar.show()
        self.notice.setText(stage + '…')

    def on_plan(self, result, error):
        if self.planning.is_set():
            error = "已取消生成"
        self.planning = None
        self.bar.hide()
        self.cancel.hide()
        self.panel.setEnabled(True)
        self.player.setEnabled(True)
        self.mode.setEnabled(True)
        if result is None or error:
            self.notice.setText(error or '未生成有效衔接')
        elif self.previewing:
            self.replace(*result)

    def replace(self, data, focus):
        self.history.append((self.work, focus))
        self.redo_stack.clear()
        self.show_data(data, focus)
        if not self.breaks:
            self.notice.setText('点击「完整回放」检查整个动作，再点「应用并关闭」同步目标点。')

    def undo(self):
        if self.history:
            previous, focus = self.history.pop()
            self.redo_stack.append((self.work, self.index))
            self.show_data(previous, focus)

    def redo(self):
        if self.redo_stack:
            nxt, focus = self.redo_stack.pop()
            self.history.append((self.work, self.index))
            self.show_data(nxt, focus)

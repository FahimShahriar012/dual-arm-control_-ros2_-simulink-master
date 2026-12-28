"""Workstation-style real-feedback waveforms (left/right arm, 6 joints each)."""
from collections import deque
import csv
from bisect import bisect_right
from pathlib import Path
import math
import time

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from realtime_push import ARM_ORDER
from curve_record import RECORDS_DIR, read_curve_record

DEFAULT_WINDOW_MS = 10000
MAX_WINDOW_MS = 600000
WINDOW_STEP_MS = 1000
FEEDBACK_GAP_S = .25
HISTORY_LENGTH = 30000
QUANTITIES = ("角度", "速度", "力矩")
UNITS = ("°", "°/s", "N·m")
TRACE_COLORS = ("#2f80ed", "#e84393", "#f39c12")
ARM_NAMES = ("左臂", "右臂")


def nice_step(value):
    if value <= 0:
        return 1.0
    magnitude = 10 ** math.floor(math.log10(value))
    scaled = value / magnitude
    size = 1 if scaled <= 1 else 2 if scaled <= 2 else 2.5 if scaled <= 2.5 else 5 if scaled <= 5 else 10
    return magnitude * size


def trace_range(low, high, resolution):
    span = high - low
    if span == 0:
        pad = max(resolution, abs(low) * .025)
        low -= pad
        high += pad
    step = nice_step((high - low) / 3)
    low = math.floor(low / step) * step
    high = math.ceil(high / step) * step
    return low, high, step


def peak_rows(rows, metric, buckets):
    """Keep extrema and missing-data boundaries in each display bucket."""
    if len(rows) <= 2 * buckets:
        return rows
    selected = {0, len(rows) - 1}
    column = metric + 1
    for bucket in range(buckets):
        start = bucket * len(rows) // buckets
        end = (bucket + 1) * len(rows) // buckets
        minimum = maximum = None
        for i in range(start, end):
            value = rows[i][column]
            if value is not None:
                if minimum is None or value < rows[minimum][column]:
                    minimum = i
                if maximum is None or value > rows[maximum][column]:
                    maximum = i
            if i and (value is None) != (rows[i - 1][column] is None):
                selected.update((i - 1, i))
        if minimum is not None:
            selected.update((minimum, maximum))
    return [rows[i] for i in sorted(selected)]


class JointPlot(W.QWidget):
    def __init__(self, joint):
        super().__init__()
        self.joint = joint
        self.visible = [True, True, True]
        self.data = []
        self.reference = 0.0
        self.window_ms = DEFAULT_WINDOW_MS
        self.render_ms = 0.0
        self._image = None
        self._image_dirty = True
        self.setAttribute(C.Qt.WA_OpaquePaintEvent)
        self.setMinimumSize(150, 90)
        self.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Expanding)

    def set_enabled(self, metric, enabled):
        self.visible[metric] = enabled
        self._image_dirty = True
        self.update()

    def set_data(self, data, reference, window_ms):
        self.data = data
        self.reference = reference
        self.window_ms = window_ms
        self._image_dirty = True
        self.update()

    def _series(self, metric):
        return [row[1 + metric] for row in self.data]

    def paintEvent(self, event):
        ratio = self.devicePixelRatioF()
        size = C.QSize(math.ceil(self.width() * ratio), math.ceil(self.height() * ratio))
        if self._image is None or self._image.size() != size:
            self._image = G.QPixmap(size)
            self._image.setDevicePixelRatio(ratio)
            self._image_dirty = True
        if self._image_dirty:
            started = time.perf_counter()
            cached = G.QPainter(self._image)
            try:
                self._draw(cached)
            finally:
                cached.end()
            self.render_ms = (time.perf_counter() - started) * 1000
            self._image_dirty = False
        painter = G.QPainter(self)
        painter.drawPixmap(0, 0, self._image)

    def _draw(self, painter):
        painter.setRenderHint(G.QPainter.Antialiasing, False)
        painter.fillRect(self.rect(), G.QColor("#ffffff"))
        rect = self.rect()
        shown = [index for index, active in enumerate(self.visible) if active]
        axis_width = 44
        left = 8 + axis_width * max(1, len(shown))
        right = rect.width() - 8
        top = 6
        bottom = rect.height() - 20
        if right - left < 30 or bottom - top < 20:
            return
        painter.setPen(G.QPen(G.QColor("#d4dfed"), 1))
        for tick in range(4):
            y = top + (bottom - top) * tick / 3
            painter.drawLine(C.QPointF(left, y), C.QPointF(right, y))
        painter.setPen(G.QColor("#516479"))
        font = G.QFont(self.font())
        font.setPixelSize(10)
        painter.setFont(font)
        for tick, label in ((0, f"-{self.window_ms}"), (1, f"-{self.window_ms // 2}"), (2, "0")):
            x = left + (right - left) * tick / 2
            painter.drawText(C.QRectF(x - 24, bottom + 3, 48, 15),
                             C.Qt.AlignHCenter | C.Qt.AlignVCenter, label)
        if self.data:
            painter.save()
            painter.setClipRect(C.QRectF(0, 0, rect.width(), rect.height()))
            rows = self.data
            x_range = self.window_ms / 1000.0
            for axis_index, metric in enumerate(shown):
                rendered = peak_rows(rows, metric, min(600, max(30, (right - left) // 2)))
                values = [row[1 + metric] for row in rendered if row[1 + metric] is not None]
                if not values:
                    continue
                low, high, step = trace_range(min(values), max(values), .1)
                span = max(high - low, 1e-9)
                color = G.QColor(TRACE_COLORS[metric])
                axis_x = left - 4 - axis_index * axis_width
                painter.setPen(G.QPen(color, 1))
                painter.drawLine(C.QPointF(axis_x, top), C.QPointF(axis_x, bottom))
                for tick in range(4):
                    fraction = tick / 3
                    y = bottom - (bottom - top) * fraction
                    value = low + span * fraction
                    painter.drawLine(C.QPointF(axis_x - 2, y), C.QPointF(axis_x, y))
                    if abs(value) < step * 1e-6:
                        text = "0"
                    else:
                        text = f"{value:.3g}"
                    painter.drawText(C.QRectF(axis_x - axis_width + 2, y - 7, axis_width - 5, 14),
                                     C.Qt.AlignRight | C.Qt.AlignVCenter, text)
                path = G.QPainterPath()
                previous = False
                for row in rendered:
                    value = row[1 + metric]
                    if value is None:
                        previous = False
                        continue
                    t = row[0]
                    x = right - (self.reference - t) / max(x_range, 1e-9) * (right - left)
                    y = bottom - (value - low) / span * (bottom - top)
                    if previous:
                        path.lineTo(x, y)
                    else:
                        path.moveTo(x, y)
                    previous = True
                painter.setPen(G.QPen(color, 1))
                painter.save()
                painter.setClipRect(C.QRectF(left, top, right - left, bottom - top))
                painter.drawPath(path)
                painter.restore()
            painter.restore()
        else:
            painter.setPen(G.QColor("#8a99ad"))
            painter.drawText(rect.adjusted(left, top, -right, -bottom),
                             C.Qt.AlignCenter, "等待实物反馈")


class JointChart(W.QWidget):
    toggled = C.pyqtSignal(int, int)

    def __init__(self, joint):
        super().__init__()
        self.joint = joint
        self.visible = [True, True, True]
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(2)
        self.summary = W.QLabel()
        self.summary.setStyleSheet("background:#ffffff; padding:2px 4px; font-size:12px;")
        layout.addWidget(self.summary)
        self.plot = JointPlot(joint)
        layout.addWidget(self.plot, 1)
        row = W.QHBoxLayout()
        row.setSpacing(2)
        layout.addLayout(row)
        self.chips = []
        for metric, quantity in enumerate(QUANTITIES):
            button = W.QPushButton(f"{quantity} {UNITS[metric]}")
            button.setProperty("compact", True)
            button.setCheckable(True)
            button.setChecked(True)
            button.clicked.connect(lambda _=False, index=metric: self.toggle(index))
            row.addWidget(button)
            self.chips.append(button)
        self.update_buttons()

    def toggle(self, metric):
        self.visible[metric] = not self.visible[metric]
        self.toggled.emit(self.joint, metric)

    def set_visible(self, metric, enabled):
        self.visible[metric] = enabled
        self.update_buttons()
        self.plot.set_enabled(metric, enabled)

    def update_buttons(self):
        for metric, button in enumerate(self.chips):
            on = self.visible[metric]
            button.setChecked(on)
            button.setStyleSheet(
                f"QPushButton {{ background:{TRACE_COLORS[metric] if on else '#e9eff8'};"
                f" color:{'white' if on else '#69778a'}; }}")

    def set_data(self, data, joint_index, reference, window_ms):
        self.plot.set_data([(row[0], row[1 + 0][joint_index] if row[1] is not None else None,
                             row[1 + 1][joint_index] if row[2] is not None else None,
                             row[1 + 2][joint_index] if row[3] is not None else None)
                            for row in data], reference, window_ms)
        if data:
            last = data[-1]
            values = []
            for metric, (quantity, unit) in enumerate(zip(QUANTITIES, UNITS)):
                value = last[1 + metric][joint_index] if last[1 + metric] is not None else None
                values.append(f"{quantity} {value:.3g}{unit}" if value is not None else f"{quantity} —")
            text = f"{ARM_NAMES[joint_index // 6]} J{joint_index % 6 + 1}   " + " · ".join(values)
        else:
            text = f"{ARM_NAMES[joint_index // 6]} J{joint_index % 6 + 1}   —"
        self.summary.setText(text)
        self.summary.setToolTip(text)


class CurvePage(W.QWidget):
    """Collect both arms and render six charts on a shared time base."""

    def __init__(self, feedback_tab):
        super().__init__()
        self.feedback_tab = feedback_tab
        self.history = deque(maxlen=HISTORY_LENGTH)
        self.settings = getattr(feedback_tab, 'settings', None)
        if self.settings is None:
            self.settings = C.QSettings('TBD6', 'teach-gui')
        try:
            saved_window = int(self.settings.value('curve/window_ms', DEFAULT_WINDOW_MS))
        except (TypeError, ValueError):
            saved_window = DEFAULT_WINDOW_MS
        self.window_ms = max(1, min(MAX_WINDOW_MS, saved_window))
        self.record_monitor = None
        self.arm = 0
        self.recording = None
        self.dirty = True
        root = W.QVBoxLayout(self)
        root.setContentsMargins(8, 4, 8, 8)
        toolbar = W.QHBoxLayout()
        root.addLayout(toolbar)

        toolbar.addWidget(W.QLabel("时间窗"))
        self.duration = W.QSpinBox()
        self.duration.setProperty("compact", True)
        self.duration.setRange(1, MAX_WINDOW_MS)
        self.duration.setSingleStep(WINDOW_STEP_MS)
        self.duration.setValue(self.window_ms)
        self.duration.setSuffix(" ms")
        self.duration.setButtonSymbols(W.QAbstractSpinBox.UpDownArrows)
        self.duration.setAccessibleName("时间窗（ms）")
        self.duration.valueChanged.connect(self.set_window)
        toolbar.addWidget(self.duration)
        toolbar.addSpacing(14)

        self.arm_group = W.QButtonGroup(self)
        self.arm_group.setExclusive(True)
        self.arm_buttons = []
        for index, name in enumerate(ARM_NAMES):
            button = W.QPushButton(name)
            button.setProperty("compact", True)
            button.setCheckable(True)
            button.setChecked(index == self.arm)
            self.arm_group.addButton(button, index)
            button.clicked.connect(lambda _=False, arm=index: self.select_arm(arm))
            self.arm_buttons.append(button)
            toolbar.addWidget(button)
        toolbar.addSpacing(14)
        self.global_buttons = []
        for metric, quantity in enumerate(QUANTITIES):
            button = W.QPushButton()
            button.setProperty("compact", True)
            button.clicked.connect(lambda _=False, index=metric: self.toggle_all(index))
            toolbar.addWidget(button)
            self.global_buttons.append(button)
        toolbar.addStretch(1)
        self.title = W.QLabel("实物反馈曲线")
        self.title.setObjectName("muted")
        toolbar.addWidget(self.title)

        actions = W.QHBoxLayout()
        root.addLayout(actions)
        self.record_button = W.QPushButton('录制数据')
        self.record_button.hide()
        actions.addWidget(self.record_button)
        self.open_button = W.QPushButton('打开记录')
        self.open_button.clicked.connect(self.open_record)
        actions.addWidget(self.open_button)
        clear = W.QPushButton('清除波形')
        clear.clicked.connect(self.clear_waveforms)
        actions.addWidget(clear)
        self.live_button = W.QPushButton('返回实时')
        self.live_button.clicked.connect(self.return_live)
        self.live_button.hide()
        actions.addWidget(self.live_button)
        self.replay_position = W.QSlider(C.Qt.Horizontal)
        self.replay_position.setAccessibleName('记录时间位置')
        self.replay_position.setMinimumWidth(100)
        self.replay_position.valueChanged.connect(lambda: self.refresh(force=True))
        actions.addWidget(self.replay_position, 1)
        self.replay_position.hide()
        actions.addStretch(1)

        grid = W.QGridLayout()
        grid.setSpacing(6)
        root.addLayout(grid, 1)
        self.charts = [JointChart(index) for index in range(12)]
        for index, chart in enumerate(self.charts):
            joint = index % 6
            grid.addWidget(chart, joint // 3, joint % 3)
            chart.setVisible(index < 6)
            chart.toggled.connect(self.chart_toggled)
        for column in range(3):
            grid.setColumnStretch(column, 1)
        for row in range(2):
            grid.setRowStretch(row, 1)
        self.sync_global()
        self.timer = C.QTimer(self, interval=125)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()
        feedback_tab.frame_received.connect(self.receive)
        feedback_tab.feedback_lost.connect(self.mark_feedback_gap)
        self.refresh()

    @property
    def visible_charts(self):
        return self.charts[self.arm * 6:self.arm * 6 + 6]

    def bind_recording(self, monitor):
        self.record_monitor = monitor
        self.record_button.clicked.connect(monitor.record_button.click)
        monitor.record_button.clicked.connect(
            lambda: self.record_button.setText(monitor.record_button.text()))
        self.record_button.show()

    def mark_feedback_gap(self, stamp=None):
        if not self.history or self.history[-1][1] is None:
            return
        self.history.append((stamp if stamp is not None else time.monotonic(),
                             None, None, None))
        self.dirty = True

    def receive(self, stamp, data):
        q, velocity, effort = data
        timestamp = stamp / 1e9
        if self.history and timestamp - self.history[-1][0] > FEEDBACK_GAP_S:
            self.mark_feedback_gap(timestamp)
        angles = [math.degrees(q[name]) if name in q else None for name in ARM_ORDER]
        speeds = [math.degrees(velocity[name]) if name in velocity else None for name in ARM_ORDER]
        torques = [effort.get(name) for name in ARM_ORDER]
        self.history.append((timestamp, angles, speeds, torques))
        self.dirty = True

    def open_record(self):
        folder = self.record_monitor.folder if self.record_monitor else None
        if folder is None or not folder.is_dir():
            RECORDS_DIR.mkdir(parents=True, exist_ok=True)
            folder = RECORDS_DIR
        path, _ = W.QFileDialog.getOpenFileName(
            self, '打开关节反馈记录', str(folder), '关节反馈 CSV (*.csv)')
        if not path:
            return
        try:
            self.load_record(Path(path))
        except (OSError, ValueError, csv.Error) as exc:
            W.QMessageBox.warning(self, '无法打开记录', str(exc))

    def load_record(self, path):
        self.recording = read_curve_record(path, HISTORY_LENGTH, FEEDBACK_GAP_S)
        self.live_button.show()
        self.replay_position.blockSignals(True)
        self.replay_position.setRange(0, math.ceil((self.recording[-1][0] - self.recording[0][0]) * 1000))
        self.replay_position.setValue(self.replay_position.maximum())
        self.replay_position.blockSignals(False)
        self.replay_position.show()
        self.refresh(force=True)

    def return_live(self):
        self.recording = None
        self.live_button.hide()
        self.replay_position.hide()
        self.refresh(force=True)

    def clear_waveforms(self):
        if self.recording is None:
            self.history.clear()
        else:
            self.recording = []
        self.refresh(force=True)

    def set_window(self, value):
        self.window_ms = max(1, min(MAX_WINDOW_MS, int(value)))
        self.settings.setValue('curve/window_ms', self.window_ms)
        self.dirty = True
        self.refresh(force=True)

    def select_arm(self, index):
        self.arm = max(0, min(1, index))
        self.arm_buttons[self.arm].setChecked(True)
        for chart in self.charts:
            chart.setVisible(chart.joint // 6 == self.arm)
        self.sync_global()
        self.refresh(force=True)

    def chart_toggled(self, joint, metric):
        chart = self.charts[joint]
        chart.set_visible(metric, chart.visible[metric])
        self.sync_global()

    def toggle_all(self, metric):
        enabled = not any(chart.visible[metric] for chart in self.visible_charts)
        for chart in self.visible_charts:
            chart.set_visible(metric, enabled)
        self.sync_global()

    def sync_global(self):
        for metric, button in enumerate(self.global_buttons):
            any_on = any(chart.visible[metric] for chart in self.visible_charts)
            button.setText(("全关" if any_on else "全开") + QUANTITIES[metric])
            button.setStyleSheet(f"color:{TRACE_COLORS[metric] if any_on else '#69778a'};")

    def refresh(self, force=False):
        if not self.isVisible() and not force:
            return
        started = time.perf_counter()
        if self.recording is None and self.history and self.history[-1][1] is not None:
            if time.monotonic() - self.history[-1][0] > FEEDBACK_GAP_S:
                self.mark_feedback_gap()
        if not self.dirty and not force:
            return
        rows = list(self.history) if self.recording is None else self.recording
        if rows:
            reference = rows[-1][0]
            if self.recording is not None:
                reference = min(reference, rows[0][0] + self.replay_position.value() / 1000)
            cutoff = reference - self.window_ms / 1000.0
            start = bisect_right(rows, cutoff, key=lambda row: row[0])
            end = bisect_right(rows, reference, key=lambda row: row[0])
            rows = rows[start:end]
        else:
            reference = 0.0
        for chart in self.visible_charts:
            chart.set_data(rows, chart.joint, reference, self.window_ms)
        source = '实物反馈' if self.recording is None else '记录回放'
        position = f' · {reference:.3f} s' if self.recording else ''
        self.title.setText(f'{source} · {ARM_NAMES[self.arm]} · {self.window_ms} ms{position}')
        self.dirty = False
        elapsed_ms = (time.perf_counter() - started) * 1000
        paint_ms = sum(chart.plot.render_ms for chart in self.visible_charts)
        self.timer.setInterval(max(125, math.ceil((elapsed_ms + paint_ms) * 4)))

    def close_page(self):
        self.settings.sync()
        self.timer.stop()

"""Qt presentation for transfer curves, timeline, and Google-style workbench UI."""
from bisect import bisect_right
import math
from pathlib import Path

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W


LABELS = {"simulation": "Gazebo 状态", "command": "已发送目标", "real": "实物反馈",
          "session": "当前轨迹"}
METRICS = {"q": ("角度 (°)", "#1a73e8", 180/math.pi),
           "velocity": ("速度 (°/s)", "#7627bb", 180/math.pi),
           "effort": ("力矩 (N·m)", "#137333", 1.)}
STYLE = """
QWidget { color: #202124; font-size: 16px; }
QWidget#workbench, QWidget#panelSurface, QDialog { background: #f8f9fa; }
QLabel#appTitle { font-size: 22px; font-weight: 600; color: #202124; }
QLabel#heading { font-size: 16px; font-weight: 600; color: #202124; }
QScrollArea { border: none; background: transparent; }
QLabel#muted, QLabel#playbackSummary { color: #5f6368; }
QLabel#playbackSummary { font-size: 14px; }
QFrame[card="true"] {
  background: #ffffff; border: 1px solid #dadce0; border-radius: 8px;
}
QFrame#hDivider {
  background: #e0e3e7; min-height: 1px; max-height: 1px; border: none;
}
QFrame#vDivider {
  background: #e0e3e7; min-width: 1px; max-width: 1px; border: none;
}
QPushButton, QToolButton, QComboBox, QSpinBox {
  background: #ffffff; color: #202124; padding: 6px 12px;
  border: 1px solid #dadce0; border-radius: 6px; min-height: 22px;
}
QPushButton[compact="true"], QSpinBox[compact="true"] {
  font-size: 14px; padding: 6px 12px; border-radius: 6px; min-height: 22px;
}
QSpinBox[compact="true"] { padding-right: 6px; }
QSpinBox[compact="true"]::up-button, QSpinBox[compact="true"]::down-button { height: 11px; }
QPushButton#stopMotion:enabled {
  color: #ffffff; background: #d93025; border-color: #d93025; font-weight: 600;
}
QPushButton#stopMotion:enabled:hover { background: #c5221f; border-color: #c5221f; }
QPushButton:hover, QToolButton:hover, QComboBox:hover, QSpinBox:hover {
  background: #f1f3f4; border-color: #c6c9ce;
}
QComboBox { padding-right: 30px; }
QSpinBox { padding-right: 6px; }
QSpinBox:focus, QComboBox:focus, QLineEdit:focus, QPlainTextEdit:focus {
  border: 1px solid #1a73e8; background: #ffffff;
}
QSpinBox:disabled, QComboBox:disabled {
  color: #80868b; background: #f1f3f4; border-color: #e8eaed;
}
QSpinBox::up-button, QSpinBox::down-button {
  subcontrol-origin: border; width: 22px; height: 14px; margin-right: 4px;
  border: none; border-radius: 4px; background: transparent;
}
QSpinBox::up-button { subcontrol-position: top right; margin-top: 2px; }
QSpinBox::down-button { subcontrol-position: bottom right; margin-bottom: 2px; }
QSpinBox::up-button:hover, QSpinBox::down-button:hover { background: #e8eaed; }
QSpinBox::up-arrow, QSpinBox::down-arrow, QComboBox::down-arrow, QToolButton::menu-indicator {
  width: 11px; height: 7px; image: url("@icons@/chevron-down.svg");
}
QSpinBox::up-arrow { image: url("@icons@/chevron-up.svg"); }
QSpinBox::up-arrow:off, QSpinBox::down-arrow:off,
QSpinBox::up-arrow:disabled, QSpinBox::down-arrow:disabled { image: none; }
QComboBox::drop-down {
  subcontrol-origin: border; subcontrol-position: top right; width: 28px;
  border: none; background: transparent;
}
QComboBox QAbstractItemView {
  background: #ffffff; color: #202124; selection-background-color: #e8f0fe;
  selection-color: #1967d2; border: 1px solid #dadce0; outline: none;
}
QToolButton[popupMode="2"] { padding-right: 26px; }
QToolButton::menu-indicator { subcontrol-origin: padding; subcontrol-position: center right; right: 8px; }
QPushButton:checked, QToolButton:checked {
  background: #e8f0fe; color: #1967d2; border-color: #aecbfa;
}
QPushButton#primary {
  background: #1a73e8; color: #ffffff; border-color: #1a73e8; font-weight: 600;
}
QPushButton#primary:hover { background: #1765cc; border-color: #1765cc; }
QPushButton#primary:disabled { background: #f1f3f4; color: #80868b; border-color: #e8eaed; }
QPushButton:disabled, QToolButton:disabled {
  color: #80868b; background: #f1f3f4; border-color: #e8eaed;
}
QLineEdit, QPlainTextEdit {
  background: #ffffff; color: #202124; border: 1px solid #dadce0; border-radius: 6px; padding: 4px 8px;
}
QListWidget, QTableWidget {
  background: #ffffff; border: 1px solid #dadce0; border-radius: 6px;
  gridline-color: #e8eaed; outline: none;
}
QHeaderView::section {
  background: #f1f3f4; color: #3c4043; font-weight: 600; padding: 5px 6px;
  border: none; border-bottom: 1px solid #dadce0; border-right: 1px solid #e8eaed;
}
QListWidget::item { padding: 6px 8px; border-bottom: 1px solid #f1f3f4; }
QListWidget::item:selected { background: #d2e3fc; color: #0b57d0; font-weight: 600; border-left: 4px solid #1a73e8; }
QListWidget::item:selected:!active { background: #dce8fc; color: #174ea6; font-weight: 600; border-left: 4px solid #1a73e8; }
QTabWidget::pane { border: 1px solid #dadce0; border-top: none; background: #f8f9fa; padding-top: 4px; }
QTabBar { border-bottom: 1px solid #dadce0; }
QTabBar::tab {
  padding: 8px 16px; font-size: 16px; color: #5f6368; background: transparent;
  border: none; border-bottom: 2px solid transparent; margin-right: 2px;
}
QTabBar::tab:hover { background: #f1f3f4; color: #202124; }
QTabBar::tab:selected { color: #1a73e8; border-bottom: 2px solid #1a73e8; font-weight: 600; }
QCheckBox { spacing: 6px; color: #202124; }
QCheckBox:disabled { color: #80868b; }
QSlider::groove:horizontal { height: 4px; background: #dadce0; border-radius: 2px; }
QSlider::handle:horizontal { width: 14px; margin: -5px 0; background: #1a73e8; border-radius: 7px; }
""".replace("@icons@", (Path(__file__).resolve().parent / "icons").as_posix())


def make_divider(vertical=False, parent=None):
    line = W.QFrame(parent)
    line.setObjectName("vDivider" if vertical else "hDivider")
    line.setFrameShape(W.QFrame.VLine if vertical else W.QFrame.HLine)
    line.setFrameShadow(W.QFrame.Plain)
    return line


def make_card(parent=None, *, margins=(10, 8, 10, 8), spacing=6, layout_cls=W.QVBoxLayout):
    card = W.QFrame(parent)
    card.setProperty("card", True)
    layout = layout_cls(card)
    layout.setContentsMargins(*margins)
    layout.setSpacing(spacing)
    return card, layout


class HighContrastListDelegate(W.QStyledItemDelegate):
    """Ensure selected rows keep vivid foreground/background contrast in Fusion style."""
    _COLOR_MAP = {
        "#137333": ("#ceead6", "#0d652d", "#137333"),  # arrived green
        "#b06000": ("#fde293", "#7a4100", "#f9ab00"),  # collision yellow anchor
        "#c5221f": ("#fad2cf", "#a50e0e", "#c5221f"),  # blocked red
        "#1967d2": ("#d2e3fc", "#0b57d0", "#1a73e8"),  # branch blue
    }

    def paint(self, painter, option, index):
        opt = W.QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        if not (opt.state & W.QStyle.State_Selected):
            super().paint(painter, option, index)
            return
        fg_brush = index.data(C.Qt.ForegroundRole)
        fg_hex = ""
        if isinstance(fg_brush, G.QBrush) and fg_brush.style() != C.Qt.NoBrush:
            fg_hex = fg_brush.color().name().lower()
        elif isinstance(fg_brush, G.QColor):
            fg_hex = fg_brush.name().lower()
        bg_hex, txt_hex, bar_hex = self._COLOR_MAP.get(fg_hex, ("#d2e3fc", "#0b57d0", "#1a73e8"))
        painter.save()
        painter.fillRect(opt.rect, G.QColor(bg_hex))
        bar = C.QRect(opt.rect.left(), opt.rect.top(), 4, opt.rect.height())
        painter.fillRect(bar, G.QColor(bar_hex))
        painter.restore()
        opt.backgroundBrush = G.QBrush(G.QColor(bg_hex))
        opt.font.setBold(True)
        opt.palette.setColor(G.QPalette.Highlight, G.QColor(bg_hex))
        opt.palette.setColor(G.QPalette.HighlightedText, G.QColor(txt_hex))
        opt.palette.setColor(G.QPalette.Text, G.QColor(txt_hex))
        opt.state &= ~(W.QStyle.State_Selected | W.QStyle.State_HasFocus)
        style = opt.widget.style() if opt.widget else W.QApplication.style()
        style.drawControl(W.QStyle.CE_ItemViewItem, opt, painter, opt.widget)


class Curves(W.QWidget):
    shown = C.pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(130)
        self.rows = ()
        self.indices = (0, 8)
        self.metrics = ["q"]
        self.names = LABELS["real"]
        self.cursor = None
        self.series_key = None
        self.chart_cache = None
        self.chart_size = None

    def showEvent(self, event):
        super().showEvent(event)
        self.shown.emit()

    def show_rows(self, rows, indices, metrics, track, cursor):
        key = (id(rows), len(rows), rows[-1]["t_ns"] if rows else None,
               tuple(indices), tuple(metrics), track)
        changed = key != self.series_key
        if changed:
            self.series_key = key
            self.rows, self.indices, self.metrics = rows, indices, metrics
            self.names = LABELS[track]
            self.chart_cache = None
            self.setMinimumHeight(max(145, len(metrics) * 95))
        if changed or self.cursor != cursor:
            self.cursor = cursor
            self.update()

    def paintEvent(self, event):
        scale = self.devicePixelRatioF()
        size = (self.size(), scale)
        if self.chart_cache is None or size != self.chart_size:
            self.chart_cache = G.QPixmap(self.size()*scale)
            self.chart_cache.setDevicePixelRatio(scale)
            self.chart_cache.fill(G.QColor("#ffffff"))
            background = G.QPainter(self.chart_cache)
            background.setFont(self.font())
            background.setRenderHint(G.QPainter.Antialiasing)
            self.draw_series(background)
            background.end()
            self.chart_size = size
        painter = G.QPainter(self)
        painter.drawPixmap(0, 0, self.chart_cache)
        if not (self.metrics and self.rows and self.cursor is not None
                and self.rows[0]["t_ns"] <= self.cursor <= self.rows[-1]["t_ns"]):
            return
        first = self.rows[0]["t_ns"]
        duration = max(1, self.rows[-1]["t_ns"]-first)
        width = max(1, self.width()-24)
        x = 10 + width*(self.cursor-first)/duration
        height = self.height()/len(self.metrics)
        font_height = painter.fontMetrics().height()
        painter.setPen(G.QPen(G.QColor("#7386a2"), 1, C.Qt.DashLine))
        for panel in range(len(self.metrics)):
            painter.drawLine(C.QPointF(x, panel*height+font_height+9),
                             C.QPointF(x, (panel+1)*height-font_height-6))

    def draw_series(self, painter):
        if not self.metrics:
            return
        height = self.height() / len(self.metrics)
        width = max(1, self.width() - 24)
        font = painter.fontMetrics()
        rows = self.rows if isinstance(self.rows, (list, tuple)) else list(self.rows)
        first = rows[0]["t_ns"] if rows else 0
        duration = max(1, rows[-1]["t_ns"]-first) if rows else 1
        stride = max(1, len(rows)//max(1, int(width)*2))
        subset = rows[::stride]
        for panel, metric in enumerate(self.metrics):
            y = panel*height
            label, color, scale = METRICS[metric]
            if metric == "effort" and self.names == LABELS["real"]:
                label = "估算力矩 (N·m)"
            painter.setPen(G.QColor("#3c4043"))
            title = font.elidedText(f"{self.names} · {label}", C.Qt.ElideRight, int(width))
            painter.drawText(C.QPointF(10, y+4+font.ascent()), title)
            if not self.rows or not self.indices:
                continue
            limits = [values[index]*scale for row in subset
                      if (values := row.get(metric)) for index in self.indices if values[index] is not None]
            if not limits:
                continue
            low, high = min(limits), max(limits)
            span = max(high-low, 1e-9)
            top, bottom = y+font.height()+9, y+height-font.height()-6
            painter.setPen(G.QColor("#e0e3e7"))
            painter.drawLine(C.QPointF(10, bottom), C.QPointF(width+10, bottom))
            painter.setPen(G.QColor("#5f6368"))
            extent = font.elidedText(f"{low:.3g} … {high:.3g}", C.Qt.ElideRight, int(width))
            painter.drawText(C.QPointF(10, bottom+4+font.ascent()), extent)
            for i, index in enumerate(self.indices):
                pen = G.QColor(color)
                pen.setHsv((pen.hue() + i*49) % 360, pen.saturation(), pen.value())
                painter.setPen(G.QPen(pen, 1.5))
                path = G.QPainterPath()
                previous = False
                for row in subset:
                    values = row.get(metric)
                    if not values or values[index] is None:
                        previous = False
                        continue
                    point = C.QPointF(10 + width*(row["t_ns"]-first)/duration,
                                      bottom-(bottom-top)*(values[index]*scale-low)/span)
                    if previous and not row.get("gap_before"):
                        path.lineTo(point)
                    else:
                        path.moveTo(point)
                    previous = True
                painter.drawPath(path)


class Timeline(W.QSlider):
    def __init__(self):
        super().__init__(C.Qt.Horizontal)
        self.marks = []
        self.rows = ()

    def frame_for(self, value):
        if not self.rows:
            return 0
        target = self.rows[0]["t_ns"] + round(value*self.duration()/max(1, self.maximum()))
        right = bisect_right(self.rows, target, key=lambda row: row["t_ns"])
        before, after = max(0, right-1), min(right, len(self.rows)-1)
        return min((before, after), key=lambda index: abs(self.rows[index]["t_ns"]-target))

    def duration(self):
        return self.rows[-1]["t_ns"]-self.rows[0]["t_ns"] if len(self.rows) > 1 else 0

    def value_for(self, frame):
        stamp = self.rows[frame]["t_ns"]-self.rows[0]["t_ns"]
        return round(stamp*self.maximum()/max(1, self.duration()))

    def show_frame(self, rows, frame):
        self.rows = rows
        blocked = self.blockSignals(True)
        self.setMaximum(min(2_000_000_000, max(1, self.duration())) if rows else 0)
        self.setValue(self.value_for(frame) if rows else 0)
        self.blockSignals(blocked)

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = G.QPainter(self)
        painter.setPen(G.QPen(G.QColor("#1a73e8"), 2))
        for index in self.marks:
            x = 7 + (self.width()-14)*self.value_for(index)/max(1, self.maximum())
            painter.drawLine(C.QPointF(x, 0), C.QPointF(x, 6))

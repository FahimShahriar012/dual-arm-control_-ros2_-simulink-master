"""分级日志存储与渲染：克制配色（ERROR 红色加粗前缀），按详细等级过滤。"""
import re
import time
from PyQt5 import QtGui as G
from oplog import log as file_log

DEBUG = 10
INFO = 20
WARN = 30
ERROR = 40

LEVEL_NAMES = {
    DEBUG: 'DEBUG',
    INFO: 'INFO',
    WARN: 'WARN',
    ERROR: 'ERROR',
}

LEVEL_COLORS = {
    DEBUG: '#5f6368',
    INFO: '#202124',
    WARN: '#8f4c00',
    ERROR: '#c5221f',
}

LOG_LEVEL_CHOICES = [
    ('仅错误 (ERROR)', ERROR),
    ('精简 (WARN+)', WARN),
    ('标准 (INFO+)', INFO),
    ('详细 / 全部 (DEBUG+)', DEBUG),
]


def infer_level(text):
    """未显式指定等级时，按关键字给出克制分类。"""
    s = str(text)
    if any(k in s for k in ('故障码', '失败', '异常', '错误', '拒绝', '超时', '中断', '无效')):
        return ERROR
    if any(k in s for k in ('过期', '失效', '未就绪', '未确认', '警告')):
        return WARN
    return INFO


_ROS_STATE = re.compile(r'^(待机|使能中|保持|预装|执行|减速|故障)\s+有效=([01])\s+故障=(\d+)(?:\s|$)')


def ros_event_level(text):
    """Classify status values before interpreting free-form error messages."""
    status = _ROS_STATE.match(text)
    if status:
        mode, valid, code = status.groups()
        fault = int(code)
        if mode == '待机' and valid == '0' and fault == 11:
            return WARN  # The source monitor has not established a valid baseline.
        if fault or mode == '故障':
            return ERROR
        return INFO if valid == '1' else WARN
    if re.match(r'^故障\s+\d+\s+触发原因', text):
        return ERROR
    return infer_level(text)


class LogStore:
    def __init__(self, max_entries=2000):
        self.max_entries = max_entries
        self.entries = []

    def clear(self):
        self.entries.clear()

    def add(self, level, message, tag='', *, write_file=True):
        level = int(level)
        if level not in LEVEL_NAMES:
            level = INFO
        stamp = time.strftime('%H:%M:%S')
        text = str(message)
        entry = (stamp, level, str(tag), text)
        self.entries.append(entry)
        if len(self.entries) > self.max_entries:
            del self.entries[:-self.max_entries]
        if write_file:
            label = f"{LEVEL_NAMES[level]}:{tag}" if tag else LEVEL_NAMES[level]
            file_log(label, text)
        return entry

    def filtered(self, min_level):
        min_level = int(min_level)
        return [e for e in self.entries if e[1] >= min_level]

    @staticmethod
    def format_plain(entry):
        stamp, level, tag, text = entry
        name = LEVEL_NAMES.get(level, 'INFO')
        prefix = f'[{tag}] ' if tag else ''
        return f'{stamp}  {name:<5}  {prefix}{text}'

    @staticmethod
    def append_to_widget(edit, entry):
        stamp, level, tag, text = entry
        name = LEVEL_NAMES.get(level, 'INFO')
        color = G.QColor(LEVEL_COLORS.get(level, LEVEL_COLORS[INFO]))
        cursor = edit.textCursor()
        cursor.movePosition(G.QTextCursor.End)
        if edit.document().blockCount() > 1 or edit.toPlainText():
            cursor.insertBlock()

        meta_fmt = G.QTextCharFormat()
        meta_fmt.setForeground(G.QColor('#5f6368'))
        cursor.insertText(f'{stamp}  ', meta_fmt)

        lvl_fmt = G.QTextCharFormat()
        lvl_fmt.setForeground(color)
        if level == ERROR:
            lvl_fmt.setFontWeight(G.QFont.Bold)
        cursor.insertText(f'{name:<5}  ', lvl_fmt)

        body_fmt = G.QTextCharFormat()
        body_fmt.setForeground(G.QColor('#202124' if level != DEBUG else '#5f6368'))
        prefix = f'[{tag}] ' if tag else ''
        cursor.insertText(f'{prefix}{text}', body_fmt)

    def render_to_widget(self, edit, min_level):
        edit.clear()
        for entry in self.filtered(min_level):
            self.append_to_widget(edit, entry)

"""离屏核对纯 ROS 直连、分级日志、格式化显示、JSON 列名、速度绑定与独立示教窗口。"""
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5 import QtWidgets as W
from rclpy.task import Future
from teach_gui import OfflineNode, Window
from teach_session import JOINTS
from cspace_monitor import (
    FRAME, WATCH_TAG,
    UPLOAD_PROBE_BACKOFF, FAST_RECOVERY_WINDOW_S, FAST_TCP_RETRY_S,
    SEMAPHORE_PAUSE_WINDOW_S, UNREADY_RESET_VERIFY_S,
)
from cspace_protocol import LOCAL, NAMES, STATE, UDP
from display_format import DEFAULT_SAMPLE_FORMAT, dump_labels_json, load_format_config, load_labels_json
from gui_config import (FEEDBACK_FRESH_S, FEEDBACK_TIMEOUT_S,
                        ROS_ACTION_DROP_TIMEOUT_S, ROS_FALLBACK_TIMEOUT_S)
from log_store import DEBUG, ERROR, INFO, WARN
from station_io import INITIAL, LABELS, SCALE, frame, upload_image
import station_diagnostics
from station_diagnostics import StartupReport, inspect_upload


def make_mock_node(publishers=0):
    node = OfflineNode()
    node.create_client = Mock()
    node.create_subscription = Mock()
    node.count_publishers = Mock(return_value=publishers)
    return node


class MonitorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])
        background = patch.object(Window, '_sys_loop')
        background.start()
        cls.addClassCleanup(background.stop)

    def _make_window(self, publishers=0):
        node = make_mock_node(publishers)
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket') as qsocket:
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            return window, node, qsocket

    def test_gui_monitor_routes_and_removed_legacy_controls(self):
        window, _, qsocket = self._make_window()
        monitor = window.monitor
        self.assertEqual([window.pages.tabText(i) for i in range(window.pages.count())],
                         ['轨迹记录', '曲线', 'CSPACE 直连'])
        self.assertFalse(hasattr(window, 'cancel_button'))
        self.assertFalse(monitor.legacy_compat_enabled)
        self.assertTrue(window.transfer.sync_button.isHidden())
        self.assertIsNone(monitor.legacy)
        self.assertEqual(monitor.stack.currentIndex(), 0)
        button_texts = [b.text() for b in monitor.findChildren(W.QPushButton)]
        self.assertNotIn('查看曲线', button_texts)
        self.assertIn('发送当前示教轨迹', button_texts)
        self.assertFalse(window.feedback_tab.server.isListening())

        monitor.on_tcp_connected()
        qsocket.return_value.write.assert_called_once_with(WATCH_TAG)
        f = FRAME.pack(STATE, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 1, 1, 0, 0, 0, *([0] * 60))
        monitor.fixed(f, 'TCP 只读')
        self.assertEqual(monitor.source, 'TCP 只读')
        with self.assertRaises(RuntimeError):
            monitor.require_ros()
        monitor.from_ros(f, time.monotonic())
        self.assertEqual(monitor.source, 'ROS')
        fault = FRAME.pack(STATE, 0, 0, 0, 6, 15, 0, 0, 0, 3, 1, 0, 2, 0, 0, 0, *([0] * 60))
        monitor.from_ros(fault, time.monotonic())
        monitor.from_ros(fault, time.monotonic())
        self.assertEqual(monitor.log.toPlainText().count('超过 CSP 时效限制'), 1)
        timeout = FRAME.pack(STATE, 0, 0, 0, 6, 14, 0, 0, 0, 3, 1, 0, 3, 0, 0, 0, *([0] * 60))
        monitor.from_ros(timeout, time.monotonic())
        self.assertIn('CSP 执行保护触发，触发判据见当拍诊断', monitor.log.toPlainText())
        pending = FRAME.pack(STATE, 0, 0, 0, 6, 13, 0, 0, 0, 3, 1, 0, 4, 0, 0, 0, *([0] * 60))
        monitor.from_ros(pending, time.monotonic())
        self.assertIn('等待主站归还命令槽超时', monitor.log.toPlainText())
        self.assertFalse(monitor.telemetry.valid)

    def test_log_levels_filtering_and_error_red_color(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.clear_log()
        monitor.set_log_level(INFO)
        monitor.append('调试细节', DEBUG, '调试')
        monitor.append('普通信息', INFO, '下发')
        monitor.append('警示信息', WARN, '连接')
        monitor.append('错误明细', ERROR, '故障')
        text_info = monitor.log.toPlainText()
        self.assertNotIn('调试细节', text_info)
        self.assertIn('INFO   [下发] 普通信息', text_info)
        self.assertIn('WARN   [连接] 警示信息', text_info)
        self.assertIn('ERROR  [故障] 错误明细', text_info)
        # Switch to ERROR only
        monitor.set_log_level(ERROR)
        text_err = monitor.log.toPlainText()
        self.assertIn('错误明细', text_err)
        self.assertNotIn('普通信息', text_err)
        self.assertNotIn('警示信息', text_err)
        # Check HTML contains red color for ERROR
        self.assertIn('#c5221f', monitor.log.toHtml() if hasattr(monitor.log, 'toHtml') else monitor.log.document().toHtml())
        # Switch to DEBUG shows everything
        monitor.set_log_level(DEBUG)
        text_all = monitor.log.toPlainText()
        for expected in ('调试细节', '普通信息', '警示信息', '错误明细'):
            self.assertIn(expected, text_all)

    def test_no_confirm_popups_for_motion_but_kept_for_elf_download(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.source = 'ROS'
        monitor.last = monitor.last_ros = time.monotonic()
        monitor.raw = [0] * 56
        monitor.expected_firmware = None
        monitor.telemetry = SimpleNamespace(csp=1, valid=1, mode=2, settled=1, fault=0, status=(0x27,) * 12)
        monitor.power.service_is_ready.return_value = True
        monitor.halt.service_is_ready.return_value = True
        monitor.follow.server_is_ready.return_value = True
        with patch('cspace_monitor.W.QMessageBox.question', side_effect=AssertionError('不应弹出确认框')):
            monitor.start()
            monitor.send_goal(np.zeros(12), label='回零')
            monitor.finish('测试结束')
            monitor.cancel()
            monitor.stop()
        # Download still asks for confirmation
        with patch('cspace_monitor.W.QFileDialog.getOpenFileName', return_value=('/tmp/TBD6_ReadOnly.elf', '')), \
                patch('cspace_monitor.upload_image', return_value=(b'', b'', 'a' * 64)), \
                patch('cspace_monitor.W.QMessageBox.question', return_value=W.QMessageBox.No) as qbox:
            monitor.download()
            qbox.assert_called_once()

    def test_joint_dialog_copies_latest_angles_as_json_in_arm_order(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        monitor.raw = [0] * 56
        monitor.last = time.monotonic()
        clipboard = W.QApplication.clipboard()
        clipboard.setText('原剪贴板')

        def copy_and_close(dialog):
            button = next(b for b in dialog.findChildren(W.QPushButton) if b.text() == '复制当前角度')
            monitor.last = time.monotonic() - 1
            button.click()
            self.assertEqual(clipboard.text(), '原剪贴板')
            monitor.raw[:6] = [100, 200, 300, 400, 500, 600]
            monitor.raw[18:24] = [-700, -800, -900, -1000, -1100, -1200]
            monitor.last = time.monotonic()
            button.click()
            return W.QDialog.Rejected

        with patch.object(W.QDialog, 'exec_', copy_and_close), patch.object(monitor, 'send_goal') as send:
            monitor.target(False)
            send.assert_not_called()
        counts = [100, 200, 300, 400, 500, 600, -700, -800, -900, -1000, -1100, -1200]
        self.assertEqual(json.loads(clipboard.text()), [round(value * SCALE, 6) for value in counts])

    @staticmethod
    def _ros_state(monitor, sid, *, mode=2, settled=1):
        frame_data = FRAME.pack(STATE, sid, 1, 0, mode, 0, 0, 0, 0, 3, 1, 1, 1,
                                settled, 0, 0, *([0] * 48), *([0x27] * 12))
        monitor.from_ros(frame_data, time.monotonic())
        return frame_data

    def test_ros_exit_releases_pending_result_and_rechecks_live_feedback(self):
        window, _, _ = self._make_window(publishers=1)
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        monitor.probe_semaphores = Mock()
        monitor.probe_management = Mock()
        monitor.follow.server_is_ready.return_value = True
        pending_goal, pending_result, next_goal = Future(), Future(), Future()
        monitor.follow.send_goal_async.side_effect = [pending_goal, next_goal]
        done = Mock()
        self._ros_state(monitor, 41)
        monitor.send_goal(np.zeros(12), label='回零', on_done=done)
        pending_goal.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: pending_result))
        self.app.processEvents()
        self.assertTrue(monitor.active)
        self._ros_state(monitor, 41, mode=4, settled=0)

        monitor.follow.server_is_ready.return_value = False
        monitor.last_ros = time.monotonic() - (ROS_ACTION_DROP_TIMEOUT_S + 0.05)
        monitor.poll()
        self.assertFalse(monitor.active)
        self.assertTrue(pending_result.cancelled())
        self.assertTrue(monitor.is_motion_locked())
        done.assert_called_once_with(False, 'ROS 动作服务已断开，上一动作结果未确认')
        monitor.halt.call_async.assert_not_called()

        monitor.follow.server_is_ready.return_value = True
        self._ros_state(monitor, 42, mode=2, settled=0)
        with self.assertRaisesRegex(RuntimeError, '固件反馈确认已使能并停稳'):
            monitor.send_goal(np.zeros(12), label='回零')
        self._ros_state(monitor, 42)
        monitor.send_goal(np.zeros(12), label='回零')
        pending_result.set_result(SimpleNamespace(status=4))
        self.app.processEvents()
        self.assertTrue(monitor.active)
        self.assertEqual(monitor.follow.send_goal_async.call_count, 2)
        self.assertNotIn('已确认到位', monitor.log.toPlainText())

    def test_new_session_discards_late_goal_reply_without_restarting_gui(self):
        window, _, _ = self._make_window(publishers=1)
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        monitor.follow.server_is_ready.return_value = True
        old_goal, new_goal, new_result = Future(), Future(), Future()
        monitor.follow.send_goal_async.side_effect = [old_goal, new_goal]
        done = Mock()
        self._ros_state(monitor, 41)
        monitor.send_goal(np.zeros(12), on_done=done)
        self._ros_state(monitor, 42)
        done.assert_called_once_with(False, 'ROS 直连会话已结束，上一动作结果未确认')
        self.assertTrue(old_goal.cancelled())

        next_done = Mock()
        monitor.send_goal(np.zeros(12), on_done=next_done)
        old_handle = Mock(accepted=True)
        old_goal.set_result(old_handle)
        new_goal.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: new_result))
        self.app.processEvents()
        old_handle.get_result_async.assert_not_called()
        self.assertTrue(monitor.active)
        new_result.set_result(SimpleNamespace(status=4))
        self.app.processEvents()
        self.assertFalse(monitor.active)
        next_done.assert_called_once_with(True, '已确认到位')

    def test_tcp_fallback_abandons_waiting_goal_and_keeps_motion_blocked(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        monitor.follow.server_is_ready.return_value = True
        goal = Future()
        monitor.follow.send_goal_async.return_value = goal
        ready = self._ros_state(monitor, 41)
        monitor.send_goal(np.zeros(12))
        monitor.fixed(ready, 'TCP 只读')
        self.assertFalse(monitor.active)
        self.assertTrue(goal.cancelled())
        with self.assertRaisesRegex(RuntimeError, '只读状态'):
            monitor.send_goal(np.zeros(12))
        monitor.follow.send_goal_async.assert_called_once()

    def test_send_goal_exception_does_not_lock_motion(self):
        window, _, _ = self._make_window(publishers=1)
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        self._ros_state(monitor, 41)
        monitor.follow.server_is_ready.return_value = False
        with self.assertRaisesRegex(RuntimeError, '柔顺 CSP 动作服务未就绪'):
            monitor.send_goal(np.zeros(12))
        with self.assertRaisesRegex(RuntimeError, 'ROS 动作服务未就绪'):
            monitor.send_goal(np.zeros(12), compliant=False)
        monitor.follow.server_is_ready.return_value = True
        monitor.follow.send_goal_async.side_effect = RuntimeError('目标发送失败')
        with self.assertRaisesRegex(RuntimeError, '目标发送失败'):
            monitor.send_goal(np.zeros(12))
        self.assertFalse(monitor.is_motion_locked())

    def test_legacy_elf_compat_settings_gate_and_no_popups(self):
        window, node, _ = self._make_window(publishers=0)
        monitor = window.monitor
        monitor.timer.stop()
        # Default: hidden & blocked
        self.assertFalse(monitor.legacy_compat_enabled)
        self.assertTrue(window.transfer.sync_button.isHidden())
        with self.assertRaises(RuntimeError):
            monitor.open_legacy()
        node.count_publishers.return_value = 1
        with self.assertRaises(RuntimeError):
            monitor.set_legacy_compat(True)
        self.assertGreaterEqual(window.pages.indexOf(monitor), 0)
        node.count_publishers.return_value = 0
        monitor.set_legacy_compat(True)
        self.addCleanup(monitor.settings.setValue, 'monitor/legacy_elf_compat', False)
        self.assertEqual(window.pages.indexOf(monitor), -1)
        self.assertFalse(window.transfer.sync_button.isHidden())
        self.assertIsNone(monitor.legacy)
        with self.assertRaises(RuntimeError):
            monitor.open_teach_dialog()
        node.count_publishers.return_value = 1
        with patch('cspace_monitor.socket.socket') as sock_cls:
            with self.assertRaises(RuntimeError):
                monitor.open_legacy()
            sock_cls.assert_not_called()
        node.count_publishers.return_value = 0
        fake_sock = Mock()
        fake_sock.sendto.return_value = 56
        with patch('cspace_monitor.socket.socket', return_value=fake_sock):
            window.transfer.sync_button.click()
        self.assertTrue(monitor.legacy_window.isVisible())
        self.assertTrue(monitor.isVisible())
        self.assertFalse(monitor.teach_button.isVisible())
        fake_sock.sendto.assert_not_called()
        with self.assertRaises(RuntimeError):
            monitor.cancel()
        monitor.from_ros(b'unused', time.monotonic())
        self.assertIsNone(monitor.telemetry)
        fake_sock.bind.assert_called_once_with((LOCAL, UDP))
        fake_sock.setblocking.assert_called_once_with(False)
        self.assertIs(monitor.legacy, fake_sock)
        self.assertEqual(monitor.stack.currentIndex(), 1)
        button_texts = [b.text() for b in monitor.findChildren(W.QPushButton)]
        for expected in ('上传 ELF', '关节运动', '位置运动', '复位（回零）', '轨迹初始姿态', '开启轨迹', 'Jdata', '左开', '左闭', '右开', '右闭'):
            self.assertIn(expected, button_texts)

        # Legacy operations dispatch with zero confirmation popups and emit INFO logs
        monitor.clear_log()
        monitor.set_log_level(INFO)
        monitor.last = time.monotonic()
        monitor.raw = [0] * 56
        with patch('cspace_monitor.W.QMessageBox.question', side_effect=AssertionError('不应弹出确认框')):
            monitor.start()
            self.assertTrue(monitor.started)
            monitor.send_goal(np.zeros(12), label='回零')
            self.assertIsNotNone(monitor.goal)
            monitor.check_arrival(time.monotonic())
            self.assertIsNone(monitor.goal)
            monitor.branch = ''
            monitor.old_action('goto')
            self.assertEqual(monitor.branch, 'goto')
            # Move mock feedback to INITIAL pose for play check
            pulses = [round(angle / SCALE) for angle in INITIAL]
            monitor.raw[:6] = pulses[:6]
            monitor.raw[18:24] = pulses[6:12]
            monitor.old_action('play')
            self.assertEqual(monitor.branch, 'play')
            monitor.grip(0x84, '左开')
            monitor.branch = ''
            with patch('cspace_monitor.W.QDialog.exec_', return_value=W.QDialog.Accepted):
                monitor.jdata()
            self.assertEqual(monitor.branch, 'jdata')
            # Disabling compat while started must raise RuntimeError
            with self.assertRaises(RuntimeError):
                monitor.set_legacy_compat(False)
            monitor.stop()
            self.assertFalse(monitor.started)
        sent_opcodes = [struct.unpack('<14I', call.args[0])[0] for call in fake_sock.sendto.call_args_list]
        self.assertEqual(sent_opcodes, [640, 513, 641, 642, 0x84, 136, 640])
        log_text = monitor.log.toPlainText()
        for snippet in ('启动 / 使能请求', '回零', '轨迹初始姿态 (goto)', '开启轨迹 (play)', '夹爪指令 左开', 'Jdata', '停止请求'):
            self.assertIn(snippet, log_text)
        self.assertIn('INFO', log_text)

        # Disable compat when idle -> closes UDP, switches back to page 0, hides selector
        monitor.set_legacy_compat(False)
        fake_sock.close.assert_called_once()
        self.assertIsNone(monitor.legacy)
        self.assertGreaterEqual(window.pages.indexOf(monitor), 0)
        self.assertEqual(monitor.stack.currentIndex(), 0)
        self.assertTrue(window.transfer.sync_button.isHidden())

    def test_legacy_window_close_and_reopen(self):
        window, node, _ = self._make_window()
        monitor = window.monitor
        monitor.timer.stop()
        self.addCleanup(monitor.settings.setValue, 'monitor/legacy_elf_compat', False)
        monitor.set_legacy_compat(True)
        with patch('cspace_monitor.socket.socket') as factory:
            sync = window.transfer.sync_button
            sync.click()
            udp = factory.return_value
            monitor.accept(b'', [0] * 56)
            self.assertEqual(monitor.legacy_point()['q']['left_j1'], 0.)
            monitor.accept(b'', [0]*6 + [201] + [0]*49)
            with self.assertRaises(ValueError):
                monitor.legacy_point()
            monitor.started = True
            self.assertFalse(monitor.legacy_window.close())
            monitor.started = False
            self.assertTrue(monitor.legacy_window.close())
            udp.close.assert_called_once()
            self.assertIsNone(monitor.legacy)
            self.assertIsNone(monitor.raw)
            monitor.poll()
            monitor.tcp.connectToHost.assert_not_called()
            self.assertEqual(window.pages.indexOf(monitor), -1)
            sync.click()
            self.assertEqual(factory.call_count, 2)
            udp.sendto.assert_not_called()
            monitor.set_legacy_compat(False)
            self.assertEqual(window.pages.tabText(2), 'CSPACE 直连')
            self.assertTrue(sync.isHidden())
            self.assertFalse(monitor.legacy_window.isVisible())
            self.assertEqual(monitor.common_buttons['关节角度'].text(), '关节角度')

    def test_formatted_display_sample_json_and_json_labels(self):
        self.assertTrue(DEFAULT_SAMPLE_FORMAT.is_file())
        cfg = load_format_config(DEFAULT_SAMPLE_FORMAT, LABELS)
        self.assertTrue(cfg['groups'])
        first_group = cfg['groups'][0]
        self.assertGreaterEqual(len(first_group['indices']), 2)
        # Labels JSON roundtrip and validation
        text = dump_labels_json(LABELS)
        self.assertEqual(load_labels_json(text), LABELS)
        with self.assertRaises(ValueError):
            load_labels_json(json.dumps(['only_one']))

        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.load_format_file(DEFAULT_SAMPLE_FORMAT)
        self.assertEqual(monitor.display_mode.currentIndex(), 1)
        self.assertEqual(monitor.table.item(0, 0).text(), first_group['title'])
        monitor.raw = [1000] * 36 + [42] * 20
        monitor.refresh_table_values(True)
        # First field row matches the first two indices in the loaded format config
        self.assertEqual(monitor.table.item(1, 0).text(), monitor.labels[first_group['indices'][0]])
        self.assertEqual(monitor.table.item(1, 2).text(), monitor.labels[first_group['indices'][1]])
        # Switch back to raw 56 words
        monitor.display_mode.setCurrentIndex(0)
        self.assertEqual(monitor.table.rowCount(), 14)
        self.assertEqual(monitor.table.columnCount(), 8)

    def test_shared_speed_binding_lock_and_teach_dialog_flow(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        # Prepare a named trajectory in library
        q0 = dict.fromkeys(JOINTS, 0.0)
        q1 = {**q0, 'left_j1': 0.05}
        q2 = {**q0, 'left_j1': 0.10}
        window.entry['library'] = [{
            'name': '测试示教轨迹A',
            'samples': [
                {'t_ns': 0, 'q': q0},
                {'t_ns': 500_000_000, 'q': q1},
                {'t_ns': 1_000_000_000, 'q': q2},
            ],
            'nodes': [
                {'name': '起点', 'sample': 0},
                {'name': '中点', 'sample': 1},
                {'name': '终点', 'sample': 2},
            ],
        }]
        window.active_library_index = 0
        window.refresh()
        monitor.open_teach_dialog()
        dlg = monitor.teach_dialog
        self.addCleanup(dlg.close)
        self.assertFalse(dlg.isModal())
        # Offline simulation disables sync checkbox
        self.assertFalse(dlg.sync_sim_check.isEnabled())
        self.assertFalse(dlg.sync_sim_check.isChecked())
        self.assertEqual(dlg.trajectory_combo.count(), 1)
        self.assertNotIn('当前录制', dlg.trajectory_combo.currentText())
        self.assertIn('测试示教轨迹A', dlg.trajectory_combo.currentText())

        # Speed synchronized across all 3 pages
        dlg.speed_spin.setValue(60)
        self.assertEqual(window.speed.value(), 60)
        self.assertEqual(monitor.speed_spin.value(), 60)
        window.speed.setValue(45)
        self.assertEqual(monitor.speed_spin.value(), 45)
        self.assertEqual(dlg.speed_spin.value(), 45)

        # Locked during motion
        window.set_speed_locked(True)
        self.assertFalse(window.speed.isEnabled())
        self.assertFalse(monitor.speed_spin.isEnabled())
        self.assertFalse(dlg.speed_spin.isEnabled())
        window.set_speed_locked(False)
        self.assertTrue(dlg.speed_spin.isEnabled())

        # Before reaching initial point, execution buttons stay disabled
        self.assertFalse(dlg.forward_button.isEnabled())
        self.assertFalse(dlg.reverse_button.isEnabled())
        self.assertFalse(dlg.next_point_button.isEnabled())

        # Prepare mock ROS feedback ready at start
        monitor.source = 'ROS'
        monitor.last = monitor.last_ros = time.monotonic()
        monitor.raw = [0] * 56
        monitor.expected_firmware = None
        monitor.telemetry = SimpleNamespace(csp=1, valid=1, mode=2, settled=1, fault=0, status=(0x27,) * 12)
        monitor.follow.server_is_ready.return_value = True

        monitor.clear_log()
        monitor.set_log_level(INFO)
        dlg.go_initial()
        self.assertIn('前往初始点 #0', monitor.log.toPlainText())
        monitor.finish('已确认到位', True)
        self.assertTrue(dlg.at_start)
        self.assertTrue(dlg.forward_button.isEnabled())
        self.assertTrue(dlg.next_point_button.isEnabled())

        # Forward slice logs ONLY summary range, not each point
        dlg.run_forward()
        txt = monitor.log.toPlainText()
        self.assertIn('切片范围 #0 → #2', txt)
        self.assertIn('共 3 点', txt)
        monitor.finish('已确认到位', True)
        self.assertEqual(dlg.current_index, 2)

        # Reverse slice works back to #0 (update mock feedback to frame #2 pose first)
        monitor.raw[0] = round(np.rad2deg(0.10) / (360 / 131072))
        dlg.run_reverse()
        self.assertIn('切片范围 #2 → #0', monitor.log.toPlainText())
        self.assertIn('逆向', monitor.log.toPlainText())
        monitor.finish('已确认到位', True)
        self.assertEqual(dlg.current_index, 0)

    def test_semaphores_visible_with_ros_and_stale_after_ssh_failure(self):
        window, _, _ = self._make_window(publishers=1)
        monitor = window.monitor
        monitor.timer.stop()
        monitor.expected_firmware = None
        monitor.source = 'ROS'
        monitor.last = monitor.last_ros = time.monotonic()
        monitor.apply_semaphores(((0, 105792), monitor.last, '15:30:00'))
        with patch.object(monitor, 'probe_semaphores') as probe:
            monitor.poll()
            probe.assert_called_once()
            self.assertTrue(monitor.feedback_ready)
            status = monitor.firmware_status.text()
            self.assertIn('sem_1：0', status)
            self.assertIn('sem_2：105792', status)
            self.assertIn('15:30:00', status)
            monitor.apply_semaphores(None)
            monitor.last_draw = 0
            monitor.poll()
            self.assertIn('sem_2：105792（过期）', monitor.firmware_status.text())
            monitor.apply_semaphores(((None, None), time.monotonic(), '15:30:01'))
            monitor.last_draw = 0
            monitor.poll()
            self.assertIn('sem_1：不可读   sem_2：不可读', monitor.firmware_status.text())

    def test_firmware_selection_survives_gui_restart(self):
        from PyQt5.QtCore import QSettings
        node = make_mock_node(0)
        with tempfile.TemporaryDirectory() as folder:
            config = str(Path(folder) / 'settings.ini')
            digest = 'a' * 64
            def settings(*_):
                return QSettings(config, QSettings.IniFormat)
            with patch('sim_to_real.C.QSettings', side_effect=settings), \
                    patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'):
                first = Window(node, 87, direct=True)
                first.monitor.timer.stop()
                with patch('cspace_monitor.W.QFileDialog.getOpenFileName',
                           return_value=('/tmp/TBD6_ReadOnly.elf', '')), \
                        patch.object(first.monitor, 'confirm', return_value=True), \
                        patch.object(first.monitor, 'check_upload'), \
                        patch('cspace_monitor.upload_image', return_value=(b'', b'', digest)), \
                        patch('cspace_monitor.threading.Thread'):
                    first.monitor.download()
                first.close()
                reopened = Window(node, 87, direct=True)
                reopened.monitor.timer.stop()
                self.addCleanup(reopened.close)
                self.assertEqual(reopened.monitor.expected_firmware, ('TBD6_ReadOnly.elf', digest))
                self.assertIn('等待重新核验', reopened.monitor.firmware_status.text())
                self.assertFalse(reopened.monitor.verified_firmware)

    def test_download_reports_resident_ros_before_file_dialog(self):
        window, node, _ = self._make_window(publishers=1)
        monitor = window.monitor
        with patch('cspace_monitor.W.QMessageBox.warning') as warning, \
                patch('cspace_monitor.W.QFileDialog.getOpenFileName') as select:
            button = next(b for b in monitor.findChildren(W.QPushButton)
                          if b.text() == '连接并启动固件')
            button.click()
            select.assert_not_called()
            warning.assert_called_once()
            self.assertIn('direct.launch.py', warning.call_args.args[2])
            self.assertIn('通信超时', monitor.log.toPlainText())
        node.count_publishers.return_value = 0
        with patch('cspace_monitor.W.QFileDialog.getOpenFileName',
                   return_value=('', '')) as select:
            monitor.dispatch_action(monitor.download)
            select.assert_called_once()

    def test_start_color_uses_drive_feedback_and_log_window_is_nonmodal(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.set_log_level(DEBUG)
        monitor.telemetry = SimpleNamespace(status=(0x27,) * 12)
        monitor.update_start_indicator(True)
        self.assertIn('#238636', monitor.start_button.styleSheet())
        monitor.update_start_indicator(False)
        self.assertIn('#ffffff', monitor.start_button.styleSheet())
        monitor.telemetry.status = (0x27,) * 11 + (0x670,)
        monitor.update_start_indicator(True)
        self.assertNotIn('#238636', monitor.start_button.styleSheet())
        with patch('cspace_monitor.N.QTcpSocket'):
            monitor.show_log_window()
            self.assertFalse(monitor.log_window.isModal())
            monitor.append('新增日志同步检查', INFO, '测试')
            view = monitor.log_view
            self.assertIn('新增日志同步检查', view.toPlainText())
            self.assertIs(view.document(), monitor.log.document())
            from PyQt5.QtNetwork import QAbstractSocket
            monitor.debug_publisher = Mock()
            monitor.debug_publisher.get_subscription_count.return_value = 1
            monitor.ssh_input.setPlainText('1')
            monitor.send_ssh()
            self.assertEqual(monitor.debug_publisher.publish.call_args.args[0].data, '1')
            monitor.ssh_mode.setCurrentIndex(1)
            monitor.debug_tcp.state.return_value = QAbstractSocket.ConnectedState
            monitor.debug_tcp.write.return_value = 2
            monitor.ssh_input.setPlainText('1')
            with patch('cspace_monitor.ssh') as ssh_mock:
                monitor.send_ssh()
                monitor.debug_tcp.write.assert_called_once_with(b'1\n')
                ssh_mock.assert_not_called()
            monitor.debug_tcp.canReadLine.side_effect = [True, False]
            monitor.debug_tcp.readLine.return_value = b'ACK 1\n'
            monitor.debug_tcp.bytesAvailable.return_value = 0
            monitor.read_debug()
            self.assertIn('接收 < ACK 1', view.toPlainText())
            monitor.log_window.close()
            self.assertTrue(monitor.isEnabled())

    def test_upload_identity_and_feedback_are_required_after_disconnect(self):
        node = make_mock_node(0)
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
                patch('cspace_monitor.upload') as upload, \
                patch('cspace_monitor.inspect_upload') as inspect, \
                patch('cspace_monitor.threading.Thread') as thread:
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            monitor = window.monitor
            monitor.timer.stop()
            monitor.expected_firmware = ('test.elf', 'hash')
            monitor.source = 'TCP 只读'
            monitor.last = time.monotonic()
            monitor.next_diagnostic = float('inf')
            monitor.poll()
            self.assertIn('管理诊断', monitor.link.text())
            report = StartupReport('test.elf · SHA-256 一致', 'PID 6', '', True)
            monitor.apply_diagnostic(0, report)
            monitor.last_draw = 0.
            monitor.poll()
            self.assertTrue(monitor.feedback_ready)
            monitor.on_tcp_disconnected()
            monitor.last_draw = 0.
            monitor.poll()
            self.assertIn('管理诊断', monitor.link.text())
            self.assertFalse(monitor.verified_firmware)
            inspect.return_value = report
            thread.call_args.kwargs['target']()
            inspect.assert_called_once_with('test.elf', 'hash')
            monitor.last = time.monotonic()
            monitor.last_draw = 0.
            monitor.poll()
            self.assertTrue(monitor.feedback_ready)
            upload.assert_not_called()

    def test_upload_probe_backoff_and_semaphore_pause(self):
        node = make_mock_node(0)
        now = 100.0
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
                patch('cspace_monitor.threading.Thread') as thread, \
                patch('cspace_monitor.time.monotonic', side_effect=lambda: now):
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            thread.reset_mock()
            monitor = window.monitor
            monitor.timer.stop()
            monitor.expected_firmware = ('TBD6_ReadOnly.elf', 'a' * 64)
            monitor.on_file_sent('TBD6_ReadOnly.elf', 0.052)
            self.assertAlmostEqual(monitor.next_diagnostic, now + UPLOAD_PROBE_BACKOFF[0])
            self.assertEqual(monitor.probe_attempt, 0)
            self.assertAlmostEqual(monitor.retry, now + FAST_TCP_RETRY_S)
            monitor.probe_management(now + 0.1)
            monitor.probe_semaphores(now + 0.1)
            thread.assert_not_called()
            t = now + UPLOAD_PROBE_BACKOFF[0]
            for expected_delay in UPLOAD_PROBE_BACKOFF[1:]:
                monitor.diagnostic_busy = False
                monitor.probe_management(t)
                self.assertAlmostEqual(monitor.next_diagnostic, t + expected_delay)
                if t - now < SEMAPHORE_PAUSE_WINDOW_S:
                    before_sem = thread.call_count
                    monitor.next_semaphore = 0.
                    monitor.probe_semaphores(t)
                    self.assertEqual(thread.call_count, before_sem)
                t = monitor.next_diagnostic
            self.assertEqual(monitor.probe_attempt, len(UPLOAD_PROBE_BACKOFF) - 1)
            before_count = thread.call_count
            monitor.next_semaphore = 0.
            monitor.probe_semaphores(now + SEMAPHORE_PAUSE_WINDOW_S - 0.1)
            self.assertEqual(thread.call_count, before_count)
            now = now + 0.6
            verified = StartupReport('TBD6_ReadOnly.elf · SHA-256 一致', '运行中，PID 12', '', True)
            monitor.apply_diagnostic(monitor.diagnostic_epoch, verified)
            self.assertTrue(monitor.verified_firmware)
            self.assertEqual(monitor.probe_attempt, 0)
            self.assertEqual(monitor.upload_finished_at, 0.)
            self.assertIn('工件核验通过 · 发送后 0.600 s', monitor.log.toPlainText())
            monitor.next_semaphore = 0.
            monitor.probe_semaphores(now)
            self.assertEqual(thread.call_count, before_count + 1)

    def test_fast_tcp_reconnect_during_post_upload_window(self):
        from PyQt5.QtNetwork import QAbstractSocket
        node = make_mock_node(0)
        now = 200.0
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket') as qsock, \
                patch('cspace_monitor.time.monotonic', side_effect=lambda: now):
            sock = qsock.return_value
            sock.state.return_value = QAbstractSocket.UnconnectedState
            sock.bind.return_value = True
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            monitor = window.monitor
            monitor.timer.stop()
            monitor.upload_finished_at = now
            monitor.retry = now - 0.01
            monitor.last_draw = now
            monitor.poll()
            self.assertAlmostEqual(monitor.retry, now + FAST_TCP_RETRY_S)
            now += FAST_RECOVERY_WINDOW_S + 0.1
            monitor.retry = now - 0.01
            monitor.last_draw = now
            monitor.poll()
            self.assertAlmostEqual(monitor.retry, now + 2.0)

    def test_transient_invalid_frame_keeps_verified_but_sustained_loss_resets(self):
        node = make_mock_node(0)
        now = 300.0
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
                patch('cspace_monitor.inspect_upload') as inspect, \
                patch('cspace_monitor.time.monotonic', side_effect=lambda: now):
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            monitor = window.monitor
            monitor.timer.stop()
            monitor.expected_firmware = ('test.elf', 'h' * 64)
            monitor.source = 'TCP 只读'
            monitor.verified_firmware = True
            monitor.feedback_ready = True
            monitor.last = now
            monitor.accept(b'', None, False)
            self.assertEqual(monitor.last, 0.)
            with patch.object(monitor, 'probe_management') as probe:
                monitor.last_draw = 0.
                monitor.poll()
                self.assertFalse(monitor.feedback_ready)
                self.assertTrue(monitor.verified_firmware)
                probe.assert_not_called()
                now += 0.2
                monitor.last = now
                monitor.last_draw = 0.
                monitor.poll()
                self.assertTrue(monitor.feedback_ready)
                self.assertTrue(monitor.verified_firmware)
                probe.assert_not_called()
                monitor.last = 0.
                now += 0.1
                monitor.last_draw = 0.
                monitor.poll()
                self.assertTrue(monitor.verified_firmware)
                now += UNREADY_RESET_VERIFY_S
                monitor.last_draw = 0.
                monitor.poll()
                self.assertFalse(monitor.verified_firmware)
                probe.assert_called_once()
                inspect.assert_not_called()

    def test_inspect_upload_fast_shell_probe_and_ssh_recovery(self):
        digest = 'b' * 64
        with patch.object(station_diagnostics, 'ssh',
                          return_value=SimpleNamespace(returncode=0, stdout=f'FILE {digest}\nPID 42 {digest}\n', stderr='')) as mock_ssh, \
                patch.object(station_diagnostics, 'read_semaphores') as mock_sem:
            report = inspect_upload('TBD6_ReadOnly.elf', digest)
            self.assertTrue(report.verified)
            self.assertIn('PID 42', report.process)
            self.assertNotIn('python3', mock_ssh.call_args.args[0])
            mock_sem.assert_not_called()
        with patch.object(station_diagnostics, 'ssh',
                          return_value=SimpleNamespace(returncode=0, stdout=f'FILE {digest}\n', stderr='')), \
                patch.object(station_diagnostics, 'read_semaphores', return_value=(0, 256)) as mock_sem:
            report = inspect_upload('TBD6_ReadOnly.elf', digest)
            self.assertFalse(report.verified)
            self.assertIn('sem_2=256', report.issue)
            mock_sem.assert_called_once()
        with tempfile.TemporaryDirectory() as tmpdir:
            ctrl_dir = Path(tmpdir)
            stale_sock = ctrl_dir / f'ssh-{station_diagnostics.REMOTE}-22'
            stale_sock.write_text('stale')
            results = [
                SimpleNamespace(returncode=255, stdout='', stderr='Control socket broken'),
                SimpleNamespace(returncode=0, stdout='ok\n', stderr=''),
            ]
            with patch.object(station_diagnostics, 'CONTROL_DIR', ctrl_dir), \
                    patch.object(station_diagnostics, 'CONTROL_PATH', str(ctrl_dir / 'ssh-%h-%p')), \
                    patch.object(station_diagnostics.subprocess, 'run', side_effect=results) as mock_run:
                res = station_diagnostics.ssh('true', timeout=2)
                self.assertEqual(res.returncode, 0)
                self.assertFalse(stale_sock.exists())
                self.assertEqual(mock_run.call_count, 2)

    def test_log_window_scroll_clear_and_realtime_follow(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        monitor.timer.stop()
        monitor.set_log_level(INFO)
        monitor.show_log_window()
        monitor.log_window.resize(640, 400)
        self.app.processEvents()
        self.assertIs(monitor.log_view, monitor.log)
        self.assertIs(monitor.log_view.document(), monitor.log.document())
        self.assertTrue(monitor.log_auto_scroll_box.isChecked())
        for i in range(80):
            monitor.append(f'日志行 {i:02d}', INFO)
        self.app.processEvents()
        bar = monitor.log.verticalScrollBar()
        self.assertGreater(bar.maximum(), 0)
        self.assertEqual(bar.value(), bar.maximum())
        self.assertIn('日志行 79', monitor.log.toPlainText())
        bar.setValue(0)
        self.app.processEvents()
        self.assertFalse(monitor.log_follow_tail)
        self.assertFalse(monitor.log_auto_scroll_box.isChecked())
        monitor.append('日志行 80', INFO)
        self.app.processEvents()
        self.assertEqual(bar.value(), 0)
        monitor.log_bottom_button.click()
        self.app.processEvents()
        self.assertTrue(monitor.log_follow_tail)
        self.assertTrue(monitor.log_auto_scroll_box.isChecked())
        self.assertEqual(bar.value(), bar.maximum())
        monitor.clear_log_button.click()
        self.app.processEvents()
        self.assertEqual(monitor.log.toPlainText(), '')
        self.assertTrue(monitor.log_follow_tail)
        self.assertTrue(monitor.log_auto_scroll_box.isChecked())
        monitor.log_window.close()

    def test_upload_step_timing_logs_cover_all_stages(self):
        import socket
        import threading
        import station_io
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        port = server.getsockname()[1]
        received = bytearray()
        def accept_one():
            conn, _ = server.accept()
            with conn:
                while True:
                    chunk = conn.recv(4096)
                    if not chunk:
                        break
                    received.extend(chunk)
        srv_thread = threading.Thread(target=accept_one, daemon=True)
        srv_thread.start()
        real_connect = socket.create_connection
        timings = {}
        try:
            with tempfile.TemporaryDirectory() as tmpdir:
                tmp = Path(tmpdir)
                elf = tmp / 'TBD6_ReadOnly.elf'
                payload = bytearray(128)
                payload[:6] = b'\x7fELF\x02\x01'
                struct.pack_into('<HH', payload, 16, 2, 183)
                elf.write_bytes(payload)
                image = upload_image(elf)
                def fake_connect(addr, timeout, source_address=None):
                    return real_connect(('127.0.0.1', port), timeout)
                with patch.object(station_io, 'BASE', tmp), \
                        patch.object(station_io.socket, 'create_connection', side_effect=fake_connect):
                    station_io.upload(elf, image, timings=timings)
                srv_thread.join(timeout=2)
                self.assertEqual(bytes(received), image[0] + image[1])
                for key in ('connect_ms', 'header_ms', 'gap_ms', 'body_ms', 'send_total_ms'):
                    self.assertIn(key, timings)
                self.assertGreaterEqual(timings['gap_ms'], 45.0)
        finally:
            server.close()

        node = make_mock_node(0)
        now = 500.0
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
                patch('cspace_monitor.time.monotonic', side_effect=lambda: now):
            window = Window(node, 87, direct=True)
            self.addCleanup(window.close)
            monitor = window.monitor
            monitor.timer.stop()
            monitor.set_log_level(DEBUG)
            monitor.expected_firmware = ('TBD6_ReadOnly.elf', image[2])
            monitor.source = 'TCP 只读'
            monitor.on_file_sent('TBD6_ReadOnly.elf', timings['send_total_ms'] / 1000, timings)
            now += 0.25
            monitor.apply_diagnostic(
                monitor.diagnostic_epoch,
                StartupReport('TBD6_ReadOnly.elf · SHA-256 一致', '未发现该 ELF 进程', '未取得启动退出信息', False),
                elapsed_ms=195.0,
            )
            now += 0.1
            monitor.on_tcp_connected()
            now += 0.25
            monitor.apply_diagnostic(
                monitor.diagnostic_epoch,
                StartupReport('TBD6_ReadOnly.elf · SHA-256 一致', '运行中，PID 99', '', True),
                elapsed_ms=210.0,
            )
            now += 0.05
            monitor.last = now
            monitor.last_draw = 0.
            monitor.poll()
            text = monitor.log.toPlainText()
            self.assertIn('步骤3 TCP发送完成', text)
            self.assertIn('防粘包间隔', text)
            self.assertIn('步骤4 SSH核验 #1 耗时 195.0 ms · 未就绪', text)
            self.assertIn('步骤4 SSH核验 #2 耗时 210.0 ms · 通过', text)
            self.assertIn('步骤5 TCP旁路连上', text)
            self.assertIn('步骤5 首帧有效反馈到达', text)
            self.assertIn('全流程就绪 · 端到端', text)
            self.assertIsNone(monitor.upload_trace)

    def test_fixed_page_gripper_buttons_call_ros_services(self):
        window, _, _ = self._make_window()
        monitor = window.monitor
        buttons = {b.text(): b for b in monitor.stack.widget(0).findChildren(W.QPushButton)}
        for label in ('左爪开', '左爪闭', '右爪开', '右爪闭'):
            self.assertIn(label, buttons)
        monitor.source = 'ROS'
        monitor.last = monitor.last_ros = time.monotonic()
        monitor.raw = [0] * 56
        monitor.expected_firmware = None
        monitor.telemetry = SimpleNamespace(csp=1, valid=1, mode=2, settled=1, fault=0, status=(0x27,) * 12)
        monitor.gripper_left.service_is_ready.return_value = True
        monitor.gripper_right.service_is_ready.return_value = True
        for label, client, expected in (
            ('左爪开', monitor.gripper_left, True),
            ('左爪闭', monitor.gripper_left, False),
            ('右爪开', monitor.gripper_right, True),
            ('右爪闭', monitor.gripper_right, False),
        ):
            client.call_async.reset_mock()
            done = Future()
            done.set_result(SimpleNamespace(success=True, message='ok'))
            client.call_async.return_value = done
            buttons[label].click()
            client.call_async.assert_called_once()
            self.assertEqual(client.call_async.call_args.args[0].data, expected)
        monitor.gripper_left.service_is_ready.return_value = False
        monitor.gripper_left.call_async.reset_mock()
        buttons['左爪开'].click()
        monitor.gripper_left.call_async.assert_not_called()
        self.assertIn('ROS 服务不可用', monitor.log.toPlainText())

    def test_vendor_bytes(self):
        packet = frame(640, [1, 1])
        self.assertEqual(struct.unpack('<14I', packet), (640, 1, 1, *([0] * 10), 642))
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'firmware.elf'
            image = bytearray(64)
            image[:6] = b'\x7fELF\x02\x01'
            struct.pack_into('<HH', image, 16, 2, 183)
            p.write_bytes(image)
            header, data, digest = upload_image(p)
            name = p.name.encode('utf-16-be')
            self.assertEqual(header, struct.pack('>QQI', 20 + len(name) + len(image), 4 + len(name), len(name)) + name)
            self.assertEqual(digest, hashlib.sha256(data).hexdigest())
            blocked = p.with_name('TBD6_Costom.elf')
            blocked.write_bytes(image)
            with self.assertRaises(ValueError):
                upload_image(blocked)


if __name__ == '__main__':
    unittest.main()

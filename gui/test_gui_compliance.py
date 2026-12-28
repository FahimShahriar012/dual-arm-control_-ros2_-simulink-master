"""离线 GUI 柔顺控制与协议对齐测试。"""
import copy
import inspect
import os
import tempfile
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5 import QtWidgets as W

import cspace_protocol as cp
from cspace_protocol import (CO_BOTH, CO_CONFIG, CO_CONTACT, CO_IMPACT,
                             CO_LEGACY_CONTACT, FRAME, NAMES, Op, PT_ALL,
                             PT_EXIT, PT_LEFT, PT_RIGHT, STATE, Plan)
from teach_gui import Window


def make_mock_node():
    node = Mock()
    node.clock_rx = 0.0
    node.snapshot.return_value = (0.0, {})
    node.count_publishers.return_value = 1
    node.create_client.side_effect = lambda *args, **kwargs: Mock()
    return node


def make_ros_frame(sid=10, *, mode=2, fault=0, settled=1, version=0, tick=0, q=None, v=None):
    q_arr = np.zeros(12) if q is None else np.asarray(q, dtype=float)
    v_arr = np.zeros(12) if v is None else np.asarray(v, dtype=float)
    return FRAME.pack(
        STATE, sid, 1, 0, mode, fault, 1, tick, 10, 3, 1, 1, 100, settled, 0, version,
        *q_arr.tolist(), *v_arr.tolist(), *([0.0] * 24), *([0x27] * 12),
    )


class TestGuiCompliance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])

    def _make_window(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        node = make_mock_node()
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
                patch('teach_gui.DEFAULT_DIR', Path(tmp.name)):
            window = Window(node, 87, direct=True)
        self.addCleanup(window.close)
        mon = window.monitor
        mon.timer.stop()
        mon.expected_firmware = None
        mon.follow = Mock()
        mon.compliant_follow = Mock()
        mon.follow.server_is_ready.return_value = True
        mon.compliant_follow.server_is_ready.return_value = True
        mon.drag.service_is_ready.return_value = True
        mon.drag_add_other.service_is_ready.return_value = True
        mon.compliance_unloaded.service_is_ready.return_value = True
        mon.compliance_join_pt.service_is_ready.return_value = True
        mon.power.service_is_ready.return_value = True
        return window, mon

    def test_protocol_constants_and_bounded_retime(self):
        self.assertEqual(int(Op.PT_EXIT), 19)
        self.assertEqual(PT_EXIT, 19)
        self.assertEqual(int(Op.CO_CONFIG), 20)
        self.assertEqual(CO_CONFIG, 20)
        self.assertEqual(CO_CONTACT, 0xc10f)
        self.assertEqual(CO_BOTH, 0xc104)
        self.assertEqual(CO_IMPACT, 0xc110)
        self.assertEqual(CO_LEGACY_CONTACT, 0xc00f)

        # Extreme jump in 10 ms cannot be retimed within 12 steps / 8x scale.
        stamps = np.array([0, 10_000_000], dtype=np.int64)
        degrees = np.zeros((2, 12))
        degrees[1, 0] = 100.0
        with self.assertRaisesRegex(ValueError, '上限'):
            Plan.retime(stamps, degrees)

        # Moderate speed trajectory succeeds and preserves strict monotonicity.
        stamps_ok = np.array([0, 100_000_000, 200_000_000], dtype=np.int64)
        deg_ok = np.zeros((3, 12))
        deg_ok[1, 0] = 2.0
        deg_ok[2, 0] = 4.0
        times_out, plan = Plan.retime(stamps_ok, deg_ok)
        self.assertTrue(np.all(np.diff(times_out) > 0))
        self.assertGreaterEqual(plan.count, 5)

        # Huge base timestamp preserves monotonicity after float scaling.
        base = 1_700_000_000_000_000_000
        times_big, _ = Plan.retime(stamps_ok + base, deg_ok)
        self.assertEqual(times_big[0], base)
        self.assertTrue(np.all(np.diff(times_big) > 0))

    def test_default_compliant_signatures(self):
        window, mon = self._make_window()
        self.assertTrue(inspect.signature(mon.send_goal).parameters['compliant'].default)
        self.assertTrue(inspect.signature(mon.send_trajectory_slice).parameters['compliant'].default)
        self.assertTrue(inspect.signature(window.monitor.send_goal).parameters['compliant'].default)

    def test_ui_buttons_and_record_check_policy(self):
        with patch.object(Window, 'start_collision_reteach') as reteach:
            window, mon = self._make_window()
            # 轨迹修正 button removed from CSPACE direct tab
            cspace_buttons = [b.text() for b in mon.findChildren(W.QPushButton)]
            self.assertNotIn('轨迹修正', cspace_buttons)

            # 顺序执行录制 matches Expanding × Fixed button policy without 124-148px cap
            sp = window.record_check.sizePolicy()
            btn_sp = window.execute_states_button.sizePolicy()
            self.assertEqual(sp.horizontalPolicy(), W.QSizePolicy.Expanding)
            self.assertEqual(sp.verticalPolicy(), W.QSizePolicy.Fixed)
            self.assertEqual(sp.horizontalPolicy(), btn_sp.horizontalPolicy())
            self.assertEqual(sp.verticalPolicy(), btn_sp.verticalPolicy())
            self.assertGreater(window.record_check.maximumWidth(), 148)

            # 碰撞后重教 exists on both teach_gui and teach_dialog and calls the same host method
            self.assertEqual(window.repair_button.text(), '碰撞后重教')
            mon.open_teach_dialog()
            dlg = mon.teach_dialog
            self.assertEqual(dlg.reteach_button.text(), '碰撞后重教')
            window.repair_button.click()
            dlg.reteach_button.click()
            self.assertEqual(reteach.call_count, 2)

    def test_pt_mask_and_add_other_arm(self):
        window, mon = self._make_window()
        self.assertEqual(mon.is_pt_mask(), (0, ''))
        mon.from_ros(make_ros_frame(version=(13 << 28) | (PT_LEFT << 8)), time.monotonic())
        self.assertEqual(mon.is_pt_mask(), (PT_LEFT, '左臂 PT'))
        mon.from_ros(make_ros_frame(version=(13 << 28) | (PT_RIGHT << 8)), time.monotonic())
        self.assertEqual(mon.is_pt_mask(), (PT_RIGHT, '右臂 PT'))
        mon.from_ros(make_ros_frame(version=(13 << 28) | (PT_ALL << 8)), time.monotonic())
        self.assertEqual(mon.is_pt_mask(), (PT_ALL, '双臂 PT'))

        # TeachDialog and TeachGui display per-arm PT status & one-click button
        mon.open_teach_dialog()
        dlg = mon.teach_dialog
        mon.from_ros(make_ros_frame(version=(13 << 28) | (PT_LEFT << 8)), time.monotonic())
        window.switch_source('real')
        window.tick()
        dlg.refresh_state()
        self.assertIn('左臂 PT', window.pt_status_label.text())
        self.assertFalse(window.expand_pt_button.isHidden())
        self.assertIn('左臂 PT', dlg.pt_status_label.text())
        self.assertFalse(dlg.expand_pt_button.isHidden())

        fut = Future()
        mon.drag_add_other.call_async.return_value = fut
        dlg.expand_pt_button.click()
        mon.drag_add_other.call_async.assert_called_once()
        fut.set_result(SimpleNamespace(success=True, message='双臂已进入 PT'))
        self.assertIn('双臂已进入 PT', dlg.detail.text())

        mon.from_ros(make_ros_frame(version=(13 << 28) | (PT_ALL << 8)), time.monotonic())
        window.tick()
        dlg.refresh_state()
        self.assertIn('双臂 PT', window.pt_status_label.text())
        self.assertTrue(window.expand_pt_button.isHidden())
        self.assertTrue(dlg.expand_pt_button.isHidden())

    def test_contact_versions_mark_yellow_and_red(self):
        window, mon = self._make_window()
        window.switch_source('real')
        zero_q = {j: 0.0 for j in NAMES}
        samples = [
            {'t_ns': 0, 'q': dict(zero_q)},
            {'t_ns': 500_000_000, 'q': {**zero_q, NAMES[0]: np.deg2rad(5.0)}},
            {'t_ns': 1_000_000_000, 'q': {**zero_q, NAMES[0]: np.deg2rad(10.0)}},
        ]
        nodes = [
            {'name': 'P0', 'sample': 0},
            {'name': 'P1', 'sample': 1},
            {'name': 'P2', 'sample': 2},
        ]

        for version, expected_text in (
            ((CO_CONTACT << 16) | 3, '左臂 left_j3'),
            ((CO_CONTACT << 16) | 9, '右臂 right_j3'),
            ((CO_BOTH << 16) | 1, '双臂'),
            ((CO_LEGACY_CONTACT << 16) | 2, '左臂 left_j2'),
        ):
            window.entry['samples'] = copy.deepcopy(samples)
            window.entry['nodes'] = copy.deepcopy(nodes)
            window.collision_state = None
            window._last_contact_event = None
            window.refresh()
            mon.from_ros(make_ros_frame(mode=4, settled=0, version=version, tick=5, q=np.zeros(12)), time.monotonic())
            window.tick()
            self.assertIsNotNone(window.collision_state, f'Failed for version 0x{version:08x}')
            self.assertIn(expected_text, window.collision_state['contact_info'])
            self.assertEqual(window.collision_state['anchor_node_idx'], 0)
            self.assertEqual(len(window.collision_state['blocked_nodes']), 2)
            # Yellow anchor text/color & red blocked preview item/color exist in list
            self.assertIn('碰撞前正常点', window.target_list.item(0).text())
            self.assertEqual(window.target_list.item(0).background().color().name(), '#fef7e0')
            self.assertIn('受阻', window.target_list.item(1).text())
            self.assertEqual(window.target_list.item(1).background().color().name(), '#fce8e6')

    def test_ensure_position_mode_non_power_off_and_legacy_fault17(self):
        window, mon = self._make_window()
        # Case 1: non-power-off PT_EXIT=19 straight PT -> HOLD
        mon.from_ros(make_ros_frame(mode=2, settled=0, version=(13 << 28) | (PT_LEFT << 8)), time.monotonic())
        drag_fut = Future()
        mon.drag.call_async.return_value = drag_fut
        ready, fail = Mock(), Mock()
        mon.ensure_position_mode(ready, fail)
        drag_fut.set_result(SimpleNamespace(success=True, message='PT_EXIT ok'))
        mon.from_ros(make_ros_frame(mode=2, settled=1, version=0), time.monotonic())
        mon._tick_mode_switch()
        ready.assert_called_once()
        fail.assert_not_called()
        mon.power.call_async.assert_not_called()

        # Case 2: legacy ELF trips FAULT 17 -> OFF -> IDLE -> ARM -> HOLD
        mon.drag.call_async.reset_mock()
        mon.power.call_async.reset_mock()
        mon.from_ros(make_ros_frame(mode=2, settled=0, version=(13 << 28) | (PT_ALL << 8)), time.monotonic())
        drag_fut2 = Future()
        off_fut = Future()
        arm_fut = Future()
        mon.drag.call_async.return_value = drag_fut2
        mon.power.call_async.side_effect = [off_fut, arm_fut]
        ready2, fail2 = Mock(), Mock()
        mon.ensure_position_mode(ready2, fail2)
        drag_fut2.set_result(SimpleNamespace(success=True, message='legacy off'))
        mon._tick_mode_switch()
        mon.from_ros(make_ros_frame(mode=6, fault=17, settled=1, version=0), time.monotonic())
        mon._tick_mode_switch()
        self.assertEqual(mon.power.call_async.call_count, 1)
        self.assertFalse(mon.power.call_async.call_args.args[0].data)
        off_fut.set_result(SimpleNamespace(success=True, message='off'))
        mon._tick_mode_switch()
        mon.from_ros(make_ros_frame(mode=0, fault=0, settled=1, version=0), time.monotonic())
        mon._mode_switch['retry_at'] = 0.0
        mon._tick_mode_switch()
        self.assertEqual(mon.power.call_async.call_count, 2)
        self.assertTrue(mon.power.call_async.call_args.args[0].data)
        arm_fut.set_result(SimpleNamespace(success=True, message='armed'))
        mon._tick_mode_switch()
        mon.from_ros(make_ros_frame(mode=2, fault=0, settled=1, version=0), time.monotonic())
        mon._tick_mode_switch()
        ready2.assert_called_once()
        fail2.assert_not_called()

    def test_ensure_pt_mode_contact_codes_and_single_arm_pt(self):
        window, mon = self._make_window()
        for ver_hi in (CO_CONTACT, CO_BOTH, CO_LEGACY_CONTACT):
            mon._abort_mode_switch()
            mon.compliance_unloaded.call_async.reset_mock()
            ufut = Future()
            mon.compliance_unloaded.call_async.return_value = ufut
            mon.from_ros(make_ros_frame(mode=4, settled=0, version=(ver_hi << 16) | 2), time.monotonic())
            ready, fail = Mock(), Mock()
            mon.ensure_pt_mode(ready, fail)
            mon.compliance_unloaded.call_async.assert_called_once()
            fail.assert_not_called()
            ufut.set_result(SimpleNamespace(success=True, message='ok'))
            mon._tick_mode_switch()
            # Simulate auto dual-arm PT takeover
            mon.from_ros(make_ros_frame(mode=2, settled=0, version=(13 << 28) | (PT_ALL << 8)), time.monotonic())
            mon._tick_mode_switch()
            mon._tick_mode_switch()
            ready.assert_called_once()

        # Single-arm PT active expands via /cspace/drag_add_other
        mon.drag_add_other.call_async.reset_mock()
        jfut = Future()
        mon.drag_add_other.call_async.return_value = jfut
        mon.from_ros(make_ros_frame(mode=2, settled=0, version=(13 << 28) | (PT_LEFT << 8)), time.monotonic())
        ready3, fail3 = Mock(), Mock()
        mon.ensure_pt_mode(ready3, fail3)
        mon.drag_add_other.call_async.assert_called_once()
        jfut.set_result(SimpleNamespace(success=True, message='joined'))
        mon.from_ros(make_ros_frame(mode=2, settled=0, version=(13 << 28) | (PT_ALL << 8)), time.monotonic())
        mon._tick_mode_switch()
        ready3.assert_called_once()
        fail3.assert_not_called()

    def test_run_target_uses_compliant_true(self):
        window, mon = self._make_window()
        window.switch_source('real')
        zero_q = {j: 0.0 for j in NAMES}
        samples = [
            {'t_ns': 0, 'q': dict(zero_q)},
            {'t_ns': 1_000_000_000, 'q': {**zero_q, NAMES[0]: np.deg2rad(3.0)}},
        ]
        window.entry['samples'] = samples
        window.entry['nodes'] = [{'name': 'A', 'sample': 0}, {'name': 'B', 'sample': 1}]
        window.refresh()
        window.target_list.setCurrentRow(1)
        mon.from_ros(make_ros_frame(mode=2, settled=1, version=0, q=np.zeros(12)), time.monotonic())
        with patch.object(mon, 'send_trajectory_slice') as send_slice:
            window.run_target()
            send_slice.assert_called_once()
            self.assertTrue(send_slice.call_args.kwargs['compliant'])

        # Pose-only target uses send_goal(compliant=True)
        window.entry['states'] = [{'name': 'Pose', 'q': dict(zero_q)}]
        window.entry['nodes'] = [{'name': 'Pose', 'sample': None, 'state': 0}]
        window.entry['samples'] = []
        window.refresh()
        window.target_list.setCurrentRow(0)
        with patch.object(mon, 'send_goal') as send_goal:
            window.run_target()
            send_goal.assert_called_once()
            self.assertTrue(send_goal.call_args.kwargs['compliant'])


if __name__ == '__main__':
    unittest.main()

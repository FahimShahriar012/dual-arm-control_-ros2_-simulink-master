"""Offline checks of manual teaching, playback isolation and edit provenance."""
import copy
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PyQt5 import QtWidgets as W

from cspace_protocol import NAMES
from gui_config import FEEDBACK_TIMEOUT_LABEL
from teach_gui import Window
from teach_session import TeachNode, ZERO, read_session
from teaching_files import draft, review_only
from trajectory_edit import Cut, bridge, snapshot, splice, render
from test_real_teach import make_mock_node, packet


def trajectory():
    data = draft('real')
    data['samples'] = [dict(q={**ZERO, "right_j2": math.radians(i)}, t_ns=i*100_000_000)
                       for i in range(9)]
    data['nodes'] = [dict(name=key, sample=k, dwell_s=k/4) for key, k in zip("ABC", (0, 4, 8))]
    return data


class EditTest(unittest.TestCase):
    def test_retime_preserves_endpoints_and_dwell(self):
        original = trajectory()
        raw = snapshot(original)
        view = render(raw, [Cut(1, 6)])
        self.assertEqual(original, trajectory())
        self.assertEqual(view['samples'][:2], raw['samples'][:2])
        self.assertEqual([n['name'] for n in view['nodes']], ['A', '衔接起点 1', '衔接终点 1', 'C'])
        self.assertEqual(view['nodes'][1]['sample'], 1)
        self.assertEqual(view['nodes'][2]['sample'], len(view['samples'])-3)
        self.assertEqual(view['nodes'][-1]['dwell_s'], 2)
        self.assertEqual(view['nodes'][-1]['sample'], len(view['samples'])-1)
        self.assertEqual(view['samples'][-3]['q'], raw['samples'][6]['q'])
        self.assertTrue(review_only(view))
        for a, b in zip(view['samples'], view['samples'][1:]):
            self.assertLess(a['t_ns'], b['t_ns'])
            self.assertLessEqual(b['t_ns']-a['t_ns'], 100_000_000)

    def test_reject_invalid_links(self):
        raw = snapshot(trajectory())
        for a,b in [(1, 1), (-1, 3), (1, 12), (5, 2)]:
            with self.assertRaises(ValueError):
                splice(raw, Cut(a, b))
        with self.assertRaises(ValueError):
            bridge({'q':ZERO}, {'q':dict(ZERO, right_j3=math.pi)})
        with self.assertRaises(ValueError):
            bridge({'q':ZERO}, {'q':dict(ZERO, left_finger_2_slide=0.)})

    def test_plan_service_only_and_reject_collision(self):
        node = SimpleNamespace(plan_only=Mock(), wait=Mock(), state_valid=Mock(return_value=(True, "")))
        goal = dict(ZERO, right_j2=.02)
        points = [SimpleNamespace(positions=[q[j] for j in reversed(NAMES)]) for q in (ZERO, goal)]
        traj = SimpleNamespace(points=points, joint_names=NAMES[::-1])
        node.wait.return_value.motion_plan_response.error_code.val = 1
        node.wait.return_value.motion_plan_response.trajectory.joint_trajectory = traj
        via = TeachNode.plan_teaching_link(node, ZERO, goal, threading.Event())
        self.assertEqual(via[-1][7], .02)
        self.assertGreater(node.state_valid.call_count, 2)
        node.state_valid.return_value = False, "handwheel"
        with self.assertRaisesRegex(ValueError, "handwheel"):
            TeachNode.plan_teaching_link(node, ZERO, goal, threading.Event())


class ManualTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        names = patch("teach_gui.DEFAULT_DIR", self.root)
        names.start()
        self.addCleanup(names.stop)
        self.node = make_mock_node()
        self.node.publish_transfer_pose = Mock()
        with patch('cspace_monitor.ActionClient'), patch('cspace_monitor.N.QTcpSocket'), \
             patch.object(Window, '_sys_loop'):
            self.w = Window(self.node, 87, direct=True)
        self.w.monitor.timer.stop()
        self.m = self.w.manual
        self.w.switch_source('real')
        self.addCleanup(self.tear_window)
        self.serial = 0

    def tear_window(self):
        self.m.pause()
        self.m.work = None
        self.w.point_trace = None
        self.w.dirty = False
        self.w.close()

    def feed(self, v, q=0, step=25):
        self.serial += step
        self.w.monitor.from_ros(packet(self.serial, np.full(12, q), speed=v), time.monotonic())

    def mark(self, label):
        with patch.object(self.w, 'name', return_value=label), \
             patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            self.w.capture_selected_pose()

    def start(self):
        self.feed(0)
        self.mark("A")
        self.feed(1., .02)
        self.feed(1., .04)
        self.feed(0., .04)
        self.mark("B")

    def test_preview_after_point_and_inside_tail_no_commands(self):
        self.start()
        self.feed(1., .06)
        self.m.enter()
        t = self.w.point_trace
        self.assertEqual((self.m.lo, self.m.hi), (0,4))
        self.m.select(1)
        self.assertEqual((self.m.lo, self.m.hi), (3,4))
        self.m.back.click()
        self.assertEqual((self.m.lo, self.m.hi), (0,3))
        self.m.toggle_play()
        self.m.start_ns -= 2_000_000_000
        self.m.advance()
        self.assertEqual(self.m.index, 3)
        self.feed(1., .08)
        self.feed(0., .08)
        self.assertEqual(len(t.tail), 1)
        self.assertEqual(len(t.buffer), 2)
        self.assertEqual(len(self.m.rows), 5)
        with self.assertRaises(RuntimeError):
            self.w.finish_points()
        self.m.leave(True)
        self.assertEqual(len(t.tail), 3)
        self.mark("C")
        self.assertEqual(len(self.w.entry['samples']), 7)
        self.node.publish_transfer_pose.assert_not_called()
        self.w.monitor.follow.send_goal_async.assert_not_called()

    def test_pending_break_repaired_and_export_isolated(self):
        self.start()
        self.m.enter()
        self.feed(-1., .02)
        with self.assertRaisesRegex(ValueError, '停稳'):
            self.m.leave(False)
        self.feed(0., .02)
        self.m.leave(False)
        self.mark("C")
        self.assertEqual(self.w.entry['capture']['breaks'], [4])
        self.assertTrue(review_only(self.w.entry))
        self.m.enter()
        self.assertTrue(self.m.blocked)
        self.assertFalse(self.m.play.isEnabled())
        self.m.tag(0)
        self.m.slider.setValue(4)
        self.m.tag(1)
        self.generate()
        self.assertFalse(self.m.breaks)
        self.m.undo()
        self.assertEqual(self.m.breaks, {4})
        self.m.tag_range()
        self.generate()
        self.m.leave(True)
        self.feed(1., .03)
        self.feed(0., .03)
        self.mark("D")
        with patch.object(self.w, 'name', return_value='手轮'):
            self.w.finish_points()
        raw = self.root/'real'/'手轮.json'
        edited = self.root/'real'/'手轮-剪辑.json'
        self.assertEqual(len(read_session(raw)['samples']), 7)
        data = read_session(edited)
        self.assertEqual(data['nodes'][-1]['name'], 'D')
        self.assertEqual(data['capture']['breaks'], [])
        self.assertTrue(review_only(data))
        self.assertEqual(data['capture']['edited_from'], raw.name)
        self.w.load_session(edited, manual=True)
        self.w.monitor.open_teach_dialog()
        d = self.w.monitor.teach_dialog
        self.assertFalse(d.start_initial_button.isEnabled())
        with self.assertRaises(ValueError):
            d._require_traj()
        with self.assertRaises(RuntimeError):
            self.w.monitor.send_trajectory_slice(data['samples'],0,1,.25,"test")
        self.w.monitor.follow.send_goal_async.assert_not_called()
        self.node.publish_transfer_pose.assert_not_called()

    def generate(self):
        with patch("manual_tab.threading.Thread") as worker:
            worker.side_effect = lambda target, daemon: SimpleNamespace(start=target)
            self.m.apply_cut()
        self.assertIsNone(self.m.planning)
        self.assertTrue(self.m.bar.isHidden())

    def test_open_edit_save_undo_and_close(self):
        self.w.entry = trajectory()
        self.w.refresh()
        old = copy.deepcopy(self.w.entry)
        self.w.manual_button.click()
        self.assertTrue(self.m.previewing)
        self.assertTrue(self.m.bar.isHidden())
        self.m.slider.setValue(1)
        self.m.tag(0)
        self.m.slider.setValue(6)
        self.m.tag(1)
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.No):
            self.m.apply_cut()
        self.assertFalse(self.m.history)
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            self.generate()
        self.assertEqual(self.w.entry, old)
        self.m.undo()
        self.assertEqual(self.m.work['samples'], old['samples'])
        self.m.leave(True)
        self.assertFalse(self.m.previewing)

    def test_apply_live_updates_points_and_preserves_raw(self):
        self.start()
        self.m.enter()
        self.m.slider.setValue(1)
        self.m.tag(0)
        self.m.slider.setValue(3)
        self.m.tag(1)
        self.generate()
        self.m.accept()
        self.assertEqual(self.w.target_list.count(), 3)
        self.assertEqual([n['name'] for n in self.w.entry['nodes']], ['A', '衔接起点 1', 'B'])
        self.assertEqual([n['name'] for n in self.w.point_trace.original['nodes']], ['A', 'B'])
        self.assertEqual(len(self.w.point_trace.original['samples']), 4)
        self.assertTrue(review_only(self.w.entry))

    def test_feedback_loss_does_not_stitch(self):
        self.start()
        self.m.enter()
        self.feed(1., .06)
        self.feed(0., .08, 600)
        self.assertIn(FEEDBACK_TIMEOUT_LABEL, self.w.point_trace.error)
        self.m.leave(True)
        self.assertFalse(self.w.point_trace.tail)
        self.assertEqual(len(self.w.entry['samples']), 4)

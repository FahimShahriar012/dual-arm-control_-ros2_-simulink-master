"""离屏验证分段示教、延时和取消。ROS 动作客户端、网络均为模拟对象。"""
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PyQt5 import QtWidgets as W

from cspace_protocol import Feedback, NAMES, Plan
from gui_config import FEEDBACK_TIMEOUT_LABEL
from point_trace import PointTrace
from smooth_trajectory import smooth_waypoint_session
from teach_gui import ARRIVED_GREEN, Window
from teach_session import ZERO, read_session
from teaching_files import ORIGINAL, review_only, session_path
from test_real_teach import make_mock_node, packet
from waypoint_timing import delay, legs, slice_rows


class TimingTest(unittest.TestCase):
    def test_limits_and_directions(self):
        nodes = [dict(sample=i, dwell_s=i+1) for i in range(3)]
        self.assertEqual(legs(nodes, 0, 2), [(0, 1, 1.), (1, 2, 2.)])
        self.assertEqual(legs(nodes, 2, 0), [(2, 1, 3.), (1, 0, 2.)])
        self.assertEqual(legs([], 2, 0), [(2, 0, 0.)])
        rows = [dict(t_ns=i) for i in (0, 19, 47)]
        self.assertEqual(slice_rows(rows, 2, 0), [dict(t_ns=i) for i in (0, 28, 47)])
        for bad in (-1., float("nan"), float("inf"), True, "1"):
            with self.assertRaises(ValueError):
                delay(dict(dwell_s=bad))

    def test_legacy_speed_only_and_gap(self):
        now = time.monotonic_ns()
        trace = PointTrace("legacy_udp", now)
        q = dict.fromkeys(NAMES, .5)
        def feed(i, speed):
            v = dict.fromkeys(NAMES, 0.)
            v["right_j6"] = math.radians(speed)
            trace.udp(now + i * 20_000_000, (q, v, {}))
        feed(1, .19)
        self.assertFalse(trace.tail)
        feed(2, -.21)
        self.assertTrue(trace.moving)
        feed(3, 0.)
        self.assertFalse(trace.moving)
        self.assertEqual(len(trace.tail), 2)
        feed(60, 1.)
        self.assertFalse(trace.tail)
        with self.assertRaisesRegex(ValueError, FEEDBACK_TIMEOUT_LABEL):
            trace.check()

    def test_source_and_clock(self):
        for frame, reason in ((packet(101, sid=321), '控制会话已变更'),
                              (packet(99), '时间戳倒退 2.0 ms'),
                              (packet(101, valid=0), '有效位=0，CSP 位=1，故障码=0')):
            with self.subTest(reason=reason):
                t = PointTrace(123, 100 * 2_000_000)
                t.ros(Feedback.decode(frame), time.monotonic())
                with self.assertRaisesRegex(ValueError, reason):
                    t.check()


class GuiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        path = patch('teach_gui.DEFAULT_DIR', self.root)
        path.start()
        self.addCleanup(path.stop)
        with patch("cspace_monitor.ActionClient"), patch("cspace_monitor.N.QTcpSocket"), \
                patch.object(Window, "_sys_loop"):
            self.w = Window(make_mock_node(), 87, direct=True)
        self.addCleanup(self.w.close)
        self.addCleanup(setattr, self.w, "dirty", False)
        self.addCleanup(setattr, self.w, "point_trace", None)
        self.mon = self.w.monitor
        self.mon.timer.stop()
        self.mon.expected_firmware = None
        self.mon.follow.server_is_ready.return_value = True

    def feed(self, serial, speed=0., deg=0.):
        self.mon.from_ros(packet(serial, np.full(12, deg), speed=speed, version=0, settled=1), time.monotonic())

    def test_interrupt_shows_first_reason_and_writes_it_once(self):
        w = self.w
        w.switch_source('real')
        self.feed(10)
        with patch.object(w, 'name', return_value='A'), \
                patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            w.capture_real()
        self.feed(20, .5, .03)
        self.assertTrue(w.point_trace.tail)

        logfile = self.root / 'gui-ops.log'
        with patch('oplog.LOG_PATH', logfile):
            self.feed(120)
            self.feed(130)
            w.tick()
            with self.assertRaisesRegex(ValueError, '帧间隔 200.0 ms'):
                w.manual.enter()

        self.assertFalse(w.pose_button.isEnabled())
        self.assertFalse(w.pose_notice.isHidden())
        self.assertIn('帧间隔 200.0 ms', w.pose_notice.text())
        self.assertEqual(w.target_list.count(), 1)
        events = logfile.read_text().splitlines()
        interruptions = [event for event in events if '人工示教中断：' in event]
        self.assertEqual(len(interruptions), 1)
        self.assertIn(w.point_trace.error, interruptions[0])

        with patch.object(w, 'name', return_value='保留起点'):
            w.finish_points()
        w.tick()
        self.assertTrue(w.pose_button.isEnabled())
        self.assertTrue(w.pose_notice.isHidden())

    def test_teach_idle_move_idle_resume_commit(self):
        w = self.w
        w.switch_source("real")
        def mark(name):
            with patch.object(w, "name", return_value=name), \
                    patch.object(W.QMessageBox, "question", return_value=W.QMessageBox.Yes):
                w.capture_real()
        self.feed(10)
        mark("A")
        for serial in range(20, 2030, 10):
            self.feed(serial, -.2, .03)
        self.assertEqual(w.point_trace.tail, [])
        with self.assertRaisesRegex(ValueError, '未检测到运动'):
            mark("静止")
        self.feed(2030, -.201, .03)
        self.assertTrue(w.point_trace.moving)
        self.feed(2040, 0, .025)
        for serial in range(2050, 4060, 10):
            self.feed(serial, .001, .025)
        self.feed(4060, 1., .04)
        self.feed(4070, 0., .05)
        mark("B")
        self.feed(4080, -.5, .04)
        self.feed(4090, 0., .03)
        mark("C")
        self.assertEqual([n['sample'] for n in w.entry['nodes']], [0, 4, 6])
        self.assertEqual([r['t_ns'] for r in w.entry['samples']], [i*20_000_000 for i in range(7)])
        self.assertIsNone(w.path)
        self.assertFalse(list(self.root.rglob('*.json')))
        with patch.object(W.QInputDialog, 'getDouble', return_value=(1.25, True)):
            w.set_delay(1)
        self.assertIn('1.25 s', w.target_list.item(1).text())
        self.feed(4100, 1., .05)
        self.feed(4110)
        with patch.object(w, 'name', return_value=''):
            w.finish_points()
        self.assertIsNotNone(w.point_trace)
        with patch.object(w, 'name', return_value='抓阀练习'), \
                patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            w.finish_points()
        self.assertEqual(w.path, self.root/'real'/'抓阀练习.json')
        self.assertEqual(session_path(w.session_dir, '抓阀练习').stem, '抓阀练习-2')
        saved = read_session(w.path)
        raw_path = self.root/'real'/'抓阀练习-原始.json'
        self.assertTrue(raw_path.is_file())
        raw = read_session(raw_path)
        self.assertEqual(len(raw['samples']), 7)
        self.assertEqual(raw['samples'][-1]['q']['right_j3'], math.radians(.03))
        self.assertEqual(saved['session_name'], '抓阀练习')
        self.assertTrue(saved['capture']['smoothed'])
        self.assertEqual(saved['capture']['smooth_period_ms'], 100)
        self.assertEqual(saved['capture']['raw_file'], raw_path.name)
        self.assertFalse(review_only(saved))
        self.assertEqual(saved['nodes'][1]['dwell_s'], 1.25)
        self.assertAlmostEqual(saved['samples'][0]['q']['right_j3'], 0.0, places=9)
        self.assertAlmostEqual(saved['samples'][saved['nodes'][1]['sample']]['q']['right_j3'],
                               math.radians(.05), places=9)
        self.assertAlmostEqual(saved['samples'][-1]['q']['right_j3'], math.radians(.03), places=9)
        self.assertTrue(all(b['t_ns'] - a['t_ns'] == 100_000_000
                            for a, b in zip(saved['samples'], saved['samples'][1:])))
        Plan.path([r['t_ns'] * 1e-9 for r in saved['samples']],
                  np.rad2deg([[r['q'][j] for j in NAMES] for r in saved['samples']]))
        for a, b, _ in legs(saved['nodes'], 0, len(saved['samples']) - 1):
            leg = slice_rows(saved['samples'], a, b)
            Plan.path([r['t_ns'] * 1e-9 for r in leg],
                      np.rad2deg([[r['q'][j] for j in NAMES] for r in leg]))
        self.mon.follow.send_goal_async.assert_not_called()

    def test_long_6ms_drag_downsamples_without_capacity_error(self):
        t = PointTrace(123, 0)
        base = time.monotonic()
        for k in range(1, 7001):
            f = Feedback.decode(packet(k * 3, np.full(12, k * 0.002), speed=1.0, version=0, settled=1))
            t.ros(f, base + k * 0.006)
        stop = Feedback.decode(packet(7001 * 3, np.full(12, 7001 * 0.002), speed=0.0, version=0, settled=1))
        t.ros(stop, base + 7001 * 0.006)
        t.check()
        self.assertEqual(t.error, '')
        self.assertFalse(t.moving)
        self.assertLess(len(t.tail), 1000)
        self.assertEqual(t.tail[0]['t_ns'], 6_000_000)
        self.assertEqual(t.tail[-1]['t_ns'], 7001 * 6_000_000)
        diffs = [b['t_ns'] - a['t_ns'] for a, b in zip(t.tail, t.tail[1:])]
        self.assertTrue(all(d == 54_000_000 for d in diffs[1:-1]))
        entry = dict(samples=[dict(t_ns=0, q=ZERO.copy())], nodes=[dict(name='A', sample=0)], capture={})
        t.commit(entry, dict(name='B', q=ZERO.copy()))
        self.assertEqual(len(entry['nodes']), 2)

    def test_autosmooth_fast_noisy_three_point_session(self):
        w = self.w
        w.switch_source('real')
        def mark(name):
            with patch.object(w, 'name', return_value=name), \
                    patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
                w.capture_real()
        self.feed(10, 0., 0.)
        mark('A')
        # Fast drag (~25 deg/s) with hand jitter from 0 to 15 deg
        serial = 10
        for i in range(1, 13):
            serial += 25  # 50 ms
            jitter = 0.25 if i % 2 else -0.25
            self.feed(serial, 25., min(15., i * 1.25 + jitter))
        serial += 25
        self.feed(serial, 0., 15.)
        mark('B')
        with patch.object(W.QInputDialog, 'getDouble', return_value=(0.75, True)):
            w.set_delay(1)
        # Fast return drag from 15 to 5 deg
        for i in range(1, 9):
            serial += 25
            jitter = 0.2 if i % 2 else -0.2
            self.feed(serial, -25., max(5., 15. - i * 1.25 + jitter))
        serial += 25
        self.feed(serial, 0., 5.)
        mark('C')
        with patch.object(w, 'name', return_value='三点快速示教'):
            w.finish_points()
        saved = read_session(w.path)
        raw = read_session(self.root / 'real' / '三点快速示教-原始.json')
        self.assertFalse(review_only(saved))
        self.assertTrue(saved['capture']['smoothed'])
        self.assertGreater(saved['capture']['smooth_time_scale'], 1.5)
        self.assertEqual(saved['nodes'][1]['dwell_s'], 0.75)
        self.assertAlmostEqual(saved['samples'][0]['q']['right_j3'], 0.0, places=9)
        self.assertAlmostEqual(saved['samples'][saved['nodes'][1]['sample']]['q']['right_j3'],
                               math.radians(15.), places=9)
        self.assertAlmostEqual(saved['samples'][-1]['q']['right_j3'], math.radians(5.), places=9)
        self.assertTrue(all(b['t_ns'] - a['t_ns'] == 100_000_000
                            for a, b in zip(saved['samples'], saved['samples'][1:])))
        self.assertGreater(len(saved['samples']), len(raw['samples']))
        Plan.path([r['t_ns'] * 1e-9 for r in saved['samples']],
                  np.rad2deg([[r['q'][j] for j in NAMES] for r in saved['samples']]))
        for a, b, _ in legs(saved['nodes'], 0, len(saved['samples']) - 1):
            leg = slice_rows(saved['samples'], a, b)
            Plan.path([r['t_ns'] * 1e-9 for r in leg],
                      np.rad2deg([[r['q'][j] for j in NAMES] for r in leg]))
        # Direct helper sanity: also preserves raw_file when passed explicitly
        direct = smooth_waypoint_session(raw, raw_name='x.json')
        self.assertEqual(direct['capture']['raw_file'], 'x.json')

    def test_interrupt_discard_and_resume_from_saved_point(self):
        w = self.w
        w.switch_source('real')
        def mark(name):
            with patch.object(w, 'name', return_value=name), \
                    patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
                w.capture_real()
        self.feed(10, 0., 0.)
        mark('A')
        self.feed(35, 2., 1.)
        self.feed(60, 0., 1.)
        mark('B')
        # Trigger gap interruption
        self.feed(85, 2., 2.)
        self.feed(200, 0., 2.)
        w.tick()
        self.assertFalse(w.discard_trace_button.isHidden())
        self.assertTrue(w.discard_trace_button.isEnabled())
        self.assertFalse(w.pose_button.isEnabled())

        w.discard_interrupted_trace()
        self.assertIsNone(w.point_trace)
        self.assertEqual([n['name'] for n in w.entry['nodes']], ['A', 'B'])
        self.assertTrue(w.discard_trace_button.isHidden())

        # Return to B and verify highlight + resume
        self.feed(225, 0., 1.05)
        w.tick()
        self.assertEqual(w.nearby_target_rows(), {1})
        self.assertEqual(w.target_list.item(1).foreground().color().name(), ARRIVED_GREEN)
        self.assertTrue(w.resume_drag_button.isEnabled())
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            w.resume_drag_from_target(1)
        self.assertIsNotNone(w.point_trace)
        self.feed(250, 2., 3.)
        self.feed(275, 0., 3.)
        mark('C')
        with patch.object(w, 'name', return_value='续录ABC'):
            w.finish_points()
        saved = read_session(w.path)
        self.assertEqual([n['name'] for n in saved['nodes']], ['A', 'B', 'C'])
        Plan.path([r['t_ns'] * 1e-9 for r in saved['samples']],
                  np.rad2deg([[r['q'][j] for j in NAMES] for r in saved['samples']]))

    def test_nearby_highlight_and_resume_overwrite_tail(self):
        w = self.w
        w.switch_source('real')
        degs = (0., 5., 10., 15.)
        w.entry.update(
            samples=[dict(t_ns=i * 100_000_000, q={**ZERO, **{j: math.radians(d) for j in NAMES}})
                     for i, d in enumerate(degs)],
            nodes=[dict(name=name, sample=i) for i, name in enumerate('ABCD')],
        )
        w.refresh()
        self.feed(10, 0., 5.15)
        w.tick()
        self.assertEqual(w.nearby_target_rows(), {1})
        self.assertEqual(w.target_list.item(1).foreground().color().name(), ARRIVED_GREEN)
        self.assertNotEqual(w.target_list.item(0).foreground().color().name(), ARRIVED_GREEN)

        self.feed(35, 0., 5.25)
        w.tick()
        self.assertEqual(w.nearby_target_rows(), set())
        self.assertFalse(w.resume_drag_button.isEnabled())

        self.feed(60, 0., 5.1)
        w.tick()
        self.assertEqual(w.nearby_target_rows(), {1})
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes) as ask:
            w.resume_drag_from_target(1)
        self.assertIn('C、D', ask.call_args[0][2])
        self.feed(85, 2., 7.)
        self.feed(110, 0., 7.)
        with patch.object(w, 'name', return_value='C2'), \
                patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            w.capture_real()
        with patch.object(w, 'name', return_value='覆盖重录'):
            w.finish_points()
        saved = read_session(w.path)
        self.assertEqual([n['name'] for n in saved['nodes']], ['A', 'B', 'C2'])
        self.assertAlmostEqual(saved['samples'][-1]['q']['right_j3'], math.radians(7.), places=9)
        Plan.path([r['t_ns'] * 1e-9 for r in saved['samples']],
                  np.rad2deg([[r['q'][j] for j in NAMES] for r in saved['samples']]))

    def test_file_duplicate_and_delete_protects_original(self):
        w = self.w
        w.switch_source('real')
        w.entry.update(
            samples=[dict(t_ns=i * 100_000_000, q=ZERO.copy()) for i in range(2)],
            nodes=[dict(name='A', sample=0), dict(name='B', sample=1)],
        )
        src = w.session_dir / '原件.json'
        w.write_current(src)
        with patch.object(w, 'name', return_value='副本测试'):
            dest = w.duplicate_session_file()
        self.assertTrue(src.is_file())
        self.assertTrue(dest.is_file())
        self.assertEqual(read_session(dest)['session_name'], '副本测试')

        # Delete the copied file
        w.path = dest
        with patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
            self.assertTrue(w.delete_session_file())
        self.assertFalse(dest.exists())
        self.assertIsNone(w.path)
        self.assertTrue(src.is_file())

        # Refuse deleting protected original ToValve file
        w.path = ORIGINAL
        with self.assertRaisesRegex(ValueError, '受保护'):
            w.delete_session_file()

    def test_batch_copy_return_path_merges_endpoint_and_batch_delete(self):
        w = self.w
        w.switch_source('real')
        samples = []
        for i in range(31):
            leg = min(2, i // 10)
            u = (i - leg * 10) / 10.0
            s = u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
            ds = 30.0 * u**2 * (1.0 - u)**2
            deg = leg * 2.0 + 2.0 * s
            vel_deg_s = 2.0 * ds
            q = {**ZERO, **{j: math.radians(deg) for j in NAMES}}
            v = {j: math.radians(vel_deg_s) for j in NAMES}
            samples.append(dict(t_ns=i * 100_000_000, q=q, velocity_rad_s_or_m_s=v))
        w.entry.update(
            samples=samples,
            nodes=[
                dict(name='A', sample=0),
                dict(name='B', sample=10, dwell_s=1.0),
                dict(name='C', sample=20),
                dict(name='D', sample=30),
            ],
        )
        w.refresh()
        self.assertEqual(w.target_list.selectionMode(), W.QAbstractItemView.ExtendedSelection)

        # Missing last point D must be rejected
        with self.assertRaisesRegex(ValueError, '最后一个目标点'):
            w.copy_targets_to_return_path([0, 1])

        # Select B, C, D -> A, B, C, D, C, B with D merged
        w.copy_targets_to_return_path([1, 2, 3])
        self.assertEqual([n['name'] for n in w.entry['nodes']], ['A', 'B', 'C', 'D', 'C', 'B'])
        self.assertEqual([n['sample'] for n in w.entry['nodes']], [0, 10, 20, 30, 40, 50])
        self.assertEqual(w.entry['nodes'][1]['dwell_s'], 1.0)
        self.assertEqual(delay(w.entry['nodes'][5]), 0.0)
        self.assertEqual(len(w.entry['samples']), 51)
        self.assertTrue(all(b['t_ns'] - a['t_ns'] == 100_000_000
                            for a, b in zip(w.entry['samples'], w.entry['samples'][1:])))
        # Ensure mirrored velocities are inverted (mid-leg sample 35 mirrors sample 25)
        self.assertAlmostEqual(w.entry['samples'][35]['velocity_rad_s_or_m_s']['left_j1'],
                               -w.entry['samples'][25]['velocity_rad_s_or_m_s']['left_j1'], places=9)
        Plan.path([r['t_ns'] * 1e-9 for r in w.entry['samples']],
                  np.rad2deg([[r['q'][j] for j in NAMES] for r in w.entry['samples']]))

        # Batch delete the two appended return nodes
        w.delete_targets([4, 5])
        self.assertEqual([n['name'] for n in w.entry['nodes']], ['A', 'B', 'C', 'D'])

    def setup_path(self):
        self.w.entry.update(samples=[dict(q=ZERO.copy(), t_ns=i*100_000_000) for i in range(3)],
                            nodes=[dict(name='中间', sample=1, dwell_s=.5)])
        self.w.refresh()

    def test_simulation_timeline_cannot_skip_delay(self):
        self.setup_path()
        t = self.w.transfer
        t.offline = True
        t.play(2, restart=True)
        now = t.playback.started_ns + 10**9
        t.advance(now)
        self.assertEqual(t.playback.index, 1)
        t.advance(now)
        t.advance(now+499_000_000)
        self.assertEqual(t.playback.index, 1)
        t.advance(now+500_000_000)
        t.advance(now+2_000_000_000)
        self.assertEqual(t.playback.index, 2)
        self.assertFalse(t.playback.active)

    def start_direct(self, reverse=False):
        self.setup_path()
        self.feed(10)
        self.mon.open_teach_dialog()
        d = self.mon.teach_dialog
        self.addCleanup(d.close)
        d.current_index = 2 if reverse else 0
        d.at_start = True
        (d.run_reverse if reverse else d.run_forward)()
        self.assertEqual(d.pending_target, 1, d.detail.text())
        self.mon.finish('到位', True)
        self.assertTrue(self.mon.waiting)
        self.assertTrue(d.wait_timer.isActive())
        self.assertEqual(self.mon.follow.send_goal_async.call_count, 1)
        return d

    def test_forward_rechecks_before_continue(self):
        d = self.start_direct()
        d.sequence['since'] -= .51
        d.check_wait()
        self.assertTrue(self.mon.waiting)
        self.feed(20)
        self.assertEqual(d.pending_target, 2, d.detail.text())
        self.assertEqual(self.mon.follow.send_goal_async.call_count, 2)
        self.mon.finish('到位', True)
        self.assertIsNone(d.sequence)
        self.assertFalse(self.mon.waiting)

    def test_reverse_cancel(self):
        d = self.start_direct(True)
        self.mon.cancel()
        self.feed(20)
        self.assertIsNone(d.sequence)
        self.assertFalse(d.wait_timer.isActive())
        self.assertEqual(self.mon.follow.send_goal_async.call_count, 1)

    def test_compliant_reverse_keeps_recorded_positions_and_retimes(self):
        w = self.w
        w.switch_source("real")
        w.entry["samples"] = [
            dict(t_ns=0,q=dict(ZERO)),
            dict(t_ns=100_000_000,q={**ZERO,NAMES[0]: math.radians(3.)}),
            dict(t_ns=200_000_000,q={**ZERO,NAMES[0]: math.radians(6.)}),
        ]
        self.mon.compliant_follow = Mock()
        self.feed(10, deg=0.)
        self.mon.from_ros(packet(20, np.array([3.]+[0.]*11), version=0, settled=1), time.monotonic())
        self.mon.send_trajectory_slice(w.entry["samples"],1,0,1.,"test",compliant=True)
        self.mon.follow.send_goal_async.assert_not_called()
        goal=self.mon.compliant_follow.send_goal_async.call_args.args[0]
        self.assertEqual([p.positions[0] for p in goal.trajectory.points],
                         [r["q"][NAMES[0]] for r in w.entry["samples"][1::-1]])
        end=goal.trajectory.points[-1].time_from_start
        self.assertGreater(end.sec*1_000_000_000+end.nanosec,100_000_000)

    def test_main_replay_uses_saved_samples_in_both_directions(self):
        w = self.w
        w.switch_source("real")
        w.record_mode = "auto_shortest"
        samples = [dict(t_ns=i*1_000_000_000,q={**ZERO,NAMES[0]: math.radians(angle)})
                   for i,angle in enumerate((0.,3.,6.))]
        w.entry["samples"] = samples
        self.feed(10)
        with patch.object(self.mon,"send_trajectory_slice") as send, \
                patch.object(w,"_current_real_sample_index",return_value=0):
            w.execute_real_sequence()
            self.assertIs(send.call_args.args[0],samples)
            self.assertEqual(send.call_args.args[1:3],(0,2))
            self.assertTrue(send.call_args.kwargs["compliant"])

        self.mon.from_ros(packet(20, np.array([3.]+[0.]*11), version=0, settled=1), time.monotonic())
        with patch.object(self.mon,"send_trajectory_slice") as send, \
                patch.object(w,"_current_real_sample_index",return_value=1):
            w.execute_real_reverse()
            self.assertIs(send.call_args.args[0],samples)
            self.assertEqual(send.call_args.args[1:3],(1,0))
            self.assertTrue(send.call_args.kwargs["compliant"])

    def test_drift_cancels(self):
        d = self.start_direct()
        self.feed(20, deg=.21)
        self.assertIsNone(d.sequence)
        self.assertEqual(self.mon.follow.send_goal_async.call_count, 1)

    def test_lost_feedback_cancels(self):
        d = self.start_direct()
        d.sequence["rx"] -= .21
        self.feed(20)
        self.assertIsNone(d.sequence)
        self.assertEqual(self.mon.follow.send_goal_async.call_count, 1)

    def test_simulation_arrival_and_stop(self):
        w = self.w
        self.setup_path()
        with patch.object(w, 'sim_at', side_effect=[True, False]):
            with self.assertRaisesRegex(RuntimeError, '偏离目标'):
                w.wait_sim(w.entry['samples'][0], 1., lambda _: None)
        w.stop_flag.set()
        with self.assertRaises(InterruptedError):
            w.wait_sim(w.entry['samples'][0], .1, lambda _: None)

    def test_simulate_reverse_and_library_roundtrip(self):
        w = self.w
        self.setup_path()
        with patch.object(w, "name", return_value="轨迹"):
            w.save_to_library()
        with patch.object(W.QInputDialog, "getDouble", return_value=(.125, True)):
            w.set_delay(0)
        with patch.object(w, "name", return_value="仿真"):
            w.save_file()
        self.assertEqual(read_session(w.path)['library'][0]['nodes'][0]['dwell_s'], .125)
        events = []
        def replay(rows, *args, **kwargs):
            events.append([r['t_ns'] for r in rows])
        with patch.object(w.node, 'replay', create=True, side_effect=replay), \
                patch.object(w.node, 'move_to', create=True), \
                patch.object(w, 'wait_sim', side_effect=lambda r, s, report: events.append(s) if s else None), \
                patch.object(w, 'run', side_effect=lambda fn, **kw: fn(lambda text: None)):
            w.go_start()
        self.assertEqual(events, [[0, 100000000], .125, [0, 100000000]])

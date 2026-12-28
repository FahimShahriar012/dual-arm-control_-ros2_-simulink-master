"""Run offscreen without ROS, network or command dispatch."""
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

import numpy as np
from PyQt5 import QtWidgets as W

from cspace_protocol import FRAME, Feedback, STATE
from real_teach import APPROACH, RealTeach, angles, pinned_source, read_session, save_new
from teach_gui import Window
from teaching_files import ORIGINAL, PREVIOUS_ORIGINAL
from test_cspace_monitor import make_mock_node

SOURCE = ORIGINAL if ORIGINAL.is_file() else PREVIOUS_ORIGINAL
PT = 0xd00fff00
CONTACT = 0xc00f0009


def packet(serial, q=None, version=PT, mode=2, tick=0, sid=123, ident=2, speed=0., valid=1, settled=0):
    return FRAME.pack(STATE, sid, 1, 0, mode, 0, ident, tick, 577 if mode == 4 else 0,
                      10, 1, valid, serial, settled, 0, version, *(np.zeros(12) if q is None else q),
                      *([speed]*12), *range(12), *([50]*12), *([39]*12))


class TeachingTest(unittest.TestCase):
    def setUp(self):
        self.live = RealTeach()
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)

    def push(self, serial, *args, **kwargs):
        self.live.feed(Feedback.decode(packet(serial, *args, **kwargs)), time.monotonic())

    def test_direct_point(self):
        for k in range(1, 102, 10):
            self.push(k, np.arange(12), version=0)
        with self.assertRaises(ValueError):
            self.live.point('test', False)
        data = self.live.point('test', True)
        with patch('real_teach.time.time_ns', return_value=99):
            p = save_new(self.directory, 'point', data)
            with self.assertRaises(FileExistsError):
                save_new(self.directory, 'point', data)
        self.assertEqual(read_session(p), data)
        s = data['states'][0]
        np.testing.assert_allclose(angles(s), np.arange(12))
        self.assertEqual(s['q']['right_finger_1_slide'], .01)
        self.assertEqual(s['effort_nm_or_n']['right_j6'], 11)
        self.push(111, speed=.3)
        with self.assertRaises(ValueError):
            self.live.point('test', True)

    def test_fault_stale_half_pt_or_drift(self):
        for version in (PT|128, PT|32, 0xd00fc000):
            for k in (1, 51, 101):
                self.push(k, version=version)
            with self.assertRaises(ValueError):
                self.live.stationary()
        self.push(111, valid=0)
        with self.assertRaises(ValueError):
            self.live.current()
        self.push(121)
        self.live.last -= .3
        self.push(121)
        with self.assertRaises(ValueError):
            self.live.current()

    @unittest.skipUnless(SOURCE.exists() and APPROACH.exists(), 'requires local pinned files')
    def test_guard_contact_and_dropout(self):
        src = pinned_source(read_session(SOURCE))
        for t, expected in ((499, []), (500, [0]), (4420, [14]), (6821, [22]), (8834, [30])):
            self.push(t, version=CONTACT, mode=4, tick=t)
            self.assertEqual(self.live.candidates(src)[-1:], expected)
        q = angles(src['samples'][30])
        for k in (8844, 8894, 8944):
            self.push(k, q+.21)
        with self.assertRaises(ValueError):
            self.live.start(src, 30, True)
        self.push(8954, q)
        with self.assertRaises(ValueError):
            self.live.start(src, 31, True)
        with self.assertRaises(ValueError):
            self.live.start(src, 30, False)
        self.live.start(src, 30, True)
        self.push(9044, q)
        self.assertIsNone(self.live.record)
        self.assertIn('间断', self.live.error)
        self.push(9054, q, ident=3)
        self.assertIsNone(self.live.event)
        self.push(9064, q, version=0xc0040009, mode=4, tick=8834)
        self.assertIsNone(self.live.event)
        e = read_session(SOURCE)
        e['library'][0]['samples'][10]['q']['left_j1'] += .00001
        with self.assertRaises(ValueError):
            pinned_source(e)

    @unittest.skipUnless(SOURCE.exists() and APPROACH.exists(), 'requires local pinned files')
    def test_gui_pt_join(self):
        app = self.app = W.QApplication.instance() or W.QApplication([])
        with patch('teach_gui.DEFAULT_DIR', self.directory), patch('cspace_monitor.ActionClient') as action, \
             patch('cspace_monitor.N.QTcpSocket'), patch.object(Window, '_sys_loop'):
            window = Window(make_mock_node(), 87, direct=True)
            self.addCleanup(window.close)
            self.addCleanup(setattr, window, "point_trace", None)
            self.addCleanup(setattr, window, "dirty", False)
            window.monitor.timer.stop()
            original = SOURCE.read_bytes()
            window.load_session(SOURCE)
            self.assertIsNone(window.path)
            window.open_repair()
            d = window.repair
            def feed(*args, **kwargs):
                window.monitor.from_ros(packet(*args, **kwargs), time.monotonic())
            feed(10, version=CONTACT, mode=4, tick=8834)
            d.refresh()
            self.assertEqual(d.anchor.currentData(), 30)
            d.anchor.setCurrentIndex(1)
            self.assertEqual(d.anchor.currentData(), 29)
            q = angles(d.source['samples'][29])
            feed(20, mode=5, version=0)
            feed(30, version=0xd00fc000)
            for k in range(40, 161, 10):
                feed(k, q + .01)
            d.confirm.setChecked(True)
            d.refresh()
            self.assertIn('PT_BOTH', d.status.text())
            self.assertEqual(d.table.item(0, 5).text(), '+0.010')
            self.assertTrue(d.begin.isEnabled())
            d.begin.click()
            for k in range(170, 1171, 10):
                feed(k, q + .01 + min(1., (k-160)*.002), speed=1. if k<670 else 0.)
            for k in range(1180, 1281, 10):
                feed(k, q + 1.01, version=PT|96)
            d.refresh()
            self.assertTrue(d.stop.isEnabled())
            with patch.object(window, 'name', return_value='修正段'):
                d.stop.click()
            self.assertIsNotNone(d.saved, d.result.text())
            data = read_session(d.saved)
            self.assertEqual(data['samples'][:30], d.source['samples'][:30])
            self.assertEqual(data['nodes'][-1]['sample'], len(data['samples'])-1)
            self.assertEqual(data['library'][0]['samples'], data['samples'])
            self.assertEqual(data['capture']['anchor_sample'], 29)
            self.assertEqual(data['capture']['preflight'], '25%')
            self.assertEqual(data['capture']['contact_axis'], 'right_j3')
            np.testing.assert_allclose(angles(data['samples'][-1]), q+1.01)
            saved = d.saved
            self.assertEqual(saved.stem, '修正段')
            d.close()
            window.switch_source('real')
            with patch.object(window, 'name', return_value='抓取'), \
                 patch.object(W.QMessageBox, 'question', return_value=W.QMessageBox.Yes):
                window.pose_button.click()
                self.assertIs(window.pages.currentWidget(), window.transfer)
            self.assertIn('抓取', window.target_list.currentItem().text())
            self.assertTrue(window.dirty)
            self.assertEqual(list((self.directory/'real').glob('*.json')), [saved])
            with patch.object(window, 'name', return_value='实物抓取'):
                window.finish_points()
            self.assertEqual(window.path, self.directory/'real'/'实物抓取.json')
            self.assertEqual(read_session(window.path)['nodes'], [{'name':'抓取', 'sample':0}])
            self.assertFalse(window.dirty)
            self.assertEqual(SOURCE.read_bytes(), original)
            window.load_session(saved)
            window.monitor.open_teach_dialog()
            dialog = window.monitor.teach_dialog
            self.assertFalse(dialog.start_initial_button.isEnabled())
            with self.assertRaises(ValueError):
                dialog._require_traj()
            action.return_value.send_goal_async.assert_not_called()
            window.monitor.fixed(packet(1190), 'TCP 只读')
            with self.assertRaises(ValueError):
                window.real_teach.current()
            window.close()
            self.assertTrue(app)


if __name__ == '__main__':
    unittest.main()

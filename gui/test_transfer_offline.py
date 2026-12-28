"""Run with QT_QPA_PLATFORM=offscreen python3 -m unittest -v test_transfer_offline."""
import math
import os
from pathlib import Path
import struct
import tempfile
from threading import Event
import time
import unittest
from unittest.mock import MagicMock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5 import QtCore as C, QtNetwork as N, QtTest as T, QtWidgets as W

from realtime_push import (ARM_ORDER, PULSE_PER_DEGREE, RealtimePusher, TrackingGuard,
                           build_gripper_frame, build_position_frame, build_stop_frame)
from sim_to_real import (ANGLE_SCALE, FRAME, HELLO, TELEMETRY_ONLY, STATUS_MAX_AGE,
                         FeedbackTab, decode_frame, decode_telemetry)
from teach_gui import OfflineNode, Window
from teach_session import JOINTS, TeachNode, empty_session, read_session, write_session


def telemetry_frame(position):
    words = [0] * 58
    words[0] = 90
    words[1] = position
    words[19] = -2 * position
    words[7], words[13] = 1500, -2750
    words[57] = sum(words[:57])
    return FRAME.pack(*words)


class PreviewNode(OfflineNode):
    def __init__(self):
        super().__init__()
        self.published = []

    def publish_transfer_pose(self, q, drive=False):
        self.published.append(q.copy())
        super().publish_transfer_pose(q, drive)


class OfflineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])
        cls.app.setStyle("Fusion")

    def setUp(self):
        self.files = tempfile.TemporaryDirectory(prefix="tbd6-offline-test-")
        self.addCleanup(self.files.cleanup)
        folder = patch("teach_gui.DEFAULT_DIR", Path(self.files.name))
        folder.start()
        self.addCleanup(folder.stop)
        inputs = patch.object(W.QInputDialog, "getText", return_value=("示教测试", True))
        inputs.start()
        self.addCleanup(inputs.stop)
        self.node = PreviewNode()
        self.window = Window(self.node, 192, offline=True, direct=False)
        self.addCleanup(self.destroy_window)
        self.tab = self.window.transfer
        self.window.path = Path(self.files.name) / "teach-test.json"
        # Default record source to real for frame injection tests
        idx = self.tab.record_source_box.findData("real")
        if idx >= 0:
            self.tab.record_source_box.setCurrentIndex(idx)

    def destroy_window(self):
        self.window.dirty = False
        self.window.recording = False
        self.window.transfer.recording_real = False
        self.window.transfer.pause()
        self.window.close()
        self.app.processEvents()

    def inject(self, count, step_ns=20_000_000):
        start = self.tab.real_start_ns or time.monotonic_ns()
        with patch("sim_to_real.time.monotonic_ns") as now:
            for i in range(count):
                now.return_value = start + i * step_ns
                self.window.feedback_tab.consume_frame(decode_frame(telemetry_frame(i)))

    def test_separate_sources_and_files(self):
        w, t = self.window, self.tab
        box = t.record_source_box
        self.assertEqual([box.itemText(i) for i in range(2)], ["录制仿真轨迹", "录制实物轨迹"])
        self.assertFalse(hasattr(t, "live_button"))
        box.setCurrentIndex(0)
        self.assertEqual(w.pose_button.text(), "保存仿真姿态")
        w.path = None
        q = dict.fromkeys(JOINTS, 0.)
        with patch.object(self.node, "sample", create=True, return_value=(0, {"q": q})), \
             patch.object(self.node, "take_last_plan", create=True, return_value=None), \
             patch.object(w, "name", return_value="仿真一"):
            w.pose_button.click()
        self.assertTrue(w.dirty)
        self.assertEqual(w.entry["states"][0]["name"], "仿真一")
        w.entry["library"].append(dict(name="仿真轨迹", samples=[], nodes=[]))
        box.setCurrentIndex(1)
        self.assertEqual(w.pose_button.text(), "保存实物姿态")
        self.assertEqual(w.target_list.count(), 0)
        self.assertEqual(w.library_list.count(), 0)
        with self.assertRaises(ValueError):
            w.capture_state()
        with self.assertRaises(ValueError):
            w.replace_target()
        t.toggle_record()
        box.setCurrentIndex(0)
        self.assertEqual(box.currentData(), "real")
        self.inject(3)
        t.toggle_record()
        real = w.path
        self.assertEqual(real.parent, Path(self.files.name) / "real")
        saved = real.read_bytes()
        self.assertEqual(read_session(real)["record_source"], "real")
        self.assertEqual(read_session(real)["states"], [])
        box.setCurrentIndex(0)
        self.assertTrue(w.dirty)
        self.assertEqual(w.entry["states"][0]["name"], "仿真一")
        self.assertEqual(w.library_list.count(), 1)
        self.assertEqual(t.rows(), [])
        w.save_file()
        sim = w.path
        self.assertEqual(sim.parent, Path(self.files.name) / "sim")
        with self.assertRaises(ValueError):
            w.write_current(real)
        with self.assertRaises(ValueError):
            w.write_current(real.parent / "new.json")
        self.assertEqual(real.read_bytes(), saved)
        box.setCurrentIndex(1)
        self.assertEqual(w.path, real)
        self.assertEqual(len(t.rows()), 3)
        with self.assertRaises(ValueError):
            w.write_current(sim.parent / "new.json")
        t.toggle_record()
        self.inject(2)
        t.toggle_record()
        self.assertNotEqual(w.path, real)
        self.assertEqual(real.read_bytes(), saved)
        w.load_session(sim)
        self.assertEqual(box.currentData(), "simulation")
        self.assertEqual(w.entry["states"][0]["name"], "仿真一")

    def test_untagged_import_is_copy_only(self):
        w = self.window
        path = Path(self.files.name) / "old.json"
        write_session(path, empty_session())
        original = path.read_bytes()
        with patch.object(W.QInputDialog, "getItem", return_value=("实物", True)):
            w.load_session(path)
        self.assertIsNone(w.path)
        with self.assertRaises(ValueError):
            w.write_current(path)
        w.save_file()
        self.assertEqual(read_session(w.path)["record_source"], "real")
        self.assertEqual(path.read_bytes(), original)

    def test_legacy_session_save_creates_copy_in_new_directory(self):
        w = self.window
        root = Path(self.files.name)
        legacy_root = root / "simulation"
        old_file = legacy_root / "old.json"
        write_session(old_file, dict(empty_session(), record_source="simulation"))
        original = old_file.read_bytes()
        w.load_session(old_file)
        self.assertIsNone(w.path)
        self.assertTrue(w.save_file())
        self.assertEqual(w.path.parent, root / "sim")
        self.assertEqual(read_session(w.path)["record_source"], "simulation")
        self.assertEqual(old_file.read_bytes(), original)
        with patch.object(W.QFileDialog, "getSaveFileName", return_value=(str(root / "outside.json"), "JSON")):
            with self.assertRaisesRegex(ValueError, "须保存到"):
                w.save_as()
        self.assertFalse((root / "outside.json").exists())

    def test_frame_checksum_and_units(self):
        packet = telemetry_frame(80)
        q, v, u = decode_telemetry(decode_frame(packet))
        self.assertAlmostEqual(math.degrees(q["left_j1"]), 80 * ANGLE_SCALE)
        self.assertAlmostEqual(math.degrees(q["right_j1"]), -160 * ANGLE_SCALE)
        self.assertAlmostEqual(math.degrees(v["left_j1"]), 1.5)
        self.assertEqual(u["left_j1"], -2.75)
        self.assertIsNone(decode_frame(packet[:-4] + b"\x00" * 4))

    def test_full_record_save_reload_step_and_segment(self):
        self.tab.toggle_record()
        self.inject(6000)
        self.tab.toggle_record()
        self.assertEqual(len(self.tab.rows()), 6000)
        path = self.window.path
        self.assertTrue(path.is_file())
        saved = read_session(path)
        self.assertEqual(len(saved["samples"]), 6000)
        self.tab.scrub(4)
        with patch.object(W.QInputDialog, "getText", return_value=("接近", True)):
            self.window.mark()
        self.tab.scrub(7)
        with patch.object(W.QInputDialog, "getText", return_value=("转动", True)):
            self.window.mark()
        self.assertTrue(self.window.save_file())
        self.assertEqual(len(read_session(path)["nodes"]), 2)
        self.node.published.clear()
        self.window.load_session(path)
        self.tab.play_to_mark()
        self.tab.advance(self.tab.playback.started_ns + 10**9)
        self.assertEqual(self.tab.playback.index, 4)
        self.assertIsNone(self.tab.playback.target)
        self.tab.play_to_mark()
        self.tab.advance(self.tab.playback.started_ns + 10**9)
        self.assertEqual(self.tab.playback.index, 7)
        self.assertEqual([pose["left_j1"] for pose in self.node.published],
                         [row["q"][0] for row in self.tab.rows()[:8]])
        self.node.published.clear()
        self.tab.scrub(0)
        self.tab.toggle_play()
        self.tab.advance(self.tab.playback.started_ns + 200 * 10**9)
        self.assertEqual(len(self.node.published), 6000)
        self.assertEqual([pose["left_j1"] for pose in self.node.published],
                         [row["q"][0] for row in self.tab.rows()])
        self.tab.scrub(1)
        self.assertEqual(self.tab.timeline.frame_for(self.tab.timeline.value()), 1)

    def test_playback_timer_runs_only_while_frames_are_due(self):
        self.assertFalse(self.tab.play_timer.isActive())
        self.tab.toggle_record()
        self.inject(3)
        self.tab.toggle_record()
        self.node.published.clear()
        self.tab.toggle_play()
        self.assertTrue(self.tab.play_timer.isActive())
        T.QTest.qWait(120)
        self.assertFalse(self.tab.play_timer.isActive())
        self.assertEqual(self.tab.playback.index, 2)
        self.assertEqual([pose["left_j1"] for pose in self.node.published],
                         [row["q"][0] for row in self.tab.rows()[1:]])

    def test_gap_pauses_playback(self):
        self.tab.toggle_record()
        self.inject(3, 200_000_000)
        self.tab.toggle_record()
        self.assertEqual(len(self.window.entry["samples"]), 3)
        self.assertTrue(self.tab.rows()[1]["gap_before"])
        self.tab.scrub(0)
        self.tab.toggle_play()
        self.tab.advance(self.tab.playback.started_ns + 10**9)
        self.assertEqual(self.tab.playback.index, 0)
        self.assertIsNone(self.tab.playback.target)

    def test_outbound_send_observer_uses_encoded_data(self):
        observed = []
        ready = Event()
        q = {name: -.013 for name in ARM_ORDER}

        def observe(_, sent):
            observed.append(sent)
            ready.set()

        sink = MagicMock()
        pusher = RealtimePusher("127.0.0.1", 26001, lambda: (time.monotonic(), q), on_sent=observe)
        with patch("realtime_push.socket.socket", return_value=sink):
            pusher.begin_motion()
            pusher.start()
            try:
                self.assertTrue(ready.wait(2))
            finally:
                pusher.stop()
        sent = sink.sendto.call_args_list[0].args[0]
        self.assertEqual(sent, build_position_frame(q))
        pulses = struct.unpack_from("<12i", sent, 4)
        self.assertEqual(observed[0], {name: math.radians(count / PULSE_PER_DEGREE)
                                       for name, count in zip(ARM_ORDER, pulses)})

    def test_legacy_and_ros_message_contract(self):
        path = Path(self.files.name) / "legacy.json"
        legacy = empty_session()
        legacy["samples"] = [{"t_ns": 0, "q": dict.fromkeys(JOINTS, 0.)}]
        write_session(path, legacy)
        self.assertEqual(read_session(path)["samples"], legacy["samples"])
        from builtin_interfaces.msg import Time
        transport = MagicMock()
        transport.get_clock().now().to_msg.return_value = Time()
        q = dict.fromkeys(ARM_ORDER, .25)
        TeachNode.publish_transfer_pose(transport, q)
        message = transport.transfer_joints.publish.call_args.args[0]
        self.assertEqual(list(message.name), list(JOINTS))
        self.assertEqual(list(message.position[:12]), [.25] * 12)

    def test_shared_session_merges_states_nodes_and_is_reusable(self):
        q = dict.fromkeys(JOINTS, 0.)
        self.window.entry["states"] = [
            {"name": "A", "q": dict(q)},
            {"name": "B", "q": {**q, "left_j1": .2}},
        ]
        self.window.entry["samples"] = [
            {"t_ns": 0, "q": dict(q)},
            {"t_ns": 20_000_000, "q": {**q, "left_j1": .1}},
            {"t_ns": 40_000_000, "q": {**q, "left_j1": .2}},
        ]
        self.window.entry["nodes"] = [
            {"name": "A", "sample": 0},
            {"name": "B", "sample": 2},
            {"name": "C", "sample": 1},
        ]
        self.tab.invalidate_rows()
        self.window.refresh()
        items = self.window.target_items()
        self.assertEqual([item["name"] for item in items], ["A", "B", "C"])
        self.assertEqual([item["sample"] for item in items], [0, 2, 1])
        self.assertEqual(self.window.target_list.count(), 3)
        path = self.window.session_dir / "shared.json"
        self.window.path = path
        self.assertTrue(self.window.save_file())
        reloaded = read_session(path)
        self.assertEqual([len(reloaded[key]) for key in ("states", "samples", "nodes")], [2, 3, 3])
        self.assertEqual(len(self.tab.rows()), 3)
        self.tab.scrub(2)
        self.assertEqual(self.node.published[-1]["left_j1"], .2)

    def test_preview_is_default_hidden_and_opens_in_separate_window(self):
        self.window.show()
        self.assertFalse(self.tab.preview.isVisible())
        self.assertIsNone(self.tab.preview_window)
        compact_width = self.window.width()
        self.window.apply_preview_visibility(True)
        self.app.processEvents()
        self.assertTrue(self.tab.preview_window_open())
        self.assertTrue(self.tab.preview.isVisible())
        self.assertIs(self.tab.preview.window(), self.tab.preview_window)
        self.assertEqual(self.window.width(), compact_width)
        self.window.apply_preview_visibility(False)
        self.app.processEvents()
        self.assertFalse(self.tab.preview.isVisible())
        self.assertIsNone(self.tab.preview_window)

    def test_layout_has_sim_and_curve_pages(self):
        self.window.show()
        self.assertEqual([self.window.pages.tabText(i) for i in range(self.window.pages.count())],
                         ["轨迹记录", "曲线"])
        tabs = self.window.transfer.detail_column
        self.assertEqual([tabs.tabText(i) for i in range(tabs.count())],
                         ["目标点与轨迹库", "直连反馈"])
        self.assertFalse(hasattr(self.window, "cancel_button"))
        for width, height in ((960, 640), (1280, 800), (1920, 1080)):
            self.window.resize(width, height)
            self.window.pages.setCurrentIndex(0)
            self.app.processEvents()
            self.assertEqual(self.tab.work_area.horizontalScrollBar().maximum(), 0)
        self.window.pages.setCurrentIndex(1)
        self.window.curve_page.duration.setValue(20000)
        self.app.processEvents()
        self.assertEqual(len(self.window.curve_page.arm_buttons), 2)
        self.assertEqual(len(self.window.curve_page.visible_charts), 6)
        self.assertFalse(self.window.grab().isNull())

    def test_curve_page_shows_real_feedback_only(self):
        curve = self.window.curve_page
        self.assertEqual(len(curve.arm_buttons), 2)
        self.assertEqual(len(curve.visible_charts), 6)
        sim_q = dict.fromkeys(ARM_ORDER, .1)
        self.tab.record_sim(time.monotonic_ns(), sim_q, {}, 0)
        self.assertEqual(len(curve.history), 0)
        self.window.feedback_tab.consume_frame(decode_frame(telemetry_frame(10)))
        self.assertEqual(len(curve.history), 1)
        curve.duration.setValue(20000)
        self.assertEqual(curve.window_ms, 20000)
        curve.toggle_all(0)
        self.assertTrue(all(not chart.visible[0] for chart in curve.visible_charts))
        curve.arm_buttons[1].click()
        self.assertEqual(curve.arm, 1)
        self.assertEqual([chart.joint for chart in curve.visible_charts], list(range(6, 12)))
        curve.mark_feedback_gap()
        curve.refresh(force=True)
        self.assertTrue(all(chart.plot.data[-1][1:] == (None, None, None)
                            for chart in curve.visible_charts))

    def test_mirror_button_requires_direct_feedback(self):
        self.window.offline = False
        self.window.feedback_tab.direct_status = (False, "等待直连状态")
        with self.assertRaisesRegex(RuntimeError, "等待直连反馈"):
            self.window.toggle_real_to_sim_sync()
        self.window.feedback_tab.direct_status = (True, "在线")
        self.window.toggle_real_to_sim_sync()
        self.assertTrue(self.tab.mirror_active)
        self.assertTrue(self.tab.playback_locked())
        self.window.toggle_real_to_sim_sync()
        self.assertFalse(self.tab.mirror_active)
        self.assertFalse(self.tab.playback_locked())
        self.window.offline = True

    def test_switching_library_item_invalidates_confirmed_sample(self):
        q = dict.fromkeys(JOINTS, 0.)
        record = {"name": "新记录", "samples": [{"t_ns": 0, "q": q}], "nodes": []}
        self.window.entry["library"] = [record]
        self.window.refresh()
        self.window.library_list.setCurrentRow(0)
        self.window.current_sample = 8
        self.window.load_from_library()
        self.assertIsNone(self.window.current_sample)

    def test_library_default_first_switch_new_and_duplicate(self):
        q0 = dict.fromkeys(JOINTS, 0.)
        q1 = {**q0, "left_j1": .1}
        q2 = {**q0, "left_j1": .2}
        session = empty_session()
        session["record_source"] = "simulation"
        session["states"] = [{"name": "s1", "q": dict(q0)}, {"name": "s2", "q": dict(q1)}]
        session["samples"] = [{"t_ns": 0, "q": dict(q0)}, {"t_ns": 100_000_000, "q": dict(q1)}]
        session["nodes"] = [{"name": "s1", "sample": 0}, {"name": "s2", "sample": 1}]
        session["library"] = [
            {
                "name": "ToValve",
                "samples": [{"t_ns": 0, "q": dict(q0)}, {"t_ns": 100_000_000, "q": dict(q1)},
                            {"t_ns": 200_000_000, "q": dict(q2)}],
                "nodes": [{"name": "InitPos", "sample": 0}, {"name": "step1", "sample": 1},
                          {"name": "valve", "sample": 2}],
            },
            {
                "name": "TurnValve",
                "samples": [{"t_ns": 0, "q": dict(q1)}, {"t_ns": 100_000_000, "q": dict(q2)}],
                "nodes": [{"name": "grip", "sample": 0}, {"name": "turn", "sample": 1}],
            },
        ]
        path = Path(self.files.name) / "multi-lib.json"
        write_session(path, session)
        self.window.load_session(path)
        self.assertEqual(self.window.active_library_index, 0)
        self.assertEqual(self.window.library_list.currentRow(), 0)
        self.assertFalse(self.window.dirty)
        self.assertEqual([t["name"] for t in self.window.target_items()],
                         ["InitPos", "step1", "valve"])
        self.assertIn("ToValve", self.window.target_heading.text())

        # Single click switches directly without dirtying
        self.window.library_list.setCurrentRow(1)
        self.assertEqual(self.window.active_library_index, 1)
        self.assertFalse(self.window.dirty)
        self.assertEqual([t["name"] for t in self.window.target_items()], ["grip", "turn"])
        self.assertIn("TurnValve", self.window.target_heading.text())

        # New trajectory clears target list into blank draft
        self.window.new_trajectory()
        self.assertIsNone(self.window.active_library_index)
        self.assertEqual(self.window.target_list.count(), 0)
        self.assertEqual(self.window.entry["samples"], [])
        self.assertIn("新建轨迹", self.window.target_heading.text())

        # Duplicate ToValve, edit node on copy, confirm original is untouched
        self.window.library_list.setCurrentRow(0)
        with patch.object(W.QInputDialog, "getText", return_value=("ToValve-副本", True)):
            self.window.duplicate_library_item()
        self.assertEqual(len(self.window.entry["library"]), 3)
        self.assertEqual(self.window.active_library_index, 2)
        self.assertEqual(self.window.entry["library"][2]["name"], "ToValve-副本")
        with patch.object(W.QInputDialog, "getText", return_value=("extra", True)):
            self.window.mark(index=1)
        self.assertEqual(len(self.window.entry["library"][0]["nodes"]), 3)
        self.assertEqual(len(self.window.entry["library"][2]["nodes"]), 4)

    def test_state_target_replays_saved_path_without_planning(self):
        q_start = dict.fromkeys(JOINTS, 0.0)
        q_end = {**q_start, "left_j1": .2}
        path = {"joint_names": list(JOINTS), "points": [
            {"t_ns": 0, "q": [q_start[name] for name in JOINTS]},
            {"t_ns": 100_000_000, "q": [q_end[name] for name in JOINTS]}]}
        called = Event()

        class Node:
            def snapshot(self):
                return 0, dict(q_start)

            def execute_saved_path(self, received, stop, status):
                self.received = received
                called.set()

            def move_to(self, *_args, **_kwargs):
                raise AssertionError("runtime planning was used")

        node = Node()
        previous, self.window.node = self.window.node, node
        self.addCleanup(setattr, self.window, "node", previous)
        self.window.entry["states"] = [{"name": "P1", "q": dict(q_start)},
                                       {"name": "P2", "q": dict(q_end), "path": path}]
        self.tab.live = False
        self.window.offline = False
        try:
            self.window.run_target(1)
            self.assertTrue(called.wait(1))
            self.assertEqual(node.received, path)
        finally:
            self.window.offline = True
            self.window.worker = None

    def test_real_gripper_state_enters_live_pose_record_and_preview(self):
        feedback = self.window.feedback_tab
        feedback.handshake = True
        feedback.parse_status("STATUS:armed=1,started=1,left_gripper=closed,right_gripper=open")
        self.tab.toggle_record()
        self.inject(2)
        self.tab.toggle_record()
        row = self.tab.rows()[0]
        self.assertEqual(row["fingers"], [0.0, 0.0, .01, .01])
        saved = read_session(self.window.path)["samples"][0]["q"]
        self.assertEqual(saved["left_finger_1_slide"], 0.0)
        self.assertEqual(saved["right_finger_1_slide"], .01)
        self.tab.scrub(0)
        self.assertEqual(self.tab.preview.q["left_finger_1_slide"], 0.0)
        self.assertEqual(self.node.published[-1]["left_finger_1_slide"], 0.0)

    def test_tracking_guard_and_interlock(self):
        actual = dict.fromkeys(ARM_ORDER, 0.)
        target = actual.copy()
        guard = TrackingGuard(lambda: actual, 2., 80.)
        actual["left_j1"] = math.radians(3.0)
        self.assertIsNone(guard.check(1.0, target))
        actual["left_j1"] = 0.
        self.assertIsNone(guard.check(1.06, target))
        actual["right_j1"] = math.radians(4.0)
        self.assertIsNone(guard.check(2.0, target))
        self.assertIn("right_j1", guard.check(2.09, target))

    def test_headless_ui_disables_network(self):
        self.window.show()
        self.tab.tick()
        self.app.processEvents()
        self.assertFalse(self.window.feedback_tab.server.isListening())
        with self.assertRaisesRegex(RuntimeError, "离线"):
            self.window.toggle_real_to_sim_sync()
        self.assertFalse(self.window.grab().isNull())


if __name__ == "__main__":
    unittest.main()

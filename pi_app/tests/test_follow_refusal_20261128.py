"""Refused RC FOLLOW_ME start: journal line and phone (2026-11-28).

At a gate Kevin flipped ch4 back on with nobody in view. The start was
refused (no target), and a refused start needs ch4 low and a new edge, so he
held ch4 up for 3 minutes with nothing anywhere saying why. Now the refusal
logs a journal line, the controller keeps it for 30 s (cleared once
FOLLOW_ME starts), and /api/drive/robot and the MORE panel show it together
with the person stop hold's state.
"""

import time
import unittest
from types import SimpleNamespace

import pytest

from config import FollowMeConfig
from pi_app.control.follow_me import FollowMeController
from pi_app.tests.test_pack_guard_controller import DRIVE_PERSON, GuardMotor, _Base


class TestFollowMeRefusal(_Base):
    def test_nobody_in_view_is_logged_and_reported_then_expires(self):
        c = self.make(GuardMotor(), follow_me=FollowMeController(FollowMeConfig()))
        c.set_person_detections([])
        self.tick(c)                                         # arm
        with self.assertLogs("pi_app.control.controller", level="WARNING") as cm:
            _, _, telem = self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "MANUAL")
        self.assertEqual(telem.get("follow_me_activation_blocked"), "no_target")
        self.assertTrue(any("no person in view" in m for m in cm.output), cm.output)
        r = c.get_follow_me_refusal()
        self.assertEqual(r["reason"], "no_target")
        self.assertLess(r["age_s"], 1.0)
        self.clock["t"] += c.FOLLOW_ME_REFUSAL_SHOW_S + 1.0
        self.assertIsNone(c.get_follow_me_refusal())

    def test_a_later_start_clears_it(self):
        c = self.make(GuardMotor(), follow_me=FollowMeController(FollowMeConfig()))
        c.set_person_detections([])
        self.tick(c)
        with self.assertLogs("pi_app.control.controller", level="WARNING"):
            self.tick(c, {"ch4": 1900})
        self.assertIsNotNone(c.get_follow_me_refusal())
        for _ in range(15):                                  # ch4 held low (latch)
            self.tick(c, {"ch4": 1000})
        c.set_person_detections([DRIVE_PERSON])
        self.tick(c, {"ch4": 1900})
        self.assertEqual(c._mode, "FOLLOW_ME")
        self.assertIsNone(c.get_follow_me_refusal())
        self.tick(c, {"ch4": 1000})                          # exit: the old note stays gone
        self.assertEqual(c._mode, "MANUAL")
        self.assertIsNone(c.get_follow_me_refusal())


class TestDriveStatus(unittest.TestCase):
    def setUp(self):
        pytest.importorskip("flask")

    def test_drive_robot_reports_refusal_and_stop_hold(self):
        from config import OakWebViewerConfig
        from pi_app.web.oak_viewer import create_app
        t = SimpleNamespace(timestamp=time.time(), mode="MANUAL", is_armed=True,
                            emergency_active=False, charger_inhibit=False,
                            follow_tracking=False, person_detections=[],
                            follow_target_z_m=None, follow_target_x_m=None,
                            netting_mute=None, gps_fix=None, gps_sats=None,
                            gps_hdop=None, gps_diff_age_s=None)
        ctrl = SimpleNamespace(_mode="MANUAL",
                               get_follow_me_refusal=lambda: {"reason": "no_target", "age_s": 4.0})
        reader = SimpleNamespace(get_person_stop_hold=lambda: {
            "active": True, "operator_only": True, "operator_only_reason": "lost",
            "animal_seen": False, "chain": "person"})
        app = create_app(SimpleNamespace(get_latest_telemetry=lambda: t), OakWebViewerConfig(),
                         controller=ctrl, oak_reader=reader, estop_check=lambda: False)
        body = app.test_client().get("/api/drive/robot").get_json()
        self.assertEqual(body["follow_refused"], {"reason": "no_target", "age_s": 4.0})
        self.assertEqual(body["stop_hold"], {"active": True, "operator_only": True,
                                             "operator_only_reason": "lost",
                                             "animal_seen": False})

    def test_drive_robot_survives_broken_getters(self):
        from config import OakWebViewerConfig
        from pi_app.web.oak_viewer import create_app
        t = SimpleNamespace(timestamp=time.time(), mode="MANUAL", is_armed=True,
                            emergency_active=False, charger_inhibit=False,
                            follow_tracking=False, person_detections=[],
                            follow_target_z_m=None, follow_target_x_m=None,
                            netting_mute=None, gps_fix=None, gps_sats=None,
                            gps_hdop=None, gps_diff_age_s=None)

        def boom():
            raise RuntimeError("x")
        ctrl = SimpleNamespace(_mode="MANUAL", get_follow_me_refusal=boom)
        reader = SimpleNamespace(get_person_stop_hold=boom)
        app = create_app(SimpleNamespace(get_latest_telemetry=lambda: t), OakWebViewerConfig(),
                         controller=ctrl, oak_reader=reader, estop_check=lambda: False)
        body = app.test_client().get("/api/drive/robot").get_json()
        self.assertIsNone(body["follow_refused"])
        self.assertIsNone(body["stop_hold"])

    def test_drive_page_explains_why_it_waits(self):
        import inspect
        from pi_app.web import teleop
        src = inspect.getsource(teleop)
        self.assertIn("check around it, then flip FOLLOW_ME or the arm switch", src)
        self.assertIn("start refused", src)
        self.assertNotIn("walk up to its nose", src)

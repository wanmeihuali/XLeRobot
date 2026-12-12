#!/usr/bin/env python3
"""Unit tests for the v1 arm command backend (no hardware needed).

Run with pytest::

    PYTHONPATH=dashboard/.pydeps python -m pytest dashboard/tests/test_arm.py -q

Every test uses the demo backend or the pure functions in
``dashboard/arm_kinematics.py``; no serial port is opened.
"""

from __future__ import annotations

import asyncio
import math
import sys
import unittest
from pathlib import Path

DASH = Path(__file__).resolve().parents[1]
ROOT = DASH.parent
for entry in (DASH, DASH / ".pydeps"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from arm_kinematics import (  # noqa: E402
    ARM_JOINTS,
    IK_JOINTS,
    L1,
    L2,
    L3,
    REACH_MAX,
    ROLL_SIGN,
    SHOULDER_BASE,
    forward_kinematics,
    gripper_pct_to_width,
    gripper_width_to_pct,
    inverse_kinematics,
    roll_delta_to_pct,
    roll_deg_from_pct,
)
from backend import (  # noqa: E402
    ARM_MAX_DELTA_M,
    GRIPPER_MAX_MM,
    DemoBackend,
)


def mid_pcts() -> dict[str, float]:
    return {name: 50.0 for name in ARM_JOINTS}


def near(a: float, b: float, tol: float = 1e-4) -> bool:
    return abs(a - b) <= tol


def settle(backend: DemoBackend, max_ticks: int = 400) -> None:
    """Fast-forward a demo motion without sleeping.

    Shrinking the profile (instead of moving ``t0`` into the past) keeps the
    settle grace relative to "now", so the demo servo really has to reach its
    target instead of the grace deadline forcing ``busy=False`` after one tick.
    """
    with backend.lock:
        if backend.arm_motion is not None:
            backend.arm_motion["duration"] = 1e-6
    for _ in range(max_ticks):
        backend.tick()
        if not backend.arm_busy:
            return


# ---------------------------------------------------------------------------
# pure FK / IK
# ---------------------------------------------------------------------------
class KinematicsTests(unittest.TestCase):

    def test_mid_pose_uses_urdf_link_lengths(self):
        pose = forward_kinematics(mid_pcts())
        elbow = math.radians(70.0)
        radial = L1 + L2 * math.cos(elbow) + L3
        self.assertTrue(near(pose.x, SHOULDER_BASE[0] + radial))
        self.assertTrue(near(pose.y, SHOULDER_BASE[1]))
        self.assertTrue(near(pose.z, SHOULDER_BASE[2] + L2 * math.sin(elbow)))
        # At mid travel the wrist compensation makes the jaw horizontal.
        self.assertTrue(near(pose.angles_deg["shoulder_lift"]
                             + pose.angles_deg["elbow_flex"]
                             + pose.angles_deg["wrist_flex"], 0.0))

    def test_fk_ik_roundtrip_keeps_delta_and_orientation(self):
        deltas = [(0.02, 0.0, 0.0), (0.0, 0.02, 0.0),
                  (0.0, 0.0, 0.02), (-0.01, 0.01, -0.01)]
        current = mid_pcts()
        start_angle = sum(forward_kinematics(current).angles_deg[n]
                          for n in ("shoulder_lift", "elbow_flex", "wrist_flex"))
        for delta in deltas:
            with self.subTest(delta=delta):
                result = inverse_kinematics(current, delta)
                self.assertTrue(result.reachable, result.message)
                for got, want in zip(result.applied, delta):
                    self.assertTrue(near(got, want, 1e-3), (got, want, result.message))
                pose = forward_kinematics(result.target_pct)
                self.assertTrue(near(pose.x, result.actual_ee[0]))
                self.assertTrue(near(pose.y, result.actual_ee[1]))
                self.assertTrue(near(pose.z, result.actual_ee[2]))
                for name in IK_JOINTS:
                    self.assertGreaterEqual(result.target_pct[name], 0.0)
                    self.assertLessEqual(result.target_pct[name], 100.0)
                end_angle = sum(pose.angles_deg[n]
                                for n in ("shoulder_lift", "elbow_flex", "wrist_flex"))
                self.assertTrue(near(end_angle, start_angle, 1e-3))

    def test_unreachable_delta_is_clamped_to_boundary(self):
        result = inverse_kinematics(mid_pcts(), (0.5, 0.0, 0.0))
        self.assertFalse(result.reachable)
        self.assertIn("reach", result.clamped)
        self.assertLess(math.hypot(*result.applied), 0.5)
        self.assertLessEqual(math.hypot(*result.applied), REACH_MAX + L3 + 1e-3)
        self.assertIn("边界", result.message)
        for value in result.target_pct.values():
            self.assertGreaterEqual(value, 0.0)
            self.assertLessEqual(value, 100.0)

    def test_pan_limit_reports_smaller_applied_delta(self):
        result = inverse_kinematics(mid_pcts(), (-0.6, 0.0, 0.0))
        self.assertFalse(result.reachable)
        self.assertIn("pan", result.clamped)
        pan_pct = result.target_pct["shoulder_pan"]
        self.assertTrue(pan_pct <= 0.1 or pan_pct >= 99.9, pan_pct)

    def test_gripper_mapping_is_linear(self):
        self.assertTrue(near(gripper_width_to_pct(0.0, 70.0), 0.0))
        self.assertTrue(near(gripper_width_to_pct(35.0, 70.0), 50.0))
        self.assertTrue(near(gripper_width_to_pct(70.0, 70.0), 100.0))
        self.assertTrue(near(gripper_pct_to_width(50.0, 70.0), 35.0))
        self.assertTrue(near(gripper_pct_to_width(57.142857, 70.0), 40.0, 1e-4))

    def test_roll_sign_maps_contract_clockwise_to_increasing_pct(self):
        self.assertEqual(ROLL_SIGN, 1.0)
        self.assertTrue(near(roll_deg_from_pct(50.0), 0.0))
        self.assertTrue(near(roll_deg_from_pct(75.0), 90.0))
        self.assertGreater(roll_delta_to_pct(15.0), 0.0)
        self.assertTrue(near(roll_deg_from_pct(50.0 + roll_delta_to_pct(15.0)), 15.0))


# ---------------------------------------------------------------------------
# backend command state machine
# ---------------------------------------------------------------------------
class BackendTests(unittest.TestCase):

    def setUp(self):
        self.backend = DemoBackend()

    def test_state_exposes_contract_arm_fields(self):
        arm = self.backend.state()["arm"]
        self.assertEqual(set(("ee", "gripper_mm", "roll_deg", "busy",
                              "frame", "gripper_max_mm")) - set(arm), set())
        self.assertEqual(arm["frame"], "base")
        self.assertEqual(arm["gripper_max_mm"], GRIPPER_MAX_MM)
        self.assertEqual(set(arm["ee"]), {"x", "y", "z"})
        self.assertFalse(arm["busy"])
        # demo starts at the arm home pose (mid-workspace, not mid-travel)
        self.assertTrue(near(arm["ee"]["x"], 0.29, 1e-3))
        self.assertTrue(near(arm["ee"]["z"], 0.55, 1e-3))

    def test_move_sets_busy_rejects_second_move_and_settles(self):
        before = self.backend.arm_state()["ee"]
        result = self.backend.move_delta(0.03, 0.0, 0.0)
        self.assertTrue(result["ok"], result)
        self.assertTrue(near(result["applied"]["x"], 0.03, 1e-3))
        self.assertTrue(self.backend.arm_busy)
        self.assertTrue(self.backend.arm_state()["busy"])

        rejected = self.backend.move_delta(0.01, 0.0, 0.0)
        self.assertFalse(rejected["ok"])
        self.assertIn("正在执行", rejected["message"])

        settle(self.backend)
        self.assertFalse(self.backend.arm_busy)
        after = self.backend.arm_state()["ee"]
        self.assertTrue(near(after["x"] - before["x"], 0.03, 2e-3), (before, after))
        self.assertTrue(near(after["y"], before["y"], 2e-3))
        self.assertTrue(near(after["z"], before["z"], 2e-3))

    def test_stop_is_immediate_and_clears_target(self):
        self.backend.move_delta(0.05, 0.0, 0.0)
        stopped = self.backend.arm_stop()
        self.assertTrue(stopped["ok"])
        self.assertTrue(stopped["was_busy"])
        self.assertFalse(self.backend.arm_busy)
        self.assertIsNone(self.backend.arm_motion)
        for short in ARM_JOINTS:
            joint = self.backend.joints["left_arm_" + short]
            self.assertEqual(joint.target, joint.raw)
        pose = self.backend.arm_state()["ee"]
        self.backend.tick()
        self.assertTrue(near(self.backend.arm_state()["ee"]["x"], pose["x"], 1e-4))
        # A new command is accepted right after stop.
        self.assertTrue(self.backend.move_delta(0.01, 0.0, 0.0)["ok"])

    def test_gripper_and_roll_command_results(self):
        result = self.backend.set_gripper_width_mm(40.0)
        self.assertTrue(result["ok"], result)
        self.assertTrue(near(result["applied"]["width_mm"], 40.0))
        self.assertFalse(self.backend.set_gripper_width_mm(100.0)["ok"])
        self.assertFalse(self.backend.set_gripper_width_mm(-1.0)["ok"])
        settle(self.backend)
        self.assertTrue(near(self.backend.arm_state()["gripper_mm"], 40.0, 0.5))

        roll = self.backend.rotate_roll(15.0)
        self.assertTrue(roll["ok"], roll)
        self.assertTrue(near(roll["applied"]["delta_deg"], 15.0, 0.1))
        self.assertFalse(self.backend.rotate_roll(95.0)["ok"])
        self.assertFalse(self.backend.rotate_roll(0.0)["ok"])
        settle(self.backend)
        self.assertTrue(near(self.backend.arm_state()["roll_deg"], 15.0, 0.6))

    def test_move_bounds(self):
        self.assertFalse(self.backend.move_delta(ARM_MAX_DELTA_M + 0.01, 0, 0)["ok"])
        self.assertFalse(self.backend.move_delta(0, 0, 0)["ok"])
        self.assertFalse(self.backend.move_delta(float("nan"), 0, 0)["ok"])

    def test_estop_and_watchdog_abort_busy_command(self):
        self.backend.move_delta(0.02, 0.0, 0.0)
        self.backend.estop = True
        self.backend.tick()
        self.assertFalse(self.backend.arm_busy)
        self.assertIn("E-STOP", self.backend.arm_last_error)
        self.assertFalse(self.backend.move_delta(0.01, 0.0, 0.0)["ok"])

        watchdog = DemoBackend()
        watchdog.move_delta(0.02, 0.0, 0.0)
        watchdog.arm_t0 -= 21.0
        watchdog.tick()
        self.assertFalse(watchdog.arm_busy)
        self.assertIn("20 s", watchdog.arm_last_error)

    def test_reset_returns_home_and_releases_busy(self):
        self.backend.move_delta(0.02, 0.0, 0.0)
        settle(self.backend)
        result = self.backend.arm_reset()
        self.assertTrue(result["ok"], result)
        self.assertTrue(self.backend.arm_busy)
        settle(self.backend)
        self.assertFalse(self.backend.arm_busy)
        arm = self.backend.arm_state()
        # The home pose is mid-workspace (~70 % reach), not "all joints 50 %".
        # Integer raw quantisation in the demo gives a few mm of slack.
        self.assertTrue(near(arm["ee"]["x"], 0.29, 5e-3), arm["ee"])
        self.assertTrue(near(arm["ee"]["y"], 0.1952, 5e-3), arm["ee"])
        self.assertTrue(near(arm["ee"]["z"], 0.55, 5e-3), arm["ee"])


# ---------------------------------------------------------------------------
# WebSocket protocol dispatch
# ---------------------------------------------------------------------------
class ServerProtocolTests(unittest.TestCase):

    def test_arm_result_shape_and_ids(self):
        from server import Service

        service = Service(demo=True, cameras={}, port1=None, port2=None,
                          robot_id="my_xlerobot")
        try:
            out = asyncio.run(service.handle({
                "type": "arm.move", "id": "c1", "frame": "base",
                "delta": {"x": 0.02, "y": 0, "z": 0},
            }))
            result = next(m for m in out if m.get("type") == "arm.result")
            self.assertEqual(result["id"], "c1")
            self.assertTrue(result["ok"], result)
            self.assertIn("applied", result)
            self.assertIn("ee", result["arm"])

            busy = asyncio.run(service.handle({
                "type": "arm.gripper", "id": "c2", "width_mm": 40,
            }))
            busy_result = next(m for m in busy if m.get("type") == "arm.result")
            self.assertEqual(busy_result["id"], "c2")
            self.assertFalse(busy_result["ok"])
            self.assertIn("正在执行", busy_result["message"])

            stopped = asyncio.run(service.handle({"type": "arm.stop", "id": "c3"}))
            stop_result = next(m for m in stopped if m.get("type") == "arm.result")
            self.assertEqual(stop_result["id"], "c3")
            self.assertTrue(stop_result["ok"])

            bad = asyncio.run(service.handle({
                "type": "arm.gripper", "id": "c4", "width_mm": 100,
            }))
            bad_result = next(m for m in bad if m.get("type") == "arm.result")
            self.assertEqual(bad_result["id"], "c4")
            self.assertFalse(bad_result["ok"])
            self.assertNotIn("applied", bad_result)
            self.assertIn("arm", service.backend.state())
        finally:
            service.stop()


if __name__ == "__main__":
    unittest.main()

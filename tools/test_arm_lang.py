#!/usr/bin/env python3
"""Offline tests for tools/arm_lang.py (no serial port, no hardware)."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_lang as A  # noqa: E402


class ParserTests(unittest.TestCase):
    def test_english_move(self):
        c = A.parse_command("forward 3cm")
        self.assertEqual((c.kind, c.axis), ("move", "forward"))
        self.assertAlmostEqual(c.value, 0.03)

    def test_chinese_move(self):
        c = A.parse_command("前 3 厘米")
        self.assertEqual((c.kind, c.axis), ("move", "forward"))
        self.assertAlmostEqual(c.value, 0.03)

    def test_rotate(self):
        c = A.parse_command("rotate cw 15deg")
        self.assertEqual((c.kind, c.axis), ("rotate", "cw"))
        self.assertAlmostEqual(math.degrees(c.value), 15.0, places=6)
        c = A.parse_command("逆时针 20度")
        self.assertEqual((c.kind, c.axis), ("rotate", "ccw"))

    def test_gripper(self):
        c = A.parse_command("open 50%")
        self.assertEqual(c.kind, "gripper")
        self.assertEqual(c.value, 50.0)
        self.assertEqual(A.parse_command("close").axis, "close")

    def test_invalid(self):
        with self.assertRaises(ValueError):
            A.parse_command("fly 3cm")
        with self.assertRaises(ValueError):
            A.parse_command("forward")


class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A.Kinematics()
        init = A.json.loads(A.INITIAL.read_text())["arm1_boardA"]
        cls.raw = {A.LEFT_JOINTS[k][1]: int(init[str(i + 1)]) for i, k in enumerate(
            ["pan", "lift", "elbow", "wrist", "roll", "jaw"])}

    def test_initial_tcp_is_sane(self):
        p = self.kin.tcp(self.raw)
        self.assertGreater(p[2], 0.5)
        self.assertLess(p[2], 1.2)
        for v in p:
            self.assertTrue(math.isfinite(v))

    def test_forward_hits_target_within_5mm(self):
        before = self.kin.tcp(self.raw)
        target = (before[0] - 0.03, before[1], before[2])
        new, err, ok = self.kin.solve_position(self.raw, target)
        self.assertTrue(ok, f"IK failed, err={err*1000:.1f}mm")
        after = self.kin.tcp(new)
        self.assertLess(math.dist(after, target), 0.005)

    def test_angle_raw_roundtrip(self):
        for key, (urdf_name, lname) in A.LEFT_JOINTS.items():
            raw = int(self.kin.cal[lname]["range_min"]) + 100
            angle = self.kin.raw_to_angle(urdf_name, raw)
            back = self.kin.angle_to_raw(urdf_name, angle)
            self.assertAlmostEqual(back, raw, delta=2)


class ControllerTests(unittest.TestCase):
    def test_forward_updates_tcp(self):
        c = A.ArmController()
        before = c.kin.tcp(c.raw)
        out = c.execute(A.parse_command("forward 3cm"))
        self.assertIn("OK", out)
        after = c.kin.tcp(c.raw)
        target = (before[0] - 0.03, before[1], before[2])
        self.assertLess(math.dist(after, target), 0.005)

    def test_rotate_changes_roll_only(self):
        c = A.ArmController()
        before = dict(c.raw)
        c.execute(A.parse_command("rotate cw 15deg"))
        changed = [k for k in before if before[k] != c.raw[k]]
        self.assertEqual(changed, ["left_arm_wrist_roll"])

    def test_home_resets(self):
        c = A.ArmController()
        home = dict(c.raw)
        c.execute(A.parse_command("forward 3cm"))
        c.execute(A.parse_command("home"))
        self.assertEqual(c.raw, home)

    def test_rejects_too_large_move(self):
        c = A.ArmController()
        out = c.execute(A.parse_command("forward 11cm"))
        self.assertIn("拒绝", out)

    def test_gripper_open_close(self):
        c = A.ArmController()
        c.execute(A.parse_command("close"))
        lo = int(c.kin.cal["left_arm_gripper"]["range_min"])
        self.assertEqual(c.raw["left_arm_gripper"], lo)
        c.execute(A.parse_command("open"))
        hi = int(c.kin.cal["left_arm_gripper"]["range_max"])
        self.assertEqual(c.raw["left_arm_gripper"], hi)


if __name__ == "__main__":
    unittest.main(verbosity=2)

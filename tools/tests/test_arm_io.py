"""无真机的左臂契约与安全回归测试。"""
import json
import math
import unittest
from unittest.mock import patch

import arm_io
from arm_io import ArmIO, FakeBus, JOINT_IDS, SafetyError
from arm_lang import INITIAL, Kinematics


class ArmIOTests(unittest.TestCase):
    def setUp(self):
        self.arm = ArmIO(dry_run=True)
        self.arm.connect()
        self.addCleanup(self.arm.close)
        self.clock = 0.0
        def advance(seconds):
            self.clock += seconds
        self.sleep = patch("arm_io.time.sleep", side_effect=advance)
        self.sleep.start()
        self.addCleanup(self.sleep.stop)
        timer = patch("arm_io.time.monotonic", side_effect=lambda: self.clock)
        timer.start()
        self.addCleanup(timer.stop)

    def test_tcp_matches_kinematics(self):
        tcp = self.arm.tcp()
        self.assertTrue(all(math.isfinite(v) for v in tcp))
        self.assertEqual(tcp, Kinematics().tcp(self.arm.read_raw()))

    def test_workspace_rejected_without_motion(self):
        before = self.arm.read_raw()
        with self.assertRaises(SafetyError):
            self.arm.move_to_xyz((0.66, 0, 0.2))
        self.assertEqual(before, self.arm.read_raw())
        self.assertFalse(any(item[1] == "goal" for item in self.arm.bus.history))

    def test_zero_z_rejected(self):
        with self.assertRaises(SafetyError):
            self.arm.move_to_xyz((0, 0, 0))

    def test_large_move_split(self):
        start = self.arm.tcp()
        target = (start[0] - 0.025, start[1], start[2])
        self.arm.max_step = 0.01
        waypoints = []
        raw = self.arm.read_raw()
        def solve(xyz):
            waypoints.append(xyz)
            return raw, 0.0, True
        with patch.object(self.arm, "solve_ik", side_effect=solve), \
             patch.object(self.arm, "move_joints", return_value={"ok": True}):
            self.assertTrue(self.arm.move_to_xyz(target)["ok"])
        self.assertEqual(len(waypoints), 3)
        for a, b in zip([start] + waypoints, waypoints):
            self.assertLessEqual(math.dist(a, b), self.arm.max_step + 1e-12)
        self.assertEqual(waypoints[-1], target)

    def test_overload_mid_motion_releases_all(self):
        bus = self.arm.bus
        original = bus.write
        goals = 0
        def inject(sid, name, value, n=1):
            nonlocal goals
            original(sid, name, value, n)
            if name == "goal":
                goals += 1
                if goals > 12:
                    bus.state[3]["load"] = 900
        bus.write = inject
        name = next(iter(JOINT_IDS))
        target = self.arm.read_raw()
        target[name] += 40
        with self.assertRaises(SafetyError):
            self.arm.move_joints(target)
        self.assertTrue(all(v["torque"] == 0 for v in bus.state.values()))
        self.assertNotEqual(self.arm.read_raw()[name], target[name])

    def test_home_uses_only_six_left_arm_ids(self):
        name = next(iter(JOINT_IDS))
        self.arm.move_joints({name: self.arm.read_raw()[name] + 10})
        self.arm.home()
        pose = json.loads(INITIAL.read_text())["arm1_boardA"]
        self.assertEqual(self.arm.read_raw(), {name: pose[str(sid)] for name, sid in JOINT_IDS.items()})
        self.assertTrue(all(1 <= entry[0] <= 6 for entry in self.arm.bus.history))
        self.assertEqual([s["id"] for s in self.arm.read_state()], list(range(1, 7)))

    def test_close_twice(self):
        self.arm.hold()
        self.arm.close()
        self.arm.close()
        self.assertTrue(self.arm.bus.closed)
        self.assertTrue(all(v["torque"] == 0 for v in self.arm.bus.state.values()))

    def test_ik_solves_a_nearby_point(self):
        base = self.arm.tcp()
        target = (base[0] - 0.03, base[1] - 0.03, base[2] - 0.02)
        raw, error, ok = self.arm.solve_ik(target)
        self.assertTrue(ok, f"err={error*1000:.0f}mm")
        self.assertLess(error, 0.01)
        reached = self.arm.kin.tcp(raw)
        self.assertLess(math.dist(reached, target), 0.012)

    def test_ik_rejects_an_unreachable_point_immediately(self):
        import time
        started = time.monotonic()
        raw, error, ok = self.arm.solve_ik((2.0, 0.0, 0.5))
        self.assertFalse(ok)
        self.assertGreater(error, 1.0)
        self.assertLess(time.monotonic() - started, 0.2)   # 预检直接拒绝，不跑种子

    def test_ik_warm_start_keeps_a_path_fast(self):
        base = self.arm.tcp()
        previous = None
        for step in range(1, 6):
            target = (base[0] - 0.01 * step, base[1] + 0.01 * step, base[2] - 0.006 * step)
            raw, error, ok = self.arm.solve_ik(target)
            self.assertTrue(ok, f"step {step} err={error*1000:.0f}mm")
            if previous is not None:
                self.assertLess(math.dist(self.arm.kin.tcp(raw), target), 0.012)
            previous = raw

    def test_ik_failure_never_sends_goal(self):
        with patch.object(self.arm, "solve_ik", return_value=(self.arm.read_raw(), 0.2, False)):
            result = self.arm.move_to_xyz(self.arm.tcp())
        self.assertFalse(result["ok"])
        self.assertIn("IK", result["reason"])
        self.assertFalse(any(item[1] == "goal" for item in self.arm.bus.history))

    def test_tick_speed_bound(self):
        start = self.arm.read_raw()
        name = next(iter(JOINT_IDS))
        self.arm.move_joints({name: start[name] + 30})
        previous = dict(start)
        by_id = {sid: name for name, sid in JOINT_IDS.items()}
        for sid, reg, value, _ in self.arm.bus.history:
            if reg == "goal":
                key = by_id[sid]
                self.assertLessEqual(abs(value - previous[key]), math.ceil(self.arm.speed * arm_io.DWELL) + 1)
                previous[key] = value

    def test_block_and_register_read_state_agree(self):
        bus = self.arm.bus
        bus.state[3]["load"] = 0x400 | 432
        bus.state[4]["temp"] = 42
        expected = self.arm.read_state()
        seen = []
        def block(sid, instr, params, n):
            self.assertEqual((instr, params, n), (2, [56, 15], 15))
            seen.append(sid)
            data = bytearray(15)
            data[0:2] = bus.read(sid, "pos", 2).to_bytes(2, "little")
            data[4:6] = bus.read(sid, "load", 2).to_bytes(2, "little")
            data[7] = bus.state[sid]["temp"]
            return bytes([255, 255, sid, 17, 0]) + data + bytes([0])
        bus._xfer = block
        self.assertEqual(self.arm.read_state(), expected)
        self.assertEqual(seen, list(range(1, 7)))
        seen.clear()
        with patch.object(bus, "read_byte", side_effect=AssertionError("轮询不读torque")):
            self.arm._check_state()
        self.assertEqual(seen, list(range(1, 7)))

    def test_hold_rejects_outside_soft_limits_without_goal(self):
        bus = self.arm.bus
        bus.state[2]["min"] = bus.state[2]["pos"] + 1
        with self.assertRaisesRegex(SafetyError, "id 2.*软限位.*重标定"):
            self.arm.hold()
        self.assertFalse(any(reg == "goal" for _, reg, _, _ in bus.history))
        self.assertTrue(all(reg == "torque" and value == 0 for _, reg, value, _ in bus.history))
        self.assertTrue(all(v["torque"] == 0 for v in bus.state.values()))

    def test_low_speed_duration_and_exact_target(self):
        name = next(iter(JOINT_IDS))
        start = self.arm.read_raw()[name]
        distance, speed = 20, 20
        before = self.clock
        result = self.arm.move_joints({name: start + distance}, speed=speed)
        elapsed = self.clock - before
        self.assertTrue(result["ok"])
        self.assertLess(abs(elapsed - distance / speed), 0.25 * distance / speed)
        self.assertEqual(self.arm.read_raw()[name], start + distance)
        previous = start
        for sid, reg, value, _ in self.arm.bus.history:
            if sid == JOINT_IDS[name] and reg == "goal":
                self.assertLessEqual(abs(value - previous), math.ceil(speed * arm_io.DWELL) + 1)
                self.assertLessEqual(value, start + distance)
                previous = value

    def test_temperature_and_read_exception_release(self):
        self.arm.hold()
        self.arm.bus.state[2]["temp"] = 51
        with self.assertRaises(SafetyError):
            self.arm.move_joints({})
        self.assertTrue(all(v["torque"] == 0 for v in self.arm.bus.state.values()))

    def test_import_and_construction_do_not_open_serial(self):
        import importlib
        import xlbus
        with patch.object(xlbus, "Bus", side_effect=AssertionError("禁止打开真串口")):
            importlib.import_module("arm_io")
            arm = ArmIO(port="not-a-real-port")
            self.assertFalse(arm.connected)
            self.assertIsNone(arm.bus)

    def test_estop_latches(self):
        self.arm.estop()
        with self.assertRaises(SafetyError):
            self.arm.hold()

    def test_read_exception_preserves_torque_but_motion_releases(self):
        self.arm.hold()
        original = self.arm.bus.read
        def fail(sid, name, n=2):
            if sid == 2:
                raise IOError("模拟读取异常")
            return original(sid, name, n)
        self.arm.bus.read = fail
        with self.assertRaises(IOError):
            self.arm.read_raw()
        self.assertTrue(all(v["torque"] == 1 for v in self.arm.bus.state.values()))
        with self.assertRaises(IOError):
            self.arm.move_joints({})
        self.assertTrue(all(v["torque"] == 0 for v in self.arm.bus.state.values()))


if __name__ == "__main__":
    unittest.main()

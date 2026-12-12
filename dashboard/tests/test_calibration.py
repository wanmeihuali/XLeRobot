#!/usr/bin/env python3
"""Unit tests for the dashboard calibration backend (no hardware needed).

Run with pytest (``PYTHONPATH=dashboard/.pydeps python -m pytest dashboard/tests``)
or with the standard library (``python -m unittest discover -s dashboard/tests``).

Everything runs against :class:`calibration.SimIO`; the real serial bus is
never opened.  The existing repo calibration file is only read, never written
(``sim_export_path`` is redirected into a temporary directory).
"""

from __future__ import annotations

import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

DASH = Path(__file__).resolve().parents[1]
ROOT = DASH.parent
for entry in (DASH, DASH / ".pydeps"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from calibration import (  # noqa: E402
    BOARDS,
    CalibrationError,
    CalibrationService,
    JOINT_ORDER,
    NAME_INFO,
    STEP_NAMES,
    SimIO,
    SafetyAbort,
    clamp,
    decode_homing,
    detect_board,
    encode_homing,
    load_initial_pose,
)

REAL_CAL = ROOT / "calibration" / "lerobot" / "my_xlerobot.json"
WHEELS = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
CONTRACT_MOTOR_KEYS = (
    "name", "board", "id", "kind", "pos", "goal", "homing", "range",
    "limit", "torque", "mode", "load", "temp", "status", "step",
)

JOINT = {
    "left_arm_elbow_flex": {"board": "A", "id": 3},
    "left_arm_gripper": {"board": "A", "id": 6},
    "left_arm_shoulder_pan": {"board": "A", "id": 1},
}


def make_service(tmp: Path, **kwargs) -> CalibrationService:
    """A sim-mode service whose state/export files live under ``tmp``."""
    options = dict(
        sim=True,
        state_path=tmp / "calibration_state.json",
        export_path=REAL_CAL,
        sim_export_path=tmp / "my_xlerobot.sim.json",
        goto_step=20,
        goto_dwell=0.0,
    )
    options.update(kwargs)
    return CalibrationService(**options)


def command(service: CalibrationService, ctype: str, **fields):
    return service.handle({"type": ctype, **fields})


def first_result(messages):
    for message in messages:
        if message.get("type") == "cal.result":
            return message
    return None


def last_state(messages):
    for message in reversed(messages):
        if message.get("type") == "cal.state":
            return message
    return None


def motor_by_name(state, name):
    for motor in state["motors"]:
        if motor["name"] == name:
            return motor
    raise AssertionError(f"{name} is not in the 17-motor table")


class ServiceCase(unittest.TestCase):
    """Base class that gives each test a throw-away temp directory."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        self.service = make_service(self.tmp)

    def tearDown(self):
        self.service.close()
        self._tmp.cleanup()

    def connect(self, board: str = "A"):
        messages = command(self.service, "cal.connect", board=board)
        result = first_result(messages)
        self.assertTrue(result["ok"], result)
        return result


# ---------------------------------------------------------------------------
# homing offset codec
# ---------------------------------------------------------------------------
class HomingCodecTests(unittest.TestCase):

    def test_encode_decode_roundtrip(self):
        for value in (0, 1, -1, 25, -25, 327, -327, 651, -651, 1100, -1100,
                      1794, -1794, 2047, -2047):
            raw = encode_homing(value)
            self.assertTrue(0 <= raw <= 0xFFF, (value, raw))
            self.assertEqual(decode_homing(raw), value, (value, raw))

    def test_sign_magnitude_layout(self):
        # 11 bits, bit 0x800 is the sign bit: |v| = 0x800 + magnitude.
        self.assertEqual(encode_homing(-327), 0x800 | 327)
        self.assertEqual(encode_homing(327), 327)
        self.assertEqual(encode_homing(-1), 0x801)
        self.assertEqual(decode_homing(0x800 | 327), -327)
        self.assertEqual(decode_homing(0x800), 0)          # negative zero
        self.assertEqual(decode_homing(0xFFFF), -2047)     # all bits set
        self.assertEqual(decode_homing(0x7FF), 2047)

    def test_decode_ignores_upper_bits(self):
        self.assertEqual(decode_homing(0x10000 | 123), 123)


# ---------------------------------------------------------------------------
# board detection
# ---------------------------------------------------------------------------
class BoardDetectionTests(unittest.TestCase):

    def test_eight_servos_are_board_a(self):
        self.assertEqual(detect_board([1, 2, 3, 4, 5, 6, 7, 8]), "A")

    def test_nine_servos_are_board_b(self):
        self.assertEqual(detect_board([1, 2, 3, 4, 5, 6, 7, 8, 9]), "B")

    def test_unknown_count_raises(self):
        with self.assertRaises(CalibrationError):
            detect_board([1, 2, 3])


# ---------------------------------------------------------------------------
# connection + 17-motor model
# ---------------------------------------------------------------------------
class ConnectionTests(ServiceCase):

    def test_connect_board_a_lists_17_motors_with_8_live(self):
        result = self.connect("A")
        self.assertEqual(result["board"], "A")
        state = self.service.state()
        self.assertTrue(state["connected"])
        self.assertEqual(state["board"], "A")
        self.assertEqual(state["sim"], True)
        self.assertEqual(len(state["motors"]), 17)
        self.assertEqual(len(state["steps"]), 7)
        self.assertEqual([step["id"] for step in state["steps"]], STEP_NAMES)
        by_name = {motor["name"]: motor for motor in state["motors"]}
        self.assertEqual(set(by_name), set(JOINT_ORDER))
        for motor in state["motors"]:
            for key in CONTRACT_MOTOR_KEYS:
                self.assertIn(key, motor)
            self.assertIn(motor["status"], ("unknown", "calibrated", "draft", "error"))
            self.assertGreaterEqual(motor["step"], 0)
            self.assertLessEqual(motor["step"], 7)
        self.assertEqual(sum(1 for m in state["motors"] if m["online"]), 8)
        for name in BOARDS["A"]["names"].values():
            self.assertTrue(by_name[name]["online"], name)
            self.assertEqual(by_name[name]["board"], "A")
        for name in WHEELS:
            self.assertFalse(by_name[name]["online"])
            self.assertEqual(by_name[name]["board"], "B")
            self.assertEqual(by_name[name]["kind"], "velocity")
        # after a successful connect the "read state" step is done (step >= 1)
        self.assertTrue(all(m["step"] >= 1 for m in state["motors"]
                            if m["board"] == "A"))

    def test_connect_board_b_exposes_velocity_wheels(self):
        self.connect("B")
        state = self.service.state()
        self.assertEqual(state["board"], "B")
        self.assertEqual(sum(1 for m in state["motors"] if m["online"]), 9)
        for name in WHEELS:
            motor = motor_by_name(state, name)
            self.assertTrue(motor["online"])
            self.assertEqual(motor["kind"], "velocity")
            self.assertEqual(motor["mode"], 1)
            self.assertEqual(motor["homing"], 0)
            self.assertEqual(motor["range"], [0, 4095])
        right_arm = motor_by_name(state, "right_arm_elbow_flex")
        self.assertTrue(right_arm["online"])
        self.assertEqual(right_arm["kind"], "position")

    def test_connect_rejects_unknown_board(self):
        messages = command(self.service, "cal.connect", board="Z")
        result = first_result(messages)
        self.assertFalse(result["ok"])
        self.assertIn("board", result["message"])

    def test_get_state_without_connection_still_returns_17_motors(self):
        state = last_state(command(self.service, "cal.get_state"))
        self.assertFalse(state["connected"])
        self.assertIsNone(state["board"])
        self.assertEqual(len(state["motors"]), 17)
        self.assertTrue(all(not motor["online"] for motor in state["motors"]))

    def test_commands_require_a_connection(self):
        result = first_result(command(self.service, "cal.jog", id=6, delta=5))
        self.assertFalse(result["ok"])
        self.assertIn("connect", result["message"])

    def test_unknown_cal_command_is_reported(self):
        messages = command(self.service, "cal.nonsense")
        self.assertEqual(messages[0]["type"], "cal.error")

    def test_disconnect_marks_everything_offline(self):
        self.connect()
        result = first_result(command(self.service, "cal.disconnect"))
        self.assertTrue(result["ok"])
        state = self.service.state()
        self.assertFalse(state["connected"])
        self.assertTrue(all(not motor["online"] for motor in state["motors"]))


# ---------------------------------------------------------------------------
# homing offset writes
# ---------------------------------------------------------------------------
class SetHomingTests(ServiceCase):

    def test_set_homing_writes_register_and_reads_back(self):
        self.connect()
        result = first_result(command(self.service, "cal.set_homing",
                                      id=3, raw=-1200, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["homing"], -1200)
        servo = self.service.io.servos[3]
        self.assertEqual(servo["homing"], -1200)
        # the EEPROM write unlocked the servo and restored the lock
        ops = [op for op in self.service.io.eeprom_ops
               if op["sid"] == 3 and op["name"] == "homing"]
        self.assertEqual(len(ops), 1)
        self.assertEqual(ops[0]["lock_before"], 1)
        self.assertEqual(servo["lock"], 1)
        motor = motor_by_name(self.service.state(refresh=True), "left_arm_elbow_flex")
        self.assertEqual(motor["homing"], -1200)
        self.assertGreaterEqual(motor["step"], 3)
        self.assertEqual(motor["status"], "draft")

    def test_set_homing_requires_confirm(self):
        self.connect()
        result = first_result(command(self.service, "cal.set_homing", id=3, raw=-100))
        self.assertFalse(result["ok"])
        self.assertIn("confirm", result["message"])
        self.assertEqual(self.service.io.servos[3]["homing"],
                         self.service.ref["left_arm_elbow_flex"]["homing_offset"])

    def test_set_homing_readback_mismatch_is_an_error(self):
        self.connect()
        self.service.io.fail_readback = True
        result = first_result(command(self.service, "cal.set_homing",
                                      id=3, raw=-1200, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("readback", result["message"])

    def test_set_homing_rejects_out_of_range_offsets(self):
        self.connect()
        result = first_result(command(self.service, "cal.set_homing",
                                      id=3, raw=5000, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("2047", result["message"])

    def test_set_homing_rejects_wheels(self):
        self.connect("B")
        result = first_result(command(self.service, "cal.set_homing",
                                      id=7, raw=10, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("velocity", result["message"])


# ---------------------------------------------------------------------------
# record / write limits
# ---------------------------------------------------------------------------
class LimitTests(ServiceCase):

    def move(self, sid: int, target: int):
        result = first_result(command(self.service, "cal.goto", id=sid, target=target))
        self.assertTrue(result["ok"], result)

    def test_record_and_write_limits(self):
        self.connect()
        self.move(3, 500)
        result = first_result(command(self.service, "cal.record_limit",
                                      id=3, which="min"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["range"][0], 500)

        # the sim now starts with the reference soft limits, like a calibrated
        # servo; widen them so this test can still drive past the old max
        self.service.io.write_limit(3, "max", 4095)
        self.move(3, 2300)
        result = first_result(command(self.service, "cal.record_limit",
                                      id=3, which="max"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["range"], [500, 2300])

        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=520, max=2280, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["range"], [520, 2280])
        servo = self.service.io.servos[3]
        self.assertEqual((servo["min"], servo["max"]), (520, 2280))
        ops = [(op["name"], op["value"]) for op in self.service.io.eeprom_ops
               if op["sid"] == 3]
        self.assertIn(("min", 520), ops)
        self.assertIn(("max", 2280), ops)

        motor = motor_by_name(self.service.state(refresh=True), "left_arm_elbow_flex")
        self.assertEqual(motor["range"], [520, 2280])
        self.assertEqual(motor["limit"], [520, 2280])
        self.assertEqual(motor["step"], 6)
        self.assertEqual(motor["status"], "calibrated")

        saved = json.loads((self.tmp / "calibration_state.json").read_text())
        joint = saved["joints"]["left_arm_elbow_flex"]
        self.assertEqual(joint["range_draft"], [520, 2280])
        self.assertEqual(joint["step"], 6)
        self.assertEqual(joint["status"], "calibrated")

    def test_write_limits_requires_confirm(self):
        self.connect()
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=100, max=200))
        self.assertFalse(result["ok"])
        self.assertIn("confirm", result["message"])

    def test_write_limits_rejects_collapsed_range(self):
        self.connect()
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=1000, max=1010, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("range", result["message"])

    def test_write_limits_rejects_inverted_range(self):
        self.connect()
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=2000, max=1000, confirm=True))
        self.assertFalse(result["ok"])

    def test_write_limits_inverted_requires_allow_wrap(self):
        self.connect()
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=3700, max=2400, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("allow_wrap", result["message"])

    def test_write_limits_crossing_zero_rehomes_and_remaps(self):
        self.connect()
        # wrist_roll has the widest travel (60..3800); park the endpoints across 0
        span = (2400 - 3700) % 4096           # 2796 counts across register 0
        old_homing = decode_homing(self.service.io.read_homing(5))
        result = first_result(command(self.service, "cal.write_limits",
                                      id=5, min=3700, max=2400,
                                      confirm=True, allow_wrap=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["range"], [40, 40 + span])
        self.assertIn("crossed register 0", result["message"])
        self.assertNotEqual(result["homing"], old_homing)
        servo = self.service.io.servos[5]
        self.assertEqual((servo["min"], servo["max"]), (40, 40 + span))
        motor = motor_by_name(self.service.state(refresh=True), "left_arm_wrist_roll")
        self.assertEqual(motor["range"], [40, 40 + span])
        self.assertEqual(motor["homing"], result["homing"])

    def test_record_limit_allows_a_crossing_zero_range(self):
        self.connect()
        self.move(5, 3700)
        result = first_result(command(self.service, "cal.record_limit", id=5, which="min"))
        self.assertTrue(result["ok"], result)
        self.move(5, 2400)
        result = first_result(command(self.service, "cal.record_limit", id=5, which="max"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["range"], [3700, 2400])
        self.assertTrue(result["wrap"])
        self.assertEqual(result["span"], (2400 - 3700) % 4096)

    def test_write_limits_rejects_implausible_span(self):
        self.connect()
        # 800 -> 100 looks like a 3396-count wrap but the reference travel is 2221
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=800, max=100,
                                      confirm=True, allow_wrap=True))
        self.assertFalse(result["ok"])
        self.assertIn("span", result["message"])

    def test_write_limits_readback_mismatch_is_an_error(self):
        self.connect()
        self.service.io.fail_readback = True
        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=520, max=2280, confirm=True))
        self.assertFalse(result["ok"])
        self.assertIn("readback", result["message"])

    def test_record_limit_rejects_empty_range(self):
        self.connect()
        self.move(3, 800)
        command(self.service, "cal.record_limit", id=3, which="min")
        self.move(3, 800)
        result = first_result(command(self.service, "cal.record_limit",
                                      id=3, which="max"))
        self.assertFalse(result["ok"])
        self.assertIn("range", result["message"])
        # the rejected record must not corrupt the draft
        state = self.service.state()
        motor = motor_by_name(state, "left_arm_elbow_flex")
        self.assertEqual(motor["range"][0], 800)


# ---------------------------------------------------------------------------
# sim initial pose (calibration/initial_pose.json)
# ---------------------------------------------------------------------------
class InitialPoseTests(ServiceCase):

    def test_initial_pose_file_is_parsed(self):
        pose = load_initial_pose()
        self.assertIn("A", pose)
        self.assertIn("B", pose)
        self.assertEqual(pose["A"], {1: 1338, 2: 1229, 3: 2, 4: 1217,
                                     5: 1953, 6: 25, 7: 1641, 8: 1610})
        self.assertEqual(pose["B"], {1: 1414, 2: 1200, 3: 47,
                                     4: 1317, 5: 1951, 6: 24})
        self.assertEqual(set(pose["A"]), set(BOARDS["A"]["names"]))
        self.assertEqual(set(pose["B"]), set(BOARDS["B"]["position"]))

    def test_sim_board_a_starts_at_the_recorded_pose(self):
        self.connect("A")
        state = self.service.state()
        by_name = {motor["name"]: motor for motor in state["motors"]}
        pose = load_initial_pose()["A"]
        for sid, raw in pose.items():
            name = BOARDS["A"]["names"][sid]
            self.assertEqual(by_name[name]["pos"], raw, name)
            lo, hi = by_name[name]["limit"]
            self.assertEqual(by_name[name]["goal"], max(lo, min(hi, raw)), name)

    def test_sim_board_b_starts_at_the_recorded_pose_and_wheels_at_zero(self):
        self.connect("B")
        state = self.service.state()
        by_name = {motor["name"]: motor for motor in state["motors"]}
        pose = load_initial_pose()["B"]
        for sid, raw in pose.items():
            name = BOARDS["B"]["names"][sid]
            self.assertEqual(by_name[name]["pos"], raw, name)
        for wheel in WHEELS:
            self.assertEqual(by_name[wheel]["pos"], 0, wheel)
            self.assertEqual(by_name[wheel]["goal"], 0, wheel)
            self.assertEqual(by_name[wheel]["kind"], "velocity")

    def test_sim_initial_pose_falls_back_to_range_midpoint(self):
        service = make_service(self.tmp)
        try:
            io = SimIO("A", service.ref, initial_pose={})
            elbow_ref = service.ref["left_arm_elbow_flex"]
            midpoint = (elbow_ref["range_min"] + elbow_ref["range_max"]) // 2
            self.assertEqual(io.read_pos(3), midpoint)
            # a partial pose only moves the ids it names
            partial = SimIO("A", service.ref, initial_pose={1: 100})
            self.assertEqual(partial.read_pos(1), 100)
            self.assertEqual(partial.read_pos(3), midpoint)
        finally:
            service.close()

    def test_missing_initial_pose_file_is_not_fatal(self):
        self.assertEqual(load_initial_pose(self.tmp / "does-not-exist.json"), {})
        broken = self.tmp / "broken.json"
        broken.write_text("{}")
        self.assertEqual(load_initial_pose(broken), {})
        # ...and SimIO still works with the midpoint fallback
        service = make_service(self.tmp)
        try:
            io = SimIO("A", service.ref, initial_pose=load_initial_pose(broken).get("A", {}))
            self.assertGreaterEqual(io.read_pos(3), 0)
        finally:
            service.close()

    def test_goto_still_moves_away_from_the_initial_pose(self):
        self.connect("A")
        before = motor_by_name(self.service.state(), "left_arm_elbow_flex")["pos"]
        result = first_result(command(self.service, "cal.goto", id=3, target=1000))
        self.assertTrue(result["ok"], result)
        after = motor_by_name(self.service.state(refresh=True), "left_arm_elbow_flex")["pos"]
        self.assertEqual(after, 1000)
        self.assertNotEqual(before, after)


# ---------------------------------------------------------------------------
# 7-step wizard state machine
# ---------------------------------------------------------------------------
class StepMachineTests(ServiceCase):

    def test_full_wizard_flow_then_reset(self):
        self.connect()
        result = first_result(command(self.service, "cal.torque", id=3, on=True))
        self.assertTrue(result["ok"], result)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["step"], 2)
        self.assertEqual(motor["torque"], 1)

        result = first_result(command(self.service, "cal.set_homing",
                                      id=3, raw=-864, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(motor_by_name(self.service.state(), "left_arm_elbow_flex")["step"], 3)

        first_result(command(self.service, "cal.goto", id=3, target=800))
        result = first_result(command(self.service, "cal.record_limit",
                                      id=3, which="min"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(motor_by_name(self.service.state(), "left_arm_elbow_flex")["step"], 4)

        first_result(command(self.service, "cal.goto", id=3, target=1500))
        result = first_result(command(self.service, "cal.record_limit",
                                      id=3, which="max"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(motor_by_name(self.service.state(), "left_arm_elbow_flex")["step"], 5)

        result = first_result(command(self.service, "cal.write_limits",
                                      id=3, min=820, max=1480, confirm=True))
        self.assertTrue(result["ok"], result)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["step"], 6)
        self.assertEqual(motor["status"], "calibrated")

        result = first_result(command(self.service, "cal.verify", id=3))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["max_error"], 0)
        self.assertEqual(result["range"], [820, 1480])
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["step"], 7)
        self.assertEqual(motor["step_name"], "done")
        self.assertEqual(motor["status"], "calibrated")

        result = first_result(command(self.service, "cal.reset_joint", id=3))
        self.assertTrue(result["ok"], result)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["step"], 0)
        self.assertIsNone(self.service.entries["left_arm_elbow_flex"]["range_draft"])
        self.assertIsNone(self.service.entries["left_arm_elbow_flex"]["homing_draft"])

    def test_step_never_goes_backwards_on_repeat_actions(self):
        self.connect()
        first_result(command(self.service, "cal.torque", id=6, on=True))
        first_result(command(self.service, "cal.set_homing",
                             id=6, raw=-327, confirm=True))
        self.assertEqual(self.service.entries["left_arm_gripper"]["step"], 3)
        first_result(command(self.service, "cal.torque", id=6, on=True))
        self.assertEqual(self.service.entries["left_arm_gripper"]["step"], 3)


# ---------------------------------------------------------------------------
# motion safety
# ---------------------------------------------------------------------------
class DestructiveMotionGuardTests(ServiceCase):

    def test_torque_on_refuses_a_position_outside_limits(self):
        self.connect()
        servo = self.service.io.servos[3]
        servo.update(homing=0, actual=100, min=600, max=700, torque=0)
        result = first_result(command(self.service, "cal.torque", id=3, on=True))
        self.assertFalse(result["ok"])
        self.assertIn("outside limits", result["message"])
        self.assertEqual(servo["torque"], 0)

    def test_goto_refuses_to_power_a_joint_outside_limits(self):
        self.connect()
        servo = self.service.io.servos[3]
        servo.update(homing=0, actual=100, min=600, max=700, torque=0)
        result = first_result(command(self.service, "cal.goto", id=3, target=650))
        self.assertFalse(result["ok"])
        self.assertIn("outside servo limits", result["message"])
        self.assertEqual(servo["torque"], 0)


class MotionTests(ServiceCase):

    def test_jog_enforces_delta_limit(self):
        self.connect()
        result = first_result(command(self.service, "cal.jog", id=6, delta=51))
        self.assertFalse(result["ok"])
        self.assertIn("50", result["message"])
        result = first_result(command(self.service, "cal.jog", id=6, delta=0))
        self.assertFalse(result["ok"])

    def test_jog_moves_by_the_requested_delta(self):
        self.connect()
        servo = self.service.io.servos[6]
        servo["actual"] = (servo["homing"] + 445) % 4096
        before = self.service.io.read_pos(6)
        result = first_result(command(self.service, "cal.jog", id=6, delta=40))
        self.assertTrue(result["ok"], result)
        after = motor_by_name(self.service.state(refresh=True), "left_arm_gripper")["pos"]
        self.assertEqual(after - before, 40)
        self.assertEqual(self.service.io.servos[6]["torque"], 1)

    def test_jog_aborts_on_high_load(self):
        self.connect()
        self.service.io.set_override(6, load=900)
        before = motor_by_name(self.service.state(), "left_arm_gripper")["pos"]
        result = first_result(command(self.service, "cal.jog", id=6, delta=-10))
        self.assertFalse(result["ok"])
        self.assertIn("load", result["message"])
        after = motor_by_name(self.service.state(), "left_arm_gripper")["pos"]
        self.assertEqual(before, after)

    def test_jog_aborts_on_high_temperature(self):
        self.connect()
        self.service.io.set_override(6, temp=55)
        result = first_result(command(self.service, "cal.jog", id=6, delta=10))
        self.assertFalse(result["ok"])
        self.assertIn("temperature", result["message"])

    def test_velocity_wheels_reject_position_commands(self):
        self.connect("B")
        for ctype, fields in (("cal.jog", {"delta": 10}),
                              ("cal.goto", {"target": 100}),
                              ("cal.record_limit", {"which": "min"}),
                              ("cal.write_limits", {"min": 10, "max": 100, "confirm": True}),
                              ("cal.verify", {})):
            result = first_result(command(self.service, ctype, id=7, **fields))
            self.assertFalse(result["ok"], (ctype, result))
            self.assertIn("velocity", result["message"], (ctype, result))

    def test_goto_is_clamped_to_servo_limits(self):
        self.connect()
        first_result(command(self.service, "cal.write_limits",
                             id=3, min=520, max=2280, confirm=True))
        result = first_result(command(self.service, "cal.goto", id=3, target=4095))
        self.assertTrue(result["ok"], result)
        motor = motor_by_name(self.service.state(refresh=True), "left_arm_elbow_flex")
        self.assertEqual(motor["pos"], 2280)

    def test_goto_reports_unknown_servo_id(self):
        self.connect()
        result = first_result(command(self.service, "cal.goto", id=42, target=100))
        self.assertFalse(result["ok"])
        self.assertIn("42", result["message"])

    def test_safety_thresholds(self):
        CalibrationService._check_safety({"load": 400, "temp": 50}, "test")
        with self.assertRaises(SafetyAbort):
            CalibrationService._check_safety({"load": 401, "temp": 50}, "test")
        with self.assertRaises(SafetyAbort):
            CalibrationService._check_safety({"load": 0, "temp": 51}, "test")


# ---------------------------------------------------------------------------
# export
# ---------------------------------------------------------------------------
class ExportTests(ServiceCase):

    def calibrated_service(self):
        self.connect()
        first_result(command(self.service, "cal.set_homing",
                             id=3, raw=-1200, confirm=True))
        first_result(command(self.service, "cal.write_limits",
                             id=3, min=520, max=2280, confirm=True))

    def test_export_has_17_joints_in_lerobot_format(self):
        self.calibrated_service()
        target = self.tmp / "my_xlerobot.sim.json"
        result = first_result(command(self.service, "cal.export", confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["count"], 17)
        self.assertEqual(Path(result["path"]), target)
        self.assertTrue(target.is_file())

        data = json.loads(target.read_text())
        self.assertEqual(len(data), 17)
        self.assertEqual(list(data), JOINT_ORDER)
        for name, entry in data.items():
            self.assertEqual(set(entry),
                             {"id", "drive_mode", "homing_offset",
                              "range_min", "range_max"}, name)
            self.assertIn(entry["id"], (1, 2, 3, 4, 5, 6, 7, 8, 9))
            self.assertEqual(entry["drive_mode"], 0)
            self.assertGreaterEqual(entry["homing_offset"], -2047)
            self.assertLessEqual(entry["homing_offset"], 2047)
            self.assertGreaterEqual(entry["range_min"], 0)
            self.assertLessEqual(entry["range_min"], entry["range_max"])
            self.assertLessEqual(entry["range_max"], 4095)

        elbow = data["left_arm_elbow_flex"]
        self.assertEqual(elbow["id"], 3)
        self.assertEqual(elbow["homing_offset"], -1200)
        self.assertEqual((elbow["range_min"], elbow["range_max"]), (520, 2280))

        wheels = [data[name] for name in WHEELS]
        for entry in wheels:
            self.assertEqual(entry["homing_offset"], 0)
            self.assertEqual((entry["range_min"], entry["range_max"]), (0, 4095))
        self.assertEqual(data["base_left_wheel"]["id"], 7)
        self.assertEqual(data["base_right_wheel"]["id"], 9)
        # untouched joints keep the values from the repo calibration file
        reference = json.loads(REAL_CAL.read_text())
        self.assertEqual(data["left_arm_shoulder_pan"]["homing_offset"],
                         reference["left_arm_shoulder_pan"]["homing_offset"])

    def test_sim_export_does_not_touch_the_real_calibration_file(self):
        before = REAL_CAL.read_bytes()
        self.connect()
        result = first_result(command(self.service, "cal.export", confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertIn("sim", result["message"].lower())
        sim_path = Path(result["path"])
        self.assertEqual(sim_path, self.tmp / "my_xlerobot.sim.json")
        self.assertTrue(sim_path.is_file())
        self.assertEqual(len(json.loads(sim_path.read_text())), 17)
        self.assertEqual(REAL_CAL.read_bytes(), before)

    def test_export_requires_confirm(self):
        self.connect()
        result = first_result(command(self.service, "cal.export"))
        self.assertFalse(result["ok"])
        self.assertIn("confirm", result["message"])

    def test_export_marks_joints_calibrated(self):
        self.calibrated_service()
        first_result(command(self.service, "cal.export", confirm=True))
        for name in JOINT_ORDER:
            self.assertEqual(self.service.entries[name]["status"], "calibrated", name)

    def test_export_rejects_a_path_override(self):
        self.calibrated_service()
        evil = self.tmp / "evil.json"
        result = first_result(command(self.service, "cal.export",
                                      confirm=True, path=str(evil)))
        self.assertFalse(result["ok"])
        self.assertIn("path", result["message"])
        self.assertFalse(evil.exists())


# ---------------------------------------------------------------------------
# persistence
# ---------------------------------------------------------------------------
class PersistenceTests(ServiceCase):

    def test_state_file_roundtrip(self):
        self.connect()
        first_result(command(self.service, "cal.set_homing",
                             id=1, raw=-1100, confirm=True))
        self.assertTrue((self.tmp / "calibration_state.json").is_file())
        saved = json.loads((self.tmp / "calibration_state.json").read_text())
        self.assertEqual(saved["version"], 2)
        self.assertEqual(set(saved["joints"]), set(JOINT_ORDER))
        self.assertEqual(saved["joints"]["left_arm_shoulder_pan"]["step"], 3)
        self.assertEqual(saved["joints"]["left_arm_shoulder_pan"]["homing_draft"], -1100)

        reloaded = make_service(self.tmp)
        try:
            entry = reloaded.entries["left_arm_shoulder_pan"]
            self.assertEqual(entry["step"], 3)
            self.assertEqual(entry["homing_draft"], -1100)
            self.assertFalse(reloaded.connected)
            self.assertEqual(len(reloaded.state()["motors"]), 17)
        finally:
            reloaded.close()

    def test_corrupt_state_file_is_ignored(self):
        (self.tmp / "calibration_state.json").write_text("{not json")
        service = make_service(self.tmp)
        try:
            self.assertEqual(service.entries["left_arm_gripper"]["step"], 0)
        finally:
            service.close()


# ---------------------------------------------------------------------------
# motor push payload (2 Hz cal.motors)
# ---------------------------------------------------------------------------
class MotorsPayloadTests(ServiceCase):

    def test_payload_shape(self):
        self.connect()
        payload = self.service.motors_payload()
        self.assertEqual(payload["type"], "cal.motors")
        self.assertTrue(payload["connected"])
        self.assertEqual(payload["board"], "A")
        self.assertEqual(len(payload["motors"]), 17)
        self.assertEqual(payload["safety"]["jog_max_delta"], 50)
        self.assertEqual(payload["safety"]["load_stop"], 400)
        self.assertEqual(payload["safety"]["temp_abort"], 50)
        self.assertIn("ts", payload)

    def test_poll_refreshes_the_cached_positions(self):
        self.connect()
        before = motor_by_name(self.service.state(), "left_arm_gripper")["pos"]
        self.service.io.set_torque(6, 1)
        self.service.io.write_goal(6, before + 120)
        self.assertTrue(self.service.poll())
        after = motor_by_name(self.service.state(), "left_arm_gripper")["pos"]
        self.assertEqual(after, before + 120)

    def test_motor_snapshot_is_a_copy(self):
        self.connect()
        motors = self.service.motors()
        motors[0]["pos"] = -999
        state = self.service.state()
        self.assertNotEqual(state["motors"][0]["pos"], -999)


# ---------------------------------------------------------------------------
# ramp timeout robustness (QA report section 2.4)
# ---------------------------------------------------------------------------
class SlowSimIO(SimIO):
    """SimIO whose feedback takes ~``tick_seconds`` and follows the goal slowly.

    ``catch_up`` is how many counts the reported position moves towards the
    current goal per feedback read; ``catch_up=0`` models a joint that is
    completely stuck (e.g. unpowered or pressing into a stop).
    """

    def __init__(self, board, ref, tick_seconds=0.09, catch_up=20):
        super().__init__(board, ref)
        self.tick_seconds = float(tick_seconds)
        self.catch_up = int(catch_up)

    def read_state(self, sid):
        time.sleep(self.tick_seconds)   # a loaded machine's "30 ms" tick
        with self.lock:
            servo = self._servo(sid)
            if servo["kind"] == "position" and servo["torque"] and self.catch_up:
                goal = clamp(int(servo["goal"]), int(servo["min"]), int(servo["max"]))
                desired = (goal + int(servo["homing"])) % 4096
                actual = int(servo["actual"])
                delta = ((desired - actual + 2048) % 4096) - 2048
                actual = (actual + clamp(delta, -self.catch_up, self.catch_up)) % 4096
                servo["actual"] = actual
            return {
                "pos": self._reported(servo),
                "load": int(servo["overrides"].get("load", servo["load"])),
                "temp": int(servo["overrides"].get("temp", servo["temp"])),
            }


class DeadbandSimIO(SimIO):
    """SimIO that always stops ``deadband`` counts short of the goal."""

    def __init__(self, board, ref, deadband=15):
        super().__init__(board, ref)
        self.deadband = int(deadband)

    def read_state(self, sid):
        state = super().read_state(sid)
        state["pos"] = clamp(int(state["pos"]) - self.deadband, 0, 4095)
        return state


class RampRobustnessTests(ServiceCase):

    def slow_service(self, catch_up=20, tick_seconds=0.09, **kwargs):
        """Connect a sim service then swap in a slow fake bus."""
        self.service.close()
        options = dict(goto_step=10, goto_dwell=0.0, stall_window=3.0)
        options.update(kwargs)
        service = make_service(self.tmp, **options)
        result = first_result(service.handle({"type": "cal.connect", "board": "A"}))
        self.assertTrue(result["ok"], result)
        service.io = SlowSimIO("A", service.ref,
                               tick_seconds=tick_seconds, catch_up=catch_up)
        self.service = service
        return service

    def test_goto_480_counts_succeeds_with_90ms_slow_feedback(self):
        """QA 2.4: 480 counts used to hit the 4x distance/rate budget."""
        service = self.slow_service(catch_up=20, tick_seconds=0.09, stall_window=3.0)
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        target = start + 480
        started = time.monotonic()
        result = first_result(command(service, "cal.goto", id=3, target=target))
        elapsed = time.monotonic() - started
        final = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        self.assertTrue(result["ok"], result)
        # ~48 ticks x 90 ms == slow machine, far beyond the old 4x budget
        # (this box makes time.sleep() up to 3x longer, so only bound loosely)
        self.assertGreater(elapsed, 2.0, "the fake bus was not actually slow")
        self.assertLess(elapsed, 30.0)
        self.assertLessEqual(abs(final - target), 20)
        self.assertNotIn("timeout", result["message"])

    def test_completely_stuck_joint_aborts_with_no_progress_watchdog(self):
        """A joint that never follows its goal must fail fast, not hang."""
        service = self.slow_service(catch_up=0, tick_seconds=0.09, stall_window=2.5)
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        started = time.monotonic()
        result = first_result(command(service, "cal.goto", id=3,
                                      target=start + 480))
        elapsed = time.monotonic() - started
        self.assertFalse(result["ok"])
        self.assertIn("stalled", result["message"])
        self.assertIn("no position change", result["message"])
        # watchdog 2.5 s + a couple of slow ticks + state refresh; never hangs
        self.assertGreaterEqual(elapsed, 2.0)
        self.assertLess(elapsed, 10.0)

    def test_arrival_tolerance_accepts_servo_deadband(self):
        """A servo that parks inside its deadband is not a tracking error."""
        self.service.close()
        service = make_service(self.tmp, goto_step=40, goto_dwell=0.0)
        result = first_result(service.handle({"type": "cal.connect", "board": "A"}))
        self.assertTrue(result["ok"], result)
        service.io = DeadbandSimIO("A", service.ref, deadband=15)
        self.service = service
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        result = first_result(command(service, "cal.goto", id=3, target=start + 480))
        self.assertTrue(result["ok"], result)
        final = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        self.assertEqual(abs(final - (start + 480)), 15)

    def test_arrival_tolerance_formula(self):
        self.assertEqual(CalibrationService._arrival_tolerance(1110, 1590), 20)
        self.assertEqual(CalibrationService._arrival_tolerance(0, 4095), 20)
        self.assertEqual(CalibrationService._arrival_tolerance(500, 510), 20)

    def test_jog_still_obeys_delta_limit_and_safety(self):
        """The watchdog rewrite must not weaken the jog safety rails."""
        service = self.slow_service(catch_up=20, tick_seconds=0.02, stall_window=3.0)
        result = first_result(command(service, "cal.jog", id=6, delta=51))
        self.assertFalse(result["ok"])
        self.assertIn("50", result["message"])
        service.io.set_override(6, load=900)
        result = first_result(command(service, "cal.jog", id=6, delta=10))
        self.assertFalse(result["ok"])
        self.assertIn("load", result["message"])


# ---------------------------------------------------------------------------
# E-STOP / cal.abort (review P1-1)
# ---------------------------------------------------------------------------
class AbortTests(ServiceCase):

    def slow_service(self, catch_up=2, tick_seconds=0.02, **kwargs):
        self.service.close()
        options = dict(goto_step=10, goto_dwell=0.0, stall_window=3.0)
        options.update(kwargs)
        service = make_service(self.tmp, **options)
        result = first_result(service.handle({"type": "cal.connect", "board": "A"}))
        self.assertTrue(result["ok"], result)
        service.io = SlowSimIO("A", service.ref,
                               tick_seconds=tick_seconds, catch_up=catch_up)
        self.service = service
        return service

    @staticmethod
    def start_goto(service, sid, target):
        results = []

        def worker():
            results.append(first_result(
                command(service, "cal.goto", id=sid, target=target)))

        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        return thread, results

    def test_abort_stops_a_running_goto(self):
        service = self.slow_service(catch_up=2, tick_seconds=0.01)
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        target = start + 480
        thread, results = self.start_goto(service, 3, target)
        time.sleep(0.3)
        self.assertIsNotNone(service.motors_payload()["safety"]["moving"])

        started = time.monotonic()
        abort_result = first_result(command(service, "cal.abort"))
        abort_latency = time.monotonic() - started
        self.assertTrue(abort_result["ok"], abort_result)
        self.assertIn("E-STOP", abort_result["message"])
        self.assertLess(abort_latency, 1.0, "cal.abort blocked behind the ramp")

        thread.join(timeout=8)
        self.assertFalse(thread.is_alive(), "ramp did not stop after cal.abort")
        self.assertEqual(len(results), 1)
        self.assertFalse(results[0]["ok"])
        self.assertIn("aborted by E-STOP", results[0]["message"])

        stopped = motor_by_name(service.state(refresh=True),
                                "left_arm_elbow_flex")["pos"]
        self.assertLess(stopped, target - 20, "aborted goto still reached the target")
        time.sleep(0.3)
        later = motor_by_name(service.state(refresh=True),
                              "left_arm_elbow_flex")["pos"]
        self.assertEqual(later, stopped, "joint kept moving after the abort")
        self.assertEqual(service.io.servos[3]["torque"], 0,
                         "abort must release the moving joint's torque")

    def test_new_goto_works_after_abort(self):
        service = self.slow_service(catch_up=10, tick_seconds=0.005, goto_step=40)
        first_result(command(service, "cal.abort"))   # abort while idle
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        result = first_result(command(service, "cal.goto", id=3, target=start + 100))
        self.assertTrue(result["ok"], result)
        final = motor_by_name(service.state(refresh=True),
                              "left_arm_elbow_flex")["pos"]
        self.assertLessEqual(abs(final - (start + 100)), 20)

    def test_abort_when_idle_releases_torque_without_confirm(self):
        self.connect("A")
        first_result(command(self.service, "cal.torque", ids=[3], on=True))
        self.assertEqual(self.service.io.servos[3]["torque"], 1)
        result = first_result(command(self.service, "cal.abort"))
        self.assertTrue(result["ok"], result)
        self.assertIn("torque released", result["message"])
        for sid in BOARDS["A"]["names"]:
            self.assertEqual(self.service.io.servos[sid]["torque"], 0, sid)

    def test_abort_without_connection_is_safe(self):
        result = first_result(command(self.service, "cal.abort"))
        self.assertTrue(result["ok"])
        self.assertIn("no servo board connected", result["message"])

    def test_poll_skips_while_ramp_is_running(self):
        # fewer, slower ticks: still clearly "mid-ramp" when poll() is called
        service = self.slow_service(catch_up=20, tick_seconds=0.005, goto_step=40)
        start = motor_by_name(service.state(), "left_arm_elbow_flex")["pos"]
        thread, results = self.start_goto(service, 3, start + 480)
        time.sleep(0.2)
        self.assertFalse(service.poll(), "poll must not sweep the bus mid-ramp")
        thread.join(timeout=8)
        self.assertFalse(thread.is_alive())
        self.assertTrue(results[0]["ok"], results[0])
        self.assertTrue(service.poll(), "poll resumes after the ramp")


# ---------------------------------------------------------------------------
# set_mode hardening (review P2-2)
# ---------------------------------------------------------------------------
class SetModeTests(ServiceCase):

    def test_set_mode_requires_confirm(self):
        self.connect("A")
        result = first_result(command(self.service, "cal.set_mode", id=6, mode=1))
        self.assertFalse(result["ok"])
        self.assertIn("confirm", result["message"])
        self.assertEqual(self.service.io.servos[6]["mode"], 0)

    def test_set_mode_releases_torque_and_reads_back(self):
        self.connect("A")
        servo = self.service.io.servos[6]
        servo["actual"] = (servo["homing"] + 445) % 4096
        first_result(command(self.service, "cal.torque", ids=[6], on=True))
        self.assertEqual(self.service.io.servos[6]["torque"], 1)
        result = first_result(command(self.service, "cal.set_mode",
                                      id=6, mode=1, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.service.io.servos[6]["mode"], 1)
        self.assertEqual(self.service.io.servos[6]["torque"], 0)
        self.assertIn("torque released", result["message"])
        self.assertEqual(result["torque"], 0)


# ---------------------------------------------------------------------------
# write_limits order / rollback (review P2-6)
# ---------------------------------------------------------------------------
class WriteLimitsOrderTests(ServiceCase):

    def setUp(self):
        super().setUp()
        self.connect("A")

    def ops(self):
        return [(op["name"], op["value"]) for op in self.service.io.eeprom_ops
                if op["sid"] == 3]

    def write(self, lo, hi):
        return first_result(command(self.service, "cal.write_limits",
                                    id=3, min=lo, max=hi, confirm=True))

    def test_shift_up_writes_max_before_min(self):
        self.assertTrue(self.write(100, 1000)["ok"])
        seen = len(self.ops())
        result = self.write(200, 1500)
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.ops()[seen:], [("max", 1500), ("min", 200)])
        self.assertEqual((self.service.io.servos[3]["min"],
                          self.service.io.servos[3]["max"]), (200, 1500))

    def test_shift_down_writes_min_before_max(self):
        self.assertTrue(self.write(2000, 3900)["ok"])
        seen = len(self.ops())
        result = self.write(1500, 3000)
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.ops()[seen:], [("min", 1500), ("max", 3000)])

    def test_partial_write_failure_rolls_back_to_old_limits(self):
        self.assertTrue(self.write(100, 1000)["ok"])
        seen = len(self.ops())
        self.service.io.fail_write_once = "max"   # shift up: max goes first
        result = self.write(200, 1500)
        self.assertFalse(result["ok"])
        self.assertIn("rollback restored", result["message"])
        servo = self.service.io.servos[3]
        self.assertEqual((servo["min"], servo["max"]), (100, 1000))
        rollback_ops = self.ops()[seen:]
        self.assertIn(("max", 1000), rollback_ops)
        self.assertIn(("min", 100), rollback_ops)


# ---------------------------------------------------------------------------
# server-side hardening: /ws Origin + E-STOP wiring (review P1-1 / P2-4)
# ---------------------------------------------------------------------------
class ServerSecurityTests(unittest.TestCase):

    def test_ws_origin_policy(self):
        import server  # noqa: PLC0415 - dashboard package, fast enough

        allowed = server._ws_origin_allowed
        for origin in (None, "", "http://127.0.0.1:8092",
                       "http://localhost:3000", "http://[::1]:8080",
                       "http://127.0.0.1"):
            self.assertTrue(allowed(origin), origin)
        for origin in ("http://evil.example.com", "https://127.0.0.1.evil.com",
                       "null", "file:///tmp/page.html"):
            self.assertFalse(allowed(origin), origin)

    def test_estop_command_also_aborts_calibration(self):
        import asyncio  # noqa: PLC0415
        import server  # noqa: PLC0415

        service = server.Service(demo=True, cameras={}, port1=None, port2=None,
                                 robot_id="my_xlerobot", cal_sim=True)
        try:
            async def scenario():
                connected = await service.handle(
                    {"type": "cal.connect", "board": "A"})
                self.assertTrue(any(m.get("type") == "cal.result" and m.get("ok")
                                    for m in connected), connected)
                return await service.handle({"type": "estop"})

            messages = asyncio.run(scenario())
            self.assertTrue(service.cal._abort.is_set())
            abort_messages = [m for m in messages if m.get("action") == "abort"]
            self.assertTrue(abort_messages, messages)
            self.assertTrue(abort_messages[0]["ok"], abort_messages)
        finally:
            service.cal.close()


# ---------------------------------------------------------------------------
# v2: hand-push record -> preview -> apply
# ---------------------------------------------------------------------------
class RecordFlowTests(ServiceCase):
    """The two-mark flow: no centring, no jogging, offsets derived from the span."""

    def push(self, sid: int, pos: int) -> int:
        """Pretend the operator pushed the joint to ``pos`` by hand."""
        return self.service.io.push(sid, int(pos))

    def begin(self, sid: int):
        return first_result(command(self.service, "cal.record_begin", id=sid))

    def mark(self, sid: int):
        return first_result(command(self.service, "cal.record_mark", id=sid))

    def sweep(self, sid: int, first: int, second: int):
        self.push(sid, first)
        self.assertTrue(self.begin(sid)["ok"])
        self.assertTrue(self.mark(sid)["ok"])
        self.push(sid, second)
        return self.mark(sid)

    def test_two_marks_produce_a_preview(self):
        self.connect()
        result = self.sweep(3, 8, 2218)
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["marks"], 2)
        preview = result["preview"]
        self.assertEqual(preview["span"], 2210)
        self.assertEqual(preview["low"], 8)
        self.assertEqual(preview["high"], 2218)
        self.assertEqual(preview["new"]["range"], [40, 2250])
        self.assertEqual(preview["new"]["homing"], -896)
        self.assertEqual(preview["old"]["range"], [0, 2221])
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["status"], "draft")
        self.assertEqual(motor["label"], "待写入")
        self.assertIsNotNone(motor["measure"])

    def test_record_releases_the_whole_arm_but_not_the_head(self):
        self.connect("A")
        for sid in range(1, 9):
            self.service.io.set_torque(sid, 1)
        self.assertTrue(self.begin(3)["ok"])
        # the whole arm goes limp: the wrist cannot reach its stops otherwise
        for sid in (1, 2, 4, 5, 6):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 0, sid)
        self.assertEqual(self.service.io.read_byte(3, "torque"), 0)
        # the head is mechanically independent of the arm and keeps holding
        for sid in (7, 8):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 1, sid)

    def test_second_mark_reholds_the_arm_at_its_current_pose(self):
        self.connect()
        self.push(3, 8)
        self.assertTrue(self.begin(3)["ok"])
        self.assertTrue(self.mark(3)["ok"])
        self.push(3, 2218)
        self.assertTrue(self.mark(3)["ok"])
        for sid in range(1, 7):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 1, sid)
            self.assertEqual(self.service.io.read_goal(sid),
                             self.service.io.read_pos(sid), sid)

    def test_head_recording_releases_only_the_head_joint(self):
        self.connect("A")
        for sid in range(1, 9):
            self.service.io.set_torque(sid, 1)
        self.assertTrue(self.begin(7)["ok"])
        self.assertEqual(self.service.io.read_byte(7, "torque"), 0)
        for sid in (1, 2, 3, 4, 5, 6, 8):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 1, sid)

    def test_board_b_recording_leaves_the_wheels_alone(self):
        self.connect("B")
        for sid in range(1, 10):
            self.service.io.set_torque(sid, 1)
        self.assertTrue(self.begin(3)["ok"])
        for sid in (1, 2, 4, 5, 6):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 0, sid)
        for sid in (7, 8, 9):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 1, sid)

    def test_mark_without_begin_is_rejected(self):
        self.connect()
        result = self.mark(3)
        self.assertFalse(result["ok"])
        self.assertIn("no recording", result["message"])

    def test_tiny_span_is_rejected(self):
        self.connect()
        self.push(3, 1000)
        self.assertTrue(self.begin(3)["ok"])
        self.assertTrue(self.mark(3)["ok"])
        self.push(3, 1005)
        result = self.mark(3)
        self.assertFalse(result["ok"])
        self.assertIn("too small", result["message"])
        # a rejected measurement must not leave a half-open recording
        self.assertIsNone(self.service._recording)

    def test_wrap_across_the_seam_is_unwrapped(self):
        self.connect()
        result = self.sweep(5, 4000, 200)
        self.assertTrue(result["ok"], result)
        preview = result["preview"]
        self.assertTrue(preview["wrap"])
        self.assertEqual(preview["low"], 4000)
        self.assertEqual(preview["high"], 200)
        self.assertEqual(preview["span"], 296)

    def test_apply_writes_homing_and_limits_then_verifies(self):
        self.connect()
        preview = self.sweep(3, 8, 2218)["preview"]
        result = first_result(command(self.service, "cal.apply", id=3, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["verified"], result)
        self.assertEqual(result["homing"], preview["new"]["homing"])
        self.assertEqual(result["range"], preview["new"]["range"])
        self.assertEqual(decode_homing(self.service.io.read_homing(3)),
                         result["homing"])
        self.assertEqual(self.service.io.read_limit(3, "min"), result["range"][0])
        self.assertEqual(self.service.io.read_limit(3, "max"), result["range"][1])
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["label"], "本次已验")
        self.assertTrue(motor["verified_session"])
        self.assertIsNone(motor["measure"])

    def test_apply_requires_confirm(self):
        self.connect()
        self.sweep(3, 8, 2218)
        result = first_result(command(self.service, "cal.apply", id=3))
        self.assertFalse(result["ok"])
        self.assertIn("confirm", result["message"])

    def test_apply_rolls_back_homing_when_limits_fail(self):
        self.connect()
        self.sweep(3, 8, 2218)
        old_homing = self.service.io.read_homing(3)
        old_limits = [self.service.io.read_limit(3, "min"),
                      self.service.io.read_limit(3, "max")]
        self.service.io.fail_write_once = "min"
        result = first_result(command(self.service, "cal.apply", id=3, confirm=True))
        self.assertFalse(result["ok"])
        self.assertEqual(self.service.io.read_homing(3), old_homing)
        self.assertEqual([self.service.io.read_limit(3, "min"),
                          self.service.io.read_limit(3, "max")], old_limits)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertNotEqual(motor["label"], "本次已验")

    def test_cancel_clears_the_draft(self):
        self.connect()
        preview = self.sweep(3, 8, 2218)["preview"]
        self.assertEqual(preview["span"], 2210)
        self.assertTrue(self.begin(3)["ok"])
        result = first_result(command(self.service, "cal.record_cancel", id=3))
        self.assertTrue(result["ok"], result)
        for sid in range(1, 7):
            self.assertEqual(self.service.io.read_byte(sid, "torque"), 1, sid)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertIsNone(motor["measure"])
        self.assertNotEqual(motor["status"], "draft")

    def test_replay_reports_zero_error_in_sim(self):
        self.connect()
        self.sweep(3, 8, 2218)
        first_result(command(self.service, "cal.apply", id=3, confirm=True))
        result = first_result(command(self.service, "cal.replay", id=3))
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["verified"], result)
        self.assertEqual(result["max_error"], 0)

    def test_apply_walks_the_joint_back_inside_before_writing_limits(self):
        self.connect()
        self.sweep(3, 8, 2218)
        # the operator nudged the joint past the recorded end after marking
        self.push(3, 2210)
        result = first_result(command(self.service, "cal.apply", id=3, confirm=True))
        self.assertTrue(result["ok"], result)
        lo, hi = result["range"]
        pos = self.service.io.read_pos(3)
        self.assertTrue(lo <= pos <= hi, (pos, lo, hi))

    def test_apply_holds_a_joint_resting_outside_its_limits(self):
        self.connect()
        # the gripper's recorded travel is 40..1458; it rests closed at 25.
        # Holding it must not snap it to the old min.
        preview = self.sweep(3, 8, 2218)["preview"]
        self.assertEqual(preview["span"], 2210)
        self.assertEqual(self.service.io.read_byte(6, "torque"), 1)
        self.assertEqual(self.service.io.read_goal(6), 25)
        result = first_result(command(self.service, "cal.apply", id=3, confirm=True))
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["verified"], result)
        # releasing the joint puts the widened limits back
        first_result(command(self.service, "cal.torque", id=6, on=False))
        self.assertEqual(self.service.io.read_byte(6, "torque"), 0)
        self.assertEqual(self.service.io.read_limit(6, "min"), 40)
        self.assertEqual(self.service.io.read_limit(6, "max"), 1458)

    def test_abort_restores_limits_widened_to_hold_a_joint(self):
        self.connect()
        self.sweep(3, 8, 2218)   # the gripper rests at 25, below its min of 40
        self.assertEqual(self.service.io.read_byte(6, "torque"), 1)
        self.assertEqual(self.service.io.read_limit(6, "min"), 25)
        first_result(command(self.service, "cal.abort"))
        self.assertEqual(self.service.io.read_byte(6, "torque"), 0)
        self.assertEqual(self.service.io.read_limit(6, "min"), 40)

    def test_disconnect_restores_limits_widened_to_hold_a_joint(self):
        self.connect()
        self.sweep(3, 8, 2218)
        io = self.service.io
        first_result(command(self.service, "cal.disconnect"))
        self.assertEqual(io.read_limit(6, "min"), 40)

    def test_begin_takes_over_a_stale_recording(self):
        self.connect()
        for sid in range(1, 9):
            self.service.io.set_torque(sid, 1)
        # first recording: head joint, so only id 7 is limp
        self.assertTrue(self.begin(7)["ok"])
        self.assertEqual(self.service.io.read_byte(7, "torque"), 0)
        # a second begin (arm scope) must not dead-end on "already recording"
        # and must not leave the head limp: the two release scopes differ.
        result = self.begin(3)
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.service._recording["sid"], 3)
        self.assertEqual(self.service.io.read_byte(7, "torque"), 1)
        self.assertEqual(self.service.io.read_byte(3, "torque"), 0)

    def test_reverify_restores_the_soft_limits(self):
        self.connect()
        self.sweep(3, 8, 2218)
        first_result(command(self.service, "cal.apply", id=3, confirm=True))
        before = [self.service.io.read_limit(3, "min"),
                  self.service.io.read_limit(3, "max")]
        result = first_result(command(self.service, "cal.reverify", id=3, confirm=True))
        # the sim has no physical stop, so it cannot find one -- but the soft
        # limits must always come back whatever happens
        self.assertFalse(result["ok"])
        self.assertEqual(result["verdict"], "unknown")
        self.assertEqual([self.service.io.read_limit(3, "min"),
                          self.service.io.read_limit(3, "max")], before)


class ValidityTests(ServiceCase):
    """Layer 1/2 of the "is this calibration still valid?" design."""

    def test_mark_mechanical_marks_position_joints_stale(self):
        self.connect()
        result = first_result(command(self.service, "cal.mark_mechanical",
                                      note="换过腕部相机"))
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["count"], 14)
        state = self.service.state()
        for motor in state["motors"]:
            if motor["kind"] == "velocity":
                self.assertIsNone(motor["stale_reason"])
                continue
            self.assertEqual(motor["stale_reason"], "换过腕部相机")
            self.assertEqual(motor["label"], "可能失效")

    def test_preflight_reports_eeprom_drift(self):
        self.connect()
        self.service.io.write_homing(3, -800)      # 64 counts away from the file
        result = first_result(command(self.service, "cal.preflight"))
        self.assertTrue(result["ok"], result)
        self.assertFalse(result["preflight"]["ok"])
        names = [issue["name"] for issue in result["preflight"]["issues"]]
        self.assertIn("left_arm_elbow_flex", names)
        motor = motor_by_name(self.service.state(), "left_arm_elbow_flex")
        self.assertEqual(motor["drift"]["homing"], 64)
        self.assertEqual(motor["label"], "有漂移")

    def test_verified_state_is_not_restored_after_restart(self):
        self.connect()
        self.sweep_apply()
        saved = json.loads((self.tmp / "calibration_state.json").read_text())
        self.assertIsNotNone(saved["joints"]["left_arm_elbow_flex"]["verified_at"])
        reloaded = make_service(self.tmp)
        try:
            motor = motor_by_name(reloaded.state(), "left_arm_elbow_flex")
            self.assertFalse(motor["verified_session"])
            self.assertNotEqual(motor["label"], "本次已验")
        finally:
            reloaded.close()

    def test_sim_uses_its_own_state_file(self):
        service = CalibrationService(sim=True, export_path=REAL_CAL,
                                     sim_export_path=self.tmp / "sim.json")
        try:
            self.assertEqual(service.state_path.name, "calibration_state.sim.json")
        finally:
            service.state_path = self.tmp / "unused.json"
            service.close()

    def sweep_apply(self):
        self.service.io.push(3, 8)
        first_result(command(self.service, "cal.record_begin", id=3))
        first_result(command(self.service, "cal.record_mark", id=3))
        self.service.io.push(3, 2218)
        first_result(command(self.service, "cal.record_mark", id=3))
        return first_result(command(self.service, "cal.apply", id=3, confirm=True))


if __name__ == "__main__":
    unittest.main(verbosity=2)

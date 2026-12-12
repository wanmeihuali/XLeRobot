#!/usr/bin/env python3
"""Calibration service for the XLeRobot bring-up dashboard.

One servo board at a time -- A = left arm + head (8 servos, ids 1-8) or
B = right arm + omni base (9 servos, ids 1-9).  The service keeps a full
17-motor model: the connected board is read live from the bus, the board that
is not connected is shown from the last exported LeRobot calibration file, so
the UI always has a complete table.

Protocol / register knowledge is borrowed from ``tools/auto_calibrate.py`` and
``tools/xlbus.py``:

  * position 56, goal 42, homing 31 (11-bit sign-magnitude), min 9 / max 11,
    torque 40, mode 33, lock 55 (0x37), load 60, temperature 63
  * an EEPROM write means: Lock=0 -> write -> Lock=<previous> -> read back and
    compare; a mismatch raises, it is never silently accepted.

Safety rails (CALIBRATION_3D_PLAN.md section 1.6):

  * writes that touch EEPROM (homing offset, position limits) require
    ``confirm: true`` and are read back;
  * jog accepts at most ``JOG_MAX_DELTA`` counts and ramps in ``JOG_STEP``
    count steps every ``JOG_DWELL`` seconds;
  * before and during every ramp ``load > LOAD_STOP`` or
    ``temperature > TEMP_ABORT`` aborts the motion;
  * :meth:`CalibrationService.handle` never raises: every failure becomes a
    ``cal.result ok:false`` (unexpected ones also ``cal.error``).

Nothing in this module is asyncio-aware on purpose.  ``server.py`` calls
:meth:`CalibrationService.handle` through ``asyncio.to_thread`` so the event
loop and the 2 Hz ``cal.motors`` push stay responsive during a slow ramp.
"""

from __future__ import annotations

import json
import logging
import os
import sys
import threading
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
TOOLS = ROOT / "tools"
LEROBOT_CALIB_DIR = ROOT / "calibration" / "lerobot"
LEROBOT_CACHE_DIR = (Path.home() / ".cache" / "huggingface" / "lerobot"
                     / "calibration" / "robots" / "xlerobot")
INITIAL_POSE_PATH = ROOT / "calibration" / "initial_pose.json"
STATE_PATH = HERE / "calibration_state.json"

LOG = logging.getLogger("xlerobot.calibration")

# --- register / safety constants -------------------------------------------
POS_MIN, POS_MAX = 0, 4095
JOG_MAX_DELTA = 50
JOG_STEP = 10
JOG_DWELL = 0.03
GOTO_STEP = 10
GOTO_DWELL = 0.03
LOAD_STOP = 400
TEMP_ABORT = 50
TRACK_ERR = 20
MIN_RANGE_SPAN = 20          # refuse to write a collapsed min..max range
VERIFY_MIN_SPAN = 100

# Ramp timeouts are deliberately not a tight wall-clock budget: on a loaded
# machine one 30 ms tick can take 3-5x that long, so a fixed distance/rate
# budget aborts a goto that is actually still moving (QA report section 2.4).
# Instead a "no progress" watchdog aborts a joint that stopped following its
# goal, and the hard cap is only a last-resort runaway guard.
STALL_WINDOW = 2.5           # seconds without a position change before aborting
RAMP_TIME_FACTOR = 10.0      # hard cap = max(MIN_RAMP_SECONDS, travel/rate * this)
MIN_RAMP_SECONDS = 15.0      # hard cap never smaller than this
ARRIVAL_SPAN_FRACTION = 0.005  # arrival tolerance = max(TRACK_ERR, travel * this)

# The 7 wizard steps; ``step`` is the number of completed steps (0..7), so
# STEP_NAMES[step] is the step the UI should highlight next, 7 == done.
STEP_NAMES = ["read", "center", "zero", "min", "max", "write_limits", "verify"]
STEP_LABELS = {
    "read": "读状态",
    "center": "上力矩 + 置中",
    "zero": "记录零点",
    "min": "测下限",
    "max": "测上限",
    "write_limits": "写限位",
    "verify": "验证",
}
STEP_DONE = len(STEP_NAMES)  # 7

# --- v2: hand-push recording ------------------------------------------------
# The v2 flow records *one continuous hand-pushed sweep per joint* instead of
# driving the joint with jog commands.  Two marks (one per end) close the
# measurement; the homing offset is then derived from the measured span, so the
# operator never has to centre the joint first.
STATE_VERSION = 2
STATE_SIM_PATH = HERE / "calibration_state.sim.json"
LOW_MARGIN = 40          # desired reading of the low end after re-homing
MAX_HOMING = 1800        # |homing| above this is where the position loop breaks
MIN_PUSH_SPAN = 20       # a sweep shorter than this counts as "did not move"
SAMPLER_PERIOD = 0.05    # 20 Hz while recording (one register read per tick)
WRAP_JUMP = 2048         # sample-to-sample jump that is suspicious at all
SEAM_WINDOW = 512        # ... and that really crossed only if both ends are here
MAX_SAMPLE_STEP = 512    # a hand push cannot move faster than this per 50 ms
REVERIFY_PUSH = 300      # counts past the soft limit when looking for a stop
REVERIFY_STALL = 0.25    # no position change for this long == stop reached
REVERIFY_STEP = 4        # counts per push tick
VERIFY_POINTS = 3
RECORD_IDLE_ABORT = 600  # a recording with no mark for this long is abandoned

# --- board description (mirrors tools/auto_calibrate.py BOARDS) ------------
BOARDS: dict[str, dict[str, Any]] = {
    "A": {
        "label": "left arm + head",
        "count": 8,
        "position": [1, 2, 3, 4, 5, 6, 7, 8],
        "velocity": [],
        "names": {
            1: "left_arm_shoulder_pan",
            2: "left_arm_shoulder_lift",
            3: "left_arm_elbow_flex",
            4: "left_arm_wrist_flex",
            5: "left_arm_wrist_roll",
            6: "left_arm_gripper",
            7: "head_motor_1",
            8: "head_motor_2",
        },
    },
    "B": {
        "label": "right arm + omni base",
        "count": 9,
        "position": [1, 2, 3, 4, 5, 6],
        "velocity": [7, 8, 9],
        "names": {
            1: "right_arm_shoulder_pan",
            2: "right_arm_shoulder_lift",
            3: "right_arm_elbow_flex",
            4: "right_arm_wrist_flex",
            5: "right_arm_wrist_roll",
            6: "right_arm_gripper",
            7: "base_left_wheel",
            8: "base_back_wheel",
            9: "base_right_wheel",
        },
    },
}

JOINT_ORDER: list[str] = [name for cfg in BOARDS.values() for name in cfg["names"].values()]
NAME_INFO: dict[str, dict[str, Any]] = {}
for _board, _cfg in BOARDS.items():
    for _sid, _name in _cfg["names"].items():
        NAME_INFO[_name] = {
            "board": _board,
            "id": _sid,
            "kind": "velocity" if _sid in _cfg["velocity"] else "position",
        }


# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------
class CalibrationError(RuntimeError):
    """A user-facing calibration failure (bad argument, readback mismatch...)."""


class SafetyAbort(CalibrationError):
    """A motion guard tripped (load / temperature)."""


class AbortRequested(CalibrationError):
    """``cal.abort`` / E-STOP arrived while a ramp was running."""


def clamp(value: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, value))


def encode_homing(value: int) -> int:
    """Encode a homing offset into the 11-bit sign-magnitude register."""
    value = int(value)
    magnitude = abs(value) & 0x7FF
    return (magnitude | 0x800) if value < 0 else magnitude


def decode_homing(raw: int) -> int:
    """Decode the 11-bit sign-magnitude Homing_Offset register."""
    raw = int(raw) & 0xFFFF
    magnitude = raw & 0x7FF
    return -magnitude if raw & 0x800 else magnitude


def wrap_signed(value: int) -> int:
    """Fold a register delta into [-2047, 2047] (the homing offset domain)."""
    value = int(value) % 4096
    return value - 4096 if value > 2047 else value


def backup_calibration(path: Path) -> Path | None:
    """Copy an existing calibration file aside before overwriting it.

    A bad calibration run must never destroy the last known-good JSON.  The
    copies live next to the file in ``backups/``; only the newest 20 are kept.
    """
    path = Path(path)
    if not path.is_file():
        return None
    try:
        import shutil  # noqa: PLC0415 - only needed on export

        backups = path.parent / "backups"
        backups.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
        dest = backups / f"{path.stem}-{stamp}{path.suffix}"
        shutil.copyfile(path, dest)
        old = sorted(backups.glob(f"{path.stem}-*{path.suffix}"),
                     key=lambda item: item.stat().st_mtime)
        for item in old[:-20]:
            try:
                item.unlink()
            except OSError:
                pass
        return dest
    except Exception as exc:  # noqa: BLE001 - backup is best effort
        LOG.warning("calibration backup failed (ignored): %s", exc)
        return None


def detect_board(ids: list[int]) -> str:
    """Infer A (8 servos) or B (9 servos) from the addresses that replied."""
    ids = sorted(int(i) for i in ids)
    matches = [board for board, cfg in BOARDS.items() if len(ids) == cfg["count"]]
    if len(matches) == 1:
        return matches[0]
    raise CalibrationError(
        f"cannot infer the board from {len(ids)} servo(s) {ids}: "
        "expected 8 (board A) or 9 (board B)")


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _retry(fn, *args, attempts: int = 3, pause: float = 0.02):
    last: Exception | None = None
    for _ in range(max(1, attempts)):
        try:
            return fn(*args)
        except Exception as exc:  # noqa: BLE001 - retried, re-raised below
            last = exc
            time.sleep(pause)
    raise last  # type: ignore[misc]


def _copy_motor(motor: dict[str, Any]) -> dict[str, Any]:
    out = dict(motor)
    for key in ("range", "limit"):
        value = out.get(key)
        if isinstance(value, (list, tuple)):
            out[key] = list(value)
    return out


def load_initial_pose(path: str | Path | None = None) -> dict[str, dict[int, int]]:
    """Recorded initial pose, per board: ``{"A": {sid: raw}, "B": {...}}``.

    ``calibration/initial_pose.json`` stores the pose agreed on 2026-11-30 as
    ``{"arm1_boardA": {"1": 1338, ...}, "arm2_boardB": {...}}``.  ``auto_calibrate``
    uses it for its "move back to the initial pose" step; the sim board uses it
    too so the Calibration tab / 3D view opens in a natural stance instead of the
    range midpoint ("shrug + folded forearm" look).  A missing or corrupt file,
    or a missing id, simply falls back to the range midpoint.
    """
    source = Path(path).expanduser() if path else INITIAL_POSE_PATH
    data: Any = {}
    try:
        if source.is_file():
            data = json.loads(source.read_text())
    except Exception as exc:  # noqa: BLE001 - cosmetic only, never fatal
        LOG.warning("cannot read initial pose %s: %s", source, exc)
        return {}
    pose: dict[str, dict[int, int]] = {}
    for board, key in (("A", "arm1_boardA"), ("B", "arm2_boardB")):
        values = data.get(key) if isinstance(data, dict) else None
        if not isinstance(values, dict):
            continue
        parsed: dict[int, int] = {}
        for sid, raw in values.items():
            try:
                sid_int, raw_int = int(sid), int(raw)
            except (TypeError, ValueError):
                continue
            if 1 <= sid_int <= BOARDS[board]["count"] and POS_MIN <= raw_int <= POS_MAX:
                parsed[sid_int] = raw_int
        pose[board] = parsed
    return pose


# ---------------------------------------------------------------------------
# I/O layers
# ---------------------------------------------------------------------------
class RealIO:
    """Thin wrapper around :class:`xlbus.Bus` (imported lazily, serial only)."""

    def __init__(self, port: str, baudrate: int = 1_000_000, timeout: float = 0.05):
        if str(TOOLS) not in sys.path:
            sys.path.insert(0, str(TOOLS))
        from xlbus import Bus  # noqa: PLC0415 - hardware import kept lazy

        self.port = port
        self.bus = Bus(port, baudrate=baudrate, timeout=timeout)

    # -- lifecycle -------------------------------------------------------
    def close(self) -> None:
        try:
            self.bus.close()
        except Exception:  # noqa: BLE001
            pass

    def ids(self) -> list[int]:
        return self.bus.scan()

    # -- reads -----------------------------------------------------------
    def read_state(self, sid: int) -> dict[str, int]:
        """One 15-byte feedback block: pos, load, current, voltage, temperature."""
        frame = _retry(self.bus._xfer, sid, 2, [56, 15], 15)
        data = frame[5:-1]
        return {
            "pos": int.from_bytes(data[0:2], "little"),
            "load": int.from_bytes(data[4:6], "little") & 0x3FF,
            "temp": int(data[7]),
        }

    def read_pos(self, sid: int) -> int:
        return _retry(self.bus.read, sid, "pos", 2)

    def read_goal(self, sid: int) -> int:
        return _retry(self.bus.read, sid, "goal", 2)

    def read_homing(self, sid: int) -> int:
        return _retry(self.bus.read, sid, "homing", 2)

    def read_limit(self, sid: int, which: str) -> int:
        return _retry(self.bus.read, sid, "min" if which == "min" else "max", 2)

    def read_byte(self, sid: int, name: str) -> int:
        return _retry(self.bus.read_byte, sid, name)

    # -- writes ----------------------------------------------------------
    def write_goal(self, sid: int, value: int) -> None:
        self.bus.write(sid, "goal", clamp(int(value), POS_MIN, POS_MAX), 2)

    def set_torque(self, sid: int, value: int) -> None:
        self.bus.write(sid, "torque", int(value))

    def set_mode(self, sid: int, value: int) -> None:
        self.bus.write(sid, "mode", int(value))

    def write_homing(self, sid: int, value: int) -> None:
        # xlbus.Bus.set_homing() does Lock=0 -> write -> readback -> restore.
        self.bus.set_homing(sid, int(value))

    def write_limit(self, sid: int, which: str, value: int) -> None:
        name = "min" if which == "min" else "max"
        lock = _retry(self.bus.read_byte, sid, "lock")
        self.bus.write(sid, "lock", 0)
        try:
            self.bus.write(sid, name, int(value), 2)
            time.sleep(0.05)
            back = _retry(self.bus.read, sid, name, 2)
            if back != int(value):
                raise IOError(f"{name} readback mismatch on id {sid}: "
                              f"wrote {value}, read {back}")
        finally:
            self.bus.write(sid, "lock", 1 if lock else 0)


class SimIO:
    """In-memory servo board used by ``--cal-sim`` and the unit tests.

    It models the pieces the calibration UI cares about: reported position is
    ``(actual - homing) % 4096``, the register min/max clamp the goal, an
    EEPROM write unlocks the servo and restores the lock, and load/temperature
    can be injected with :meth:`set_override` to exercise the safety guards.

    Position-mode joints start at the recorded initial pose
    (``calibration/initial_pose.json``) so the 3D view opens naturally; without
    a pose for an id they fall back to the calibrated range midpoint.  Wheels
    (velocity mode) always start at ``pos = 0``.  Any jump / goto afterwards
    simply moves from there like the real servos.
    """

    def __init__(self, board: str, ref: dict[str, dict[str, Any]],
                 initial_pose: dict[int, int] | None = None):
        if board not in BOARDS:
            raise CalibrationError(f"unknown board {board!r}; use A or B")
        self.board = board
        self.port = "SIM"
        self.fail_readback = False
        # set to "min" / "max" to simulate a lost frame after a partial write
        self.fail_write_once: str | None = None
        self.lock = threading.RLock()
        self.eeprom_ops: list[dict[str, Any]] = []
        self.servos: dict[int, dict[str, Any]] = {}
        if initial_pose is None:
            initial_pose = load_initial_pose().get(board, {})
        for sid, name in BOARDS[board]["names"].items():
            kind = "velocity" if sid in BOARDS[board]["velocity"] else "position"
            entry = ref.get(name) or {}
            homing = 0 if kind == "velocity" else int(entry.get("homing_offset", 0))
            lo = int(entry.get("range_min", 0))
            hi = int(entry.get("range_max", 4095))
            if not (POS_MIN <= lo < hi <= POS_MAX):
                lo, hi = POS_MIN, POS_MAX
            if kind == "velocity":
                start = 0                      # wheel speed register; pos irrelevant
            else:
                start = int(initial_pose.get(sid, (lo + hi) // 2))
                start = clamp(start, POS_MIN, POS_MAX)
            # Start from the reference limits, not 0..4095: a real servo that
            # was already calibrated holds those values in EEPROM, and a sim
            # that starts wide open would report a bogus limits drift.
            lim_lo, lim_hi = (POS_MIN, POS_MAX) if kind == "velocity" else (lo, hi)
            self.servos[sid] = {
                "kind": kind,
                "mode": 1 if kind == "velocity" else 0,
                "torque": 0,
                "homing": clamp(homing, -2047, 2047),
                "min": lim_lo,
                "max": lim_hi,
                "lock": 1,
                "goal": start,
                "actual": (start + homing) % 4096,
                "temp": 30,
                "load": 0,
                "overrides": {},
            }

    # -- lifecycle -------------------------------------------------------
    def close(self) -> None:
        pass

    def ids(self) -> list[int]:
        return sorted(self.servos)

    # -- test hooks ------------------------------------------------------
    def set_override(self, sid: int, **fields: Any) -> None:
        """Inject feedback values, e.g. ``set_override(3, load=900)``."""
        with self.lock:
            self.servos[int(sid)]["overrides"].update(fields)

    def clear_override(self, sid: int | None = None) -> None:
        with self.lock:
            if sid is None:
                for servo in self.servos.values():
                    servo["overrides"].clear()
            else:
                self.servos[int(sid)]["overrides"].clear()

    # -- internals -------------------------------------------------------
    def _servo(self, sid: int) -> dict[str, Any]:
        servo = self.servos.get(int(sid))
        if servo is None:
            raise IOError(f"no reply from id {sid} on board {self.board} (sim)")
        return servo

    def _settle(self, servo: dict[str, Any]) -> None:
        """Ideal position loop: with torque on, the encoder follows the goal.

        With torque off the encoder must NOT move -- that is what lets a homing
        write show up as a shift of the reported position instead of being
        silently cancelled by the next read.
        """
        if servo["kind"] != "position":
            return
        goal = clamp(int(servo["goal"]), int(servo["min"]), int(servo["max"]))
        servo["goal"] = goal
        if servo["torque"]:
            servo["actual"] = (goal + int(servo["homing"])) % 4096
        servo["load"] = 5 if servo["torque"] else 0

    def push(self, sid: int, reported: int) -> int:
        """Test hook: the operator moved this joint by hand to ``reported``."""
        with self.lock:
            servo = self._servo(sid)
            servo["actual"] = (int(reported) + int(servo["homing"])) % 4096
            servo["goal"] = clamp(int(reported), int(servo["min"]), int(servo["max"]))
            return self._reported(servo)

    @staticmethod
    def _reported(servo: dict[str, Any]) -> int:
        return (int(servo["actual"]) - int(servo["homing"])) % 4096

    # -- reads -----------------------------------------------------------
    def read_pos(self, sid: int) -> int:
        with self.lock:
            servo = self._servo(sid)
            self._settle(servo)
            return self._reported(servo)

    def read_goal(self, sid: int) -> int:
        with self.lock:
            return clamp(int(self._servo(sid)["goal"]), POS_MIN, POS_MAX)

    def read_homing(self, sid: int) -> int:
        with self.lock:
            return encode_homing(int(self._servo(sid)["homing"]))

    def read_limit(self, sid: int, which: str) -> int:
        with self.lock:
            servo = self._servo(sid)
            return int(servo["min"] if which == "min" else servo["max"])

    def read_byte(self, sid: int, name: str) -> int:
        with self.lock:
            servo = self._servo(sid)
            if name == "torque":
                return int(servo["torque"])
            if name == "mode":
                return int(servo["mode"])
            if name == "lock":
                return int(servo["lock"])
            raise IOError(f"sim cannot read register {name!r}")

    def read_state(self, sid: int) -> dict[str, int]:
        with self.lock:
            servo = self._servo(sid)
            self._settle(servo)
            overrides = servo["overrides"]
            return {
                "pos": self._reported(servo),
                "load": int(overrides.get("load", servo["load"])),
                "temp": int(overrides.get("temp", servo["temp"])),
            }

    # -- writes ----------------------------------------------------------
    def write_goal(self, sid: int, value: int) -> None:
        with self.lock:
            servo = self._servo(sid)
            servo["goal"] = clamp(int(value), int(servo["min"]), int(servo["max"]))

    def set_torque(self, sid: int, value: int) -> None:
        with self.lock:
            self._servo(sid)["torque"] = int(value)

    def set_mode(self, sid: int, value: int) -> None:
        with self.lock:
            self._servo(sid)["mode"] = int(value)

    def write_homing(self, sid: int, value: int) -> None:
        with self.lock:
            servo = self._servo(sid)
            previous = int(servo["lock"])
            servo["lock"] = 0
            try:
                servo["homing"] = clamp(int(value), -2047, 2047)
            finally:
                servo["lock"] = previous or 1
            self.eeprom_ops.append({"sid": int(sid), "name": "homing",
                                    "value": int(value), "lock_before": previous})
            if self.fail_readback:
                servo["homing"] = int(value) + 7

    def write_limit(self, sid: int, which: str, value: int) -> None:
        with self.lock:
            servo = self._servo(sid)
            previous = int(servo["lock"])
            servo["lock"] = 0
            try:
                servo["min" if which == "min" else "max"] = int(value)
            finally:
                servo["lock"] = previous or 1
            self.eeprom_ops.append({"sid": int(sid), "name": which,
                                    "value": int(value), "lock_before": previous})
            if self.fail_write_once == which:
                # value was applied, then the frame was "lost"
                self.fail_write_once = None
                raise IOError(f"simulated lost frame writing {which} on id {sid}")
            if self.fail_readback:
                key = "min" if which == "min" else "max"
                servo[key] = int(value) + 3


# ---------------------------------------------------------------------------
# calibration service
# ---------------------------------------------------------------------------
class CalibrationService:
    """State machine + safety layer shared by the dashboard and the tests."""

    def __init__(self, sim: bool = False, robot_id: str = "my_xlerobot",
                 state_path: str | Path | None = None,
                 export_path: str | Path | None = None,
                 sim_export_path: str | Path | None = None,
                 goto_step: int = GOTO_STEP, goto_dwell: float = GOTO_DWELL,
                 stall_window: float = STALL_WINDOW) -> None:
        self.sim = bool(sim)
        self.robot_id = robot_id
        self.export_path = (Path(export_path).expanduser() if export_path
                            else LEROBOT_CALIB_DIR / f"{robot_id}.json")
        self.sim_export_path = (Path(sim_export_path).expanduser() if sim_export_path
                                else LEROBOT_CALIB_DIR / f"{robot_id}.sim.json")
        # Sim runs must never share the real state file: a single --cal-sim
        # session used to mark all 17 joints "calibrated" in the file the real
        # dashboard reads (see CALIBRATION_V2.md §status).
        self.state_path = (Path(state_path).expanduser() if state_path
                           else (STATE_SIM_PATH if sim else STATE_PATH))
        self.goto_step = max(1, int(goto_step))
        self.goto_dwell = max(0.0, float(goto_dwell))
        # 0.1 s minimum so tests can shrink the watchdog without disabling it
        self.stall_window = max(0.1, float(stall_window))

        self._lock = threading.RLock()
        self._cache_lock = threading.Lock()
        self._cache: list[dict[str, Any]] = []
        self._last_saved: str | None = None
        self._moving: dict[str, Any] | None = None
        self._error_log: dict[str, str] = {}
        # E-STOP / cal.abort: set by another thread, checked by _ramp each tick
        self._abort = threading.Event()

        # v2 hand-push recording: one joint at a time, sampled in its own thread
        self._recording: dict[str, Any] | None = None
        self._rec_lock = threading.Lock()
        self._sampler_stop = threading.Event()
        self._sampler_thread: threading.Thread | None = None
        # sid -> (min, max) of limits widened only to hold a hand-moved joint;
        # restored as soon as the joint is released again.
        self._widened: dict[int, tuple[int, int]] = {}
        # "verified in this process" is deliberately NOT persisted: a green chip
        # must mean "checked just now", not "checked some time last week".
        self._session_verified: set[str] = set()
        self._preflight: dict[str, Any] = {"checked_at": None, "ok": True, "issues": []}
        self._mechanical_events: list[dict[str, Any]] = []

        self.io: RealIO | SimIO | None = None
        self.board: str | None = None
        self.port: str | None = None

        self._ref_data: dict[str, Any] = {}
        self._ref_present: set[str] = set()
        self.ref = self._load_reference()
        self.entries = self._load_entries()
        self._mechanical_events = self._load_mechanical_events()
        with self._lock:
            self._build_motors_locked()

    # -- public accessors -------------------------------------------------
    @property
    def connected(self) -> bool:
        return self.io is not None

    def motors(self) -> list[dict[str, Any]]:
        with self._cache_lock:
            return [_copy_motor(motor) for motor in self._cache]

    def state(self, refresh: bool = False) -> dict[str, Any]:
        motors: list[dict[str, Any]]
        if refresh and self._lock.acquire(blocking=False):
            try:
                motors = self._build_motors_locked()
            finally:
                self._lock.release()
        else:
            with self._cache_lock:
                motors = [_copy_motor(motor) for motor in self._cache]
        return self._state_payload(motors)

    def motors_payload(self) -> dict[str, Any]:
        """Payload for the 2 Hz ``cal.motors`` push (cheap, no bus reads)."""
        with self._cache_lock:
            motors = [_copy_motor(motor) for motor in self._cache]
        return {
            "type": "cal.motors",
            "connected": self.io is not None,
            "board": self.board,
            "port": self.port,
            "sim": self.sim,
            "robot_id": self.robot_id,
            "motors": motors,
            "safety": self._safety(),
            "ts": time.time(),
        }

    def poll(self) -> bool:
        """Refresh the motor snapshot from the bus; skip if a command is busy.

        Called from the server's control-loop thread at ~2 Hz.  Returning
        ``False`` means another thread holds the lock (a slow ramp is running
        and already patches the cache tick by tick).
        """
        if self.io is None:
            return False
        # P2-5: never do the full-board register sweep while a ramp is driving
        # the same bus -- the ramp patches the cache tick by tick itself.
        if self._moving is not None:
            return False
        if not self._lock.acquire(blocking=False):
            return False
        try:
            motors = self._build_motors_locked()
            # a moving flag may have appeared while we were reading; the cache
            # is still consistent, so just keep it
            del motors
            return True
        except Exception as exc:  # noqa: BLE001 - never kill the caller
            self._log_error("poll", exc)
            return False
        finally:
            self._lock.release()

    def close(self) -> None:
        with self._lock:
            self._disconnect_locked()
            self._save_entries_locked()

    # -- protocol ---------------------------------------------------------
    def connect(self, port: str | None = None, board: str | None = None) -> dict[str, Any]:
        """Convenience wrapper around ``cal.connect`` (used at startup in sim)."""
        messages = self.handle({"type": "cal.connect", "port": port, "board": board})
        return messages[0] if messages else {}

    def handle(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        """Apply one ``cal.*`` command.  Returns outbound messages, never raises."""
        if not isinstance(data, dict):
            return [self._error("command must be a JSON object")]
        kind = str(data.get("type") or "")
        if not kind.startswith("cal."):
            return [self._error(f"not a calibration command: {kind!r}")]
        action = kind[4:]
        if action == "get_state":
            try:
                return [self.state(refresh=True)]
            except Exception as exc:  # noqa: BLE001 - never raise to the server
                LOG.error("cal.get_state failed: %s\n%s", exc, traceback.format_exc())
                return [self._error(f"get_state: {type(exc).__name__}: {exc}"),
                        self._state_cached()]
        if action == "abort":
            # must NOT take self._lock: a running ramp holds it for seconds.
            return [self.abort(), self._state_cached()]
        if action not in _HANDLERS:
            return [self._error(f"unknown calibration command {kind}", action=action)]

        try:
            with self._lock:
                messages = getattr(self, "_cmd_" + action)(data) or []
                self._save_entries_locked()
                motors = self._build_motors_locked()
                messages.append(self._state_payload(motors))
                return messages
        except CalibrationError as exc:
            LOG.warning("cal.%s rejected: %s", action, exc)
            return [self._result(False, action, str(exc), **_id_field(data)),
                    self._state_cached()]
        except Exception as exc:  # noqa: BLE001 - the server must survive
            LOG.error("cal.%s crashed: %s\n%s", action, exc, traceback.format_exc())
            message = f"{action}: {type(exc).__name__}: {exc}"
            return [self._error(message, action=action, **_id_field(data)),
                    self._result(False, action, message, **_id_field(data)),
                    self._state_cached()]

    # -- E-STOP / abort ---------------------------------------------------
    def abort(self) -> dict[str, Any]:
        """Abort the running (or next) ramp; safe to call from any thread.

        Sets a ``threading.Event`` that :meth:`_ramp` checks on every tick.  If
        no ramp holds the lock this also releases torque on the connected
        board's position joints right away; when a ramp is running the ramp
        itself stops within one tick, pulls the goal back to the current
        position and releases the moving joint's torque.
        """
        self._abort.set()
        if self.io is None or self.board is None:
            return self._result(True, "abort",
                                "E-STOP: no servo board connected "
                                "(no calibration motion)")
        if not self._lock.acquire(blocking=False):
            # a ramp is running: it will see the event within one tick
            return self._result(
                True, "abort",
                "E-STOP: abort requested; the running calibration motion "
                "stops within one tick")
        try:
            released = 0
            for sid, name in BOARDS[self.board]["names"].items():
                if NAME_INFO[name]["kind"] != "position":
                    continue
                try:
                    self.io.set_torque(int(sid), 0)  # type: ignore[union-attr]
                    self._restore_widened(int(sid))
                    released += 1
                except Exception:  # noqa: BLE001 - one flaky servo is not fatal
                    pass
            try:
                self._build_motors_locked()
            except Exception:  # noqa: BLE001
                pass
            return self._result(
                True, "abort",
                f"E-STOP: calibration motion aborted; torque released on "
                f"{released} joint(s)",
                released=released)
        finally:
            self._lock.release()

    # -- commands: connection --------------------------------------------
    def _cmd_connect(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._disconnect_locked()
        if self.sim:
            board = str(data.get("board") or "A").upper()
            if board not in BOARDS:
                raise CalibrationError(f"unknown board {board!r}; use A or B")
            self.io = SimIO(board, self.ref)
            self.board = board
            self.port = str(data.get("port") or "SIM")
            for sid, name in BOARDS[board]["names"].items():
                self._mark_step(name, 1)
            self._session_verified.clear()
            preflight = self._run_preflight_locked()
            return [self._result(
                True, "connect",
                f"SIM: board {board} ({BOARDS[board]['count']} motors, "
                f"{BOARDS[board]['label']}) connected",
                board=board, sim=True, preflight=preflight)]

        port = str(data.get("port") or "").strip()
        if not port:
            raise CalibrationError(
                "cal.connect needs a serial port (e.g. /dev/cu.usbmodem...); "
                "use --cal-sim to test without hardware")
        hint = str(data.get("board") or "").upper() or None
        if hint is not None and hint not in BOARDS:
            raise CalibrationError(f"unknown board {hint!r}; use A or B")
        try:
            io = RealIO(port)
        except Exception as exc:  # noqa: BLE001
            raise CalibrationError(f"cannot open {port}: {type(exc).__name__}: {exc}")
        try:
            ids = io.ids()
            board = hint or detect_board(ids)
            if len(ids) != BOARDS[board]["count"]:
                raise CalibrationError(
                    f"detected {len(ids)} servo(s) {sorted(ids)} but board {board} "
                    f"needs {BOARDS[board]['count']}")
            missing = sorted(set(BOARDS[board]["names"]) - set(int(i) for i in ids))
            if missing:
                raise CalibrationError(
                    f"board {board} is missing servo ids {missing} (found {sorted(ids)})")
        except Exception:
            io.close()
            raise
        self.io = io
        self.board = board
        self.port = port
        for sid, name in BOARDS[board]["names"].items():
            self._mark_step(name, 1)
        self._session_verified.clear()
        preflight = self._run_preflight_locked()
        return [self._result(True, "connect",
                             f"board {board} ({BOARDS[board]['label']}) connected on {port}",
                             board=board, port=port, preflight=preflight)]

    def _cmd_disconnect(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._disconnect_locked()
        return [self._result(True, "disconnect", "disconnected")]

    # -- commands: motion -------------------------------------------------
    def _cmd_torque(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._require_connection()
        ids = data.get("ids")
        if ids is None and data.get("id") is not None:
            ids = [data.get("id")]
        if isinstance(ids, (int, str)):
            ids = [ids]
        if not isinstance(ids, (list, tuple)) or not ids:
            raise CalibrationError("cal.torque needs ids:[...] (or id:n)")
        sids = [int(value) for value in ids]
        on = bool(data.get("on", True))
        for sid in sids:
            self._name_for_id(sid)
        for sid in sids:
            if on:
                # Re-capture the goal at the current position before torque on:
                # a hand-moved joint can have a stale Goal_Position, and
                # enabling torque first would make it snap back.
                pos = int(self.io.read_pos(sid))  # type: ignore[union-attr]
                lo, hi = self._limits(sid)
                if not (lo <= pos <= hi):
                    raise CalibrationError(
                        f"id {sid}: position {pos} is outside limits {lo}..{hi}; "
                        "move it inside by hand before enabling torque")
                self.io.write_goal(sid, pos)  # type: ignore[union-attr]
            self.io.set_torque(sid, 1 if on else 0)  # type: ignore[union-attr]
            if not on:
                # put back a limit widened only to hold this joint (limp: safe)
                self._restore_widened(sid)
            if on:
                name = self._name_for_id(sid)
                if NAME_INFO[name]["kind"] == "position":
                    self._mark_step(name, 2)
        return [self._result(True, "torque",
                             f"torque {'on' if on else 'off'} for ids {sids}",
                             ids=sids, on=on)]

    def _cmd_jog(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        delta = self._int_field(data, "delta")
        name = self._require_position_joint(sid)
        if delta == 0:
            raise CalibrationError("jog delta must be non-zero")
        if abs(delta) > JOG_MAX_DELTA:
            raise CalibrationError(
                f"jog delta {delta} is above the {JOG_MAX_DELTA} count limit")
        feedback = self._read_feedback(sid)
        self._check_safety_confirmed(sid, feedback, "jog")
        start = int(feedback["pos"])
        target = self._clamp_target(sid, start + delta)
        if target == start:
            return [self._result(True, "jog",
                                 f"id {sid} is already at the limit ({start}); no move",
                                 id=sid, pos=start, name=name)]
        final = self._ramp(sid, target, JOG_STEP, JOG_DWELL, "jog")
        return [self._result(True, "jog", f"id {sid}: {start} -> {final}",
                             id=sid, pos=final, name=name)]

    def _cmd_goto(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        target = self._int_field(data, "target")
        name = self._require_position_joint(sid)
        target = self._clamp_target(sid, target)
        feedback = self._read_feedback(sid)
        self._check_safety_confirmed(sid, feedback, "goto")
        start = int(feedback["pos"])
        if target == start:
            return [self._result(True, "goto", f"id {sid} already at {start}",
                                 id=sid, pos=start, name=name)]
        final = self._ramp(sid, target, self.goto_step, self.goto_dwell, "goto")
        return [self._result(True, "goto", f"id {sid}: {start} -> {final}",
                             id=sid, pos=final, name=name)]

    # -- commands: EEPROM writes ------------------------------------------
    def _cmd_set_homing(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._require_confirm(data, "set_homing")
        sid = self._int_field(data, "id")
        raw = self._int_field(data, "raw")
        name = self._require_position_joint(sid)
        if not -2047 <= raw <= 2047:
            raise CalibrationError(
                f"homing offset {raw} is outside the 11-bit sign-magnitude "
                "range -2047..2047")

        def _write():
            self.io.write_homing(sid, raw)  # type: ignore[union-attr]
            back = decode_homing(self.io.read_homing(sid))  # type: ignore[union-attr]
            if back != raw:
                raise CalibrationError(
                    f"homing readback mismatch on id {sid}: wrote {raw}, read {back}")

        self._with_torque_off(sid, _write)
        warnings = " (warning: |offset| >= 1800 can break the position loop)" \
            if abs(raw) >= 1800 else ""
        entry = self.entries[name]
        entry["homing_draft"] = raw
        entry["status"] = "draft"
        self._mark_step(name, 3)
        return [self._result(True, "set_homing",
                             f"id {sid} homing offset {raw} written and read back{warnings}",
                             id=sid, homing=raw, name=name)]

    def _cmd_record_limit(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        which = str(data.get("which") or "").lower()
        if which not in ("min", "max"):
            raise CalibrationError("cal.record_limit needs which: 'min' or 'max'")
        name = self._require_position_joint(sid)
        pos = int(self._read_feedback(sid)["pos"])
        if not POS_MIN <= pos <= POS_MAX:
            raise CalibrationError(f"id {sid}: invalid position {pos}")
        entry = self.entries[name]
        draft = (list(entry["range_draft"]) if entry["range_draft"]
                 else list(self._effective_range_locked(name)))
        candidate = list(draft)
        candidate[0 if which == "min" else 1] = pos
        # Treat the two endpoints as an arc on the 0..4095 circle: the range may
        # legitimately cross register 0/4095 after a re-seat (then min > max).
        span = (int(candidate[1]) - int(candidate[0])) % 4096
        if span < MIN_RANGE_SPAN:
            raise CalibrationError(
                f"recorded {which} {pos} would leave a {span}-count range "
                f"({candidate[0]}..{candidate[1]}); move the joint and re-record")
        entry["range_draft"] = candidate
        entry["status"] = "draft"
        self._mark_step(name, 4 if which == "min" else 5)
        note = " (crosses register 0/4095)" if candidate[0] > candidate[1] else ""
        return [self._result(True, "record_limit",
                             f"id {sid}: {which} recorded at {pos}; draft range "
                             f"{candidate[0]}..{candidate[1]}{note}",
                             id=sid, which=which, pos=pos, range=candidate,
                             span=span, wrap=candidate[0] > candidate[1], name=name)]

    def _cmd_write_limits(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._require_confirm(data, "write_limits")
        sid = self._int_field(data, "id")
        lo = self._int_field(data, "min")
        hi = self._int_field(data, "max")
        name = self._require_position_joint(sid)
        homing_note = ""
        old_homing: int | None = None
        new_homing: int | None = None

        if lo > hi and not data.get("allow_wrap"):
            raise CalibrationError(
                f"min={lo} > max={hi}. If the travel really crosses register 0/4095 "
                "(common after re-seating a horn), resend with allow_wrap:true; "
                "the dashboard will offer that confirmation.")
        if lo > hi:
            # The recorded endpoints cross register 0/4095 (common after a
            # re-seat).  Re-home so the span sits inside the register, then
            # remap the recorded limits into the new frame.
            span = (hi - lo) % 4096
            if span < MIN_RANGE_SPAN:
                raise CalibrationError(
                    f"range {lo}..{hi} is only {span} counts wide; refusing to "
                    "write a collapsed range")
            if span > POS_MAX - POS_MIN:
                raise CalibrationError(
                    f"range span {span} does not fit in the 4096-count register")
            ref_entry = self.ref.get(name) or {}
            ref_span = int(ref_entry.get("range_max", 0)) - int(ref_entry.get("range_min", 0))
            if ref_span > 0:
                tol = max(150, int(0.30 * ref_span))
                if abs(span - ref_span) > tol and not data.get("allow_span_change"):
                    raise CalibrationError(
                        f"range crosses register 0 but its span {span} differs from "
                        f"the reference travel {ref_span} by more than {tol} counts; "
                        "the endpoints may be recorded in the wrong order (or pass "
                        "allow_span_change:true if the mechanics really changed)")
            margin = 40
            if span > 4095 - 2 * margin:
                margin = max(1, (4095 - span) // 2)
            old_homing = decode_homing(self.io.read_homing(sid))  # type: ignore[union-attr]
            encoder_low = (lo + old_homing) % 4096
            new_homing = wrap_signed(encoder_low - margin)
            if abs(new_homing) > 1800:
                raise CalibrationError(
                    f"range crosses register 0; re-homing would need offset "
                    f"{new_homing} (>1800), where the position loop is unreliable. "
                    "Re-seat the horn or move the range by hand first.")
            target = new_homing

            def _rehome():
                self.io.write_homing(sid, target)  # type: ignore[union-attr]
                back = decode_homing(self.io.read_homing(sid))  # type: ignore[union-attr]
                if back != target:
                    raise CalibrationError(
                        f"homing readback mismatch on id {sid}: wrote {target}, "
                        f"read {back}")

            self._with_torque_off(sid, _rehome)
            lo, hi = margin, margin + span
            homing_note = (f"; range crossed register 0, re-homed "
                           f"{old_homing} -> {new_homing}")

        if not POS_MIN <= lo < hi <= POS_MAX:
            raise CalibrationError(
                f"invalid limits {lo}..{hi}; need 0 <= min < max <= 4095")
        if hi - lo < MIN_RANGE_SPAN:
            raise CalibrationError(
                f"range {lo}..{hi} is only {hi - lo} counts wide; refusing to "
                "write a collapsed range")
        # P2-6: never write a transiently invalid min>max interval.  When the
        # whole range moves up, raise max first then min; otherwise lower min
        # first then max.  A failed/partial write is rolled back to the old
        # limits (the servo EEPROM is line by line).
        cur_lo, cur_hi = self._limits(sid)
        if not POS_MIN <= cur_lo < cur_hi <= POS_MAX:
            cur_lo, cur_hi = POS_MIN, POS_MAX
        # If the joint currently sits outside the *new* limits, walk it inside
        # while the old limits are still active.  Writing the narrow limits
        # first would clamp Goal_Position and make the servo jump at the edge.
        pos_now = int(self._read_feedback(sid)["pos"])
        if not (lo <= pos_now <= hi):
            try:
                self._ramp(sid, clamp(pos_now, lo, hi), self.goto_step,
                           self.goto_dwell, "write_limits")
            except Exception:
                # The cross-zero branch already wrote a new homing; do not
                # leave "new homing + old limits" behind if the walk fails.
                if old_homing is not None:
                    try:
                        self._with_torque_off(
                            sid, lambda: self.io.write_homing(sid, old_homing))  # type: ignore[union-attr]
                    except Exception:  # noqa: BLE001 - best effort
                        pass
                raise
        shifted_up = lo >= cur_lo and hi >= cur_hi
        order = ((("max", hi), ("min", lo)) if shifted_up
                 else (("min", lo), ("max", hi)))

        def _write():
            for which, value in order:
                self.io.write_limit(sid, which, value)  # type: ignore[union-attr]
            back = [int(self.io.read_limit(sid, "min")),  # type: ignore[union-attr]
                    int(self.io.read_limit(sid, "max"))]  # type: ignore[union-attr]
            if back != [lo, hi]:
                raise CalibrationError(
                    f"limit readback mismatch on id {sid}: wrote {lo}..{hi}, "
                    f"read {back[0]}..{back[1]}")

        try:
            self._with_torque_off(sid, _write)
        except Exception as exc:  # noqa: BLE001 - roll back and report
            rollback_ok = self._rollback_limits(sid, cur_lo, cur_hi)
            if old_homing is not None:
                try:
                    self._with_torque_off(
                        sid, lambda: self.io.write_homing(sid, old_homing))  # type: ignore[union-attr]
                except Exception:  # noqa: BLE001
                    rollback_ok = False
            reason = (str(exc) if isinstance(exc, CalibrationError)
                      else f"{type(exc).__name__}: {exc}")
            raise CalibrationError(
                f"id {sid}: writing limits {lo}..{hi} failed ({reason}); "
                f"rollback {'restored' if rollback_ok else 'FAILED - check the servo'}")
        entry = self.entries[name]
        entry["range_draft"] = [lo, hi]
        entry["status"] = "calibrated"
        self._mark_step(name, 6)
        self.ref[name]["range_min"] = lo
        self.ref[name]["range_max"] = hi
        # The newly written limits supersede any widening done only to hold a
        # hand-moved joint; forgetting the old pair keeps _release_sids from
        # writing them back over the fresh calibration.
        self._widened.pop(int(sid), None)
        if new_homing is not None:
            entry["homing_draft"] = new_homing
            self.ref[name]["homing_offset"] = new_homing
        return [self._result(True, "write_limits",
                             f"id {sid}: limits {lo}..{hi} written and read back"
                             + homing_note,
                             id=sid, range=[lo, hi], name=name,
                             homing=new_homing)]

    def _rollback_limits(self, sid: int, lo: int, hi: int) -> bool:
        """Best effort: restore the previous min/max after a failed write."""
        if self.io is None:
            return False
        ok = True
        for which, value in (("max", int(hi)), ("min", int(lo))):
            try:
                self.io.write_limit(int(sid), which, value)
            except Exception:  # noqa: BLE001 - continue, report at the end
                ok = False
        try:
            back = (int(self.io.read_limit(int(sid), "min")),
                    int(self.io.read_limit(int(sid), "max")))
        except Exception:  # noqa: BLE001
            return False
        return ok and back == (int(lo), int(hi))

    def _cmd_set_mode(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        # mode (reg 33) lives in EEPROM: confirm + torque off first, read back
        self._require_confirm(data, "set_mode")
        sid = self._int_field(data, "id")
        mode = self._int_field(data, "mode")
        name = self._name_for_id(sid)
        if mode not in (0, 1):
            raise CalibrationError(f"mode must be 0 (position) or 1 (velocity), got {mode}")
        self.io.set_torque(sid, 0)  # type: ignore[union-attr]  # Feetech convention
        try:
            self.io.set_mode(sid, mode)  # type: ignore[union-attr]
            back = int(self.io.read_byte(sid, "mode"))  # type: ignore[union-attr]
            if back != mode:
                raise CalibrationError(
                    f"mode readback mismatch on id {sid}: wrote {mode}, read {back}")
        finally:
            self._patch_cache(sid, torque=0)
        return [self._result(
            True, "set_mode",
            f"id {sid} ({name}) mode {mode} written and read back; torque released",
            id=sid, mode=mode, name=name, torque=0)]

    # -- commands: verification / export ----------------------------------
    def _cmd_verify(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        self._require_arm_held()
        lo, hi = self._effective_range_locked(name)
        limit_lo, limit_hi = self._limits(sid)
        lo = max(int(lo), int(limit_lo), POS_MIN)
        hi = min(int(hi), int(limit_hi), POS_MAX)
        if hi - lo < VERIFY_MIN_SPAN:
            raise CalibrationError(
                f"id {sid}: range {lo}..{hi} is too small to verify; record "
                "min/max or write limits first")
        margin = min(40, max(10, (hi - lo) // 10))
        points = [lo + margin, hi - margin, (lo + hi) // 2]
        max_error = 0
        finals: list[int] = []
        for target in points:
            got = self._ramp(sid, target, self.goto_step, self.goto_dwell, "verify")
            finals.append(got)
            max_error = max(max_error, abs(got - target))
        if max_error > TRACK_ERR:
            raise CalibrationError(
                f"id {sid}: verification tracking error {max_error} counts "
                f"(limit {TRACK_ERR}) at points {points} -> {finals}")
        entry = self.entries[name]
        entry["status"] = "calibrated"
        self._mark_step(name, STEP_DONE)
        return [self._result(True, "verify",
                             f"id {sid}: verified {lo}..{hi}, max tracking error "
                             f"{max_error} counts",
                             id=sid, max_error=max_error, range=[lo, hi],
                             points=finals, name=name)]

    # -- v2: hand-push record -> preview -> apply -------------------------
    def _cmd_record_begin(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        stale = self._recording
        if stale is not None:
            # A client can vanish mid-recording (tab closed, WS dropped) and
            # leave the joint limp with a recording nobody can finish.  Starting
            # a recording is an explicit "begin again", so take it over instead
            # of dead-ending every later attempt.
            self._stop_sampler()
            self._recording = None
            old_sid = int(stale.get("sid", -1))
            if old_sid != sid:
                LOG.info("record_begin: dropped stale recording for %s",
                         stale.get("name"))
                # Put the old scope back on torque first: the new scope may be
                # different (head joint vs. whole arm), so whatever the old
                # recording freed would otherwise stay limp for good.
                self._rehold_sids(stale.get("released") or [old_sid])
        if self._moving is not None:
            raise CalibrationError(
                f"a {self._moving.get('action')} is still running; abort it first")
        # Free the WHOLE arm, not just this joint.  Locking the other joints
        # pins the arm in whatever pose it happens to be in; the wrist and
        # gripper then often cannot reach their mechanical stops (the table,
        # the camera mount or the other arm become the "end") and the operator
        # cannot re-pose mid-sweep.  That is a data bug, not just a comfort
        # issue: the recorded span comes out short.  Head joints are released
        # on their own -- they are mechanically independent of the arm.
        released = self._release_scope(sid)
        pos = int(self._read_feedback(sid)["pos"])
        self._recording = {
            "sid": sid, "name": name, "started_at": _iso_now(),
            "start_pos": pos, "samples": 1, "total": 0, "last_raw": pos,
            "min": 0, "max": 0, "wrap": False, "marks": [],
            "glitches": 0, "invalid": None, "released": released,
            "last_mark": time.monotonic(),
        }
        self._start_sampler()
        scope = (f"the whole arm ({len(released)} joints)" if sid in self._arm_sids()
                 else f"id {sid} only")
        return [self._result(
            True, "record_begin",
            f"id {sid} ({name}): torque released on {scope}; push this joint "
            "through its whole range and mark both ends",
            id=sid, name=name, pos=pos, marks=0, start_pos=pos,
            released=released)]

    def _cmd_record_mark(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        rec = self._recording
        if rec is None or int(rec["sid"]) != sid:
            raise CalibrationError(
                "no recording for this joint; press 松力矩并开始记录 first")
        pos = int(self._read_feedback(sid)["pos"])
        # The sampler thread appends too: one lock keeps the unwrapped total
        # monotonic, otherwise a double-count turns two ends into a bogus span.
        with self._rec_lock:
            # A mark is an explicit user event; the sampler has already been
            # running, so allow the final jump to the marked endpoint.
            self._add_sample(rec, pos, allow_jump=True)
            rec["marks"].append(int(rec["total"]))
            rec["last_mark"] = time.monotonic()
            marks = len(rec["marks"])
        if marks == 1:
            return [self._result(
                True, "record_mark",
                f"id {sid}: end 1 marked at raw {pos}; push to the other end "
                "and press the same button",
                id=sid, name=rec["name"], marks=1, value=pos, preview=None)]
        # The second mark closes the measurement whatever happens next: the
        # operator is holding a limp arm and must not be left in "recording".
        self._stop_sampler()
        self._recording = None
        released = list(rec.get("released") or [sid])
        if rec.get("invalid"):
            self._rehold_sids(released)
            raise CalibrationError(
                f"id {sid}: {rec['invalid']} during the hand-push sweep; the "
                "encoder readings jumped. Check the servo cable/connector and "
                "push slowly through one clean sweep, then try again")
        try:
            preview = self._build_preview(rec, pos)
        except CalibrationError:
            self._rehold_sids(released)
            raise
        name = str(rec["name"])
        entry = self.entries[name]
        entry["measure"] = preview
        entry["status"] = "draft"
        entry["updated_at"] = _iso_now()
        # Hold the whole arm again at the pose the operator just left it in;
        # every goal is re-captured first, so nothing snaps back to an old goal.
        held, limp = self._rehold_sids(released)
        if sid not in held:
            preview["warnings"].insert(0, {
                "level": "warn", "code": "outside_limits",
                "text": "关节停在旧软限位之外，仍保持松力矩；写入后会自动归位",
            })
        stuck = [s for s in limp if s != sid]
        if stuck:
            names = "、".join(self._name_for_id(s) for s in stuck)
            preview["warnings"].insert(0, {
                "level": "warn", "code": "arm_not_held",
                "text": f"{names} 未能上力矩；先手动处理这（些）关节再写入",
            })
        return [self._result(
            True, "record_mark",
            f"id {sid}: span {preview['span']} counts; preview ready",
            id=sid, name=name, marks=2, value=pos, preview=preview)]

    def _cmd_record_cancel(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        self._stop_sampler()
        rec, self._recording = self._recording, None
        entry = self.entries[name]
        if entry["measure"] is not None:
            entry["measure"] = None
            if entry["status"] == "draft":
                entry["status"] = "calibrated" if entry["written_at"] else "unknown"
        pos = int(self._read_feedback(sid)["pos"])
        self._rehold_sids((rec or {}).get("released") or [sid])
        return [self._result(True, "record_cancel",
                             f"id {sid}: recording cancelled, nothing written",
                             id=sid, name=name, pos=pos)]

    def _cmd_apply(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._require_confirm(data, "apply")
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        entry = self.entries[name]
        preview = entry["measure"]
        if not self._valid_measure(preview):
            raise CalibrationError(
                "nothing measured for this joint; record both ends first")
        # The hand push left the whole arm limp; the write + three-point
        # verification must start from a held arm or the ramp drags a falling
        # arm and the tracking numbers are meaningless.
        self._require_arm_held()
        homing = int(preview["new"]["homing"])
        lo = int(preview["new"]["range"][0])
        hi = int(preview["new"]["range"][1])
        if abs(homing) > MAX_HOMING:
            raise CalibrationError(
                f"refusing homing {homing}: above the {MAX_HOMING} limit")
        old_homing = decode_homing(self.io.read_homing(sid))  # type: ignore[union-attr]
        old_limits = self._limits(sid)

        def _widen() -> None:
            self.io.write_limit(sid, "min", POS_MIN)  # type: ignore[union-attr]
            self.io.write_limit(sid, "max", POS_MAX)  # type: ignore[union-attr]

        def _restore_limits() -> None:
            self.io.write_limit(sid, "min", int(old_limits[0]))  # type: ignore[union-attr]
            self.io.write_limit(sid, "max", int(old_limits[1]))  # type: ignore[union-attr]

        # 0) Widen the servo's own min/max while torque is off.  A new homing
        #    moves the reported position, and the servo clamps Goal_Position to
        #    its *current* limit registers -- without this the joint would jump
        #    to the old edge the moment torque came back.
        self._with_torque_off(sid, _widen)
        try:
            # 1) homing. A failure here means the limits are still widened, so
            #    the except branch below must restore them.
            self._write_homing_checked(sid, homing, old_homing)
            # 1b) If the joint was moved past a recorded end after marking, its
            #     new position is outside [lo, hi]; writing the limits now would
            #     clamp the goal and make the servo jump to the edge.  The
            #     limits are still widened here, so walk it back first.
            pos_now = int(self._read_feedback(sid)["pos"])
            inside = clamp(pos_now, lo, hi)
            if inside != pos_now:
                self._ramp(sid, inside, self.goto_step, self.goto_dwell, "apply")
            # 2) limits.
            self._cmd_write_limits({"id": sid, "min": lo, "max": hi,
                                    "confirm": True})
        except Exception:
            # Put the old frame back: "new homing + stale limits" (or widened
            # limits left behind) is the nastiest half-state we can create.
            try:
                self._with_torque_off(
                    sid, lambda: self.io.write_homing(sid, old_homing))  # type: ignore[union-attr]
            except Exception:  # noqa: BLE001 - best effort rollback
                pass
            try:
                self._with_torque_off(sid, _restore_limits)
            except Exception:  # noqa: BLE001 - best effort rollback
                pass
            raise
        entry["homing_draft"] = homing
        entry["range_draft"] = [lo, hi]
        entry["status"] = "calibrated"
        entry["written_at"] = _iso_now()
        entry["updated_at"] = _iso_now()
        entry["measure"] = None
        entry["stale_reason"] = None
        self.ref[name]["homing_offset"] = int(homing)
        self.ref[name]["range_min"] = int(lo)
        self.ref[name]["range_max"] = int(hi)
        # 3) verification. It cannot undo the write; it only decides the chip.
        try:
            messages = self._cmd_verify({"id": sid})
            result = next((m for m in messages if m.get("type") == "cal.result"), {})
            max_error = int(result.get("max_error", 0))
            points = result.get("points")
            self._session_verified.add(name)
            entry["verified_at"] = _iso_now()
            auto = {"exported": False}
            # Keep the LeRobot JSON in sync after a *verified* write.  Exporting
            # only here (not on a failed verify) avoids putting unverified values
            # into the final calibration file.  _cmd_export backs up first.
            if bool(data.get("auto_export", True)):
                try:
                    self._cmd_export({"confirm": True})
                    auto = {"exported": True, "export_path": str(self.export_path)}
                except Exception as exc:  # noqa: BLE001 - calibration still valid
                    auto = {"exported": False, "export_error": str(exc)}
            return [self._result(
                True, "apply",
                f"id {sid}: homing {homing}, limits {lo}..{hi}, "
                f"max tracking error {max_error} counts"
                + ("; JSON exported" if auto.get("exported") else
                   "; JSON NOT exported" if auto.get("export_error") else ""),
                id=sid, name=name, written=True, verified=True, homing=homing,
                range=[lo, hi], max_error=max_error, points=points, **auto)]
        except CalibrationError as exc:
            self._session_verified.discard(name)
            return [self._result(
                True, "apply",
                f"id {sid}: written {homing} / {lo}..{hi} but verification "
                f"failed: {exc}",
                id=sid, name=name, written=True, verified=False, homing=homing,
                range=[lo, hi], verify_error=str(exc), exported=False)]

    def _cmd_replay(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        self._require_arm_held()
        lo, hi = self._effective_range_locked(name)
        limit_lo, limit_hi = self._limits(sid)
        lo = max(int(lo), int(limit_lo), POS_MIN)
        hi = min(int(hi), int(limit_hi), POS_MAX)
        if hi - lo < VERIFY_MIN_SPAN:
            raise CalibrationError(
                f"id {sid}: range {lo}..{hi} is too small to replay")
        margin = min(40, max(10, (hi - lo) // 10))
        points = [lo + margin, hi - margin, (lo + hi) // 2]
        finals: list[int] = []
        max_error = 0
        for target in points:
            got = self._ramp(sid, target, self.goto_step, self.goto_dwell, "replay")
            finals.append(got)
            max_error = max(max_error, abs(got - target))
        verified = max_error <= TRACK_ERR
        if verified:
            entry = self.entries[name]
            entry["verified_at"] = _iso_now()
            self._session_verified.add(name)
        return [self._result(
            True, "replay",
            f"id {sid}: replayed {lo}..{hi}, max tracking error {max_error} counts",
            id=sid, name=name, points=finals, max_error=max_error,
            verified=verified, range=[lo, hi])]

    def _cmd_reverify(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        """Touch both mechanical stops and compare with the stored baseline.

        This is the only software check that can see a mechanical re-assembly:
        the EEPROM numbers do not move when a horn is re-seated, but the raw
        reading at the hard stop does.  It deliberately runs slowly and pushes
        at most ``REVERIFY_PUSH`` counts past the soft limit.
        """
        self._require_confirm(data, "reverify")
        sid = self._int_field(data, "id")
        name = self._require_position_joint(sid)
        self._require_arm_held()
        entry = self.entries[name]
        lo, hi = self._effective_range_locked(name)
        found: list[int] = []
        for start, direction in ((int(lo), -1), (int(hi), +1)):
            value = self._push_into_stop(sid, start, direction)
            if value is not None:
                found.append(int(value))
        if len(found) < 2:
            return [self._result(
                False, "reverify",
                f"id {sid}: no hard stop found within {REVERIFY_PUSH} counts "
                "on both ends; nothing changed",
                id=sid, name=name, baseline=False, verdict="unknown",
                hard=[None, None], delta=[None, None])]
        hard = [found[0], found[1]]
        ref = entry["hard_ends"]
        if not ref:
            entry["hard_ends"] = hard
            entry["hard_ends_at"] = _iso_now()
            return [self._result(
                True, "reverify",
                f"id {sid}: baseline stored {hard[0]}..{hard[1]}; run this "
                "again after the next disassembly to compare",
                id=sid, name=name, baseline=True, hard=hard, delta=[0, 0],
                verdict="baseline")]
        delta = [wrap_signed(hard[0] - int(ref[0])),
                 wrap_signed(hard[1] - int(ref[1]))]
        worst = max(abs(delta[0]), abs(delta[1]))
        verdict = "ok" if worst <= 12 else ("warn" if worst <= 48 else "bad")
        if verdict != "ok":
            entry["stale_reason"] = f"硬限位偏差 {worst} counts（复验 {_iso_now()}）"
            self._session_verified.discard(name)
        return [self._result(
            True, "reverify",
            f"id {sid}: hard stops {hard[0]}..{hard[1]}, baseline "
            f"{ref[0]}..{ref[1]}, delta {delta[0]:+d}/{delta[1]:+d} counts ({verdict})",
            id=sid, name=name, baseline=False, hard=hard,
            baseline_ends=list(ref), delta=delta, verdict=verdict)]

    def _cmd_mark_mechanical(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        note = str(data.get("note") or "").strip()[:160]
        event = {"at": _iso_now(), "note": note}
        self._mechanical_events.append(event)
        del self._mechanical_events[:-50]
        changed = 0
        for name, entry in self.entries.items():
            if NAME_INFO[name]["kind"] != "position":
                continue
            entry["stale_reason"] = note or "标记过机械改动"
            entry["verified_at"] = None
            changed += 1
        self._session_verified.clear()
        return [self._result(
            True, "mark_mechanical",
            f"{changed} joints marked stale; re-check the hard stops before "
            "trusting this calibration",
            event=event, count=changed)]

    def _cmd_preflight(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        preflight = self._run_preflight_locked()
        return [self._result(
            True, "preflight",
            ("preflight ok: EEPROM matches the reference file" if preflight["ok"]
             else f"preflight found {len(preflight['issues'])} difference(s)"),
            preflight=preflight)]

    # -- v2 helpers -------------------------------------------------------
    def _build_preview(self, rec: dict[str, Any], last_pos: int) -> dict[str, Any]:
        sid = int(rec["sid"])
        name = str(rec["name"])
        if self.io is None:
            raise CalibrationError("not connected")
        low_cont = int(rec["min"])
        high_cont = int(rec["max"])
        span = high_cont - low_cont
        if span < MIN_PUSH_SPAN:
            raise CalibrationError(
                f"measured span {span} counts is too small -- did the joint "
                "actually move? Push it through its range and mark again")
        if span > POS_MAX:
            raise CalibrationError(
                f"measured span {span} counts exceeds one turn (4095); a sweep "
                "must be less than 360 degrees")
        old_homing = decode_homing(self.io.read_homing(sid))
        # ``total`` is a continuous coordinate that starts at 0 on the first
        # sample, so map it back to a reported position before doing any
        # register arithmetic -- otherwise a sweep that starts away from 0
        # would re-home the joint by the start offset.
        start = int(rec["start_pos"])
        low_raw = (start + low_cont) % 4096
        high_raw = (start + high_cont) % 4096
        encoder_low = (low_raw + old_homing) % 4096
        desired_low = LOW_MARGIN
        if desired_low + span > POS_MAX - LOW_MARGIN:
            desired_low = POS_MAX - LOW_MARGIN - span
        if desired_low < 0:
            raise CalibrationError(
                f"span {span} does not fit into the 0..4095 register with a "
                f"{LOW_MARGIN}-count margin at both ends")
        new_homing = wrap_signed(encoder_low - desired_low)
        if abs(new_homing) > MAX_HOMING:
            raise CalibrationError(
                f"re-homing would need offset {new_homing} (limit {MAX_HOMING}); "
                "the position loop is unreliable there -- re-seat the horn or "
                "start the sweep from another pose")
        ref = self.ref[name]
        old_range = [int(ref["range_min"]), int(ref["range_max"])]
        new_range = [int(desired_low), int(desired_low + span)]
        span_deg = round(span * 360.0 / 4096.0, 1)
        warnings: list[dict[str, Any]] = []
        if rec.get("wrap"):
            warnings.append({"level": "info", "code": "wrap",
                             "text": "读数跨过 0/4095，已按连续行程结算（正常现象）"})
        if rec.get("glitches"):
            warnings.append({"level": "warn", "code": "glitch",
                             "text": f"忽略了 {rec['glitches']} 个异常采样（读数跳变）；如果多次出现请检查排线/插头"})
        old_span = old_range[1] - old_range[0]
        delta_pct = None
        if old_span > 0:
            delta_pct = round((span - old_span) / old_span * 100.0, 2)
            tolerance = max(int(0.05 * old_span), 60)
            if abs(span - old_span) > tolerance:
                warnings.append({
                    "level": "warn", "code": "span_drift",
                    "text": (f"跨度 {span} 与参考 {old_span} 相差 "
                             f"{span - old_span:+d} counts（{delta_pct:+.1f}%，"
                             f"容差 ±{tolerance}）；检查是否有东西挡住、线束变紧"
                             "或舵盘重装过"),
                })
        if abs(new_homing) > 1700:
            warnings.append({
                "level": "warn", "code": "homing_near_limit",
                "text": f"新零偏 {new_homing} 已接近 ±{MAX_HOMING} 的可靠边界"})
        for index, mark in enumerate(rec.get("marks") or [], start=1):
            away = min(abs(int(mark) - low_cont), abs(int(mark) - high_cont))
            if span > 0 and away > 0.10 * span:
                warnings.append({
                    "level": "warn", "code": "mark_not_at_end",
                    "text": (f"第 {index} 次标记离最近的端点还有 {away} counts"
                             f"（{away * 360.0 / 4096:.1f}°），可能没推到位"),
                })
        if not warnings:
            warnings.append({"level": "ok", "code": "clean", "text": "无异常"})
        return {
            "low": int(low_raw),
            "high": int(high_raw),
            "span": int(span),
            "span_deg": span_deg,
            "wrap": bool(rec.get("wrap")),
            "old": {"homing": int(old_homing), "range": old_range},
            "new": {"homing": int(new_homing), "range": new_range},
            "span_delta_pct": delta_pct,
            "warnings": warnings,
            "at": _iso_now(),
            "last_pos": int(last_pos),
            "samples": int(rec.get("samples", 0)),
        }

    def _rehold(self, sid: int, pos: int) -> bool:
        """Re-apply torque at ``pos`` -- but only if that pose is legal.

        Writing a goal outside the servo's own min/max would make the servo
        snap to the clamped limit the moment torque comes back.  Returning
        ``False`` means the joint stays limp and the UI must say so.
        """
        if self.io is None:
            return False
        try:
            lo, hi = self._limits(sid)
            if not lo <= int(pos) <= hi:
                return False
            self.io.write_goal(sid, int(pos))
            self.io.set_torque(sid, 1)
            return True
        except Exception:  # noqa: BLE001 - staying limp is the safe fallback
            return False

    # -- v2: arm-wide torque helpers --------------------------------------
    # A hand push needs the whole arm free, not only the joint being marked:
    # see the comment in ``_cmd_record_begin``.  Everything below keeps the
    # release/re-hold symmetric so a dropped client (tab closed, WS error)
    # cannot leave the arm limp.
    def _arm_sids(self) -> list[int]:
        """IDs of the six arm joints on the connected board.

        Head pan/tilt (board A) and the wheels (board B) are excluded: a head
        joint is released on its own, and the wheels are velocity-mode.
        """
        if self.io is None or self.board is None:
            return []
        return [int(sid) for sid, name in BOARDS[self.board]["names"].items()
                if "arm" in name and NAME_INFO[name]["kind"] == "position"]

    def _release_scope(self, sid: int) -> list[int]:
        """Free the arm for a hand push on ``sid`` and return what went limp.

        Fixing one arm joint while the other five hold position pins the arm in
        whatever pose it happened to be in; the operator then cannot re-pose to
        let the wrist reach its stops.  Head joints are independent of the arm,
        so only the joint itself is released there.
        """
        sids = self._arm_sids() if int(sid) in self._arm_sids() else [int(sid)]
        return self._release_sids(sids)

    def _release_sids(self, sids: list[int]) -> list[int]:
        released: list[int] = []
        for sid in sids:
            try:
                self.io.set_torque(int(sid), 0)  # type: ignore[union-attr]
                # Torque is off now, so putting back a limit that was widened
                # only to hold this joint cannot move it.
                self._restore_widened(int(sid))
                self._patch_cache(int(sid), torque=0)
                released.append(int(sid))
            except Exception as exc:  # noqa: BLE001 - one flaky servo is not fatal
                LOG.warning("record: could not release id %s: %s", sid, exc)
        return released

    def _hold_for_recording(self, sid: int, pos: int) -> bool:
        """Energise ``sid`` at ``pos`` even when that pose is outside its limits.

        A joint pushed around by hand often stops just outside its own
        Min/Max_Position_Limit -- the barely-closed gripper is the classic
        case.  The servo clamps Goal_Position to that limit, so simply enabling
        torque would snap the joint to the edge.  Widen by just enough to
        include ``pos`` and remember the original limits; ``_release_sids``
        restores them once torque is off again.  This is the same trick as
        ``tools/auto_calibrate.py::hold_all``, which is proven on this hardware.
        """
        if self.io is None:
            return False
        try:
            lo, hi = self._limits(int(sid))
        except Exception:  # noqa: BLE001
            return False
        if lo <= int(pos) <= hi:
            return self._rehold(int(sid), int(pos))
        try:
            self.io.write_limit(int(sid), "min", min(int(lo), int(pos)))  # type: ignore[union-attr]
            self.io.write_limit(int(sid), "max", max(int(hi), int(pos)))  # type: ignore[union-attr]
            self.io.write_goal(int(sid), int(pos))  # type: ignore[union-attr]
            self.io.set_torque(int(sid), 1)  # type: ignore[union-attr]
        except Exception as exc:  # noqa: BLE001
            LOG.warning("record: could not hold id %s at %s: %s", sid, pos, exc)
            return False
        if int(sid) not in self._widened:
            self._widened[int(sid)] = (int(lo), int(hi))
        LOG.info("record: id %s held at %s outside limits %s..%s (widened)",
                 sid, pos, lo, hi)
        return True

    def _restore_widened(self, sid: int) -> None:
        """Put back a limit that was widened only to hold a limp joint."""
        old = self._widened.pop(int(sid), None)
        if old is None or self.io is None:
            return
        try:
            self.io.write_limit(int(sid), "min", int(old[0]))  # type: ignore[union-attr]
            self.io.write_limit(int(sid), "max", int(old[1]))  # type: ignore[union-attr]
        except Exception as exc:  # noqa: BLE001
            LOG.warning("record: could not restore limits on id %s: %s", sid, exc)

    def _rehold_sids(self, sids: list[int] | tuple[int, ...]) -> tuple[list[int], list[int]]:
        """Hold ``sids`` again at the pose they are in now.

        Every goal is re-captured before torque comes back, so a hand-moved
        joint never snaps toward a stale goal.  A joint that still cannot be
        energised is returned in ``limp`` so the caller can warn instead of
        lying about the arm being held.
        """
        held: list[int] = []
        limp: list[int] = []
        for raw in sids:
            sid = int(raw)
            try:
                pos = int(self.io.read_pos(sid))  # type: ignore[union-attr]
            except Exception:  # noqa: BLE001 - the joint may be gone
                limp.append(sid)
                continue
            if self._hold_for_recording(sid, pos):
                self._patch_cache(sid, torque=1)
                held.append(sid)
            else:
                self._patch_cache(sid, torque=0)
                limp.append(sid)
        return held, limp

    def _require_arm_held(self) -> None:
        """Refuse an automatic motion while part of the arm is still limp.

        Recording frees the whole arm; a ramp started from that state would
        drag a falling arm.  Re-hold whatever is limp (widening a limit when
        the joint rests just outside it, see ``_hold_for_recording``) and fail
        loudly, naming the joints the bus could not energise.
        """
        limp: list[int] = []
        for sid in self._arm_sids():
            try:
                if int(self.io.read_byte(sid, "torque")) != 0:  # type: ignore[union-attr]
                    continue
            except Exception:  # noqa: BLE001 - a read error is not "held"
                limp.append(sid)
                continue
            pos = int(self.io.read_pos(sid))  # type: ignore[union-attr]
            if self._hold_for_recording(sid, pos):
                self._patch_cache(sid, torque=1)
            else:
                limp.append(sid)
        if limp:
            names = "、".join(self._name_for_id(sid) for sid in limp)
            raise CalibrationError(
                f"{names} 仍处于松力矩；先处理这（些）关节再重放")

    def _write_homing_checked(self, sid: int, new_homing: int,
                              old_homing: int) -> None:
        if self.io is None:
            raise CalibrationError("not connected")
        before = int(self.io.read_pos(sid))

        def _write() -> None:
            self.io.write_homing(sid, int(new_homing))  # type: ignore[union-attr]
            back = decode_homing(self.io.read_homing(sid))  # type: ignore[union-attr]
            if back != int(new_homing):
                raise CalibrationError(
                    f"homing readback mismatch on id {sid}: wrote "
                    f"{new_homing}, read {back}")

        self._with_torque_off(sid, _write)
        after = int(self.io.read_pos(sid))
        shift = wrap_signed(after - before)
        expected = wrap_signed(int(old_homing) - int(new_homing))
        if abs(wrap_signed(shift - expected)) > 12:
            try:
                self._with_torque_off(
                    sid, lambda: self.io.write_homing(sid, old_homing))  # type: ignore[union-attr]
            except Exception:  # noqa: BLE001 - best effort
                pass
            raise CalibrationError(
                f"homing shift on id {sid} did not verify (got {shift}, "
                f"expected {expected}); the old offset was restored")

    def _push_into_stop(self, sid: int, start: int, direction: int) -> int | None:
        """Slowly push one end into its mechanical stop; return where it stopped."""
        if self.io is None:
            raise CalibrationError("not connected")
        old_lo, old_hi = self._limits(sid)
        new_lo, new_hi = int(old_lo), int(old_hi)
        if direction < 0:
            new_lo = max(POS_MIN, int(old_lo) - REVERIFY_PUSH)
        else:
            new_hi = min(POS_MAX, int(old_hi) + REVERIFY_PUSH)
        if (new_lo, new_hi) == (int(old_lo), int(old_hi)):
            return None  # already at the register edge: no room to probe

        def _widen() -> None:
            self.io.write_limit(sid, "min", new_lo)  # type: ignore[union-attr]
            self.io.write_limit(sid, "max", new_hi)  # type: ignore[union-attr]

        self._with_torque_off(sid, _widen)
        found: int | None = None
        try:
            self._ramp(sid, int(start), self.goto_step, self.goto_dwell, "reverify")
            pos = int(self._read_feedback(sid)["pos"])
            goal = pos
            last_progress = time.monotonic()
            for _ in range(max(1, REVERIFY_PUSH // REVERIFY_STEP)):
                self._check_abort(sid, "reverify")
                goal = clamp(goal + direction * REVERIFY_STEP, POS_MIN, POS_MAX)
                self.io.write_goal(sid, goal)  # type: ignore[union-attr]
                time.sleep(0.03)
                feedback = self._read_feedback(sid)
                self._check_safety_confirmed(sid, feedback, "reverify")
                now_pos = int(feedback["pos"])
                if now_pos != pos:
                    pos = now_pos
                    last_progress = time.monotonic()
                    continue
                if time.monotonic() - last_progress >= REVERIFY_STALL:
                    found = pos
                    break
        finally:
            # Put the soft limits back even after an abort: leaving them wide
            # open is exactly the failure mode this script must not create.
            # Return inside the old soft range *while the limits are still
            # widened*, then restore the limits; restoring first and ramping
            # afterwards would clamp the goal/jump at the old edge.
            try:
                self._ramp(sid, clamp(int(start), int(old_lo), int(old_hi)),
                           self.goto_step, self.goto_dwell, "reverify")
            except Exception:  # noqa: BLE001 - reported by the caller
                pass
            try:
                self._with_torque_off(sid, lambda: (
                    self.io.write_limit(sid, "min", int(old_lo)),  # type: ignore[union-attr]
                    self.io.write_limit(sid, "max", int(old_hi)),  # type: ignore[union-attr]
                ))
            except Exception:  # noqa: BLE001 - reported by the caller
                pass
        return found

    # -- v2 sampler -------------------------------------------------------
    def _start_sampler(self) -> None:
        if self._sampler_thread is not None and self._sampler_thread.is_alive():
            return
        self._sampler_stop.clear()
        self._sampler_thread = threading.Thread(
            target=self._sampler_loop, name="cal-sampler", daemon=True)
        self._sampler_thread.start()

    def _stop_sampler(self) -> None:
        self._sampler_stop.set()
        thread, self._sampler_thread = self._sampler_thread, None
        if (thread is not None and thread.is_alive()
                and thread is not threading.current_thread()):
            thread.join(timeout=0.5)

    def _sampler_loop(self) -> None:
        while not self._sampler_stop.wait(SAMPLER_PERIOD):
            rec = self._recording
            if rec is None or self.io is None or self._moving is not None:
                continue
            # Safety net: a tab closed mid-recording would leave the arm limp
            # forever.  After ten minutes with no mark, drop it and hold again.
            if time.monotonic() - float(rec.get("last_mark", 0)) > RECORD_IDLE_ABORT:
                LOG.warning("record: id %s idle for %ss, cancelling", rec.get("sid"),
                            RECORD_IDLE_ABORT)
                self._stop_sampler()
                self._recording = None
                try:
                    self._rehold_sids(rec.get("released") or [int(rec["sid"])])
                except Exception:  # noqa: BLE001 - best effort
                    pass
                continue
            try:
                pos = int(self.io.read_pos(int(rec["sid"])))
            except Exception:  # noqa: BLE001 - a lost frame is not fatal
                continue
            with self._rec_lock:
                if self._recording is not rec:
                    continue
                self._add_sample(rec, pos)

    @staticmethod
    def _add_sample(rec: dict[str, Any], pos: int, allow_jump: bool = False) -> None:
        """Append one sample, unwrapping a genuine 0/4095 crossing.

        A jump is only folded when it happens *at the seam* (4094 -> 2).  A big
        jump in the middle of the range means samples were lost (20-30 % of
        frames are dropped on this bus), and the raw delta is then the true
        travel -- folding it would invent a wrap that never happened.
        """
        last = int(rec["last_raw"])
        delta = int(pos) - last
        # A forward crossing (4090 -> 3) shows up as a large NEGATIVE delta and
        # a backward crossing (3 -> 4090) as a large POSITIVE one; both are only
        # real when the two ends sit on opposite sides of the seam.
        seam = False
        if delta > WRAP_JUMP:
            if last <= SEAM_WINDOW and pos >= POS_MAX - SEAM_WINDOW:
                delta -= 4096
                seam = True
                rec["wrap"] = True
        elif delta < -WRAP_JUMP:
            if last >= POS_MAX - SEAM_WINDOW and pos <= SEAM_WINDOW:
                delta += 4096
                seam = True
                rec["wrap"] = True
        if abs(delta) > MAX_SAMPLE_STEP and not seam and not allow_jump:
            # A dropped frame or a noisy bus read can jump thousands of counts.
            # Treating that as real travel is what inflated a shoulder span to
            # 14432 (3.5 turns) without the joint ever turning.  Drop the
            # sample and keep comparing against the last good one.
            rec["glitches"] = int(rec.get("glitches", 0)) + 1
            if rec["glitches"] >= 8:
                rec["invalid"] = f"{rec['glitches']} implausible samples"
            return
        rec["last_raw"] = int(pos)
        total = int(rec["total"]) + delta
        rec["total"] = total
        rec["min"] = min(int(rec["min"]), total)
        rec["max"] = max(int(rec["max"]), total)
        rec["samples"] = int(rec["samples"]) + 1

    def _run_preflight_locked(self) -> dict[str, Any]:
        """Compare the connected board's EEPROM with the reference file."""
        issues: list[dict[str, Any]] = []
        if self.io is None or self.board is None:
            self._preflight = {"checked_at": None, "ok": True, "issues": []}
            return self._preflight
        for sid, name in BOARDS[self.board]["names"].items():
            if NAME_INFO[name]["kind"] != "position" or name not in self._ref_present:
                continue
            ref = self.ref[name]
            try:
                hw_homing = decode_homing(self.io.read_homing(sid))
                hw_lo, hw_hi = self._limits(sid)
            except Exception:  # noqa: BLE001 - one flaky servo is not fatal
                continue
            d_homing = wrap_signed(hw_homing - int(ref["homing_offset"]))
            d_lo = int(hw_lo) - int(ref["range_min"])
            d_hi = int(hw_hi) - int(ref["range_max"])
            if d_homing:
                issues.append({"name": name, "kind": "homing",
                               "file": int(ref["homing_offset"]),
                               "hw": hw_homing, "delta": d_homing})
            if d_lo or d_hi:
                issues.append({"name": name, "kind": "limits",
                               "file": [int(ref["range_min"]), int(ref["range_max"])],
                               "hw": [int(hw_lo), int(hw_hi)],
                               "delta": [d_lo, d_hi]})
        self._preflight = {"checked_at": _iso_now(), "ok": not issues,
                           "issues": issues}
        return self._preflight

    def _cmd_export(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        self._require_confirm(data, "export")
        # P2-3: no caller-supplied path -- the WS API must not be able to write
        # arbitrary files.  sim always writes <robot_id>.sim.json, real mode
        # always writes calibration/lerobot/<robot_id>.json (+ cache copy).
        if data.get("path"):
            raise CalibrationError(
                "cal.export does not accept a 'path' override; it always writes "
                f"{self.sim_export_path if self.sim else self.export_path}")
        out: dict[str, Any] = {}
        existing = self._read_json(self.export_path)
        if isinstance(existing, dict):
            out.update(existing)
        missing: list[str] = []
        for name in JOINT_ORDER:
            info = NAME_INFO[name]
            sid = int(info["id"])
            entry = self.entries[name]
            ref = self.ref[name]
            if info["kind"] == "velocity":
                homing, lo, hi = 0, POS_MIN, POS_MAX
            else:
                homing = entry["homing_draft"]
                if (homing is None and self.io is not None
                        and info["board"] == self.board):
                    try:
                        homing = decode_homing(self.io.read_homing(sid))
                    except Exception:  # noqa: BLE001 - fall back to the draft
                        homing = None
                if homing is None:
                    homing = int(ref["homing_offset"])
                draft = entry["range_draft"]
                if draft:
                    lo, hi = int(draft[0]), int(draft[1])
                else:
                    lo, hi = int(ref["range_min"]), int(ref["range_max"])
                if not (POS_MIN <= lo < hi <= POS_MAX):
                    if name in self._ref_present:
                        lo, hi = int(ref["range_min"]), int(ref["range_max"])
                    if not (POS_MIN <= lo < hi <= POS_MAX):
                        missing.append(name)
                        continue
                if name not in self._ref_present and not draft:
                    missing.append(name)
                    continue
            out[name] = {
                "id": sid,
                "drive_mode": int(ref.get("drive_mode", 0)),
                "homing_offset": int(clamp(int(homing), -2047, 2047)),
                "range_min": int(lo),
                "range_max": int(hi),
            }
        if missing:
            raise CalibrationError(
                f"cannot export: no calibration for {missing}; calibrate them "
                "first or run tools/auto_calibrate.py")
        for name in JOINT_ORDER:
            value = out[name]
            self.ref[name].update({
                "id": int(value["id"]),
                "drive_mode": int(value["drive_mode"]),
                "homing_offset": int(value["homing_offset"]),
                "range_min": int(value["range_min"]),
                "range_max": int(value["range_max"]),
            })
            self.entries[name]["status"] = "calibrated"
        target = self.sim_export_path if self.sim else self.export_path
        backup = None if self.sim else backup_calibration(target)
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            tmp = target.with_name(target.name + ".tmp")
            tmp.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n")
            os.replace(tmp, target)
        except Exception as exc:  # noqa: BLE001
            raise CalibrationError(f"cannot write {target}: {type(exc).__name__}: {exc}")
        cache_note = ""
        if self.sim:
            LOG.info("sim export: LeRobot cache copy skipped (real cache untouched)")
            cache_note = "; sim mode: cache copy skipped"
        else:
            try:
                cache_target = self._install_cache(target)
                cache_note = f"; cache copy {cache_target}"
            except Exception as exc:  # noqa: BLE001 - cache is disposable
                LOG.warning("LeRobot cache copy failed (ignored): %s", exc)
                cache_note = f"; cache copy failed ({type(exc).__name__}: {exc})"
        backup_note = f"; backup {backup.name}" if backup else ""
        return [self._result(True, "export",
                             f"exported {len(out)} joints -> {target}"
                             f"{backup_note}{cache_note}",
                             path=str(target), count=len(out), sim=self.sim,
                             backup=str(backup) if backup else None)]

    # -- commands: state helpers ------------------------------------------
    def _cmd_reset_joint(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        name = data.get("name")
        if name is not None:
            if name not in NAME_INFO:
                raise CalibrationError(f"unknown joint {name!r}")
        else:
            sid = self._int_field(data, "id")
            name = self._name_for_id(sid)
        self.entries[name] = self._default_entry(name)
        return [self._result(True, "reset_joint",
                             f"{name}: wizard state reset (EEPROM untouched)",
                             name=name, id=NAME_INFO[name]["id"])]

    def _cmd_auto_sweep(self, data: dict[str, Any]) -> list[dict[str, Any]]:
        if not data.get("confirm"):
            return [self._result(False, "auto_sweep",
                                 "auto_sweep needs confirm:true")]
        return [self._result(False, "auto_sweep",
                             "auto_sweep is not implemented yet (Phase 3 stub); "
                             "use record_limit + write_limits for now")]

    # -- persistence ------------------------------------------------------
    def _default_entry(self, name: str) -> dict[str, Any]:
        present = name in self._ref_present or (
            self.sim and NAME_INFO[name]["kind"] == "velocity")
        return {
            "step": 0,
            "homing_draft": None,
            "range_draft": None,
            "status": "calibrated" if present else "unknown",
            "updated_at": None,
            # v2: the measurement that is waiting for "写入并验证", plus the
            # evidence trail behind a green chip.
            "measure": None,
            "written_at": None,
            "verified_at": None,
            "stale_reason": None,
            "hard_ends": None,
            "hard_ends_at": None,
        }

    def _load_reference(self) -> dict[str, dict[str, Any]]:
        data = self._read_json(self.export_path)
        if not isinstance(data, dict):
            LOG.warning("calibration reference file not found: %s", self.export_path)
            data = {}
        self._ref_data = data
        self._ref_present = {name for name in JOINT_ORDER
                             if isinstance(data.get(name), dict)}
        ref: dict[str, dict[str, Any]] = {}
        for name in JOINT_ORDER:
            info = NAME_INFO[name]
            raw = data.get(name) if isinstance(data.get(name), dict) else {}
            try:
                entry = {
                    "id": int(raw.get("id", info["id"])),
                    "drive_mode": int(raw.get("drive_mode", 0)),
                    "homing_offset": int(raw.get("homing_offset", 0)),
                    "range_min": int(raw.get("range_min", POS_MIN)),
                    "range_max": int(raw.get("range_max", POS_MAX)),
                }
            except (TypeError, ValueError):
                entry = {"id": info["id"], "drive_mode": 0, "homing_offset": 0,
                         "range_min": POS_MIN, "range_max": POS_MAX}
            if info["kind"] == "velocity":
                entry["homing_offset"] = 0
                entry["range_min"], entry["range_max"] = POS_MIN, POS_MAX
            if not -2047 <= entry["homing_offset"] <= 2047:
                entry["homing_offset"] = 0
            if not POS_MIN <= entry["range_min"] < entry["range_max"] <= POS_MAX:
                entry["range_min"], entry["range_max"] = POS_MIN, POS_MAX
            ref[name] = entry
        return ref

    def _load_entries(self) -> dict[str, dict[str, Any]]:
        saved = {}
        raw = self._read_json(self.state_path)
        if isinstance(raw, dict) and isinstance(raw.get("joints"), dict):
            saved = raw["joints"]
        entries: dict[str, dict[str, Any]] = {}
        for name in JOINT_ORDER:
            entry = self._default_entry(name)
            value = saved.get(name) if isinstance(saved, dict) else None
            if isinstance(value, dict):
                step = value.get("step")
                if isinstance(step, int) and 0 <= step <= STEP_DONE:
                    entry["step"] = step
                homing = value.get("homing_draft")
                if isinstance(homing, int) and -2047 <= homing <= 2047:
                    entry["homing_draft"] = homing
                draft = value.get("range_draft")
                if isinstance(draft, (list, tuple)) and len(draft) == 2:
                    try:
                        lo, hi = int(draft[0]), int(draft[1])
                    except (TypeError, ValueError):
                        lo, hi = POS_MIN, POS_MAX
                    if POS_MIN <= lo < hi <= POS_MAX:
                        entry["range_draft"] = [lo, hi]
                status = value.get("status")
                if status in ("unknown", "calibrated", "draft", "error"):
                    entry["status"] = status
                updated = value.get("updated_at")
                if isinstance(updated, str):
                    entry["updated_at"] = updated
                measure = value.get("measure")
                if self._valid_measure(measure):
                    entry["measure"] = measure
                written = value.get("written_at")
                if isinstance(written, str):
                    entry["written_at"] = written
                verified = value.get("verified_at")
                if isinstance(verified, str):
                    entry["verified_at"] = verified
                stale = value.get("stale_reason")
                if isinstance(stale, str):
                    entry["stale_reason"] = stale
                hard = value.get("hard_ends")
                if isinstance(hard, (list, tuple)) and len(hard) == 2:
                    try:
                        h_lo, h_hi = int(hard[0]), int(hard[1])
                    except (TypeError, ValueError):
                        h_lo = h_hi = -1
                    if POS_MIN <= h_lo <= POS_MAX and POS_MIN <= h_hi <= POS_MAX:
                        entry["hard_ends"] = [h_lo, h_hi]
                        at = value.get("hard_ends_at")
                        if isinstance(at, str):
                            entry["hard_ends_at"] = at
            entries[name] = entry
        return entries

    def _load_mechanical_events(self) -> list[dict[str, Any]]:
        raw = self._read_json(self.state_path)
        events = raw.get("mechanical_events") if isinstance(raw, dict) else None
        if not isinstance(events, list):
            return []
        clean: list[dict[str, Any]] = []
        for event in events[-50:]:
            if isinstance(event, dict) and isinstance(event.get("at"), str):
                clean.append({"at": event["at"],
                              "note": str(event.get("note") or "")[:160]})
        return clean

    @staticmethod
    def _valid_measure(measure: Any) -> bool:
        """Shape check for a persisted measurement draft (never trust the file)."""
        if not isinstance(measure, dict):
            return False
        new = measure.get("new")
        if not isinstance(new, dict):
            return False
        homing = new.get("homing")
        rng = new.get("range")
        if isinstance(homing, bool) or not isinstance(homing, int):
            return False
        if not isinstance(rng, (list, tuple)) or len(rng) != 2:
            return False
        try:
            lo, hi = int(rng[0]), int(rng[1])
        except (TypeError, ValueError):
            return False
        return -2047 <= homing <= 2047 and POS_MIN <= lo < hi <= POS_MAX

    def _save_entries_locked(self) -> None:
        payload = {
            "version": STATE_VERSION,
            "robot_id": self.robot_id,
            "updated_at": _iso_now(),
            "mechanical_events": list(self._mechanical_events[-50:]),
            "joints": {
                name: {
                    "step": int(entry["step"]),
                    "homing_draft": entry["homing_draft"],
                    "range_draft": list(entry["range_draft"]) if entry["range_draft"] else None,
                    "status": entry["status"],
                    "updated_at": entry["updated_at"],
                    "measure": entry["measure"],
                    "written_at": entry["written_at"],
                    "verified_at": entry["verified_at"],
                    "stale_reason": entry["stale_reason"],
                    "hard_ends": list(entry["hard_ends"]) if entry["hard_ends"] else None,
                    "hard_ends_at": entry["hard_ends_at"],
                }
                for name, entry in self.entries.items()
            },
        }
        try:
            self.state_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.state_path.with_name(self.state_path.name + ".tmp")
            tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n")
            os.replace(tmp, self.state_path)
            self._last_saved = payload["updated_at"]
        except Exception as exc:  # noqa: BLE001 - persistence is best effort
            LOG.warning("cannot persist calibration state to %s: %s",
                        self.state_path, exc)

    @staticmethod
    def _read_json(path: Path) -> Any:
        try:
            if path.is_file():
                return json.loads(path.read_text())
        except Exception as exc:  # noqa: BLE001
            LOG.warning("cannot read %s: %s", path, exc)
        return None

    # -- motor model ------------------------------------------------------
    def _effective_range_locked(self, name: str) -> list[int]:
        info = NAME_INFO[name]
        if info["kind"] == "velocity":
            return [POS_MIN, POS_MAX]
        entry = self.entries[name]
        draft = entry["range_draft"]
        if draft and POS_MIN <= int(draft[0]) < int(draft[1]) <= POS_MAX:
            return [int(draft[0]), int(draft[1])]
        ref = self.ref[name]
        lo, hi = int(ref["range_min"]), int(ref["range_max"])
        if POS_MIN <= lo < hi <= POS_MAX:
            return [lo, hi]
        return [POS_MIN, POS_MAX]

    def _status_label(self, name: str, entry: dict[str, Any],
                      drift: dict[str, Any] | None) -> str:
        """Chip text, in the exact priority order the UI contract fixes.

        Only "本次已验" is green: a persisted ``verified_at`` is evidence of an
        earlier session, not of the robot in front of you.
        """
        if drift is not None and (drift.get("homing")
                                  or any(drift.get("limits") or [])):
            return "有漂移"
        if entry["stale_reason"]:
            return "可能失效"
        if name in self._session_verified:
            return "本次已验"
        if entry["measure"] is not None or entry["status"] == "draft":
            return "待写入"
        if entry["status"] == "calibrated":
            # A JSON entry is a record, not proof that *this* robot was written.
            # Only a written_at timestamp (this install) earns "已写入".
            return "已写入" if entry["written_at"] else "有记录"
        if entry["status"] == "error":
            return "读失败"
        return "无记录"

    def _build_motors_locked(self) -> list[dict[str, Any]]:
        motors: list[dict[str, Any]] = []
        for name in JOINT_ORDER:
            info = NAME_INFO[name]
            entry = self.entries[name]
            ref = self.ref[name]
            kind = info["kind"]
            sid = int(info["id"])
            eff_range = self._effective_range_locked(name)
            status = entry["status"] or (
                "calibrated" if name in self._ref_present else "unknown")
            homing = entry["homing_draft"]
            if homing is None:
                homing = int(ref["homing_offset"]) if name in self._ref_present else 0
            if kind == "velocity":
                homing = 0
            motor: dict[str, Any] = {
                "name": name,
                "board": info["board"],
                "id": sid,
                "kind": kind,
                "pos": (eff_range[0] + eff_range[1]) // 2,
                "goal": (eff_range[0] + eff_range[1]) // 2,
                "homing": int(homing),
                "range": eff_range,
                "limit": list(eff_range),
                "torque": 0,
                "mode": 1 if kind == "velocity" else 0,
                "load": 0,
                "temp": 0,
                "status": status,
                "step": int(entry["step"]),
                "step_name": STEP_NAMES[entry["step"]] if entry["step"] < STEP_DONE else "done",
                "online": False,
                "measure": entry["measure"],
                "written_at": entry["written_at"],
                "verified_at": entry["verified_at"],
                "verified_session": name in self._session_verified,
                "stale_reason": entry["stale_reason"],
                "hard_ends": entry["hard_ends"],
                "drift": None,
                "label": "",
            }
            drift: dict[str, Any] | None = None
            live = self.io is not None and info["board"] == self.board
            if live:
                try:
                    feedback = self.io.read_state(sid)  # type: ignore[union-attr]
                    motor.update({
                        "pos": int(feedback["pos"]),
                        "load": int(feedback.get("load", 0)),
                        "temp": int(feedback.get("temp", 0)),
                        "goal": int(self.io.read_goal(sid)),  # type: ignore[union-attr]
                        "homing": decode_homing(self.io.read_homing(sid)),  # type: ignore[union-attr]
                        "limit": [int(self.io.read_limit(sid, "min")),  # type: ignore[union-attr]
                                  int(self.io.read_limit(sid, "max"))],  # type: ignore[union-attr]
                        "torque": int(self.io.read_byte(sid, "torque")),  # type: ignore[union-attr]
                        "mode": int(self.io.read_byte(sid, "mode")),  # type: ignore[union-attr]
                        "online": True,
                    })
                    if kind == "velocity":
                        motor["homing"] = 0
                    # hardware vs the reference file: this is the only automatic
                    # signal that an EEPROM write / servo swap happened.  It can
                    # NOT see a mechanical re-assembly (the numbers do not move),
                    # which is what "我动过机械" and cal.reverify are for.
                    if name in self._ref_present and kind == "position":
                        # Compare the hardware against what THIS install last
                        # wrote (the state file), not only against the JSON.
                        # The JSON is only updated on export; comparing to it
                        # made a freshly calibrated joint look "drifted" after
                        # a page/server restart.
                        base_homing = entry["homing_draft"]
                        if base_homing is None:
                            base_homing = int(ref["homing_offset"])
                        base_range = entry["range_draft"]
                        if not (base_range and POS_MIN <= int(base_range[0])
                                < int(base_range[1]) <= POS_MAX):
                            base_range = [int(ref["range_min"]), int(ref["range_max"])]
                        drift = {
                            "homing": wrap_signed(int(motor["homing"])
                                                  - int(base_homing)),
                            "limits": [int(motor["limit"][0]) - int(base_range[0]),
                                       int(motor["limit"][1]) - int(base_range[1])],
                        }
                except Exception as exc:  # noqa: BLE001 - one flaky servo is not fatal
                    status = "error"
                    self._log_error(name, exc)
                    motor["status"] = "error"
                    motor["error"] = f"{type(exc).__name__}: {exc}"
            motor["drift"] = drift
            motor["label"] = self._status_label(name, entry, drift)
            motors.append(motor)
        with self._cache_lock:
            self._cache = motors
        return motors

    def _patch_cache(self, sid: int, **fields: Any) -> None:
        if self.board is None:
            return
        name = BOARDS[self.board]["names"].get(int(sid))
        if name is None:
            return
        with self._cache_lock:
            for motor in self._cache:
                if motor.get("name") == name:
                    motor.update({key: value for key, value in fields.items()
                                  if key in motor})
                    break

    def _state_payload(self, motors: list[dict[str, Any]]) -> dict[str, Any]:
        return {
            "type": "cal.state",
            "connected": self.io is not None,
            "board": self.board,
            "port": self.port,
            "sim": self.sim,
            "robot_id": self.robot_id,
            "export_path": str(self.export_path),
            "state_path": str(self.state_path),
            "motors": motors,
            "safety": self._safety(),
            "steps": [{"id": name, "label": STEP_LABELS[name]} for name in STEP_NAMES],
            "updated_at": self._last_saved,
            "preflight": self._preflight,
            "mechanical_events": list(self._mechanical_events[-50:]),
            "state_version": STATE_VERSION,
        }

    def _state_cached(self) -> dict[str, Any]:
        with self._cache_lock:
            motors = [_copy_motor(motor) for motor in self._cache]
        return self._state_payload(motors)

    def _safety(self) -> dict[str, Any]:
        return {
            "load_stop": LOAD_STOP,
            "temp_abort": TEMP_ABORT,
            "jog_max_delta": JOG_MAX_DELTA,
            "jog_step": JOG_STEP,
            "jog_dwell": JOG_DWELL,
            "goto_step": self.goto_step,
            "goto_dwell": self.goto_dwell,
            "track_err": TRACK_ERR,
            "stall_window": self.stall_window,
            "moving": self._moving,
            "abort_requested": self._abort.is_set(),
            "sim": self.sim,
        }

    # -- motion core ------------------------------------------------------
    @staticmethod
    def _arrival_tolerance(start: int, target: int) -> int:
        """Servo deadband accepted as "arrived": max(TRACK_ERR, travel * 0.005)."""
        travel = abs(int(target) - int(start))
        return max(TRACK_ERR, int(travel * ARRIVAL_SPAN_FRACTION))

    def _ramp(self, sid: int, target: int, step: int, dwell: float,
              action: str) -> int:
        """Ramp the goal to ``target`` in <=step count ticks, with guards.

        Robustness (QA report section 2.4): there is no tight wall-clock budget
        on the ramp.  On a loaded machine one 30 ms tick can take 3-5x that
        long, so a fixed ``distance/rate`` budget aborted gotos that were still
        moving (and even fired on the tick the goal reached the target).  The
        abort conditions are now:

          * no position change for ``stall_window`` seconds while the goal is
            still moving / has not been reached (a stuck joint), or
          * the last-resort runaway cap ``max(15 s, travel/rate * 10)``.

        Arrival is accepted within :meth:`_arrival_tolerance`, because the
        servos have a position deadband -- that is what turned a completed goto
        into a bogus "timeout at 1680 -> 1680".
        """
        if self.io is None:
            raise CalibrationError("no servo board connected")
        # a new ramp clears a previous E-STOP latch: abort stops this motion,
        # it must not poison the next command
        self._abort.clear()
        step = max(1, int(step))
        dwell = max(0.0, float(dwell))
        target = int(target)
        self._check_abort(sid, action)
        feedback = self._read_feedback(sid)
        self._check_safety_confirmed(sid, feedback, action)
        start = int(feedback["pos"])
        tolerance = self._arrival_tolerance(start, target)
        # Capture the current position as the goal *before* enabling torque.
        # If the joint was left limp (recording / homing write), Goal_Position
        # can still be a stale value in the old frame; enabling torque first
        # would make the servo snap to it (the "fast spin after calibration").
        limit_lo, limit_hi = self._limits(sid)
        if not (limit_lo <= start <= limit_hi):
            raise CalibrationError(
                f"id {sid}: current position {start} is outside servo limits "
                f"{limit_lo}..{limit_hi}; refusing to power it. Move it inside "
                "or widen the limits first.")
        goal = clamp(start, POS_MIN, POS_MAX)
        self.io.write_goal(sid, goal)
        self.io.set_torque(sid, 1)
        self._moving = {"id": int(sid), "action": action, "target": target}
        rate = step / dwell if dwell > 0 else float(step) * 1000.0
        hard_limit = max(MIN_RAMP_SECONDS,
                         abs(target - goal) / max(rate, 1.0) * RAMP_TIME_FACTOR)
        deadline = time.monotonic() + hard_limit
        last_pos = start
        last_progress = time.monotonic()
        try:
            # -- phase 1: step the goal towards the target -------------------
            while goal != target:
                self._check_abort(sid, action)
                goal += clamp(target - goal, -step, step)
                self.io.write_goal(sid, goal)
                if dwell:
                    time.sleep(dwell)
                self._check_abort(sid, action)
                feedback = self._read_feedback(sid)
                self._check_safety_confirmed(sid, feedback, action)
                pos = int(feedback["pos"])
                self._patch_cache(sid, pos=pos, goal=int(goal),
                                  load=int(feedback.get("load", 0)),
                                  temp=int(feedback.get("temp", 0)),
                                  torque=1)
                now = time.monotonic()
                if pos != last_pos:
                    last_pos, last_progress = pos, now
                elif now - last_progress >= self.stall_window:
                    raise CalibrationError(
                        f"id {sid}: {action} stalled at {pos} -> {target} "
                        f"(no position change for {self.stall_window:.1f}s)")
                if now > deadline:
                    raise CalibrationError(
                        f"id {sid}: {action} timeout at {pos} -> {target} "
                        f"after {hard_limit:.1f}s")
            # -- phase 2: let the servo settle into the goal deadband --------
            settle_deadline = time.monotonic() + max(4.0, 2.0 * self.stall_window)
            settle_pos = int(feedback["pos"])
            settle_progress = time.monotonic()
            while True:
                self._check_abort(sid, action)
                if dwell:
                    time.sleep(dwell)
                self._check_abort(sid, action)
                feedback = self._read_feedback(sid)
                self._check_safety_confirmed(sid, feedback, action)
                pos = int(feedback["pos"])
                error = abs(pos - target)
                self._patch_cache(sid, pos=pos, goal=target,
                                  load=int(feedback.get("load", 0)),
                                  temp=int(feedback.get("temp", 0)), torque=1)
                if error <= tolerance:
                    break
                now = time.monotonic()
                if pos != settle_pos:
                    settle_pos, settle_progress = pos, now
                elif now - settle_progress >= self.stall_window:
                    raise CalibrationError(
                        f"id {sid}: {action} stalled at {pos} -> {target} "
                        f"(no position change for {self.stall_window:.1f}s)")
                if now > settle_deadline:
                    raise CalibrationError(
                        f"id {sid}: {action} tracking error {error} at {target} "
                        f"(pos {pos})")
            return int(feedback["pos"])
        except AbortRequested:
            # E-STOP: stop pushing, hold the current position, release torque
            try:
                self.io.write_goal(sid, int(self._read_feedback(sid)["pos"]))
            except Exception:  # noqa: BLE001
                pass
            try:
                self.io.set_torque(sid, 0)
                self._patch_cache(sid, torque=0)
            except Exception:  # noqa: BLE001
                pass
            raise
        except CalibrationError:
            # never leave the goal ahead of a joint we just gave up on
            try:
                self.io.write_goal(sid, int(self._read_feedback(sid)["pos"]))
            except Exception:  # noqa: BLE001
                pass
            raise
        finally:
            self._moving = None

    # -- guards / lookups -------------------------------------------------
    def _require_connection(self) -> str:
        if self.io is None or self.board is None:
            raise CalibrationError(
                "no servo board connected; send cal.connect first "
                "(or start the server with --cal-sim)")
        return self.board

    def _name_for_id(self, sid: int) -> str:
        board = self._require_connection()
        names = BOARDS[board]["names"]
        sid = int(sid)
        if sid not in names:
            raise CalibrationError(
                f"board {board} has no servo id {sid} (valid ids: {sorted(names)})")
        return names[sid]

    def _require_position_joint(self, sid: int) -> str:
        name = self._name_for_id(sid)
        if NAME_INFO[name]["kind"] != "position":
            raise CalibrationError(
                f"id {sid} ({name}) is a velocity-mode wheel; position commands "
                "are not supported")
        return name

    def _read_feedback(self, sid: int) -> dict[str, int]:
        if self.io is None:
            raise CalibrationError("no servo board connected")
        return self.io.read_state(int(sid))

    def _check_abort(self, sid: int, action: str) -> None:
        """Raise as soon as ``cal.abort`` / E-STOP was requested."""
        if self._abort.is_set():
            raise AbortRequested(
                f"E-STOP: id {sid} {action} aborted by E-STOP")

    @staticmethod
    def _check_safety(feedback: dict[str, Any], action: str) -> None:
        load = int(feedback.get("load", 0))
        temp = int(feedback.get("temp", 0))
        if load > LOAD_STOP:
            raise SafetyAbort(
                f"load {load} > {LOAD_STOP} ({action}); motion aborted")
        if temp > TEMP_ABORT:
            raise SafetyAbort(
                f"temperature {temp} C > {TEMP_ABORT} C ({action}); motion aborted")

    def _check_safety_confirmed(self, sid: int, feedback: dict[str, Any], action: str) -> None:
        """Like _check_safety, but confirm a high temperature with a second read.

        A single 15-byte feedback block can carry a transient sensor value; a
        long replay should not abort on one noisy sample.  Load is still
        checked immediately; only temperature gets one confirmation.
        """
        load = int(feedback.get("load", 0))
        temp = int(feedback.get("temp", 0))
        if load > LOAD_STOP:
            raise SafetyAbort(
                f"load {load} > {LOAD_STOP} ({action}); motion aborted")
        if temp > TEMP_ABORT:
            time.sleep(0.15)
            try:
                again = int(self._read_feedback(int(sid)).get("temp", 0))
            except Exception:
                again = temp
            if again > TEMP_ABORT:
                raise SafetyAbort(
                    f"temperature {temp} -> {again} C > {TEMP_ABORT} C "
                    f"({action}); motion aborted")

    def _with_torque_off(self, sid: int, fn):
        """Run an EEPROM write with torque released, then hold the new position.

        Changing the homing offset or the position limits while torque is on
        makes the servo chase the old goal in the new frame; releasing torque
        and re-capturing the goal at the current position avoids that jump.
        """
        if self.io is None:
            raise CalibrationError("not connected")
        was_on = int(self.io.read_byte(sid, "torque")) != 0
        if was_on:
            self.io.set_torque(sid, 0)
        try:
            return fn()
        finally:
            if was_on:
                pos = int(self.io.read_pos(sid))
                lo, hi = self._limits(sid)
                if lo <= pos <= hi:
                    self.io.write_goal(sid, pos)
                    self.io.set_torque(sid, 1)
                else:
                    # Do NOT re-enable torque with a goal outside the new
                    # limits: the servo would snap to the clamped edge.
                    LOG.warning(
                        "id %s: position %s outside limits %s..%s after EEPROM "
                        "write; leaving torque OFF", sid, pos, lo, hi)
                    self.io.set_torque(sid, 0)
                    self._patch_cache(sid, torque=0)

    def _limits(self, sid: int) -> tuple[int, int]:
        if self.io is None:
            raise CalibrationError("no servo board connected")
        return (int(self.io.read_limit(int(sid), "min")),
                int(self.io.read_limit(int(sid), "max")))

    def _clamp_target(self, sid: int, target: int) -> int:
        limit_lo, limit_hi = self._limits(sid)
        lo = max(POS_MIN, min(limit_lo, POS_MAX))
        hi = max(POS_MIN, min(limit_hi, POS_MAX))
        if lo >= hi:
            raise CalibrationError(f"id {sid}: invalid servo limits {lo}..{hi}")
        return clamp(int(target), lo, hi)

    def _mark_step(self, name: str, minimum: int) -> None:
        entry = self.entries[name]
        if entry["step"] < minimum:
            entry["step"] = min(int(minimum), STEP_DONE)
            entry["updated_at"] = _iso_now()

    def _require_confirm(self, data: dict[str, Any], action: str) -> None:
        if data.get("confirm") is not True:
            raise CalibrationError(
                f"cal.{action} writes EEPROM/file state and needs confirm:true")

    def _int_field(self, data: dict[str, Any], key: str) -> int:
        value = data.get(key)
        if value is None:
            raise CalibrationError(f"missing field {key!r}")
        try:
            return int(value)
        except (TypeError, ValueError):
            raise CalibrationError(f"field {key!r} must be an integer, got {value!r}")

    def _install_cache(self, source: Path) -> Path:
        import shutil

        target = LEROBOT_CACHE_DIR / f"{self.robot_id}.json"
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
        LOG.info("LeRobot cache copy (regenerable): %s", target)
        return target

    def _disconnect_locked(self) -> None:
        # A recording holds a sampler thread and a limp arm: drop both before
        # the bus goes away, otherwise the thread spins on a closed port.
        self._stop_sampler()
        self._recording = None
        if self.io is not None:
            for sid in list(self._widened):
                self._restore_widened(sid)
            try:
                self.io.close()
            except Exception as exc:  # noqa: BLE001
                LOG.warning("error closing servo bus: %s", exc)
        self._widened.clear()
        self.io = None
        self.board = None
        self.port = None
        self._moving = None
        self._session_verified.clear()

    def _log_error(self, key: str, exc: Exception) -> None:
        message = f"{type(exc).__name__}: {exc}"
        if self._error_log.get(key) != message:
            self._error_log[key] = message
            LOG.warning("calibration %s: %s", key, message)

    # -- message helpers --------------------------------------------------
    @staticmethod
    def _result(ok: bool, action: str, message: str, **extra: Any) -> dict[str, Any]:
        payload = {"type": "cal.result", "ok": bool(ok), "action": action,
                   "message": message}
        payload.update({key: value for key, value in extra.items() if value is not None})
        return payload

    @staticmethod
    def _error(message: str, action: str | None = None, **extra: Any) -> dict[str, Any]:
        payload = {"type": "cal.error", "ok": False, "message": message}
        if action is not None:
            payload["action"] = action
        payload.update({key: value for key, value in extra.items() if value is not None})
        return payload


_HANDLERS = {
    "connect", "disconnect", "get_state", "torque", "jog", "goto",
    "set_homing", "record_limit", "write_limits", "set_mode", "verify",
    "export", "reset_joint", "auto_sweep", "abort",
    # v2
    "record_begin", "record_mark", "record_cancel", "apply", "replay",
    "reverify", "mark_mechanical", "preflight",
}


def _id_field(data: dict[str, Any]) -> dict[str, Any]:
    value = data.get("id")
    try:
        return {"id": int(value)} if value is not None else {}
    except (TypeError, ValueError):
        return {}

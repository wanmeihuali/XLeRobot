#!/usr/bin/env python3
"""Supervised, fully automatic calibration for XLeRobot servo boards.

The only human action is to stand next to the 12 V disconnect.  The script does
the rest by itself:

  1. preflight: scan the bus, check ids / modes / torque, voltage and temperature
  2. hold every joint at its current pose, then optionally move to the agreed
     initial pose from calibration/initial_pose.json
  3. for every position-mode joint:
       - travel toward the expected end from the reference calibration at the
         fast rate, then slow down for the last --slow-zone counts.  Only the
         slow phase is allowed to run into a mechanical stop, so the stop is
         always found gently and with a consistent criterion.
       - a stop is detected by "goal keeps advancing but the position does not
         follow" (plus a load / current guard); the joint then backs off.  If
         the stop turns up earlier than the reference predicted, the joint backs
         off and the approach is repeated slowly instead of trusting the fast
         phase.
       - measure the span and compare it with the reference calibration file.
         A span that is too different aborts the run instead of writing a bad
         offset (this catches cables, the cart, the other arm, a worn stop).
         The first run is compared with the manual reference with a 5 % band;
         later runs are compared with the previous auto-calibration with a 2 %
         band.  A re-seated horn does not change the span, only the phase, so
         that is reported separately as a homing-drift warning instead.
       - compute the homing offset that shifts the measured span into the
         register window with a margin at both ends.  Feetech convention:
         Present_Position = Actual_Position - Homing_Offset, so the new offset
         is  old - (desired_low - measured_low)
       - write the offset with the EEPROM lock handled, move the goal to the new
         reported position, read back and verify the shift
       - optionally write Min/Max_Position_Limit and run a bounded verification.
         The bounded verification stays inside the calibrated range, so it runs
         at the fast rate with no risk of touching a stop.
  4. move back to the initial pose (mapped through the new offsets) and keep
     torque on, or release torque with --release

--verify-only is the fast, low-risk sibling: it never looks for a hard stop and
never writes EEPROM.  It ramps to both ends of the *calibrated* range at the
fast rate and fails if tracking, load, temperature or voltage look wrong.  Use
it as a 5-10 minute pre-session health check; use the full run when an offset
may have changed (horn re-seated, servo replaced).

Speed model: motion is split into a fast phase (--fast-step counts every
--fast-dwell s) and a slow approach phase (--step / --dwell).  Default is
10 / 0.02 s = 500 counts/s fast and 4 / 0.03 s = 133 counts/s slow, about 3.5x
faster end to end while keeping the stop-hitting phase at the old speed.

Safety rules baked in (see build_log.md):
  * one board at a time
  * every joint is energised and holding before any joint is moved
  * only the slow phase may run into a mechanical stop; the fast phase stops on
    any load / tracking anomaly and that end is re-done slowly
  * temperature / voltage / tracking / bus errors abort the whole run and
    release torque
  * offsets larger than 1800 are refused (position loop misbehaves above that)
  * nothing is written before both end stops have been measured and the span
    sanity check passed
  * optional --torque-limit caps the driven joint's output while it is being
    calibrated and restores the original value afterwards.  It is SRAM, so a
    crash also clears it on the next power cycle.

After a successful run the new offsets are exported automatically to
  calibration/lerobot/<robot_id>.json        (source of truth, kept in git)
and copied to LeRobot's default cache path
  ~/.cache/huggingface/lerobot/calibration/robots/xlerobot/<robot_id>.json
so lerobot-record / lerobot-rollout / the example scripts find it.  The cache
copy is disposable: `--install-cache-only` restores it from the repo file.

Run from the repository root:
  PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py --board A --dry-run
  PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py --port /dev/cu.usbmodemXXXX --board A
  PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py --port /dev/cu.usbmodemXXXX --board A --verify-only

The script is board-shape aware:
  A = left arm (1-6) + head (7-8), 8 servos, reference calibration/arm1.json
  B = right arm (1-6) + wheels (7-9, velocity mode, audit only),
      9 servos, reference calibration/arm2.json
"""

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

from xlbus import Bus

ROOT = Path(__file__).resolve().parents[1]
LEROBOT_CALIB_DIR = ROOT / "calibration" / "lerobot"          # source of truth, kept in git
LEROBOT_CACHE_DIR = (Path.home() / ".cache" / "huggingface" / "lerobot"
                     / "calibration" / "robots" / "xlerobot")  # LeRobot CLI default

# ---------------------------------------------------------------------------
# board description
# ---------------------------------------------------------------------------
BOARDS = {
    "A": {
        "label": "left arm + head (board A)",
        "count": 8,
        "position": [1, 2, 3, 4, 5, 6, 7, 8],
        "velocity": [],
        "reference": "calibration/arm1.json",
        "pose": "arm1_boardA",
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
        "label": "right arm + omni base (board B)",
        "count": 9,
        "position": [1, 2, 3, 4, 5, 6],
        "velocity": [7, 8, 9],
        "reference": "calibration/arm2.json",
        "pose": "arm2_boardB",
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

# register helpers -----------------------------------------------------------
POS, LOAD, GOAL, TORQUE, MODE, PHASE, LOCK, HOMING, MINLIM, MAXLIM = (
    56, 60, 42, 40, 33, 18, 55, 31, 9, 11,
)


def decode_homing(raw):
    """Decode the 11-bit sign-magnitude Homing_Offset register."""
    raw = int(raw) & 0xFFFF
    magnitude = raw & 0x7FF
    return -magnitude if raw & 0x800 else magnitude


def wrap_signed(value):
    """Fold a register delta into [-2047, 2047] (the homing offset domain)."""
    value = int(value) % 4096
    return value - 4096 if value > 2047 else value


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
# I/O layers
# ---------------------------------------------------------------------------
class RealIO:
    """Thin wrapper around xlbus.Bus with the few reads the calibrator needs."""

    def __init__(self, port, timeout=0.05):
        # A short read timeout matters: this machine drops 20-30 % of frames
        # (build_log.md), and with the old 0.15 s timeout every dropped frame
        # cost 150 ms inside a control loop.  0.05 s is still generous for a
        # 1 Mbaud reply (a frame is well under 1 ms on the wire).
        self.bus = Bus(port, timeout=timeout)

    # --- discovery ---------------------------------------------------------
    def ids(self):
        return self.bus.scan()

    def close(self):
        self.bus.close()

    # --- reads -------------------------------------------------------------
    def pos(self, sid):
        return retry_read(self.bus.read, sid, "pos", 2)

    def state(self, sid):
        """One 15-byte feedback block: pos, load, current, voltage, temperature."""
        frame = retry_read(self.bus._xfer, sid, 2, [56, 15], 15)
        data = frame[5:-1]
        return SimpleNamespace(
            pos=int.from_bytes(data[0:2], "little"),
            load=int.from_bytes(data[4:6], "little") & 0x3FF,
            current=int.from_bytes(data[13:15], "little") & 0x7FFF,
            volt=data[6] / 10.0,
            temp=data[7],
        )

    def byte(self, sid, name):
        return retry_read(self.bus.read_byte, sid, name)

    def homing_raw(self, sid):
        return retry_read(self.bus.read, sid, "homing", 2)

    def limit(self, sid, name):
        return retry_read(self.bus.read, sid, name, 2)

    # --- writes ------------------------------------------------------------
    def write_goal(self, sid, value):
        self.bus.write(sid, "goal", clamp(int(value), 0, 4095), 2)

    def set_torque(self, sid, value):
        self.bus.write(sid, "torque", int(value))

    def set_homing(self, sid, value):
        retry_read(self.bus.set_homing, sid, int(value), attempts=2)

    def set_limit(self, sid, name, value):
        """Min/Max position limit lives in EEPROM and needs the lock handling."""
        retry_read(self._set_limit_once, sid, name, int(value))

    def _set_limit_once(self, sid, name, value):
        lock = self.bus.read_byte(sid, "lock")
        self.bus.write(sid, "lock", 0)
        try:
            self.bus.write(sid, name, int(value), 2)
            time.sleep(0.05)
            if self.bus.read(sid, name, 2) != int(value):
                raise IOError(f"{name} readback mismatch on id {sid}")
        finally:
            self.bus.write(sid, "lock", 1 if lock else 0)

    def set_torque_limit(self, sid, value):
        self.bus.write(sid, "torque_limit", int(value), 2)

    def torque_limit(self, sid):
        return retry_read(self.bus.read, sid, "torque_limit", 2)


class FakeIO:
    """In-memory servo board used by --self-test.

    Each state() call advances a simple position servo by at most `max_step`
    counts, clamps at the mechanical stops and reports load/current proportional
    to the tracking error, which is enough to exercise the stall detection.
    max_step defaults to 4 so the model keeps up with the slow ramp; the fast
    two-speed scenario passes max_step=fast_step.
    """

    def __init__(self, spec, max_step=4):
        # spec: {sid: dict(mode=0, hard=(lo, hi), homing=0, actual=None)}
        self.max_step = max_step
        self.servos = {}
        for sid, entry in spec.items():
            hard = entry["hard"]
            actual = entry.get("actual", (hard[0] + hard[1]) // 2)
            self.servos[sid] = dict(
                mode=entry.get("mode", 0),
                hard=hard,
                homing=entry.get("homing", 0),
                actual=actual,
                goal=actual,
                torque=0,
                minlim=0,
                maxlim=4095,
                lock=1,
            )

    def ids(self):
        return sorted(self.servos)

    def close(self):
        pass

    def _reported(self, sid):
        s = self.servos[sid]
        return (s["actual"] - s["homing"]) % 4096

    def pos(self, sid):
        return self._reported(sid)

    def state(self, sid):
        s = self.servos[sid]
        if s["torque"]:
            err = clamp(s["goal"], 0, 4095) - self._reported(sid)
            step = clamp(err, -self.max_step, self.max_step)
            s["actual"] = clamp(s["actual"] + step, s["hard"][0], s["hard"][1])
        reported = self._reported(sid)
        err = abs(clamp(s["goal"], 0, 4095) - reported)
        return SimpleNamespace(
            pos=reported,
            load=min(1000, err * 3 + (5 if s["torque"] else 0)),
            current=min(1000, err * 2),
            volt=12.1,
            temp=30,
        )

    def byte(self, sid, name):
        s = self.servos[sid]
        return {"torque": s["torque"], "mode": s["mode"], "phase": 12,
                "lock": s["lock"]}[name]

    def homing_raw(self, sid):
        h = self.servos[sid]["homing"]
        return (abs(h) | 0x800) if h < 0 else h

    def limit(self, sid, name):
        return self.servos[sid]["minlim" if name == "min" else "maxlim"]

    def write_goal(self, sid, value):
        s = self.servos[sid]
        s["goal"] = clamp(int(value), s["minlim"], s["maxlim"])

    def set_torque(self, sid, value):
        self.servos[sid]["torque"] = int(value)

    def set_homing(self, sid, value):
        self.servos[sid]["homing"] = int(value)

    def set_limit(self, sid, name, value):
        s = self.servos[sid]
        if name == "min":
            s["minlim"] = int(value)
        elif name == "max":
            s["maxlim"] = int(value)
        else:
            raise ValueError(name)

    def set_torque_limit(self, sid, value):
        pass

    def torque_limit(self, sid):
        return 1000


# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------
def log(msg):
    print(f"[{datetime.now().strftime('%H:%M:%S')}] {msg}", flush=True)


def now():
    return time.monotonic()


def guard(st, cfg):
    """Always-on safety guards; raise to abort the whole run."""
    if st.temp >= cfg.temp_abort:
        raise RuntimeError(f"temperature {st.temp} C >= {cfg.temp_abort} C")
    if not (cfg.v_min <= st.volt <= cfg.v_max):
        raise RuntimeError(f"voltage {st.volt:.1f} V outside {cfg.v_min}-{cfg.v_max} V")


def retry_read(fn, *args, attempts=4, pause=0.03):
    """Transient bus errors are common on this setup (build_log.md); retry reads."""
    last = None
    for _ in range(attempts):
        try:
            return fn(*args)
        except IOError as exc:
            last = exc
            time.sleep(pause)
    raise last


def load_guard(st, cfg):
    guard(st, cfg)
    if st.load >= cfg.load_stop:
        return "load"
    if st.current >= cfg.current_stop:
        return "current"
    return None


def load_reference(board):
    """Return {id: joint dict} from the board's reference calibration JSON."""
    path = ROOT / BOARDS[board]["reference"]
    ref = {}
    if not path.exists():
        return ref
    data = json.loads(path.read_text())
    for joint in data.get("joints", []):
        ref[int(joint["id"])] = joint
    for joint in data.get("head", {}).get("joints", []):
        ref[int(joint["id"])] = joint
    return ref


def load_pose(board):
    path = ROOT / "calibration" / "initial_pose.json"
    if not path.exists():
        return {}
    data = json.loads(path.read_text())
    return {int(k): int(v) for k, v in data.get(BOARDS[board]["pose"], {}).items()}


# ---------------------------------------------------------------------------
# preflight / pose
# ---------------------------------------------------------------------------
def preflight(io, cfg, selected=None, widen=True):
    expected = sorted(set(cfg.position + cfg.velocity))
    ids = io.ids()
    for _ in range(3):
        if ids == expected:
            break
        time.sleep(0.3)
        ids = io.ids()
    if ids != expected:
        raise RuntimeError(
            f"bus has ids {ids}, expected {expected} for {BOARDS[cfg.board]['label']}. "
            "Wrong port/jumper, mixed boards, or a servo missing."
        )
    for sid in ids:
        mode = io.byte(sid, "mode")
        want = 1 if sid in cfg.velocity else 0
        if mode != want:
            raise RuntimeError(f"id {sid} mode {mode}, expected {want}")
        if io.byte(sid, "torque") != 0:
            raise RuntimeError(f"id {sid} torque is on; stop the running controller first")
        st = io.state(sid)
        guard(st, cfg)
        log(f"id {sid:2d} {cfg.names[sid]:24s} pos {st.pos:4d} "
            f"temp {st.temp:2d} C  {st.volt:.1f} V")

    # A joint with Min/Max_Position_Limit already written would clamp the goal
    # before the mechanical stop, so widen the limits while measuring.
    widened = set()
    old_limits = {}
    if not widen:
        return ids, widened, old_limits
    for sid in (selected if selected is not None else cfg.position):
        lo, hi = io.limit(sid, "min"), io.limit(sid, "max")
        old_limits[sid] = (lo, hi)
        if (lo, hi) != (0, 4095):
            log(f"id {sid}: widening position limits {lo}..{hi} -> 0..4095 for measurement")
            io.set_limit(sid, "min", 0)
            io.set_limit(sid, "max", 4095)
            widened.add(sid)
    return ids, widened, old_limits


def hold_all(io, ids, cfg):
    """Enable torque on every joint without moving any of them.

    A joint whose reported position sits outside its own Min/Max_Position_Limit
    gets its goal silently clamped by the servo, so enabling torque would make
    it jump to the limit -- common right after the arm was pushed around by
    hand.  Widen just enough to hold it where it is; the returned map lets the
    caller restore those limits, exactly like the preflight widening.
    """
    widened = {}
    for sid in ids:
        if io.byte(sid, "torque") == 0:
            pos = io.pos(sid)
            lo, hi = io.limit(sid, "min"), io.limit(sid, "max")
            if pos < lo or pos > hi:
                new_lo, new_hi = min(lo, pos), max(hi, pos)
                io.set_limit(sid, "min", new_lo)
                io.set_limit(sid, "max", new_hi)
                widened[sid] = (lo, hi)
                log(f"id {sid}: pos {pos} outside limits {lo}..{hi}; widened to "
                    f"{new_lo}..{new_hi} so enabling torque does not jump")
            io.write_goal(sid, pos)
    for sid in ids:
        io.set_torque(sid, 1)
    time.sleep(cfg.settle_s)
    return widened


def pose_targets(io, board, ref, limits=None):
    """Initial-pose targets mapped from the reference offsets to the current ones.

    reported = actual - homing, so for the same physical pose:
    target_current = target_ref + homing_ref - homing_current.
    """
    targets = {}
    for sid, target_ref in load_pose(board).items():
        entry = ref.get(sid)
        if entry is None:
            continue
        homing_ref = int(entry["homing"])
        homing_current = decode_homing(io.homing_raw(sid))
        target = target_ref + homing_ref - homing_current
        if limits and sid in limits:
            target = clamp(target, limits[sid][0] + 5, limits[sid][1] - 5)
        if 20 <= target <= 4075:
            targets[sid] = target
    return targets


def fast_speed(cfg):
    """Effective fast (step, dwell) for bounded moves.

    Falls back to the slow ramp when the two-speed path is disabled
    (--fast-step 0 or values that would not be faster than --step/--dwell).
    """
    if cfg.fast_step > cfg.step and cfg.fast_dwell < cfg.dwell:
        return cfg.fast_step, cfg.fast_dwell
    return cfg.step, cfg.dwell


def move_all_to(io, targets, cfg):
    """Interpolate several joints to their targets at the fast ramp rate.

    The targets are the agreed initial pose (or a midpoint of a calibrated
    range), never a mechanical stop, so the fast rate is safe here.
    """
    step, dwell = fast_speed(cfg)
    goals = {sid: io.pos(sid) for sid in targets}
    for sid, goal in goals.items():
        io.write_goal(sid, goal)
        io.set_torque(sid, 1)
    time.sleep(cfg.settle_s)
    travel = max(abs(targets[sid] - goals[sid]) for sid in goals)
    deadline = now() + travel / max(step / dwell, 1) * 10 + 20
    tick = 0
    while True:
        moving = [sid for sid in goals if goals[sid] != targets[sid]]
        if not moving:
            break
        for sid in moving:
            delta = targets[sid] - goals[sid]
            goals[sid] += clamp(delta, -step, step)
            io.write_goal(sid, goals[sid])
        time.sleep(dwell)
        tick += 1
        if tick % 5 == 0:
            for sid in moving:
                guard(io.state(sid), cfg)
        if now() > deadline:
            raise RuntimeError("timeout moving to the start pose")
    # wait until every joint has actually arrived, not just the goal registers
    settle_deadline = now() + 20.0
    while now() < settle_deadline:
        states = {sid: io.state(sid) for sid in targets}
        for st in states.values():
            guard(st, cfg)
        if all(abs(states[sid].pos - targets[sid]) <= 12 for sid in targets):
            break
        time.sleep(dwell)
    else:
        raise RuntimeError("joints did not settle at the target pose")
    time.sleep(cfg.settle_s)


# ---------------------------------------------------------------------------
# motion primitives
# ---------------------------------------------------------------------------
def ramp_joint(io, sid, target, cfg, step=None, dwell=None):
    """Move one joint to target, checking tracking/limits on every tick.

    `step`/`dwell` default to the slow calibration ramp.  Bounded moves that
    never leave the calibrated range (verification, midpoint, initial pose)
    pass the fast rate instead.
    """
    step = cfg.step if step is None else step
    dwell = cfg.dwell if dwell is None else dwell
    st = io.state(sid)
    goal = st.pos
    io.write_goal(sid, goal)
    io.set_torque(sid, 1)
    time.sleep(cfg.settle_s)
    # Generous runaway bound; real stalls are caught by the progress watchdog.
    deadline = now() + abs(target - goal) / max(step / dwell, 1) * 10 + 15
    last_move = now()
    last_pos = goal
    while goal != target:
        delta = target - goal
        goal += clamp(delta, -step, step)
        io.write_goal(sid, goal)
        time.sleep(dwell)
        st = io.state(sid)
        reason = load_guard(st, cfg)
        if reason:
            raise RuntimeError(f"id {sid} {reason} guard while ramping: "
                               f"load {st.load} current {st.current}")
        if st.pos != last_pos:
            last_pos, last_move = st.pos, now()
        elif now() - last_move > cfg.stall_s and abs(goal - st.pos) >= cfg.track_err:
            raise RuntimeError(f"id {sid} stalled at {st.pos} while ramping to {target}")
        if now() > deadline:
            raise RuntimeError(f"id {sid} ramp timeout to {target}")
    # settle; the fast rate needs a bit more time to catch up with the last counts
    for _ in range(max(20, int(1.5 / dwell))):
        st = io.state(sid)
        guard(st, cfg)
        if abs(st.pos - target) <= 12:
            return st.pos
        time.sleep(dwell)
    raise RuntimeError(f"id {sid} did not settle at {target} (pos {st.pos})")


def _move_fast(io, sid, target, cfg):
    """Ramp the goal to target at the fast rate with no stop detection.

    Only used to back a joint away from a stop it just touched: the load is
    falling and re-reading feedback here would trip the load guard for nothing.
    """
    target = int(clamp(target, 0, 4095))
    step = max(cfg.fast_step, 1)
    dwell = cfg.fast_dwell
    goal = io.state(sid).pos
    io.write_goal(sid, goal)
    deadline = now() + abs(target - goal) / max(step / dwell, 1) * 4 + 5
    while goal != target:
        goal += int(clamp(target - goal, -step, step))
        io.write_goal(sid, goal)
        time.sleep(dwell)
        if now() > deadline:
            raise RuntimeError(f"id {sid}: back-off timeout")
    time.sleep(cfg.backoff_s)


HOMING_SHIFT = 1900  # inside the 11-bit sign-magnitude homing range


def _shift_homing_for_register(io, sid, direction, cfg):
    """Move the reported position away from the 0/4095 boundary.

    Sweeping down stalls at register 0; sweeping up stalls at 4095.  Changing
    the homing offset by -SHIFT / +SHIFT moves the reported position by
    +SHIFT / -SHIFT.  Torque is briefly released so the servo does not chase the
    shifted goal.  Returns the effective offset change.
    """
    current = decode_homing(io.homing_raw(sid))
    delta = -HOMING_SHIFT if direction < 0 else HOMING_SHIFT
    new_homing = wrap_signed(current + delta)
    if abs(new_homing) > 1800:
        # A shift that lands beyond the reliable range would make the joint run
        # away instead of letting us finish the sweep.
        raise RuntimeError(
            f"id {sid}: sweeping across register 0 needs homing {new_homing} "
            f"(>1800, where the position loop is unreliable); re-seat the horn "
            "or start the sweep from a different pose")
    io.set_torque(sid, 0)
    time.sleep(cfg.settle_s / 2)
    pre = io.pos(sid)
    io.set_homing(sid, new_homing)
    pos = io.pos(sid)
    if wrap_signed(pos - pre) != wrap_signed(-delta):
        io.set_homing(sid, current)
        io.set_torque(sid, 1)
        raise RuntimeError(
            f"id {sid}: homing shift did not verify (reported moved "
            f"{wrap_signed(pos - pre)}, expected {wrap_signed(-delta)}); "
            "offset restored")
    io.write_goal(sid, pos)
    io.set_torque(sid, 1)
    time.sleep(cfg.settle_s)
    log(f"    id {sid}: register boundary; shifted homing {current} -> "
        f"{new_homing}, reported pos {pos}")
    return wrap_signed(new_homing - current)


def _sweep_phase(io, sid, direction, cfg, hold_ids, target, step, dwell,
                 stall_s, load_stop, current_stop, phase, shift_state=None):
    """Advance the goal by `step` every `dwell` until target/stop/timeout.

    target=None keeps going until the stop.  Returns (end_position, reason,
    peak_load) with reason in {target, load, stall, register-limit}; load and
    stall mean "end of travel", the span check decides later whether it was real.
    When `shift_state` is given (a dict with "total"), hitting a register
    boundary shifts the homing offset and keeps sweeping instead of giving up;
    the total shift lets the caller map the measured end back to the original
    frame.
    """
    st = io.state(sid)
    goal = st.pos
    io.write_goal(sid, goal)
    io.set_torque(sid, 1)
    time.sleep(cfg.settle_s)
    last_pos = goal
    last_change = now()
    started = now()
    peak_load = 0
    tick = 0
    total = 0 if shift_state is None else shift_state.get("total", 0)
    target_cur = None if target is None else (target - total) % 4096
    while True:
        if target is not None and (target_cur - goal) * direction <= 0:
            return st.pos, "target", peak_load
        nxt = goal + direction * step
        if nxt < 0 or nxt > 4095:
            if shift_state is None:
                return st.pos, "register-limit", peak_load
            delta = _shift_homing_for_register(io, sid, direction, cfg)
            shift_state["total"] = (shift_state.get("total", 0) + delta) % 4096
            goal = io.pos(sid)
            last_pos = goal
            last_change = now()
            if target is not None:
                target_cur = (target - shift_state["total"]) % 4096
            continue
        goal = nxt
        io.write_goal(sid, goal)
        time.sleep(dwell)
        st = io.state(sid)
        guard(st, cfg)
        peak_load = max(peak_load, st.load)
        tick += 1
        if tick % 10 == 0:
            for other in hold_ids:
                if other == sid:
                    continue
                held = io.state(other)
                guard(held, cfg)
                if held.load >= cfg.load_stop:
                    raise RuntimeError(
                        f"id {other} load {held.load} while id {sid} moves ({phase})")
        if st.load >= load_stop or st.current >= current_stop:
            return st.pos, "load", peak_load
        if st.pos != last_pos:
            last_pos, last_change = st.pos, now()
        elif now() - last_change >= stall_s and abs(goal - st.pos) >= cfg.track_err:
            return st.pos, "stall", peak_load
        if now() - started > cfg.sweep_timeout:
            raise RuntimeError(f"id {sid} sweep timeout ({phase})")


def sweep_to_end(io, sid, direction, cfg, hold_ids=(), expected_end=None,
                 shift_state=None):
    """Ramp into one mechanical stop; return (end_position, reason, peak_load).

    The stop is detected when the goal keeps advancing but the position no
    longer follows.  Load/current are only a backup guard; both are treated as
    "end of travel", the span sanity check decides later whether it was real.

    When the reference calibration predicts where the end is, the joint travels
    there at the fast rate and only the last --slow-zone counts use the gentle
    ramp.  If the stop arrives earlier than predicted (re-seated horn, stale
    reference) the joint backs off and that end is measured again at the slow
    rate, so the recorded position always comes from the same criterion.

    The returned end is expressed in the original (pre-shift) reported frame:
    a range that crosses register 0/4095 is measured by shifting the homing
    offset mid-sweep, and the shift total is folded back in.
    """
    st = io.state(sid)
    start_pos = st.pos
    peak = 0
    fast = cfg.fast_step > cfg.step and cfg.fast_dwell < cfg.dwell
    if fast and expected_end is not None:
        total = 0 if shift_state is None else shift_state.get("total", 0)
        expected_cur = (expected_end - total) % 4096
        fast_target = int(clamp(expected_cur - direction * cfg.slow_zone, 0, 4095))
        if (fast_target - start_pos) * direction > cfg.fast_step:
            end, reason, peak = _sweep_phase(
                io, sid, direction, cfg, hold_ids, fast_target,
                cfg.fast_step, cfg.fast_dwell, cfg.fast_stall_s,
                cfg.fast_load_stop, cfg.fast_current_stop, "fast", shift_state)
            log(f"    id {sid}: fast travel to {fast_target}, ended {end} ({reason})")
            if reason in ("load", "stall"):
                # the real stop is closer than the reference said: retreat and
                # measure that end again with the slow, guarded ramp
                back = int(clamp(end - direction * (cfg.backoff + cfg.slow_zone), 0, 4095))
                _move_fast(io, sid, back, cfg)
                log(f"    id {sid}: stop arrived early at {end}, "
                    f"slow re-approach from {back}")

    end_cur, reason, phase_peak = _sweep_phase(
        io, sid, direction, cfg, hold_ids, None,
        cfg.step, cfg.dwell, cfg.stall_s, cfg.load_stop, cfg.current_stop, "slow",
        shift_state)
    peak = max(peak, phase_peak)
    # back off so the joint is not left pressing into the stop
    back = int(clamp(end_cur - direction * cfg.backoff, 0, 4095))
    io.write_goal(sid, back)
    time.sleep(cfg.backoff_s)
    st = io.state(sid)
    guard(st, cfg)
    total = 0 if shift_state is None else shift_state.get("total", 0)
    end = (end_cur + total) % 4096
    log(f"    id {sid}: end {end} ({reason}), backed off to {st.pos}, "
        f"peak load {peak}")
    return end, reason, peak


def move_to_mid(io, sid, low, high, cfg):
    mid = (low + high) // 2
    ramp_joint(io, sid, mid, cfg, *fast_speed(cfg))
    return mid


# ---------------------------------------------------------------------------
# calibration of one joint
# ---------------------------------------------------------------------------
def expected_ends(io, sid, ref_entry):
    """Predicted mechanical ends in the *current* reported coordinates.

    The reference JSON stores ends measured under the old homing offset:
    reported = actual - homing, so for the same physical end
    reported_current = reported_ref + homing_ref - homing_current.
    Returns (low, high), each None when the reference does not have it.
    """
    if not ref_entry or "homing" not in ref_entry:
        return None, None
    limits = ref_entry.get("hard_limits") or ref_entry.get("range")
    if not limits:
        return None, None
    homing_ref = int(ref_entry["homing"])
    homing_current = decode_homing(io.homing_raw(sid))
    shift = homing_ref - homing_current
    low = int(limits[0]) + shift
    high = int(limits[1]) + shift
    if low >= high:
        return None, None
    # a predicted end outside the register is useless for the fast phase
    return (low if 0 <= low <= 4095 else None,
            high if 0 <= high <= 4095 else None)


def calibrate_joint(io, board, sid, ref_entry, cfg):
    name = cfg.names[sid]
    log(f"  calibrating id {sid} ({name})")
    io.set_torque(sid, 1)
    io.write_goal(sid, io.pos(sid))
    time.sleep(cfg.settle_s)

    hold_ids = tuple(cfg.position)
    orig_homing = decode_homing(io.homing_raw(sid))

    # A stale homing offset can park the whole travel across register 0/4095
    # (common after re-seating a horn).  If the reference predicts that, shift
    # the offset once so the range starts inside the register.  A re-seat that
    # is not in the reference is handled later by shifting mid-sweep.
    ref_limits = None
    if ref_entry is not None:
        ref_limits = ref_entry.get("hard_limits") or ref_entry.get("range")
    if ref_limits and "homing" in ref_entry:
        span_ref = int(ref_limits[1]) - int(ref_limits[0])
        homing_now = decode_homing(io.homing_raw(sid))
        homing_ref = int(ref_entry["homing"])
        pred_low = wrap_signed(int(ref_limits[0]) + homing_ref - homing_now)
        pred_high = pred_low + span_ref
        crosses = (pred_low >= pred_high
                   or pred_low < cfg.low_margin
                   or pred_high > 4095 - cfg.low_margin)
        if crosses and 0 < span_ref <= 4095 - 2 * cfg.low_margin:
            delta = wrap_signed(pred_low - cfg.low_margin)
            new_h = wrap_signed(homing_now + delta)
            if abs(new_h) > 1800:
                # build_log.md: |H| above ~1800 makes the position loop run away
                # (it was measured at -1825).  This pre-shift is only a guess
                # from the reference file; skipping it costs one register-boundary
                # shift during the sweep, which is measured rather than guessed.
                log(f"    id {sid}: pre-centering would need homing {new_h} "
                    f"(>1800 where the position loop is unreliable); skipping it "
                    "and letting the sweep shift on demand")
                new_h = homing_now
            if delta and new_h != homing_now:
                io.set_torque(sid, 0)
                time.sleep(cfg.settle_s / 2)
                pre = io.pos(sid)
                io.set_homing(sid, new_h)
                post = io.pos(sid)
                if wrap_signed(post - pre) != wrap_signed(-delta):
                    io.set_homing(sid, homing_now)
                    io.write_goal(sid, io.pos(sid))
                    log("    WARNING: pre-centering shift did not verify; "
                        "continuing without it")
                else:
                    io.write_goal(sid, post)
                    log(f"    id {sid}: pre-centered range inside the register "
                        f"(homing {homing_now} -> {new_h})")
                io.set_torque(sid, 1)
                time.sleep(cfg.settle_s)

    base_homing = decode_homing(io.homing_raw(sid))
    shift_state = {"total": 0}
    committed = False
    try:
        expected_low, expected_high = expected_ends(io, sid, ref_entry)
        low, reason_low, peak_low = sweep_to_end(
            io, sid, -1, cfg, hold_ids, expected_low, shift_state)
        high, reason_high, peak_high = sweep_to_end(
            io, sid, +1, cfg, hold_ids, expected_high, shift_state)

        if low == high:
            raise RuntimeError(f"id {sid}: measured no travel ({low}); "
                               "check the horn and the wiring")
        span = (high - low) % 4096
        if span <= 0 or span > 4095:
            raise RuntimeError(f"id {sid}: invalid measured span {span}")
        log_span = f"    measured span {span} ({low}..{high})"
        if low > high:
            log_span += " [crosses register 0]"
        log(log_span)

        # Sanity check against the reference span.  The span only changes when the
        # mechanical travel changes (obstruction, cable, cracked gear, worn stop);
        # a horn that slipped a tooth or a servo that moved in its bracket does NOT
        # change it, only the phase -- that is reported below as a homing drift.
        # Two bands:
        #   * manual reference  -> 5 % / 60 counts (it was a hand measurement)
        #   * previous auto-run -> 2 % / 60 counts (machine-measured travel)
        span_ref = span_tol = span_basis = None
        if ref_entry is not None:
            hard = ref_entry.get("hard_limits")
            limits = hard or ref_entry.get("range")
            if limits:
                span_ref = int(limits[1]) - int(limits[0])
                span_basis = "previous auto-calibration" if hard else "manual reference"
                frac = cfg.span_drift_frac if hard else cfg.span_tol_frac
                span_tol = max(int(frac * span_ref), cfg.span_tol_abs)
                if abs(span - span_ref) > span_tol:
                    raise RuntimeError(
                        f"id {sid}: measured span {span} differs from the {span_basis} "
                        f"span {span_ref} by more than {span_tol} counts; refusing to "
                        "write an offset. Check for an obstruction or a slipped horn."
                    )
                log(f"    span {span} ({span_basis} {span_ref}, tol +-{span_tol})")

        # choose where the measured span should sit in the 0-4095 register
        low_margin = cfg.low_margin
        desired_low = low_margin
        desired_high = desired_low + span
        if desired_high > 4095 - low_margin:
            desired_low = 4095 - low_margin - span
            desired_high = 4095 - low_margin
        if desired_low < 0:
            raise RuntimeError(f"id {sid}: span {span} does not fit in the register")
        soft_low = desired_low + cfg.soft_margin
        soft_high = desired_high - cfg.soft_margin

        # Feetech: Present_Position = Actual_Position - Homing_Offset
        # low/high are in the original reported frame; the physical low encoder
        # is (low + base_homing) mod 4096.
        encoder_low = (low + base_homing) % 4096
        new_homing = wrap_signed(encoder_low - desired_low)
        if abs(new_homing) > 1800:
            raise RuntimeError(
                f"id {sid}: computed homing {new_homing} exceeds the ~1800 limit where "
                "the position loop becomes unreliable; refusing to write"
            )
        log(f"    hard {low}..{high} -> desired {desired_low}..{desired_high}; "
            f"homing {decode_homing(io.homing_raw(sid))} -> {new_homing}")
        homing_drift = wrap_signed(new_homing - orig_homing)
        if abs(homing_drift) > cfg.homing_warn:
            log(f"    WARNING: homing moved {homing_drift:+d} counts since the "
                "reference; the joint was re-seated, a horn slipped, or the old "
                "offset was stale.  The new offset is valid, but check the horn "
                "and bracket fasteners before trusting repeatability.")

        # write the final offset with torque off, then verify the reported shift
        current_homing = decode_homing(io.homing_raw(sid))
        io.set_torque(sid, 0)
        time.sleep(cfg.settle_s)
        pre = io.pos(sid)
        io.set_homing(sid, new_homing)
        post = io.pos(sid)
        shift = wrap_signed(post - pre)
        expected_shift = wrap_signed(current_homing - new_homing)
        if abs(shift - expected_shift) > 12:
            io.set_homing(sid, current_homing)
            io.set_torque(sid, 1)
            raise RuntimeError(f"id {sid}: could not verify the homing shift "
                               f"(got {shift}, wanted {expected_shift}); "
                               "current offset restored")
        committed = True
        io.write_goal(sid, post)
        io.set_torque(sid, 1)
        time.sleep(cfg.settle_s)

        # park in the middle of the freshly calibrated soft range
        mid = desired_low + span // 2
        ramp_joint(io, sid, mid, cfg, *fast_speed(cfg))

        return dict(
            id=sid, name=name, old_homing=orig_homing, new_homing=new_homing,
            homing_drift=homing_drift,
            hard_low=desired_low, hard_high=desired_high, span=span,
            span_ref=span_ref, span_tol=span_tol, span_basis=span_basis,
            soft_low=soft_low, soft_high=soft_high,
            low_reason=reason_low, high_reason=reason_high,
            peak_load=max(peak_low, peak_high),
        )
    except Exception:
        # Never leave a temporary pre-centering offset behind before the final
        # offset has been verified.
        try:
            if not committed and decode_homing(io.homing_raw(sid)) != orig_homing:
                io.set_torque(sid, 0)
                time.sleep(cfg.settle_s / 2)
                io.set_homing(sid, orig_homing)
                io.write_goal(sid, io.pos(sid))
                io.set_torque(sid, 1)
                log(f"    id {sid}: restored homing {orig_homing} after failure")
        except Exception as exc:  # noqa: BLE001 - best effort, keep original error
            log(f"    WARNING: could not restore homing on id {sid}: {exc}")
        raise


def verify_joint(io, sid, soft_low, soft_high, cfg):
    """Bounded motion inside the soft limits, with the same guards as the ramp.

    The excursion never leaves the calibrated range, so it runs at the fast
    rate; the three points (near low end, near high end, middle) still catch a
    servo that cannot follow across its whole travel.
    """
    margin = min(cfg.soft_margin, 40)
    points = [soft_low + margin, soft_high - margin,
              (soft_low + soft_high) // 2]
    log(f"    verify id {sid}: {points}")
    for target in points:
        got = ramp_joint(io, sid, target, cfg, *fast_speed(cfg))
        if abs(got - target) > 15:
            raise RuntimeError(f"id {sid}: verification tracking error "
                               f"{abs(got - target)} at {target}")


def check_joint_bounded(io, sid, ref_entry, cfg):
    """Fast bounded health check for one joint: low end, high end, middle.

    Never looks for a mechanical stop and never writes EEPROM.  The targets are
    the calibrated range shifted by the current homing, so a stale offset shows
    up as a tracking failure instead of driving into a hard stop.
    """
    if not ref_entry:
        raise RuntimeError(f"id {sid}: no reference entry; cannot run --verify-only")
    limits = ref_entry.get("range") or ref_entry.get("hard_limits")
    if not limits:
        raise RuntimeError(f"id {sid}: no reference range; cannot run --verify-only")
    homing_ref = int(ref_entry["homing"])
    homing_current = decode_homing(io.homing_raw(sid))
    shift = homing_ref - homing_current
    inset = cfg.soft_margin + 40
    low = int(clamp(int(limits[0]) + shift + inset, 20, 4075))
    high = int(clamp(int(limits[1]) + shift - inset, 20, 4075))
    if high - low < 200:
        raise RuntimeError(f"id {sid}: calibrated range collapsed ({low}..{high}); "
                           "re-run the full calibration")
    mid = (low + high) // 2
    log(f"  checking id {sid} ({cfg.names[sid]}): {low} -> {high} -> {mid}")
    t0 = now()
    got_low = ramp_joint(io, sid, low, cfg, *fast_speed(cfg))
    got_high = ramp_joint(io, sid, high, cfg, *fast_speed(cfg))
    got_mid = ramp_joint(io, sid, mid, cfg, *fast_speed(cfg))
    err = max(abs(got_low - low), abs(got_high - high), abs(got_mid - mid))
    if err > 15:
        raise RuntimeError(f"id {sid}: bounded tracking error {err} counts")
    return dict(id=sid, name=cfg.names[sid], mode="verify-only",
                low=low, high=high, mid=mid, max_tracking_error=err,
                elapsed_s=round(now() - t0, 1), verified=True)


# ---------------------------------------------------------------------------
# reports / exports
# ---------------------------------------------------------------------------
def write_report(board, port, args, results, path, aborted=None,
                 mode="calibrate", elapsed=None):
    payload = {
        "board": board,
        "port": port,
        "mode": mode,
        "time": datetime.now(timezone.utc).isoformat(),
        "elapsed_s": elapsed,
        "parameters": {
            "step": args.step, "dwell": args.dwell, "stall_s": args.stall_s,
            "fast_step": args.fast_step, "fast_dwell": args.fast_dwell,
            "slow_zone": args.slow_zone, "timeout": args.timeout,
            "track_err": args.track_err, "load_stop": args.load_stop,
            "current_stop": args.current_stop, "low_margin": args.low_margin,
            "soft_margin": args.soft_margin, "write_limits": args.write_limits,
            "span_tol_frac": args.span_tol_frac,
            "span_drift_frac": args.span_drift_frac,
            "span_tol_abs": args.span_tol_abs,
            "torque_limit": args.torque_limit,
        },
        "joints": results,
        "aborted": aborted,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n")
    log(f"report: {path}")


def update_calibration_json(board, results):
    path = ROOT / BOARDS[board]["reference"]
    data = json.loads(path.read_text())
    entries = {}
    for joint in data.get("joints", []):
        entries[int(joint["id"])] = joint
    for joint in data.get("head", {}).get("joints", []):
        entries[int(joint["id"])] = joint
    stamp = datetime.now().strftime("%Y-%m-%d")
    for result in results:
        entry = entries.get(result["id"])
        if entry is None:
            continue
        entry["homing"] = result["new_homing"]
        entry["range"] = [result["soft_low"], result["soft_high"]]
        entry["hard_limits"] = [result["hard_low"], result["hard_high"]]
        entry["span_deg"] = round(result["span"] * 360.0 / 4096.0, 1)
        entry["status"] = (f"auto-calibrated {stamp}; span sanity-checked against "
                           "the previous calibration")
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    log(f"updated {path}")


def install_lerobot_cache(source: Path, robot_id: str) -> Path:
    """Copy the repo calibration into LeRobot's default cache path.

    The repo file is the source of truth; the cache copy exists because
    `lerobot-record`, `lerobot-rollout` and the example scripts load
    `<cache>/robots/xlerobot/<robot_id>.json` by default.  Clearing the cache
    only loses this copy, never the repo file.
    """
    import shutil
    target = LEROBOT_CACHE_DIR / f"{robot_id}.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, target)
    log(f"LeRobot cache copy (regenerable): {target}")
    return target


def _backup_calibration(path):
    """Copy the previous export aside so a bad run cannot destroy it."""
    path = Path(path)
    if not path.is_file():
        return None
    try:
        import shutil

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
        log(f"WARNING: calibration backup failed (ignored): {exc}")
        return None


def export_lerobot(board, results, path):
    """Merge this board's joints into an existing LeRobot calibration JSON."""
    path = Path(path)
    out = {}
    if path.exists():
        try:
            out = json.loads(path.read_text())
        except json.JSONDecodeError:
            out = {}
    for result in results:
        name = BOARDS[board]["names"][result["id"]]
        out[name] = {
            "id": result["id"],
            "drive_mode": 0,
            "homing_offset": result["new_homing"],
            "range_min": result["soft_low"],
            "range_max": result["soft_high"],
        }
    # the repo's own XLerobot.calibrate() gives the velocity-mode wheels
    # homing 0 and a full register range; export the same so the file is usable
    if board == "B":
        for sid in BOARDS["B"]["velocity"]:
            name = BOARDS["B"]["names"][sid]
            out[name] = {
                "id": sid,
                "drive_mode": 0,
                "homing_offset": 0,
                "range_min": 0,
                "range_max": 4095,
            }
    path.parent.mkdir(parents=True, exist_ok=True)
    backup = _backup_calibration(path)
    path.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n")
    note = f" (backup {backup.name})" if backup else ""
    log(f"LeRobot calibration JSON ({len(out)} joints total): {path}{note}")


# ---------------------------------------------------------------------------
# self test (no hardware)
# ---------------------------------------------------------------------------
def self_test():
    """Exercise sweep detection / offset solving on synthetic joints."""
    spec = {
        1: dict(hard=(600, 3400), homing=0, actual=2000),
        2: dict(hard=(900, 3100), homing=-250, actual=2000),
    }
    base = dict(
        board="T", names={1: "j1", 2: "j2"},
        position=[1, 2], velocity=[],
        step=4, dwell=0.001, stall_s=0.004, track_err=40,
        load_stop=800, current_stop=500, temp_abort=55,
        v_min=10.0, v_max=12.8, backoff=60, backoff_s=0.002, settle_s=0.002,
        low_margin=40, soft_margin=30, sweep_timeout=20,
        verify=False, write_limits=True,
        fast_step=4, fast_dwell=0.001, fast_stall_s=0.004,
        fast_load_stop=700, fast_current_stop=400, slow_zone=150,
        span_tol_frac=0.05, span_drift_frac=0.02, span_tol_abs=60,
        torque_limit=0, homing_warn=60,
    )
    cfg = SimpleNamespace(**base)
    io = FakeIO(spec)
    hold_all(io, io.ids(), cfg)
    results = []
    for sid in (1, 2):
        result = calibrate_joint(io, "T", sid, None, cfg)
        io.set_limit(sid, "min", result["soft_low"])
        io.set_limit(sid, "max", result["soft_high"])
        results.append(result)

    ok = True
    for result in results:
        sid = result["id"]
        hard_low, hard_high = spec[sid]["hard"]
        homing = io.servos[sid]["homing"]
        reported_low = (hard_low - homing) % 4096
        reported_high = (hard_high - homing) % 4096
        span = result["span"]
        checks = [
            (reported_low == 40, f"reported hard low {reported_low} != 40"),
            (reported_high == 40 + span, f"reported hard high {reported_high} != {40 + span}"),
            (result["soft_low"] == 70 and result["soft_high"] == 40 + span - 30,
             f"soft {result['soft_low']}..{result['soft_high']}"),
            (io.servos[sid]["homing"] == result["new_homing"], "homing readback"),
            (io.servos[sid]["minlim"] == result["soft_low"] and
             io.servos[sid]["maxlim"] == result["soft_high"], "limit readback"),
        ]
        for cond, msg in checks:
            if not cond:
                ok = False
                print(f"  SELF-TEST FAIL id {sid}: {msg}")
        print(f"  self-test id {sid}: span {span}, homing {result['new_homing']}, "
              f"reported hard {reported_low}..{reported_high}, "
              f"soft {result['soft_low']}..{result['soft_high']}")

    # --- two-speed path: same fixture, predicted ends, fast phase enabled ----
    # The fast phase must stop in the slow zone and the slow phase must find the
    # very same ends; otherwise the speed-up changed the calibration.
    fast = SimpleNamespace(**base)
    fast.fast_step, fast.fast_dwell = 10, 0.0005
    refs = {
        1: dict(homing=0, hard_limits=[600, 3400]),
        2: dict(homing=-250, hard_limits=[1150, 3350]),
    }
    io_fast = FakeIO(spec, max_step=10)
    hold_all(io_fast, io_fast.ids(), fast)
    fast_results = [calibrate_joint(io_fast, "T", sid, refs[sid], fast)
                    for sid in (1, 2)]
    for slow_r, fast_r in zip(results, fast_results):
        for key in ("hard_low", "hard_high", "new_homing", "span"):
            if slow_r[key] != fast_r[key]:
                ok = False
                print(f"  SELF-TEST FAIL fast path id {fast_r['id']}: {key} "
                      f"{fast_r[key]} != {slow_r[key]}")
        print(f"  fast-path id {fast_r['id']}: span {fast_r['span']}, "
              f"homing {fast_r['new_homing']}, "
              f"tol +-{fast_r['span_tol']} ({fast_r['span_basis']})")

    # --- stale reference: the fast phase must notice the stop early, retreat
    #     and re-measure that end slowly instead of trusting the prediction ---
    stale = SimpleNamespace(**base)
    stale.fast_step, stale.fast_dwell = 10, 0.0005
    stale.position = [1]
    io_stale = FakeIO({1: dict(hard=(600, 3400), homing=0, actual=2000)},
                      max_step=10)
    hold_all(io_stale, io_stale.ids(), stale)
    stale_res = calibrate_joint(io_stale, "T", 1,
                                dict(homing=0, hard_limits=[400, 3200]), stale)
    for key in ("hard_low", "hard_high", "span"):
        if stale_res[key] != results[0][key]:
            ok = False
            print(f"  SELF-TEST FAIL stale-ref id 1: {key} "
                  f"{stale_res[key]} != {results[0][key]}")
    print(f"  stale-ref test: span {stale_res['span']}, "
          f"measured ends {stale_res['hard_low']}..{stale_res['hard_high']} "
          "after an early-stop retreat")

    # --- bounded check (--verify-only) must pass and must not write EEPROM ---
    check = check_joint_bounded(io, 1, refs[1], cfg)
    if check["max_tracking_error"] > 15:
        ok = False
        print(f"  SELF-TEST FAIL bounded check error {check['max_tracking_error']}")
    print(f"  bounded-check id 1: {check['low']}..{check['high']}, "
          f"max tracking error {check['max_tracking_error']} counts")

    # an obstruction must abort before anything is written
    bad = FakeIO({1: dict(hard=(1000, 1100), homing=0, actual=1050)})
    cfg_bad = SimpleNamespace(**vars(cfg))
    cfg_bad.position = [1]
    hold_all(bad, [1], cfg_bad)
    try:
        calibrate_joint(bad, "T", 1, dict(hard_limits=[600, 3400]), cfg_bad)
    except RuntimeError as exc:
        print(f"  obstruction test: aborted as expected ({exc})")
        if bad.servos[1]["homing"] != 0:
            ok = False
            print("  SELF-TEST FAIL: offset was written despite the span mismatch")
    else:
        ok = False
        print("  SELF-TEST FAIL: a 100-count span was accepted against a 2800 reference")

    # a re-seated horn shifts the phase but not the travel: the run must still
    # succeed, keep the measured span, and flag the homing drift loudly
    slipped = FakeIO({1: dict(hard=(804, 3604), homing=0, actual=2000)})
    cfg_slip = SimpleNamespace(**vars(cfg))
    cfg_slip.position = [1]
    hold_all(slipped, [1], cfg_slip)
    res = calibrate_joint(slipped, "T", 1, dict(homing=0, hard_limits=[600, 3400]),
                          cfg_slip)
    if res["span"] != 2800:
        ok = False
        print(f"  SELF-TEST FAIL phase slip changed the span to {res['span']}")
    if abs(res["homing_drift"]) <= cfg_slip.homing_warn:
        ok = False
        print("  SELF-TEST FAIL phase slip did not raise a homing-drift warning")
    print(f"  phase-slip test: span {res['span']}, homing drift "
          f"{res['homing_drift']:+d} flagged")

    # a range parked across register 0 (stale homing / re-seat) must be measured
    # by shifting the offset mid-sweep instead of aborting at the boundary
    wrapped = FakeIO({1: dict(hard=(600, 3400), homing=1000, actual=2000)})
    cfg_wrap = SimpleNamespace(**vars(cfg))
    cfg_wrap.position = [1]
    hold_all(wrapped, [1], cfg_wrap)
    wrap_res = calibrate_joint(wrapped, "T", 1,
                               dict(homing=1000, hard_limits=[600, 3400]), cfg_wrap)
    if wrap_res["span"] != 2800:
        ok = False
        print(f"  SELF-TEST FAIL wrap test changed the span to {wrap_res['span']}")
    wrap_low = (600 - wrapped.servos[1]["homing"]) % 4096
    if wrap_low != 40:
        ok = False
        print(f"  SELF-TEST FAIL wrap test reported hard low {wrap_low} != 40")
    print(f"  wrap test: span {wrap_res['span']}, reported hard low {wrap_low}, "
          f"homing {wrap_res['new_homing']}")

    # A pre-centering guess from the reference must never write |H| > 1800:
    # build_log.md measured the position loop running away at -1825.  head_motor_2
    # from a factory offset is exactly such a case (-1942 without the guard).
    guard_spec = {1: dict(hard=(800, 3220), homing=85, actual=2000)}
    guard_cfg = SimpleNamespace(**base)
    guard_cfg.names = {1: "head2"}
    guard_cfg.position = [1]
    guard_cfg.velocity = []
    guard_io = FakeIO(guard_spec)
    written = []
    real_set_homing = guard_io.set_homing

    def spy(sid, value, _real=real_set_homing, _out=written):
        _out.append(int(value))
        return _real(sid, value)

    guard_io.set_homing = spy
    hold_all(guard_io, guard_io.ids(), guard_cfg)
    guard_res = calibrate_joint(
        guard_io, "T", 1,
        dict(id=1, name="head2", homing=1794,
             range=[400, 2820], hard_limits=[400, 2820]), guard_cfg)
    worst = max((abs(v) for v in written), default=0)
    if worst > 1800:
        ok = False
        print(f"  SELF-TEST FAIL over-1800 pre-shift: wrote homing {worst}")
    if guard_res["span"] != 2420:
        ok = False
        print(f"  SELF-TEST FAIL over-1800 pre-shift changed the span to "
              f"{guard_res['span']}")
    print(f"  over-1800 pre-shift test: span {guard_res['span']}, "
          f"homing writes {written}, worst {worst}")

    print("SELF-TEST " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial port, e.g. /dev/cu.usbmodem...")
    parser.add_argument("--board", choices=["A", "B", "auto"], default="auto")
    parser.add_argument("--joints", default="all",
                        help="ids to calibrate, e.g. '5' or '1-4,6' or 'all'")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--yes", action="store_true", help="skip the confirmation prompt")
    # --- motion ------------------------------------------------------------
    parser.add_argument("--step", type=int, default=4,
                        help="slow approach step in counts (default 4)")
    parser.add_argument("--dwell", type=float, default=0.03,
                        help="slow approach period in seconds (default 0.03)")
    parser.add_argument("--fast-step", type=int, default=10,
                        help="fast travel step in counts (default 10; a value "
                             "<= --step disables the two-speed path)")
    parser.add_argument("--fast-dwell", type=float, default=0.02,
                        help="fast travel period in seconds (default 0.02)")
    parser.add_argument("--slow-zone", type=int, default=200,
                        help="counts before the expected end where the slow "
                             "approach starts (default 200)")
    parser.add_argument("--fast-stall-s", type=float, default=0.12)
    parser.add_argument("--fast-load-stop", type=int, default=700)
    parser.add_argument("--fast-current-stop", type=int, default=400)
    parser.add_argument("--stall-s", type=float, default=0.25)
    parser.add_argument("--track-err", type=int, default=40)
    parser.add_argument("--load-stop", type=int, default=800)
    parser.add_argument("--current-stop", type=int, default=500)
    parser.add_argument("--temp-abort", type=int, default=55)
    parser.add_argument("--v-min", type=float, default=10.0)
    parser.add_argument("--v-max", type=float, default=12.8)
    parser.add_argument("--backoff", type=int, default=80)
    parser.add_argument("--backoff-s", type=float, default=0.3)
    parser.add_argument("--settle-s", type=float, default=0.3)
    parser.add_argument("--low-margin", type=int, default=40)
    parser.add_argument("--soft-margin", type=int, default=30)
    parser.add_argument("--sweep-timeout", type=float, default=90.0)
    # --- bus ---------------------------------------------------------------
    parser.add_argument("--timeout", type=float, default=0.05,
                        help="serial reply timeout in seconds (default 0.05; "
                             "raise it if the adapter needs longer)")
    # --- accuracy / safety -------------------------------------------------
    parser.add_argument("--span-tol-frac", type=float, default=0.05,
                        help="span band against the manual reference (default 5%%)")
    parser.add_argument("--span-drift-frac", type=float, default=0.02,
                        help="span band against the previous auto-calibration "
                             "(default 2%%)")
    parser.add_argument("--span-tol-abs", type=int, default=60,
                        help="minimum span band in counts (default 60)")
    parser.add_argument("--homing-warn", type=int, default=60,
                        help="warn when the new homing offset differs from the "
                             "reference by more than this many counts "
                             "(default 60 = 5.3 deg)")
    parser.add_argument("--torque-limit", type=int, default=0,
                        help="cap the driven joint's Torque_Limit (0-1000) while "
                             "it is calibrated, then restore the original value "
                             "(default 0 = do not touch)")
    parser.add_argument("--verify-only", action="store_true",
                        help="bounded health check of the calibrated range: no "
                             "hard-stop search, no EEPROM writes")
    parser.add_argument("--skip-verify", action="store_true")
    parser.add_argument("--write-limits", action="store_true",
                        help="also write Min/Max_Position_Limit (LeRobot style)")
    parser.add_argument("--start-pose", action="store_true",
                        help="move to calibration/initial_pose.json before measuring")
    parser.add_argument("--no-pose", action="store_true",
                        help="do not move to/from initial_pose.json; hold the current "
                             "pose before and after the run (useful when calibrating "
                             "only a few joints)")
    parser.add_argument("--release", action="store_true",
                        help="release torque at the end instead of holding the pose")
    parser.add_argument("--update-json", action="store_true",
                        help="write the new offsets back into the reference JSON")
    parser.add_argument("--robot-id", default="my_xlerobot",
                        help="LeRobot robot id / calibration file name (default: my_xlerobot)")
    parser.add_argument("--export-lerobot", metavar="PATH", default=None,
                        help="LeRobot calibration JSON path "
                             "(default: calibration/lerobot/<robot_id>.json)")
    parser.add_argument("--no-install-cache", action="store_true",
                        help="do not also copy the JSON into LeRobot's ~/.cache calibration dir")
    parser.add_argument("--install-cache-only", action="store_true",
                        help="copy calibration/lerobot/<robot_id>.json into LeRobot's cache "
                             "and exit (no hardware needed; useful after clearing the cache)")
    parser.add_argument("--report-dir", default="calibration/raw")
    return parser.parse_args(argv)


def parse_joint_ids(spec, board_cfg):
    if spec == "all":
        return list(board_cfg["position"])
    out = []
    for part in spec.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    unknown = [sid for sid in out if sid not in board_cfg["position"]]
    if unknown:
        raise SystemExit(f"not position-mode joints on this board: {unknown}")
    return out


def detect_board(io):
    ids = io.ids()
    for name, cfg in BOARDS.items():
        if len(ids) == cfg["count"]:
            return name
    raise SystemExit(f"cannot infer the board from ids {ids}; pass --board")


def confirm_start(port, board, selected, args):
    mode = "bounded check" if args.verify_only else "full calibration"
    print(f"\n=== supervised automatic calibration: {mode} ===")
    print(f"port      : {port}")
    print(f"board     : {BOARDS[board]['label']}")
    print(f"joints    : {selected}")
    if args.verify_only:
        print("this mode drives the calibrated range only; it never looks for a")
        print("hard stop and never writes EEPROM.  keep the 12 V disconnect in reach")
        print("and the swept volume clear.")
    else:
        print(f"slow ramp : {args.step} counts / {args.dwell}s "
              f"(~{args.step / args.dwell:.0f} counts/s)")
        print(f"fast ramp : {args.fast_step} counts / {args.fast_dwell}s "
              f"(~{args.fast_step / args.fast_dwell:.0f} counts/s), "
              f"slowing {args.slow_zone} counts before each expected end")
        print("the script will drive every selected joint into BOTH mechanical stops,")
        print("then write new homing offsets.  keep the 12 V disconnect in reach, the")
        print("arm supported, and cables (wrist camera, head camera) clear of the")
        print("swept volume.  an abnormal span stops the run before anything is written.")
        if args.torque_limit:
            print(f"torque cap: {args.torque_limit}/1000 while a joint is calibrated")
    if args.yes:
        return
    answer = input("type YES to start: ").strip()
    if answer != "YES":
        raise SystemExit("aborted by user")


def run(args):
    if args.install_cache_only:
        source = (Path(args.export_lerobot).expanduser() if args.export_lerobot
                  else LEROBOT_CALIB_DIR / f"{args.robot_id}.json")
        if not source.is_file():
            raise SystemExit(
                f"calibration file not found: {source}\n"
                "Run the calibration first, or pass --export-lerobot PATH.")
        install_lerobot_cache(source, args.robot_id)
        return 0

    if args.no_pose:
        print("WARNING: --no-pose holds every joint at whatever pose the arm is in "
              "right now; a stop-to-stop sweep can then run into the cart, the "
              "camera mount or the other arm.  The agreed initial pose is the safer "
              "default -- only skip it while watching the arm.", flush=True)

    if args.board == "auto":
        if not args.port:
            raise SystemExit("--board auto needs --port (or pass --board A/B for --dry-run)")
        probe = RealIO(args.port)
        try:
            board = detect_board(probe)
        finally:
            probe.close()
    else:
        board = args.board
    board_cfg = BOARDS[board]

    ref = load_reference(board)
    selected = parse_joint_ids(args.joints, board_cfg)
    cfg = SimpleNamespace(
        board=board, names=board_cfg["names"],
        position=board_cfg["position"], velocity=board_cfg["velocity"],
        step=args.step, dwell=args.dwell, stall_s=args.stall_s,
        fast_step=args.fast_step, fast_dwell=args.fast_dwell,
        fast_stall_s=args.fast_stall_s, fast_load_stop=args.fast_load_stop,
        fast_current_stop=args.fast_current_stop, slow_zone=args.slow_zone,
        track_err=args.track_err, load_stop=args.load_stop,
        current_stop=args.current_stop, temp_abort=args.temp_abort,
        v_min=args.v_min, v_max=args.v_max, backoff=args.backoff,
        backoff_s=args.backoff_s, settle_s=args.settle_s,
        low_margin=args.low_margin, soft_margin=args.soft_margin,
        sweep_timeout=args.sweep_timeout,
        span_tol_frac=args.span_tol_frac,
        span_drift_frac=args.span_drift_frac,
        span_tol_abs=args.span_tol_abs, homing_warn=args.homing_warn,
        torque_limit=args.torque_limit,
        verify=not args.skip_verify, write_limits=args.write_limits,
    )

    # ---- dry run ---------------------------------------------------------
    if args.dry_run:
        print(f"board : {board} ({board_cfg['label']})")
        print(f"joints: {selected}")
        two_speed = args.fast_step > args.step and args.fast_dwell < args.dwell
        eff_step, eff_dwell = ((args.fast_step, args.fast_dwell) if two_speed
                               else (args.step, args.dwell))
        fast_rate = max(eff_step / max(eff_dwell, 1e-3), 1)
        slow_rate = max(args.step / max(args.dwell, 1e-3), 1)
        total = 0.0
        for sid in selected:
            entry = ref.get(sid, {})
            hard = entry.get("hard_limits") or entry.get("range")
            span = (hard[1] - hard[0]) if hard else 2500
            print(f"  id {sid:2d} {board_cfg['names'][sid]:24s} "
                  f"reference span {span}")
            if args.verify_only:
                total += 2 * span / fast_rate + 0.6
            elif two_speed:
                slow = 2 * min(args.slow_zone, span / 2)
                total += (2 * span - slow) / fast_rate + slow / slow_rate
                total += (span / 2) / fast_rate          # move to mid
                total += (2 * span) / fast_rate          # bounded verification
                total += 3.0                             # settles / back-offs
            else:
                total += (2 * span) / slow_rate
                total += (span / 2) / slow_rate
                total += (2 * span) / slow_rate
                total += 3.0
        mode = "bounded check" if args.verify_only else "full calibration"
        print(f"mode  : {mode}")
        print(f"estimated motion time: ~{total / 60:.1f} min "
              "(excludes bus overhead and pose moves)")
        export_path = (Path(args.export_lerobot).expanduser() if args.export_lerobot
                       else LEROBOT_CALIB_DIR / f"{args.robot_id}.json")
        print(f"LeRobot export     : {export_path}"
              + ("" if args.no_install_cache else f"  (+ cache copy for {args.robot_id})"))
        print("dry run: no serial port opened, nothing moved")
        return 0

    if not args.port:
        raise SystemExit("--port is required")

    confirm_start(args.port, board, selected, args)

    io = RealIO(args.port, timeout=args.timeout)
    results = []
    hold_ids = list(board_cfg["position"])
    started_at = now()
    prefix = "bounded" if args.verify_only else "auto_cal"
    report_path = (ROOT / args.report_dir /
                   f"{prefix}_{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}.json")
    old_limits = {}
    try:
        all_ids, widened, old_limits = preflight(io, cfg, selected,
                                                 widen=not args.verify_only)
        hold_widened = hold_all(io, hold_ids, cfg)
        old_limits.update(hold_widened)
        log(f"all {len(hold_ids)} position servos holding torque at their current pose")

        if args.verify_only:
            for sid in selected:
                t0 = now()
                result = check_joint_bounded(io, sid, ref.get(sid), cfg)
                result["elapsed_s"] = round(now() - t0, 1)
                results.append(result)
                log(f"  id {sid}: ok, max tracking error "
                    f"{result['max_tracking_error']} counts "
                    f"({result['elapsed_s']}s)")
            if args.release:
                for sid in hold_ids:
                    io.set_torque(sid, 0)
                log("torque released")
            else:
                log("bounded check finished; torque left on")
        else:
            if args.start_pose and not args.no_pose:
                targets = pose_targets(io, board, ref)
                if targets:
                    log(f"moving to initial pose: {targets}")
                    move_all_to(io, targets, cfg)

            for sid in selected:
                t0 = now()
                original_cap = None
                if args.torque_limit:
                    original_cap = int(io.torque_limit(sid))
                    capped = min(original_cap, args.torque_limit)
                    io.set_torque_limit(sid, capped)
                    log(f"  id {sid}: torque limit {original_cap} -> {capped}/1000 "
                        "while sweeping")
                try:
                    result = calibrate_joint(io, board, sid, ref.get(sid), cfg)
                finally:
                    if original_cap is not None:
                        io.set_torque_limit(sid, original_cap)
                result["elapsed_s"] = round(now() - t0, 1)
                results.append(result)
                log(f"  id {sid}: old homing {result['old_homing']} -> "
                    f"{result['new_homing']}, soft "
                    f"{result['soft_low']}..{result['soft_high']}  "
                    f"({result['elapsed_s']}s)")
                if cfg.verify:
                    verify_joint(io, sid, result["soft_low"], result["soft_high"], cfg)
                    result["verified"] = True
                if sid in widened or cfg.write_limits:
                    io.set_limit(sid, "min", result["soft_low"])
                    io.set_limit(sid, "max", result["soft_high"])
                    result["limits_written"] = True
                ramp_joint(io, sid,
                           (result["soft_low"] + result["soft_high"]) // 2,
                           cfg, *fast_speed(cfg))

            # Joints widened only to hold them still get their limits back,
            # unless the calibration moved them out of the old range.
            done_ids = {int(r["id"]) for r in results}
            for sid, (lo, hi) in hold_widened.items():
                if sid in done_ids:
                    continue
                try:
                    pos_now = io.pos(sid)
                    if lo <= pos_now <= hi:
                        io.set_limit(sid, "min", lo)
                        io.set_limit(sid, "max", hi)
                        log(f"restored limits {lo}..{hi} on id {sid}")
                    else:
                        log(f"WARNING: id {sid} pos {pos_now} outside {lo}..{hi}; "
                            "leaving limits widened")
                except Exception as exc:  # noqa: BLE001 - best effort
                    log(f"WARNING: could not restore limits on id {sid}: {exc}")

            # back to the initial pose, mapped through the new offsets and
            # clamped to the freshly calibrated soft limits
            soft = {r["id"]: (r["soft_low"], r["soft_high"]) for r in results}
            targets = pose_targets(io, board, ref, soft)
            if targets and not args.no_pose:
                log(f"returning to initial pose: {targets}")
                move_all_to(io, targets, cfg)
            elif args.no_pose:
                log("--no-pose: holding the current pose")
            if args.release:
                for sid in hold_ids:
                    io.set_torque(sid, 0)
                log("torque released")
            else:
                log("holding the initial pose (torque on)")

        elapsed = round(now() - started_at, 1)
        write_report(board, args.port, args, results, report_path,
                     mode="verify-only" if args.verify_only else "calibrate",
                     elapsed=elapsed)
        if not args.verify_only:
            if args.update_json:
                update_calibration_json(board, results)
            # LeRobot needs its own calibration JSON; export it automatically
            # after every full run (partial runs merge into the existing file).
            export_path = (Path(args.export_lerobot).expanduser()
                           if args.export_lerobot
                           else LEROBOT_CALIB_DIR / f"{args.robot_id}.json")
            export_lerobot(board, results, export_path)
            if not args.no_install_cache:
                install_lerobot_cache(export_path, args.robot_id)
    except Exception as exc:  # noqa: BLE001 - any failure must release torque
        print(f"\nSTOPPED: {exc}", flush=True)
        if results:
            print("NOTE: joints already listed below have their NEW offsets written; "
                  "the report records the partial run.", flush=True)
        # Always leave an artifact: an early abort (preflight, a joint that
        # refuses to move) used to write nothing at all, which made a failed run
        # impossible to diagnose afterwards.
        try:
            write_report(board, args.port, args, results, report_path,
                         aborted=str(exc),
                         mode="verify-only" if args.verify_only else "calibrate",
                         elapsed=round(now() - started_at, 1))
        except Exception:
            pass
        # Restore the preflight-widened limits for joints that were not
        # calibrated, unless the joint now sits outside its old range.
        done = {int(r["id"]) for r in results}
        for sid in selected:
            if sid in done or sid not in old_limits:
                continue
            lo, hi = old_limits[sid]
            try:
                pos_now = io.pos(sid)
                if lo <= pos_now <= hi:
                    io.set_limit(sid, "min", lo)
                    io.set_limit(sid, "max", hi)
                    log(f"restored limits {lo}..{hi} on id {sid}")
                else:
                    log(f"WARNING: id {sid} pos {pos_now} outside {lo}..{hi}; "
                        "leaving limits widened")
            except Exception as exc:  # noqa: BLE001 - best effort
                log(f"WARNING: could not restore limits on id {sid}: {exc}")
        try:
            for sid in hold_ids:
                io.set_torque(sid, 0)
            print("torque released on all position servos", flush=True)
        except Exception:
            print("WARNING: could not confirm torque release; cut the 12 V now",
                  flush=True)
        return 1
    finally:
        io.close()

    print("\n=== summary ===")
    total = round(now() - started_at, 1)
    if args.verify_only:
        for result in results:
            print(f"id {result['id']:2d} {result['name']:24s} "
                  f"{result['low']:4d}..{result['high']:4d}  "
                  f"max tracking error {result['max_tracking_error']} counts")
        print(f"PASS: {len(results)} joint(s) stayed in bounds ({total:.0f}s); "
              "no EEPROM writes, no hard stops touched")
        return 0
    for result in results:
        print(f"id {result['id']:2d} {result['name']:24s} "
              f"homing {result['new_homing']:6d}  soft "
              f"{result['soft_low']:4d}..{result['soft_high']:4d}  "
              f"span {result['span']:4d}  drift {result['homing_drift']:+d}  "
              f"{result['elapsed_s']}s")
    drifted = [r for r in results if abs(r["homing_drift"]) > cfg.homing_warn]
    if drifted:
        print("NOTE: homing moved more than the warning threshold on ids "
              + ", ".join(str(r["id"]) for r in drifted)
              + " -- expected after a re-seat; otherwise check the fasteners.")
    print(f"PASS: {len(results)} joint(s) calibrated in {total:.0f}s; "
          "offset written and shift verified; span sanity check passed")
    return 0


def main(argv=None):
    args = parse_args(argv)
    if args.self_test:
        return self_test()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())

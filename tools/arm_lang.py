#!/usr/bin/env python3
"""Offline end-effector command layer for the left XLeRobot/SO-101 arm.

Phase A: parse a small fixed command grammar, run FK/IK against the viewer
URDF + calibration ranges, and print the joint targets.  No serial port is
opened; the robot state is simulated in memory so the whole thing can be
tested before touching hardware.

Examples:
    python tools/arm_lang.py
    > forward 3cm
    > left 2cm
    > rotate cw 15deg
    > where
    > home

Frame: "forward" is the robot's front (-X of the chassis), "left" is +Y,
"up" is +Z.  TCP for this phase is the Fixed_Jaw link origin (gripper base).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "dashboard" / "static" / "robot3d" / "xlerobot.urdf"
CALIB = ROOT / "calibration" / "lerobot" / "my_xlerobot.json"
INITIAL = ROOT / "calibration" / "initial_pose.json"

LEFT_JOINTS = {
    "pan":   ("Rotation_L",     "left_arm_shoulder_pan"),
    "lift":  ("Pitch_L",        "left_arm_shoulder_lift"),
    "elbow": ("Elbow_L",        "left_arm_elbow_flex"),
    "wrist": ("Wrist_Pitch_L",  "left_arm_wrist_flex"),
    "roll":  ("Wrist_Roll_L",   "left_arm_wrist_roll"),
    "jaw":   ("Jaw_L",          "left_arm_gripper"),
}
TCP_LINK = "Fixed_Jaw"
CHAIN = ["Rotation_L", "Pitch_L", "Elbow_L", "Wrist_Pitch_L", "Wrist_Roll_L"]


# ---------------------------------------------------------------------------
# 4x4 transforms (pure stdlib)
# ---------------------------------------------------------------------------
def _mat(a, b):
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(4))
    return out


def _trans(xyz, rpy=(0.0, 0.0, 0.0)):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp,     cp * sr,                cp * cr,                xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot(axis, angle):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return [
        [x * x * C + c,   x * y * C - z * s, x * z * C + y * s, 0.0],
        [y * x * C + z * s, y * y * C + c,   y * z * C - x * s, 0.0],
        [z * x * C - y * s, z * y * C + x * s, z * z * C + c,   0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _pos(m):
    return (m[0][3], m[1][3], m[2][3])


# ---------------------------------------------------------------------------
# URDF + calibration
# ---------------------------------------------------------------------------
class Kinematics:
    def __init__(self, urdf_path: Path = URDF, calib_path: Path = CALIB):
        import xml.etree.ElementTree as ET
        self.joints = {}
        root = ET.parse(str(urdf_path)).getroot()
        for j in root.findall("joint"):
            name = j.get("name")
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            origin = j.find("origin")
            xyz = [float(v) for v in (origin.get("xyz") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy") if origin is not None else "0 0 0").split()]
            axis_el = j.find("axis")
            axis = [float(v) for v in (axis_el.get("xyz") if axis_el is not None else "0 0 0").split()]
            limit = j.find("limit")
            lower = float(limit.get("lower")) if limit is not None and limit.get("lower") else None
            upper = float(limit.get("upper")) if limit is not None and limit.get("upper") else None
            self.joints[name] = dict(parent=parent, child=child, xyz=xyz, rpy=rpy,
                                     axis=axis, lower=lower, upper=upper)
        self.cal = json.loads(Path(calib_path).read_text())
        self.by_urdf = {}
        for key, (urdf_name, lerobot_name) in LEFT_JOINTS.items():
            self.by_urdf[urdf_name] = (key, lerobot_name, self.cal[lerobot_name])

    def raw_to_angle(self, urdf_name: str, raw: float) -> float:
        key, lname, cal = self.by_urdf[urdf_name]
        j = self.joints[urdf_name]
        if j["lower"] is None or j["upper"] is None:
            lo, hi = -math.pi, math.pi
        else:
            lo, hi = j["lower"], j["upper"]
        cmin, cmax = float(cal["range_min"]), float(cal["range_max"])
        if cmax <= cmin or hi <= lo:
            return (lo + hi) / 2
        mid_raw = (cmin + cmax) / 2
        mid_angle = (lo + hi) / 2
        raw_now = float(raw)
        if int(cal.get("drive_mode", 0)) == 1:
            raw_now = cmin + cmax - raw_now
        angle = mid_angle + (raw_now - mid_raw) * (hi - lo) / (cmax - cmin)
        return max(lo, min(hi, angle))

    def angle_to_raw(self, urdf_name: str, angle: float) -> int:
        key, lname, cal = self.by_urdf[urdf_name]
        j = self.joints[urdf_name]
        if j["lower"] is None or j["upper"] is None:
            lo, hi = -math.pi, math.pi
        else:
            lo, hi = j["lower"], j["upper"]
        cmin, cmax = int(cal["range_min"]), int(cal["range_max"])
        if hi <= lo:
            return int(round((cmin + cmax) / 2))
        mid_angle = (lo + hi) / 2
        mid_raw = (cmin + cmax) / 2
        raw = mid_raw + (angle - mid_angle) * (cmax - cmin) / (hi - lo)
        if int(cal.get("drive_mode", 0)) == 1:
            raw = cmin + cmax - raw
        return int(round(max(cmin, min(cmax, raw))))

    def fk_angles(self, angles: dict[str, float], target_link: str = TCP_LINK):
        """World (chassis frame) transform of target_link for joint angles."""
        world = {}
        def walk(link, T):
            world[link] = T
            for name, j in self.joints.items():
                if j["parent"] != link:
                    continue
                Tj = _mat(T, _trans(j["xyz"], j["rpy"]))
                if j["lower"] is not None and name in angles:
                    Tj = _mat(Tj, _rot(j["axis"], angles[name]))
                walk(j["child"], Tj)
        walk("chassis", [[1.0 if i == k else 0.0 for k in range(4)] for i in range(4)])
        if target_link not in world:
            raise KeyError(f"link {target_link} not reachable")
        return world[target_link]

    def fk_raw(self, raw: dict[str, int]):
        angles = {u: self.raw_to_angle(u, raw[l]) for u, (k, l, c) in self.by_urdf.items()}
        return self.fk_angles(angles)

    def tcp(self, raw: dict[str, int]):
        return _pos(self.fk_raw(raw))

    def _solve_lift_elbow(self, angles, target, iterations=50):
        """DLS for lift/elbow with the pan fixed. Returns (angles, err)."""
        angles = dict(angles)
        for _ in range(iterations):
            pos = _pos(self.fk_angles(angles))
            err = [target[i] - pos[i] for i in range(3)]
            if math.sqrt(sum(e * e for e in err)) < 1e-4:
                break
            J = [[0.0, 0.0] for _ in range(3)]
            eps = 1e-4
            for c, n in enumerate(("Pitch_L", "Elbow_L")):
                plus = dict(angles); minus = dict(angles)
                plus[n] += eps; minus[n] -= eps
                pp, pm = _pos(self.fk_angles(plus)), _pos(self.fk_angles(minus))
                for r in range(3):
                    J[r][c] = (pp[r] - pm[r]) / (2 * eps)
            JTJ = [[sum(J[r][i] * J[r][k] for r in range(3)) + (1e-5 if i == k else 0.0)
                    for k in range(2)] for i in range(2)]
            b = [sum(J[r][i] * err[r] for r in range(3)) for i in range(2)]
            dq = _solve2(JTJ, b)
            for i, n in enumerate(("Pitch_L", "Elbow_L")):
                lo = self.joints[n]["lower"]; hi = self.joints[n]["upper"]
                dq[i] = max(-0.2, min(0.2, dq[i]))
                angles[n] = max(lo, min(hi, angles[n] + dq[i]))
        pos = _pos(self.fk_angles(angles))
        err = math.sqrt(sum((target[i] - pos[i]) ** 2 for i in range(3)))
        return angles, err

    def solve_position(self, raw: dict[str, int], target_xyz, iterations: int = 30):
        """Position IK by scanning pan, then solving lift/elbow in that plane.

        The arm starts near vertical where pan is singular and the local
        Jacobian has little Z sensitivity; scanning pan plus a few elbow/lift
        seeds avoids the local minimum.  Among the solutions that actually hit
        the target, prefer the one closest to the current pose (no arm flips).
        """
        base = {u: self.raw_to_angle(u, raw[l]) for u, (k, l, c) in self.by_urdf.items()}
        pan_lo = self.joints["Rotation_L"]["lower"]
        pan_hi = self.joints["Rotation_L"]["upper"]
        target = list(target_xyz)
        candidates = []

        def seeds(ang):
            out = [dict(ang)]
            for joint, delta in (("Elbow_L", 0.45), ("Elbow_L", -0.45)):
                a = dict(ang)
                lo = self.joints[joint]["lower"]; hi = self.joints[joint]["upper"]
                a[joint] = max(lo, min(hi, a[joint] + delta))
                out.append(a)
            return out

        for step, span in ((math.radians(10), math.radians(90)), (math.radians(2), math.radians(10))):
            center = base["Rotation_L"] if not candidates else candidates[0][2]["Rotation_L"]
            n = max(1, int(round(span / step)))
            for k in range(-n, n + 1):
                ang0 = dict(base)
                ang0["Rotation_L"] = max(pan_lo, min(pan_hi, center + k * step))
                for ang in seeds(ang0):
                    solved, err = self._solve_lift_elbow(ang, target, iterations)
                    move = (abs(solved["Rotation_L"] - base["Rotation_L"]) +
                            abs(solved["Pitch_L"] - base["Pitch_L"]) +
                            abs(solved["Elbow_L"] - base["Elbow_L"]))
                    candidates.append((err, move, solved))

        good = [c for c in candidates if c[0] < 0.003]
        if good:
            good.sort(key=lambda c: (c[1], c[0]))
            err, _, angles = good[0]
        else:
            candidates.sort(key=lambda c: c[0])
            err, _, angles = candidates[0]
        out = dict(raw)
        for n in ("Rotation_L", "Pitch_L", "Elbow_L"):
            key = [k for k, v in LEFT_JOINTS.items() if v[0] == n][0]
            out[LEFT_JOINTS[key][1]] = self.angle_to_raw(n, angles[n])
        return out, err, err < 0.005


def _solve2(A, b):
    det = A[0][0] * A[1][1] - A[0][1] * A[1][0]
    if abs(det) < 1e-12:
        return [0.0, 0.0]
    return [(b[0] * A[1][1] - A[0][1] * b[1]) / det,
            (A[0][0] * b[1] - b[0] * A[1][0]) / det]


def _solve3(A, b):
    """Gaussian elimination for a 3x3 system."""
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            return [0.0, 0.0, 0.0]
        M[c], M[p] = M[p], M[c]
        piv = M[c][c]
        for j in range(c, 4):
            M[c][j] /= piv
        for r in range(3):
            if r == c:
                continue
            f = M[r][c]
            for j in range(c, 4):
                M[r][j] -= f * M[c][j]
    return [M[0][3], M[1][3], M[2][3]]


# ---------------------------------------------------------------------------
# command parser
# ---------------------------------------------------------------------------
@dataclass
class Command:
    kind: str              # move | rotate | pitch | gripper | home | where | stop | help
    axis: str = ""         # forward/back/left/right/up/down or cw/ccw
    value: float = 0.0     # metres or radians (converted)
    raw: str = ""


_NUM = r"[-+]?\d+(?:\.\d+)?"
_UNIT = r"(cm|mm|m|厘米|毫米|米|度|deg|degrees?)"
_ALIASES = {
    "前": "forward", "往前": "forward", "向前": "forward", "forward": "forward",
    "后": "back", "往后": "back", "向后": "back", "back": "back", "backward": "back",
    "左": "left", "往左": "left", "向左": "left", "left": "left",
    "右": "right", "往右": "right", "向右": "right", "right": "right",
    "上": "up", "往上": "up", "向上": "up", "up": "up",
    "下": "down", "往下": "down", "向下": "down", "down": "down",
    "顺时针": "cw", "cw": "cw", "逆时针": "ccw", "ccw": "ccw",
    "rotate": "rotate", "转动": "rotate", "转": "rotate",
    "张开": "open", "打开": "open", "open": "open",
    "闭合": "close", "关闭": "close", "close": "close",
    "回中位": "home", "home": "home", "位置": "where", "where": "where",
    "停": "stop", "停止": "stop", "stop": "stop", "帮助": "help", "help": "help",
}


def _number(text: str, default_unit: str = "cm") -> float:
    m = re.search(r"(" + _NUM + r")\s*(" + _UNIT + r")?", text)
    if not m:
        raise ValueError(f"找不到数字: {text!r}")
    n = float(m.group(1))
    unit = (m.group(2) or default_unit).lower()
    if unit in ("mm", "毫米"):
        return n / 1000.0
    if unit in ("m", "米"):
        return n
    if unit == "厘米":
        return n / 100.0
    if unit in ("度", "deg", "degree", "degrees"):
        return math.radians(n)
    return n / 100.0


def parse_command(text: str) -> Command:
    s = text.strip().lower()
    if not s:
        raise ValueError("空命令")
    first = re.split(r"[\s,，]+", s)[0]
    key = _ALIASES.get(first, _ALIASES.get(s))
    if key is None:
        raise ValueError(f"不认识指令: {text!r}（输入 help 查看）")
    if key in ("home", "where", "stop", "help"):
        return Command(key, raw=text)
    if key in ("open", "close"):
        pct = None
        m = re.search(r"(\d+(?:\.\d+)?)\s*%", s)
        if m:
            pct = max(0.0, min(100.0, float(m.group(1))))
        return Command("gripper", axis=key, value=pct if pct is not None else -1.0, raw=text)
    if key in ("forward", "back", "left", "right", "up", "down"):
        return Command("move", axis=key, value=_number(s, "cm"), raw=text)
    if key == "rotate":
        direction = "cw" if ("cw" in s or "顺时针" in s or "顺" in s) else "ccw"
        return Command("rotate", axis=direction, value=_number(s, "deg"), raw=text)
    if key in ("cw", "ccw"):
        # rotate cw 15deg / 顺时针 15度
        return Command("rotate", axis=key, value=_number(s, "deg"), raw=text)
    raise ValueError(f"指令参数不完整: {text!r}")


# ---------------------------------------------------------------------------
# executor
# ---------------------------------------------------------------------------
class ArmController:
    def __init__(self, kin: Kinematics | None = None):
        self.kin = kin or Kinematics()
        init = json.loads(INITIAL.read_text())["arm1_boardA"]
        self.home_raw = {LEFT_JOINTS[k][1]: int(init[str(i + 1)]) for i, k in enumerate(
            ["pan", "lift", "elbow", "wrist", "roll", "jaw"])}
        self.raw = dict(self.home_raw)

    def _vec(self, cmd: Command):
        d = cmd.value
        return {
            "forward": (-d, 0.0, 0.0),
            "back": (d, 0.0, 0.0),
            "left": (0.0, d, 0.0),
            "right": (0.0, -d, 0.0),
            "up": (0.0, 0.0, d),
            "down": (0.0, 0.0, -d),
        }[cmd.axis]

    def execute(self, cmd: Command):
        if cmd.kind == "help":
            return "指令: forward/back/left/right/up/down <cm>; rotate cw/ccw <deg>; open/close [%]; home; where; stop"
        if cmd.kind == "stop":
            return "stop: 离线模式没有运动"
        if cmd.kind == "home":
            self.raw = dict(self.home_raw)
            p = self.kin.tcp(self.raw)
            return f"home -> TCP ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m"
        if cmd.kind == "where":
            p = self.kin.tcp(self.raw)
            return f"TCP ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m  raw={self.raw}"
        if cmd.kind == "rotate":
            if cmd.value > math.radians(90):
                return "拒绝: 单次旋转超过 90°"
            urdf = "Wrist_Roll_L"; lname = LEFT_JOINTS["roll"][1]
            ang = self.kin.raw_to_angle(urdf, self.raw[lname]) + (cmd.value if cmd.axis == "cw" else -cmd.value)
            self.raw[lname] = self.kin.angle_to_raw(urdf, ang)
            p = self.kin.tcp(self.raw)
            return f"rotate {cmd.axis} {math.degrees(cmd.value):.0f}° -> roll raw {self.raw[lname]}; TCP ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})"
        if cmd.kind == "gripper":
            urdf = "Jaw_L"; lname = LEFT_JOINTS["jaw"][1]
            cal = self.kin.cal[lname]
            lo, hi = int(cal["range_min"]), int(cal["range_max"])
            if cmd.axis == "open":
                val = hi if cmd.value < 0 else int(lo + (hi - lo) * cmd.value / 100.0)
            else:
                val = lo if cmd.value < 0 else int(hi - (hi - lo) * cmd.value / 100.0)
            self.raw[lname] = max(lo, min(hi, val))
            return f"gripper {cmd.axis} -> raw {self.raw[lname]} ({lo}..{hi})"
        if cmd.kind == "move":
            if cmd.value > 0.10:
                return "拒绝: 单次移动超过 10cm"
            before = self.kin.tcp(self.raw)
            dx, dy, dz = self._vec(cmd)
            target = (before[0] + dx, before[1] + dy, before[2] + dz)
            if target[2] < 0.02:
                return "拒绝: 目标低于地面 (z < 2cm)"
            if math.hypot(target[0], target[1]) > 0.75:
                return "拒绝: 目标超出工作空间 (水平半径 > 0.75m)"
            new_raw, err, ok = self.kin.solve_position(self.raw, target)
            after = self.kin.tcp(new_raw)
            self.raw = new_raw
            return (f"{cmd.axis} {cmd.value*100:.1f}cm -> 目标 ({target[0]:+.3f}, {target[1]:+.3f}, {target[2]:+.3f}) "
                    f"实际 ({after[0]:+.3f}, {after[1]:+.3f}, {after[2]:+.3f}) 误差 {err*1000:.1f}mm "
                    f"{'OK' if ok else 'UNREACHABLE'}  raw={new_raw}")
        return f"未知命令类型 {cmd.kind}"


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def repl(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--script", help="执行一串命令，用 ; 或换行分隔后退出")
    ap.add_argument("--json", action="store_true", help="每条结果额外输出 JSON")
    args = ap.parse_args(argv)
    ctrl = ArmController()
    p = ctrl.kin.tcp(ctrl.raw)
    print(f"左臂离线模式 | TCP 初始 ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m")
    print("输入 help 查看指令；forward 3cm / left 2cm / rotate cw 15deg / where / home / quit")
    if args.script:
        for line in re.split(r"[;\n]+", args.script):
            if not line.strip():
                continue
            try:
                cmd = parse_command(line)
                print(f"> {line.strip()}\n  {ctrl.execute(cmd)}")
            except Exception as exc:
                print(f"> {line.strip()}\n  ERROR: {exc}")
        return 0
    while True:
        try:
            line = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if line.lower() in ("quit", "exit", "q"):
            return 0
        if not line:
            continue
        try:
            cmd = parse_command(line)
            print(ctrl.execute(cmd))
        except Exception as exc:
            print(f"ERROR: {exc}")


if __name__ == "__main__":
    sys.exit(repl())

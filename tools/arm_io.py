"""左臂 A 板 I/O；底盘坐标，米，前方 −X，+Z 向上。导入不连接硬件。"""
from __future__ import annotations

import functools
import json
import logging
import math
import time

from arm_lang import INITIAL, LEFT_JOINTS, Kinematics

MIN_Z = 0.015
MAX_RADIUS = 0.60
MAX_LOAD = 500
MAX_TEMP = 50
DWELL = 0.03
DEFAULT_SPEED = 250
DEFAULT_MAX_STEP = 0.08
SETTLE_TIMEOUT = 5.0
MAX_STEPS_PER_TICK = 50
MAX_TICK_DT = 0.10
JOINT_IDS = {name: sid for sid, (_, name) in enumerate(LEFT_JOINTS.values(), 1)}
IK_JOINTS = ("Rotation_L", "Pitch_L", "Elbow_L", "Wrist_Pitch_L")
IK_TOL = 0.004
IK_SEEDS = 12
IK_MAX_REACH = 0.45      # 肩到 TCP 的链长约 0.417 m（URDF 实测），留一点余量
IK_MIN_REACH = 0.05


def _solve_linear(matrix, rhs):
    """n×n 高斯消元（纯 stdlib，numpy 不是运行依赖）。"""
    size = len(rhs)
    m = [list(row) + [rhs[i]] for i, row in enumerate(matrix)]
    for col in range(size):
        pivot = max(range(col, size), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        for row in range(size):
            if row == col:
                continue
            factor = m[row][col] / m[col][col]
            for k in range(col, size + 1):
                m[row][k] -= factor * m[col][k]
    return [m[i][size] / m[i][i] for i in range(size)]


def solve_ik(kin, seed_raw, target, tol=IK_TOL, seeds=IK_SEEDS, warm=None):
    """4 关节（pan / lift / elbow / wrist_pitch）多起点阻尼最小二乘。

    两个坑都要处理，否则"能到"的点会被判成"够不到"：

    * **手腕必须一起解**。锁死 wrist pitch 会把可达空间缩小很多——实测同一个
      桌面上方点，3 关节差 57.6 mm，4 关节 0.1 mm。
    * **种子要离开奇异位形**。home 是手臂竖直、肘部贴限位，此时肩/肘转一点末端
      高度几乎不变，DLS 会朝"不动末端"的方向跑飞（1 cm 目标偏到 46 cm）。所以
      按肘部行程扫一遍、手腕取两端和中值。

    `warm` 传上一次成功解（LeRobot 关节名），连续移动时通常几次迭代就收敛。
    返回 (raw, err, ok)；`ok` 表示误差 ≤ 10 mm，调用方据此决定是否下发。
    """
    import math as _m

    target = tuple(float(v) for v in target)
    # 先做一次"够不够得到"的廉价判断：够不到就不必跑 12 组种子（冷启动要 1–8 秒）。
    origin = kin.fk_angles({}, "Rotation_Pitch")
    shoulder = (origin[0][3], origin[1][3], origin[2][3])
    distance = _m.dist(target, shoulder)
    if distance > IK_MAX_REACH or distance < IK_MIN_REACH:
        return dict(seed_raw), distance, False
    base_angles = {u: kin.raw_to_angle(u, seed_raw[l]) for u, (_, l, _c) in kin.by_urdf.items()}
    limits = {n: (kin.joints[n]["lower"], kin.joints[n]["upper"]) for n in IK_JOINTS}
    best = (float("inf"), None)

    def fk(angles):
        return [kin.fk_angles(angles)[r][3] for r in range(3)]

    starts = []
    if warm:
        try:
            starts.append({u: kin.raw_to_angle(u, warm[l]) for u, (_, l, _c) in kin.by_urdf.items()})
        except (KeyError, TypeError):
            pass
    elbow_lo, elbow_hi = limits["Elbow_L"]
    wrist_lo, wrist_hi = limits["Wrist_Pitch_L"]
    for index in range(seeds):
        angles = dict(base_angles)
        angles["Elbow_L"] = elbow_lo + (elbow_hi - elbow_lo) * (0.05 + 0.9 * (index % 6) / 5.0)
        wrist_fraction = ((index // 6) % 3) / 2.0
        angles["Wrist_Pitch_L"] = wrist_lo + (wrist_hi - wrist_lo) * wrist_fraction
        offset = (wrist_fraction - 0.5) * 0.6
        angles["Pitch_L"] = max(limits["Pitch_L"][0],
                                min(limits["Pitch_L"][1], angles["Pitch_L"] + offset))
        starts.append(angles)

    for angles in starts:
        damping = 1e-3
        for _ in range(45):
            position = fk(angles)
            error = [target[i] - position[i] for i in range(3)]
            norm = _m.sqrt(sum(e * e for e in error))
            if norm < tol:
                break
            jac = [[0.0] * len(IK_JOINTS) for _ in range(3)]
            eps = 1e-4
            for column, name in enumerate(IK_JOINTS):
                plus = dict(angles)
                minus = dict(angles)
                plus[name] += eps
                minus[name] -= eps
                pp, pm = fk(plus), fk(minus)
                for row in range(3):
                    jac[row][column] = (pp[row] - pm[row]) / (2 * eps)
            size = len(IK_JOINTS)
            ata = [[sum(jac[r][i] * jac[r][k] for r in range(3))
                    + (damping if i == k else 0.0) for k in range(size)] for i in range(size)]
            atb = [sum(jac[r][i] * error[r] for r in range(3)) for i in range(size)]
            step = _solve_linear(ata, atb)
            if step is None:
                break
            length = _m.sqrt(sum(v * v for v in step))
            if length > 0.4:
                step = [v * 0.4 / length for v in step]
            moved = False
            for scale in (1.0, 0.5, 0.25, 0.1):
                candidate = dict(angles)
                for i, name in enumerate(IK_JOINTS):
                    lo, hi = limits[name]
                    candidate[name] = max(lo, min(hi, candidate[name] + scale * step[i]))
                if _m.dist(target, fk(candidate)) < norm:
                    angles, damping, moved = candidate, max(damping * 0.5, 1e-6), True
                    break
            if not moved:
                damping = min(damping * 10, 1e4)
                if damping >= 1e4:
                    break
        final_error = _m.dist(target, fk(angles))
        if final_error < best[0]:
            best = (final_error, dict(angles))
        if best[0] <= tol:
            break

    error, angles = best
    raw = dict(seed_raw)
    for name in IK_JOINTS:
        key = [k for k, v in LEFT_JOINTS.items() if v[0] == name][0]
        raw[LEFT_JOINTS[key][1]] = kin.angle_to_raw(name, angles[name])
    return raw, error, error <= 0.01


LOG = logging.getLogger(__name__)


class SafetyError(RuntimeError):
    """安全边界或硬件保护触发。"""


def _home_raw():
    pose = json.loads(INITIAL.read_text())["arm1_boardA"]
    return {name: int(pose[str(sid)]) for name, sid in JOINT_IDS.items()}


def _guard(method):
    """异常路径尽力松开所有左臂关节，同时保留原始异常。"""
    @functools.wraps(method)
    def wrapped(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except BaseException:
            self._release_best_effort()
            raise
    return wrapped


class FakeBus:
    """仅六个舵机的内存总线；每次 goal 写入最多跟随指定 counts。"""
    def __init__(self, raw=None, *, max_step_per_tick=4095):
        if max_step_per_tick <= 0:
            raise ValueError("假总线步长必须为正")
        raw = _home_raw() if raw is None else raw
        self.max_step_per_tick = max_step_per_tick
        self.closed = False
        self.history = []
        self.state = {}
        for name, sid in JOINT_IDS.items():
            pos = int(raw.get(name, raw.get(sid, raw.get(str(sid), 0))))
            self.state[sid] = dict(pos=pos, goal=pos, torque=0, load=0, temp=25, min=0, max=4095)

    def _joint(self, sid):
        if self.closed:
            raise IOError("假总线已关闭")
        if sid not in self.state:
            raise ValueError("只允许左臂 ID 1–6")
        return self.state[sid]

    def read(self, sid, name, n=2):
        joint = self._joint(sid)
        if name == "volt_temp":
            return int(joint["temp"]) << 8 | 120
        if name == "pos" and joint["torque"]:
            delta = joint["goal"] - joint["pos"]
            joint["pos"] += int(max(-self.max_step_per_tick, min(self.max_step_per_tick, delta)))
        return int(joint[name])

    def read_byte(self, sid, name):
        return self.read(sid, name) & 0xFF

    def write(self, sid, name, value, n=1):
        joint = self._joint(sid)
        self.history.append((sid, name, value, n))
        joint[name] = int(value)
        if name == "goal" and joint["torque"]:
            delta = value - joint["pos"]
            joint["pos"] += int(max(-self.max_step_per_tick, min(self.max_step_per_tick, delta)))

    def scan(self, lo=1, hi=6):
        return [sid for sid in self.state if lo <= sid <= hi]

    def close(self):
        self.closed = True


class ArmIO:
    def __init__(self, port: str | None = None, *, bus=None, dry_run=False,
                 speed=DEFAULT_SPEED, max_step=DEFAULT_MAX_STEP):
        self.port, self.bus, self.dry_run = port, bus, dry_run
        self.speed, self.max_step = speed, max_step
        self.kin = Kinematics()
        self.connected = False
        self.stopped = False
        self._ik_warm = None
        if not math.isfinite(max_step) or max_step <= 0:
            raise ValueError("max_step 必须为有限正数")
        self._speed(speed)

    @staticmethod
    def _speed(speed):
        if not isinstance(speed, int) or isinstance(speed, bool) or speed <= 0:
            raise ValueError("速度必须为正整数 counts/s")
        return speed

    def _ready(self):
        if not self.connected:
            raise RuntimeError("请先 connect()")

    @_guard
    def connect(self):
        if self.connected:
            return
        if self.bus is None:
            if self.dry_run:
                self.bus = FakeBus()
            else:
                if not self.port:
                    raise ValueError("真实连接必须显式指定 A 板串口")
                from xlbus import Bus
                self.bus = Bus(self.port)
        self.connected = True
        self.stopped = False
        self.read_raw()
        LOG.info("左臂已连接")

    def _release_best_effort(self):
        if self.bus is not None and self.connected:
            for sid in JOINT_IDS.values():
                try:
                    self.bus.write(sid, "torque", 0)
                except BaseException:
                    pass

    def release(self):
        if not self.connected:
            return
        first = None
        for sid in JOINT_IDS.values():
            try:
                self.bus.write(sid, "torque", 0)
            except BaseException as exc:
                first = first or exc
        if first is not None:
            raise first

    def close(self):
        if not self.connected:
            return
        try:
            self.release()
        finally:
            try:
                self.bus.close()
            finally:
                self.connected = False
        LOG.info("左臂已松力矩并关闭")

    def read_raw(self):
        self._ready()
        return {name: self.bus.read(sid, "pos", 2) for name, sid in JOINT_IDS.items()}

    def read_state(self):
        return self._read_state(include_torque=True)

    def _read_state(self, *, include_torque):
        self._ready()
        state = []
        for name, sid in JOINT_IDS.items():
            if hasattr(self.bus, "_xfer"):
                # STS3215 连续状态区：一次事务获取位置、负载和温度。
                frame = self.bus._xfer(sid, 2, [56, 15], 15)
                data = frame[5:-1]
                if len(data) != 15:
                    raise IOError(f"左臂 ID {sid} 状态块长度错误")
                pos = int.from_bytes(data[0:2], "little")
                load = int.from_bytes(data[4:6], "little") & 0x3FF
                temp = data[7]
            else:
                pos = self.bus.read(sid, "pos", 2)
                load = self.bus.read(sid, "load", 2) & 0x3FF
                temp = (self.bus.read(sid, "volt_temp", 2) >> 8) & 0xFF
            joint = dict(id=sid, name=name, pos=pos, load=load, temp=temp)
            if include_torque:
                joint["torque"] = self.bus.read_byte(sid, "torque")
            state.append(joint)
        return state

    def tcp(self):
        return tuple(self.kin.tcp(self.read_raw()))

    def _check_state(self):
        state = self._read_state(include_torque=False)
        for joint in state:
            if joint["load"] > MAX_LOAD or joint["temp"] > MAX_TEMP:
                self.stopped = True
                raise SafetyError(f"左臂 ID {joint['id']} 负载或温度超限")
        return {joint["name"]: joint["pos"] for joint in state}

    @staticmethod
    def _workspace(xyz):
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            raise SafetyError("坐标必须为三个有限数")
        if xyz[2] < MIN_Z:
            raise SafetyError("目标低于安全高度")
        if math.hypot(xyz[0], xyz[1]) > MAX_RADIUS:
            raise SafetyError("目标超出水平工作半径")

    @_guard
    def hold(self):
        self._ready()
        if self.stopped:
            raise SafetyError("已急停；请关闭并重新连接")
        raw = self._check_state()
        # 只读软限位；绝不写 EEPROM。先验证全部关节，才允许发送 goal。
        for name, sid in JOINT_IDS.items():
            lo = self.bus.read(sid, "min", 2)
            hi = self.bus.read(sid, "max", 2)
            if not lo <= raw[name] <= hi:
                reason = (f"左臂 id {sid} 在 pos {raw[name]}，软限位 {lo}..{hi} 之外；"
                          "先把它挪回范围内或重标定")
                LOG.warning(reason)
                raise SafetyError(reason)
        # 上力矩前覆盖旧 goal，防止恢复上次遗留运动。
        for name, sid in JOINT_IDS.items():
            self.bus.write(sid, "goal", raw[name], 2)
        for sid in JOINT_IDS.values():
            self.bus.write(sid, "torque", 1)

    def estop(self):
        self.stopped = True
        self.release()
        LOG.warning("左臂急停，已松力矩")

    @_guard
    def move_joints(self, raw, *, speed=None, hold=True):
        self._ready()
        if self.stopped:
            raise SafetyError("已急停；请关闭并重新连接")
        speed = self._speed(self.speed if speed is None else speed)
        if set(raw) - set(JOINT_IDS):
            raise ValueError("只接受六个左臂关节名")
        start = self._check_state()
        target = dict(start)
        for name, value in raw.items():
            if not isinstance(value, int) or isinstance(value, bool) or not 0 <= value <= 4095:
                raise ValueError("raw 必须为 0–4095 整数")
            target[name] = value
        self._workspace(self.kin.tcp(target))
        self.hold()
        # 固定安全采样周期，实测时间积累整数 counts 预算；丢弃卡顿补偿。
        budget = 0.0
        last_t = time.monotonic()
        goals = dict(start)
        while goals != target:
            time.sleep(DWELL)
            now = time.monotonic()
            dt = max(0.0, min(now - last_t, MAX_TICK_DT))
            last_t = now
            budget += speed * dt
            step = int(budget + 1e-12)
            budget = max(0.0, budget - step)
            step = min(step, MAX_STEPS_PER_TICK, math.ceil(speed * DWELL) + 1)
            # 每个 tick 都检查负载温度，即使整数预算尚不足一次更新。
            final = self._check_state()
            if step:
                goals = {name: value + max(-step, min(step, target[name] - value))
                         for name, value in goals.items()}
                self._workspace(self.kin.tcp(goals))
                for name, sid in JOINT_IDS.items():
                    self.bus.write(sid, "goal", goals[name], 2)
        deadline = time.monotonic() + SETTLE_TIMEOUT
        final = self._check_state()
        while final != target and time.monotonic() < deadline:
            time.sleep(DWELL)
            final = self._check_state()
        error = float(max(abs(target[name] - final[name]) for name in JOINT_IDS))
        ok = error == 0
        if not hold or not ok:
            self.release()
        LOG.info("左臂关节运动%s", "完成" if ok else "超时，已松力矩")
        return dict(ok=ok, target=target, final=final, error=error,
                    reason="" if ok else "关节跟随超时，已松力矩")

    @_guard
    def move_to_xyz(self, xyz, *, speed=None):
        self._ready()
        xyz = tuple(xyz)
        self._workspace(xyz)
        start = self.tcp()
        count = max(1, math.ceil(math.dist(start, xyz) / self.max_step))
        for index in range(1, count + 1):
            waypoint = tuple(start[i] + (xyz[i] - start[i]) * index / count for i in range(3))
            self._workspace(waypoint)
            raw, error, ok = self.solve_ik(waypoint)
            if not ok:
                self.release()
                return dict(ok=False, target=xyz, final=self.tcp(), error=float(error),
                            reason=f"第 {index}/{count} 段位置 IK 失败，未发送该段关节目标")
            result = self.move_joints(raw, speed=speed)
            if not result["ok"]:
                final = self.tcp()
                return dict(ok=False, target=xyz, final=final, error=math.dist(final, xyz),
                            reason=result["reason"])
        final = self.tcp()
        return dict(ok=True, target=xyz, final=final, error=math.dist(final, xyz), reason="")

    def solve_ik(self, target):
        """目标点 → 6 个关节 raw；失败时 ok=False（调用方不得下发）。

        连续移动时上一次的解会被当作首种子，通常几十毫秒就能收敛。
        """
        self._ready()
        raw = self.read_raw()
        result, error, ok = solve_ik(self.kin, raw, target, warm=self._ik_warm)
        if ok:
            self._ik_warm = dict(result)
        return result, error, ok

    @_guard
    def home(self):
        result = self.move_joints(_home_raw())
        if not result["ok"]:
            raise SafetyError(result["reason"])

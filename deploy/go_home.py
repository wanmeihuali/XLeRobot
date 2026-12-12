"""把机器人移到"初始姿态"（由 calibration/initial_pose.json 换算成百分比行程）。

顺序：解除急停 -> 上力矩 -> 逐个关节下发目标 -> 轮询直到到位。
到位判定：所有关节与目标的差 < TOL_PCT，或超时。
"""
import json
import sys
import time
import urllib.request

sys.path.insert(0, "/home/andrew/robotics/XLeRobot-bringup/dashboard/.pydeps")
from websockets.sync.client import connect  # noqa: E402

ORIGIN = "http://10.0.0.218:8090"
WS = "ws://127.0.0.1:8090/ws"
STATE = "http://127.0.0.1:8090/api/state"

# calibration/initial_pose.json 的原始计数，按当前标定范围换算成百分比。
HOME = {
    "left_arm_shoulder_pan": 49.9,
    "left_arm_shoulder_lift": 50.0,
    "left_arm_elbow_flex": 0.0,
    "left_arm_wrist_flex": 49.9,
    "left_arm_wrist_roll": 50.0,
    "left_arm_gripper": 0.0,
    "right_arm_shoulder_pan": 50.3,
    "right_arm_shoulder_lift": 49.9,
    "right_arm_elbow_flex": 0.0,
    "right_arm_wrist_flex": 54.2,
    "right_arm_wrist_roll": 49.8,
    "right_arm_gripper": 0.0,
    "head_motor_1": 59.9,
    "head_motor_2": 50.0,
}

TOL_PCT = 2.0
TIMEOUT_S = 25.0


def read_state():
    with urllib.request.urlopen(STATE, timeout=5) as f:
        return json.load(f)


def main() -> int:
    st = read_state()
    if not st.get("connected"):
        print("机器人未连接，先点“连接”")
        return 1

    print("移动前：")
    before = {j["name"]: j["pct"] for j in st["joints"]}
    for name in HOME:
        print("  %-26s %5.1f%%" % (name, before.get(name, float("nan"))))

    with connect(WS, additional_headers={"Origin": ORIGIN}, open_timeout=10) as ws:
        ws.recv()  # hello
        if st.get("estop"):
            print("\n急停处于激活状态 -> 解除")
            ws.send(json.dumps({"type": "clear_estop"}))
            time.sleep(0.3)
        if not st.get("torque"):
            print("力矩关闭 -> 上力矩")
            ws.send(json.dumps({"type": "enable"}))
            time.sleep(0.8)
        print("\n下发初始姿态目标 …")
        for name, pct in HOME.items():
            ws.send(json.dumps({"type": "joint", "name": name, "pct": pct}))
            time.sleep(0.02)

        deadline = time.monotonic() + TIMEOUT_S
        while time.monotonic() < deadline:
            time.sleep(0.5)
            st = read_state()
            cur = {j["name"]: j["pct"] for j in st["joints"]}
            worst = max(abs(cur.get(n, 0.0) - p) for n, p in HOME.items())
            if worst < TOL_PCT:
                print("  到位（最大偏差 %.1f%%）" % worst)
                break
        else:
            print("  ⚠ 超时，最大偏差仍为 %.1f%%" % worst)

    st = read_state()
    cur = {j["name"]: j["pct"] for j in st["joints"]}
    print("\n最终位置：")
    ok = True
    for name, target in HOME.items():
        got = cur.get(name, float("nan"))
        flag = "" if abs(got - target) < TOL_PCT else "  <-- 偏离"
        if flag:
            ok = False
        print("  %-26s 目标 %5.1f%%  实际 %5.1f%%%s" % (name, target, got, flag))
    print("\ntorque:", st.get("torque"), "| estop:", st.get("estop"), "| error:", st.get("error"))
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())

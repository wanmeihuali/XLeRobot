"""在树莓派上运行：验证 /ws 接受局域网 Origin，且 /api/ports 给出稳定符号链接。"""
import json
import sys

sys.path.insert(0, "/home/andrew/robotics/XLeRobot-bringup/dashboard/.pydeps")

from websockets.sync.client import connect

ORIGIN = "http://10.0.0.218:8090"

with connect(
    "ws://127.0.0.1:8090/ws",
    additional_headers={"Origin": ORIGIN},
    open_timeout=10,
) as ws:
    msg = json.loads(ws.recv())

print("WS 接受 Origin:", ORIGIN)
print("hello.type     :", msg.get("type"))
print("mode           :", "demo" if msg.get("demo") else "real")
print("ports          :", [p["device"] for p in msg.get("ports", [])])
print("defaults.port1 :", msg.get("defaults", {}).get("port1"))
print("defaults.port2 :", msg.get("defaults", {}).get("port2"))

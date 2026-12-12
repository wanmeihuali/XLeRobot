#!/usr/bin/env bash
# 在树莓派上运行：软件栈完整性检查
P=/home/andrew/miniforge3/envs/xlerobot/bin

echo "=== 关键包 ==="
$P/pip list 2>/dev/null | grep -iE "^torch |^torchvision|^lerobot|^rustypot|^pyserial|^pyzmq|^opencv|^numpy"

echo
echo "=== torch 必须是 +cpu ==="
$P/python -c 'import torch; print("torch", torch.__version__, "| cuda:", torch.version.cuda)'

echo
echo "=== 导入验收 ==="
$P/python -c 'import lerobot; print("lerobot", lerobot.__version__)'
$P/python -c 'from lerobot.motors import SerialMotorsBus; print("SerialMotorsBus OK")'
$P/python -c 'from lerobot_robot_xlerobot import XLerobot, XLerobotConfig; print("plugin OK")'

echo
echo "=== dashboard 依赖 ==="
ls /home/andrew/robotics/XLeRobot-bringup/dashboard/.pydeps | grep -xE "fastapi|uvicorn|websockets"

echo
echo "=== 串口符号链接 ==="
ls -l /dev/xlerobot_* 2>&1

echo
echo "=== 资源 ==="
df -h / | tail -1
free -h | head -2

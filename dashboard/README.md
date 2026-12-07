# XLeRobot bring-up dashboard

一个单进程的真机调试台：三路相机画面、每个关节的当前位置/标定范围、手动点动、底盘控制、急停和日志。比在终端里反复敲脚本更适合“还没完整跑起来”的阶段。

![dashboard](preview.png)

## 为什么不是直接改 `web_control/`

repo 里的 `web_control/` 是给 ManiSkill 仿真 host 用的原型（单路视频、只支持底盘移动、没有手臂控制/录制），而且和真机 `xlerobot_host.py` 的 ZMQ 消息格式对不上。这个 dashboard 直接跑在本机、直接调用已安装的 LeRobot `xlerobot` 插件，不做 ZMQ 中转，所以连接、报错和调试都更直接。

## 功能

- **连接面板**：串口列表、标定文件检查（缺失时明确提示）、Robot ID。
- **三路相机**：`head` / `left` / `right`，MJPEG 推流，显示分辨率/FPS；可改 OpenCV 索引、扫描相机。
- **关节**：按左臂/右臂/头分组；显示原始位置、标定范围、范围百分比、目标位置；滑块 0–100%、±1/±5 点动、全部回中位。
- **底盘**：前后左右/左右转按钮 + 速度倍率 + 键盘 WASD/QE；显示指令速度和编码器反馈。
- **安全**：E-STOP（停底盘 + 保持当前姿态）、解除急停、松力矩/上力矩、0.45 s 底盘命令 watchdog、关节目标限速（每 tick 最多 1% 行程）。
- **调试**：右侧日志（连接/错误/命令），状态栏显示连接、力矩、E-STOP；`/api/state` 可直接 curl。
- **Demo 模式**：没有硬件也能把界面和控制回路跑起来。

## 运行

所有命令用已经装好 LeRobot 的 conda 环境（**不要**用系统的 python）：

```bash
source ~/miniforge3/bin/activate xlerobot    # 或 conda activate xlerobot
cd /Users/andrewp/Documents/Projects/robotics_learning/XLeRobot-bringup

# 1) 先看界面（无硬件）
python dashboard/server.py --demo
# 浏览器打开 http://127.0.0.1:8090

# 2) 接真机（两块板 + 三路相机）
python dashboard/server.py \
  --port1 /dev/cu.usbmodemAAA --port2 /dev/cu.usbmodemBBB \
  --auto-connect
# 相机索引默认 head=2,left=0,right=1（2026-11-30 实测：C920=2，两路腕部=0/1）；
# 重插/重启后索引可能变，用页面上的“扫描相机”和 HEAD/LEFT/RIGHT 输入框校正。
```

macOS 上也可以直接用 Finder 双击：

- `dashboard/start_demo.command`：demo 模式（不需要硬件），自动打开浏览器；
- `dashboard/start.command`：真机模式，启动后自动打开浏览器，在页面里选串口连接。

也可以不加 `--auto-connect`，在网页“连接”面板里选串口再点连接。想让同一局域网的手机/平板访问：

```bash
python dashboard/server.py --host 0.0.0.0 --demo
```

依赖说明：`fastapi`、`uvicorn`、`websockets` 装在 `dashboard/.pydeps/`，启动时由 `server.py` 加进 `sys.path`，不会污染 conda 环境；`backend.py` 只使用环境里已有的 `numpy/opencv/lerobot`。换机器/重新 clone 后需要重装一次：

```bash
~/miniforge3/envs/xlerobot/bin/pip install --no-cache-dir \
  --target dashboard/.pydeps fastapi uvicorn websockets
```

## 真机第一次跑之前

1. 确认 LeRobot 插件在 conda 环境里可用：
   ```bash
   python -c "from lerobot_robot_xlerobot import XLerobot, XLerobotConfig; print('ok')"
   ```
   （`vendor/XLeRobot` 已切到 `fix/lerobot-0.7-compat` 分支，匹配 LeRobot 0.7.1。）
2. **标定文件必须存在**。dashboard 按这个顺序找：

   ```
   <repo>/calibration/lerobot/<robot_id>.json          ← 源文件（在 git 里，优先）
   ~/.cache/huggingface/lerobot/calibration/robots/xlerobot/<robot_id>.json  ← LeRobot 默认位置（可重建）
   ```

   `tools/auto_calibrate.py` 现在每次成功校准后都会**自动导出**到 repo 路径，并复制一份到 cache，所以不再需要手动 `--export-lerobot`。A/B 两块板各跑一遍会合并进同一个文件。

   如果 cache 被清空了，不需要重新校准，直接：
   ```bash
   python tools/auto_calibrate.py --install-cache-only --robot-id my_xlerobot
   ```

   用官方 `lerobot-calibrate` 的话它只写 cache；建议把该文件复制到 `calibration/lerobot/`，或让 dashboard 直接用 cache（页面会显示来源是 `cache`）。
3. 两路串口别插反：A 板 8 个舵机（左臂+头），B 板 9 个（右臂+轮）；报 `need 8/9 motors` 就是反了。
4. 三路相机索引以 `lerobot-find-cameras opencv` 为准；macOS 上索引重启可能会变，必要时用“扫描相机”再确认。
   USB 带宽不够时把三路降到 640x480@15–20，或换到不同的 USB 控制器/带供电 hub。

## 安全边界

- 这是**调试工具**，不是安全级控制器。急停按钮能停底盘、保持手臂，但网络/进程异常时不要依赖它取代物理断电。
- “松力矩”后手臂会因重力下垂，先支撑好。
- 关节目标有限速，但没有实现碰撞检测；第一次动某条臂时先把行程内清空、人站在 12 V 电源旁边。
- 三路相机是多线程独立读取的，不是硬件同步；做 VLA 数据采集时相机/分辨率/命名必须和训练配置一致。

## 文件结构

```
dashboard/
  server.py          FastAPI + WebSocket + MJPEG，控制循环
  backend.py         RealBackend / DemoBackend / CameraManager
  static/index.html  单页前端（无构建步骤）
  preview.png        截图
  .pydeps/           本地依赖（gitignore）
```

## 后续（还没做）

- 录制按钮：直接写 `LeRobotDataset`（三路相机 + 关节动作），替代终端 `lerobot-record`。
- 策略/VLM 入口：接 LeRobot 0.7 的 `RolloutController`，在页面里放 `/autosteer`、`/vqa` 聊天框。
- 关节/相机标定引导页（把 `auto_calibrate.py` 的流程搬进 UI）。

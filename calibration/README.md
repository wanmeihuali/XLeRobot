# 舵机标定与换机说明

这份目录是给"换一台电脑继续跑"准备的。**零偏存在舵机的 EEPROM 里，跟着硬件走**；这里保存的是
关节↔ID 的对应、每台的零偏和实测行程，方便在新机器上核对或重标。

## 硬件拓扑（三轮全向版，17 个舵机 / 2 块板）

| 板 | 总线 | 挂载 | ID |
|---|---|---|---|
| A | bus1 | 左臂 + 头部 | 臂 1–6，头 **7**(pan) **8**(tilt) |
| B | bus2 | 右臂 + 底盘 | 臂 1–6，轮 **7**(左) **8**(后) **9**(右) |

两条臂**都**用 ID 1–6，靠两块板各自的总线隔离，物理上不会冲突。
轮子是 **VELOCITY** 模式，手臂是位置模式。

依据：`software/src/robots/xlerobot/xlerobot.py` 的 `bus1` / `bus2` 定义。

## 怎么认哪块板是 A 哪块是 B

仓库没有 udev 规则，靠**舵机数量**兜底：

- A 板（左臂+头）= **8** 个舵机
- B 板（右臂+轮）= **9** 个舵机

接错时报错形如 `need 9 motors, but 8 detected`，把两个端口互换即可。
macOS 上是 `/dev/cu.usbmodem*`，Linux 上是 `/dev/ttyACM*`。

## 臂 1（A 板）标定结果

| ID | 关节 | 零偏 | 行程（原始坐标） | 跨度 |
|---|---|---|---|---|
| 1 | 底座回转 | −1100 | 0 – 2680 | 236° |
| 2 | 肩部抬升 | −1466 | 30 – 2430 | 211° |
| 3 | 肘部 | −864 | 0 – 2221 | 195° |
| 4 | 腕部俯仰 | −1372 | 45 – 2380 | 205° |
| 5 | 腕部回转 | 651 | 60 – 3800（硬端 29 / 3839） | 335° |
| 6 | 夹爪 | −327 | 25（闭合）– 1486（全开） | 128° |

全部经**主动运动**实测，不是手册值。

## 必须知道的四个坑

1. **写 ID / 零偏前先解锁 `Lock(0x37)=0`**，写完恢复 1。否则掉电回滚（踩过）。
2. **1 字节读取经常没回包**，一律读 2 字节取低位。
3. **零偏绝对值别超过约 1800**。1 号用 −1825 时位置环失效、持续单向外冲，退回后立即恢复。
4. **位置环是线性比较，不认绕零**。寄存器只有 0–4095，目标跨 0 会走长路。所以每个关节都要用
   零偏把行程挪到中间，让低端落在 0 附近。

## 用法

```bash
export PYTHONPATH=$PWD/.pydeps:$PWD/tools
python3 tools/xl.py ports                    # 列出串口
python3 tools/xl.py scan  --port P           # 扫 ID + 读数
python3 tools/xl.py info  --port P --id 6    # 看单台寄存器
python3 tools/xl.py id    --port P --id 1 --new 6
python3 tools/xl.py homing --port P --id 1 --value -1100
python3 tools/xl.py goto  --port P --id 1 --target 1200
python3 tools/xl.py release --port P --ids 1-6
```

## 自动标定（推荐）

`tools/auto_calibrate.py` 会自己扫两端硬限位、算零偏、写 EEPROM 并回读验证。人只需要站在
12 V 电源旁边，并保证腕部/头部相机的线束在扫掠范围外。

```bash
# 先看计划（不开串口、不动）
PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py --board A --dry-run

# 全量标定（一次只跑一块板；两块板同时动会跳 C300 保护）
PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py \
  --port /dev/cu.usbmodemXXXX --board A --start-pose --update-json

# 快速体检：不撞硬限位、不写 EEPROM
PYTHONPATH=$PWD/tools .venv/bin/python tools/auto_calibrate.py \
  --port /dev/cu.usbmodemXXXX --board A --verify-only
```

速度模型（默认值）：

| 阶段 | 参数 | 速率 |
|---|---|---|
| 快速行进 | `--fast-step 10 --fast-dwell 0.02` | 500 counts/s |
| 慢速逼近（唯一允许撞限位的一段） | `--step 4 --dwell 0.03` | 133 counts/s |
| 提前切慢速 | `--slow-zone 200` | 距参考端点 200 counts |

预期时间（默认参数、不含串口开销）：A 板 8 关节约 4 分钟，B 板 6 关节约 3 分钟；实际跑一次
通常 10–15 分钟（旧版默认参数单板就要 15–25 分钟）。`--verify-only` 全机约 2–4 分钟。

安全与精度行为：

- 只有**慢速段**会撞机械限位；快速段一旦遇到负载/跟踪异常就先停、退 80 counts，再用慢速重测那端。
- 跨度检查：首次对人工参考用 5 % 容差，之后对上次自动标定用 2 % 容差；超差直接 abort，不写 offset。
- 零偏漂移超过 60 counts（5.3°）会打 WARNING —— 重新装过舵盘/夹爪后属正常，但会提醒核对螺丝。
- `--torque-limit 700` 在标定某个关节时临时把它的输出限到 70 %，结束恢复（SRAM，掉电自动清零）。
- 首次务必先 `--joints 6`（夹爪）单关节试跑；脚本目前只在 `--self-test` 的仿真里验证过。

## 换机后第一次要做的三件事

1. `scan` 两块板，确认 ID 齐全（A 板 8 台 / B 板 9 台）
2. `info` 抽查几台的 `homing`，与上面表格对得上
3. 手动把每轴推到一个中间位姿，用 `goto` 小幅试动，确认方向与跟随后再放开行程

## 尚未完成

- 臂 1 的**掉电复验**（确认六个零偏掉电保持）
- 臂 2 全部、头部 7/8、底盘 7/8/9 的 ID 与标定

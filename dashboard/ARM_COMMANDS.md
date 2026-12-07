# 手部自然语言指令 — v0/v1 契约（共同规格）

状态：v0（前端解析 + 预览）、v1（后端执行）并行开发。
所有实现必须以本文件为准；改动协议先改本文件。

## 0. 范围

- **v0**：监控页加一个"指令台"。把固定中文指令解析成结构化命令，显示解析预览；
  后端未提供 `arm.*` 时"执行"按钮禁用（只解析、不下发）。
- **v1**：后端实现 `arm.move / arm.gripper / arm.roll / arm.stop / arm.reset`，
  含 FK/IK、限速、限位夹紧、结果回报；demo 模式可完整跑通。
- **非目标**：自由文本/LLM、多步组合、轨迹录制、主从/VR。

## 1. 固定指令集（v0 解析语法）

数字支持阿拉伯数字与中文数字（一/二/两/三/五/十/十五/二十/二十五/三十…），支持小数（2.5）。
单位可省略：移动默认厘米，夹爪默认毫米，旋转默认度。全角/半角、空格可有可无。

| 用户说法（同义词） | 语义 | 归一化 |
|---|---|---|
| 向前/前移/前进/往前走 N 厘米 | 沿底座 +x | `move x +Ncm` |
| 向后/后移/后退/往后退 N 厘米 | 沿底座 −x | `move x −Ncm` |
| 向左/左移/往左 N 厘米 | 沿底座 +y | `move y +Ncm` |
| 向右/右移/往右 N 厘米 | 沿底座 −y | `move y −Ncm` |
| 向上/上移/升高/抬升 N 厘米 | 沿底座 +z | `move z +Ncm` |
| 向下/下移/降低/下降 N 厘米 | 沿底座 −z | `move z −Ncm` |
| 张爪/张开/打开到/开口 N 毫米 | 夹爪开口宽度 = N mm | `gripper Nmm` |
| 合爪/闭合/合上/夹紧到 N 毫米 | 开口宽度 = N mm（窄） | `gripper Nmm` |
| 顺时针转 N 度 / 顺时针旋转 N 度 | 绕前臂轴，顺时针 | `roll +N°` |
| 逆时针转 N 度 / 逆时针旋转 N 度 | 绕前臂轴，逆时针 | `roll −N°` |
| 停 / 停止 / 停住 / 别动 | 立即停 | `stop` |
| 复位 / 归位 / 回中位 | 回到 home 位姿（约 70% 臂展，±5cm 各向可达） | `reset` |

范围校验（越界给中文错误，不静默夹紧）：
- 移动：0.5–10 cm
- 夹爪：0–`GRIPPER_MAX_MM`（默认 70，见 §6）
- 旋转：1–90°

## 2. 规范化命令 JSON（前端产物，也是单测输入）

```json
{"op":"move","frame":"base","delta":{"x":0.05,"y":0,"z":0},"text":"向前 5 厘米"}
{"op":"gripper","width_mm":40,"text":"张爪到 40 毫米"}
{"op":"roll","delta_deg":15,"text":"顺时针转 15 度"}
{"op":"stop","text":"停"}
{"op":"reset","text":"复位"}
```

`delta` 单位 **米**。`text` 保留原始说法，便于日志/回放。

## 3. 坐标系与符号（必须一致）

- 底座系：**+x = 机器人正前方（底盘前进方向），+y = 机器人左侧，+z = 向上**。
- 旋转：绕前臂轴（wrist_roll）。**正角度 = 从机器人后方看向爪子时的顺时针**。
  后端用一个常量 `ROLL_SIGN` 把该约定映射到关节方向，并在代码注释里说明。
- 坐标原点：机器人底座中心地面（后端实现时以 URDF/标定的实际基座位置为准，只需保证
  对外是"相对当前末端位置的增量"）。

## 4. WebSocket 传输（v1）

客户端 → 服务端（每条带 `id`，字符串，客户端生成）：

```json
{"type":"arm.move","id":"c1","frame":"base","delta":{"x":0.05,"y":0,"z":0}}
{"type":"arm.gripper","id":"c2","width_mm":40}
{"type":"arm.roll","id":"c3","delta_deg":15}
{"type":"arm.stop","id":"c4"}
{"type":"arm.reset","id":"c5"}
```

服务端 → 客户端：

```json
{"type":"arm.result","id":"c1","ok":true,"applied":{"x":0.032,"y":0,"z":0},
 "message":"实际移动 +3.2cm（目标 +5.0cm，已到工作空间边界）","arm":{"ee":{...},"gripper_mm":40,"roll_deg":0}}
{"type":"arm.result","id":"c1","ok":false,"message":"目标点不可达：超出臂展 2.1cm"}
```

`arm.result` 在**动作开始时**返回，`applied` 是按 IK/夹紧后的计划位移（不是伺服实测）；
实际位置以随后的 `state.arm.ee` 为准（端到端测试断言两者一致）。前端在 `state.arm.busy`
为 true 期间禁用普通指令，只允许 `arm.stop`。

v1 只接**左臂**（`left_arm_*`）；右臂在协议里没有 `arm` 字段前不会动。

并在现有 `state` 广播中追加（连接后）：

```json
"arm": {"ee":{"x":0.21,"y":-0.03,"z":0.28},"gripper_mm":40,"roll_deg":-12.5,
        "busy":false,"frame":"base","gripper_max_mm":70}
```

前端据 `state.arm` 是否存在决定"执行"按钮可用性；不存在则只做 v0 预览。

## 5. 安全与运动规则（v1）

- 单条最大 10 cm；末端线速度 ≤ 3 cm/s，带加减速（复用后端现有 ramp/控制环）。
- 同一时间只允许一条 arm 动作；新动作在 busy 时返回 `ok:false, "手臂正在执行…"`。
- `arm.reset` 回的是 **home 位姿**（底座系 `(0.29, 0.195, 0.55)`，距肩约 70% 臂展），
  不是"每个关节 50%"——后者接近满伸，回中后连 5cm 都走不动。
- 运动结束后允许 0.5% 行程的跟随误差，并在 profile 结束后最多 3s 内结束 busy
  （避免真机静态误差把命令挂到 20s 看门狗）。
- IK 不可达 → 投影到工作空间边界，执行可达到的部分，并回报 `applied` 与实际差值。
- 负载/温度超限、E-STOP、松力矩 → 立即中止，返回 `ok:false`。
- 看门狗：单条动作 > 20 s 强制停止并报错。
- `arm.stop` 总是立即生效（即使 busy），并清空目标。

## 6. 夹爪宽度映射

夹爪是位置舵机，标定里只有 raw 行程。v1 用线性映射：
`width_mm = GRIPPER_MAX_MM * pct`，`GRIPPER_MAX_MM` 默认 70，可在后端常量/环境变量覆盖。
实际最大开口需上机实测后改常量；`state.arm.gripper_max_mm` 会广播给前端显示。

## 7. UI（v0）

- 顶栏监控操作区新增「指令」按钮（自注入，不改 index.html 结构）。
- 点开：底部抽屉式指令台（覆盖在内容上，不改变一屏布局、不引起滚动）。
- 内容：输入框、解析预览（op + 归一化值）、执行/取消、历史（最近 20 条）、常用指令 chips
  （向前 5 厘米 / 向后 5 厘米 / 向上 5 厘米 / 向下 5 厘米 / 张爪 60 毫米 / 合爪 20 毫米 /
  顺时针 15 度 / 逆时针 15 度 / 停止）、清空。
- 解析失败：中文错误提示（"没听懂：…… 试试「向前 5 厘米」"）。
- 未连接/无 `arm` 能力：执行按钮禁用，提示"当前只解析预览（后端未提供 arm 指令）"。
- 指令台必须在 `?mock=1`、`?tab=monitor`、真实模式下都能用；切到标定页自动关闭。
- 自测钩子：`window.__ARM_PARSE__(text) -> {ok, cmd|error}`，供无头测试调用。

## 8. 文件归属（避免并行冲突）

- **前端 worker**：新建 `dashboard/static/arm_console.js`（含自注入样式）；
  `index.html` **只允许加一行** `<script defer src="/static/arm_console.js?v=...">`；
  其他 index.html / calibration.* / robot3d.* 一律不改。
- **后端 worker**：`dashboard/backend.py`、`dashboard/server.py`、
  新建 `dashboard/arm_kinematics.py`、`dashboard/tests/test_arm.py`；
  不改 `static/` 下任何文件。
- 规格文件（本文件）由 lead 维护。

## 9. 验收

前端：
- 12 条指令逐条解析正确；中文数字/全角/省略单位各至少 1 条；非法输入有中文错误。
- 无 JS 报错；`?mock=1` 下可开合指令台；按钮在标定页隐藏。
- 截图：`qa/redesign/arm-console-open.png`。

后端：
- `pytest dashboard/tests/test_arm.py` 通过（解析边界、IK 可解/不可解、夹紧、busy、超时）。
- `--demo` 服务器上：`arm.move` 返回实际位移，`state.arm` 有 ee；`arm.stop` 立即生效。
- 既有前端黑盒测试（qa/cdp_frontend.py）不回归。

## 10. 已知外部变更

标定页正被另一会话改写为 v2（`calibration.js` 头部 "Calibration v2"，7 步向导已移除）。
两个 worker 都**不要**碰标定相关文件；共享测试若因 v2 失败，如实报告、不要修改标定代码。

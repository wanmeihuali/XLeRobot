# Calibration Tab + 3D 可视化 · 实施计划（多 agent 契约）

> 本文件是分工与接口契约。实现 agent 必须遵守：只改自己 scope 内的文件，接口不一致时先按本文档实现，再在报告里指出。

## 目标

在 `dashboard/` 里新增 **Calibration** tab：

- 单板标定（A 板 8 舵机 / B 板 9 舵机，可只连一块）
- 17 个电机一览表（ID / 关节 / 当前位置 / 零偏 / 行程 / 模式 / 状态）
- 逐关节 7 步向导：读状态 → 上力矩+置中 → 记录零点 → 测下限 → 测上限 → 写限位 → 验证
- **3D 姿态**：three.js 加载 URDF + STL，实时关节角、选中关节高亮、活动范围弧
- 导出 `calibration/lerobot/my_xlerobot.json` + LeRobot cache
- 无硬件时用 **sim 模式**（合成 17 个电机数据）保证 UI 可开发/可测试

参考视觉：`dashboard/mockups/calibration-tab.html`、`calibration-wizard.html`、`calibration-flow.html`。

## 文件所有权（写 scope，互不重叠）

| 角色 | 文件 |
|---|---|
| **backend-dev** | `dashboard/calibration.py`（新建）、`dashboard/server.py`（加 WS 命令 + `/static` 挂载 + `--cal-sim` 参数）、`dashboard/tests/test_calibration.py`（新建） |
| **3d-dev** | `dashboard/static/robot3d.js`（新建）、`dashboard/static/robot3d/`（复制 URDF+meshes）、`dashboard/static/vendor/three.min.js`（下载）、`dashboard/static/robot3d-demo.html`（新建，独立自测页） |
| **ui-dev** | `dashboard/static/index.html`（加 tab 与视图容器）、`dashboard/static/calibration.js`（新建）、`dashboard/static/calibration.css`（新建） |
| **qa-dev** | `dashboard/qa/`（测试脚本、截图输出）、只读其他文件 |
| **review-dev** | 只读 + 报告（`dashboard/qa/review-report.md`） |
| Lead | 集成、契约、最终验收、修跨模块问题 |

## 1. 后端契约（backend-dev 实现）

### 1.1 板定义（与 `tools/auto_calibrate.py` 一致）

- A 板：8 个位置舵机，IDs 1–8；名称：`left_arm_shoulder_pan, left_arm_shoulder_lift, left_arm_elbow_flex, left_arm_wrist_flex, left_arm_wrist_roll, left_arm_gripper, head_motor_1, head_motor_2`
- B 板：9 个；IDs 1–6 位置舵机 `right_arm_*`（同上 6 个关节），IDs 7–9 速度模式轮子 `base_left_wheel, base_back_wheel, base_right_wheel`

复用 `tools/xlbus.py`（`sys.path` 加入 `<repo>/tools`）。寄存器知识参考 `tools/auto_calibrate.py`：
- 位置 56、目标 42、homing 31（sign-magnitude 11-bit）、min 9 / max 11、torque 40、mode 33、lock 55(0x37)、load 60、temp 63
- 写 EEPROM：Lock=0 → 写入 → Lock=1 → 回读比对

### 1.2 WebSocket 命令（加在现有 `/ws` 的 `handle()` 里，type 前缀 `cal.`）

客户端 → 服务端：

```
{type:"cal.connect", port:"/dev/cu.usbmodem..."}      // 只开一块板；识别 8/9 判断 A/B
{type:"cal.disconnect"}
{type:"cal.get_state"}
{type:"cal.torque", ids:[6], on:true}                  // 单/多关节力矩
{type:"cal.jog", id:6, delta:-10}                      // 每次 ±1..±50 counts，慢速 ramp 后停
{type:"cal.goto", id:6, target:1200}                   // 慢速移动到 raw
{type:"cal.set_homing", id:6, raw:-327, confirm:true}   // 写 Homing_Offset + 回读
{type:"cal.record_limit", id:6, which:"min"|"max"}      // 把当前 pos 记入草稿
{type:"cal.write_limits", id:6, min:0, max:2680, confirm:true, allow_wrap:true}
                                                       // min>max 视为跨寄存器 0/4095；必须显式 allow_wrap，服务端会自动重定 homing
{type:"cal.set_mode", id:6, mode:0|1, confirm:true}   // 写 EEPROM，需 confirm；执行前自动松力矩并回读
{type:"cal.abort"}                                      // 中止进行中的 jog/goto/verify ramp 并松当前板力矩
{type:"cal.verify", id:6}                              // 小范围往返检查跟随误差
{type:"cal.export", confirm:true}                      // 合并写 lerobot JSON + cache；不接受 path 覆盖
                                                       // sim 固定写 my_xlerobot.sim.json
{type:"cal.reset_joint", id:6}
{type:"cal.auto_sweep", ids:[...], confirm:true}       // 可选：慢速自动扫掠（Phase 3，可先 stub）
```

服务端 → 客户端：

```
{type:"cal.state", connected, board:"A"|"B"|null, port, motors:[MotorState...], safety:{...}}
{type:"cal.motors", ...}          // 连接后 2Hz 推送（用于 UI 实时刷新）
{type:"cal.result", ok:bool, action:"...", message:"...", id?:n}
{type:"cal.error", message:"..."}
```

MotorState：

```
{ name, board:"A"|"B", id, kind:"position"|"velocity",
  pos, goal, homing, range:[lo,hi], limit:[min,max], torque, mode, load, temp,
  status:"unknown"|"calibrated"|"draft"|"error", step:0..7 }
```

### 1.3 状态持久化

- `dashboard/calibration_state.json`：每个关节 `{step, homing_draft, range_draft, status, updated_at}`；启动时加载。
- 导出：合并到 `<repo>/calibration/lerobot/my_xlerobot.json`，格式与现有文件一致（17 项，wheels homing 0 / range 0..4095），并尝试 copy 到 `~/.cache/huggingface/lerobot/calibration/robots/xlerobot/`（失败只 log，不报错）。

### 1.4 sim 模式

`server.py` 增加 `--cal-sim`；或 `--demo` 时自动启用。sim 下：
- 合成 A 板 8 个电机（数值来自 `calibration/lerobot/my_xlerobot.json`，pos 取 range 中点，torque=0）
- 所有命令只更新内存状态并返回 `cal.result ok:true`（set_homing/write_limits 更新内存与草稿）
- `cal.export` 允许写 JSON（不要覆盖真实文件时提示 `sim`）

### 1.5 安全补充（实现已落地）

- `/ws` 校验 Origin：仅允许 127.0.0.1 / localhost / ::1 / 空 Origin，其余 403（防任意网页发运动/EEPROM 命令）。
- 任意 E-STOP（`estop`）会同时触发 `cal.abort`；标定 ramp 在 ~1 tick 内停止并松当前板力矩，恢复运动需重新上力矩。
- `cal.set_mode` 必须 `confirm:true` 且先松力矩；`cal.export` 不接受 `path`。
- ramp 进行中跳过 2Hz 整板轮询，避免真机总线争用。

### 1.6 静态文件

`server.py` 加：`app.mount("/static", StaticFiles(directory=HERE/"static"), name="static")`，保持 `/` 仍返回 `index.html`。注意不要影响现有 `/camera/*`、`/api/*`。

### 1.6 安全

- 写 EEPROM 类操作必须 `confirm:true` 才执行；
- jog：单次 |delta|≤50 counts，ramp 分步执行（step≤10、dwell≈0.03s），执行前检查 load<400、temp<50，超限中止并返回 error；
- 每次写 homing/limits 后回读，不一致返回 `ok:false`；
- 任何异常不得让 server 崩溃（catch 后 `cal.error`）。

## 2. 3D 渲染契约（3d-dev 实现）

### 2.1 资产

- 复制 `simulation/xlerobot/xlerobot.urdf` 与 `simulation/xlerobot/meshes/` → `dashboard/static/robot3d/`（保留 `meshes/xlerobot/assets/...` 相对路径）
- 下载 three.js UMD：`https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.min.js` → `dashboard/static/vendor/three.min.js`（离线可用；校验文件非空）

### 2.2 模块 API（`window.Robot3D`）

```js
const viewer = new Robot3D({ container: el, baseUrl: "/static/robot3d" });
await viewer.init();                 // 拉 URDF + 全部 STL，搭 hierarchy
viewer.setJoints({ left_arm_elbow_flex: 1533, ... });  // 输入 LeRobot raw 值
viewer.selectJoint("left_arm_elbow_flex");             // 高亮 + 画范围弧
viewer.onSelect(cb)                  // 点击模型里的关节/连杆时回调 name
viewer.resize();
```

要求：

- URDF joint ↔ LeRobot 名称映射：
  - 左臂：Rotation_L→shoulder_pan, Pitch_L→shoulder_lift, Elbow_L→elbow_flex, Wrist_Pitch_L→wrist_flex, Wrist_Roll_L→wrist_roll, Jaw_L→gripper
  - 右臂：同名 `_R` / `_2` 后缀对应 `right_arm_*`
  - 头部：head_pan_joint→head_motor_1, head_tilt_joint→head_motor_2
  - 轮子：left_wheel_joint / right_wheel_joint（仅装饰）
- raw→angle 映射（端点匹配法）：对每个关节，用 `calibration/lerobot/my_xlerobot.json` 的 `range_min/max` 与 URDF `limit lower/upper`：
  `angle = urdf_mid + (raw - cal_mid) * urdf_span / cal_span`
  （cal_mid=(range_min+range_max)/2，urdf_mid=(lower+upper)/2）
  校准文件路径通过 `viewer.init({calibration})` 传入（ui-dev 从 `cal.state` 里拿 motors 的 range 传进去；3D 模块内置一份 fallback 表用于 demo 页）。
- 选中高亮：连杆材质高亮 + 颜色强调；范围弧用虚线弧放在该关节轴上。
- 点击拾取：raycaster 拾取链接 → 找到最近的可动父关节 → `onSelect`。
- 性能：drag 旋转用 OrbitControls 自写或手指/鼠标轨道（不依赖 addons；可写一个简化 orbit）。
- `robot3d-demo.html`：独立页面，自动加载模型，带滑条可调每个关节，用于独立验证/截图。

## 3. 标定 Tab UI（ui-dev 实现）

- `index.html`：顶部加 tab：`监控`（现有内容） / `标定 Calibration`；切换用 CSS class 控制，URL `?tab=calibration` 可直接打开标定页；`?joint=left_arm_elbow_flex` 可预选关节（供 QA 截图）。
- 新文件 `calibration.js`：负责 WS `cal.*` 协议、表格渲染、单关节面板、7 步向导、日志、3D 联动（调 `viewer.setJoints/selectJoint`）。
- 布局参照 `dashboard/mockups/calibration-tab.html` / `calibration-wizard.html`；颜色/字体复用 `index.html` 的 CSS 变量。
- 交互：点击表格行/3D 模型 → 选中关节（两边同步）；jog/记录/写限位等按钮发 WS 命令并根据 `cal.result` 显示成功/失败；危险操作（写 EEPROM/export）弹确认。
- 无硬件（sim）时也要完整可用，顶部显示 `SIM` 提示。

## 4. 质量验证（qa-dev）

1. 单元测试：`dashboard/tests/test_calibration.py`（backend-dev 写），QA 运行并检查。
2. 起 sim 服务：`python dashboard/server.py --port 8092 --cal-sim`；截图：
   - `http://127.0.0.1:8092/?tab=calibration`（总览）
   - `...?tab=calibration&joint=left_arm_elbow_flex`（选中态）
3. 检查：无 JS console error（chrome headless dump 或 CDP）、17 行电机表、3D canvas 非空白（像素方差/截图目视）、点击行后右侧面板变化、mockup 与实现布局一致。
4. 输出到 `dashboard/qa/`：截图 PNG + `qa-report.md`（通过/失败项、复现命令）。

## 5. 验收标准（Lead）

- `--cal-sim` 下：标定 tab 可用、3D 渲染手臂/头部、表格 17 项、7 步向导可走通、导出 JSON 正确；
- 真机插上时：至少 A 板能连接、读状态、jog、写 homing/limins 回读一致（后续人工验证）；
- 不破坏现有监控页（相机/底盘/关节）；
- QA + review 报告无高优先级问题。

## 6. 3D 模型与实车一致性（2026-12-03 核对）

对照官方 README 实拍、装配页和 `simulation/mujoco/xlerobot.xml`：

- 手臂安装点：URDF 原为 `fixed_Base` y=±0.11 m，MuJoCo 的 `Rotation_Pitch` / `Rotation_Pitch_R` 为 y=±0.15 m，实拍也明显更宽；
  已将两份 URDF 的 `fixed_Base` / `fixed_Base_2` 改为 **y=±0.15 m**，与实车/MuJoCo 对齐。
- 仍非“照片级一致”的原因：viewer 使用的是 MuJoCo **简化视觉网格**——顶部是实心柱，实拍是镂空 top base + 中间人脸/摄像头；无电池、无黑色外壳贴图。
  如需外观完全一致，下一步从 `hardware/XLeRobot_0_3_0.3mf` 提取打印件网格替换 `dashboard/static/robot3d/meshes/`。
- 标定页 3D 姿态来自 `calibration/initial_pose.json`（中位、手臂近竖直），官方宣传图是工作/展示姿态；连上真机后 3D 跟随实际关节值。

## 7. Phase 1：0.3.0 打印件（2026-12-03）

- 从 `hardware/XLeRobot_0_3_0.3mf` 提取了两个黑色手臂底座杯（3MF object 51/54，120×128×83 mm），
  加入 viewer URDF 的 `arm_cup_L/R` 固定 link，位置 x=-0.09、y=±0.15、z=0.4365（杯底 0.395）。
- 手臂基座抬高到杯顶 z=0.4615，手臂从杯口伸出；原先 URDF 的手臂基座在 0.395，会被杯子包住/穿插。
- 离线板（B 未连接）的 3D 姿态改用 `initial_pose` 原始值，不再用行程中点，避免“一只手臂折下来”。
- 去掉选中关节的 x-ray ghost（姿态更新后会留下残影），仅保留高亮。
- 仍待 Phase 2：lattice 顶部塔、带眼睛的头部、电池/外壳、实车黑色材质；这些在 MuJoCo 简化网格里没有。

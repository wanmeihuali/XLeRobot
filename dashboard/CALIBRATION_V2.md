# 标定 Tab v2 · 协议与界面契约

> 本文是后端（`calibration.py`）与前端（`static/calibration.js` + `index.html` + `calibration.css`）
> 之间的唯一契约。两边并行开发，接口以本文为准；发现不一致先按本文实现，再在报告里指出。

## 0. 一句话

每个关节 = **选中 → 松开整条臂开始记录 → 掰到一端按一下 → 掰到另一端按一下 → 看预览 → 写入并验证 → 重放**。
桌面上的按钮从 25 个降到 9 个；单关节交互从十几次点击 + 几千次点动，降到 **4 次点击 + 一次手推**。

非目标（本次不做）：3D 模型外观、相机、遥操作、数据集录制。

---

## 1. 屏幕布局

三列，保持现有骨架，只换内容：

```
┌ 左列 rail (300px) ──────┐┌ 中列 stage (flex) ─────────┐┌ 右列 action (380px) ────┐
│ 连接面板                ││ 3D 姿态（保留，不改）      ││ 关节操作卡（全新）      │
│  端口 + [连接]/[断开]   ││                            ││  见 §3                 │
│  板子/舵机数/电压一行   ││                            ││                        │
│                         ││                            ││                        │
│ 关节表 17 行            ││                            ││                        │
│  名称 · 状态 chip       ││                            ││                        │
│  进度 12/14             │└────────────────────────────┘└────────────────────────┘
└─────────────────────────┘
```

顶栏（页头，全局）：

```
标定 Calibration        [A 板 · 已连 · 8 舵机]   [导出 JSON] [全部重放] [我动过机械] [急停]
```

- `导出 JSON`：**14 个位置关节**都 `已写入` 才可点（轮子固定 homing=0 / 0..4095，永不参与）；否则 disabled + tooltip 说明缺哪些。
- `全部重放`：对当前已连接板子上所有已标定关节依次跑 `cal.replay`（串行，有进度）。
- `我动过机械`：二次确认后发 `cal.mark_mechanical`，所有关节 chip 变琥珀色。
- `急停`：沿用现有 `cal.abort` + 整体 E-STOP。

---

## 2. 关节表（左列）

17 行，按 A 板 8 / B 板 9 分组，不连接的板子整组降透明度但仍可见。

每行：`关节中文名` + `状态 chip` + 右侧 `raw 读数`（仅在线时）。

状态 chip 的判定优先级（**从高到低**，命中即停）：

| 优先级 | 条件 | 文案 | 颜色 |
|---|---|---|---|
| 1 | `motor.drift.homing != 0` | `有漂移` | 红 |
| 2 | `motor.stale_reason` 非空 | `可能失效` | 琥珀 |
| 3 | 本次会话已验证（`motor.verified_session == true`） | `本次已验` | 绿 |
| 4 | `motor.status == "draft"` 或 `motor.measure` 非空 | `待写入` | 描边 |
| 5 | `motor.status == "calibrated"` 且有 `written_at`（本机写过） | `已写入` | 蓝 |
| 5b | `motor.status == "calibrated"` 但无 `written_at`（只有 JSON 记录） | `有记录` | 蓝 |
| 6 | 其它 | `无记录` | 灰 |

> 关键：**只有第 3 档是绿色**。历史 `verified_at` 只作为副标题 `上次 12-01` 显示，不给绿色。

进度条：`已写入 + 本次已验` 的关节数 / 14（轮子不参与）。

---

## 3. 右侧「关节操作卡」——六种状态

卡片始终显示：`关节中文名 · 板 · ID`、大号 `raw` 读数、`负载 / 温度 / 力矩` 一行小字、
行程条（`range[0]..range[1]` 上标出当前 pos）。下面是状态相关的按钮区。

### 3.1 `empty`（未选中）

```
从左侧选一个关节
选中后：松力矩 → 掰两端 → 各按一次 → 看预览 → 写入
```

### 3.2 `idle`（已选中，可开始）

```
[ 松力矩并开始记录 ]        ← 主按钮，danger 描边
先托住或放稳这条手臂；整条臂（6 个关节）会一起松开，可以边推边换姿态
```

若该关节已有记录，额外显示：
- 当前值：`行程 0..2221 · 零偏 −864`
- 副按钮 `[ 重新标定 ]`（等同「松力矩并开始记录」，但会二次确认覆盖）
- 若 `verified_session`：主按钮降级为 `[ 重新标定 ]`，并显示 `[ 重放行程 ]`

> **为什么松整条臂，而不是只松这一个关节。** 只松一个关节时，其余关节把手臂
> 钉在原地；腕部/夹爪往往因此够不到自己的机械限位——桌面、相机支架、另一条
> 臂会先挡住它。这时记录到的「端点」其实是碰撞点，跨度偏小，写进去的零偏和
> 限位就是错的，而且结果看起来还挺像成功。整条臂松开后可以边推边换姿态，这
> 是数据正确性问题，不只是手感问题。夹爪这类会停在旧限位外的关节，重新上力矩
> 时会先把限位临时放宽到当前位置（避免回弹到限位边），松力矩时再还原。
>
> 头部关节（A 板 7/8）与臂在机械上互不影响：标定头部时只松它自己，臂保持。
> 轮子（B 板 7/9）是速度模式，始终不参与。

### 3.3 `recording`（记录中）

```
已记录 0/2 · 整条臂已松开，姿态不合适随时换
把关节推到一端，按下面的按钮
⋮（实时读数、负载、行程条继续刷新）
[ 标记端点 ]      ← 主按钮，大
[ 取消 ]
```

按一下 → `1/2`，按钮文字不变，下方加一行 `第 1 端：raw 8`。

按第二下 → 发 `cal.record_mark`，服务端结算并从**当前位置**把整条臂重新上力矩
（每个关节先按当前位重设 goal，不会回弹），返回 `preview` → 切到 3.4。
超时（10 分钟无标记）、取消、关标签页、开始记录别的关节，同样会重新上力矩。

> 两个端点是**同一个按钮**。前端不做「下限/上限」区分，也不记录顺序。
> 写入/验证/重放只在整条臂托住的状态下运行；有关节上不了力矩时后端会拒绝并
> 指名是哪一个。

### 3.4 `preview`（已测量，待写入）

```
行程      8 .. 2218   （跨度 2210 · 195°）
旧        [0, 2221] · 零偏 −864
新        [40, 2250] · 零偏 −896
跨度偏差  0.5%（参考 2221）
⚠ / ✓    warnings 列表
[ 写入并验证 ]     [ 重来 ]
```

- warnings 为空时显示 `✓ 无异常`。
- `写入并验证` 为唯一主按钮；点击后切 3.5。
- `重来` = `cal.record_cancel` + 回到 3.2（不写任何东西）。

### 3.5 `busy`（执行中）

```
⏳ 正在写入并验证（写零偏 → 写限位 → 回读 → 三点往返）…
```

禁止所有标定按钮，只留 `急停`。执行完按结果切 3.6 或报错回 3.4。

### 3.6 `done`（已写入）

成功且验证通过：

```
✓ 本次已验 · 12:04
行程 40..2250 · 零偏 −896 · 最大跟随误差 3 counts
[ 重放行程 ]   [ 重新标定 ]
```

写入成功但验证失败：红色提示 + `已写入，验证失败：<原因>` + `[ 重放行程 ]` 重试。

---

## 4. 协议

所有命令走现有 `/ws`，`type` 前缀 `cal.`。服务端仍然返回 `cal.result` / `cal.error` / `cal.state`。

### 4.1 新增命令

| 命令 | 载荷 | 说明 |
|---|---|---|
| `cal.record_begin` | `{id}` | 松开整条臂（头部关节只松自己）的力矩，开始采样，清空缓冲 |
| `cal.record_mark` | `{id}` | 标记当前为一端；第 2 次自动按当前位重新上力矩、结算并返回 preview |
| `cal.record_cancel` | `{id}` | 停止采样、丢弃草稿、按当前位恢复整条臂的力矩 |
| `cal.apply` | `{id, confirm:true}` | 写零偏 + 写限位 + 回读 + 三点验证 |
| `cal.replay` | `{id}` | 慢速走 min → max → 中点，返回最大误差 |
| `cal.reverify` | `{id, confirm:true}` | 慢速顶到硬限位，与基线比；会二次确认 |
| `cal.mark_mechanical` | `{note?}` | 所有关节标为「可能失效」 |
| `cal.export` | `{confirm:true}` | 不变 |
| `cal.connect` / `disconnect` / `get_state` / `abort` | | 不变 |

旧命令（`jog` / `goto` / `set_homing` / `record_limit` / `write_limits` / `verify` / `set_mode`）
**保留在后端**（测试和调试仍用），但 v2 界面不再提供入口。

### 4.2 `cal.record_mark` 的返回

```jsonc
{
  "type": "cal.result", "ok": true, "action": "record_mark", "id": 3,
  "name": "left_arm_elbow_flex",
  "marks": 1,                    // 1 或 2
  "value": 8,                    // 本次标记处的 raw
  "preview": null                // marks==1 时为 null
}
```

`marks == 2` 时 `preview`：

```jsonc
{
  "low": 8, "high": 2218,
  "span": 2210,
  "span_deg": 194.7,
  "wrap": false,                     // 是否跨过 0/4095
  "old": {"homing": -864, "range": [0, 2221]},
  "new": {"homing": -896, "range": [40, 2250]},
  "span_delta_pct": 0.5,
  "warnings": [
    {"level": "warn"|"error", "code": "span_drift"|"homing_near_limit"|"mark_not_at_end"|"wrap"|"no_travel"|"outside_limits"|"arm_not_held", "text": "..."}
  ]
}
```

`warnings` 里出现 `level == "error"` 时前端**禁用**「写入并验证」，并提示重来。

### 4.3 `cal.apply` 的返回

```jsonc
{
  "type": "cal.result", "ok": true, "action": "apply", "id": 3,
  "written": true, "verified": true,
  "homing": -896, "range": [40, 2250],
  "max_error": 3, "points": [48, 2210, 1145],
  "message": "..."
}
```

- `ok && verified` → 3.6 绿色。
- `ok == true && verified == false` → 3.6 红色「已写入，验证失败」。
- `ok == false` → 留在 3.4，显示错误（写入失败，已回滚）。

> `ok` 只表示**这条命令是否完成**；质量检查永远看 `verified`。`cal.replay` 同理。

### 4.4 `cal.replay` 的返回

```jsonc
{"type":"cal.result","ok":true,"action":"replay","id":3,
 "points":[48,2210,1145],"max_error":4,"verified":true}
```

`verified = max_error <= 20`；`ok` 只表示动作跑完了。

### 4.5 `cal.reverify` 的返回

```jsonc
{"type":"cal.result","ok":true,"action":"reverify","id":5,
 "hard":[29,3839],"baseline":false,"delta":[2,-4],
 "verdict":"ok"}          // ok | warn | bad | baseline | unknown
```

- `baseline: true` → 前端提示「已建立基线；下次拆装后再验」。
- `verdict: bad` → 该关节 chip 变红，建议重新标定。

### 4.6 `cal.state` / `cal.motors` 的 MotorState

沿用现有字段，新增：

```jsonc
{
  "name": "...", "board": "A", "id": 3, "kind": "position",
  "pos": 1110, "goal": 1110, "homing": -864, "range": [0, 2221],
  "limit": [0, 2221], "torque": 0, "mode": 0, "load": 0, "temp": 28,
  "online": true,
  "status": "calibrated",           // 旧字段，保留：unknown|draft|calibrated|error
  "measure": null,                  // 测量草稿，见 4.2 preview 结构
  "written_at": "2026-12-04T08:01:00+00:00",
  "verified_at": "2026-12-04T08:02:10+00:00",   // 最后一次（含历史）
  "verified_session": false,        // 本次服务进程内验证过
  "stale_reason": null,
  "drift": {"homing": 0, "limits": [0, 0]},     // 硬件 vs 文件；null 表示未连接
  "hard_ends": [29, 3839],          // 基线，可能为 null
  "label": "已写入"                  // 后端算好的中文标签，前端直接用
}
```

`cal.state` 顶层新增：

```jsonc
{
  "preflight": {"checked_at": "...", "ok": true,
                "issues": [{"name":"...","kind":"homing","file":-864,"hw":-866,"delta":-2}]},
  "mechanical_events": [{"at": "...", "note": ""}]
}
```

---

## 5. 删除清单（前端）

| 删除 | 原因 |
|---|---|
| 7 步向导（含 `wsteps`、`上一步`/`跳过`/`下一步`） | 由 3.3/3.4 两态取代 |
| `record-zero`（写 Homing_Offset）、`goto-mid`、`goto` 输入框 | 零偏由两端反算 |
| `jog`（±1 / ±5 / ±10，共 6 个按钮 + 现有 handle） | 手推取代 |
| `read-state` | 自动 |
| 单关节 `verify` 按钮 | 合并进 `apply` / `replay` |
| 单关节 `export` | 只留全局 |
| 单关节 `torque` 开关 | 自动（开始记录时松、写入时松、验证时上） |
| `set-mode` 入口 | 移到连接面板下的「高级」折叠区 |
| `全部校验` / `重置本板` | 由 `全部重放` / `我动过机械` 取代 |

保留：连接面板、关节表、3D 视图（含取景/复位）、日志条、急停。

---

## 6. 不能破坏的东西

1. `?tab=monitor` 监控页必须完全正常。
2. `?tab=calibration&joint=<name>` 仍能预选关节。
3. `?mock=1` 仍能在无后端时渲染完整界面（QA 截图依赖它）。
4. `window.Robot3D` 的 `init/setJoints/selectJoint/onSelect/resize/setFraming` 用法不变。
5. 无 3D 资产时优雅降级（占位块 + 表格仍可用）。
6. 所有运动命令仍然经过 `_check_safety` / `_ramp` / E-STOP。

---

## 7. 验收

1. `python dashboard/server.py --cal-sim --port 8092` 下：
   - 选关节 → 开始记录 → 标记两次 → 出现 preview → 写入并验证 → 绿色
   - 跨 0 的关节（腕部回转）能正常结算，`wrap: true` 且不报错
   - 只连 A 板时 B 板行可见但灰，不显示绿色
2. 截图（`dashboard/qa/v2/`）：empty / idle / recording(1/2) / preview / done / 漂移告警 / B 板灰态。
3. 无 console error。
4. `pytest dashboard/tests/` 全绿。
5. 250 行以内的新增后端代码不得引入 `time.sleep` 阻塞 WS（走 worker thread 即可，现有 `handle` 已在线程池里）。

---

## 8. 文件所有权

| 角色 | 文件 |
|---|---|
| Lead（后端） | `dashboard/calibration.py`、`dashboard/server.py`、`dashboard/tests/test_calibration.py`、本文 |
| 前端 | `dashboard/static/calibration.js`、`dashboard/static/index.html`（只动 `#viewCalibration` 与顶栏）、`dashboard/static/calibration.css` |
| QA | `dashboard/qa/v2/**`（只读其它文件） |
| Review | 只读 |

# SO-101 手臂装配 · 真实零件 3D

用仓库里现成的 URDF + STL 渲染的装配示意，零件位置是**真实运动学位姿**，不是示意图。

## 打开

双击 `index.html`（Chrome / Safari / Edge 都行，不需要服务器）。

- 拖拽旋转，滚轮缩放，`←` `→` 切换步骤
- **底座分解**：把底座壳、舵机、4 颗 M2 拆开，看清装配关系
- **爆炸视图**：按关节轴把零件拉开
- **自动旋转** / **重置视角**

## 内容

7 步，对应 SO-101 follower 臂的真实装配顺序：

| # | 步骤 | 新增零件 |
|---|---|---|
| 01 | 底座 + 舵机 1 | 底座、STS3215 |
| 02 | J1 回转座 + 舵机 2 | Rotation_Pitch |
| 03 | J2 上臂 + 舵机 3 | Upper_Arm |
| 04 | J3 小臂 + 舵机 4 | Lower_Arm |
| 05 | J4 腕部 + 舵机 5 | Wrist_Pitch_Roll |
| 06 | J5 腕转 + J6 夹爪 | Fixed_Jaw、Moving_Jaw |
| 07 | 腕部相机 | XLeRobot_camera |

橙色 = 本步新增，深灰 = 舵机，蓝色 = 螺丝。

## 数据是怎么来的

```
simulation/xlerobot/xlerobot.urdf      → 关节链、origin、axis
simulation/xlerobot/meshes/.../*.stl   → 零件几何
```

`tools/build_parts.py` 解析 URDF，按固定姿态（肩 0.78 / 肘 1.25 / 腕 0.42 rad，在关节行程内）
做正运动学，把每个 STL 的世界变换和几何一起烘焙进 `data/parts.js`（约 3 MB）。

重新生成：

```bash
<bundled-python> arm_assembly3d/tools/build_parts.py
```

改姿态：编辑 `build_parts.py` 里的 `POSE` 字典后重跑。

## 目录

```
index.html          页面（UI + three.js 场景，无构建步骤）
vendor/             three.js r128 + OrbitControls（本地，离线可用）
data/parts.js       烘焙好的几何 + 变换矩阵
tools/build_parts.py  URDF → parts.js
```

## 说明

螺丝是按关节轴线生成的示意位置（26 mm 圆周 4 颗），不是 STL 里的真实孔位；
螺丝数量按官方装配步骤的"每个舵机 4 颗 M2、每侧 4 颗 M3"估算。
## 关于“镜像”

几何没有镜像：URDF 里没有负缩放，整条链都是纯旋转（det = +1），three.js 只做了一次绕 X 轴的 -90° 旋转。

之前看着像镜像，是因为默认姿态把肘关节往反方向拧了（-0.9 rad），手臂折叠到自身背后，
和官方产品图的轮廓对不上。现在改成 +1.25 rad，和实物一致。

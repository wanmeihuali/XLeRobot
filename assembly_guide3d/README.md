# XLeRobot 整机装配 3D

用 three.js 直接渲染仓库里的**真实 STL 零件**，按五个装配阶段逐步展示整机。
index.html 可以直接双击用浏览器打开（file://），不需要服务器。

## 打开

    open assembly_guide3d/index.html
    # 或指定阶段
    open "assembly_guide3d/index.html?step=3"
    # 打开即进入爆炸视图
    open "assembly_guide3d/index.html?step=5&explode=1"

操作：左侧按钮或键盘 ← → / 1–5 切换阶段；拖动旋转，滚轮缩放；
“爆炸视图”“自动旋转”“重置视角”三个开关。

## 五个阶段

| 阶段 | 内容 | 新增零件 |
| --- | --- | --- |
| ① 轮子底盘 | 三个全向轮、上下板、电机座、STS3215、轮毂 | 14 |
| ② 装到小车 | 叠加 IKEA RÅSKOG 车体（含 4 个推车轮） | 3 |
| ③ 上板 + 双臂 + 头部 | 上板、两条 SO-101、pan/tilt 头部 | 10 |
| ④ 相机 | 两腕相机 + 头部 C920 参考壳 | 5 |
| ⑤ 整机 | 完整总览 | 0 |

关键 ID 标签：轮 7/8/9（左前 / 后 / 右前）、臂1 的 1–6（肩座→夹爪）、
头 7/8（pan/tilt）。标签是 HTML 投影，随模型旋转、缩放和爆炸位移移动。

## 数据来源

- simulation/xlerobot/xlerobot.urdf：车体、上板、双臂、头部、腕部相机
- simulation/xlerobot/meshes/xlerobot/assets/*.stl：URDF 视觉网格
- simulation/mujoco/xlerobot.xml + simulation/mujoco/assets/*.stl：
  URDF 中没有的三全向轮底盘（上下板 / 全向轮 / 电机座 / 舵机 / 轮毂）
- hardware/custom/c920_reference/c920_shell_local_mm.stl：头部 C920 参考壳

底盘为什么来自 MuJoCo：URDF 里 left_wheel / right_wheel 只有碰撞圆柱，
没有视觉网格，也没有底盘上下板；MuJoCo 场景里有完整的三轮底盘零件和装配位姿。
本页把 MuJoCo 底盘绕 Z 转 180° 对齐到 URDF 的机器人正前方（-X），
并按轮子实际最低点整体平移 0.4 mm 落地。

## 复用说明

开始处理时工作区里没有 arm_assembly3d/（以及 assembly_guide/），它们被外部删除；
两者都已在 docs/assembly-visuals 分支提交过。我从该分支原样恢复了这两个目录
（index.html / preview.png / parts.js 的 git hash 与分支内容一致），没有改动内容。
因为恢复发生在实现之后，本页的 build_parts.py 和 index.html 是独立写的，
管线思路与 arm_assembly3d/tools/build_parts.py 相同（URDF FK + 顶点烘焙 + 矩阵实例化），
但扩展到了整机 URDF + MuJoCo 三轮底盘。

## 重新烘焙

    PYTHONPATH=$PWD/.pydeps \
      /Users/kuangyuansun/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3 \
      assembly_guide3d/tools/build_parts.py

输出 assembly_guide3d/data/parts.js（约 4.7 MB）。

管线要点：

1. 解析 URDF，做零位姿正运动学；每个 visual 的
   link_world × origin × rpy × scale 烘焙成 4×4 列主序矩阵。
2. 两条手臂几何完全相同：以 Base link 为局部坐标系合并成
   arm_body / arm_motor 两份几何，用左右两个 Base/Base_2 矩阵实例化。
3. 三个全向轮 / 舵机 / 轮毂 / 电机座同样只烘焙一份几何、用三个矩阵实例化。
4. 顶点按每个几何的包围盒量化成 uint16，base64 存储；页面端解码后
   computeVertexNormals() 得到面法线（STL 本来就是三角面）。
5. 大网格用**顶点聚类**简化（cluster_decimate，纯 numpy，不依赖
   fast_simplification；本机该二进制的代码签名无法加载）。

## 体积与简化

- 数据文件 4.73 MB（< 8 MB 限制），22 个几何、32 个实例、14 个标签。
- 全向轮保留原始 78,560 面（只烘焙一份，视觉重点）；两条臂共 60,682 面
  （一份几何，渲染两次）。
- 简化：STS3215 舵机 16,554 → 2,600 面；VersaHub 11,478 → 2,133 面；
  C920 壳 43,684 → 8,177 面。raskogbody.stl 本身只有 12,586 面，未简化。
- 全场景约 43.5 万三角面（含实例重复）；无头 Chrome + SwiftShader
  在 1400×900 下约 3 秒出图。

## 已知不足

- URDF 的“上板”是一个 43 cm 高的立式塔状件（含头部安装柱），
  不是 2D 示意图里的水平薄板；双臂肩座位于塔体下部的两侧，
  从正面看会被塔体遮住一部分。几何按 URDF 原样放置，没有擅自改位。
- 头部相机在 URDF 里只有 head_camera_link 坐标系，没有网格；
  这里用仓库里的 C920 参考壳按 0.8 缩放装进 99 mm 宽的前框，属于近似。
- 手臂为零位姿（T-pose，向两侧平伸）。没有做自然抓取姿态，
  因为两条臂共用一份几何，无法在局部坐标里镜像肩部偏航。
- RÅSKOG 车体 STL 是实体托盘网格，没有真实金属网格的镂空细节。
- 底盘整体按轮子最低点下移了 0.4 mm，属于显示对齐，不是 URDF 原值。

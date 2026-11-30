#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
XLeRobot 整机装配 3D 数据烘焙脚本。

数据来源：
  * simulation/xlerobot/xlerobot.urdf            —— 车体、上板、双臂、头部
  * simulation/xlerobot/meshes/xlerobot/assets   —— URDF 引用的 STL
  * simulation/mujoco/xlerobot.xml + assets      —— 三轮全向底盘（上下板 / 轮 / 电机座 / 舵机 / 轮毂）
  * hardware/custom/c920_reference               —— 头部 C920 参考壳

输出：
  assembly_guide3d/data/parts.js

设计要点：
  1. URDF 直接做正运动学（零位姿），每个 visual 的最终 4x4 变换烘焙进数据；
  2. 两条手臂几何完全相同，只烘焙一份（以 Base link 为局部坐标系），用两个矩阵实例化；
  3. 三个全向轮 / 舵机 / 轮毂同样只烘焙一份几何，用三个矩阵实例化；
  4. 顶点坐标按每个几何的包围盒量化成 uint16，base64 存储，页面端解码后算面法线；
  5. 大网格用“顶点聚类”简化（不依赖 fast_simplification），保持外观可辨。

用法：
  PYTHONPATH=$PWD/.pydeps python3 assembly_guide3d/tools/build_parts.py
"""
import base64
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
URDF_PATH = os.path.join(ROOT, "simulation", "xlerobot", "xlerobot.urdf")
MJ_XML_PATH = os.path.join(ROOT, "simulation", "mujoco", "xlerobot.xml")
MJ_ASSETS = os.path.join(ROOT, "simulation", "mujoco", "assets")
C920_PATH = os.path.join(ROOT, "hardware", "custom", "c920_reference", "c920_shell_local_mm.stl")
OUT_PATH = os.path.join(ROOT, "assembly_guide3d", "data", "parts.js")

# 机器人正方向为 -X（头部、上板结构都在 -X 一侧）。
# 把全向轮底盘整体下沉，使全向轮与宜家推车轮子同时接近地面（URDF 里推车轮最低约 1 mm）。
BASE_DZ = None  # 运行时由轮子实际最低点计算

# ---------------------------------------------------------------- 数学工具
def rpy_matrix(roll, pitch, yaw):
    """URDF 固定轴 rpy：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return rz @ ry @ rx


def euler_xyz_intrinsic(a, b, c):
    """MuJoCo 默认 eulerseq='xyz'：内旋，R = Rx(a) @ Ry(b) @ Rz(c)"""
    ca, sa = math.cos(a), math.sin(a)
    cb, sb = math.cos(b), math.sin(b)
    cc, sc = math.cos(c), math.sin(c)
    rx = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]], dtype=np.float64)
    ry = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]], dtype=np.float64)
    rz = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]], dtype=np.float64)
    return rx @ ry @ rz


def quat_wxyz_to_matrix(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def make_tf(xyz=(0, 0, 0), rot=None):
    m = np.eye(4, dtype=np.float64)
    m[:3, :3] = np.eye(3) if rot is None else rot
    m[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return m


def scale_tf(s):
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[1, 1], m[2, 2] = s
    return m


def parse_vec(text, default):
    if not text:
        return default
    return [float(v) for v in text.split()]


def m4_colmajor(m):
    """three.js Matrix4.fromArray 需要列主序"""
    return [round(float(v), 9) for v in np.asarray(m, dtype=np.float64).T.reshape(-1)]


# ---------------------------------------------------------------- 网格简化
def cluster_decimate(mesh, target_faces, max_cell=None):
    """顶点聚类简化：按体素网格合并顶点，去掉退化面与重复面，保留绕向。"""
    if len(mesh.faces) <= target_faces:
        return mesh
    v = np.asarray(mesh.vertices, dtype=np.float64)
    f = np.asarray(mesh.faces, dtype=np.int64)
    lo = v.min(axis=0)
    ext = float(np.max(v.max(axis=0) - lo))
    if ext <= 0:
        return mesh

    def once(cell):
        q = np.floor((v - lo) / cell).astype(np.int64)
        _, inv = np.unique(q, axis=0, return_inverse=True)
        ncell = int(inv.max()) + 1
        faces = inv[f]
        keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
        faces = faces[keep]
        if len(faces) == 0:
            return mesh
        # 去重（同一三角形可能出现多次）
        key = np.sort(faces, axis=1)
        _, idx = np.unique(key, axis=0, return_index=True)
        faces = faces[np.sort(idx)]
        # 单元内顶点取平均
        counts = np.bincount(inv, minlength=ncell).astype(np.float64)
        sums = np.zeros((ncell, 3), dtype=np.float64)
        np.add.at(sums, inv, v)
        verts = sums / counts[:, None]
        # 去掉未使用顶点
        used = np.unique(faces)
        remap = -np.ones(ncell, dtype=np.int64)
        remap[used] = np.arange(len(used))
        return trimesh.Trimesh(vertices=verts[used], faces=remap[faces], process=False)

    cur = once(ext / 40.0)
    if len(cur.faces) <= target_faces:
        # 太粗，逐步加密
        for k in [80, 120, 160, 220, 300, 420]:
            cand = once(ext / k)
            if len(cand.faces) >= target_faces * 0.72:
                cur = cand
                break
            cur = cand
            if len(cur.faces) >= target_faces:
                break
        return cur

    # 二分网格尺寸逼近目标面数
    lo_cell, hi_cell = ext / 600.0, ext / 20.0
    best = cur
    for _ in range(18):
        mid = (lo_cell + hi_cell) * 0.5
        cand = once(mid)
        nf = len(cand.faces)
        if nf > target_faces:
            lo_cell = mid
        else:
            hi_cell = mid
            best = cand
    return best


# ---------------------------------------------------------------- 烘焙缓存
GEOMS = {}
ITEMS = []
LABELS = []
STATS = []


def mesh_triangles(mesh, matrix=None):
    tris = np.asarray(mesh.triangles, dtype=np.float64)
    if matrix is not None:
        r = matrix[:3, :3]
        t = matrix[:3, 3]
        tris = tris @ r.T + t
    return tris.reshape(-1, 3)


def add_geom(gid, tris):
    """把三角形顶点量化到 uint16 并存成 base64。"""
    v = np.asarray(tris, dtype=np.float64)
    lo = v.min(axis=0)
    hi = v.max(axis=0)
    size = hi - lo
    safe = np.where(size > 0, size, 1.0)
    q = np.round((v - lo) / safe * 65535.0)
    q = np.clip(q, 0, 65535).astype("<u2")
    GEOMS[gid] = {
        "n": int(len(v) // 3),
        "min": [round(float(x), 6) for x in lo],
        "size": [round(float(x), 6) for x in size],
        "p": base64.b64encode(q.tobytes()).decode("ascii"),
    }


def add_item(item_id, gid, matrix, color, stage, name, explode, meta=None):
    it = {
        "id": item_id,
        "g": gid,
        "m": m4_colmajor(matrix),
        "c": color,
        "stage": stage,
        "name": name,
        "ex": [float(x) for x in explode],
    }
    if meta:
        it.update(meta)
    ITEMS.append(it)
    return it


def add_world_mesh(item_id, mesh, matrix, color, stage, name, explode, simplify=None, meta=None):
    m = mesh
    if simplify:
        m = cluster_decimate(m, simplify)
        STATS.append((item_id, len(mesh.faces), len(m.faces)))
    add_geom(item_id, mesh_triangles(m, matrix))
    add_item(item_id, item_id, np.eye(4), color, stage, name, explode, meta)


# ---------------------------------------------------------------- URDF 解析
class UrdfModel:
    def __init__(self, path):
        self.path = path
        self.base_dir = os.path.dirname(path)
        root = ET.parse(path).getroot()
        self.links = {l.get("name"): l for l in root.findall("link")}
        self.joints = {}
        self.parent_joint = {}
        for j in root.findall("joint"):
            name = j.get("name")
            self.joints[name] = j
            self.parent_joint[j.find("child").get("link")] = j
        self.world = {}
        self.link_order = []
        self._compute()

    def _joint_tf(self, j):
        o = j.find("origin")
        xyz = parse_vec(o.get("xyz") if o is not None else None, [0, 0, 0])
        rpy = parse_vec(o.get("rpy") if o is not None else None, [0, 0, 0])
        # 零位姿：不叠加 joint motion
        return make_tf(xyz, rpy_matrix(*rpy))

    def _link_world(self, name):
        if name in self.world:
            return self.world[name]
        j = self.parent_joint.get(name)
        if j is None:
            m = np.eye(4)
        else:
            parent = j.find("parent").get("link")
            m = self._link_world(parent) @ self._joint_tf(j)
        self.world[name] = m
        self.link_order.append(name)
        return m

    def _compute(self):
        for name in self.links:
            self._link_world(name)

    def visuals(self, link_name):
        link = self.links[link_name]
        out = []
        for v in link.findall("visual"):
            mesh_el = v.find("geometry/mesh")
            if mesh_el is None:
                continue
            o = v.find("origin")
            xyz = parse_vec(o.get("xyz") if o is not None else None, [0, 0, 0])
            rpy = parse_vec(o.get("rpy") if o is not None else None, [0, 0, 0])
            s = parse_vec(mesh_el.get("scale"), [1, 1, 1])
            path = os.path.normpath(os.path.join(self.base_dir, mesh_el.get("filename")))
            out.append({
                "path": path,
                "matrix": make_tf(xyz, rpy_matrix(*rpy)) @ scale_tf(s),
            })
        return out

    def load_visual(self, link_name, index=0):
        vis = self.visuals(link_name)
        if not vis:
            return None, None
        v = vis[index]
        return trimesh.load(v["path"], force="mesh"), v["matrix"]


# ---------------------------------------------------------------- MuJoCo 底盘解析
def parse_mj_scene(xml_path):
    """返回（网格→文件/缩放）与底盘下的所有 mesh geom 世界变换。"""
    root = ET.parse(xml_path).getroot()
    mk = {}
    for mesh in root.findall("./asset/mesh"):
        name = mesh.get("name")
        fn = mesh.get("file")
        s = parse_vec(mesh.get("scale"), [1, 1, 1])
        mk[name] = (os.path.join(MJ_ASSETS, os.path.basename(fn)), s)

    chassis = None
    for body in root.findall("./worldbody/body"):
        if body.get("name") == "chassis":
            chassis = body
            break
    if chassis is None:
        raise RuntimeError("MuJoCo XML 中找不到 chassis body")

    # 底盘局部 +X 是“两前轮”方向；机器人正前为世界 -X，因此整体绕 Z 转 180°
    base_world = make_tf([0, 0, 0.035]) @ make_tf(rot=rpy_matrix(0, 0, math.pi))
    out = []

    def walk(body, parent_m):
        pos = parse_vec(body.get("pos"), [0, 0, 0])
        if body.get("quat"):
            rot = quat_wxyz_to_matrix(parse_vec(body.get("quat"), [1, 0, 0, 0]))
        elif body.get("euler"):
            rot = euler_xyz_intrinsic(*parse_vec(body.get("euler"), [0, 0, 0]))
        else:
            rot = np.eye(3)
        m = parent_m @ make_tf(pos, rot)
        for g in body.findall("geom"):
            if g.get("type") != "mesh":
                continue
            mesh_name = g.get("mesh")
            if mesh_name not in mk:
                continue
            out.append({
                "geom": g.get("name") or mesh_name,
                "mesh": mesh_name,
                "body": body.get("name"),
                "world": m.copy(),
                "file": mk[mesh_name][0],
                "scale": mk[mesh_name][1],
            })
        for child in body.findall("body"):
            walk(child, m)

    # chassis 自身的 box 跳过，只遍历其子 body
    for child in chassis.findall("body"):
        walk(child, base_world)
    return out


# ---------------------------------------------------------------- 主流程
def main():
    urdf = UrdfModel(URDF_PATH)

    # 机器人正方向 -X，配色沿用 URDF 材质并做展示优化
    C_PLATE = "#3a424e"
    C_PLATE2 = "#2c333d"
    C_MOUNT = "#262b33"
    C_SERVO = "#1b1f25"
    C_HUB = "#c97a1e"
    C_WHEEL = "#121417"
    C_CART = "#2b4a8a"
    C_CARTWHEEL = "#40464f"
    C_CARTWHEEL2 = "#1d2025"
    C_TOPBASE = "#cfd5dc"
    C_ARM = "#565e69"
    C_ARMMOTOR = "#1c2026"
    C_HEAD = "#e2e5e9"
    C_HEAD2 = "#363c45"
    C_CAM = "#111417"
    C_CAM2 = "#2b323b"

    # ---------------- 1. 全向轮底盘（MuJoCo 真实零件） ----------------
    mj = parse_mj_scene(MJ_XML_PATH)

    # 先算全向轮最低点，整体平移让轮子落地
    wheel_entries = [e for e in mj if e["body"] and "Omni-Directional-Wheel" in e["body"]]
    min_z = 1e9
    for e in wheel_entries:
        mesh = trimesh.load(e["file"], force="mesh")
        tris = mesh_triangles(mesh, e["world"] @ scale_tf(e["scale"]))
        min_z = min(min_z, float(tris[:, 2].min()))
    global BASE_DZ
    BASE_DZ = 0.001 - min_z
    base_shift = make_tf([0, 0, BASE_DZ])

    # 同一几何只烘焙一次、多个矩阵实例化的零件
    instanced = {}
    counters = {}
    for e in mj:
        body = e["body"] or ""
        if "Omni-Directional-Wheel" in body:
            kind = "wheel"
        elif body.startswith("ST3215"):
            kind = "servo"
        elif body.startswith("3_8-Hex"):
            kind = "hub"
        elif body.startswith("drive_motor_mount"):
            kind = "mount"
        elif body.startswith("base_plate_layer1"):
            kind = "plate1"
        elif body.startswith("base_plate_layer2"):
            kind = "plate2"
        else:
            continue
        e["kind"] = kind
        if kind not in instanced:
            mesh = trimesh.load(e["file"], force="mesh")
            scale = scale_tf(e["scale"])
            if kind == "wheel":
                # 全向轮是视觉重点，保留原始 7.9 万面（只烘焙一份，三个矩阵实例化）
                STATS.append(("omni_wheel", len(mesh.faces), len(mesh.faces)))
            elif kind == "servo":
                mesh = cluster_decimate(mesh, 2600)
                STATS.append(("st3215_servo", 16554, len(mesh.faces)))
            elif kind == "hub":
                mesh = cluster_decimate(mesh, 2200)
                STATS.append(("versa_hub", 11478, len(mesh.faces)))
            # 本地几何：只应用 mesh scale，世界位姿放到矩阵里
            add_geom("mj_" + kind, mesh_triangles(mesh, scale))
            instanced[kind] = "mj_" + kind
        counters[kind] = counters.get(kind, 0) + 1
        idx = counters[kind]
        world = base_shift @ e["world"]
        center = world[:3, 3].copy()
        # 局部几何已按 mesh scale 烘焙成米，这里只需要刚体位姿矩阵
        rigid = world

        if kind == "plate1":
            add_item("base_plate1", instanced[kind], rigid, C_PLATE, 1, "底盘下板", [0, 0, 0.0])
        elif kind == "plate2":
            add_item("base_plate2", instanced[kind], rigid, C_PLATE2, 1, "底盘上板", [0, 0, 0.12])
        elif kind == "mount":
            d = np.array([center[0], center[1], 0.0])
            n = np.linalg.norm(d)
            d = d / n if n > 1e-6 else np.array([0.0, 0.0, 0.0])
            add_item("base_mount_%d" % idx, instanced[kind], rigid, C_MOUNT, 1,
                     "电机座 %d" % idx, [d[0] * 0.10, d[1] * 0.10, 0.03])
        elif kind == "servo":
            d = np.array([center[0], center[1], 0.0])
            n = np.linalg.norm(d)
            d = d / n if n > 1e-6 else np.array([0.0, 0.0, 0.0])
            add_item("base_servo_%d" % idx, instanced[kind], rigid, C_SERVO, 1,
                     "全向轮电机 %d" % idx, [d[0] * 0.12, d[1] * 0.12, 0.04])
        elif kind == "hub":
            d = np.array([center[0], center[1], 0.0])
            n = np.linalg.norm(d)
            d = d / n if n > 1e-6 else np.array([0.0, 0.0, 0.0])
            add_item("base_hub_%d" % idx, instanced[kind], rigid, C_HUB, 1,
                     "轮毂 %d" % idx, [d[0] * 0.14, d[1] * 0.14, 0.04])
        elif kind == "wheel":
            wheel_id = idx
            d = np.array([center[0], center[1], 0.0])
            n = np.linalg.norm(d)
            d = d / n if n > 1e-6 else np.array([0.0, 0.0, 0.0])
            add_item("base_wheel_%d" % idx, instanced[kind], rigid, C_WHEEL, 1,
                     "全向轮 %d" % idx, [d[0] * 0.18, d[1] * 0.18, 0.02],
                     meta={"wheel_index": idx})
            # 记录轮子世界中心与 item id，供标签使用
            e["_wheel_center"] = center
            e["_wheel_item"] = "base_wheel_%d" % idx

    # 三个轮子按“两前一后”编号：7 左前 / 8 后 / 9 右前
    wheel_entries2 = [(e["_wheel_center"], e["_wheel_item"]) for e in mj if e.get("kind") == "wheel"]
    # 机器人前方 = -X，左 = -Y：两个 X 较小的轮为前轮，再按 Y 分左右
    fronts = sorted(wheel_entries2, key=lambda c: c[0][0])[:2]
    left_front = min(fronts, key=lambda c: c[0][1])
    right_front = max(fronts, key=lambda c: c[0][1])
    rear = max(wheel_entries2, key=lambda c: c[0][0])
    for wid, entry in [(7, left_front), (8, rear), (9, right_front)]:
        c, item_id = entry
        LABELS.append({
            "id": "wheel_%d" % wid,
            "text": "轮 %d" % wid,
            "stage": 1,
            "p": [round(float(c[0]), 4), round(float(c[1]), 4), round(float(c[2] + 0.03), 4)],
            "item": item_id,
            "ex": [0, 0, 0],
            "cls": "wheel",
        })

    # ---------------- 2. 宜家 RÅSKOG 车体 ----------------
    for link, item_id, color, name in [
        ("chassis", "cart_body", C_CART, "RÅSKOG 车体"),
        ("chassis_geom_1", "cart_wheel_a", C_CARTWHEEL, "推车轮组 A"),
        ("chassis_geom_2", "cart_wheel_b", C_CARTWHEEL2, "推车轮组 B"),
    ]:
        mesh, vis = urdf.load_visual(link)
        m = urdf.world[link] @ vis
        add_world_mesh(item_id, mesh, m, color, 2, name, [0, 0, 0.24])

    # ---------------- 3. 上板 + 双臂 + 头部 ----------------
    for link, item_id, color, name, ex in [
        ("top_base_link", "top_base", C_TOPBASE, "上板", [0, 0, 0.40]),
        ("top_base_link_geom_1", "top_base_mount", C_HEAD2, "上板连接件", [0, 0, 0.40]),
        ("head_pan_link", "head_pan", C_HEAD, "头部 pan", [0, 0, 0.48]),
        ("head_pan_link_geom_1", "head_pan_motor", C_HEAD2, "头部 pan 电机", [0, 0, 0.48]),
        ("head_tilt_link", "head_tilt", C_HEAD, "头部 tilt", [0, 0, 0.48]),
        ("head_tilt_link_geom_1", "head_front", C_HEAD2, "头部前框", [0, 0, 0.48]),
    ]:
        mesh, vis = urdf.load_visual(link)
        m = urdf.world[link] @ vis
        add_world_mesh(item_id, mesh, m, color, 3, name, ex)

    # 手臂：以 Base link 为局部坐标，合并成一个 body 几何 + 一个 motor 几何
    arm_links_body = ["Base", "Rotation_Pitch", "Upper_Arm", "Lower_Arm",
                      "Wrist_Pitch_Roll", "Fixed_Jaw", "Moving_Jaw"]
    arm_links_motor = ["Base_geom_1", "Rotation_Pitch_geom_1", "Upper_Arm_geom_1",
                       "Lower_Arm_geom_1", "Wrist_Pitch_Roll_geom_1", "Fixed_Jaw_geom_1"]

    base_world_left = urdf.world["Base"]
    base_world_right = urdf.world["Base_2"]
    inv_base = np.linalg.inv(base_world_left)

    def bake_arm_group(links, gid):
        meshes = []
        for link in links:
            mesh, vis = urdf.load_visual(link)
            local = inv_base @ urdf.world[link] @ vis
            meshes.append(mesh.apply_transform(local))
        merged = trimesh.util.concatenate(meshes)
        add_geom(gid, mesh_triangles(merged))
        return len(merged.faces)

    n_body = bake_arm_group(arm_links_body, "arm_body")
    n_motor = bake_arm_group(arm_links_motor, "arm_motor")

    add_item("arm_left_body", "arm_body", base_world_left, C_ARM, 3, "左臂结构",
             [0, -0.24, 0.36], meta={"arm": 1})
    add_item("arm_left_motor", "arm_motor", base_world_left, C_ARMMOTOR, 3, "左臂电机",
             [0, -0.24, 0.36], meta={"arm": 1})
    add_item("arm_right_body", "arm_body", base_world_right, C_ARM, 3, "右臂结构",
             [0, 0.24, 0.36], meta={"arm": 2})
    add_item("arm_right_motor", "arm_motor", base_world_right, C_ARMMOTOR, 3, "右臂电机",
             [0, 0.24, 0.36], meta={"arm": 2})

    # 臂 1（ID 1–6）标签：Base、Rotation、Pitch、Elbow、Wrist、Jaw 的关节位置
    # 标签放在朝向默认相机一侧的手臂（y>0，画面左侧）上，避免被上板挡住
    arm_label_links = [
        ("Base_2", "1", "肩座"),
        ("Rotation_Pitch_2", "2", "肩部旋转"),
        ("Upper_Arm_2", "3", "大臂俯仰"),
        ("Lower_Arm_2", "4", "肘部"),
        ("Wrist_Pitch_Roll_2", "5", "腕部俯仰"),
        ("Fixed_Jaw_2", "6", "腕部旋转 / 夹爪"),
    ]
    for link, num, name in arm_label_links:
        # 标签锚在该 link 的视觉网格中心，而不是关节原点（关节原点常在零件上方几厘米）
        mesh, vis = urdf.load_visual(link)
        tris = mesh_triangles(mesh, urdf.world[link] @ vis)
        p = (tris.min(axis=0) + tris.max(axis=0)) * 0.5
        LABELS.append({
            "id": "arm1_%s" % num,
            "text": "臂1-%s %s" % (num, name),
            "stage": 3,
            "p": [round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)],
            "item": "arm_right_body",
            "ex": [0, 0.24, 0.36],
            "cls": "arm",
        })

    # 头部 ID 7/8
    for link, num, name in [("head_pan_link", "7", "头部 pan"), ("head_tilt_link", "8", "头部 tilt")]:
        mesh, vis = urdf.load_visual(link)
        tris = mesh_triangles(mesh, urdf.world[link] @ vis)
        c = (tris.min(axis=0) + tris.max(axis=0)) * 0.5
        LABELS.append({
            "id": "head_%s" % num,
            "text": "头 %s %s" % (num, name),
            "stage": 3,
            "p": [round(float(c[0]), 4), round(float(c[1]), 4), round(float(c[2] + 0.02), 4)],
            "item": "head_pan",
            "ex": [0, 0, 0.48],
            "cls": "head",
        })

    # ---------------- 4. 相机（两腕 + 头部） ----------------
    cam_links = [
        ("Right_Arm_Camera", "wrist_cam_r1", "右腕相机壳", [0, -0.26, 0.36], C_CAM2, "腕部相机 · 右"),
        ("Right_Arm_Camera_geom_1", "wrist_cam_r2", "右腕相机", [0, -0.26, 0.36], C_CAM, None),
        ("Left_Arm_Camera", "wrist_cam_l1", "左腕相机壳", [0, 0.26, 0.36], C_CAM2, "腕部相机 · 左"),
        ("Left_Arm_Camera_geom_1", "wrist_cam_l2", "左腕相机", [0, 0.26, 0.36], C_CAM, None),
    ]
    for link, item_id, name, ex, color, label_text in cam_links:
        mesh, vis = urdf.load_visual(link)
        m = urdf.world[link] @ vis
        add_world_mesh(item_id, mesh, m, color, 4, name, ex)
        if label_text:
            tris = mesh_triangles(mesh, m)
            c = (tris.min(axis=0) + tris.max(axis=0)) * 0.5
            LABELS.append({
                "id": "cam_" + item_id,
                "text": label_text,
                "stage": 4,
                "p": [round(float(c[0]), 4), round(float(c[1]), 4), round(float(c[2] + 0.03), 4)],
                "item": item_id,
                "ex": ex,
                "cls": "cam",
            })

    # 头部 C920 参考壳：支架前框宽约 99 mm，参考壳长边 120 mm，缩到 0.8 装入
    c920 = trimesh.load(C920_PATH, force="mesh")
    c920 = cluster_decimate(c920, 8000)
    STATS.append(("c920_shell", 43684, len(c920.faces)))
    # C920 参考壳单位是 mm，先缩放到米，再按 0.8 装进 99 mm 宽的头部前框
    cam_scale = scale_tf([0.0008, 0.0008, 0.0008])
    # 放在头部前框前方，镜头朝 -X
    cam_tf = make_tf([-0.148, 0.0, 1.178]) @ cam_scale
    add_world_mesh("head_camera", c920, cam_tf, "#1a1e24", 4, "头部 C920 相机", [0, 0, 0.48])
    LABELS.append({
        "id": "head_cam",
        "text": "头部相机 C920",
        "stage": 4,
        "p": [-0.155, 0.0, 1.178],
        "item": "head_camera",
        "ex": [0, 0, 0.48],
        "cls": "cam",
    })

    # ---------------- 5. 整机（不新增零件，仅总览） ----------------
    # stage 5 与 stage 4 可见集合相同，页面端会换一个更远的取景。

    # ---------------- 输出 ----------------
    data = {
        "meta": {
            "source": "simulation/xlerobot/xlerobot.urdf + simulation/mujoco/xlerobot.xml",
            "unit": "m",
            "up": "z",
            "base_dz": round(float(BASE_DZ), 6),
            "arm_faces": {"body": int(n_body), "motor": int(n_motor)},
        },
        "geoms": GEOMS,
        "items": ITEMS,
        "labels": LABELS,
        "stages": [
            {"id": 1, "title": "轮子底盘", "desc": "三个全向轮 + 底盘上下板"},
            {"id": 2, "title": "装到小车", "desc": "底盘 + IKEA RÅSKOG 车体"},
            {"id": 3, "title": "上板 + 双臂 + 头部", "desc": "上板、两条 SO-101 臂、云台头部"},
            {"id": 4, "title": "相机", "desc": "两腕相机 + 头部 C920"},
            {"id": 5, "title": "整机", "desc": "完整装配总览"},
        ],
    }

    os.makedirs(os.path.dirname(OUT_PATH), exist_ok=True)
    payload = "window.PARTS_DATA = " + json.dumps(data, separators=(",", ":"), ensure_ascii=False) + ";\n"
    with open(OUT_PATH, "w", encoding="utf-8") as f:
        f.write(payload)

    total_tris = sum(g["n"] for g in GEOMS.values())
    print("BASE_DZ = %.4f m" % BASE_DZ)
    print("几何 %d 个，三角面 %.1f 万，数据 %.2f MB" % (
        len(GEOMS), total_tris / 10000.0, os.path.getsize(OUT_PATH) / 1024.0 / 1024.0))
    print("实例 %d 个，标签 %d 个" % (len(ITEMS), len(LABELS)))
    print("简化：")
    for name, before, after in STATS:
        print("  %-16s %6d -> %6d 面" % (name, before, after))
    # 打印各阶段可见三角面估算
    geo_of = {it["id"]: it["g"] for it in ITEMS}
    for stage in range(1, 6):
        tris = 0
        for it in ITEMS:
            if it["stage"] <= stage:
                tris += GEOMS[it["g"]]["n"]
        print("  stage %d 渲染面数约 %d" % (stage, tris))
    print("输出:", OUT_PATH)


if __name__ == "__main__":
    main()

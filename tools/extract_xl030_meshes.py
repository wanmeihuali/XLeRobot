#!/usr/bin/env python3
"""Extract XLeRobot 0.3.0 printed parts from hardware/XLeRobot_0_3_0.3mf.

Repeatable, dependency-free (stdlib + numpy) extractor.  Each selected top-level
3MF object is resolved through its <components> tree, the leaf triangles are
transformed into the target URDF link frame and written as a binary STL in
millimetres.  The URDF therefore uses visual origin 0 0 0 and scale 0.001.

Placement matrices below are in millimetres and are documented per part.  They
are *not* Bambu build-plate positions: the 3MF assemble metadata is an exploded
view, so x/y is not an assembly transform.  Z order in the assembly is used
where it is meaningful; x/y offsets are derived from the URDF link datums and
the official head-mount photo (docs_assets/head_camera_mount.png).

Run:
    python3 tools/extract_xl030_meshes.py
    python3 tools/extract_xl030_meshes.py --check
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
THREEMF = ROOT / "hardware" / "XLeRobot_0_3_0.3mf"
OUT_DIR = ROOT / "dashboard" / "static" / "robot3d" / "meshes" / "xlerobot" / "assets" / "xl030"
NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}


def rot_x(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def rot_y(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def mat4(rot: np.ndarray, t_mm) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = np.asarray(t_mm, float)
    return m


# name, top-level object id, link, 4x4 link-frame transform (mm), notes
PARTS = [
    # ---- top base: mast / plate / enclosure ---------------------------------
    dict(name="topbase_mast", oid="16", link="top_base_link",
         M=mat4(np.eye(3), (-103.0, 0.0, 164.5)),
         note="obj16/leaf15 mast 84x100x239; bottom at top_base z=+45 mm "
              "(RASKOG top tray), centred on head pan axis x=-103 mm"),
    dict(name="topbase_plate", oid="38", link="top_base_link",
         M=mat4(np.eye(3), (-103.0, 0.0, 45.0)),
         note="obj38/leaf37 3 mm logo plate 212.9x215.9; sits on tray around mast"),
    dict(name="topbase_box", oid="12", link="top_base_link",
         M=mat4(np.eye(3), (-103.0, 0.0, 78.5)),
         note="obj12/leaf11 storage/base box 173x138x65; mast passes through it"),
    dict(name="head_base_plate", oid="82", link="top_base_link",
         M=mat4(rot_x(90.0), (-103.0, 0.0, 287.8)),
         note="obj82/leaf81 51x7.6x42 plate laid horizontal on mast top"),
    # ---- pan link (origin = pan axis, x forward is -world x) ----------------
    dict(name="head_pan_bracket", oid="88", link="head_pan_link",
         M=mat4(np.eye(3), (0.0, 0.0, 20.0)),
         note="obj88/leaf87 35.7x77.8x62.3 pan bracket, carries the tilt stack"),
    # ---- tilt link (origin = tilt axis, rpy pi w.r.t. pan link) ------------
    # obj74/73 was inspected in six orthographic views: it is the head
    # pan/tilt bracket (two diamond-perforated side plates + neck), not a
    # camera shell.  Using it as the camera produced a cross-shaped head, so
    # it is deliberately not used.  The verified C920 shell 21/20 is the
    # coherent camera body; obj80/79 is the CAD analyst's tilt housing.
    dict(name="head_camera_shell", oid="21", link="head_camera_link",
         M=mat4(np.eye(3), (-25.0, 0.0, -30.0)),
         note="obj21/leaf20 verified C920 shell 32.2x120.2x51.2 "
              "(hardware/custom/c920_reference); lens +x, body centred on the "
              "tilt axis (camera link is +25/+30 mm, compensated visually)"),
    dict(name="head_camera_fork", oid="84", link="head_tilt_link",
         M=mat4(rot_z(90.0), (0.0, 0.0, -40.85)),
         note="obj84/leaf83 142.1x67.3x24.5 C920 fork; long axis along tilt Y, "
              "top face 3 mm below the camera AABB"),
    dict(name="head_tilt_housing", oid="80", link="head_tilt_link",
         M=mat4(np.eye(3), (0.0, 0.0, -52.0)),
         note="obj80/leaf79 84.2x59.8x46 tilt housing/clamp around the fork; "
              "unverified obj27 (52k tris) removed"),
    # ---- arm mounting cups (replace cup-only visual) -----------------------
    dict(name="arm_cup_bracket_L", oid="53", link="arm_cup_L",
         M=mat4(np.eye(3), (0.0, 0.0, 0.0)),
         note="obj53 (cup 51 + bracket 52), 120x127.8x83; assembly bbox is "
              "centred like the old arm_cup.stl so the fixed_arm_cup origin is unchanged"),
    dict(name="arm_cup_bracket_R", oid="56", link="arm_cup_R",
         M=mat4(np.eye(3), (0.0, 0.0, 0.0)),
         note="obj56 (cup 54 + bracket 55), mirror of obj53; fixed origin unchanged"),
]


def load_model(path: Path):
    with zipfile.ZipFile(path) as z:
        xml = z.read("3D/3dmodel.model")
    root = ET.fromstring(xml)
    res = root.find("m:resources", NS)
    objs = {}
    for o in res.findall("m:object", NS):
        oid = o.get("id")
        mesh = o.find("m:mesh", NS)
        if mesh is not None:
            verts = np.array(
                [[float(v.get("x")), float(v.get("y")), float(v.get("z"))]
                 for v in mesh.findall("m:vertices/m:vertex", NS)], float)
            faces = np.array(
                [[int(t.get("v1")), int(t.get("v2")), int(t.get("v3"))]
                 for t in mesh.findall("m:triangles/m:triangle", NS)], int)
        else:
            verts = np.zeros((0, 3))
            faces = np.zeros((0, 3), int)
        comps = [(c.get("objectid"), c.get("transform"))
                 for c in o.findall("m:components/m:component", NS)]
        objs[oid] = dict(v=verts, f=faces, c=comps)
    return objs


def parse_transform(text: str):
    a = [float(x) for x in text.split()]
    return np.array(a[:9], float).reshape(3, 3), np.array(a[9:12], float)


def resolve(objs, oid: str):
    o = objs[oid]
    if o["c"]:
        out_v, out_f, base = [], [], 0
        for cid, ct in o["c"]:
            M, t = parse_transform(ct)
            v, f = resolve(objs, cid)
            out_v.append(v @ M + t)
            out_f.append(f + base)
            base += len(v)
        return np.vstack(out_v), np.vstack(out_f)
    return o["v"].copy(), o["f"].copy()


def write_stl(path: Path, verts: np.ndarray, faces: np.ndarray):
    tris = verts[faces]
    with path.open("wb") as fh:
        fh.write(b"XLeRobot 0.3.0 part (mm, baked link frame)".ljust(80, b"\0"))
        fh.write(struct.pack("<I", len(faces)))
        for tri in tris:
            fh.write(struct.pack("<3f", 0, 0, 0))
            for p in tri:
                fh.write(struct.pack("<3f", float(p[0]), float(p[1]), float(p[2])))
            fh.write(struct.pack("<H", 0))


def cylinder_x(radius_mm: float, length_mm: float, center_x_mm: float,
               segments: int = 48):
    """Simple closed cylinder with its axis along +X (visual lens barrel)."""
    a = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    y = radius_mm * np.cos(a)
    z = radius_mm * np.sin(a)
    x0, x1 = center_x_mm - length_mm / 2, center_x_mm + length_mm / 2
    verts = []
    for x in (x0, x1):
        verts.extend([[x, yy, zz] for yy, zz in zip(y, z)])
    verts = np.array(verts, float)
    faces = []
    for i in range(segments):
        j = (i + 1) % segments
        faces.append([i, j, segments + i])
        faces.append([j, segments + j, segments + i])
    # caps (fan around centre vertex)
    c0, c1 = len(verts), len(verts) + 1
    verts = np.vstack([verts, [[x0, 0, 0], [x1, 0, 0]]])
    for i in range(segments):
        j = (i + 1) % segments
        faces.append([c0, j, i])
        faces.append([c1, segments + i, segments + j])
    return verts, np.array(faces, int)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="verify existing outputs")
    args = ap.parse_args()
    objs = load_model(THREEMF)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    manifest = {
        "source": str(THREEMF.relative_to(ROOT)),
        "source_sha256": hashlib.sha256(THREEMF.read_bytes()).hexdigest(),
        "units": "mm",
        "note": "STL vertices are baked into the URDF link frame; visual origin 0 0 0, scale 0.001.",
        "parts": [],
    }
    problems = []
    for spec in PARTS:
        verts, faces = resolve(objs, spec["oid"])
        M = spec["M"]
        verts = verts @ M[:3, :3].T + M[:3, 3]
        path = OUT_DIR / (spec["name"] + ".stl")
        if args.check:
            if not path.exists():
                problems.append(f"missing {path.name}")
            else:
                data = path.read_bytes()
                n = struct.unpack("<I", data[80:84])[0]
                if n != len(faces):
                    problems.append(f"{path.name}: {n} tris on disk vs {len(faces)}")
        else:
            write_stl(path, verts, faces)
        mn, mx = verts.min(0), verts.max(0)
        manifest["parts"].append({
            "name": spec["name"],
            "urdf_link": spec["link"],
            "object_id": int(spec["oid"]),
            "leaf_objects": sorted({cid for cid, _ in (objs[spec["oid"]]["c"] or [])}) or [int(spec["oid"])],
            "triangles": int(len(faces)),
            "bbox_mm": {"min": [round(float(x), 2) for x in mn],
                        "max": [round(float(x), 2) for x in mx],
                        "size": [round(float(x), 2) for x in (mx - mn)]},
            "transform_mm": M.round(6).tolist(),
            "file": "xl030/" + path.name,
            "note": spec["note"],
        })
        print(f"{spec['name']:22s} obj {spec['oid']:>3}  {len(faces):6d} tris  "
              f"size {np.round(mx - mn, 1)}")

    # Camera lens barrel (procedural, not part of the 3MF).  The printed C920
    # shell has an open lens aperture but no lens solid; this small barrel makes
    # the lens direction readable in the viewer without touching joint frames.
    # lens aperture is the tilt-axis origin; camera_link origin is +25/+30 mm
    # away, so the barrel sits at (-25, 0, -30) in this link frame.
    lens_v, lens_f = cylinder_x(radius_mm=10.5, length_mm=10.0, center_x_mm=-4.0)
    lens_v = lens_v + np.array([0.0, 0.0, -30.0])
    lens_path = OUT_DIR / "head_camera_lens.stl"
    if args.check:
        if not lens_path.exists():
            problems.append("missing head_camera_lens.stl")
    else:
        write_stl(lens_path, lens_v, lens_f)
    manifest["parts"].append({
        "name": "head_camera_lens",
        "urdf_link": "head_camera_link",
        "object_id": None,
        "leaf_objects": [],
        "triangles": int(len(lens_f)),
        "bbox_mm": {"min": [round(float(x), 2) for x in lens_v.min(0)],
                    "max": [round(float(x), 2) for x in lens_v.max(0)]},
        "transform_mm": np.eye(4).round(6).tolist(),
        "file": "xl030/head_camera_lens.stl",
        "note": "procedural lens barrel on the C920 +x face, axis on the tilt axis (camera-link frame x=-4, z=-30)",
    })
    print(f"{'head_camera_lens':22s} object  ---  {len(lens_f):6d} tris  size [ 8 21 21]")
    if not args.check:
        (OUT_DIR / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if problems:
        for p in problems:
            print("CHECK FAIL:", p)
        raise SystemExit(1)
    print(f"total {sum(p['triangles'] for p in manifest['parts'])} triangles -> {OUT_DIR}")


if __name__ == "__main__":
    main()

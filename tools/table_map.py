#!/usr/bin/env python3
"""像素 ↔ 桌面单应映射；底盘系、米、+Z 向上、前方 −X。"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
from itertools import combinations
import json
from pathlib import Path

import numpy as np

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "calibration" / "table_map.json"


def _normalize(points):
    """Hartley 归一化：质心为零、平均距离为 √2。"""
    center = points.mean(axis=0)
    distance = np.linalg.norm(points - center, axis=1).mean()
    if distance <= 0:
        raise ValueError("标定点重合")
    scale = np.sqrt(2) / distance
    transform = np.array([[scale, 0, -scale * center[0]],
                          [0, scale, -scale * center[1]], [0, 0, 1]])
    normalized = (points - center) * scale
    # 在归一化坐标中检测任意重复点或三点共线，避免单位影响阈值。
    for i, j in combinations(range(len(points)), 2):
        if np.linalg.norm(normalized[i] - normalized[j]) < 1e-10:
            raise ValueError("任意两标定点不可重合")
    for i, j, k in combinations(range(len(points)), 3):
        a, b = normalized[j] - normalized[i], normalized[k] - normalized[i]
        if abs(a[0] * b[1] - a[1] * b[0]) < 1e-10:
            raise ValueError("任意三个标定点不可共线")
    return normalized, transform


def _apply(matrix, a, b):
    p = matrix @ np.array([float(a), float(b), 1.0])
    if not np.isfinite(p).all() or abs(p[2]) <= 1e-14 * np.linalg.norm(p):
        raise ValueError("坐标位于单应映射无穷远处或非有限值")
    return float(p[0] / p[2]), float(p[1] / p[2])


class TableMap:
    def __init__(self, H, z_table, points, camera=None, created_at=None):
        self.H = np.asarray(H, dtype=float).copy()
        if self.H.shape != (3, 3) or not np.isfinite(self.H).all():
            raise ValueError("H 必须是有限的 3×3 矩阵")
        try:
            self._inverse = np.linalg.inv(self.H)
        except np.linalg.LinAlgError as exc:
            raise ValueError("H 不可逆") from exc
        self.z_table = float(z_table)
        if not np.isfinite(self.z_table):
            raise ValueError("桌面高度必须有限")
        self.points = [dict(p) for p in points]
        self.camera = camera
        self.created_at = created_at or datetime.now(timezone.utc).isoformat()

    @classmethod
    def from_points(cls, pairs):
        data = np.asarray(list(pairs), dtype=float)
        if data.ndim != 2 or data.shape[1] != 5 or len(data) < 4:
            raise ValueError("至少需要 4 组 (u,v,x,y,z)")
        if not np.isfinite(data).all():
            raise ValueError("标定坐标必须有限")
        source, ts = _normalize(data[:, :2])
        target, tt = _normalize(data[:, 2:4])
        rows = []
        for (u, v), (x, y) in zip(source, target):
            rows.extend([[-u, -v, -1, 0, 0, 0, x*u, x*v, x],
                         [0, 0, 0, -u, -v, -1, y*u, y*v, y]])
        a = np.asarray(rows)
        if np.linalg.matrix_rank(a) < 8:
            raise ValueError("标定点退化，无法求单应")
        _, _, vh = np.linalg.svd(a, full_matrices=True)
        h = np.linalg.inv(tt) @ vh[-1].reshape(3, 3) @ ts
        h /= h[2, 2] if abs(h[2, 2]) > 1e-12 * np.linalg.norm(h) else np.linalg.norm(h)
        points = [dict(zip(("u", "v", "x", "y", "z"), map(float, row))) for row in data]
        result = cls(h, np.median(data[:, 4]), points)
        for point, error in zip(result.points, result.reprojection_error()):
            point["err_px"] = error
        return result

    @classmethod
    def load(cls, path):
        with Path(path).open(encoding="utf-8") as stream:
            data = json.load(stream)
        return cls(data["H"], data["z_table"], data["points"],
                   data.get("camera"), data.get("created_at"))

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        for point, error in zip(self.points, self.reprojection_error()):
            point["err_px"] = error
        data = dict(H=self.H.tolist(), z_table=self.z_table, points=self.points,
                    camera=self.camera, created_at=self.created_at)
        with path.open("w", encoding="utf-8") as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")

    def project(self, u: float, v: float) -> tuple[float, float]:
        return _apply(self.H, u, v)

    def unproject(self, x: float, y: float) -> tuple[float, float]:
        return _apply(self._inverse, x, y)

    def reprojection_error(self) -> list[float]:
        return [float(np.linalg.norm(np.asarray(self.unproject(p["x"], p["y"])) -
                                     [p["u"], p["v"]])) for p in self.points]

    def pixel_scale(self) -> tuple[float, float]:
        """标定像素质心处，图像 u/v 两轴的局部米/像素（雅可比列范数）。"""
        if not self.points:
            raise ValueError("没有标定点，无法确定局部比例位置")
        u, v = np.mean([[p["u"], p["v"]] for p in self.points], axis=0)
        x, y = self.project(u, v)
        denominator = self.H[2] @ [u, v, 1]
        jacobian = (self.H[:2, :2] - np.outer([x, y], self.H[2, :2])) / denominator
        return tuple(float(n) for n in np.linalg.norm(jacobian, axis=0))


def _report(mapping):
    errors = mapping.reprojection_error()
    for n, error in enumerate(errors, 1):
        print(f"第 {n} 点残差：{error:.3f} px")
        if error > 3:
            print(f"警告：第 {n} 点残差 {error:.1f} px，可能是点错了，建议重标")
    if len(mapping.points) <= 4:
        # 4 点恰好 8 个方程解 8 个自由度，残差恒为 0——它不能用来判断标定好坏。
        print("注意：4 点是最小解，残差恒为 0，看不出任何误差；"
              "建议用 --points 6 重标，多出的点才能检验。")
    elif errors and np.median(errors) > 2:
        print("残差中位数超过 2 px，建议重标")


def _manual(path):
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.reader(stream))
    if rows and [s.strip() for s in rows[0]] == ["u", "v", "x", "y", "z"]:
        rows = rows[1:]
    return [tuple(float(v) for v in row) for row in rows if row]


def _calibrate(args):
    if args.manual:
        mapping = TableMap.from_points(_manual(args.manual))
    else:
        if not args.port:
            raise ValueError("未指定 --port 时须使用 --manual CSV（离线 dry-run）")
        if args.points < 4:
            raise ValueError("至少需要 4 个点")
        import cv2
        from arm_io import ArmIO
        arm = ArmIO(port=args.port, dry_run=not bool(args.port))
        cap = None
        try:
            arm.connect()
            if args.release:
                arm.release()
            cap = cv2.VideoCapture(args.camera)
            if not cap.isOpened():
                raise ValueError("无法打开相机")
            window = "桌面标定"
            cv2.namedWindow(window)
            clicks = []
            pairs = []

            def clicked(event, u, v, flags, param):
                if event == cv2.EVENT_LBUTTONDOWN and not clicks:
                    clicks.append((u, v))

            cv2.setMouseCallback(window, clicked)
            while len(pairs) < args.points:
                print(f"把夹爪尖挪到第 {len(pairs)+1} 个点，然后点击画面（松力矩可用 --release）")
                while not clicks:
                    ok, frame = cap.read()
                    if not ok:
                        raise ValueError("相机读取失败")
                    cv2.imshow(window, frame)
                    if cv2.waitKey(20) & 0xff == 27:
                        raise ValueError("已取消标定")
                    if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                        raise ValueError("已关闭标定窗口")
                u, v = clicks.pop()
                x, y, z = arm.tcp()  # 每个点击只读一次当前 TCP。
                pairs.append((u, v, x, y, z))
            mapping = TableMap.from_points(pairs)
        finally:
            try:
                arm.close()
            finally:
                if cap is not None:
                    cap.release()
                cv2.destroyAllWindows()
    mapping.camera = args.camera
    _report(mapping)
    mapping.save(args.map)
    print(f"已保存：{args.map}")


def _check(args):
    import cv2
    mapping = TableMap.load(args.map)
    _report(mapping)
    cap = cv2.VideoCapture(args.camera)
    cursor = [None]
    window = "桌面映射检查（ESC退出）"
    try:
        if not cap.isOpened():
            raise ValueError("无法打开相机")
        cv2.namedWindow(window)

        def clicked(event, u, v, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN:
                cursor[0] = (u, v)
                x, y = mapping.project(u, v)
                print(f"像素 ({u}, {v}) → 桌面 ({x:.6f}, {y:.6f}) m")

        cv2.setMouseCallback(window, clicked)
        while True:
            ok, frame = cap.read()
            if not ok:
                raise ValueError("相机读取失败")
            for point in mapping.points:
                uv = tuple(round(v) for v in mapping.unproject(point["x"], point["y"]))
                cv2.circle(frame, uv, 5, (0, 255, 0), 2)
            if cursor[0] is not None:
                cv2.circle(frame, cursor[0], 5, (0, 0, 255), 2)
            cv2.imshow(window, frame)
            if cv2.waitKey(20) & 0xff == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


def main(argv=None):
    parser = argparse.ArgumentParser(description="相机 ↔ 桌面标定（底盘系，米）")
    sub = parser.add_subparsers(dest="command", required=True)
    for command in ("calibrate", "check", "project"):
        p = sub.add_parser(command)
        p.add_argument("--map", type=Path, default=DEFAULT_PATH, help="标定 JSON 路径")
        if command in ("calibrate", "check"):
            p.add_argument("--camera", type=int, default=2)
        if command == "calibrate":
            p.add_argument("--port")
            p.add_argument("--points", type=int, default=6,
                           help="标定点数（>=4；默认 6，多出的点用于检验残差）")
            p.add_argument("--release", action="store_true")
            p.add_argument("--manual", type=Path, help="离线 u,v,x,y,z CSV")
        if command == "project":
            p.add_argument("--u", type=float, required=True)
            p.add_argument("--v", type=float, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "calibrate":
            _calibrate(args)
        elif args.command == "check":
            _check(args)
        else:
            x, y = TableMap.load(args.map).project(args.u, args.v)
            print(f"({x:.6f}, {y:.6f}) m")
    except (ValueError, OSError, ImportError) as exc:
        parser.exit(1, f"错误：{exc}\n")


if __name__ == "__main__":
    main()

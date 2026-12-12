"""单应映射离线验收，不依赖相机或串口。"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from table_map import TableMap, main


class TestTableMap(unittest.TestCase):
    def setUp(self):
        self.h = np.array([[0.001, 0.0002, -0.6],
                           [-0.0001, 0.0008, -0.2],
                           [0.0002, -0.0001, 1.]])
        self.pixels = [(40, 30), (600, 50), (570, 440), (50, 420)]
        self.pairs = []
        for u, v in self.pixels:
            p = self.h @ [u, v, 1]
            self.pairs.append((u, v, p[0]/p[2], p[1]/p[2], 0.025))

    def test_known_h_and_roundtrip(self):
        mapping = TableMap.from_points(self.pairs)
        np.testing.assert_allclose(mapping.H / mapping.H[2, 2], self.h, atol=1e-12)
        self.assertLess(max(mapping.reprojection_error()), 0.5)
        for uv in self.pixels + [(320, 240), (100, 300)]:
            np.testing.assert_allclose(mapping.unproject(*mapping.project(*uv)), uv, atol=1e-6)

    def test_extra_points_expose_a_bad_click(self):
        """4 点是最小解、残差恒为 0；多点冗余才能看出哪个点标错了。"""
        extra = [(320, 240), (200, 380)]
        pairs = list(self.pairs)
        for u, v in extra:
            p = self.h @ [u, v, 1]
            pairs.append((u, v, p[0] / p[2], p[1] / p[2], 0.025))
        clean = TableMap.from_points(pairs)
        self.assertLess(max(clean.reprojection_error()), 0.5)

        u, v, x, y, z = pairs[5]
        pairs[5] = (u + 12.0, v - 9.0, x, y, z)      # 第 6 点偏了约 15 px
        errors = TableMap.from_points(pairs).reprojection_error()
        self.assertEqual(int(np.argmax(errors)), 5)
        self.assertGreater(errors[5], 5.0)

    def test_three_collinear(self):
        for pairs in (
            [(0, 0, 0, 0, 0), (1, 1, 1, 0, 0), (2, 2, 1, 1, 0), (0, 2, 0, 1, 0)],
            [(0, 0, 0, 0, 0), (1, 0, 1, 1, 0), (1, 1, 2, 2, 0), (0, 1, 0, 2, 0)],
        ):
            with self.subTest(pairs=pairs), self.assertRaises(ValueError):
                TableMap.from_points(pairs)

    def test_too_few_points(self):
        for count in range(4):
            with self.subTest(count=count), self.assertRaises(ValueError):
                TableMap.from_points(self.pairs[:count])

    def test_duplicate_points(self):
        for columns in ((0, 1), (2, 3)):
            pairs = np.array(self.pairs)
            pairs[1, list(columns)] = pairs[0, list(columns)]
            with self.subTest(columns=columns), self.assertRaises(ValueError):
                TableMap.from_points(pairs)

    def test_json_roundtrip(self):
        mapping = TableMap.from_points(self.pairs)
        mapping.camera = 2
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "nested" / "map.json"
            mapping.save(path)
            data = json.loads(path.read_text())
            self.assertEqual(set(data), {"H", "z_table", "points", "camera", "created_at"})
            self.assertEqual(set(data["points"][0]), {"u", "v", "x", "y", "z", "err_px"})
            restored = TableMap.load(path)
            np.testing.assert_array_equal(restored.H, mapping.H)
            self.assertEqual(restored.points, mapping.points)
            self.assertEqual(restored.z_table, 0.025)
            self.assertEqual(restored.camera, 2)
            self.assertEqual(restored.created_at, mapping.created_at)

    def test_pixel_scale_affine(self):
        pairs = [(u, v, 0.002*u-0.5, 0.003*v-0.2, 0.03) for u, v in self.pixels]
        np.testing.assert_allclose(TableMap.from_points(pairs).pixel_scale(), (0.002, 0.003), atol=1e-12)

    def test_pixel_scale_projective_jacobian(self):
        mapping = TableMap.from_points(self.pairs)
        center = np.mean(self.pixels, axis=0)
        eps = 0.001
        expected = []
        for offset in (np.array([eps, 0]), np.array([0, eps])):
            a = np.array(mapping.project(*(center + offset)))
            b = np.array(mapping.project(*(center - offset)))
            expected.append(np.linalg.norm(a-b)/(2*eps))
        np.testing.assert_allclose(mapping.pixel_scale(), expected, rtol=1e-8)

    def test_nonfinite_and_singular(self):
        pairs = np.array(self.pairs)
        pairs[0, 0] = float("nan")
        with self.assertRaises(ValueError):
            TableMap.from_points(pairs)
        with self.assertRaises(ValueError):
            TableMap(np.zeros((3, 3)), 0, [])

    def test_offline_cli(self):
        with tempfile.TemporaryDirectory() as folder:
            csv = Path(folder) / "points.csv"
            path = Path(folder) / "map.json"
            csv.write_text("u,v,x,y,z\n" + "\n".join(
                ",".join(map(str, pair)) for pair in self.pairs))
            main(["calibrate", "--manual", str(csv), "--map", str(path)])
            main(["project", "--u", "320", "--v", "240", "--map", str(path)])
            self.assertTrue(path.is_file())

    def test_import_no_camera_or_arm(self):
        code = "import sys; import table_map; assert 'cv2' not in sys.modules; assert 'arm_io' not in sys.modules"
        subprocess.run([sys.executable, "-c", code], check=True,
                       cwd=Path(__file__).resolve().parents[1])


if __name__ == "__main__":
    unittest.main()

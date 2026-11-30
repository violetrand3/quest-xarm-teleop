"""The colour-and-depth server's distance coding, and that the headset page decodes it with the same numbers."""

import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import lab_rgbd  # noqa: E402

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None


class DepthCodeTests(unittest.TestCase):
    @unittest.skipIf(np is None, "numpy not installed")
    def test_round_trip(self):
        z = np.array([0.0, 0.1, 0.5, 1.0, 2.0, 2.5, 9.0], dtype=np.float32)
        g = lab_rgbd.encode_depth(z, np)
        self.assertEqual(g[0], 0)  # none measured
        self.assertEqual(g[1], 24)  # nearer than NEAR: the first valid grey, never 0
        self.assertEqual(g[-1], 255)  # beyond FAR
        for zi, gi in zip(z[2:6], g[2:6]):
            self.assertLess(abs(lab_rgbd.decode_depth(float(gi)) - zi), 0.006)

    @unittest.skipIf(np is None, "numpy not installed")
    def test_recorded_depth_is_exact_millimetres(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("cv2 not installed")
        z = np.zeros((8, 16), dtype=np.uint16)
        z[2, 3], z[5, 9] = 437, 2890
        png = lab_rgbd.depth_png(z, 0.001, (16, 8), cv2, np)
        self.assertEqual(png[:4], b"\x89PNG")
        back = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED)
        self.assertEqual((back.dtype, back.shape), (np.uint16, (8, 16)))
        self.assertTrue((back == z).all())
        half = cv2.imdecode(np.frombuffer(lab_rgbd.depth_png(z, 0.0001, (16, 8), cv2, np), np.uint8), cv2.IMREAD_UNCHANGED)
        self.assertEqual((int(half[2, 3]), int(half[5, 9]), int(half[0, 0])), (44, 289, 0))  # other sensor units: still millimetres

    def test_page_uses_the_same_range(self):
        page = (ROOT / "scripts/web/headset.html").read_text()
        m = re.search(r"const DEPTH_NEAR = ([0-9.]+), DEPTH_FAR = ([0-9.]+);", page)
        self.assertIsNotNone(m)
        self.assertEqual((float(m.group(1)), float(m.group(2))), (lab_rgbd.NEAR, lab_rgbd.FAR))

    def test_camera_file(self):
        import json

        cam = json.loads((ROOT / "scripts/web/depth_camera.json").read_text())
        self.assertEqual(sorted(cam), ["cx", "cy", "focal", "pitch_deg", "roll_deg"])


if __name__ == "__main__":
    unittest.main()

"""摩擦拟合：合成数据验证配对 / 不配对两种模式，并检查面板能创建。"""

import csv
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from armhost.model import friction_fit as ff  # noqa: E402
from armhost.model.recorder import JFIELDS, header  # noqa: E402

N = 4
FC, FV = 0.12, 0.002


def _write(path: Path, gravity_on_j0: bool, seed: int = 0) -> None:
    rng = np.random.default_rng(seed)
    cols = header(N)
    with open(path, "w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(cols)
        for k in range(600):
            direction = 1 if k % 2 == 0 else -1
            v = direction * rng.uniform(3, 40)       # 速度要有足够跨度，否则 Fc / Fv 共线分不开
            q = rng.uniform(-30, 30, N)
            q[0] = 20.0 * direction * 0 + rng.uniform(-3, 3)      # 被测关节角很接近
            g = 1.5 * np.cos(np.radians(q[1])) if gravity_on_j0 else 0.0
            tau = g + FC * np.sign(v) + FV * v + rng.normal(0, 1e-3)
            row = {c: 0 for c in cols}
            row["arm_state"] = 9
            for j in range(N):
                row[f"J{j}_angle_deg"] = q[j]
                row[f"J{j}_velocity_dps"] = v if j == 0 else 0.0
                row[f"J{j}_torque_nm"] = tau if j == 0 else 0.0
                row[f"J{j}_torque_cmd_nm"] = 0.0
            w.writerow([row[c] for c in cols])


class TestFrictionFit(unittest.TestCase):
    def test_unpaired_without_gravity(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "a.csv"
            _write(p, gravity_on_j0=False)
            r = ff.fit([p], ff.FrictionOptions(joint=0, paired=False))
            self.assertAlmostEqual(r.fc, FC, delta=5e-3)
            self.assertAlmostEqual(r.fv, FV, delta=5e-4)

    def test_paired_cancels_gravity(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "a.csv"
            _write(p, gravity_on_j0=True)
            r = ff.fit([p], ff.FrictionOptions(joint=0, paired=True, pair_tol_deg=2.0))
            self.assertGreater(r.n_pairs, 3)
            self.assertAlmostEqual(r.fc, FC, delta=2e-2)

    def test_paired_needs_both_directions(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "a.csv"
            _write(p, gravity_on_j0=False)
            with self.assertRaises(ValueError):
                ff.fit([p], ff.FrictionOptions(joint=0, paired=True, pair_tol_deg=1e-6))


@unittest.skipUnless(os.environ.get("QT_QPA_PLATFORM") or True, "")
class TestPanel(unittest.TestCase):
    def test_panel_builds(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        app = QApplication.instance() or QApplication([])
        from armhost.ui.friction_panel import FrictionFitPanel
        p = FrictionFitPanel(6)
        self.assertEqual(p.joint.count(), 6)
        app.processEvents()


if __name__ == "__main__":
    unittest.main()

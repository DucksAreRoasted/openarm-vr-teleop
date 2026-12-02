"""Synthetic camera swaps and side-local configuration writes."""
import csv
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "script")]

from lib.accessory_gravity_fit import fit_accessory
from lib.gravity_yaml_io import load_params, write_params
from lib.pinocchio_gravity_id import KP_HOLD, analytical_static_regressor
from lib.urdf_arm_gravity import load_arm_model
from openarm_app.gravity_accessory import (
    AccessorySetup, prepare_accessory_refinement, save_accessory_settings, stage_accessory_config,
)

URDF = ROOT / "assets/v1.urdf"
TRAJ = [100, 110, 120, 131, 140, 200, 210, 220, 230,
        310, 321, 344, 342, 340, 350, 351, 352, 353]


def fixture(side, mass, com):
    arm = load_arm_model(str(URDF), side)
    rng = np.random.default_rng(42)
    bare, mounted = [], []
    t = 0.0
    for traj in TRAJ:
        goal = rng.uniform([-1.4, -1.5, -0.6, 0.2, -0.8, -0.5, -0.7],
                           [0.0, -0.1, 0.6, 1.9, 0.8, 0.5, 0.7])
        if side == "right":
            goal *= [-1, -1, -1, 1, -1, -1, -1]
        for sign in (1, -1):
            t += 1
            for rows, installed in ((bare, False), (mounted, True)):
                q = goal + sign * 0.01 + (0.025 if installed else 0)
                y = analytical_static_regressor(arm, q)[:, 24:28]
                baseline = y @ [0.7, -0.04, 0.08, 0.1]
                target = baseline + 0.1 + sign * 0.15
                if installed:
                    target += y @ np.r_[mass, mass * com]
                tau_g = 0.95 * baseline
                pd = (target - tau_g) / KP_HOLD
                for i in range(18):
                    row = dict(t=t+i*0.02, _side=side, plan_size=18, traj=traj,
                               ff_gain=0.95, approach=sign)
                    for j in range(7):
                        for name, value in (("q_cmd", goal[j]), ("q_meas", q[j]),
                                            ("dq", 0), ("dq_meas", 0), ("e", pd[j]),
                                            ("g_model", baseline[j]), ("tau_g", tau_g[j])):
                            row[f"{name}{j+1}"] = value
                    rows.append(row)
    return [{key: np.array([row[key] for row in rows]) for key in rows[0]} for rows in (bare, mounted)]


class AccessoryTests(unittest.TestCase):
    def test_recovers_mass_and_com_on_either_side(self):
        for side in ("left", "right"):
            com = np.array([0.012, 0.07 if side == "left" else -0.07, 0.04])
            bare, mounted = fixture(side, 0.18, com)
            result = fit_accessory(bare, mounted, side, URDF)
            self.assertAlmostEqual(result.mass, 0.18, places=6)
            np.testing.assert_allclose(result.com, com, atol=1e-6)
            self.assertEqual(result.pairs, 18)
            self.assertEqual(result.held_out, 7)
            self.assertLess(result.after, 1e-8)

    def test_reversed_logs_and_missing_direction_are_rejected(self):
        bare, mounted = fixture("left", 0.18, np.array([0.01, 0.07, 0.04]))
        with self.assertRaisesRegex(ValueError, "质量"):
            fit_accessory(mounted, bare, "left", URDF)
        mask = mounted["approach"] == 1
        with self.assertRaisesRegex(ValueError, "双向姿态不足"):
            fit_accessory(bare, {k: v[mask] for k, v in mounted.items()}, "left", URDF)

    def test_combined_fit_reuses_mounted_log_and_checks_collection_model(self):
        side = "left"
        com = np.array([0.012, 0.07, 0.04])
        bare, mounted = fixture(side, 0.18, com)
        arm = load_arm_model(str(URDF), side)

        def evaluate(data, urdf, config):
            params = load_params(config)
            q = np.column_stack([data[f"q_meas{j}"] for j in range(1, 8)])
            # Each hold has constant measured angles. Compute each unique row once.
            unique, index = np.unique(q, axis=0, return_inverse=True)
            y = np.array([analytical_static_regressor(arm, pose)[:, 24:28] for pose in unique])
            theta = np.array([0.7, -0.04, 0.08, 0.1])
            if params["left_wrist_camera_present"]:
                mass = params["left_wrist_camera_kg"]
                theta += np.r_[mass, mass * np.asarray(params["wrist_camera_offset_left"])]
            return (y @ theta)[index]

        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            config = folder / "gravity.yaml"
            write_params(config, {})
            setup = AccessorySetup.read(config, URDF, side, "can1", "1000000", "5000000")
            bare_log, mounted_log = folder / "bare.csv", folder / "mounted.csv"
            for path, data in ((bare_log, bare), (mounted_log, mounted)):
                with path.open("w", newline="") as handle:
                    writer = csv.writer(handle)
                    writer.writerow([key if key != "_side" else "side" for key in data])
                    writer.writerows(zip(*data.values()))
            with patch("lib.runtime_gravity_fit.runtime_gravity", side_effect=evaluate) as runtime:
                result, updates, report = prepare_accessory_refinement(setup, bare_log, mounted_log, side)
                self.assertEqual(runtime.call_count, 2)
                self.assertAlmostEqual(result.mass, 0.18, places=6)
                self.assertTrue(updates["left_wrist_camera_present"])
                self.assertIn("left_gravity_scale", updates)
                self.assertNotIn("right_gravity_scale", updates)
                self.assertTrue(any(row["accepted"] for row in report))
                self.assertEqual(config.read_bytes(), setup.original)
            with patch("lib.runtime_gravity_fit.runtime_gravity", side_effect=lambda *args: evaluate(*args) + 0.05):
                with self.assertRaisesRegex(ValueError, "采集模型不一致"):
                    prepare_accessory_refinement(setup, bare_log, mounted_log, side)

    def test_camera_switch_preserves_pending_pairs_and_other_arm(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "gravity.yaml"
            write_params(config, {"wrist_camera_kg": 0.12, "right_wrist_camera_kg": 0.2})
            setup = AccessorySetup.read(config, URDF, "left", "can1", "1000000", "5000000")
            staged = Path(directory) / "capture.yaml"
            stage_accessory_config(staged, setup, "left")
            self.assertFalse(load_params(staged)["left_wrist_camera_present"])
            self.assertTrue(load_params(config)["left_wrist_camera_present"])
            save_accessory_settings(config, setup.original, {"left_wrist_camera_present": False})
            current = AccessorySetup.read(config, URDF, "left", "can1", "1000000", "5000000")
            self.assertEqual(setup, current)
            with self.assertRaisesRegex(ValueError, "已被修改"):
                save_accessory_settings(config, setup.original, {"left_wrist_camera_kg": 0.18})
            save_accessory_settings(config, current.original, {"left_wrist_camera_kg": 0.18})
            params = load_params(config)
            self.assertEqual(params["left_wrist_camera_kg"], 0.18)
            self.assertEqual(params["right_wrist_camera_kg"], 0.2)
            self.assertTrue(params["right_wrist_camera_present"])


if __name__ == "__main__":
    unittest.main()

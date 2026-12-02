"""Profile routing and log selection without CAN access."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "script"))
import calibrate_gravity
from openarm_app.gravity_identify import latest_two_sided_log
from identify_gravity import identify_paired


class CalibrationProfileTests(unittest.TestCase):
    def test_cli_default_and_full_propagate_to_collector(self):
        for options, expected in (([], "quick"), (["--profile", "full"], "full")):
            with patch.object(sys, "argv", ["calibrate_gravity.py", *options]), \
                 patch.object(calibrate_gravity, "calibrate_runtime", return_value=0) as run:
                self.assertEqual(calibrate_gravity.main(), 0)
                self.assertEqual(run.call_args.args[1]["OPENARM_CALIB_PROFILE"], expected)

    def test_identification_ignores_quick_and_empty_logs(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for number, size in ((1, 32), (2, 18), (3, None), (4, 34)):
                path = folder / f"gravity_{number}.csv"
                with path.open("w", newline="") as handle:
                    writer = csv.writer(handle)
                    writer.writerow(["approach", "tau_g1", "ff_gain", "plan_size"])
                    if size is not None:
                        writer.writerow([1, 0, 1, size])
            self.assertEqual(latest_two_sided_log(folder).name, "gravity_4.csv")
            (folder / "gravity_4.csv").unlink()
            self.assertEqual(latest_two_sided_log(folder).name, "gravity_1.csv")
            (folder / "gravity_1.csv").unlink()
            self.assertIsNone(latest_two_sided_log(folder))

    def test_direct_identification_rejects_quick_log_before_writing(self):
        with self.assertRaisesRegex(ValueError, "完整采集"):
            identify_paired({"plan_size": np.array([18])}, SimpleNamespace())


if __name__ == "__main__":
    unittest.main()

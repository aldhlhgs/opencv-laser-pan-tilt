"""Offline calibration persistence checks. No camera or serial device is opened."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import main_laser_system as system


class CalibrationContextTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.file = Path(directory.name) / "calibration.json"
        self.enterContext(patch.object(system, "CALIB_FILE", str(self.file)))
        self.quad = np.float32([[10, 10], [210, 10], [210, 307], [10, 307]])
        self.size = (640, 480)
        self.model = system.PixelTPSModel()
        self.model.fit([{"px": [u, v], "angles": [80 + u / 30, 85 + v / 40]}
                        for u in (50, 100, 160) for v in (60, 190)])

    def test_matching_view_round_trip_and_mismatches(self):
        system.save_calib(self.quad, self.model, 1, self.size)
        self.assertTrue(system.load_calib(1, self.size)[3].is_ready())
        for camera, size in [(2, self.size), (1, (320, 240))]:
            result = system.load_calib(camera, size)
            self.assertIsNone(result[1])
            self.assertFalse(result[3].is_ready())
        changed = json.loads(self.file.read_text())
        changed["quad"][0][0] += 2
        self.file.write_text(json.dumps(changed))
        self.assertFalse(system.load_calib(1, self.size)[3].is_ready())

    def test_old_config_needs_recalibration_without_modifying_file(self):
        old_data = json.dumps({"quad": self.quad.tolist(),
                               "v5_preload_tps_model": self.model.to_dict()})
        self.file.write_text(old_data)
        self.assertFalse(system.load_calib(1, self.size)[3].is_ready())
        self.assertEqual(self.file.read_text(), old_data)

    def test_reset_and_new_corners_do_not_revive_old_weights(self):
        self.file.write_text(json.dumps({"unrelated": "preserve"}))
        system.save_calib(self.quad, self.model, 1, self.size)
        system.save_calib(self.quad + 1, None, 1, self.size)
        _, restored, _, empty = system.load_calib(1, self.size)
        np.testing.assert_array_equal(restored, self.quad + 1)
        self.assertFalse(empty.is_ready())
        system.save_calib(None, None, 1, self.size)
        self.assertEqual(json.loads(self.file.read_text()), {"unrelated": "preserve"})

    def test_invalid_weights_do_not_leave_partially_ready_model(self):
        system.save_calib(self.quad, self.model, 1, self.size)
        data = json.loads(self.file.read_text())
        data["v5_preload_tps_model"]["w_pitch"] = [1.0]
        self.file.write_text(json.dumps(data))
        self.assertFalse(system.load_calib(1, self.size)[3].is_ready())


if __name__ == "__main__":
    unittest.main()


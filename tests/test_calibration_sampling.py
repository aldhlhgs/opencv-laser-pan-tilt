"""Offline regression checks for camera sampling during tabletop calibration."""
import contextlib
import io
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

import main_laser_system as laser


class Clock:
    def __init__(self):
        self.now = 12.

    def perf_counter(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        if self.now > 22:
            raise AssertionError("calibration did not return within ten seconds")


class SamplingTests(unittest.TestCase):
    def observe(self, measurements, prev=None, flight=False, connected=True):
        clock = Clock()
        servo = Mock(connected=connected)
        servo.is_in_flight.return_value = flight
        grabber = Mock()
        grabber.read_latest.return_value = (None, clock.now, 7)
        data = iter(measurements)

        def read(seq, timeout):
            clock.sleep(0.08)
            obs = next(data, None)
            return (None, 0., seq) if obs is None else (obs, clock.now, seq + 1)

        grabber.wait_next_frame.side_effect = read
        with patch.object(laser, "time", clock), patch.object(
            laser, "detect_shapes_and_laser",
            side_effect=lambda xy, *_: ([], {"px": xy}, None),
        ):
            point, _ = laser.wait_settled_laser_point(
                servo, grabber, (), None, None, (), prev_px=prev,
            )
        return point

    def test_reader_timeout_does_not_return_previous_frame(self):
        grabber = object.__new__(laser.LatestFrameGrabber)
        grabber.lock = threading.Lock()
        grabber.frame = np.zeros((1, 1, 3), np.uint8)
        grabber.timestamp, grabber.seq = 2., 8
        frame, _, seq = grabber.wait_next_frame(8, timeout=0.)
        self.assertIsNone(frame)
        self.assertEqual(seq, 8)

    def test_no_sample_for_moving_spot_at_deadline(self):
        self.assertIsNone(self.observe([(3. * n, 10.) for n in range(40)]))

    def test_motion_command_needs_an_observed_displacement(self):
        self.assertIsNone(self.observe([(30., 40.)] * 40, prev=(30., 40.)))

    def test_three_stable_new_frames_yield_sample(self):
        self.assertEqual(self.observe([(30., 40.)] * 40, prev=(12., 34.)), (30., 40.))

    def test_disconnected_or_stuck_worker_returns(self):
        for connected in (False, True):
            with self.subTest(connected=connected):
                self.assertIsNone(self.observe([], flight=True, connected=connected))

    def test_samples_record_clamped_commands(self):
        servo = laser.PreloadAntiBacklashServo()
        servo.connected = True
        servo.set_target(163., 158.)
        model = Mock(latency_s=0.35)
        model.fit.return_value = 0.02

        def measure(*args, **kwargs):
            y, p = servo.get_target()
            return (10.*y, 10.*p), 0.35

        with patch.object(laser, "wait_settled_laser_point", side_effect=measure), contextlib.redirect_stdout(io.StringIO()):
            samples = laser.run_preload_12pt_calibration(servo, None, (), None, None, (), model)
        self.assertGreaterEqual(len(samples), 6)
        for item in samples:
            np.testing.assert_allclose(item["angles"], np.array(item["px"]) / 10)
        self.assertEqual(len(samples), len({tuple(s["angles"]) for s in samples}))


if __name__ == "__main__":
    unittest.main()

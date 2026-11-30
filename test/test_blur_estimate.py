#!/usr/bin/env python3
"""Tests of scripts/acceptance/blur_estimate.py on a synthetic session folder
(per-frame visible, odom and imu_um7 yaml as the capture writes them; no images)."""
import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, '..', 'scripts', 'acceptance', 'blur_estimate.py')
sys.path.insert(0, os.path.dirname(SCRIPT))
import blur_estimate  # noqa: E402

# frame: (exposure ns, odom forward speed m/s, odom yaw rate rad/s, IMU yaw rate rad/s);
# None = no odom / no imu_um7 yaml
FRAMES = {
    '0000010': (100000000, 0.5, 0.2, 0.05),    # night, straight: 17.79 yaw (IMU, not the odometry's) + 5.00 px
    '0000011': (468000, 1.0, 0.0, 0.0),        # day, sub-millisecond exposure (468000 ns, not 468 ms)
    '0000012': (5000000, 0.0, 0.3, None),      # turning, no IMU sample: odometry yaw 0.005 * 0.3 * 3558.25 px
    '0000013': (50000000, 0.01, 0.15, 0.0),    # stopped (the IMU says it does not turn)
    '0000014': (50000000, None, None, 0.1),    # no odometry for this frame
}


def write_session(root):
    for d in ('visible', 'odom', 'imu_um7'):
        os.makedirs(os.path.join(root, d))
    for name, (exp, v, w, w_imu) in FRAMES.items():
        with open(os.path.join(root, 'visible', name + '.yaml'), 'w') as f:
            f.write('exposure_time: %d\ngain: 12.0\nimg_name: \'%s\'\n' % (exp, name))
        if v is not None:
            with open(os.path.join(root, 'odom', name + '.yaml'), 'w') as f:
                f.write('twist:\n  twist:\n    angular: {x: 0.0, y: 0.0, z: %r}\n'
                        '    linear: {x: %r, y: 0.0, z: 0.0}\n' % (-w, v))   # sign must not matter
        if w_imu is not None:
            with open(os.path.join(root, 'imu_um7', name + '.yaml'), 'w') as f:
                f.write('angular_velocity:\n  x: 0.01\n  y: -0.02\n  z: %r\nheader:\n  frame_id: imu_link\n' % w_imu)


class TestBlurEstimate(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.session = os.path.join(self.tmp.name, 'mult_test')
        write_session(self.session)

    def tearDown(self):
        self.tmp.cleanup()

    def test_per_frame_blur(self):
        rows, skipped = blur_estimate.estimate(self.session, depth=8.0)
        by = {r['frame']: r for r in rows}
        self.assertEqual(sorted(by), ['0000010', '0000011', '0000012', '0000013'])
        self.assertEqual(skipped, {'no exposure': 0, 'no odometry': 1})
        r = by['0000010']
        self.assertAlmostEqual(r['exposure_ms'], 100.0)
        self.assertAlmostEqual(r['blur_yaw_px'], 0.1 * 0.05 * 3558.25)
        self.assertAlmostEqual(r['blur_forward_px'], 0.1 * 0.5 * 800 / 8.0)
        self.assertAlmostEqual(r['blur_px'], 17.79125 + 5.0)
        self.assertEqual((r['motion'], r['yaw_source']), ('straight', 'imu'))
        self.assertAlmostEqual(by['0000011']['exposure_ms'], 0.468)
        self.assertAlmostEqual(by['0000011']['blur_px'], 0.000468 * 1.0 * 800 / 8.0)
        self.assertEqual((by['0000012']['motion'], by['0000012']['yaw_source']), ('turning', 'odom'))
        self.assertAlmostEqual(by['0000012']['blur_px'], 0.005 * 0.3 * 3558.25)
        self.assertEqual((by['0000013']['motion'], by['0000013']['yaw_source']), ('stopped', 'imu'))

    def test_depth_and_step(self):
        rows, _ = blur_estimate.estimate(self.session, depth=4.0, step=2)
        self.assertEqual([r['frame'] for r in rows], ['0000010', '0000012'])
        self.assertAlmostEqual(rows[0]['blur_forward_px'], 0.1 * 0.5 * 800 / 4.0)

    def test_command_line_csv(self):
        out = os.path.join(self.tmp.name, 'blur.csv')
        r = subprocess.run([sys.executable, SCRIPT, self.session, '--csv', out], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('4 frames', r.stdout)
        self.assertIn('no odometry 1', r.stdout)
        self.assertIn('yaw rate from the UM7 IMU for 3 frames, from the odometry for 1', r.stdout)
        self.assertIn('only as good as the wheel encoders', r.stdout)
        for cls in ('stopped', 'straight', 'turning', 'all'):
            self.assertRegex(r.stdout, r'\n%s +\d' % cls)
        with open(out) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(list(rows[0]), blur_estimate.COLUMNS)
        self.assertAlmostEqual(float(rows[0]['blur_px']), 22.7912, places=3)

    def test_empty_session(self):
        empty = os.path.join(self.tmp.name, 'empty')
        os.makedirs(os.path.join(empty, 'visible'))
        r = subprocess.run([sys.executable, SCRIPT, empty], capture_output=True, text=True)
        self.assertEqual(r.returncode, 1)
        self.assertIn('no frame with exposure and odometry', r.stdout)


if __name__ == '__main__':
    unittest.main()

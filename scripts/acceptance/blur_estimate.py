#!/usr/bin/env python3
"""Offline motion-blur estimate of the visible (Basler) frames of a stored session.

    blur_estimate.py <session_dir> [--depth 8] [--step 1] [--fx 3558.25] [--csv out.csv]

The blur is predicted, not measured on the pixels: from the exposure time each
frame stores (visible/<frame>.yaml exposure_time, ns) and the robot's motion
paired to that frame:
- yaw rate: the UM7 IMU, imu_um7/<frame>.yaml angular_velocity.z (imu_link,
  aligned with base_link); the odometry's angular.z only for a frame without it;
- forward speed: the wheel odometry, odom/<frame>.yaml twist.twist.linear.x
  (/odometry/combined). It is only as good as the wheel encoders: the left one
  under-counts intermittently from ~6-8 min into a drive (found 2026-11-30),
  and then the forward speed is too low (~half) and so is the forward term.

    blur [px] = exposure * (|yaw rate| * fx + |forward speed| * (W/2) / depth)

- yaw: the whole image moves sideways at fx * yaw rate px/s;
- forward motion: a point at the given depth seen at the left or right image
  edge (W/2 = 800 px from the centre) moves outwards at (W/2) * v / depth px/s;
  zero at the image centre, more for nearer points.
fx defaults to 3558.25 px, the intrinsic calibration of the visible camera
(multispectral_acquire conf/visible_params.yaml; 1600 px wide = 25.3 deg).

Summary by motion: stopped (|v| < 0.05 m/s and |yaw rate| < 0.1 rad/s),
straight (|yaw rate| < 0.1 rad/s) and turning. --csv writes one row per frame
(yaw_source: imu or odom).
Needs only numpy and yaml.
"""
import argparse
import csv
import glob
import os
import re
import sys

import numpy as np
import yaml

try:
    Loader = yaml.CSafeLoader
except AttributeError:
    Loader = yaml.SafeLoader

FX_PX = 3558.25        # visible camera intrinsic calibration (conf/visible_params.yaml of multispectral_acquire)
WIDTH_PX = 1600        # Basler acA1600-60gc image width
STOPPED_MPS = 0.05     # below this forward speed (and not turning) the robot is stopped
TURNING_RPS = 0.1      # yaw rate from which a frame counts as turning (~6 deg/s)
COLUMNS = ['frame', 'exposure_ms', 'gain', 'speed_mps', 'yaw_rate_rps', 'yaw_source', 'blur_yaw_px',
           'blur_forward_px', 'blur_px', 'motion']


def load(path):
    try:
        with open(path) as f:
            return yaml.load(f, Loader=Loader)
    except (OSError, yaml.YAMLError):
        return None


def motion_class(speed, yaw_rate):
    if abs(yaw_rate) >= TURNING_RPS:
        return 'turning'
    return 'straight' if abs(speed) >= STOPPED_MPS else 'stopped'


def imu_yaw_rate(session, name):
    """angular_velocity.z [rad/s] of the UM7 sample paired to the frame, or None."""
    imu = load(os.path.join(session, 'imu_um7', name + '.yaml')) or {}
    try:
        return float(imu['angular_velocity']['z'])
    except (KeyError, TypeError, ValueError):
        return None


def estimate(session, depth=8.0, step=1, fx=FX_PX, width=WIDTH_PX):
    """Per-frame rows (dicts with COLUMNS) and the counts of frames skipped
    because their exposure or odometry is missing."""
    names = sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(session, 'visible', '*.yaml'))
                   if re.match(r'^\d+$', os.path.basename(p)[:-5]))
    rows, skipped = [], {'no exposure': 0, 'no odometry': 0}
    for name in names[::step]:
        vis = load(os.path.join(session, 'visible', name + '.yaml')) or {}
        exp_ns = vis.get('exposure_time')
        if not isinstance(exp_ns, (int, float)) or exp_ns <= 0:
            skipped['no exposure'] += 1
            continue
        odom = load(os.path.join(session, 'odom', name + '.yaml')) or {}
        tw = (odom.get('twist') or {}).get('twist') or {}
        try:
            v, w_odom = float(tw['linear']['x']), float(tw['angular']['z'])
        except (KeyError, TypeError, ValueError):
            skipped['no odometry'] += 1
            continue
        w = imu_yaw_rate(session, name)
        yaw_source = 'imu' if w is not None else 'odom'
        if w is None:
            w = w_odom
        t = exp_ns * 1e-9                       # exposure_time is in ns
        b_yaw = t * abs(w) * fx
        b_fwd = t * abs(v) * (width / 2.0) / depth
        gain = vis.get('gain')
        rows.append({'frame': name, 'exposure_ms': t * 1e3, 'gain': gain if gain is not None else -1,
                     'speed_mps': v, 'yaw_rate_rps': w, 'yaw_source': yaw_source, 'blur_yaw_px': b_yaw,
                     'blur_forward_px': b_fwd,
                     'blur_px': b_yaw + b_fwd, 'motion': motion_class(v, w)})
    return rows, skipped


def summary(rows):
    """Text lines: exposure, then blur per motion class and over all frames."""
    exp = np.array([r['exposure_ms'] for r in rows])
    out = ['exposure ms: min %.2f med %.2f p90 %.2f max %.2f' % (exp.min(), np.median(exp),
                                                                  np.percentile(exp, 90), exp.max()),
           '%-9s %6s %8s %8s %8s %9s %8s %8s %6s %6s' % ('motion', 'frames', 'exp_ms', 'yaw_px', 'fwd_px',
                                                         'blur_med', 'p90', 'max', '>2px', '>5px')]
    for cls in ('stopped', 'straight', 'turning', 'all'):
        sel = [r for r in rows if cls == 'all' or r['motion'] == cls]
        if not sel:
            out.append('%-9s %6d' % (cls, 0))
            continue
        b = np.array([r['blur_px'] for r in sel])
        out.append('%-9s %6d %8.1f %8.1f %8.1f %9.1f %8.1f %8.1f %5.0f%% %5.0f%%' % (
            cls, len(sel), np.median([r['exposure_ms'] for r in sel]), np.median([r['blur_yaw_px'] for r in sel]),
            np.median([r['blur_forward_px'] for r in sel]), np.median(b), np.percentile(b, 90), b.max(),
            100.0 * np.mean(b > 2), 100.0 * np.mean(b > 5)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session', help='session folder (visible/ and odom/ per-frame yaml)')
    ap.add_argument('--depth', type=float, default=8.0, help='scene depth for the forward-motion term [m] (8)')
    ap.add_argument('--step', type=int, default=1, help='use every n-th visible frame (1 = all)')
    ap.add_argument('--fx', type=float, default=FX_PX, help='focal length [px] (%.2f)' % FX_PX)
    ap.add_argument('--csv', default='', help='write one row per frame to this file')
    a = ap.parse_args(argv)
    if a.depth <= 0 or a.step < 1:
        ap.error('--depth must be > 0 and --step >= 1')
    rows, skipped = estimate(a.session, a.depth, a.step, a.fx)
    print('session %s: %d frames (every %d), fx %.1f px, depth %.1f m%s' % (
        os.path.basename(os.path.normpath(a.session)), len(rows), a.step, a.fx, a.depth,
        ''.join(', %s %d' % kv for kv in skipped.items() if kv[1])))
    if not rows:
        print('no frame with exposure and odometry')
        return 1
    n_imu = sum(r['yaw_source'] == 'imu' for r in rows)
    print('yaw rate from the UM7 IMU for %d frames, from the odometry for %d' % (n_imu, len(rows) - n_imu))
    print('forward speed from the wheel odometry: only as good as the wheel encoders (a left encoder that '
          'under-counts makes it and the forward term too low)')
    for line in summary(rows):
        print(line)
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=COLUMNS)
            wr.writeheader()
            for r in rows:
                wr.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
        print('per-frame rows: %s' % a.csv)
    return 0


if __name__ == '__main__':
    sys.exit(main())

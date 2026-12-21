#!/usr/bin/env python3
"""Tests of scripts/ptp/wait_clock_sync.sh with a stub clock_state.sh beside a copy of it (see README.md): the PTP use
goes on whatever the state, `--require` (slam / autonomy units) refuses a clock years off and starts on a plausible one.
"""
import os
import shutil
import subprocess
import tempfile
import threading
import time
import unittest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'ptp', 'wait_clock_sync.sh')


class TestWaitClockSync(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.script = os.path.join(self.tmp, 'wait_clock_sync.sh')
        shutil.copy(SCRIPT, self.script)
        self.state = os.path.join(self.tmp, 'state')
        stub = os.path.join(self.tmp, 'clock_state.sh')
        with open(stub, 'w') as f:           # prints the state in $STUB_STATE, exit 1 for invalid (as the real one)
            f.write('#!/bin/sh\ns=$(cat "%s")\necho "$s"\n[ "$s" = invalid ] && exit 1\nexit 0\n' % self.state)
        os.chmod(stub, 0o755)
        self.out = os.path.join(self.tmp, 'husky_time_state')

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_it(self, state, *args, **env):
        with open(self.state, 'w') as f:
            f.write(state)
        e = dict(os.environ, STATE_FILE=self.out, **{k: str(v) for k, v in env.items()})
        return subprocess.run(['bash', self.script] + list(args), env=e, capture_output=True, text=True, timeout=30)

    def test_require_synchronised_starts_at_once(self):
        t = time.monotonic()
        r = self.run_it('ntp_synced', '--require')
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertLess(time.monotonic() - t, 2.0)
        self.assertFalse(os.path.exists(self.out))              # the PTP state file is ptp_phc2sys's

    def test_require_refuses_a_clock_years_off(self):
        r = self.run_it('invalid', '--require', REQUIRE_WAIT=0)
        self.assertEqual(r.returncode, 1)
        self.assertIn('CLOCK NOT SET', r.stdout)
        self.assertIn('lab cable (NTP)', r.stdout)
        self.assertIn('sudo date -u -s', r.stdout)

    def test_require_starts_on_a_plausible_clock_with_a_warning(self):
        r = self.run_it('rtc_plausible', '--require', REQUIRE_WAIT=0)
        self.assertEqual(r.returncode, 0)
        self.assertIn('WARNING: clock not synchronised', r.stdout)

    def test_require_waits_for_the_time(self):
        def synced():
            with open(self.state, 'w') as f:
                f.write('ntp_synced')
        threading.Timer(2.5, synced).start()
        r = self.run_it('invalid', '--require', REQUIRE_WAIT=20)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn('clock synchronised', r.stdout)

    def test_ptp_goes_on_whatever_the_state(self):
        r = self.run_it('invalid', MAX_NTP_WAIT=0)
        self.assertEqual(r.returncode, 0)
        with open(self.out) as f:
            self.assertTrue(f.read().startswith('invalid '))
        r = self.run_it('ntp_synced')
        self.assertEqual(r.returncode, 0)
        with open(self.out) as f:
            self.assertTrue(f.read().startswith('ntp_synced '))


if __name__ == '__main__':
    unittest.main()

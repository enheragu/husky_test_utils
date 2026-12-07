#!/usr/bin/env python3
"""Tests of scripts/system/husky_safe_shutdown.sh with stubbed sudo, systemctl,
rostopic, rosservice, sync and logger first on PATH (see README.md).

The stubs log every call. The sudo stub only accepts the exact commands of the
husky_manager sudoers rules (like the real sudoers), so a wrong command line in
the script fails the test, and nothing is ever stopped or powered off for real.
"""
import os
import shutil
import subprocess
import tempfile
import threading
import time
import unittest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'system',
                      'husky_safe_shutdown.sh')
# The power-off path runs only in a container, where a mistake in the stubs
# cannot power off the machine running the tests.
IN_CONTAINER = os.path.exists('/.dockerenv')

STUBS = {
    # Accepts only the sudoers commands; everything else is "not allowed".
    'sudo': r'''
echo "$(date +%s.%N) sudo $*" >> "$STUB_LOG"
[ "$1" = -n ] || { echo "sudo: stub requires -n" >&2; exit 1; }
shift
if [ -n "${STUB_SUDO_FAIL:-}" ]; then echo "sudo: a password is required" >&2; exit 1; fi
case "$*" in
  "/usr/bin/systemctl stop autonomy.service"|\
  "/usr/bin/systemctl stop slam.service"|\
  "/usr/bin/systemctl stop multispectral_cameras.service"|\
  "/usr/bin/systemctl stop fisheye_cameras.service"|\
  "/usr/bin/systemctl stop sensors.service")
     sleep "${STUB_STOP_DELAY:-0.2}"; echo inactive > "$STUB_STATE/$3"
     echo "$(date +%s.%N) stopped $3" >> "$STUB_LOG"; exit 0 ;;
  "/usr/sbin/shutdown -h now")
     echo "$(date +%s.%N) POWEROFF" >> "$STUB_LOG"; exit 0 ;;
esac
echo "Sorry, user administrator is not allowed to execute '$*'" >&2; exit 1
''',
    'systemctl': r'''
echo "$(date +%s.%N) systemctl $*" >> "$STUB_LOG"
if [ "$1" = is-active ]; then
  s=$(cat "$STUB_STATE/$2" 2>/dev/null || echo active); echo "$s"; [ "$s" = active ]; exit
fi
echo "systemctl stub: only is-active without sudo" >&2; exit 1
''',
    'rostopic': r'''
if [ "$1" = list ]; then [ -z "${STUB_MASTER_DOWN:-}" ] && { echo /rosout; exit 0; }
  echo "ERROR: Unable to communicate with master!" >&2; exit 1; fi
echo "$(date +%s.%N) rostopic $*" >> "$STUB_LOG"   # must never publish
exit 1
''',
    'rosservice': r'''
if [ "$1" = list ]; then
  for rig in ${STUB_RIGS-Multispectral Fisheye}; do echo "/$rig/recording_control/set_recording"; done; exit 0
fi
if [ "$1" = call ]; then echo "$(date +%s.%N) call $2 $3 $4" >> "$STUB_LOG"; echo "success: True"; echo 'message: "recording OFF"'; exit 0; fi
exit 1
''',
    'sync': 'echo "$(date +%s.%N) sync" >> "$STUB_LOG"',
    'logger': 'exit 0',
}


class TestSafeShutdown(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='safe_shutdown_')
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.bin = os.path.join(self.tmp, 'bin')
        self.state = os.path.join(self.tmp, 'state')
        self.root = os.path.join(self.tmp, 'images_eeha')
        for d in (self.bin, self.state, self.root):
            os.makedirs(d)
        for name, body in STUBS.items():
            p = os.path.join(self.bin, name)
            with open(p, 'w') as f:
                f.write('#!/bin/bash\n' + body)
            os.chmod(p, 0o755)
        self.log = os.path.join(self.tmp, 'calls.log')
        open(self.log, 'w').close()
        self.env = dict(os.environ, PATH=self.bin + ':/usr/bin:/bin', STUB_LOG=self.log,
                        STUB_STATE=self.state, ROS_MASTER_URI='http://127.0.0.1:1',
                        HUSKY_SETUP_SH='/nonexistent', LOCK_FILE=os.path.join(self.tmp, 'lock'),
                        # only the fake recorder of this test: never a rosbag of the machine running it
                        ROSBAG_PATTERN=os.path.join(self.tmp, 'rosbag/record'))

    def session(self, name='mult_27-11-2026_10h00m', age_s=0):
        d = os.path.join(self.root, name, 'visible')
        os.makedirs(d)
        if age_s:
            t = time.time() - age_s
            os.utime(d, (t, t))
            os.utime(os.path.dirname(d), (t, t))
        return d

    def run_script(self, *args, env=None, timeout=60):
        e = dict(self.env, **(env or {}))
        t0 = time.monotonic()
        p = subprocess.run(['bash', SCRIPT, '--dataset-root', self.root] + list(args), env=e,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                           timeout=timeout)
        return p.returncode, p.stdout, time.monotonic() - t0

    def calls(self):
        with open(self.log) as f:
            return [line.split(' ', 1)[1].strip() for line in f if line.strip()]

    def writer(self, folder, duration, period=0.3):
        stop = threading.Event()

        def run():
            i, t_end = 0, time.monotonic() + duration
            while not stop.is_set() and time.monotonic() < t_end:
                open(os.path.join(folder, '%07d.png' % i), 'w').close()
                i += 1
                time.sleep(period)
        t = threading.Thread(target=run, daemon=True)
        t.start()
        self.addCleanup(stop.set)
        return t

    # ------------------------------------------------------------------------
    def test_no_poweroff_waits_for_quiet_then_stops_in_order(self):
        folder = self.session()
        self.writer(folder, 2.5)  # buffers still flushing after recording OFF
        rc, out, dt = self.run_script('--no-poweroff', '--quiet-secs', '1', '--max-wait', '15')
        self.assertEqual(rc, 0, out)
        self.assertGreater(dt, 2.0 + 1.0, 'did not wait for the files to settle')
        self.assertIn('no new files for', out)
        self.assertIn('mult_27-11-2026_10h00m', out)
        calls = self.calls()
        offs = [c for c in calls if c.startswith('call ')]
        self.assertEqual(sorted(offs), [
            'call /Fisheye/recording_control/set_recording data: false',
            'call /Multispectral/recording_control/set_recording data: false'])
        self.assertFalse([c for c in calls if c.startswith('rostopic ')], 'must never publish the topic')
        stops = [c for c in calls if c.startswith('sudo')]
        self.assertEqual(stops[0], 'sudo -n /usr/bin/systemctl stop autonomy.service')
        self.assertEqual(sorted(stops[1:4]), ['sudo -n /usr/bin/systemctl stop fisheye_cameras.service',
                                              'sudo -n /usr/bin/systemctl stop multispectral_cameras.service',
                                              'sudo -n /usr/bin/systemctl stop slam.service'])
        self.assertEqual(stops[4:], ['sudo -n /usr/bin/systemctl stop sensors.service'])
        self.assertNotIn('POWEROFF', calls)
        order = lambda prefix: max(i for i, c in enumerate(calls) if c.startswith(prefix))  # noqa: E731
        first = lambda prefix: min(i for i, c in enumerate(calls) if c.startswith(prefix))  # noqa: E731
        # autonomy -> recording off -> cameras and SLAM -> sensors -> sync
        self.assertLess(order('stopped autonomy'), first('call '))
        self.assertLess(order('stopped slam'), first('sudo -n /usr/bin/systemctl stop sensors'))
        self.assertLess(order('call '), first('sudo -n /usr/bin/systemctl stop multi'))
        self.assertLess(order('stopped multispectral'), first('sudo -n /usr/bin/systemctl stop sensors'))
        self.assertLess(order('stopped fisheye'), first('sudo -n /usr/bin/systemctl stop sensors'))
        self.assertLess(order('stopped sensors'), first('sync'))
        self.assertIn('everything stopped cleanly', out)
        self.assertEqual([line.split('[STEP] ')[1] for line in out.splitlines() if '[STEP] ' in line],
                         ['Stop the autonomy', 'Recording off', 'Wait for the last files',
                          'Stop the cameras and the SLAM', 'Close the rosbags', 'Stop the sensors',
                          'Write everything to disk'])

    def test_bounded_wait_when_files_keep_coming(self):
        folder = self.session()
        self.writer(folder, 30, period=0.2)
        rc, out, dt = self.run_script('--no-poweroff', '--quiet-secs', '3', '--max-wait', '3')
        self.assertEqual(rc, 2, out)
        self.assertIn('still being written after 3s', out)
        self.assertLess(dt, 15)
        self.assertIn('sync', self.calls())

    def test_poweroff_uses_exact_sudoers_command(self):
        if not IN_CONTAINER:
            self.skipTest('power-off path only exercised inside the test container')
        self.session(age_s=3600)  # nothing recent: no wait
        rc, out, dt = self.run_script()
        self.assertEqual(rc, 0, out)
        self.assertIn('no session folder written in the last 10 min', out)
        calls = self.calls()
        self.assertEqual(calls[-2:], ['sudo -n /usr/sbin/shutdown -h now', 'POWEROFF'])
        self.assertLess(calls.index('sync'), calls.index('sudo -n /usr/sbin/shutdown -h now'))

    def test_sudo_denied_never_prompts_and_reports(self):
        self.session(age_s=3600)
        rc, out, _ = self.run_script('--no-poweroff', env={'STUB_SUDO_FAIL': '1'})
        self.assertEqual(rc, 2, out)
        self.assertIn('stop failed (exit 1): sudo: a password is required', out)
        self.assertIn('sync', self.calls())
        if IN_CONTAINER:
            rc, out, _ = self.run_script(env={'STUB_SUDO_FAIL': '1'})
            self.assertEqual(rc, 3, out)
            self.assertIn('power-off failed', out)
            self.assertNotIn('POWEROFF', self.calls())

    def test_master_down_and_inactive_units(self):
        self.session()
        for u in ('autonomy.service', 'multispectral_cameras.service', 'fisheye_cameras.service', 'slam.service',
                  'sensors.service'):
            with open(os.path.join(self.state, u), 'w') as f:
                f.write('inactive\n')
        rc, out, dt = self.run_script('--no-poweroff', '--quiet-secs', '1', env={'STUB_MASTER_DOWN': '1'})
        self.assertEqual(rc, 2, out)
        self.assertIn('not reachable', out)
        self.assertIn('nothing to stop', out)
        self.assertFalse([c for c in self.calls() if c.startswith(('sudo', 'call '))])
        self.assertLess(dt, 20)

    def test_dry_run_changes_nothing(self):
        self.session()
        rc, out, _ = self.run_script('--dry-run')
        self.assertEqual(rc, 0, out)
        self.assertIn('[dry-run] would run: sudo -n /usr/bin/systemctl stop sensors.service', out)
        self.assertFalse([c for c in self.calls() if c.split()[0] in ('sudo', 'pub', 'sync', 'POWEROFF')])
        # without a ROS environment a dry run must not source husky_setup.sh (it mounts the disk)
        marker = os.path.join(self.tmp, 'sourced')
        setup = os.path.join(self.tmp, 'husky_setup.sh')
        with open(setup, 'w') as f:
            f.write('touch %s\n_husky_check_setup() { :; }\n' % marker)
        rc, out, _ = self.run_script('--dry-run', env={'ROS_MASTER_URI': '', 'HUSKY_SETUP_SH': setup})
        self.assertEqual(rc, 0, out)
        self.assertIn('[dry-run] no ROS environment', out)
        self.assertFalse(os.path.exists(marker))

    def recorder(self, on_int):
        """Fake `rosbag record` process (bash script) that runs `on_int` on SIGINT."""
        path = os.path.join(self.tmp, 'rosbag', 'record')
        os.makedirs(os.path.dirname(path))
        with open(path, 'w') as f:
            f.write('#!/bin/bash\ntrap \'%s\' INT\necho ready\nwhile :; do sleep 0.1; done\n' % on_int)
        os.chmod(path, 0o755)
        p = subprocess.Popen([path, '-O', 'slam.bag'], env=self.env, stdout=subprocess.PIPE)
        self.addCleanup(p.stdout.close)
        self.addCleanup(p.wait)
        self.addCleanup(p.kill)
        p.stdout.readline()
        return p

    def test_rosbag_closed_before_the_sensors_stop(self):
        self.session(age_s=3600)
        p = self.recorder('sleep 1; echo "$(date +%s.%N) bag closed" >> "$STUB_LOG"; exit 0')
        threading.Thread(target=p.wait, daemon=True).start()      # reap it, as its shell would
        rc, out, _ = self.run_script('--dry-run')
        self.assertIn('[dry-run] would close the rosbag recorders with SIGINT: %d' % p.pid, out)
        self.assertIsNone(p.poll())
        rc, out, _ = self.run_script('--no-poweroff')
        self.assertEqual(rc, 0, out)
        self.assertIn('rosbags closed in', out)
        calls = self.calls()
        self.assertLess(calls.index('bag closed'), calls.index('sudo -n /usr/bin/systemctl stop sensors.service'))

    def test_bounded_wait_for_a_stuck_rosbag(self):
        self.session(age_s=3600)
        self.recorder(':')
        rc, out, dt = self.run_script('--no-poweroff', env={'BAG_TIMEOUT': '2'})
        self.assertEqual(rc, 2, out)
        self.assertIn('rosbag still recording after 2s', out)
        self.assertIn('stopped sensors.service', self.calls())
        self.assertLess(dt, 15)

    def test_second_instance_refused(self):
        self.session(age_s=3600)
        e = dict(self.env, STUB_STOP_DELAY='3')
        first = subprocess.Popen(['bash', SCRIPT, '--no-poweroff', '--dataset-root', self.root], env=e,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
        time.sleep(1.0)
        rc, out, _ = self.run_script('--no-poweroff')
        self.assertEqual(rc, 4, out)
        self.assertIn('another husky_safe_shutdown is running', out)
        out1, _ = first.communicate(30)
        self.assertEqual(first.returncode, 0, out1)

    def test_usage_errors(self):
        self.assertEqual(self.run_script('--bogus')[0], 1)
        self.assertEqual(self.run_script('--max-wait', 'x')[0], 1)
        rc, out, _ = self.run_script('--help')
        self.assertEqual(rc, 0)
        self.assertIn('--no-poweroff', out)


if __name__ == '__main__':
    unittest.main(verbosity=2)

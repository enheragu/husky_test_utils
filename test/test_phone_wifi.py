#!/usr/bin/env python3
"""Tests of scripts/system/phone_wifi.sh with stubs for every system command."""
import os
import shutil
import stat
import subprocess
import tempfile
import unittest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'system', 'phone_wifi.sh')

# The stubs log their call; nmcli keeps the current network in $STATE/con and
# shows the hotspot from the $SEEN_AFTER-th scan on (0: never).
LOG = 'echo "$(basename "$0") $*" >> "$STATE/log"\n'
STUBS = {
    'id': 'echo 0\n',
    'sleep': 'exec /bin/sleep 0.05\n',
    'systemctl': LOG,
    'iptables': LOG + 'exit "${IPTABLES_RC:-0}"\n',
    'ip6tables': LOG,
    'ip': 'echo "3: wlp3s0    inet $PHONE_IP brd x"\n',
    'nmcli': LOG + '''
case "$*" in
*"GENERAL.CONNECTION dev show"*) cat "$STATE/con" ;;
*"802-11-wireless.ssid con show"*) [ -n "${SSID-}" ] && echo "$SSID" || exit 10 ;;
*"wifi rescan"*) exit 1 ;;
*"wifi list"*) n=$(($(cat "$STATE/scans") + 1)); echo $n > "$STATE/scans"
    echo "Husky5G"; echo "$SSID (2)"; [ "$SEEN_AFTER" -gt 0 ] && [ $n -ge "$SEEN_AFTER" ] && echo "$SSID" ;;
*"con up husky_phone") echo husky_phone > "$STATE/con" ;;
*"con down husky_phone") echo Husky5G > "$STATE/con" ;;
esac
exit 0
''',
}


class TestPhoneWifi(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix='phone_wifi_')
        self.addCleanup(shutil.rmtree, self.dir)
        self.bin = os.path.join(self.dir, 'bin')
        os.mkdir(self.bin)
        for name, body in STUBS.items():
            path = os.path.join(self.bin, name)
            with open(path, 'w') as f:
                f.write('#!/bin/bash\n' + body)
            os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)
        self.put('con', 'Husky5G')
        self.put('scans', '0')
        self.put('log', '')

    def put(self, name, text):
        with open(os.path.join(self.dir, name), 'w') as f:
            f.write(text + '\n')

    def get(self, name):
        with open(os.path.join(self.dir, name)) as f:
            return f.read().strip()

    def call(self, arg, **env):
        env = dict({'PATH': self.bin + ':/usr/bin:/bin', 'STATE': self.dir, 'SSID': "Ana's: iPhone",
                    'SEEN_AFTER': '1', 'PHONE_WAIT_S': '1', 'PHONE_IP': '172.20.10.3/28'}, **env)
        r = subprocess.run(['bash', SCRIPT, arg], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           universal_newlines=True, timeout=20)
        return r.returncode, r.stdout

    def test_on_waits_for_the_hotspot_on_the_router(self):
        code, out = self.call('on', SEEN_AFTER='3')
        self.assertEqual((code, self.get('con'), self.get('scans')), (0, 'husky_phone', '3'), out)
        self.assertIn('http://172.20.10.3:5053/', out)
        log = self.get('log')
        self.assertLess(log.index('iptables'), log.index('wifi rescan'))
        self.assertLess(log.index('wifi list'), log.index('con up'))

    def test_on_without_hotspot_changes_nothing(self):
        code, out = self.call('on', SEEN_AFTER='0')
        self.assertEqual((code, self.get('con')), (1, 'Husky5G'))
        self.assertIn('ERROR: hotspot «Ana\'s: iPhone» not seen', out)
        self.assertNotIn('con up', self.get('log'))

    def test_on_refuses_without_firewall_or_saved_phone(self):
        for env, text in (({'IPTABLES_RC': '1'}, 'firewall rules not set'), ({'SSID': ''}, 'no iPhone saved')):
            code, out = self.call('on', **env)
            self.assertEqual((code, self.get('con')), (1, 'Husky5G'))
            self.assertIn(text, out)

    def test_on_leaves_a_network_that_is_not_an_iphone(self):
        code, out = self.call('on', PHONE_IP='192.168.43.7/24')
        self.assertEqual((code, self.get('con')), (1, 'Husky5G'))
        self.assertIn('not an iPhone hotspot', out)

    def test_on_twice(self):
        self.put('con', 'husky_phone')
        code, out = self.call('on', SEEN_AFTER='0')
        self.assertEqual(code, 0, out)
        self.assertEqual(self.get('scans'), '0')

    def test_off(self):
        self.put('con', 'husky_phone')
        code, _ = self.call('off')
        self.assertEqual((code, self.get('con')), (0, 'Husky5G'))
        self.assertTrue(self.get('log').startswith('systemctl stop phone_wifi@on.service'))
        self.put('log', '')
        code, out = self.call('off')                 # already on the router
        self.assertEqual(code, 0, out)
        self.assertNotIn('con down', self.get('log'))


if __name__ == '__main__':
    unittest.main()

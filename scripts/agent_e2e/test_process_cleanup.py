"""Real process tests; launch stand-ins only, never ROS or online inference."""
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
import uuid

from stop_processes import Process, alive, inspect_process, legacy_match, stop

REPO = Path(__file__).resolve().parents[2]
WORKER = '''import json,os,signal,subprocess,sys,time
from pathlib import Path
role=sys.argv[1]
signal.signal(signal.SIGINT,signal.SIG_IGN)
signal.signal(signal.SIGTERM,signal.SIG_IGN)
root=Path(os.environ['CLEANUP_TEST_DIR'])
if not role.endswith('-child'):
 subprocess.Popen([sys.executable,__file__,role+'-child'],start_new_session=True)
(root/(role+'.json')).write_text(json.dumps({'pid':os.getpid(),'sid':os.getsid(0)}))
if role=='sim':print('Ready for running',flush=True)
if role=='orphan':sys.exit(0)
time.sleep(120)
'''


def wait_for(predicate, timeout=10):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.05)
    raise AssertionError('process fixture did not become ready')


class CleanupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Reap detached test grandchildren in this test process.
        cls.libc = ctypes.CDLL(None)
        previous = ctypes.c_int()
        cls.libc.prctl(37, ctypes.byref(previous), 0, 0, 0)
        cls.previous_subreaper = previous.value
        cls.libc.prctl(36, 1, 0, 0, 0)

    @classmethod
    def tearDownClass(cls):
        cls.libc.prctl(36, cls.previous_subreaper, 0, 0, 0)

    def reap(self, pids):
        for pid in pids:
            try:
                os.waitpid(pid, os.WNOHANG)
            except ChildProcessError:
                pass

    def test_ctrl_c_cleans_real_launcher_detached_children_and_leaves_other_run(self):
        with tempfile.TemporaryDirectory(prefix='youlong-stop-test-') as directory:
            root = Path(directory)
            worker = root/'worker.py'
            worker.write_text(WORKER)
            fake_bash = root/'bash'
            fake_bash.write_text('''#!/bin/bash
case "$1" in
 scripts/agent_e2e/run_sauvc_sim.sh) role=sim ;;
 visualization/run_dashboard.sh) role=dashboard ;;
 scripts/agent_e2e/run_guarded_sauvc.sh) role=agent ;;
 *) exec /bin/bash "$@" ;;
esac
exec /usr/bin/python3 "$CLEANUP_TEST_WORKER" "$role"
''')
            fake_bash.chmod(0o755)
            env = dict(os.environ, PATH=f'{root}:/usr/bin:/bin',
                       YOULONG_ROS_DOMAIN_ID='164', PORT='0',
                       AGENT_LLM_API_KEY='test-only-no-network',
                       CLEANUP_TEST_WORKER=str(worker), CLEANUP_TEST_DIR=str(root))
            unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)'],
                                         start_new_session=True)
            launcher = subprocess.Popen(['/bin/bash', str(REPO/'scripts/agent_e2e/start_system.sh')],
                                        cwd=REPO, env=env, start_new_session=True,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            pids = []
            try:
                expected = ['sim', 'sim-child', 'dashboard', 'dashboard-child', 'agent', 'agent-child']
                wait_for(lambda: all((root/(r+'.json')).exists() for r in expected))
                records = [json.loads((root/(r+'.json')).read_text()) for r in expected]
                pids = [r['pid'] for r in records]
                self.assertTrue(all(r['pid'] == r['sid'] for r in records))
                launcher.send_signal(signal.SIGINT)
                output, _ = launcher.communicate(timeout=20)
                self.assertEqual(launcher.returncode, 130, output)
                self.assertIn('清理完成', output)
                for pid in pids:
                    process = inspect_process(pid)
                    self.assertTrue(process is None or process.state == 'Z', pid)
                self.assertIsNone(unrelated.poll(), 'cleanup touched another run')
            finally:
                for pid in pids:
                    try:
                        os.kill(pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                if launcher.poll() is None:
                    launcher.kill()
                launcher.communicate(timeout=5)
                unrelated.kill()
                unrelated.wait()
                self.reap(pids)

    def test_token_finds_orphan_after_launch_parent_exits(self):
        with tempfile.TemporaryDirectory(prefix='youlong-orphan-test-') as directory:
            root = Path(directory)
            worker = root/'worker.py'
            worker.write_text(WORKER)
            token = uuid.uuid4().hex
            env = dict(os.environ, YOULONG_RUN_ID=token, CLEANUP_TEST_DIR=str(root))
            parent = subprocess.Popen([sys.executable, str(worker), 'orphan'], env=env,
                                      start_new_session=True)
            parent.wait(timeout=5)
            wait_for(lambda: (root/'orphan-child.json').exists())
            pid = json.loads((root/'orphan-child.json').read_text())['pid']
            try:
                count, remaining = stop(token=token, grace=.1, terminate_grace=.1)
                self.assertGreaterEqual(count, 1)
                self.assertFalse(remaining)
            finally:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.reap([pid])

    def test_legacy_cleanup_scope_is_repository_and_domain(self):
        repo = str(REPO)
        node = Process(999999, '1', 1, 'S',
                       ('python3', repo+'/workspace_auv/install/uv_control/lib/uv_control/basic_motion'),
                       '/tmp', '', '44')
        self.assertTrue(legacy_match(node, repo, '44'))
        self.assertFalse(legacy_match(node, repo, '74'))
        self.assertFalse(legacy_match(node, '/some/other/repo', '44'))


if __name__ == '__main__':
    unittest.main()

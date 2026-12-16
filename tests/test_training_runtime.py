"""Offline isolated training supervisor tests. Never invoke a vendor script."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from m20.platform_core import Store, Training
from bridge import training_agent
from windows import launch


class TrainingTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name).resolve()
        self.output = self.base / 'userdata' / 'training'
        self.root = self.base / 'project'
        for script in ['scripts/reinforcement_learning/rsl_rl/train.py',
                       'scripts/reinforcement_learning/rsl_rl/play.py', 'scripts/tools/export_onnx_fast.py']:
            path = self.root / script
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("raise AssertionError('synthetic script must not be executed')")
        self.checkpoint = self.root / 'logs/rsl_rl/old/model_5.pt'
        self.checkpoint.parent.mkdir(parents=True)
        self.checkpoint.write_bytes(b'synthetic')

    def manager(self, demo=False):
        manager = Training(root=self.root, output=self.output, demo=demo)
        self.addCleanup(manager.close)
        return manager

    def finished(self, manager, state):
        end = time.monotonic() + 3
        while time.monotonic() < end and manager.status()['jobs'][0]['status'] in ('running', 'stopping'):
            time.sleep(.005)
        job = manager.status()['jobs'][0]
        self.assertEqual(job['status'], state, job)
        self.assertIn('ended', job)
        self.assertEqual(json.loads((self.output/job['id']/'job.json').read_text(encoding='utf-8')), job)
        self.assertEqual(manager.workers, {})
        self.assertEqual(manager.processes, {})
        return job

    def test_failed_thread_creation_releases_slot_and_persists_failure_for_both_modes(self):
        for demo in (True, False):
            with self.subTest(demo=demo):
                manager = self.manager(demo)
                with patch('threading.Thread.start', side_effect=RuntimeError('start failure')):
                    with self.assertRaisesRegex(ValueError, 'start failure'):
                        manager.start({})
                job = self.finished(manager, 'failed')
                self.assertIn('start failure', job['error'])
                manager.stop(job['id'])
                manager.close()
                reopened = self.manager(demo)
                self.assertEqual(reopened.status()['jobs'][0], job)
                with patch('subprocess.Popen', side_effect=OSError('no interpreter')):
                    second = reopened.start(dict(iterations=1))
                    self.assertNotEqual(second['id'], job['id'])
                    self.finished(reopened, 'completed' if demo else 'failed')

    def test_start_immediate_stop_and_process_creation_failure(self):
        manager = self.manager()
        with patch('subprocess.Popen', side_effect=OSError('no interpreter')):
            manager.start({})
            self.assertIn('no interpreter', self.finished(manager, 'failed')['error'])
        launch_started = threading.Event()
        allow_process = threading.Event()
        proc = Mock(pid=42)
        proc.poll.side_effect = [None, -15]
        proc.wait.return_value = -15

        def delayed(*args, **kwargs):
            launch_started.set()
            self.assertTrue(allow_process.wait(2))
            return proc

        with patch('subprocess.Popen', side_effect=delayed), patch('os.killpg', create=True) as kill_group:
            job = manager.start({})
            self.assertTrue(launch_started.wait(2))
            manager.stop(job['id'])
            manager.stop(job['id'])
            with self.assertRaisesRegex(ValueError, '已有任务'):manager.start({})
            allow_process.set()
            self.finished(manager, 'stopped')
            manager.stop(job['id'])
            if os.name == 'nt':
                proc.terminate.assert_called_once()
            else:
                kill_group.assert_called_once()
            proc.wait.assert_called_once()

    def test_silent_child_force_stop_is_reaped_before_close_returns(self):
        manager = self.manager()
        proc = Mock(pid=42)
        proc.poll.side_effect = [None, -9]
        proc.wait.side_effect = [subprocess.TimeoutExpired('training', 10), -9]
        with patch('os.killpg', create=True) as kill:
            self.assertEqual(manager._terminate(proc), -9)
            self.assertEqual(proc.wait.call_count, 2)
            if os.name == 'nt':
                proc.kill.assert_called_once()
            else:
                self.assertEqual(kill.call_count, 2)
        demo = self.manager(True)
        job = demo.start({})
        demo.stop(job['id'])
        demo.close()
        self.finished(demo, 'stopped')
        with self.assertRaises(ValueError):demo.start({})

    def test_workstation_outputs_metrics_and_checkpoint_paths_are_workspace_scoped(self):
        manager = self.manager()
        def launch_process(argv, **options):
            out = Path(options['cwd'])
            self.assertEqual(out.parent, self.output)
            self.assertFalse(any(k in options['env'] for k in ('M20_API_TOKEN', 'M20_BRIDGE_TOKEN', 'TYPESAFE_API_KEY')))
            log = options['stdout']
            log.write(b'Learning iteration 3\nMean reward: 6.2\n')
            log.flush()
            if '--max_iterations' in argv:
                checkpoint = out/'logs/rsl_rl/synthetic/model_3.pt'
                checkpoint.parent.mkdir(parents=True)
                checkpoint.write_bytes(b'synthetic')
            if '--checkpoint' in argv:
                checkpoint = Path(argv[argv.index('--checkpoint') + 1])
                self.assertEqual(checkpoint.parent, out)
                self.assertEqual(checkpoint.read_bytes(), b'synthetic')
            return Mock(wait=Mock(return_value=0), poll=Mock(return_value=0))
        with patch('subprocess.Popen', side_effect=launch_process):
            manager.start({})
            job = self.finished(manager, 'completed')
            self.assertEqual(job['metrics'], [dict(step=3, reward=6.2)])
            paths = [row['path'] for row in manager.checkpoints()]
            self.assertIn(str(self.checkpoint.relative_to(self.root)), paths)
            checkpoint = next(p for p in paths if p.endswith('model_3.pt'))
            manager.start(dict(kind='play', checkpoint=checkpoint))
            self.finished(manager, 'completed')
            manager.start(dict(kind='export', checkpoint=checkpoint))
            self.assertIn('policy.onnx', self.finished(manager, 'failed')['error'])
            with self.assertRaises(ValueError):
                manager.preview(dict(kind='play', checkpoint=str(self.base/'other'/'model_3.pt')))
        self.assertFalse((self.checkpoint.parent/'exported').exists())

    def test_interrupted_journal_becomes_failed_without_replaying_or_using_persisted_paths(self):
        demo = self.manager(True)
        demo.start({})
        demo.close()
        job = self.finished(demo, 'stopped')
        record = self.output / job['id'] / 'job.json'
        job.update(status='running', output=str(self.root), pid=999)
        record.write_text(json.dumps(job))
        with patch('subprocess.Popen', side_effect=AssertionError('restart')),patch('os.kill', side_effect=AssertionError('PID reuse')):
            restored = self.manager(True)
            self.finished(restored, 'failed')
        self.assertFalse((self.root / 'job.json').exists())

    def test_agent_uses_service_data_dir_and_closes_live_job(self):
        def serve(port, dispatch):
            dispatch('/start', dict(kind='train'))
        with patch.object(sys, 'argv', ['training_agent', '--root', str(self.root)]), \
             patch.dict(os.environ, M20_DATA_DIR=str(self.output.parent)), \
             patch.object(training_agent, 'serve', side_effect=serve), \
             patch('subprocess.Popen', side_effect=OSError('synthetic launch failure')):
            training_agent.main()
        self.assertIn(self.manager().status()['jobs'][0]['status'], ('failed', 'stopped'))

    def test_windows_standard_and_portable_use_separate_workspace_port_and_history(self):
        for portable in ('0', '1'):
            with self.subTest(portable=portable), patch.object(launch, 'ROOT', self.base / 'portable'), \
                 patch.dict(os.environ, {'LOCALAPPDATA': str(self.base), 'M20_PORTABLE': portable}, clear=True):
                port, live = launch.launch_settings('start')
                demo_port, demo = launch.launch_settings('demo')
                self.assertEqual((port, demo_port), (8080, 8081))
                self.assertEqual(launch.launch_settings('share'), (port, live))
                self.assertNotEqual(live, demo)
                store = Store(live/'workspace.json')
                store.value['routes'] = [dict(id='same', name='live')]
                store.save()
                digest = hashlib.sha256(store.path.read_bytes()).hexdigest()
                other = Store(demo/'workspace.json')
                other.value['routes'] = [dict(id='same', name='demo')]
                other.save()
                task = Training(demo=True, root=self.root, output=demo/'training')
                task.start({})
                task.close()
                self.assertEqual(Store(other.path).value['routes'][0]['name'], 'demo')
                self.assertEqual(hashlib.sha256(store.path.read_bytes()).hexdigest(), digest)
                self.assertFalse((live/'training').exists())
                self.assertTrue(list((demo/'training').glob('*/job.json')))
                self.assertFalse(launch.matching_workspace(dict(mode='demo', demo_workspace=False), 'demo'))
                self.assertFalse(launch.matching_workspace(dict(mode='demo', demo_workspace=True), 'start'))
                self.assertTrue(launch.matching_workspace(dict(mode='demo', demo_workspace=True), 'demo'))
                self.assertFalse(launch.matching_workspace(dict(mode='demo'), 'demo'))

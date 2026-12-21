"""Synthetic replay metadata only. No archived data, network, or real worker."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import offline_acceptance as acceptance


class EvidenceManifestTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.inputs = self.root / 'fixtures'
        self.inputs.mkdir()
        self.output = self.root / 'results'
        self.baseline = self.output / 'baseline.json'
        overrides = patch.multiple(acceptance, ROOT=self.root, FIXTURES=self.inputs,
                                   OUTPUT=self.output, BASELINE=self.baseline, GROUPS={'ui': []})
        overrides.start()
        self.addCleanup(overrides.stop)

    def source(self, path):
        raw = self.root / path
        raw.parent.mkdir(parents=True, exist_ok=True)
        raw.write_text('synthetic raw source ' + path)
        return dict(path=path, sha256=acceptance.digest(raw))

    def record(self, name, obj):
        (self.inputs / name).write_text(json.dumps(obj))

    def complete_examples(self):
        self.record('native_zero_progress.json', dict(schema_version=1, kind='recorded_native_navigation_stall',
                    rows=[dict(t=1)], native_monitor_samples=[dict(command=[0, 0])],
                    provenance=[self.source('data/motion.json'), self.source('data/monitor.json')]))
        self.record('narrow_forward_scan.json', dict(schema_version=1, kind='recorded_supported_floor',
                    scan=dict(floor=[[0, 0]]), provenance=[self.source('data/scan.json')]))
        self.record('conflicting_map_candidate.json', dict(schema_version=1, kind='recorded_rejected_candidate',
                    metrics=dict(rmse_m=.1), provenance=[self.source('data/map.json'),self.source('data/metrics.json')]))
        self.record('localization_contract.json', dict(schema_version=1, kind='verified_installed_contract',
                    source='synthetic contract', normal=0, lost=1, initializing=2))
        fusion = self.source('data/fusion.json')
        self.record('fusion_deferred_20261102.json', dict(source=fusion['path'], source_sha256=fusion['sha256'],
                    poses_text='synthetic', evidence={'frames':1},
                    alignment=dict(metrics={'n':1}, decision={'allowed':False}, frames=[{'frame':0}])))
        pose = self.source(acceptance.POSE_SOURCE)
        self.record('pose_status_drift_20261102.json',
                    dict(REAL_POSE_ROWS=[[0.]*9], REAL_POSE_SOURCE_SHA256=pose['sha256']))

    def report(self, *args):
        worker = dict(returncode=0, elapsed_s=0., os_network_denied=True, stderr='',
                      stdout=acceptance.MARKER + json.dumps(dict(status='passed', tests_run=1)))
        with patch.object(sys, 'argv', ['offline_acceptance.py', *args]), \
             patch.object(acceptance, 'source_inventory', return_value={}), \
             patch.object(acceptance, 'run_command', return_value=worker) as replay, \
             patch.object(acceptance, 'run_javascript', return_value=(dict(status='passed', tests_run=1), None)), \
             patch.object(acceptance, 'coverage', return_value=[dict(status='covered_offline')]), \
             redirect_stdout(io.StringIO()):
            code = acceptance.main()
        self.assertTrue(replay.called, 'independent checks should still run')
        return code, json.loads((self.output / 'latest.json').read_text())

    def test_normalizes_two_legacy_schemas_and_verifies_all_referenced_hashes(self):
        self.complete_examples()
        original = {p: p.read_bytes() for p in self.inputs.iterdir()}
        code, report = self.report('--tests')
        self.assertEqual((code, report['evidence_status'], report['verified_raw_sources']), (0, 'passed', 7))
        self.assertEqual({r['schema'] for r in report['evidence']},
                         {'v1', 'legacy_fusion_20261102', 'legacy_pose_20261102'})
        self.assertEqual({p: p.read_bytes() for p in self.inputs.iterdir()}, original)

    def test_missing_private_inputs_are_incomplete_even_when_independent_tests_pass(self):
        code, report = self.report('--tests', '--record-baseline')
        self.assertEqual((code, report['status']), (2, 'NOT_FULLY_VERIFIED'))
        self.assertEqual(len(report['missing_replay_fixtures']), 6)
        self.assertFalse(self.baseline.exists())

    def test_invalid_and_unsupported_entries_are_reported_individually_without_losing_valid_checks(self):
        self.complete_examples()
        self.record('new-schema.json', dict(kind='future', schema_version=2))
        code, report = self.report('--tests', '--record-baseline')
        self.assertEqual(code, 2)
        self.assertEqual(len(report['incomplete_evidence']), 1)
        (self.inputs / 'broken.json').write_bytes(b'{"truncated":')
        self.record('wrong-shape.json', [1, 2])
        code, report = self.report('--tests', '--record-baseline')
        self.assertEqual((code, report['status']), (1, 'FAILED'))
        self.assertEqual(len(report['invalid_evidence']), 2)
        self.assertEqual(report['verified_raw_sources'], 7)
        self.assertEqual(report['replay']['status'], 'passed')
        self.assertFalse(self.baseline.exists())

    def test_missing_raw_and_digest_mismatch_have_distinct_statuses(self):
        self.complete_examples()
        pose = self.root / acceptance.POSE_SOURCE
        pose.unlink()
        code, report = self.report('--tests')
        self.assertEqual((code, report['missing_raw_evidence']), (2, [acceptance.POSE_SOURCE]))
        pose.write_text('different input')
        code, report = self.report('--tests')
        self.assertEqual((code, report['changed_raw_evidence']), (1, [acceptance.POSE_SOURCE]))
        self.assertEqual(report['verified_raw_sources'], 6)

    def test_malformed_source_entries_never_hash_arbitrary_paths(self):
        for item in [None, {}, dict(path='data/missing', sha256='invalid'),
                     dict(path='data/../../secret', sha256='a'*64), dict(path='/tmp/not-read', sha256='b'*64)]:
            self.record('narrow_forward_scan.json', dict(schema_version=1,kind='recorded_supported_floor',
                        scan=dict(floor=[[0, 0]]), provenance=[item]))
            with patch.object(acceptance, 'digest', side_effect=AssertionError('unexpected source access')):
                self.assertEqual(acceptance.evidence_manifest()[0]['status'], 'failed')

    def test_missing_provenance_and_damaged_baseline_do_not_pass_quick_checks(self):
        self.complete_examples()
        self.output.mkdir()
        self.baseline.write_text('{broken')
        code, report = self.report()
        self.assertEqual((code, report['baseline_error']), (2, 'unreadable_or_invalid_baseline'))
        self.record('narrow_forward_scan.json', dict(schema_version=1,kind='recorded_supported_floor',
                    scan=dict(floor=[[0, 0]]), provenance=[]))
        code, report = self.report('--tests')
        self.assertEqual((code, len(report['incomplete_evidence'])), (2, 1))

    def test_known_name_cannot_hide_wrong_format_or_invalid_legacy_fields(self):
        self.complete_examples()
        self.record('native_zero_progress.json', dict(schema_version=1,kind='verified_installed_contract',
                    source='synthetic', normal=0, lost=1, initializing=2))
        self.record('fusion_deferred_20261102.json', dict(source_sha256='a'*64))
        self.record('pose_status_drift_20261102.json', dict(REAL_POSE_ROWS=[[0.]*8], REAL_POSE_SOURCE_SHA256='a'*64))
        code, report = self.report('--tests')
        self.assertEqual(code, 1)
        self.assertEqual({row['error'] for row in report['evidence'] if row['status']=='failed'},
                         {'unexpected_record_kind','invalid_pose_rows','invalid_fusion_payload'})

    def test_source_change_during_worker_run_blocks_recording_a_baseline(self):
        self.complete_examples()
        before = acceptance.evidence_manifest()
        (self.root / acceptance.POSE_SOURCE).write_text('changed')
        after = acceptance.evidence_manifest()
        with patch.object(acceptance, 'evidence_manifest', side_effect=[before, after]):
            code, report = self.report('--tests', '--record-baseline')
        self.assertEqual((code, report['status']), (2, 'SOURCE_CHANGED_DURING_CHECK'))
        self.assertTrue(report['evidence_changed_during_check'])
        self.assertFalse(self.baseline.exists())

    def test_blocked_sandbox_start_is_unavailable_and_never_claims_os_denial(self):
        from types import SimpleNamespace
        self.output.mkdir()
        process = SimpleNamespace(returncode=1,stdout='',stderr='sandbox-exec: sandbox_apply: Operation not permitted')
        with patch.object(acceptance, 'sandbox_command', return_value=['fake']), \
             patch.object(acceptance.subprocess, 'run', return_value=process):
            result = acceptance.parse_worker(acceptance.run_command(['fake']))
        self.assertEqual(result['status'], 'unavailable')
        self.assertFalse(result['os_network_denied'])

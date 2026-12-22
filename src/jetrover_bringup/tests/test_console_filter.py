import importlib.util, unittest
import tempfile, json
from pathlib import Path
p = Path(__file__).resolve().parents[1] / 'scripts/console_filter.py'
spec = importlib.util.spec_from_file_location('console', p)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class ConsoleTests(unittest.TestCase):
    def test_report_embeds_read_only_navigation_evidence(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as tmp:
            folder = Path(tmp) / 'run'
            folder.mkdir()
            report = m.Report(folder, [], folder / 'console.log')
            report.data['run_config'] = {'run_dir': str(folder)}
            evidence = {'initial': {'grids': {'map': {'center_cost': -1}}},
                        'latest': {'mode': 'navigation'}}
            (folder / 'navigation_evidence.json').write_text(json.dumps(evidence), encoding='utf-8')
            target = {'counts': {'EXPLORING:no_detection': 10}, 'samples': []}
            (folder / 'target_handover_evidence.json').write_text(json.dumps(target), encoding='utf-8')
            report.flush(force=True)
            data = json.loads(report.path.read_text(encoding='utf-8'))
            self.assertEqual(data['navigation_evidence'], evidence)
            self.assertEqual(data['target_handover_evidence'], target)

    def test_start_collision_is_not_misdiagnosed_as_inflation_or_target_failure(self):
        result = m.explain('GridBased plugin failed to plan: "Start occupied"')
        self.assertIn('시작', result['title'])
        self.assertIn('미관측', result['possible_cause'])
        result = m.explain(
            'The inflation radius (0.220000) is smaller than the circumscribed radius (0.372156)')
        self.assertIn('직접 원인으로 단정', result['possible_cause'])

    def test_report_includes_stage_diagnostic_payload_and_traceback(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as tmp:
            folder = Path(tmp) / 'run'
            folder.mkdir()
            report = m.Report(folder, [], folder / 'console.log')
            report.feed('[INFO] [CARRYING_HOME] TRANSITION:')
            report.feed('[WARN] [MOTION_NO_PROGRESS] {"odom_distance_m":0.0}')
            report.feed('[WARN] [MOTION_NO_PROGRESS] {"odom_distance_m":0.001}')
            report.feed('[INFO] [carry] Traceback (most recent call last):')
            report.feed('[INFO] [carry]   File "place_client", line 1')
            report.feed('[INFO] [carry] RuntimeError: input unavailable')
            report.feed('[INFO] [FAILED] TRANSITION: carry failed: exit=1')
            report.flush(force=True)
            d = json.loads(report.path.read_text(encoding='utf-8'))
            self.assertEqual(d['current_stage'], 'FAILED')
            self.assertEqual(d['mission_outcome'], 'failed')
            self.assertEqual(d['diagnostics'][1]['evidence']['odom_distance_m'], .001)
            self.assertEqual(d['issue_groups'][0]['count'], 2)
            self.assertIn('이동', d['issue_groups'][0]['explanation']['title'])
            self.assertEqual(len(d['tracebacks'][0]['lines']), 3)

    def test_report_is_valid_live_json_with_explanation_and_context(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as tmp:
            root = Path(tmp)
            folder = root / 'run'
            folder.mkdir()
            report = m.Report(folder, ['ros2', 'launch'], folder / 'console.log')
            report.feed('[INFO] Sending frontier goal (1.0, 2.0)')
            report.feed('[planner-5] [WARN] [123.4] no valid path found')
            report.feed('[planner-5] [WARN] [124.4] no valid path found')
            report.feed('[INFO] Goal canceled')
            report.flush(force=True)
            data = json.loads(report.path.read_text(encoding='utf-8'))
            self.assertEqual(data['warnings'], 2)
            self.assertEqual(data['issue_groups'][0]['count'], 2)
            self.assertIn('경로', data['issue_groups'][0]['explanation']['title'])
            self.assertTrue(data['issue_groups'][0]['context_after'])
            self.assertEqual(data['status'], 'running')
            report.flush(force=True, exit_code=1)
            self.assertEqual(json.loads(report.latest.read_text(encoding='utf-8'))['exit_code'], 1)

    def test_unknown_error_has_no_invented_diagnosis(self):
        result = m.explain('RuntimeError: some unexpected code')
        self.assertIn('추측하지', result['possible_cause'])

    def test_hides_routine_path_but_keeps_goal(self):
        f = m.Filter()
        self.assertTrue(f.accept('[WARN] [123.4] Waiting for /clock', 0))
        self.assertEqual(f.accept('[WARN] [155.5] Waiting for /clock', 32), [])
        self.assertEqual(f.summaries(33), [])
        self.assertTrue(f.accept('[ERROR] /clock reset', 34))
        self.assertEqual(f.accept('[INFO] Passing new path to controller.', 0), [])
        self.assertEqual(f.accept('[INFO] StaticLayer: Resizing costmap to 110 X 114', 0), [])
        self.assertTrue(f.accept('[INFO] Frontier goal accepted', 0))

    def test_first_error_visible_repeats_counted(self):
        f = m.Filter()
        self.assertTrue(
            f.accept('[node-1] [WARN] [123.4] Sensor origin at (0.08,0.1) out of bounds', 0))
        self.assertEqual(
            f.accept('[node-1] [WARN] [124.4] Sensor origin at (0.09,0.2) out of bounds', 1), [])
        self.assertEqual(f.summaries(29), [])
        self.assertEqual(len(f.summaries(30)), 1)
        self.assertEqual(f.summaries(31), [])

    def test_distinct_errors_and_tracebacks_kept(self):
        f = m.Filter()
        f.accept('[WARN] Sensor bounds', 0)
        self.assertTrue(f.accept('[ERROR] Camera disconnected', 1))
        self.assertTrue(f.accept('Traceback (most recent call last):', 2))

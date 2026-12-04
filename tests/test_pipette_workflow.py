"""Verify the Pipette study lifecycle using bridge records and stub layouts."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from platform_adapter.generalization import act as interaction
from formal_testing import __main__ as formal
from tasks import experiment as study
from robot_base.io import sha256, write_json
from robot_base.records import RecordError


class FrozenSourceTests(unittest.TestCase):
    def test_operational_prompt_is_frozen_with_the_python_policy(self):
        paths = {path.relative_to(study.ROOT).as_posix() for path in study.frozen_files()}
        for name in ('docs/agent_benchmark/PROMPT.md', 'tasks/experiment.py',
                     'tasks/pick_up_the_pipette/policy.py',
                     'platform_adapter/bridge.py', 'robot_base/frozen_sources.py'):
            self.assertIn(name, paths)
        for name in ('AGENTS.md', 'README.md', 'docs/agent_benchmark/START_HERE.md',
                     'docs/agent_benchmark/MODULES.md', 'docs/agent_benchmark/EVALUATION.md',
                     'tasks/README.md', 'platform_adapter/README.md'):
            self.assertNotIn(name, paths)
        self.assertFalse(any(name.startswith('archive/') for name in paths))
        self.assertFalse(any(name.startswith('formal_testing/') for name in paths))

    def test_interaction_archives_current_recipe_sources(self):
        with TemporaryDirectory() as directory:
            run = Path(directory)
            write_json(run / 'planner_state.json', {'measurement_id': 'current', 'views': ['main']})
            with patch.object(interaction, 'execute', return_value={}) as execute, patch('builtins.print'):
                interaction.act(run, 'continue', 'Current frame reviewed', [])
            execute.assert_called_once()
            versions = json.loads((run / 'interactive_source_versions/current.json').read_text())['files']
            self.assertIn('platform_adapter/generalization/programs.py', versions)
            self.assertNotIn('platform_adapter/generalization/pipette_transfer.py', versions)
            for name, digest in versions.items():
                self.assertEqual(sha256(run / 'interactive_source_versions' / digest / name), digest)


class StudyTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.directory = self.root / 'study'
        source = self.root / 'controller.py'
        source.write_text('# frozen code\n', encoding='utf-8')
        config = SimpleNamespace(translation_groups=[])
        registry = SimpleNamespace(
            get_task_preset=lambda task: SimpleNamespace(robot_id='franka_panda', domain_randomization=config),
            get_task_timeout_seconds=lambda preset: 12)
        sampling = SimpleNamespace(sample_group_offsets=lambda config, rng: {'g': [float(rng.random()), 0., 0.]})
        for item in (
            patch.object(study, 'ROOT', self.root), patch.object(study, 'add_pipette'),
            patch.object(study, 'frozen_files', return_value=[source]),
            patch.dict('sys.modules', {'Data': SimpleNamespace(), 'Data.task_registry': registry,
                                      'Data.DomainRandomization': SimpleNamespace(),
                                      'Data.DomainRandomization.sampling': sampling}),
        ):
            item.start()
            self.addCleanup(item.stop)

    def test_prepare_declares_only_the_five_completed_tasks(self):
        study.prepare(self.directory, 'test deployment')
        manifest = study.verify_preparation(self.directory)
        self.assertEqual(tuple(manifest['definitions']), study.TASK_IDS)
        self.assertEqual(len(study.TASK_IDS), 5)
        self.assertFalse((self.root / 'results').exists())
        for task in study.TASK_IDS:
            definition = manifest['definitions'][task]
            self.assertEqual(definition['spec']['development_layouts'], ['dev_0'])
            self.assertEqual(len(definition['spec']['test_layouts']), 100)
            self.assertFalse(definition['spec']['condition']['historical_results_visible'])
            self.assertFalse((self.directory / task / 'freeze.json').exists())

    def test_legacy_preparation_uses_archived_guides_and_live_execution_files(self):
        doc = self.root / 'AGENTS.md'
        prompt = self.root / 'PROMPT.md'
        doc.write_text('Original guide', encoding='utf-8')
        prompt.write_text('Fixed task instructions', encoding='utf-8')
        with patch.object(study, 'frozen_files', return_value=[self.root / 'controller.py', doc, prompt]):
            study.prepare(self.directory, 'test deployment')

        archived_doc = self.directory / 'source_snapshot' / doc.name
        doc.write_text('Updated guide', encoding='utf-8')
        study.verify_preparation(self.directory)
        doc.unlink()
        study.verify_preparation(self.directory)

        prompt.write_text('Changed task instructions', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'Prepared source changed: PROMPT.md'):
            study.verify_preparation(self.directory)
        prompt.write_text('Fixed task instructions', encoding='utf-8')
        archived_doc.write_text('Replaced archive', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'Frozen source snapshot changed: AGENTS.md'):
            study.verify_preparation(self.directory)

    def test_seed_stream_keeps_test_and_development_layouts_independent(self):
        first = study.make_layouts()
        self.assertEqual(first, study.make_layouts())
        self.assertEqual(len(first['placements']), 505)
        test = lambda data: [row for row in data['placements'] if row['split'] == 'test']
        dev = lambda data: [row for row in data['placements'] if row['split'] == 'dev']
        self.assertEqual(test(first), test(study.make_layouts(dev_seed=7)))
        self.assertEqual(dev(first), dev(study.make_layouts(seed=7)))
        self.assertNotEqual(test(first), test(study.make_layouts(seed=7)))
        self.assertEqual([row['task'] for row in dev(first)], list(study.TASK_IDS))
        for task in study.TASK_IDS:
            rows = [row for row in first['placements'] if row['task'] == task]
            self.assertEqual([row['id'] for row in rows], [f'test_{i:03}' for i in range(100)] + ['dev_0'])
            self.assertEqual(len({tuple(row['group_offsets']['g']) for row in rows}), len(rows))

    def test_calibration_uses_tcp_and_an_independent_directory(self):
        output = self.root / 'calibration'
        sources = {'platform_adapter/cross_robot/bridge.py': 'test-digest'}
        with patch('platform_adapter.cap.equipment.ROOT', self.root), \
                patch.object(study, 'runtime_sources', return_value=sources), \
                patch.object(study, 'gpu_preflight'), patch.object(study, 'launch') as launch:
            study.calibrate(output, 'pick_up_the_tube')
        folder, layouts, condition, layout, deadline = launch.call_args.args
        self.assertEqual((folder, layouts, layout, deadline), (output, output / 'layouts.json', 'dev_0', 12))
        self.assertEqual(condition['backend'], 'tcp')
        manifest = json.loads((output / 'source_manifest.json').read_text())
        self.assertEqual(manifest['episode_kind'], 'calibration')
        self.assertEqual(manifest['files'], sources)
        self.assertFalse((output / 'episode.json').exists())

    def bridge_records(self, folder, directory, condition, layout, deadline, qualification, on_running,
                       *, verdict='task_complete', elapsed=3, success=True, action_error=False):
        on_running()
        image = folder / 'final.ppm'
        image.write_bytes(b'P6\n1 1\n255\n\0\0\0')
        capture = {'measurement_id': 'obs_0001', 'cameras': {'main': {'rgb': str(image)}}}
        rows = [
            {'op': 'start_evaluation', 'result': {'status': 'evaluation_started'}},
            {'op': 'move_tcp_pose', **({'error': 'failed'} if action_error else {'result': {}})},
            {'op': 'observe', 'result': capture},
            {'op': 'finish', 'result': {'success': success}},
        ]
        (folder / 'trace.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows), encoding='utf-8')
        write_json(folder / 'private/evaluation.json',
                   {'success': success, 'elapsed_sim_s': elapsed, 'action_error': action_error})
        write_json(folder / 'final_review.json', {'verdict': verdict, 'measurement_id': 'obs_0001',
                   'image_evidence': {'main': {'path': str(image), 'sha256': sha256(image)}}})

    def test_formal_run_requires_own_current_success_and_unchanged_evidence(self):
        study.prepare(self.directory, 'test deployment')
        task = 'pick_up_the_tube'
        other = 'close_the_centrifuge_lid'
        with patch.object(study, 'gpu_preflight', return_value={'cuda': True}), \
             patch.object(study, 'launch', side_effect=self.bridge_records) as launch:
            with self.assertRaises(RecordError):
                study.run(self.directory, task, 'test', 0)
            launch.assert_not_called()
            self.assertTrue(study.run(self.directory, task, 'development')['success_within_original_deadline'])
            with self.assertRaises(RecordError):
                study.run(self.directory, other, 'test', 0)
            self.assertTrue(study.run(self.directory, task, 'test', 0)['success_within_original_deadline'])
            with self.assertRaisesRegex(ValueError, 'already started'):
                study.run(self.directory, task, 'test', 0)

            attempt = self.directory / task / 'episodes/development/dev_0/attempt_000'
            (attempt / 'final.ppm').write_bytes(b'modified')
            with self.assertRaisesRegex(RecordError, 'visual evidence changed'):
                study.run(self.directory, task, 'test', 1)
            self.assertEqual(launch.call_count, 2)
            self.assertTrue((self.directory / task / 'REPORT.md').exists())

    def test_incomplete_development_cannot_freeze(self):
        study.prepare(self.directory, 'test deployment')
        task = 'place_the_centrifuge_tube_on_the_balance'
        for options in ({'verdict': 'task_complete'}, {'verdict': 'released_and_stable', 'elapsed': 13},
                        {'verdict': 'released_and_stable', 'action_error': True},
                        {'verdict': 'released_and_stable', 'success': False}):
            with self.subTest(options=options), patch.object(study, 'gpu_preflight', return_value={'cuda': True}), \
                 patch.object(study, 'launch', side_effect=lambda *args: self.bridge_records(*args, **options)):
                result = study.run(self.directory, task, 'development')
                self.assertFalse(result['success_within_original_deadline'])
                self.assertFalse((self.directory / task / 'freeze.json').exists())
        with self.assertRaises(RecordError):
            study.run(self.directory, task, 'test', 0)

    def test_formal_batch_uses_new_offsets_and_the_original_development_evidence(self):
        study.prepare(self.directory, 'test deployment')
        task = 'pick_up_the_tube'
        origin = formal.PipetteOrigin(self.directory / task, self.root)
        layouts = study.make_layouts(seed=400, count=2)
        first = layouts['placements'][0]
        first['group_offsets']['g'] = np.asarray(first['group_offsets']['g'])
        original_layouts = self.directory / 'layouts.json'
        original_bytes = original_layouts.read_bytes()

        def bridge(folder, layout_file, condition, layout, *args):
            source = json.loads(layout_file.read_text())
            selected = next(row for row in source['placements'] if row['task'] == task and row['id'] == layout)
            write_json(folder / 'private/layout.json', selected)
            if selected['split'] == 'test':
                self.assertEqual(layout_file, origin.directory / 'test_batches/new/layouts.json')
                manifest = json.loads((folder / 'source_manifest.json').read_text())
                self.assertEqual(manifest['layouts_sha256'], sha256(layout_file))
                self.assertEqual(manifest['source_snapshot'], str(self.directory / 'source_snapshot'))
            self.bridge_records(folder, layout_file, condition, layout, *args)

        with patch.object(study, 'gpu_preflight', return_value={'cuda': True}), \
                patch.object(study, 'launch', side_effect=bridge) as launch:
            with self.assertRaises(RecordError):
                formal.declare(origin, 'new', layouts)
            study.run(self.directory, task, 'development')
            freeze = (origin.directory / 'freeze.json').read_bytes()
            formal_definition = (origin.directory / 'experiment.json').read_bytes()
            # The new test batch never uses the study's old pending layout file.
            original_layouts.unlink()
            try:
                batch = formal.declare(origin, 'new', layouts)
                result = formal.run(batch, 'test_000')
                self.assertTrue(result['score']['success_within_original_deadline'])
                self.assertEqual(batch.summary()['incomplete_tests'], 1)
                self.assertTrue((batch.directory / 'REPORT.md').exists())
                with self.assertRaisesRegex(ValueError, 'already started'):
                    formal.run(batch, 'test_000')
                write_json(batch.directory / 'layouts.json', {'placements': []})
                with self.assertRaisesRegex(ValueError, 'layout data changed'):
                    formal.run(batch, 'test_001')
            finally:
                original_layouts.write_bytes(original_bytes)
        self.assertEqual(launch.call_count, 2)
        self.assertEqual((origin.directory / 'freeze.json').read_bytes(), freeze)
        self.assertEqual((origin.directory / 'experiment.json').read_bytes(), formal_definition)


if __name__ == '__main__':
    unittest.main()

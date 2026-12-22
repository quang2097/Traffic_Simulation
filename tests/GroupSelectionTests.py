"""Service constraints, deployment parity, Native replay and 64-group scaling."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from native_training_20261210 import Config, Paths, NativeSession, CameraGroupQNetwork, export_policy, feature_names
from group_selection_rules import selection_mask, validate_selection_policy
from group_selection_models import SelectionRule, SelectionQNetwork
from group_selection_training import SelectionTrainer, load_config
from group_selection_export import wrap_existing
from rl_policy_worker import Policy


def contract(mode='no_repeat', gap=60.):
    return dict(version=1, mode=mode, empty='reuse_if_only_demand', service_gap_s=gap)


class GroupSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.temporary = tempfile.TemporaryDirectory()
        fixture = ROOT/'tests/fixtures/native-camera-groups'
        cls.cfg = Config(paths=Paths(map=str(fixture/'map.png'), nodes=str(fixture/'network.nodes'),
            signals=str(fixture/'network.nodes.signals'), groups='0,1,0,1,2,3,2,3'))
        cls.cfg.learning.device = 'cpu'; cls.cfg.evaluation.show_plots = False
        cls.cfg.signals.tg_s = 2.; cls.cfg.signals.yellow_s = 1.; cls.cfg.signals.tr_s = 2.
        cls.cfg.signals.min_green_s = 1.; cls.cfg.signals.max_red_s = 0.
        cls.cfg.traffic.min_rate = cls.cfg.traffic.max_rate = 2.
        cls.cfg.traffic.zero_probability = 0.
        with NativeSession(cls.cfg, Path(cls.temporary.name)/'meta', 7, 1, 1.) as env:
            cls.meta = json.loads((Path(env.last['directory'])/'metadata.json').read_text(encoding='utf-8-sig'))

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    def observation(self, groups=4):
        layout = [dict(signal_id=i+1, group=i) for i in range(groups)]
        x = np.zeros((1, 7*groups), np.float32); x[:, :groups] = 2
        state = x[:, 2*groups:].reshape(1, groups, 5)
        state[:, :, 2:4] = -1; state[:, :, 1] = 5
        state[:, :, 4] = np.arange(groups)*10+30
        state[:, 0, 4] = 5; state[:, 1, 2] = 0
        return layout, x

    def check_masks(self, layout, x, mode='no_repeat', gap=60.):
        policy = contract(mode, gap)
        groups = (x.shape[1]-2*len(layout))//5
        rule = SelectionRule(layout, groups, 1., policy)
        native = CameraGroupQNetwork.compute_action_mask(rule, torch.from_numpy(x)).numpy()
        actual = rule(torch.from_numpy(x)).numpy()
        for row, safety, result in zip(x, native, actual):
            np.testing.assert_array_equal(result, selection_mask(row, safety, layout, groups, policy))
            self.assertTrue(result.any()); self.assertFalse((result & ~safety).any())
        return actual[0]

    def test_no_repeat_queued_alternatives_empty_reuse_and_startup(self):
        for groups in (2, 4, 16, 64):
            layout, x = self.observation(groups)
            with self.subTest(groups=groups):
                mask = self.check_masks(layout, x)
                self.assertFalse(mask[0]); self.assertTrue(mask[1]); self.assertFalse(mask[-1])
                x[0, 1:groups] = 0
                np.testing.assert_array_equal(self.check_masks(layout, x), [True]+[False]*groups)
                x[0, 0] = 0
                empty = self.check_masks(layout, x)
                self.assertTrue(empty[1]); self.assertEqual(empty.sum(), 1)
                x[0, :groups] = 2
                x[0, 2*groups:].reshape(groups, 5)[:, 4] = 5
                self.assertTrue(self.check_masks(layout, x)[0])  # No prior green at startup.

    def test_oldest_service_and_deadline_preserve_all_locks(self):
        layout, x = self.observation()
        np.testing.assert_array_equal(self.check_masks(layout, x, 'oldest_first'), [0,0,0,1,0])
        state = x[0, 8:].reshape(4, 5)
        state[1, 2] = -1; state[0, 0] = 2; state[:, 4] += 100
        np.testing.assert_array_equal(self.check_masks(layout, x, 'oldest_first'), [0,0,0,1,0])
        for stage in ('tg', 'yellow', 'tr', 'minimum'):
            locked = x.copy(); s = locked[0, 8:].reshape(4, 5)
            if stage == 'tg': s[0, 3] = 2
            if stage == 'yellow': s[0, 0] = 1
            if stage == 'tr': s[0, 0] = 0; s[1, 2] = 2
            if stage == 'minimum': s[0, 1] = 0
            with self.subTest(stage=stage):
                np.testing.assert_array_equal(self.check_masks(layout, locked, 'oldest_first'), [0,0,0,0,1])

    def test_raw_history_and_permutation_equivariance(self):
        layout, x = self.observation(16)
        state = x[0, 32:].reshape(16, 5); state[:, 4] += 1000
        model = SelectionQNetwork(layout, 16, self.cfg.signals, 16, contract('oldest_first'), True).eval()
        permutation = np.random.default_rng(4).permutation(16)
        remapped = x.copy()
        remapped[0, :16] = x[0, :16][permutation]
        remapped[0, 16:32] = x[0, 16:32][permutation]
        remapped[0, 32:] = state[permutation].reshape(-1)
        with torch.no_grad():
            a = model(torch.from_numpy(x)).numpy()[0]
            b = model(torch.from_numpy(remapped)).numpy()[0]
        np.testing.assert_allclose(b, np.r_[a[:-1][permutation], a[-1]], atol=1e-5, rtol=1e-5)
        self.assertFalse(self.check_masks(layout, x)[0])
        sizes = []
        for groups in (2, 64):
            cameras, _ = self.observation(groups)
            network = SelectionQNetwork(cameras, groups, self.cfg.signals, 16, contract(), True)
            sizes.append(sum(p.numel() for p in network.parameters()))
            self.assertFalse(hasattr(network, 'query'))
        self.assertEqual(*sizes)

    def test_exploration_and_replay_use_restricted_masks(self):
        layout, x = self.observation()
        trainer = SelectionTrainer(copy.deepcopy(self.cfg))
        trainer.model = trainer.make_model(layout, 4)
        native = trainer.model.compute_action_mask(torch.from_numpy(x)).numpy()[0]
        info = dict(observation=x[0], action_mask=native, camera_layout=layout, group_count=4)
        for _ in range(80):
            action, _ = trainer.choose(info, epsilon=1.)
            self.assertIn(action, (1, 2, 3))
        trainer.target = copy.deepcopy(trainer.model).eval()
        trainer.optimizer = torch.optim.AdamW(trainer.model.parameters(), lr=.0001)
        mask = trainer.decision_mask(info)
        trainer.replay.add(dict(observation=x[0], next_observation=x[0], action=1,
            action_mask=mask, next_action_mask=mask, reward=-1., discount=.99, terminated=False))
        loss, _ = trainer.update()
        self.assertTrue(np.isfinite(loss))

    def test_existing_pt_and_onnx_wrappers_are_independent_exports(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            original = CameraGroupQNetwork(self.meta['camera_layout'], 4, self.cfg.signals, 16).eval()
            export_policy(original, self.meta, self.cfg, root/'original')
            for mode in ('no_repeat', 'oldest_first'):
                for extension in ('pt', 'onnx'):
                    with self.subTest(mode=mode, format=extension):
                        source = root/f'original/traffic_policy.{extension}'
                        before = source.read_bytes()
                        report = wrap_existing(source, root/f'{mode}-{extension}', mode)
                        wrapped = Path(report['weights']); policy = Policy(wrapped)
                        self.assertEqual(policy.selection_policy['mode'], mode)
                        self.assertEqual(source.read_bytes(), before)
                        sidecar = Path(str(wrapped)+'.json')
                        config = json.loads(sidecar.read_text())
                        config['selection_policy']['mode'] = 'no_repeat' if mode == 'oldest_first' else 'oldest_first'
                        sidecar.write_text(json.dumps(config))
                        with self.assertRaisesRegex(ValueError, 'selection_policy conflicts'): Policy(wrapped)
                        sidecar.unlink()
                        self.assertEqual(Policy(wrapped).selection_policy['mode'], mode)

    def test_64_group_deployment_exports_and_invalid_contracts(self):
        layout, x = self.observation(64)
        meta = {**self.meta, 'camera_layout': layout, 'group_count': 64, 'feature_names': feature_names(layout, 64)}
        model = SelectionQNetwork(layout, 64, self.cfg.signals, 16, contract('oldest_first'), True).eval()
        with tempfile.TemporaryDirectory() as temporary:
            exported = export_policy(model, meta, self.cfg, temporary)
            for key in ('torchscript', 'onnx'):
                policy = Policy(exported[key]); native = model.compute_action_mask(torch.from_numpy(x)).numpy()[0]
                request = policy.predict(x[0].tolist(), native.astype(int).tolist())
                self.assertEqual(request.index(1), 63)
        for invalid in (True, 0, -1, float('nan'), float('inf')):
            with self.subTest(gap=invalid), self.assertRaises(ValueError):
                validate_selection_policy(contract(gap=invalid), 'traffic_queue_cameras_v4', 'free')
        with self.assertRaises(ValueError): validate_selection_policy(contract(), 'traffic_queue_cameras_v4', 'fixed')

    def test_camera_metadata_precedes_legacy_28_input_shape(self):
        layout = [dict(signal_id=i+1, group=i%2) for i in range(9)]
        meta = {**self.meta, 'camera_layout': layout, 'group_count': 2, 'feature_names': feature_names(layout, 2)}
        model = CameraGroupQNetwork(layout, 2, self.cfg.signals, 16).eval()
        self.assertEqual(model.obs_dim, 28)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            exported = export_policy(model, meta, self.cfg, root/'original')
            for key in ('torchscript', 'onnx'):
                policy = Policy(exported[key])
                self.assertEqual(policy.schema, 'traffic_queue_cameras_v4')
                self.assertEqual(policy.camera_layout, layout)
            report = wrap_existing(exported['onnx'], root/'wrapped')
            self.assertEqual(Policy(report['weights']).camera_layout, layout)

    def test_native_rollout_replay_and_checkpoint_isolation(self):
        with tempfile.TemporaryDirectory() as temporary, contextlib.redirect_stdout(io.StringIO()):
            for mode, scalable in (('no_repeat', False), ('oldest_first', False), ('oldest_first', True)):
                cfg = copy.deepcopy(self.cfg)
                cfg.paths.output_dir = str(Path(temporary)/f'{mode}-{scalable}')
                cfg.learning.hidden_width = 16
                trainer = SelectionTrainer(cfg, mode, 20., scalable).prepare()
                trainer.rollout(170, 1, 40., policy='actuated', collect=True)
                self.assertTrue(trainer.replay.rows)
                for row in trainer.replay.rows:
                    self.assertTrue(row['action_mask'][row['action']])
                    for prefix in ('', 'next_'):
                        obs = np.asarray(row[prefix+'observation'])
                        with torch.no_grad(): expected = trainer.model.rule(torch.from_numpy(obs[None])).numpy()[0]
                        np.testing.assert_array_equal(row[prefix+'action_mask'], expected)
                trainer.save_checkpoint()
                cfg.paths.resume_checkpoint = str(trainer.output/'training_state.pt')
                restored = SelectionTrainer(cfg, mode, 20., scalable).prepare()
                self.assertEqual(len(restored.replay.rows), len(trainer.replay.rows))
                different = 'oldest_first' if mode == 'no_repeat' else 'no_repeat'
                with self.assertRaisesRegex(ValueError, 'contract'):
                    SelectionTrainer(cfg, different, 20., scalable).prepare()

    def test_example_config_and_fresh_experiment_boundary(self):
        config = load_config(ROOT/'configs/group_selection_4_way.json')
        self.assertEqual(config.signals.meters_per_pixel, .08)
        cfg = copy.deepcopy(self.cfg); cfg.paths.dataset_dir = 'an-old-dataset'
        with self.assertRaisesRegex(ValueError, 'fresh Native'):
            SelectionTrainer(cfg).validate_config()


if __name__ == '__main__':
    unittest.main()

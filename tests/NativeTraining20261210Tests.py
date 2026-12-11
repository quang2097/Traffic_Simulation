"""Current-only Native learner, symmetry, duration accounting and full recovery."""
import contextlib
import copy
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from native_training_20261210 import (
    Config, Paths, Signals, CameraGroupQNetwork, NativeTrainer, DecisionReturns, Replay, discounted_cost, export_policy, VERSION,
)
from camera_observations import classified_action_mask, camera_group_observation
from rl_policy_worker import Policy


class NativeTraining20261210Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): torch.set_num_threads(1)

    def observation(self):
        layout = [dict(signal_id=i+1, group=g) for i, g in enumerate((0, 1, 0, 1, 2, 3, 2, 3))]
        x = np.zeros((1, 36), np.float32); x[0, :8] = [1, 2, 0, 1, 3, 1, 1, 2]
        x[0, 8:16] = np.arange(8)*3
        state = x[0, 16:].reshape(4, 5); state[:, 1] = 10; state[:, 2:4] = -1; state[0, 0] = 2
        state[:, 4] = np.arange(4)*11
        return layout, x

    def test_dense_cost_packaging_invariance(self):
        def row(trace):
            return dict(reward_discounting="continuous_rate_trace_v1", reward_trace=trace,
                        reward=-sum(x[2] for x in trace), duration_s=sum(x[1] for x in trace))
        a = row([[0, 20, 60]])
        b = row([[i, 1, 3] for i in range(20)])
        expected = -3*(.997**20-1)/math.log(.997)
        self.assertAlmostEqual(discounted_cost(a, .997), expected)
        self.assertAlmostEqual(discounted_cost(a, .997), discounted_cost(b, .997))
        self.assertEqual(discounted_cost(a, 1), -60)
        b["reward_trace"][2][0] = 1
        with self.assertRaisesRegex(ValueError, "gap"): discounted_cost(b, .997)

    def transition(self, action, reward, seconds, forced=False, done=False, terminated=False, episode="a"):
        return dict(observation=np.zeros(36, np.float32), next_observation=np.ones(36, np.float32),
            action=action, action_mask=np.ones(5, bool), next_action_mask=np.ones(5, bool),
            reward=reward, duration_s=seconds, discount=.997**seconds, terminated=terminated,
            contains_forced_switch=forced, episode_done=done, source_episode=episode)

    def test_waiting_return_keeps_forced_cost_and_original_action(self):
        returns = DecisionReturns(20, 64)
        first = self.transition(4, -1, 1)
        forced = self.transition(4, -200, 21, forced=True)
        self.assertEqual(returns.push(first), [])
        emitted = returns.push(forced)
        self.assertEqual(len(emitted), 2)
        self.assertEqual(emitted[0]["action"], 4)
        self.assertAlmostEqual(emitted[0]["reward"], -1 - .997*200)
        self.assertAlmostEqual(emitted[0]["discount"], .997**22)
        self.assertEqual(emitted[0]["duration_s"], 22)
        self.assertTrue(emitted[0]["contains_forced_switch"])
        self.assertTrue(emitted[1]["contains_forced_switch"])
        # A voluntary request followed by an automatic override keeps its
        # requested group as well; the new green is never relabeled as action.
        returns = DecisionReturns(30, 64)
        returns.push(self.transition(1, -10, 16))
        emitted = returns.push(self.transition(4, -90, 20, forced=True, done=True))
        self.assertEqual(emitted[0]["action"], 1)
        self.assertAlmostEqual(emitted[0]["reward"], -10-.997**16*90)

    def test_return_tails_distinguish_termination_and_do_not_cross_resets(self):
        returns = DecisionReturns(60, 64)
        returns.push(self.transition(4, -10, 1))
        with self.assertRaisesRegex(ValueError, "reset"):
            returns.push(self.transition(4, -20, 1, episode="b"))
        emitted = returns.push(self.transition(1, -50, 16, done=True))
        self.assertTrue(all(not r["terminated"] for r in emitted))  # Time limits bootstrap.
        self.assertFalse(returns.pending)
        terminal = returns.push(self.transition(1, -1, 1, done=True, terminated=True, episode="b"))
        self.assertTrue(terminal[0]["terminated"])

    def test_return_physical_time_matches_coarse_and_fine_packaging(self):
        coarse, fine = DecisionReturns(30, 64), DecisionReturns(30, 64)
        trace = dict(reward_discounting="continuous_rate_trace_v1", reward=-90., duration_s=30., reward_trace=[[0., 30., 90.]])
        one = dict(reward_discounting="continuous_rate_trace_v1", reward=-3., duration_s=1., reward_trace=[[0., 1., 3.]])
        expected = coarse.push(self.transition(4, discounted_cost(trace, .997), 30))[0]
        for i in range(30): result = fine.push(self.transition(4, discounted_cost(one, .997), 1))
        self.assertAlmostEqual(result[0]["reward"], expected["reward"])
        self.assertAlmostEqual(result[0]["discount"], expected["discount"])

    def test_replay_preserves_sparse_switch_coverage_without_changing_rewards(self):
        replay = Replay(200)
        for i in range(100):
            row = self.transition(4, -100, 60); row["observation"][:8] = 3
            replay.add(row)
        sparse = self.transition(1, -10, 60); sparse["observation"][1] = 1
        replay.add(sparse)
        _, sampled, weights = replay.sample(4000, np.random.default_rng(8), alpha=0, beta=1)
        fraction = sum(r["action"] == 1 for r in sampled)/len(sampled)
        self.assertTrue(.45 < fraction < .55)
        self.assertTrue(all(r["reward"] == (-10 if r["action"] == 1 else -100) for r in sampled))
        np.testing.assert_allclose(weights, 1)

    def test_greedy_collection_uses_fresh_training_seeds_and_minimum_cap(self):
        cfg = Config(); cfg.learning.device = "cpu"; cfg.learning.total_decisions = 6
        trainer = NativeTrainer(cfg); trainer.stage = "ddqn"
        trainer.history["validation_rollouts"] = [dict(step=0)]
        observed = []
        def episode(seed, cap, duration, **kwargs):
            trainer.steps += 1; observed.append((seed, cap, kwargs["epsilon"]))
            return dict(mean_stopped_s=0., max_stopped_s=0., arrivals=0, forced_switches=0, completed=True)
        with patch.object(trainer, "rollout", side_effect=episode), patch.object(trainer, "evaluate"), patch.object(trainer, "save_checkpoint"), patch.object(trainer, "report"), contextlib.redirect_stdout(io.StringIO()):
            trainer.train()
        self.assertEqual(observed[4][1], cfg.traffic.min_vehicles)
        self.assertEqual(observed[4][2], 0.)
        self.assertGreater(observed[0][2], 0.)
        self.assertFalse({seed for seed, _, _ in observed} & (set(cfg.evaluation.validation_seeds)|set(cfg.evaluation.test_seeds)))

    def test_selection_does_not_drown_out_the_single_vehicle_case(self):
        with tempfile.TemporaryDirectory() as temporary, contextlib.redirect_stdout(io.StringIO()):
            cfg = Config(); cfg.paths.output_dir = temporary; cfg.learning.device = "cpu"
            cfg.evaluation.validation_seeds = (11, 22); cfg.evaluation.validation_caps = (1, 70)
            trainer = NativeTrainer(cfg); layout, _ = self.observation()
            trainer.model = CameraGroupQNetwork(layout, 4, cfg.signals, 16)
            trainer.meta = dict(group_count=4, camera_layout=layout)
            def measured(seed, cap, cost):
                return dict(seed=seed, max_vehicles=cap, reward_cost_per_s=cost, mean_stopped_s=cost,
                            max_stopped_s=cost, arrivals=1, removed_open_junction_vehicles=0)
            trainer.baseline_rows = [dict(policy="cyclic", episodes=[measured(11, 1, 1.), measured(22, 70, 100.)])]
            cases = [measured(11, 1, 1.), measured(22, 70, 200.), measured(11, 1, 10.), measured(22, 70, 90.)]
            with patch.object(trainer, "rollout", side_effect=cases), patch.object(trainer, "save_checkpoint"), patch.object(trainer, "report"), patch("native_training_20261210.export_policy", return_value={"torchscript": "verified.pt"}):
                first = trainer.evaluate(); second = trainer.evaluate()
            self.assertLess(second["mean_reward_cost_per_s"], first["mean_reward_cost_per_s"])
            self.assertGreater(second["selection_score"], first["selection_score"])
            self.assertTrue(first["is_best"]); self.assertFalse(second["is_best"])

    def test_old_weight_or_checkpoint_format_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/"older.pt"; torch.save({"model": {}}, path)
            cfg = Config(); cfg.learning.device = "cpu"
            with self.assertRaisesRegex(ValueError, "older weights are not accepted"):
                NativeTrainer(cfg).load_checkpoint(path)

    def test_masks_match_current_controller_and_all_locks(self):
        layout, x = self.observation()
        for order in ("free", "fixed"):
            signals = Signals(group_order=order)
            model = CameraGroupQNetwork(layout, 4, signals, 16)
            for case in ("ready", "tg", "yellow", "tr", "minimum", "select", "empty-select", "empty"):
                state = x.copy(); groups = state[0, 16:].reshape(4, 5)
                if case == "tg": groups[0, 3] = 2
                if case == "yellow": groups[0, 0] = 1
                if case == "tr": groups[0, 0] = 0; groups[0, 2] = 2
                if case == "minimum": groups[0, 1] = 0
                if "select" in case: groups[0, 0] = 0; groups[0, 2] = 0
                if case.startswith("empty"): state[0, :8] = 0
                actual = model.compute_action_mask(torch.from_numpy(state)).numpy()[0]
                expected = classified_action_mask(camera_group_observation(state[0], 4, layout), signals.min_green_s, order, True)
                np.testing.assert_array_equal(actual, expected)
                with torch.no_grad(): scores = model(torch.from_numpy(state)).numpy()[0]
                self.assertTrue(actual[scores.argmax()]); self.assertTrue(np.isfinite(scores).all())
                if "select" in case: self.assertFalse(actual[-1])

    def test_group_and_camera_permutation_equivariance(self):
        layout, x = self.observation(); signals = Signals()
        original = CameraGroupQNetwork(layout, 4, signals, 16)
        group_order = [2, 0, 3, 1]; old_to_new = np.argsort(group_order)
        camera_order = [5, 2, 7, 0, 3, 6, 1, 4]
        moved_layout = [dict(signal_id=i+1, group=int(old_to_new[layout[k]["group"]])) for i, k in enumerate(camera_order)]
        moved = CameraGroupQNetwork(moved_layout, 4, signals, 16)
        with torch.no_grad():
            for name, parameter in moved.named_parameters(): parameter.copy_(dict(original.named_parameters())[name])
        transformed = np.concatenate((x[:, :8][:, camera_order], x[:, 8:16][:, camera_order],
            x[:, 16:].reshape(1, 4, 5)[:, group_order].reshape(1, 20)), 1)
        with torch.no_grad():
            a = original(torch.from_numpy(x)).numpy()[0]
            b = moved(torch.from_numpy(transformed)).numpy()[0]
        np.testing.assert_allclose(b, a[group_order+[4]], rtol=1e-5, atol=1e-6)

    def test_fixed_order_export_uses_current_mask_in_both_formats(self):
        layout, x = self.observation(); cfg = Config(); cfg.signals.group_order = "fixed"
        model = CameraGroupQNetwork(layout, 4, cfg.signals, 16)
        with torch.no_grad():
            for parameter in model.parameters(): parameter.zero_()
            model.group_head[-1].bias.fill_(10.)
        with tempfile.TemporaryDirectory() as temporary:
            exported = export_policy(model, dict(camera_layout=layout, group_count=4), cfg, temporary)
            mask = model.compute_action_mask(torch.from_numpy(x)).numpy()[0].astype(int).tolist()
            for name in ("torchscript", "onnx"):
                policy = Policy(exported[name]); self.assertEqual(policy.timing["group_order"], "fixed")
                requests = policy.predict(x[0].tolist(), mask)
                self.assertTrue(mask[requests.index(1) if any(requests) else 4])
                # This transport check exercises the actual C++ policy client,
                # independently of whether random initial Q values are useful.
                binary = ROOT/"build/practical_policy_runtime_tests.exe"
                if os.name == "nt" and binary.is_file():
                    result = subprocess.run([str(binary), sys.executable, str(ROOT/"scripts/rl_policy_worker.py"),
                        exported[name], "4", "5", "1", "fixed"], capture_output=True, text=True, timeout=45)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def cfg(self, root):
        cfg = Config()
        cfg.paths.output_dir = str(root/"run")
        cfg.signals = Signals(tg_s=.2, yellow_s=.2, tr_s=.3, min_green_s=.2, max_red_s=0)
        cfg.traffic.episode_seconds = 60.; cfg.traffic.max_vehicles = 4
        cfg.traffic.min_rate = cfg.traffic.max_rate = 2.; cfg.traffic.zero_probability = 0
        cfg.traffic.speed_means_m_s = (10.,)*5; cfg.traffic.speed_stds_m_s = (0.,)*5
        cfg.traffic.speed_factor_min = cfg.traffic.speed_factor_max = 1.
        cfg.learning.device = "cpu"; cfg.learning.hidden_width = 16
        cfg.learning.batch_size = 4; cfg.learning.replay_capacity = 100; cfg.learning.replay_warmup = 2
        cfg.learning.total_decisions = 3; cfg.learning.demonstration_episodes = 1; cfg.learning.cql_epochs = 1
        cfg.learning.progress_every = 2
        cfg.evaluation.validation_seeds = (12001,); cfg.evaluation.validation_caps = (2,)
        cfg.evaluation.test_seeds = (22001,); cfg.evaluation.test_caps = (2,)
        cfg.evaluation.seconds = 8.; cfg.evaluation.every_decisions = 2; cfg.evaluation.every_cql_epochs = 1
        cfg.evaluation.show_plots = False
        return cfg

    def test_fresh_native_training_export_and_full_state_resume(self):
        with tempfile.TemporaryDirectory() as temporary, contextlib.redirect_stdout(io.StringIO()):
            root = Path(temporary); cfg = self.cfg(root)
            trainer = NativeTrainer(cfg).prepare(); trainer.baselines(); trainer.bootstrap()
            self.assertGreater(len(trainer.replay.rows), 0)
            # Required-only actions never flood replay, yet merged elapsed time
            # includes safety intervals and its true discounted physical cost.
            self.assertTrue(all(sum(r["action_mask"]) > 1 or not r["action_mask"][-1] for r in trainer.replay.rows))
            trainer.pretrain(); trainer.train()
            self.assertEqual(trainer.steps, 3); self.assertGreater(trainer.updates, 0)
            self.assertTrue((root/"run/best_policy/traffic_policy.pt").is_file())
            self.assertTrue(all("checkpoint_error" not in r for r in trainer.history["validation_rollouts"]))
            # Current data imports use the canonical per-episode recordings,
            # not the combined copy and not any earlier observation schema.
            imported_cfg = copy.deepcopy(cfg)
            imported_cfg.paths.output_dir = str(root/"import")
            imported_cfg.paths.dataset_dir = trainer.history["demonstrations"][0]["directory"]
            imported_cfg.learning.demonstration_episodes = 0
            imported = NativeTrainer(imported_cfg).prepare(); imported.bootstrap()
            self.assertGreater(len(imported.replay.rows), 0)
            exported = trainer.finish()
            sample = trainer.replay.rows[0]
            for extension in ("torchscript", "onnx"):
                policy = Policy(exported[extension]); self.assertTrue(policy.late_selection)
                self.assertEqual(policy.config["architecture"], VERSION)
                requests = policy.predict(sample["observation"].tolist(), sample["action_mask"].astype(int).tolist())
                action = requests.index(1) if any(requests) else 4
                self.assertTrue(sample["action_mask"][action])
                self.assertEqual(policy.timing["camera_range"], cfg.signals.camera_range_m)
            before = copy.deepcopy(trainer.model.state_dict()); optimizer = copy.deepcopy(trainer.optimizer.state_dict())
            expected_rng = copy.deepcopy(trainer.rng.bit_generator.state)
            expected_sampler = copy.deepcopy(trainer.traffic_rng.bit_generator.state)
            resumed_cfg = copy.deepcopy(cfg); resumed_cfg.paths.resume_checkpoint = str(root/"run/training_state.pt")
            resumed_cfg.paths.output_dir = str(root/"resume"); resumed_cfg.learning.total_decisions = 5
            resumed = NativeTrainer(resumed_cfg).prepare()
            self.assertEqual(resumed.steps, trainer.steps); self.assertEqual(resumed.updates, trainer.updates)
            self.assertEqual(resumed.rng.bit_generator.state, expected_rng)
            self.assertEqual(resumed.traffic_rng.bit_generator.state, expected_sampler)
            self.assertEqual(len(resumed.replay.rows), len(trainer.replay.rows))
            for key, value in before.items(): self.assertTrue(torch.equal(value, resumed.model.state_dict()[key]))
            for index, state in optimizer["state"].items():
                for name, value in state.items(): torch.testing.assert_close(value, resumed.optimizer.state_dict()["state"][index][name])
            report = json.loads((root/"run/training_report.json").read_text())
            self.assertEqual(report["engine"], "Native"); self.assertIn("final_test", report["live"])
            self.assertTrue((root/"run/greedy_validation_performance.png").is_file())
            changed = copy.deepcopy(resumed_cfg); changed.signals.camera_range_m = 60
            changed.paths.output_dir = str(root/"changed")
            with self.assertRaisesRegex(ValueError, "contract"): NativeTrainer(changed).prepare()

    def test_native_max_red_interventions_keep_masks_and_are_reported(self):
        with tempfile.TemporaryDirectory() as temporary, contextlib.redirect_stdout(io.StringIO()):
            cfg = self.cfg(Path(temporary)); cfg.signals.max_red_s = 5.
            trainer = NativeTrainer(cfg).prepare()
            row = trainer.rollout(314159, 4, 40., policy="actuated", collect=True, stage="demonstration")
            self.assertGreater(row["forced_switches"], 0)
            self.assertTrue(all(r["duration_s"] >= 0 for r in trainer.replay.rows))
            self.assertTrue(any(r["contains_forced_switch"] for r in trainer.replay.rows))
            original = list(trainer.replay.rows)
            imported_cfg = copy.deepcopy(cfg); imported_cfg.paths.output_dir = str(Path(temporary)/"imported")
            imported_cfg.paths.dataset_dir = row["directory"]; imported_cfg.learning.demonstration_episodes = 0
            imported = NativeTrainer(imported_cfg).prepare(); imported.bootstrap()
            self.assertEqual(len(original), len(imported.replay.rows))
            for live, recorded in zip(original, imported.replay.rows):
                self.assertEqual(live["action"], recorded["action"])
                self.assertEqual(live["contains_forced_switch"], recorded["contains_forced_switch"])
                self.assertAlmostEqual(live["reward"], recorded["reward"])
                self.assertAlmostEqual(live["duration_s"], recorded["duration_s"])
            manifest = Path(temporary)/"training_report.json"
            manifest.write_text(json.dumps(dict(engine="Native", live=dict(
                demonstrations=[row], episodes=[dict(completed=False, directory="missing-incomplete")],
                validation_rollouts=[dict(episodes=[dict(completed=True, directory="missing-validation")])],
                final_test=dict(directory="missing-test")))))
            manifest_cfg = copy.deepcopy(cfg); manifest_cfg.paths.output_dir = str(Path(temporary)/"manifest-import")
            manifest_cfg.paths.dataset_dir = str(manifest); manifest_cfg.learning.demonstration_episodes = 0
            rebuilt = NativeTrainer(manifest_cfg).prepare(); rebuilt.bootstrap()
            self.assertEqual(len(original), len(rebuilt.replay.rows))

    def test_new_notebook_config_is_complete_and_does_not_touch_previous_notebooks(self):
        from create_native_notebook_20261210 import main
        import create_native_notebook_20261210 as generator
        old = {p: p.read_bytes() for p in (ROOT/"training script").glob("*1232026*.ipynb")}
        with tempfile.TemporaryDirectory() as temporary:
            target = Path(temporary)/"new.ipynb"
            with patch.object(generator, "OUTPUT", target), contextlib.redirect_stdout(io.StringIO()): main()
            book = json.loads(target.read_text(encoding="utf-8"))
            for item in book["cells"]:
                if item["cell_type"] == "code": compile("".join(item["source"]), item["id"], "exec")
            source = "\n".join("".join(c["source"]) for c in book["cells"])
            self.assertNotIn("classification_notebook", source)
            self.assertNotIn("RESUME_WEIGHTS", source)
            self.assertIn("730824140", source)
            self.assertIn("trainer.train()", source)
            self.assertIn("return_horizon_s=", source)
            # Regeneration preserves user-edited controls within v2.
            for item in book["cells"]:
                if item["id"] == "learning":
                    item["source"] = "".join(item["source"]).replace("total_decisions=60000", "total_decisions=321").splitlines(keepends=True)
            target.write_text(json.dumps(book), encoding="utf-8")
            with patch.object(generator, "OUTPUT", target), contextlib.redirect_stdout(io.StringIO()): main()
            updated = json.loads(target.read_text(encoding="utf-8"))
            self.assertIn("total_decisions=321", "".join(next(c["source"] for c in updated["cells"] if c["id"] == "learning")))
        for path, content in old.items(): self.assertEqual(path.read_bytes(), content)


if __name__ == "__main__": unittest.main()

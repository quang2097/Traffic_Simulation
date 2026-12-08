import csv
import json
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from traffic_observations import sensor_noise, FEATURES, SCHEMA, LEGACY_SCHEMA, LEGACY_FEATURES
from traffic_rl_env import TrafficLightEnv
from train_traffic_policy import DuelingPolicy, export_policy, batch_tensors, loss_for_batch, load_dataset, split_by_seed, split_forced_transitions
from rl_policy_worker import Policy

CONTROLLER = dict(tg=5, min_green=1, tr=2, yellow=1, max_red=20, decision_interval=1, camera_range=50, short_limit=15, moderate_limit=35)


class PracticalTests(unittest.TestCase):
    def test_queue_mask_locks_and_classifier_noise(self):
        state = np.zeros((4, 5), dtype=np.float32)
        state[:, 3:] = -1;state[0, 1:3] = [2, 6]
        state[1, 0] = 1;state[3, 0] = 3
        cases = [state.copy() for _ in range(9)]
        cases[1][:, 0] = 0
        cases[2][0, 4] = 5  # Tg.
        cases[3][0, 1] = 1  # Yellow.
        cases[4][:, 1] = 0;cases[4][1, 3] = 8  # Tr.
        cases[5][0, 2] = 4.99  # Minimum green.
        cases[6][1, 1] = 2  # Conflicting greens.
        cases[7][:, 1] = 0  # No service green.
        cases[8][3, 1] = -1  # Unused group.
        model = DuelingPolicy(np.zeros(20), np.ones(20), 5, min_green=5).eval()
        observations = torch.from_numpy(np.stack(cases).reshape(-1, 20))
        masks = model.compute_action_mask(observations).tolist()
        self.assertEqual(masks[0], [False, True, False, True, True])
        self.assertEqual(masks[1:8], [[False]*4+[True]]*7)
        self.assertEqual(masks[8], [False, True, False, False, True])
        with torch.no_grad():
            values = model(observations)
        self.assertTrue((values[~torch.tensor(masks)] == -1e9).all())
        traced = torch.jit.trace(model, observations[:1])
        self.assertEqual(traced.compute_action_mask(observations).tolist(), masks)
        row = dict(observation=state.reshape(-1).tolist(), next_observation=state.reshape(-1).tolist(),
                   action=1, reward=-1, duration_s=1, terminated=False,
                   action_mask=[0, 1, 0, 1, 1], next_action_mask=[0, 1, 0, 1, 1])
        def dropout(x, *args):
            noisy = x.copy();noisy[:, 0] = 0;return noisy
        with patch("train_traffic_policy.sensor_noise", side_effect=dropout):
            batch = batch_tensors([row], "cpu", np.random.default_rng(1))
        self.assertEqual(batch[0][0, 5], 1)
        self.assertEqual(batch[6].tolist(), [[False, True, False, False, True]])
        self.assertEqual(batch[7].tolist(), [[False]*4+[True]])
        env = TrafficLightEnv.__new__(TrafficLightEnv);env.noisy=True;env.rng=np.random.default_rng(1);env.camera_range=50
        result = dict(observation=state.tolist(), observation_schema=SCHEMA, action_mask=[0,1,0,1,1])
        with patch("traffic_rl_env.sensor_noise", side_effect=dropout):
            observed = env._observation(result)
        self.assertTrue((observed[:, 0] == 0).all())
        self.assertEqual(result["action_mask"], [0,0,0,0,1])
        loss, _ = loss_for_batch(model, model, batch)
        self.assertTrue(torch.isfinite(loss))

    def test_measurement_noise_preserves_controller_clocks(self):
        x = np.array([[3, 2, 7, -1, 3], [0, 0, 8, 2, -1]], dtype=np.float32)
        a = sensor_noise(x, np.random.default_rng(42))
        b = sensor_noise(x, np.random.default_rng(42))
        np.testing.assert_array_equal(a, b)
        np.testing.assert_array_equal(a[:, 1:], x[:, 1:])
        self.assertTrue(np.isin(a[:, 0], [0, 1, 2, 3]).all())
        varied = np.tile(x[0], (1000, 1))
        noisy = sensor_noise(varied, np.random.default_rng(1))
        self.assertTrue((noisy[:, 0] != varied[:, 0]).any())
        np.testing.assert_array_equal(noisy[:, 1:], varied[:, 1:])

    def test_duplicate_files_are_proven_before_quarantine(self):
        from audit_traffic_dataset import duplicate_files
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            row = dict(session_id="unique-run", schema=5, observation=[0]*10)
            canonical = root/"transitions.jsonl"
            canonical.write_text(json.dumps(row)+"\n")
            clone = root/"transitions (1).jsonl"
            row.pop("session_id")
            clone.write_text(json.dumps(row)+"\n")
            different = root/"transitions (2).jsonl"
            different.write_text(json.dumps(dict(row, schema=4))+"\n")
            self.assertEqual(len(duplicate_files(root)), 1)
            self.assertTrue(clone.exists())
            archived = duplicate_files(root, quarantine=True)
            self.assertEqual(len(archived), 1)
            self.assertFalse(clone.exists())
            self.assertTrue(Path(archived[0]["archived_as"]).exists())
            self.assertTrue(canonical.exists() and different.exists())

    def test_elapsed_discount_and_truncation_bootstrap(self):
        class Constant(torch.nn.Module):
            def __init__(self, values):
                super().__init__();self.register_buffer("values", torch.tensor(values, dtype=torch.float32))
            def forward(self, x):
                return self.values.expand(len(x), -1)
        row = dict(observation=[0]*10, next_observation=[0]*10, action=2, reward=-1,
                   duration_s=2, terminated=False, action_mask=[0, 0, 1], next_action_mask=[1, 0, 1])
        model, target = Constant([3, 5, 4]), Constant([10, 20, 30])
        _, td = loss_for_batch(model, target, batch_tensors([row], "cpu"), gamma=.5, cql=0)
        self.assertAlmostEqual(float(td), 2)
        row["terminated"] = True
        _, td = loss_for_batch(model, target, batch_tensors([row], "cpu"), gamma=.5, cql=0)
        self.assertAlmostEqual(float(td), 4.5)

    def test_multi_group_exports_masks_and_native_transport(self):
        torch.set_num_threads(1)
        with tempfile.TemporaryDirectory() as temporary:
            for groups in (4, 64):
                model = DuelingPolicy(np.zeros(groups*5), np.ones(groups*5), groups+1)
                with torch.no_grad():
                    for parameter in model.parameters():
                        parameter.zero_()
                    model.advantage.bias[groups-1] = 10
                output = Path(temporary)/str(groups)
                path = export_policy(model, dict(group_count=groups, controller=CONTROLLER), output, {})
                for weights in (path, output/"traffic_policy.onnx"):
                    policy = Policy(weights)
                    observation = np.zeros((groups, 5), dtype=np.float32)
                    observation[:, 3:] = -1;observation[0, 1:3] = [2, 6];observation[-1, 0] = 3
                    mask = [0]*(groups+1);mask[-1] = mask[-2] = 1
                    self.assertEqual(policy.predict(observation.reshape(-1).tolist(), mask), [0]*(groups-1)+[1])
                    empty = observation.copy();empty[-1, 0] = 0
                    self.assertEqual(policy.predict(empty.reshape(-1).tolist(), mask), [0]*groups)
                    mask[-2] = 0
                    self.assertEqual(policy.predict(observation.reshape(-1).tolist(), mask), [0]*groups)
                    native = ROOT/"build/practical_policy_runtime_tests.exe"
                    if native.exists():
                        result = subprocess.run([str(native), sys.executable, str(ROOT/"scripts/rl_policy_worker.py"), str(weights), str(groups)], capture_output=True, text=True, timeout=60)
                        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                if groups == 4:
                    old = DuelingPolicy(np.zeros(groups*8), np.ones(groups*8), groups+1).eval()
                    with torch.no_grad():
                        for parameter in old.parameters():
                            parameter.zero_()
                        old.advantage.bias[-2] = 10
                    old_path = output/"old_eight.pt"
                    torch.jit.trace(old, torch.zeros(1, groups*8)).save(str(old_path))
                    config = json.loads(Path(str(path)+".json").read_text())
                    config.update(observation_schema=LEGACY_SCHEMA, feature_names=list(LEGACY_FEATURES))
                    Path(str(old_path)+".json").write_text(json.dumps(config))
                    legacy = Policy(old_path)
                    self.assertFalse(legacy.classification)
                    self.assertEqual(legacy.predict([0.]*(groups*8), [1]*(groups+1)), [0, 0, 0, 1])
                    if native.exists():
                        result = subprocess.run([str(native), sys.executable, str(ROOT/"scripts/rl_policy_worker.py"), str(old_path), str(groups)], capture_output=True, text=True, timeout=60)
                        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                ui = ROOT/"build/sumo_ui_smoke.exe"
                if groups == 4 and ui.exists():
                    result = subprocess.run([str(ui), "policy-practical", sys.executable, str(path)], capture_output=True, text=True, timeout=60, cwd=ROOT/"build")
                    self.assertEqual(result.returncode, 0, result.stdout+result.stderr)

    def test_live_record_train_and_export_contract(self):
        fixture = ROOT/"tests/fixtures/signal-compliance"
        with tempfile.TemporaryDirectory() as temporary:
            dataset = Path(temporary)/"dataset"
            for seed in (74, 75):
                with TrafficLightEnv(fixture/"custom-map3.png", fixture/"seven-lane-routing4.nodes", fixture/"seven-lane-routing4.nodes.signals", dataset,
                                     groups="0,1,2,3", observation_schema="practical-v1", duration=32, decision_interval=1, max_red=10,
                                     tg=5, tr=2, yellow=1, min_green=1, camera_range=50, reward_profile='legacy',switch_penalty=.5,
                                     min_rate=.1, max_rate=.2, zero_probability=0) as env:
                    obs, info = env.reset(seed)
                    self.assertEqual(obs.shape, (4, 5))
                    ended = False
                    durations = []
                    while not ended:
                        legal = np.flatnonzero(info["action_mask"])
                        action = int(legal[0])
                        obs, reward, terminated, truncated, info = env.step(action)
                        durations.append(info["duration_s"])
                        ended = terminated or truncated
                    self.assertTrue(truncated and not terminated)
                    self.assertTrue(any(dt >= 8 for dt in durations))
                    self.assertEqual(info["physical_collisions"], 0)
                    with (Path(info["directory"])/"groups.csv").open() as stream:
                        samples = list(csv.DictReader(stream))
                    self.assertTrue(any(float(row["tg_remaining_s"]) > 0 for row in samples))
                    metadata = json.loads((Path(info["directory"])/"metadata.json").read_text())
                    self.assertEqual(metadata["mandatory_timer_order"], ["Tg", "yellow", "Tr"])
                    self.assertEqual(metadata["locked_action_rule"], "hold_only")
                    directory = Path(info["directory"])
                    own = [json.loads(line) for line in (directory/"transitions.jsonl").read_text().splitlines()]
                    self.assertTrue(all(r["session_id"] == directory.name for r in own))
                    self.assertEqual(metadata["camera_range_m"], 50)
                    self.assertEqual(metadata["short_limit_m"], 15)
                    self.assertIn("camera_range_m 50 short_limit_m 15 moderate_limit_m 35", (directory/"map.png.signals").read_text())
            rows, meta, skipped = load_dataset(dataset)
            combined = dataset/"transitions.jsonl"
            original = combined.read_text()
            combined.write_text(original+original)
            with self.assertRaisesRegex(ValueError, "Duplicate"):
                load_dataset(dataset)
            combined.write_text(original)

            train, validation = split_by_seed(rows)
            self.assertFalse({r["seed"] for r in train} & {r["seed"] for r in validation})
            self.assertEqual(meta["controller"]["tg"], 5)
            self.assertEqual(skipped, 0)
            self.assertEqual(len({r["session_id"] for r in rows}), 2)
            for row in rows:
                self.assertEqual(row["queue_code"], row["observation"][::5])
                self.assertEqual(row["next_queue_code"], row["next_observation"][::5])
                self.assertEqual(len(row["observation"]), 20)
                self.assertTrue(row["action_mask"][row["action"]])
                self.assertAlmostEqual(sum(row["rewards"]), row["reward"], places=6)
                self.assertAlmostEqual(row["reward"], -row["observed_delay_delta_s"]-.5*row["switches_during_transition"], places=6)
            output = Path(temporary)/"weights"
            command = [sys.executable, str(ROOT/"scripts/train_traffic_policy.py"), str(dataset), "--output", str(output),
                       "--updates", "3", "--batch-size", "4", "--online-steps", "3", "--online-duration", "32", "--online-max-vehicles", "20", "--camera-groups", "0,1,2,3",
                       "--map", str(fixture/"custom-map3.png"), "--nodes", str(fixture/"seven-lane-routing4.nodes"), "--signals", str(fixture/"seven-lane-routing4.nodes.signals")]
            result = subprocess.run(command, capture_output=True, text=True, timeout=120)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            eligible, forced = split_forced_transitions(rows)
            self.assertGreater(len(forced), 0)
            clean_train, clean_validation = split_by_seed(eligible)
            report = json.loads((output/"training_report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["stage1_excluded_forced_switch_rows"], len(forced))
            self.assertEqual(report["training_rows"], len(clean_train))
            self.assertEqual(report["validation_rows"], len(clean_validation))
            self.assertEqual(report["controller"]["max_red"], 10)
            exported = torch.jit.load(str(output/"traffic_policy.pt"))
            expected_mean = np.asarray([r["observation"] for r in clean_train], dtype=np.float32).mean(0)
            np.testing.assert_allclose(exported.obs_mean.numpy(), expected_mean, atol=1e-6)
            policy = Policy(output/"traffic_policy.pt")
            self.assertEqual(policy.groups, 4)
            self.assertEqual(policy.config["feature_names"], list(FEATURES))


if __name__ == "__main__":
    unittest.main()

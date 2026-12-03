"""Inference/export contracts from train (3), with no training/Colab execution."""
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from rl_policy_worker import Policy


def reference(features, groups=4, deep=False):
    path = ROOT/"tests/fixtures/train-dueling"/("classification_network.py" if features == 5 else "grouped_network.py")
    spec = importlib.util.spec_from_file_location("notebook_reference_"+str(features), path)
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    if features == 5:
        network = module.DeepTrafficQNetwork if deep else module.TrafficQNetwork
        model = network(group_count=groups, min_green_s=1)
    else:
        model = module.TrafficQNetwork(obs_dim=groups*14, act_dim=groups+1, min_green=1,
                                      obs_mean=np.arange(groups*14, dtype=np.float32)*.1,
                                      obs_std=np.arange(groups*14, dtype=np.float32)%5+1)
    with torch.no_grad():
        for parameter in model.parameters():
            parameter.zero_()
        head = model.adv_head if features == 5 else model.adv_head[2]
        head.bias[-2] = 10
    return model.eval()


def observation(features, groups):
    state = np.zeros((groups, features), dtype=np.float32)
    phase, age, tr = (1, 2, 3) if features == 5 else (4, 5, 7)
    state[:, phase] = -1;state[:, tr] = -1
    if features == 5:
        state[:, 4] = -1
    state[0, phase] = 2;state[0, age] = 6
    state[-1, phase] = 0;state[-1, 0] = 3
    return state


class NotebookPolicyTests(unittest.TestCase):
    def test_torchscript_onnx_cpp_and_ui(self):
        torch.set_num_threads(1)
        with tempfile.TemporaryDirectory() as temporary:
            for features, deep in ((5, False), (5, True), (14, False)):
                directory = Path(temporary)/(str(features)+("-deep" if deep else ""));directory.mkdir()
                model = reference(features, deep=deep)
                example = torch.zeros(1, features*4)
                path = directory/"traffic_policy.pt"
                torch.jit.trace(model, example).save(str(path))
                onnx = directory/"traffic_policy.onnx"
                torch.onnx.export(model, example, str(onnx), input_names=["observation"], output_names=["q_values"],
                                  dynamic_axes={"observation": {0: "batch"}, "q_values": {0: "batch"}},
                                  opset_version=17, dynamo=False)
                state = observation(features, 4)
                mask = [0, 0, 0, 1, 1]
                for exported in (path, onnx):
                    policy = Policy(exported)
                    self.assertEqual(policy.algorithm, "DuelingDQN")
                    self.assertEqual((policy.groups, policy.features), (4, features))
                    self.assertEqual(policy.restore_mask, 2 if exported == path else 0)
                    self.assertEqual(policy.predict(state.reshape(-1).tolist(), mask), [0, 0, 0, 1])
                    empty = state.copy();empty[-1, 0] = 0
                    self.assertEqual(policy.predict(empty.reshape(-1).tolist(), mask), [0]*4)
                    self.assertEqual(policy.predict(state.reshape(-1).tolist(), [0,0,0,0,1]), [0]*4)
                    rng = np.random.default_rng(42)
                    batch = np.tile(state.reshape(1, -1), (12, 1))
                    batch[:, ::features] = rng.integers(0, 4, (12, 4))
                    phase = 1 if features == 5 else 4
                    batch[2, phase] = 1
                    with torch.no_grad():
                        expected = model(torch.from_numpy(batch)).numpy()
                    if exported == onnx:
                        actual = policy.model.run(None, {"observation": batch})[0]
                    else:
                        actual = policy.model(torch.from_numpy(batch)).detach().numpy()
                    np.testing.assert_allclose(actual, expected, atol=1e-5, rtol=1e-5)
                    native = ROOT/"build/practical_policy_runtime_tests.exe"
                    if native.exists():
                        result = subprocess.run([str(native), sys.executable, str(ROOT/"scripts/rl_policy_worker.py"),
                                                 str(exported), "4", str(features)], capture_output=True, text=True, timeout=45)
                        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                # Partial metadata must not overwrite the UI's configured Tg/Tr/yellow/camera.
                ui = ROOT/"build/sumo_ui_smoke.exe"
                if ui.exists():
                    result = subprocess.run([str(ui), "policy-notebook", sys.executable, str(path)],
                                            capture_output=True, text=True, timeout=60, cwd=ROOT/"build")
                    self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                meta = dict(schema=3, group_count=4, obs_dim=4*features, act_dim=5,
                            hold_action=4, min_green_seconds=1, yellow_seconds=1, tr_seconds=2)
                (directory/"model_meta.json").write_text(json.dumps(meta), encoding="utf-8")
                for exported in (path, onnx):
                    policy = Policy(exported)
                    self.assertEqual(policy.restore_mask, 14)
                    self.assertEqual((policy.timing["tr"], policy.timing["yellow"]), (2, 1))
                from export_notebook_weights import export_notebook_weights
                profile = dict(Tg_s=5, min_green_s=1, Tr_s=2, yellow_s=1, max_red_s=60,
                               decision_interval_s=1, camera_range_m=37, short_limit_m=11, moderate_limit_m=26)
                portable = directory/"portable"
                exported = export_notebook_weights(model, profile, portable, state.reshape(1, -1))
                self.assertEqual(exported["inputs"], 4*features)
                for name in ("traffic_policy.pt", "traffic_policy.onnx"):
                    policy = Policy(portable/name)
                    self.assertEqual(policy.restore_mask, 511)
                    self.assertEqual(policy.predict(state.reshape(-1).tolist(), mask), [0,0,0,1])
                meta["obs_dim"] += 1
                (directory/"model_meta.json").write_text(json.dumps(meta), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "does not match"):
                    Policy(path)

    def test_scaled_weights_and_timers_are_validated(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/"traffic_policy.pt"
            for field in ("obs_scale", "min_green_t"):
                model = reference(5)
                with torch.no_grad():
                    getattr(model, field).fill_(0 if field == "obs_scale" else -1)
                torch.jit.trace(model, torch.zeros(1, 20)).save(str(path))
                with self.assertRaisesRegex(ValueError, "normalization|minimum-green"):
                    Policy(path)


if __name__ == "__main__":
    unittest.main()

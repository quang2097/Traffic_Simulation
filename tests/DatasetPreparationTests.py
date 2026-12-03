import ast
import csv
import json
import subprocess
import sys
import tempfile
import typing
import unittest
from pathlib import Path

import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from train_traffic_policy import load_dataset, split_forced_transitions
from traffic_rl_env import TrafficLightEnv


class DatasetPreparationTests(unittest.TestCase):
    def test_empty_groups_hold_until_maximum_red_forces_relief(self):
        fixture = ROOT / "tests/fixtures/signal-compliance"
        with tempfile.TemporaryDirectory() as temporary:
            with TrafficLightEnv(fixture/"custom-map3.png", fixture/"seven-lane-routing4.nodes",
                                 fixture/"seven-lane-routing4.nodes.signals", temporary,
                                 groups="0,1,2,3", duration=96, tg=8, yellow=3, tr=8, min_green=5,
                                 max_red=60, zero_probability=1, max_vehicles=10) as env:
                observation, info = env.reset(42)
                ended = False
                while not ended:
                    self.assertTrue((observation[:, 0] == 0).all())
                    self.assertEqual(info["action_mask"], [0,0,0,0,1])
                    observation, _, terminated, truncated, info = env.step(4)
                    ended = terminated or truncated
            rows = [json.loads(line) for line in (Path(temporary)/"transitions.jsonl").read_text(encoding="utf-8").splitlines()]
            at_sixteen = next(r for r in rows if abs(r["time"]-16)<1e-6)
            self.assertEqual(at_sixteen["action_mask"], [0,0,0,0,1])
            self.assertEqual(at_sixteen["action"], 4)
            self.assertEqual(at_sixteen["reward"], 0)
            self.assertTrue(any(r["forced_switch"] and r["switches_during_transition"]>0 for r in rows))
            self.assertTrue(all(r["action"]==4 and (r["forced_switch"] or r["switches_during_transition"]==0) for r in rows))
            path = Path(temporary)/rows[0]["session_id"]/"metadata.json"
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["max_red_s"], 60)

    def test_notebook_network_blocks_empty_and_nonred_targets(self):
        notebook = json.loads((ROOT / "training script/train.ipynb").read_text(encoding="utf-8"))
        source = next("".join(c["source"]) for c in notebook["cells"]
                      if "class TrafficQNetwork" in "".join(c["source"]))
        definitions = [node for node in ast.parse(source).body if isinstance(node, ast.ClassDef)]
        scope = dict(vars(typing), np=np, torch=torch, nn=nn)
        exec(compile(ast.Module(body=definitions, type_ignores=[]), "notebook-network", "exec"), scope)
        model = scope["TrafficQNetwork"](hidden_dims=(16, 8)).eval()
        state = torch.zeros(1, 28);state[:, 7] = state[:, 21] = -1
        state[:, 4] = 2;state[:, 5] = 6
        self.assertEqual(model.compute_action_mask(state).tolist(), [[False, False, True]])
        state[:, 14] = 1
        self.assertEqual(model.compute_action_mask(state).tolist(), [[False, True, True]])
        state[:, 18] = 2
        self.assertEqual(model.compute_action_mask(state).tolist(), [[False, False, True]])
        state[:, 18] = 0;state[:, 7] = 8
        self.assertEqual(model.compute_action_mask(state).tolist(), [[False, False, True]])

    def test_filter_preserves_macro_step_boundaries(self):
        before = dict(forced_switch=False, time=0, next_time=52, duration_s=52,
                      next_observation=[11]*20, next_action_mask=[0, 0, 0, 0, 1])
        intervention = dict(forced_switch=True, time=52, next_time=92, duration_s=40,
                            action=0, switches_during_transition=2, reward=-240.13)
        after = dict(forced_switch=False, time=92, next_time=93, duration_s=1)
        original = json.dumps([before, intervention, after])
        eligible, forced = split_forced_transitions([before, intervention, after])
        self.assertEqual(eligible, [before, after])
        self.assertEqual(forced, [intervention])
        self.assertIs(eligible[0], before)
        self.assertEqual(eligible[0]["next_time"], 52)
        self.assertEqual(eligible[0]["next_observation"], [11]*20)
        self.assertEqual(json.dumps([before, intervention, after]), original)
        self.assertEqual(split_forced_transitions([intervention]), ([], [intervention]))
        for value in (None, 1, "false"):
            with self.assertRaisesRegex(ValueError, "boolean"):
                split_forced_transitions([dict(forced_switch=value)])

    def test_title_three_notebook_filters_without_discarding_raw_sessions(self):
        notebook = json.loads((ROOT / "training script/train.ipynb").read_text(encoding="utf-8"))
        source = next("".join(c["source"]) for c in notebook["cells"]
                      if "".join(c["source"]).startswith("#@title 3."))
        definitions = [node for node in ast.parse(source).body if isinstance(node, ast.FunctionDef)]
        scope = dict(vars(typing), Path=Path, np=np, json=json)
        exec(compile(ast.Module(body=definitions, type_ignores=[]), "notebook-loader", "exec"), scope)
        rows = [dict(observation=[1]*28, next_observation=[11]*28, time=0, next_time=52,
                     action=0, reward=-1, forced_switch=False, session_id="run", seed=42),
                dict(observation=[11]*28, next_observation=[77]*28, time=52, next_time=92,
                     action=0, reward=-240.13, forced_switch=True, session_id="run", seed=42),
                dict(observation=[77]*28, next_observation=[88]*28, time=92, next_time=93,
                     action=2, reward=-2, forced_switch=False, done=True, session_id="run", seed=42)]
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "transitions.jsonl"
            path.write_text("".join(json.dumps(r)+"\n" for r in rows), encoding="utf-8")
            result = scope["load_transitions"](path)
            self.assertEqual(result["excluded_forced_switch_rows"], 1)
            self.assertEqual(len(result["sessions"]["run"]), 3)
            np.testing.assert_array_equal(result["times"], [0, 92])
            np.testing.assert_array_equal(result["next_obs"][0], [11]*28)
            np.testing.assert_array_equal(result["rewards"], [-1, -2])
            path.write_text(json.dumps(rows[1])+"\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "No Stage 1 rows"):
                scope["load_transitions"](path)

    def test_exported_camera_settings_match_for_25_and_50_metres(self):
        fixture = ROOT / "tests/fixtures/signal-compliance"
        binary = ROOT / "build/traffic_training.exe"
        with tempfile.TemporaryDirectory() as temporary:
            for camera, short, moderate in ((25, 10, 20), (50, 15, 35)):
                output = Path(temporary) / str(camera)
                result = subprocess.run([
                    str(binary), "--map", str(fixture/"custom-map3.png"),
                    "--nodes", str(fixture/"seven-lane-routing4.nodes"),
                    "--signals", str(fixture/"seven-lane-routing4.nodes.signals"),
                    "--output", str(output), "--groups", "0,1,2,3", "--episodes", "2",
                    "--duration", "1", "--seed", "30", "--max-red", "60",
                    "--tg", "8", "--yellow", "3", "--tr", "8", "--min-green", "8",
                    "--camera-range", str(camera), "--short-limit", str(short),
                    "--moderate-limit", str(moderate), "--zero-probability", "1"
                ], capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                rows, metadata, skipped = load_dataset(output)
                self.assertEqual(skipped, 0)
                self.assertEqual(metadata["controller"]["camera_range"], camera)
                self.assertEqual(metadata["controller"]["max_red"], 60)
                self.assertEqual(len({r["session_id"] for r in rows}), 2)
                self.assertTrue(all(r["action_mask"] == [0, 0, 0, 0, 1] and
                                    r["next_action_mask"] == [0, 0, 0, 0, 1] for r in rows))
                directory = output/rows[0]["session_id"]
                meta = json.loads((directory/"metadata.json").read_text(encoding="utf-8"))
                self.assertEqual([meta[k] for k in ("Tg_s", "yellow_s", "Tr_s")], [8, 3, 8])
                with (directory/"camera_groups.csv").open(encoding="utf-8") as stream:
                    self.assertTrue(all(float(r["camera_range_m"]) == camera for r in csv.DictReader(stream)))
                path = directory/"map.png.signals"
                original = path.read_text(encoding="utf-8")
                self.assertIn(f"camera_range_m {camera} short_limit_m {short} moderate_limit_m {moderate}", original)
                path.write_text(original.replace(f"camera_range_m {camera}", "camera_range_m 99", 1), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "camera settings"):
                    load_dataset(output)
                path.write_text(original, encoding="utf-8")


if __name__ == "__main__":
    unittest.main()

"""Permutation augmentation preserves real transition contracts and seed splits."""
import contextlib
import copy
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
sys.path.insert(0, str(ROOT/"tests"))
from augment_traffic_dataset import Permutations, augment_dataset, permute_row
from classification_notebook import load_schema5_dataset, split_dataset, learning_reward, TrafficQNetwork, TrainConfig, train_offline_cql
from ClassificationNotebookTests import fixture
from CameraObservationTests import camera_fixture
from CameraTimingTests import timed_fixture
from WaitFairnessTests import fair_fixture
from LateDecisionTests import record


class DatasetAugmentationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def test_group_summaries_and_timed_cameras_keep_training_contracts(self):
        factories = (fixture, camera_fixture, timed_fixture, fair_fixture,
                     lambda p: fair_fixture(p, cameras=False))
        for make in factories:
            with self.subTest(factory=make), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                make(root/"source")
                before = {str(p.relative_to(root/"source")): p.read_bytes() for p in (root/"source").rglob("*") if p.is_file()}
                with contextlib.redirect_stdout(io.StringIO()):
                    source = load_schema5_dataset(root/"source")
                    report = augment_dataset(root/"source", root/"expanded", camera_permutations=True)
                    expanded = load_schema5_dataset(root/"expanded")
                    split = split_dataset(expanded)
                self.assertEqual(expanded["audit"]["duplicate_rows"], 0)
                self.assertEqual(expanded["audit"]["sessions"], report["output_sessions"])
                self.assertEqual(len(expanded["all_rows"]), len(source["all_rows"])*report["variants_per_episode"])
                by_key = {(r["session_id"], r["time"], r["next_time"]): r for r in source["all_rows"]}
                for row in expanded["all_rows"]:
                    meta = json.loads((root/"expanded"/row["session_id"]/"metadata.json").read_text())
                    provenance = meta["augmentation"]
                    original = by_key[(provenance["source_session_id"], row["time"], row["next_time"])]
                    expected = permute_row(original, source["meta"], provenance["group_source_to_target"],
                                           provenance["camera_source_to_target"], row["session_id"])
                    # The loader supplies default flags/order on both sides.
                    for key in original:
                        self.assertEqual(row[key], expected[key], key)
                    self.assertEqual(row["seed"], original["seed"])
                seeds = [{r["seed"] for r in split[name]} for name in ("train", "validation", "test")]
                self.assertTrue(all(seeds))
                self.assertFalse(seeds[0]&seeds[1] or seeds[0]&seeds[2] or seeds[1]&seeds[2])
                self.assertEqual(before, {str(p.relative_to(root/"source")): p.read_bytes() for p in (root/"source").rglob("*") if p.is_file()})

    def test_camera_swaps_and_inverse_remap_every_indexed_field(self):
        meta = dict(schema=9, group_count=4, observation_schema="traffic_queue_cameras_v4",
                    camera_layout=[dict(signal_id=i+1, group=g) for i, g in enumerate((0, 1, 2, 3, 0, 1, 2, 3))])
        plan = Permutations(meta, True)
        self.assertEqual((plan.group_count, plan.camera_count, plan.count), (24, 16, 384))
        mappings = list(plan)
        self.assertEqual(len(set(mappings)), 384)
        one_queue = dict(observation=[1]+[0]*35, next_observation=[1]+[0]*35,
                         action=4, action_mask=[0, 0, 0, 0, 1], next_action_mask=[0, 0, 0, 0, 1])
        positions = {tuple(permute_row(one_queue, meta, g, c, "example")["observation"][:8]) for g, c in mappings}
        self.assertEqual(positions, {tuple(int(i == j) for i in range(8)) for j in range(8)})
        groups, cameras = next((g, c) for g, c in mappings if g == (2, 0, 3, 1) and c[0] > c[4])
        row = dict(session_id="old", observation=list(range(36)), next_observation=list(range(100, 136)),
            action=1, action_mask=[0, 1, 1, 0, 1], next_action_mask=[1, 0, 0, 1, 1], agent_actions=[0, 1, 0, 0],
            rewards=[-1, -2, -3, -4], reward=-10, duration_s=20, reward_trace=[[0, 20, 10]], forced_switch=True,
            decision_kind="green", next_decision_kind="select_green")
        for prefix in ("", "next_"):
            for key in ("queue_code", "time_since_green_s", "last_green_at_s"):
                row[prefix+key] = list(range(4))
            for key in ("camera_queue_code", "camera_queue_age_s", "camera_queue_changed_at_s"):
                row[prefix+key] = list(range(8))
        original = copy.deepcopy(row)
        moved = permute_row(row, meta, groups, cameras, "new")
        self.assertEqual(moved["action"], groups[1])
        self.assertEqual(moved["observation"][cameras[0]], 0)
        self.assertEqual(moved["observation"][8+cameras[0]], 8)
        self.assertEqual(moved["observation"][16+5*groups[1]:21+5*groups[1]], row["observation"][21:26])
        inverse_groups = tuple(groups.index(i) for i in range(4))
        inverse_cameras = tuple(cameras.index(i) for i in range(8))
        restored = permute_row(moved, meta, inverse_groups, inverse_cameras, "old")
        self.assertEqual(restored, original)
        self.assertEqual(row, original)
        row["action"] = 4
        self.assertEqual(permute_row(row, meta, groups, cameras, "new")["action"], 4)

    def test_fixed_order_only_rotates_and_unequal_groups_do_not_swap(self):
        meta = dict(schema=5, group_count=4, observation_schema="traffic_queue_class_v1", group_order="fixed")
        self.assertEqual(set(Permutations(meta).group_maps()), {(0, 1, 2, 3), (1, 2, 3, 0), (2, 3, 0, 1), (3, 0, 1, 2)})
        self.assertEqual(Permutations(meta, equivalent_groups="1,3;2,4").count, 2)
        meta.update(schema=6, observation_schema="traffic_queue_cameras_v1",
                    camera_layout=[dict(signal_id=i+1, group=g) for i, g in enumerate((0, 0, 0, 1, 2, 3))])
        self.assertEqual(Permutations(meta).count, 1)
        meta["group_order"] = "free"
        self.assertEqual(Permutations(meta).count, 6)
        self.assertEqual(Permutations(meta, True).count, 36)
        with self.assertRaisesRegex(ValueError, "camera counts"):
            Permutations(meta, equivalent_groups="1,2")
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            fixture(root/"source")
            for path in (root/"source").glob("*/metadata.json"):
                value = json.loads(path.read_text()); value["group_order"] = "fixed"
                path.write_text(json.dumps(value))
            rows = [json.loads(line) for line in (root/"source/transitions.jsonl").read_text().splitlines()]
            for row in rows:
                row["group_order"] = "fixed"
                row["action_mask"] = row["next_action_mask"] = [0, 0, 0, 0, 1]
            (root/"source/transitions.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            report = augment_dataset(root/"source", root/"expanded")
            self.assertEqual(report["variants_per_episode"], 4)
            with contextlib.redirect_stdout(io.StringIO()):
                load_schema5_dataset(root/"expanded")

    def test_cli_preview_and_canonical_index_avoid_double_counting(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary); rows = fixture(root/"source")
            for sid in {r["session_id"] for r in rows}:
                (root/"source"/sid/"transitions.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows if r["session_id"] == sid))
            command = [sys.executable, "-S", str(ROOT/"scripts/augment_traffic_dataset.py"), str(root/"source"),
                       "--output", str(root/"expanded"), "--dry-run"]
            process = subprocess.run(command, capture_output=True, text=True, timeout=30)
            self.assertEqual(process.returncode, 0, process.stderr)
            report = json.loads(process.stdout)
            self.assertEqual((report["source_rows"], report["output_rows"]), (9, 216))
            self.assertFalse((root/"expanded").exists())
            (root/"source/transitions.jsonl").unlink()
            self.assertEqual(augment_dataset(root/"source", dry_run=True)["source_rows"], 9)

    def test_failures_do_not_overwrite_source_or_publish_partial_output(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary); rows = fixture(root/"source")
            for output in (root/"source", root/"source/subfolder", root):
                with self.assertRaisesRegex(ValueError, "separate"):
                    augment_dataset(root/"source", output)
            (root/"existing").mkdir()
            (root/"existing/keep.txt").write_text("preserve")
            with self.assertRaisesRegex(ValueError, "already exists"):
                augment_dataset(root/"source", root/"existing")
            self.assertEqual((root/"existing/keep.txt").read_text(), "preserve")
            with self.assertRaisesRegex(ValueError, "24 variants"):
                augment_dataset(root/"source", root/"expanded", max_variants=10)
            self.assertFalse((root/"expanded").exists())
            self.assertFalse(list(root.glob(".traffic-augment-*")))
            rows[0]["action"] = 0
            (root/"source/transitions.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            with self.assertRaisesRegex(ValueError, "Illegal logged action"):
                augment_dataset(root/"source", root/"expanded")
            self.assertFalse((root/"expanded").exists())
            self.assertFalse(list(root.glob(".traffic-augment-*")))

    def test_late_selection_and_discounted_costs_survive_augmentation_and_training(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with contextlib.redirect_stdout(io.StringIO()):
                source = record(root/"source")
                report = augment_dataset(root/"source", root/"expanded")
                data = load_schema5_dataset(root/"expanded")
                split = split_dataset(data)
            self.assertEqual(report["variants_per_episode"], 24)
            self.assertEqual(augment_dataset(root/"source", dry_run=True, camera_permutations=True)["variants_per_episode"], 384)
            self.assertEqual(data["meta"]["camera_layout"], source["meta"]["camera_layout"])
            selection = [r for r in data["rows"] if r["decision_kind"] == "select_green"]
            self.assertTrue(selection)
            self.assertTrue(all(r["action_mask"][-1] == 0 and r["action"] < 4 for r in selection))
            expected = {(r["seed"], r["time"], r["next_time"]): learning_reward(r, .97) for r in source["all_rows"]}
            for row in data["all_rows"]:
                self.assertAlmostEqual(learning_reward(row, .97), expected[(row["seed"], row["time"], row["next_time"])])
            model = TrafficQNetwork(4, (16,), 1, "free", data["meta"]["camera_layout"], True, True, True)
            config = TrainConfig(device="cpu", cql_epochs=1, cql_batch_size=8)
            with contextlib.redirect_stdout(io.StringIO()):
                history, _, _ = train_offline_cql(model, split, config)
            self.assertEqual(len(history["td_loss"]), 1)


if __name__ == "__main__":
    unittest.main()

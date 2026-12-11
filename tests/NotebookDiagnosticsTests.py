"""Title 7 must report offline-only runs without requiring live-training history."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest

import matplotlib
matplotlib.use("Agg", force=True)
import matplotlib.pyplot as plt
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
sys.path.insert(0, str(ROOT/"tests"))
from ClassificationNotebookTests import fixture
from create_colab_notebook import offline_diagnostics


class NotebookDiagnosticsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    @contextlib.contextmanager
    def notebook(self, name="train 1232026.ipynb"):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary);fixture(root/"data")
            nb = json.loads((ROOT/"training script"/name).read_text(encoding="utf-8"))
            cells = {c.get("id"): "".join(c["source"]) for c in nb["cells"]}
            module = types.ModuleType("diagnostics_fixture");sys.modules[module.__name__] = module
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    exec(compile(cells["helpers"], name, "exec"), module.__dict__)
                    module.cfg = module.TrainConfig(root_dir=str(root/"data"), output_dir=str(root/"output"), device="cpu", hidden_dims=(16,))
                    module.device = torch.device("cpu")
                    for key in ("dataset", "network"):exec(compile(cells[key], name, "exec"), module.__dict__)
                module.reward_scale = 1.;module.best_epoch = 1
                module.cql_hist = dict(td_loss=[.1], cql_loss=[.2], validation_td=[.1], validation_selection_td=[.1])
                def forbid_live(*args, **kwargs):raise AssertionError("Diagnostics must not start live training")
                module.train_live_ddqn = forbid_live
                yield module, cells, root
            finally:
                plt.close("all");sys.modules.pop(module.__name__, None)

    def diagnostics(self, module, source, root):
        before = copy.deepcopy(module.q_net.state_dict())
        with contextlib.redirect_stdout(io.StringIO()):exec(compile(source, "diagnostics", "exec"), module.__dict__)
        for key, value in before.items():self.assertTrue(torch.equal(value, module.q_net.state_dict()[key]))
        return json.loads((root/"output/training_report.json").read_text())

    def test_missing_or_none_live_history_reports_offline_training(self):
        for history in ("missing", "none"):
            with self.subTest(history=history), self.notebook() as (module, cells, root):
                if history == "none":module.ddqn_hist = None
                else:
                    legacy=cells["diagnostics"].replace("live=globals().get('ddqn_hist') or {'status': 'not_run'},","live=ddqn_hist,")
                    with self.assertRaisesRegex(NameError,"ddqn_hist"):
                        self.diagnostics(module,legacy,root)
                report = self.diagnostics(module, cells["diagnostics"], root)
                self.assertEqual(report["live"]["status"], "not_run")
                self.assertIsNotNone(report["validation"])

    def test_existing_live_history_is_preserved(self):
        with self.notebook() as (module, cells, root):
            module.ddqn_hist = dict(ddqn_loss=[.1, .05], training_seeds=[1001], steps=2)
            report = self.diagnostics(module, cells["diagnostics"], root)
            self.assertEqual(report["live"], module.ddqn_hist)

    def test_disabled_title_six_does_not_reuse_old_live_history(self):
        with self.notebook() as (module, cells, root):
            module.ddqn_hist = {"stale": True}
            module.train_offline_cql = lambda *args: (module.cql_hist, 1., 1)
            module.RUN_LIVE_TRAINING = False
            source = cells["training"]
            with contextlib.redirect_stdout(io.StringIO()):exec(compile(source, "training", "exec"), module.__dict__)
            report = self.diagnostics(module, cells["diagnostics"], root)
            self.assertEqual(report["live"], {"status": "not_run"})

    def test_colab_remains_offline_only(self):
        with self.notebook("train 1232026 colab.ipynb") as (module, cells, root):
            report = self.diagnostics(module, cells["diagnostics"], root)
            self.assertEqual(report["training_mode"], "offline_cql")
            self.assertNotIn("live", report)
        local = json.loads((ROOT/"training script/train 1232026.ipynb").read_text(encoding="utf-8"))
        source = "".join(next(c["source"] for c in local["cells"] if c.get("id") == "diagnostics"))
        converted = offline_diagnostics(source)
        self.assertNotIn("ddqn_hist", converted)
        self.assertIn("training_mode='offline_cql'", converted)

    def test_live_switch_runs_trainer_without_editing_title_six(self):
        with self.notebook() as (module, cells, root):
            module.RUN_LIVE_TRAINING = True
            module.train_offline_cql = lambda *args: (module.cql_hist, 1., 1)
            history = dict(steps=2, exported_live_step=1, exported_checkpoint_selection='greedy_simulator_validation')
            module.train_live_ddqn = lambda *args: history
            with contextlib.redirect_stdout(io.StringIO()):exec(compile(cells['training'], 'training', 'exec'), module.__dict__)
            report = self.diagnostics(module, cells['diagnostics'], root)
            self.assertEqual(report['live'], history)


if __name__ == "__main__":unittest.main()

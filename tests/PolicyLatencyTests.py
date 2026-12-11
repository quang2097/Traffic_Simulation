"""Compare actual model decisions/traffic with fast versus delayed persistent Python."""
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
MODE = "policy-latency-sumo" if "--sumo" in sys.argv else "policy-latency"
if "--sumo" in sys.argv:sys.argv.remove("--sumo")
sys.path.insert(0, str(ROOT/"scripts"))
from traffic_rl_env import TrafficLightEnv
from classification_notebook import TrafficQNetwork, load_schema5_dataset
from export_notebook_weights import export_notebook_weights


class PolicyLatencyTests(unittest.TestCase):
    def test_real_model_is_independent_of_worker_delay(self):
        torch.set_num_threads(1)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with TrafficLightEnv(ROOT/"Map/hallo.png", ROOT/"Map/hallo.nodes", ROOT/"Map/hallo.nodes.signals", root/"data",
                    observation_schema="cameras-timed", late_selection=True, duration=8, tg=1, yellow=1, tr=1,
                    min_green=1, max_red=0, max_vehicles=1, zero_probability=1) as env:
                _, info = env.reset(900)
                while not info["done"]:
                    _, _, _, _, info = env.step(next(i for i, legal in enumerate(info["action_mask"]) if legal))
            with contextlib.redirect_stdout(io.StringIO()):
                data = load_schema5_dataset(root/"data")
            model = TrafficQNetwork(4, (16,), 1, "free", data["meta"]["camera_layout"], True, True, True)
            with torch.no_grad():
                for parameter in model.parameters(): parameter.zero_()
                model.adv_head.bias.copy_(torch.tensor([1., 2., 3., 4., 0.]))
            export_notebook_weights(model, data["meta"], root/"weights", np.array([data["rows"][0]["observation"]], dtype=np.float32))
            results, actions = [], []
            for delay in (0, 80):
                log = root/f"worker-{delay}.jsonl"
                settings = root/f"worker-{delay}.json"
                settings.write_text(json.dumps(dict(weights=str(root/"weights/traffic_policy.pt"), delay_ms=delay, log=str(log))))
                report = root/f"report-{delay}.json"
                command = [str(ROOT/"build/sumo_ui_smoke.exe"), MODE, sys.executable,
                           str(ROOT/"tests/fixtures/policy-delay-worker.py"), str(settings), str(report)]
                process = subprocess.run(command, cwd=ROOT/"build", capture_output=True, text=True, timeout=120)
                self.assertEqual(process.returncode, 0, process.stdout+process.stderr)
                result = json.loads(report.read_text())
                events = [json.loads(line) for line in log.read_text().splitlines()]
                self.assertEqual(sum(e["event"] == "loaded" for e in events), 1, "Worker restarted during control")
                self.assertEqual(len({e["pid"] for e in events}), 1)
                actions.append([{k: e[k] for k in ("observation", "mask", "action")} for e in events if e["event"] == "action"])
                results.append(result)
            print(f"Inference latency comparison ({MODE}):", json.dumps([{k: v for k, v in r.items() if k != "phases"} for r in results]))
            for result in results:self.assertEqual(result["advanced_while_pending_s"], 0)
            self.assertGreater(len(actions[0]), 5)
            self.assertTrue(any(sum(e["action"]) for e in actions[0]), "No actual signal choices exercised")
            self.assertEqual(actions[0], actions[1], "Worker delay changed the model's observations/actions")
            self.assertEqual(results[0], results[1], "Worker delay changed traffic or phase history")


if __name__ == "__main__":
    unittest.main()

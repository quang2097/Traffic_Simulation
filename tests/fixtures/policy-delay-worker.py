"""Run the real policy worker with a controlled delay and observable process log."""
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"scripts"))
import rl_policy_worker as worker

OriginalPolicy = worker.Policy


class DelayedPolicy(OriginalPolicy):
    def __init__(self, settings, requested="Auto"):
        self.settings = json.loads(Path(settings).read_text(encoding="utf-8"))
        self.log = Path(self.settings["log"])
        super().__init__(self.settings["weights"], requested)
        self.event(dict(event="loaded"))

    def event(self, value):
        with self.log.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(dict(pid=os.getpid(), **value))+"\n")

    def predict(self, observation, mask):
        time.sleep(self.settings["delay_ms"]/1000.)
        action = super().predict(observation, mask)
        self.event(dict(event="action", observation=observation, mask=mask, action=action))
        return action


worker.Policy = DelayedPolicy
worker.main()

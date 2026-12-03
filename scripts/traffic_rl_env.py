"""Synchronous Native environment for up to 64 groups; no gym dependency."""
import json
import subprocess
from pathlib import Path
import numpy as np
from traffic_observations import SCHEMA, sensor_noise, queue_action_mask


class TrafficLightEnv:
    """Practical observation (N,5), rewards (N,), actions 0..N-1 or N to hold.

    Group indices request green; N holds the current allocation. For two
    groups this preserves actions 0/1/2. Tg, yellow and full Tr govern switches.
    reset/step use a live simulator, suitable for on-policy data collection.
    """
    def __init__(self, map_path, nodes_path, signals_path, output="build/training-data", **settings):
        self.noisy = bool(settings.pop("sensor_noise", False))
        self.camera_range = float(settings.get("camera_range", 50))
        self.rng = np.random.default_rng(42)
        root = Path(__file__).resolve().parents[1]
        binary = root / "build" / ("traffic_training.exe" if __import__("os").name == "nt" else "traffic_training")
        command = [str(binary), "--interactive", "--map", str(Path(map_path).resolve()), "--nodes", str(Path(nodes_path).resolve()), "--signals", str(Path(signals_path).resolve()), "--output", str(Path(output).resolve())]
        for key, value in settings.items():
            command.extend(["--" + key.replace("_", "-"), str(value)])
        self.process = subprocess.Popen(command, cwd=root, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        self.last = None

    def _call(self, message):
        if self.process.poll() is not None:
            raise RuntimeError("Simulator exited: " + self.process.stderr.read())
        self.process.stdin.write(message + "\n")
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError("Simulator exited: " + self.process.stderr.read())
        result = json.loads(line)
        if "error" in result:
            raise RuntimeError(result["error"])
        self.last = result
        return result

    def reset(self, seed=42):
        self.rng = np.random.default_rng(int(seed) ^ 0x274A6D)
        result = self._call(f"RESET {int(seed)}")
        return self._observation(result), result

    def _observation(self, result):
        observation = np.asarray(result["observation"], dtype=np.float32)
        if self.noisy:
            if result["observation_schema"] != SCHEMA:
                raise ValueError("Sensor augmentation requires the practical schema")
            observation = sensor_noise(observation, self.rng, self.camera_range)
            result["action_mask"] = (np.asarray(result["action_mask"], dtype=bool) & queue_action_mask(observation)).astype(int).tolist()
        return observation

    def step(self, action):
        if self.last is None:
            raise RuntimeError("Reset the environment before stepping")
        agent_actions = None
        if isinstance(action, (list, tuple, np.ndarray)):
            # For independent agents: 0=hold, 1=request my group's green.
            requests = np.asarray(action)
            count = len(self.last["observation"])
            if requests.shape != (count,) or not np.isin(requests, [0, 1]).all():
                raise ValueError(f"Expected {count} hold/request actions")
            active = self.last.get("active_groups", list(range(count)))
            if any(requests[g] for g in range(count) if g not in active):
                raise ValueError("Cannot request an empty group")
            agent_actions = [int(value) for value in requests]
            if requests.sum() == 0:
                action = count
            elif requests.sum() == 1:
                action = int(requests.argmax())
            else:
                schema = self.last.get("observation_schema")
                practical = schema in (SCHEMA, "traffic_practical_v1")
                phase_index, age_index = (1, 2) if schema == SCHEMA else (3, 4) if practical else (4, 6)
                phases = np.asarray(self.last["observation"])[:, phase_index]
                green = np.flatnonzero(phases == 2)
                candidates = [g for g in active if requests[g] and (not len(green) or g != int(green[0]))]
                # Oldest red requested group wins; ties use group order.
                ages = np.asarray(self.last["observation"])[:, age_index]
                action = max(candidates, key=lambda g: ages[g]) if candidates else count
        count = len(self.last["observation"])
        active = self.last.get("active_groups", list(range(count)))
        if not isinstance(action, (int, np.integer)) or (action != count and action not in active):
            raise ValueError(f"Request an occupied group index, or {count} to hold")
        suffix = "" if agent_actions is None else " " + " ".join(map(str, agent_actions))
        result = self._call(f"STEP {action}" + suffix)
        practical = result.get("observation_schema") in (SCHEMA, "traffic_practical_v1")
        return (self._observation(result), np.asarray(result["rewards"], dtype=np.float32),
                bool(result["terminated"] if practical else result["done"]),
                bool(result["truncated"] if practical else False), result)

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.write("QUIT\n")
            self.process.stdin.flush()
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=5)
        for pipe in (self.process.stdin, self.process.stdout, self.process.stderr):
            pipe.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

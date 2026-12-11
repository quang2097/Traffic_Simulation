"""Synchronous Native environment for up to 64 groups; no gym dependency."""
import json
import math
import subprocess
from pathlib import Path
import numpy as np
from traffic_observations import SCHEMA, sensor_noise, queue_action_mask
from camera_observations import CAMERA_SCHEMA, GREEN_GROUP_SCHEMA, LATE_GROUP_SCHEMA, CAMERA_SCHEMAS, group_summary_observation,camera_group_observation,camera_sensor_noise


class TrafficLightEnv:
    """Practical observation (N,5), rewards (N,), actions 0..N-1 or N to hold.

    Group indices request green; N holds the current allocation. For two
    groups this preserves actions 0/1/2. Tg, yellow and full Tr govern switches.
    reset/step use a live simulator, suitable for on-policy data collection.
    """
    def __init__(self, map_path, nodes_path, signals_path, output="build/training-data", **settings):
        engine=settings.pop('engine','Native')
        if not isinstance(engine,str) or engine.lower()!='native':
            raise ValueError('TrafficLightEnv is Native-only; training and validation do not use SUMO')
        self.engine='Native'
        settings.setdefault("late_selection",False)  # Preserve the public API contract unless explicitly upgraded.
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
            previous=self.last or {}
            context=f"Native {message.split()[0]} failed"
            if previous.get('directory'):context+=f" in {previous['directory']}"
            if 'time' in previous:context+=f" (last acknowledged time {previous['time']:.3f} s)"
            raise RuntimeError(context+': '+result["error"])
        if result.get('engine','Native')!='Native':
            raise RuntimeError('The training runner reported a non-Native simulation engine')
        result['engine']='Native'
        self.last = result
        return result

    def reset(self, seed=42, **episode_settings):
        allowed={'max_vehicles','duration','min_rate','max_rate','rate_change_min','rate_change_max','zero_probability'}|{'speed_factor','road_speed_limit','remove_stopped_open_junctions','open_junction_timeout_s'}|{f'speed_{field}_{kind}' for field in ('mean','std') for kind in range(5)}
        if isinstance(seed,bool) or not isinstance(seed,(int,np.integer)) or not 0 <= seed <= 2**32-1:raise ValueError('Seed must be an unsigned 32-bit integer')
        seed=int(seed)
        if set(episode_settings)-allowed:raise ValueError('Unknown episode setting: '+', '.join(sorted(set(episode_settings)-allowed)))
        for key,value in episode_settings.items():
            if key=='remove_stopped_open_junctions' and isinstance(value,bool):episode_settings[key]=value=int(value)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):raise ValueError('Invalid episode setting '+key)
        if 'remove_stopped_open_junctions' in episode_settings and episode_settings['remove_stopped_open_junctions'] not in (0,1):raise ValueError('Open-junction deletion must be boolean or 0/1')
        if 'open_junction_timeout_s' in episode_settings and not 1<=episode_settings['open_junction_timeout_s']<=3600:raise ValueError('Open-junction timeout must be 1-3600 seconds')
        if 'max_vehicles' in episode_settings and (type(episode_settings['max_vehicles']) is not int or not 1 <= episode_settings['max_vehicles'] <= 10000):
            raise ValueError('max_vehicles must be an integer in 1..10000')
        suffix=''.join(f' {key} {value}' for key,value in episode_settings.items())
        result = self._call(f"RESET {int(seed)}"+suffix)
        # Existing runners identify their engine in this snapshot rather than in
        # the response. Verify it without requiring an engine-selecting launcher.
        environment=Path(result['directory'])/'environment.json'
        if json.loads(environment.read_text(encoding='utf-8-sig')).get('engine')!='Native':
            raise RuntimeError('Native training requires a runner with engine: Native in environment.json')
        if episode_settings:
            actual=result.get('episode_settings',{})
            if result.get('seed')!=seed or any(key not in actual or not math.isclose(actual[key],value,rel_tol=1e-10,abs_tol=1e-12) for key,value in episode_settings.items()):
                raise RuntimeError('The runner did not apply the episode settings; rebuild traffic_training with the latest source')
        self.rng = np.random.default_rng(int(seed) ^ 0x274A6D)
        return self._observation(result), result

    def _observation(self, result):
        observation = np.asarray(result["observation"], dtype=np.float32)
        if self.noisy and result.get("decision_kind")!="select_green":
            if result["observation_schema"] not in (SCHEMA,GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA,*CAMERA_SCHEMAS):
                raise ValueError("Sensor augmentation requires the practical schema")
            if result['observation_schema'] in CAMERA_SCHEMAS:
                observation=camera_sensor_noise(observation,self.rng,result['group_count'],result['camera_layout'])
                measured=camera_group_observation(observation,result['group_count'],result['camera_layout'])
            else:

                if result['observation_schema'] in (GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA):
                    measured=sensor_noise(observation[:,:5],self.rng,self.camera_range)
                    observation[:,:5]=measured
                else:observation = sensor_noise(observation, self.rng, self.camera_range);measured=observation
            result["action_mask"] = (np.asarray(result["action_mask"], dtype=bool) & queue_action_mask(measured,result.get('group_order','free'))).astype(int).tolist()
        return observation

    def step(self, action):
        if self.last is None:
            raise RuntimeError("Reset the environment before stepping")
        agent_actions = None
        if isinstance(action, (list, tuple, np.ndarray)):
            # For independent agents: 0=hold, 1=request my group's green.
            requests = np.asarray(action)
            count = self.last["group_count"]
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
                practical = schema in (SCHEMA,GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA,*CAMERA_SCHEMAS, "traffic_practical_v1")
                phase_index, age_index = (1, 2) if schema == SCHEMA else (3, 4) if practical else (4, 6)
                measured=camera_group_observation(np.asarray(self.last["observation"]),count,self.last["camera_layout"]) if schema in CAMERA_SCHEMAS else group_summary_observation(self.last["observation"],count) if schema in (GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA) else np.asarray(self.last["observation"])
                if schema in CAMERA_SCHEMAS or schema in (GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA):phase_index,age_index=1,2
                phases = measured[:, phase_index]
                green = np.flatnonzero(phases == 2)
                candidates = [g for g in active if requests[g] and (not len(green) or g != int(green[0]))]
                # Oldest red requested group wins; ties use group order.
                ages = measured[:, age_index]
                action = max(candidates, key=lambda g: ages[g]) if candidates else count
        count = self.last["group_count"]
        active = self.last.get("active_groups", list(range(count)))
        if not isinstance(action, (int, np.integer)) or (action != count and action not in active):
            raise ValueError(f"Request an occupied group index, or {count} to hold")
        if self.last.get("controller_mode")=="late_green_v1" and not self.last["action_mask"][int(action)]:raise ValueError("Action is not allowed by action_mask")
        suffix = "" if agent_actions is None else " " + " ".join(map(str, agent_actions))
        result = self._call(f"STEP {action}" + suffix)
        practical = result.get("observation_schema") in (SCHEMA,GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA,*CAMERA_SCHEMAS, "traffic_practical_v1")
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

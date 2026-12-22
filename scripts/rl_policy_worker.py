"""Versioned signal-policy inference. Protocol stdout belongs to the native app."""
import argparse
import contextlib
import json
import math
import re
import sys
from pathlib import Path
from export_notebook_weights import training_reward_profile

ALGORITHMS = ("MAPPO", "IPPO", "QMIX", "IDQN", "MPLight", "CoLight", "PressLight", "MA2C", "DQN", "DuelingDQN")


def canonical(value):
    return next((name for name in ALGORITHMS if name.lower() == str(value).lower()), None)


def read_config(path):
    sidecar = Path(str(path) + ".json")
    config = json.loads(sidecar.read_text(encoding="utf-8")) if sidecar.exists() else {}
    if not isinstance(config, dict) or config.get("schema", 1) != 1:
        raise ValueError("Policy metadata must be a schema 1 JSON object")
    if "algorithm" in config and not canonical(config["algorithm"]):
        raise ValueError("Unknown algorithm in policy metadata")
    return config


def merge_embedded_config(config, encoded):
    """Keep the deployment contract in the weight; allow explicit sidecar settings."""
    if not encoded:
        return config
    embedded = json.loads(encoded)
    if not isinstance(embedded, dict) or embedded.get("schema") != 1 or not canonical(embedded.get("algorithm")):
        raise ValueError("Invalid embedded traffic policy metadata")
    for key in ("algorithm", "observation_schema", "group_count", "feature_names", "layout", "action_mode", "observation_input", "output", "camera_layout", "camera_count", "observation_size", "reward_profile", "simulation", "controller_mode", "input_preprocessing", "selection_policy"):
        if key in config and key in embedded and config[key] != embedded[key]:
            raise ValueError(f"Sidecar {key} conflicts with the embedded policy contract")
    recorded_order=embedded.get("controller",{}).get("group_order")
    sidecar_order=config.get("controller",{}).get("group_order",recorded_order)
    if recorded_order is not None and sidecar_order != recorded_order:
        raise ValueError("Sidecar group_order conflicts with the rule embedded in the policy")
    return {**embedded, **config, "controller": {**embedded.get("controller", {}), **config.get("controller", {})}}


def identify(path, config):
    if config.get("algorithm"):
        return canonical(config["algorithm"])
    words = re.split(r"[^a-z0-9]+", path.stem.lower())
    matches = [name for name in ALGORITHMS if name.lower() in words]
    return matches[0] if len(matches) == 1 else None


def notebook_network(state):
    """Recognize the supplied notebook's normalization and 28-128-128-3 Q net."""
    shapes = {"obs_mean": (28,), "obs_std": (28,),
              "net.0.weight": (128, 28), "net.0.bias": (128,),
              "net.1.weight": (128,), "net.1.bias": (128,),
              "net.3.weight": (128, 128), "net.3.bias": (128,),
              "net.4.weight": (128,), "net.4.bias": (128,),
              "net.6.weight": (3, 128), "net.6.bias": (3,)}
    return set(state) == set(shapes) and all(tuple(state[k].shape) == shape for k, shape in shapes.items())


def dueling_notebook_network(state):
    """Both train notebooks: dueling heads, optionally an embedded safety mask."""
    shapes = {"obs_mean": (28,), "obs_std": (28,),
              "backbone.0.weight": (256, 28), "backbone.0.bias": (256,),
              "backbone.1.weight": (256,), "backbone.1.bias": (256,),
              "backbone.3.weight": (256, 256), "backbone.3.bias": (256,),
              "backbone.4.weight": (256,), "backbone.4.bias": (256,),
              "val_head.0.weight": (128, 256), "val_head.0.bias": (128,),
              "val_head.2.weight": (1, 128), "val_head.2.bias": (1,),
              "adv_head.0.weight": (128, 256), "adv_head.0.bias": (128,),
              "adv_head.2.weight": (3, 128), "adv_head.2.bias": (3,)}
    if "min_green_t" in state:
        shapes["min_green_t"] = ()
    return set(state) == set(shapes) and all(tuple(state[k].shape) == shape for k, shape in shapes.items())


class Policy:
    def __init__(self, path, requested="Auto"):
        import numpy as np
        self.np = np
        self.path = Path(path).resolve(strict=True)
        self.config = read_config(self.path)
        detected = identify(self.path, self.config)
        requested = canonical(requested) if requested != "Auto" else None
        if requested and self.config.get("algorithm") and requested != detected:
            raise ValueError("Selected algorithm conflicts with the policy metadata")
        self.algorithm = requested or detected
        self.restore_mask = 511
        self.configure_contract()
        self.format = self.path.suffix.lower()
        if self.format == ".onnx":
            try:
                import onnxruntime as ort
            except ImportError as exc:
                raise ValueError("Install ONNX support in the selected Python: python -m pip install numpy onnxruntime") from exc
            options = ort.SessionOptions()
            options.intra_op_num_threads = options.inter_op_num_threads = 1
            self.model = ort.InferenceSession(str(self.path), sess_options=options, providers=["CPUExecutionProvider"])
            metadata = self.model.get_modelmeta().custom_metadata_map
            self.config = merge_embedded_config(self.config, metadata.get("traffic.policy"))
            self.configure_contract()
            tagged = canonical(metadata.get("traffic.algorithm"))
            if metadata.get("traffic.algorithm") and not tagged:
                raise ValueError("Unknown traffic.algorithm in ONNX metadata")
            if tagged and requested and tagged != requested:
                raise ValueError("Selected algorithm conflicts with ONNX metadata")
            if tagged and self.config.get("algorithm") and tagged != canonical(self.config["algorithm"]):
                raise ValueError("Conflicting ONNX and sidecar algorithm metadata")
            self.algorithm = tagged or self.algorithm or canonical(self.config.get("algorithm"))
            self.inputs = {node.name: node for node in self.model.get_inputs()}
            outputs = self.model.get_outputs()
            notebook_export = (list(self.inputs) == ["observation"] and
                               self.inputs["observation"].shape[1:] == [28] and
                               len(self.inputs["observation"].shape) == 2 and
                               len(outputs) == 1 and outputs[0].name == "q_values" and
                               len(outputs[0].shape) == 2 and outputs[0].shape[1] == 3)
            if notebook_export and not self.grouped:
                # ONNX exposes the inference contract, not the training method.
                # Explicit camera metadata takes precedence: nine cameras and
                # two groups also have the historical 28-input / 3-score shape.
                family = self.algorithm if self.algorithm in ("DQN", "DuelingDQN") else "DQN"
                self.use_notebook_contract(requested, family)
            elif (not self.grouped and list(self.inputs) == ["observation"] and len(self.inputs["observation"].shape) == 2
                  and len(outputs) == 1 and outputs[0].name == "q_values" and len(outputs[0].shape) == 2):
                width, actions = self.inputs["observation"].shape[1], outputs[0].shape[1]
                if isinstance(width, int) and isinstance(actions, int) and 3 <= actions <= 65:
                    groups = actions-1
                    if width in (groups*5, groups*14):
                        self.use_group_notebook_contract(requested, width//groups, groups)
        elif self.format in (".pt", ".pth", ".torchscript"):
            # A raw state_dict does not identify its network. Never torch.load it.
            import zipfile
            if not zipfile.is_zipfile(self.path):
                raise ValueError("Raw weights require the original architecture; export an ONNX or TorchScript inference policy")
            with zipfile.ZipFile(self.path) as archive:
                if not any("/code/" in name for name in archive.namelist()):
                    raise ValueError("This is a raw state_dict checkpoint. Export the trained actor/Q network as ONNX or TorchScript")
            try:
                import torch
            except ImportError as exc:
                raise ValueError("Install TorchScript support in the selected Python: python -m pip install torch numpy") from exc
            # These small CPU policy networks run in one worker per simulator.
            # Large default thread pools can stall model validation/inference
            # when multiple simulations or export checks run concurrently.
            torch.set_num_threads(1)
            self.torch = torch
            extra = {"traffic_policy.json": ""}
            self.model = torch.jit.load(str(self.path), map_location="cpu", _extra_files=extra).eval()
            self.config = merge_embedded_config(self.config, extra["traffic_policy.json"])
            embedded_algorithm = canonical(self.config.get("algorithm"))
            if requested and embedded_algorithm and requested != embedded_algorithm:
                raise ValueError("Selected algorithm conflicts with the embedded policy metadata")
            self.algorithm = embedded_algorithm or self.algorithm
            state = self.model.state_dict()
            from notebook_policy_contract import exported_network
            grouped = exported_network(state)
            if grouped:
                self.use_group_notebook_contract(requested, *grouped, state=state)
            family = "DuelingDQN" if dueling_notebook_network(state) else "DQN" if notebook_network(state) else None
            if family:
                self.use_notebook_contract(requested, family)
                if not all(torch.isfinite(v).all() for v in state.values()) or not (state["obs_std"] > 0).all():
                    raise ValueError("Notebook policy has invalid weights or normalization buffers")
                if "min_green_t" in state and state["min_green_t"].item() < 0:
                    raise ValueError("Notebook policy has an invalid minimum-green timer")
        else:
            raise ValueError("Use an exported .onnx or TorchScript .pt/.pth/.torchscript policy")
        self.configure_contract()
        if not self.algorithm:
            raise LookupError("Choose the model family, then load the weights again")
        if self.action_mode == "discrete_scores":
            self.bins = self.config.get("green_options", [5, 10, 15, 20, 30, 45, 60])
            if not isinstance(self.bins, list) or not self.bins or any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v) or not 5 <= v <= 120 for v in self.bins):
                raise ValueError("green_options must contain durations between 5 and 120 seconds")
        # Check the observation/action contract before exposing Enable in the UI.
        self.predict([0.0] * self.observation_size if self.training else [0.25, 0.5],
                     [1] * (self.groups+1 if self.grouped else 2))

    def configure_contract(self):
        profile=self.config.get('simulation',dict(remove_stopped_open_junctions=True,open_junction_timeout_s=3.))
        if not isinstance(profile,dict) or type(profile.get('remove_stopped_open_junctions')) is not bool:
            raise ValueError('Invalid open-junction cleanup profile')
        timeout=profile.get('open_junction_timeout_s')
        if isinstance(timeout,bool) or not isinstance(timeout,(int,float)) or not math.isfinite(timeout) or not 1<=timeout<=3600:
            raise ValueError('Open-junction timeout must be 1-3600 seconds')
        self.simulation_settings={k:profile[k] for k in ('remove_stopped_open_junctions','open_junction_timeout_s')}
        self.schema = self.config.get("observation_schema", "density_v1")
        if self.schema not in ("density_v1", "traffic_v2", "traffic_practical_v1", "traffic_queue_class_v1", "traffic_queue_cameras_v1", "traffic_queue_cameras_v2", "traffic_queue_cameras_v3", "traffic_queue_class_v2", "traffic_queue_class_v3", "traffic_queue_cameras_v4", "traffic_v3"):
            raise ValueError("Unknown observation_schema")
        self.late_selection=self.schema in ("traffic_queue_cameras_v4","traffic_queue_class_v3")
        # Both contracts preserve -1 inactive timers versus the zero selection
        # marker. Elapsed-time clamping is already embedded in the model graph.
        if self.late_selection and self.config.get('input_preprocessing') not in ('signed_timers_v1','clamped_signed_timers_v1'):
            raise ValueError('Late selection requires signed controller timer inputs (signed_timers_v1 or clamped_signed_timers_v1)')
        if (self.config.get("controller_mode","committed_v1")=="late_green_v1")!=self.late_selection:raise ValueError("Controller mode does not match the policy schema")
        self.green_history = self.schema in ("traffic_queue_cameras_v3","traffic_queue_class_v2","traffic_queue_cameras_v4","traffic_queue_class_v3")
        profile=self.config.get('reward_profile',{})
        if not isinstance(profile,dict):raise ValueError('Invalid training reward profile')
        recorded_reward=training_reward_profile(profile)
        if self.green_history and (recorded_reward is None or profile.get('green_history_rule')!='since_last_green_start'):
            raise ValueError('Missing or incompatible built-in maximum-wait reward profile')
        self.camera_timing = self.schema in ("traffic_queue_cameras_v2","traffic_queue_cameras_v3","traffic_queue_cameras_v4")
        self.camera_schema = self.schema in ("traffic_queue_cameras_v1","traffic_queue_cameras_v2","traffic_queue_cameras_v3","traffic_queue_cameras_v4")
        self.classification = self.schema in ("traffic_queue_class_v1","traffic_queue_class_v2","traffic_queue_class_v3","traffic_queue_cameras_v1","traffic_queue_cameras_v2","traffic_queue_cameras_v3","traffic_queue_cameras_v4")
        self.practical = self.schema in ("traffic_practical_v1", "traffic_queue_class_v1","traffic_queue_class_v2","traffic_queue_class_v3","traffic_queue_cameras_v1","traffic_queue_cameras_v2","traffic_queue_cameras_v3","traffic_queue_cameras_v4")
        self.legacy_groups = self.schema == "traffic_v3"
        self.grouped = self.practical or self.legacy_groups
        self.features = 14 if self.legacy_groups else (6 if self.green_history else 5) if self.classification else 8
        self.training = self.schema != "density_v1"
        self.groups = self.config.get("group_count", 2) if self.grouped else 2
        if not isinstance(self.groups, int) or isinstance(self.groups, bool) or not 2 <= self.groups <= 64:
            raise ValueError("group_count must be an integer from 2 to 64")
        from camera_observations import validate_camera_layout,camera_feature_names
        self.camera_layout=validate_camera_layout(self.config.get('camera_layout'),self.groups) if self.camera_schema else []
        from group_selection_rules import validate_selection_policy
        self.selection_policy=validate_selection_policy(self.config.get('selection_policy'),self.schema,self.config.get('controller',{}).get('group_order','free'))
        self.observation_size=len(self.camera_layout)*(2 if self.camera_timing else 1)+(5 if self.green_history else 4)*self.groups if self.camera_schema else self.features*self.groups if self.grouped else 28 if self.training else 2
        if self.camera_schema and (self.config.get('camera_count')!=len(self.camera_layout) or self.config.get('observation_size')!=self.observation_size):
            raise ValueError("Camera count/input width differs from the recorded camera layout")
        if self.grouped:
            from traffic_observations import FEATURES, LEGACY_FEATURES, TRAINING_FEATURES
            expected = camera_feature_names(self.camera_layout,self.groups,self.camera_timing,self.green_history) if self.camera_schema else TRAINING_FEATURES if self.legacy_groups else (*FEATURES,'time_since_green_s') if self.green_history else FEATURES if self.classification else LEGACY_FEATURES
            if self.config.get("feature_names") != list(expected):
                raise ValueError("Practical policy feature order is missing or incompatible")
            self.timing = self.config.get("controller", {})
            limits = {"tg": (0, 120), "min_green": (0, 120), "tr": (.1, 120),
                      "yellow": (.1, 30), "max_red": (0, 3600),
                      "decision_interval": (.1, 60), "camera_range": (5, 2000)}
            for key, (low, high) in limits.items():
                value = self.timing.get(key)
                if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or not low <= value <= high:
                    raise ValueError(f"Practical controller metadata needs {key} in [{low}, {high}]")
            if self.classification:
                short, moderate, camera = (self.timing.get(k) for k in ("short_limit", "moderate_limit", "camera_range"))
                if any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v) for v in (short, moderate)) or not 0 < short < moderate < camera:
                    raise ValueError("Classification metadata requires 0 < short_limit < moderate_limit < camera_range")
            if self.timing.setdefault("group_order","free") not in ("free","fixed"):
                raise ValueError("group_order must be free or fixed")
            enabled = self.timing.setdefault("max_red_enabled",self.timing["max_red"]>0)
            if type(enabled) is not bool or enabled != (self.timing["max_red"]>0):
                raise ValueError("max_red_enabled must agree with max_red (0 disables forced switching)")
            if enabled and (self.timing["max_red"]<5 or self.timing["max_red"] < self.timing["tr"] + self.timing["min_green"]):
                raise ValueError("Practical maximum red must allow Tr and minimum green")
        self.layout = self.config.get("layout", "joint")
        self.action_mode = self.config.get("action_mode", "hold_scores" if self.training else "green_seconds")
        if self.layout not in ("joint", "per_group"):
            raise ValueError("layout must be joint or per_group")
        allowed = ("hold_requests", "hold_scores", "joint_hold_scores") if self.training else ("green_seconds", "discrete_scores")
        if self.action_mode not in allowed:
            raise ValueError(f"action_mode for {self.schema} must be one of {allowed}")
        if self.grouped and (self.layout != "joint" or self.action_mode != "joint_hold_scores" or self.config.get("mask_input") or self.config.get("adjacency_input")):
            raise ValueError("Practical policies need joint_hold_scores and one observation input")

    def use_group_notebook_contract(self, requested, features, groups, minimum=None, state=None):
        from notebook_policy_contract import notebook_contract
        if (requested and requested != "DuelingDQN") or (self.algorithm and self.algorithm != "DuelingDQN"):
            raise ValueError("Selected algorithm conflicts with the train (3) DuelingDQN export")
        self.config, self.restore_mask = notebook_contract(self.path, self.config, features, groups, minimum, state)
        self.algorithm = "DuelingDQN"

    def use_notebook_contract(self, requested, family="DQN"):
        # These exports contain normalization already. Feed the native raw feature
        # order unchanged; action indices are group 0, group 1, hold.
        defaults = {"algorithm": family, "observation_schema": "traffic_v2",
                    "layout": "joint", "action_mode": "joint_hold_scores",
                    "observation_input": "observation", "output": "q_values"}
        if requested and requested != family:
            raise ValueError(f"Selected algorithm conflicts with the notebook {family} export")
        for key, value in defaults.items():
            actual = canonical(self.config[key]) if key == "algorithm" and key in self.config else self.config.get(key)
            if key in self.config and actual != value:
                raise ValueError(f"Policy metadata {key} conflicts with the notebook {family} export")
        if self.algorithm and self.algorithm != family:
            raise ValueError(f"Algorithm conflicts with the notebook {family} export")
        self.config = {**defaults, **self.config}
        self.algorithm = family
        self.schema = "traffic_v2"
        self.training = True
        self.layout = "joint"
        self.action_mode = "joint_hold_scores"

    def camera_groups_observation(self,values):
        from camera_observations import camera_group_observation
        return camera_group_observation(self.np.asarray(values),self.groups,self.camera_layout) if self.camera_schema else self.np.asarray(values).reshape(self.groups,self.features)[:,:5]

    def predict(self, densities, mask):
        np = self.np
        count = self.observation_size
        mask_count = self.groups+1 if self.grouped else 2
        if len(densities) != count or len(mask) != mask_count or any(not math.isfinite(v) for v in densities + mask) or any(not 0 <= v <= 1 for v in mask) or (not self.training and any(not 0 <= v <= 1 for v in densities)):
            raise ValueError(f"Expected {count} finite observations and {mask_count} mask values")
        if self.grouped and (any(v not in (0, 1) for v in mask) or not any(mask) or (not self.late_selection and mask[-1] != 1)):
            raise ValueError("Practical action mask must be binary and always allow hold")
        if self.classification and any(v not in (0, 1, 2, 3) for v in (densities[:len(self.camera_layout)] if self.camera_schema else densities[::self.features])):
            raise ValueError("queue_code must be an integer class 0..3")
        if self.camera_timing and any(v<0 for v in densities[len(self.camera_layout):2*len(self.camera_layout)]):
            raise ValueError("Camera queue ages must be nonnegative seconds")
        if self.green_history:
            offset=2*len(self.camera_layout) if self.camera_schema else 0
            width=5 if self.camera_schema else 6
            if any(v<0 for v in densities[offset+width-1::width]):raise ValueError('Group time since green must be nonnegative')
        if self.classification:
            from camera_observations import classified_action_mask
            mask = (np.asarray(mask, dtype=bool) & classified_action_mask(self.camera_groups_observation(densities),self.timing['min_green'],self.timing['group_order'],self.late_selection)).astype(int).tolist()
            if not any(mask):raise ValueError('Controller/model have no common legal action')
        if self.selection_policy is not None:
            from group_selection_rules import selection_mask
            mask=selection_mask(densities,mask,self.camera_layout,self.groups,self.selection_policy).astype(int).tolist()
        if self.legacy_groups:
            groups = np.asarray(densities).reshape(self.groups, 14)
            eligible = np.concatenate(((groups[:, 0] > 0) & (groups[:, 4] == 0), [True]))
            mask = (np.asarray(mask, dtype=bool) & eligible).astype(int).tolist()
        shape = (1, count) if self.layout == "joint" else (2, count // 2)
        observation = np.asarray(densities, dtype=np.float32).reshape(shape)
        args = [observation]
        feeds = {self.config.get("observation_input", "observations" if self.training else "densities"): observation}
        if self.config.get("mask_input"):
            active = np.asarray(mask, dtype=np.float32).reshape((1, 2) if self.layout == "joint" else (2, 1))
            feeds[self.config["mask_input"]] = active
            args.append(active)
        if self.config.get("adjacency_input"):
            adjacency = np.asarray(self.config.get("adjacency", [[1, 1], [1, 1]]), dtype=np.float32)
            if adjacency.shape != (2, 2) or not np.isfinite(adjacency).all():
                raise ValueError("adjacency must be a finite 2x2 matrix")
            adjacency = (adjacency * np.outer(mask, mask)).astype(np.float32, copy=False)
            feeds[self.config["adjacency_input"]] = adjacency
            args.append(adjacency)
        if self.format == ".onnx":
            if set(feeds) != set(self.inputs):
                raise ValueError(f"Policy expects inputs {list(self.inputs)}; configure observation_input, mask_input and adjacency_input in {self.path.name}.json")
            for name, value in feeds.items():
                node = self.inputs[name]
                if node.type != "tensor(float)" or len(node.shape) != value.ndim or any(isinstance(size, int) and size != actual for size, actual in zip(node.shape, value.shape)):
                    raise ValueError(f"Input {name} expects float32 {node.shape}; supplied {list(value.shape)}")
            names = [self.config["output"]] if self.config.get("output") else None
            outputs = self.model.run(names, feeds)
            if len(outputs) != 1:
                raise ValueError("Configure output in the sidecar to select the actor/Q output")
            result = np.asarray(outputs[0])
        else:
            with self.torch.inference_mode():
                output = self.model(*(self.torch.from_numpy(value) for value in args))
            if not isinstance(output, self.torch.Tensor):
                raise ValueError("Export a wrapper returning one tensor (manage recurrent state in the export wrapper)")
            result = output.detach().cpu().numpy()
        if not np.isfinite(result).all():
            raise ValueError("Policy returned nonfinite actions")
        if self.action_mode == "joint_hold_scores":
            actions = self.groups+1 if self.grouped else 3
            if result.shape not in ((actions,), (1, actions)):
                raise ValueError("Joint hold Q values must be [3] or [1,3]: group 0, group 1, hold")
            scores = result.reshape(-1)
            if self.grouped:
                scores = np.where(np.asarray(mask, dtype=bool), scores, -np.inf)
            action = int(scores.argmax())
            return [int(action == group) for group in range(self.groups)]
        if self.action_mode == "hold_scores":
            if result.shape not in ((2, 2), (1, 2, 2)):
                raise ValueError("Hold policy scores must be [2,2] or [1,2,2]: hold/request per group")
            return result.reshape(2, 2).argmax(axis=1).tolist()
        if self.action_mode == "hold_requests":
            if result.shape not in ((2,), (1, 2), (2, 1)) or not np.isin(result, [0, 1]).all():
                raise ValueError("Hold requests must be two exact 0/1 actions")
            return result.reshape(-1).astype(int).tolist()
        if self.action_mode == "discrete_scores":
            if result.shape not in ((2, len(self.bins)), (1, 2, len(self.bins))):
                raise ValueError("Discrete policy output must be [2,K] or [1,2,K] logits/Q values")
            greens = [self.bins[int(index)] for index in result.reshape(2, -1).argmax(axis=1)]
        else:
            if result.shape not in ((2,), (1, 2), (2, 1)):
                raise ValueError("Green-duration output must have shape [2], [1,2], or [2,1]")
            greens = result.reshape(-1).tolist()
            if any(not 5 <= value <= 120 for value in greens):
                raise ValueError("Policy green durations must be between 5 and 120 seconds; export an appropriate output scaling")
        return [float(value) for value in greens]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("weights")
    parser.add_argument("--algorithm", default="Auto", choices=("Auto",) + ALGORITHMS)
    args = parser.parse_args()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            policy = Policy(args.weights, args.algorithm)
        contract = ""
        if policy.grouped:
            contract = (" V9 HOLD " if policy.late_selection else " V8 HOLD " if policy.green_history else " V7 HOLD " if policy.camera_timing else " V6 HOLD " if policy.camera_schema else " V3 HOLD " if policy.legacy_groups else " V5 HOLD " if policy.classification else " V4 HOLD ") + str(policy.groups) + " " + " ".join(str(policy.timing[k]) for k in
                ("tg", "min_green", "tr", "yellow", "max_red", "decision_interval", "camera_range"))
            if policy.classification or policy.legacy_groups:
                contract += " " + str(policy.timing["short_limit"]) + " " + str(policy.timing["moderate_limit"])
            if policy.restore_mask != 511:
                contract += " RESTORE " + str(policy.restore_mask)
            contract += " ORDER " + policy.timing['group_order']
            contract += " CLEANUP " + str(int(policy.simulation_settings['remove_stopped_open_junctions'])) + " " + str(policy.simulation_settings['open_junction_timeout_s'])
            if policy.camera_schema:
                contract += " CAMERAS " + str(len(policy.camera_layout)) + " " + " ".join(str(v) for c in policy.camera_layout for v in (c['signal_id'],c['group']))
        elif policy.training:
            contract = " V2 HOLD"
        print("READY " + policy.algorithm + contract, flush=True)
    except LookupError as error:
        print("SELECT " + str(error), flush=True)
        return
    except Exception as error:
        print("ERROR " + str(error).replace("\n", " "), flush=True)
        return
    for line in sys.stdin:
        try:
            values = line.strip().split()
            if values == ["QUIT"]:
                return
            count = policy.observation_size
            mask_count = policy.groups+1 if policy.grouped else 2
            command = "OBS8" if policy.green_history else "OBS7" if policy.camera_timing else "OBS6" if policy.camera_schema else "OBS3" if policy.legacy_groups else "OBS5" if policy.classification else "OBS4" if policy.practical else "OBS2" if policy.training else "OBS"
            if len(values) != count + mask_count + 1 or values[0] != command:
                raise ValueError("Observation protocol does not match the policy schema")
            with contextlib.redirect_stdout(sys.stderr):
                green = policy.predict(list(map(float, values[1:1+count])), list(map(float, values[1+count:])))
            print(("REQUEST " if policy.training else "ACTION ") + " ".join(map(str, green)), flush=True)
        except Exception as error:
            print("ERROR " + str(error).replace("\n", " "), flush=True)
            return


if __name__ == "__main__":
    main()

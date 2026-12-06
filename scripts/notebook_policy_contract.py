"""Recognize exported train (3) inference contracts without executing a notebook."""
import json
import math

TIMING = ("tg", "min_green", "tr", "yellow", "max_red", "decision_interval",
          "camera_range", "short_limit", "moderate_limit")


def exported_network(state):
    shapes = {key: tuple(value.shape) for key, value in state.items()}
    if "obs_scale" in shapes and len(shapes["obs_scale"]) == 1:
        width = shapes["obs_scale"][0]
        groups = width//5
        if width != groups*5 or not 2 <= groups <= 64 or len(shapes.get("trunk.0.weight", ())) != 2:
            return None
        expected = {"obs_scale": (width,), "min_green_t": ()}
        # The notebook has exported both 128->128 and 256->256->128 trunks.
        # Infer each Linear/LayerNorm/activation block rather than fixing depth
        # or requiring every hidden layer to have the same width. The original
        # TorchScript graph still performs all inference and normalization.
        hidden, block = width, 0
        while f"trunk.{block*3}.weight" in shapes:
            linear, norm = f"trunk.{block*3}", f"trunk.{block*3+1}"
            shape = shapes[linear+".weight"]
            if len(shape) != 2 or shape[1] != hidden or shape[0] < 1:
                return None
            output = shape[0]
            expected.update({linear+".weight": (output, hidden), linear+".bias": (output,),
                             norm+".weight": (output,), norm+".bias": (output,)})
            hidden, block = output, block+1
        expected.update({"val_head.weight": (1, hidden), "val_head.bias": (1,),
                         "adv_head.weight": (groups+1, hidden), "adv_head.bias": (groups+1,)})
        features = 5
    elif "obs_mean" in shapes and len(shapes["obs_mean"]) == 1:
        width = shapes["obs_mean"][0]
        groups = width//14
        if width != groups*14 or not 3 <= groups <= 64:
            return None  # Two-group exports keep the established traffic-v2 path.
        expected = {"obs_mean": (width,), "obs_std": (width,), "min_green_t": (),
                    "backbone.0.weight": (256, width), "backbone.0.bias": (256,),
                    "backbone.1.weight": (256,), "backbone.1.bias": (256,),
                    "backbone.3.weight": (256, 256), "backbone.3.bias": (256,),
                    "backbone.4.weight": (256,), "backbone.4.bias": (256,),
                    "val_head.0.weight": (128, 256), "val_head.0.bias": (128,),
                    "val_head.2.weight": (1, 128), "val_head.2.bias": (1,),
                    "adv_head.0.weight": (128, 256), "adv_head.0.bias": (128,),
                    "adv_head.2.weight": (groups+1, 128), "adv_head.2.bias": (groups+1,)}
        features = 14
    else:
        return None
    if shapes != expected:
        return None
    if any(not value.isfinite().all().item() for value in state.values()):
        raise ValueError("Notebook policy contains nonfinite weights")
    normalizer = state["obs_scale" if features == 5 else "obs_std"]
    if not (normalizer > 0).all().item():
        raise ValueError("Notebook policy has invalid normalization scales")
    minimum = float(state["min_green_t"].item())
    if not 0 <= minimum <= 120:
        raise ValueError("Notebook policy has an invalid minimum-green timer")
    return features, groups, minimum


def notebook_contract(path, config, features, groups, minimum=None, state=None):
    from traffic_observations import FEATURES, SCHEMA, TRAINING_FEATURES
    defaults = dict(algorithm="DuelingDQN", observation_schema=SCHEMA if features == 5 else "traffic_v3",
                    group_count=groups, feature_names=list(FEATURES if features == 5 else TRAINING_FEATURES),
                    layout="joint", action_mode="joint_hold_scores",
                    observation_input="observation", output="q_values")
    for key, value in defaults.items():
        if key in config and config[key] != value:
            raise ValueError(f"Policy metadata {key} conflicts with the train (3) export")
    meta = {}
    meta_path = path.parent/"model_meta.json"
    # A self-contained export must not accidentally consume another model's
    # generic model_meta.json when several policies share a Downloads folder.
    if not all(name in config.get("controller", {}) for name in TIMING) and meta_path.is_file() and meta_path.stat().st_size:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if not isinstance(meta, dict):
            raise ValueError("model_meta.json must contain an object")
        for key, expected in (("group_count", groups), ("obs_dim", groups*features),
                              ("act_dim", groups+1), ("hold_action", groups)):
            if key in meta and meta[key] != expected:
                raise ValueError(f"model_meta.json {key} does not match these weights")
        if state is not None and features == 14:
            import numpy as np
            for key in ("obs_mean", "obs_std"):
                if key in meta and (np.asarray(meta[key]).shape != (groups*features,) or
                                    not np.allclose(meta[key], state[key].numpy(), rtol=1e-5, atol=1e-6)):
                    raise ValueError(f"model_meta.json {key} does not match the embedded normalization")
    aliases = dict(tg=("Tg_s", "tg_seconds"), min_green=("min_green_s", "min_green_seconds"),
                   tr=("Tr_s", "tr_seconds"), yellow=("yellow_s", "yellow_seconds"),
                   max_red=("max_red_s", "max_red_seconds"), max_red_enabled=("max_red_enabled",), decision_interval=("decision_interval_s",),
                   camera_range=("camera_range_m",), short_limit=("short_limit_m",),
                   moderate_limit=("moderate_limit_m",), group_order=("group_order",))
    supplied = {}
    for name, keys in aliases.items():
        for key in keys:
            if key in meta:
                supplied[name] = meta[key]
                break
    supplied.update(config.get("controller", {}))
    if "max_red_enabled" in supplied and "max_red" not in supplied:
        supplied["max_red"] = 60. if supplied["max_red_enabled"] else 0.
    if minimum is not None:
        if "min_green" in supplied and not math.isclose(supplied["min_green"], minimum, abs_tol=1e-5):
            raise ValueError("Metadata minimum green conflicts with the timer embedded in the weights")
        supplied["min_green"] = minimum
    controller = dict(tg=5., min_green=5., tr=8., yellow=3., max_red=60., decision_interval=1.,
                      camera_range=50., short_limit=15., moderate_limit=35., group_order="free")
    controller.update(supplied)
    if "max_red" not in supplied:
        controller["max_red"] = max(60., controller["tr"]+controller["min_green"])
    if not all(name in supplied for name in ("camera_range", "short_limit", "moderate_limit")):
        # An incomplete camera definition must not overwrite the configured ROI.
        for name, value in (("camera_range", 50.), ("short_limit", 15.), ("moderate_limit", 35.)):
            supplied.pop(name, None);controller[name] = value
    restore = sum(1 << i for i, name in enumerate(TIMING) if name in supplied)
    return {**defaults, **config, "controller": controller}, restore

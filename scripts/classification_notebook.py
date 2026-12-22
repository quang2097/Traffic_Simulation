"""Standalone training helpers embedded in train 1232026.ipynb for Colab/local use."""
import copy
import csv
import hashlib
import json
import math
import random
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from camera_observations import CAMERA_SCHEMA, TIMED_CAMERA_SCHEMA, GREEN_CAMERA_SCHEMA, GREEN_GROUP_SCHEMA, LATE_CAMERA_SCHEMA, LATE_GROUP_SCHEMA, classified_action_mask, CAMERA_SCHEMAS, group_summary_observation, validate_camera_layout, camera_feature_names, camera_group_observation
from export_notebook_weights import training_reward_profile
from training_performance import save_training_performance

FEATURE_NAMES = ["queue_code", "phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s"]
PROFILE_KEYS = ("Tg_s", "yellow_s", "Tr_s", "min_green_s", "max_red_s", "max_red_enabled", "decision_interval_s",
                "camera_range_m", "short_limit_m", "moderate_limit_m", "switch_penalty", "group_order")


@dataclass
class TrainConfig:
    root_dir: str = ""
    output_dir: str = ""
    resume_weights: str = ""
    seed: int = 42
    device: str = "cuda" if torch.cuda.is_available() else "cpu"
    hidden_dims: tuple = (256, 256, 128)
    cql_epochs: int = 200
    cql_batch_size: int = 128
    cql_lr: float = 2e-4
    cql_alpha: float = .12
    cql_temp: float = 1.
    cql_sampling: str = "uniform"
    cql_decision_fraction: float = .75
    cql_validation_interval: int = 0  # Native rollouts per N offline epochs; callback opts in.
    show_training_plots: bool = False
    gamma: float = .99  # Discount per simulated second, including locked timers.
    tau: float = .005
    grad_clip: float = 5.
    patience: int = 25
    online_steps: int = 0  # Optional REAL C++ environment; no surrogate training.
    online_batch_size: int = 128
    online_lr: float = 1e-4
    online_epsilon_start: float = .5
    online_epsilon_end: float = .05
    online_epsilon_decay_fraction: float = .8
    online_progress_interval: int = 1000
    online_validation_interval: int = 0  # 0 disables separate greedy simulator rollouts.
    online_validation_seeds: tuple = (10001,10002,10003)
    online_validation_duration: float = 600.
    online_validation_max_vehicles: int = 70
    online_restore_best_validation: bool = True
    online_reward_profile: str = 'sum_max_wait_v3'
    online_late_selection: bool = True
    online_switch_penalty: float = 0.
    replay_capacity: int = 100000
    project_root: str = ""
    live_map: str = ""
    live_meters_per_pixel: float = 1.
    live_nodes: str = ""
    live_signals: str = ""
    live_groups: str = ""
    online_duration: float = 600.
    online_max_vehicles: int = 500
    online_randomize_max_vehicles: bool = True
    online_min_vehicles: int = 1
    online_randomize_seed: bool = True
    online_seed: int = 42
    online_min_rate: float = .02
    online_max_rate: float = 1.5
    online_rate_change_min: float = 10.
    online_rate_change_max: float = 40.
    online_zero_probability: float = .15
    online_speed_means: tuple = (4.,7.,6.,4.5,4.5)
    online_speed_stds: tuple = (.6,1.,1.,.7,.7)
    online_randomize_speed: bool = False
    online_speed_factor_min: float = .8
    online_speed_factor_max: float = 1.2
    online_road_speed_limit: float = 0.  # 0 preserves the authored road limits.
    online_remove_stopped_open_junctions: bool = True
    online_open_junction_timeout_s: float = 3.


class LiveEpisodeSampler:
    """Independent, reproducible traffic settings for each live episode."""
    def __init__(self,cfg,offline_seeds=(),reserved_seeds=()):
        self.cfg=cfg
        for name in ('online_randomize_max_vehicles','online_randomize_seed','online_randomize_speed','online_remove_stopped_open_junctions'):
            if type(getattr(cfg,name)) is not bool:raise ValueError(f'{name} must be boolean')
        if (type(cfg.online_min_vehicles) is not int or type(cfg.online_max_vehicles) is not int or
            not 1 <= cfg.online_min_vehicles <= cfg.online_max_vehicles <= 10000):
            raise ValueError('Live vehicle limits require 1 <= minimum <= maximum <= 10000')
        if type(cfg.online_seed) is not int or not 0 <= cfg.online_seed <= 2**31-1:
            raise ValueError('Live starting seed must be an integer in 0..2147483647')
        for name in ('live_meters_per_pixel','online_duration','online_min_rate','online_max_rate','online_rate_change_min','online_rate_change_max','online_zero_probability'):
            value=getattr(cfg,name)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):raise ValueError(f'Invalid {name}')
        if not .01 <= cfg.live_meters_per_pixel <= 100:raise ValueError('LIVE_METERS_PER_PIXEL must be 0.01..100, matching the map scale used to save the network')
        if not .1 <= cfg.online_duration <= 86400:raise ValueError('Live duration must be 0.1..86400 simulated seconds')
        if not 0 <= cfg.online_min_rate <= cfg.online_max_rate <= 100 or cfg.online_max_rate <= 0:
            raise ValueError('Live spawn rates require 0 <= minimum <= maximum <= 100, with maximum > 0')
        if not .1 <= cfg.online_rate_change_min <= cfg.online_rate_change_max <= 86400 or not 0 <= cfg.online_zero_probability <= 1:
            raise ValueError('Invalid live spawn-rate intervals/quiet probability')
        def speeds(value,name):
            if isinstance(value,str):
                try:value=tuple(float(x.strip()) for x in value.split(','))
                except ValueError:raise ValueError(f'{name} needs five comma-separated speeds in m/s')
            if not isinstance(value,(tuple,list)) or len(value)!=5 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in value):
                raise ValueError(f'{name} needs five finite values: Bike, Motorbike, Car, Truck, Bus')
            return tuple(value)
        self.speed_means=speeds(cfg.online_speed_means,'Speed means')
        self.speed_stds=speeds(cfg.online_speed_stds,'Speed standard deviations')
        lo,hi=cfg.online_speed_factor_min,cfg.online_speed_factor_max
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in (lo,hi,cfg.online_road_speed_limit)) or not .1<=lo<=hi<=5:
            raise ValueError('Speed factors require 0.1 <= minimum <= maximum <= 5')
        if cfg.online_road_speed_limit!=0 and not .1<=cfg.online_road_speed_limit<=50:
            raise ValueError('Road speed override must be 0 or 0.1-50 m/s')
        factors=(lo,hi,1.) if cfg.online_randomize_speed else (1.,)
        if any(not .05<=mean*factor<=50 for mean in self.speed_means for factor in factors) or any(not 0<=sd*factor<=50 for sd in self.speed_stds for factor in factors):
            raise ValueError('Effective speed means must be 0.05-50 m/s and standard deviations 0-50 m/s')
        simulation_profile(dict(remove_stopped_open_junctions=cfg.online_remove_stopped_open_junctions,open_junction_timeout_s=cfg.online_open_junction_timeout_s))
        self.used=set(offline_seeds)|set(reserved_seeds)|{cfg.online_seed}
        if not cfg.online_randomize_seed and cfg.online_seed in set(reserved_seeds):
            raise ValueError('Live seed overlaps a validation/test seed; choose another seed or enable randomization')
        self.rng=np.random.default_rng(cfg.online_seed)

    def next(self):
        cfg=self.cfg
        limit=int(self.rng.integers(cfg.online_min_vehicles,cfg.online_max_vehicles+1)) if cfg.online_randomize_max_vehicles else cfg.online_max_vehicles
        seed=cfg.online_seed
        if cfg.online_randomize_seed:
            seed=int(self.rng.integers(0,2**31))
            while seed in self.used:seed=int(self.rng.integers(0,2**31))
            self.used.add(seed)
        factor=float(self.rng.uniform(cfg.online_speed_factor_min,cfg.online_speed_factor_max)) if cfg.online_randomize_speed else 1.
        choice=dict(seed=seed,max_vehicles=limit,duration=cfg.online_duration,
                    min_rate=cfg.online_min_rate,max_rate=cfg.online_max_rate,
                    rate_change_min=cfg.online_rate_change_min,rate_change_max=cfg.online_rate_change_max,
                    zero_probability=cfg.online_zero_probability,speed_factor=factor,road_speed_limit=cfg.online_road_speed_limit,
                    remove_stopped_open_junctions=int(cfg.online_remove_stopped_open_junctions),open_junction_timeout_s=cfg.online_open_junction_timeout_s)
        choice.update({f'speed_mean_{i}':x for i,x in enumerate(self.speed_means)})
        choice.update({f'speed_std_{i}':x for i,x in enumerate(self.speed_stds)})
        return choice


def set_seed(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True


def hard_mask(observation, minimum, group_order="free", camera_layout=None, group_count=None,late_selection=False):
    g = camera_group_observation(np.asarray(observation).reshape(-1),group_count,camera_layout) if camera_layout else group_summary_observation(observation,group_count) if group_count else np.asarray(observation).reshape(-1, 5)
    return classified_action_mask(g,minimum,group_order,late_selection)


def simulation_profile(meta):
    """Unknown for older datasets; never invent their traffic-removal dynamics."""
    keys=('remove_stopped_open_junctions','open_junction_timeout_s')
    profile=meta.get('simulation')
    if profile is None and not any(k in meta for k in keys):return None
    profile=meta if profile is None else profile
    if not isinstance(profile,dict) or type(profile.get(keys[0])) is not bool:
        raise ValueError('Open-junction deletion must be boolean')
    timeout=profile.get(keys[1])
    if isinstance(timeout,bool) or not isinstance(timeout,(int,float)) or not math.isfinite(timeout) or not 1<=timeout<=3600:
        raise ValueError('Open-junction timeout must be 1-3600 seconds')
    return {k:profile[k] for k in keys}


def validate_profile(meta):
    if meta.setdefault("group_order", "free") not in ("free", "fixed"):
        raise ValueError("group_order must be free or fixed")
    limits = {"Tg_s": (0,120), "yellow_s": (.1,30), "Tr_s": (.1,120),
              "min_green_s": (0,120), "max_red_s": (0,3600), "decision_interval_s": (.1,60),
              "camera_range_m": (5,2000), "short_limit_m": (0,2000),
              "moderate_limit_m": (0,2000), "switch_penalty": (0,100)}
    for name, (low, high) in limits.items():
        value = meta.get(name)
        if isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"Metadata needs an explicit valid {name}; do not guess camera/timers")
    if not 0 < meta["short_limit_m"] < meta["moderate_limit_m"] < meta["camera_range_m"]:
        raise ValueError("Require 0 < short_limit_m < moderate_limit_m < camera_range_m")
    enabled = meta.setdefault("max_red_enabled",meta["max_red_s"]>0)
    if type(enabled) is not bool or enabled != (meta["max_red_s"]>0):
        raise ValueError("max_red_enabled must agree with max_red_s (0 means disabled)")
    if enabled and (meta["max_red_s"] < 5 or meta["max_red_s"] < meta["Tr_s"]+meta["min_green_s"]):
        raise ValueError("Maximum red must allow Tr and minimum green")


def load_schema5_dataset(data_dir):
    root = Path(data_dir).expanduser().resolve()
    # Combined files already include per-session records. Never read both copies.
    paths = [root] if root.is_file() else [root/"transitions.jsonl"] if (root/"transitions.jsonl").is_file() else sorted(root.rglob("transitions.jsonl"))
    if not paths:
        raise FileNotFoundError(f"No indexed transitions.jsonl under {root}")
    records, seen, metas, episodes, signature, duplicates = [], {}, {}, {}, None, 0
    for path in paths:
        with path.open(encoding="utf-8-sig") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                row = json.loads(line)
                late = row.get("schema") == 9
                fair = row.get("schema") in (8,9)
                separate = row.get("schema") in (6,7) or (fair and row.get("camera_count",0)>0)
                timing = row.get("schema") == 7 or (fair and separate)
                state_features = (5 if separate else 6) if fair else (4 if separate else 5)
                if row.get("schema") not in (5,6,7,8,9) or row.get("features_per_group") != state_features:
                    raise ValueError(f"{path}:{line_number}: expected schema 5 group classes or schema 6/7/8 classified cameras/groups")
                sid, groups = row.get("session_id"), row.get("group_count")
                if not isinstance(sid, str) or not re.fullmatch(r"[A-Za-z0-9_-][A-Za-z0-9_.-]*", sid):
                    raise ValueError("Every transition needs its original indexed session_id")
                if type(groups) is not int or not 2 <= groups <= 64 or type(row.get("seed")) is not int:
                    raise ValueError("Invalid group count or simulation seed")
                if sid not in metas:
                    candidates = [path.parent/sid/"metadata.json", path.parent/"metadata.json"]
                    meta_path = next((p for p in candidates if p.is_file() and json.loads(p.read_text(encoding="utf-8-sig")).get("session_id") == sid), None)
                    if meta_path is None:
                        raise ValueError(f"Missing metadata.json for session {sid}; copy the indexed session folders too")
                    meta = json.loads(meta_path.read_text(encoding="utf-8-sig"))
                    validate_profile(meta)
                    camera_layout = validate_camera_layout(meta.get('camera_layout'),groups) if separate else []
                    names = camera_feature_names(camera_layout,groups,timing,fair) if separate else FEATURE_NAMES+(["time_since_green_s"] if fair else [])
                    if meta.get("schema") != row['schema'] or meta.get("group_count") != groups or meta.get("seed") != row["seed"] or meta.get("feature_names") != names or meta.get("observation_schema") != (LATE_CAMERA_SCHEMA if late and separate else LATE_GROUP_SCHEMA if late else GREEN_CAMERA_SCHEMA if fair and separate else GREEN_GROUP_SCHEMA if fair else TIMED_CAMERA_SCHEMA if timing else CAMERA_SCHEMA if separate else "traffic_queue_class_v1"):
                        raise ValueError(f"Metadata/feature order mismatch for {sid}")
                    current = {key: meta[key] for key in PROFILE_KEYS}
                    current["group_count"] = groups
                    current['camera_layout'] = camera_layout
                    current['observation_schema'] = meta['observation_schema']
                    current['fairness_features'] = fair
                    current['controller_mode']=meta.setdefault('controller_mode','committed_v1')
                    if (meta['controller_mode']=='late_green_v1')!=late:raise ValueError('Observation/controller contract mismatch')
                    current['simulation'] = simulation_profile(meta)
                    profile=training_reward_profile(meta)
                    current['reward_profile']=profile
                    if fair and (meta.get('fairness_features') is not True or profile is None or meta.get('green_history_rule')!='since_last_green_start'):
                        raise ValueError('Missing or incompatible built-in maximum-wait reward profile')
                    if profile is not None:current.update(profile)
                    if timing and meta.get('features_per_camera') != 2:
                        raise ValueError('Timed cameras require queue code and queue age per camera')
                    if separate and (meta.get('camera_count') != len(camera_layout) or meta.get('observation_size') != len(camera_layout)*(2 if timing else 1)+state_features*groups):
                        raise ValueError("Metadata camera count/observation width differs from its layout")
                    if signature is not None and current != signature:
                        raise ValueError("Mixed camera, timer, group-order, group-count, simulation or reward settings; train separate models")
                    signature = current
                    # If camera snapshots accompany the data, verify their physical ROI.
                    camera = [meta[k] for k in ("camera_range_m", "short_limit_m", "moderate_limit_m")]
                    layout_path = meta_path.parent/"camera_groups.csv"
                    if layout_path.is_file():
                        with layout_path.open(encoding="utf-8-sig") as cameras:
                            layout = list(csv.DictReader(cameras))
                        if not layout or any(not math.isclose(float(r["camera_range_m"]), camera[0]) for r in layout):
                            raise ValueError("camera_groups.csv and metadata camera ranges disagree")
                        if separate and sorted((int(r['signal_id']),int(r['group'])) for r in layout) != [(c['signal_id'],c['group']) for c in camera_layout]:
                            raise ValueError("Camera CSV mapping differs from observation order/groups")
                    for name in ("map.png.signals", "network.nodes.signals"):
                        source = meta_path.parent/name
                        if source.is_file():
                            settings = re.findall(r"camera_range_m ([^ ]+) short_limit_m ([^ ]+) moderate_limit_m ([^\s]+)", source.read_text(encoding="utf-8-sig"))
                            if not settings or any(not np.allclose(list(map(float, values)), camera, rtol=0, atol=1e-6) for values in settings):
                                raise ValueError(f"{name} and metadata camera calibration disagree")
                    metas[sid] = meta
                meta = metas[sid]
                if meta['schema'] != row['schema']:
                    raise ValueError("A session changes observation schema")
                camera_layout = meta.get('camera_layout',[]) if separate else []
                if separate and row.get('camera_count') != len(camera_layout):
                    raise ValueError("Transition camera count differs from session metadata")
                if row.setdefault("group_order",meta["group_order"]) != meta["group_order"]:
                    raise ValueError("Transition group order conflicts with session metadata")
                if meta["seed"] != row["seed"] or meta["group_count"] != groups:
                    raise ValueError("A session changes seed or group count")
                for key in ("time", "next_time", "duration_s", "reward"):
                    value = row.get(key)
                    if isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value):
                        raise ValueError(f"Invalid {key} in {sid}")
                if row["time"] < 0 or row["duration_s"] < 0 or not math.isclose(row["next_time"]-row["time"], row["duration_s"], abs_tol=1e-6):
                    raise ValueError("duration_s must equal next_time - time")
                for key in ("done", "terminated", "truncated", "forced_switch"):
                    if type(row.get(key)) is not bool:
                        raise ValueError(f"Missing boolean {key}; regenerate with episode boundary flags")
                enabled = row.setdefault("max_red_enabled",meta["max_red_enabled"])
                if type(enabled) is not bool or enabled != meta["max_red_enabled"] or (not enabled and row["forced_switch"]):
                    raise ValueError("Transition maximum-red mode/forced switch conflicts with session metadata")
                if row["done"] != (row["terminated"] or row["truncated"]):
                    raise ValueError("Inconsistent termination/truncation flags")
                for key, mask_name, code_name in (("observation", "action_mask", "queue_code"), ("next_observation", "next_action_mask", "next_queue_code")):
                    values = np.asarray(row.get(key), dtype=np.float32)
                    if values.shape != ((len(camera_layout)*(2 if timing else 1)+state_features*groups) if separate else groups*state_features,) or not np.isfinite(values).all():
                        raise ValueError(f"Invalid {key} shape/values")
                    g = camera_group_observation(values,groups,camera_layout) if separate else group_summary_observation(values,groups)
                    if separate:
                        codes = values[:len(camera_layout)]
                        camera_key = 'next_camera_queue_code' if key.startswith('next_') else 'camera_queue_code'
                        if not np.isin(codes,[0,1,2,3]).all() or row.get(camera_key) != codes.tolist():
                            raise ValueError("Missing or inconsistent individual camera classes")
                        if timing:
                            prefix='next_' if key.startswith('next_') else ''
                            ages=values[len(camera_layout):2*len(camera_layout)]
                            changed=np.asarray(row.get(prefix+'camera_queue_changed_at_s'),dtype=np.float64)
                            recorded=np.asarray(row.get(prefix+'camera_queue_age_s'),dtype=np.float64)
                            at=row['next_time'] if prefix else row['time']
                            if (changed.shape!=ages.shape or recorded.shape!=ages.shape or not np.isfinite(changed).all() or not np.isfinite(recorded).all()
                                or (ages<0).any() or (changed<0).any() or (changed>at+1e-6).any()
                                or not np.allclose(ages,recorded,atol=1e-4) or not np.allclose(ages,at-changed,atol=1e-4)):
                                raise ValueError('Invalid camera queue-state ages/change times')
                        occupied = {c['group'] for c in camera_layout}
                        if any((g[i,1] < 0) != (i not in occupied) for i in range(groups)):
                            raise ValueError("Camera mapping and active group phases disagree")
                    if not np.isin(g[:,0], [0,1,2,3]).all() or not np.isin(g[:,1], [-1,0,1,2]).all() or (g[:,2] < 0).any() or (g[:,3:] < -1).any():
                        raise ValueError("Invalid queue classes, phases or timer values")
                    if fair:
                        prefix='next_' if key.startswith('next_') else ''
                        at=row['next_time'] if prefix else row['time']
                        ages=values[2*len(camera_layout):].reshape(groups,5)[:,-1] if separate else values.reshape(groups,6)[:,-1]
                        logged=np.asarray(row.get(prefix+'time_since_green_s'),dtype=np.float64)
                        timestamps=np.asarray(row.get(prefix+'last_green_at_s'),dtype=np.float64)
                        maximum=row.get(prefix+'current_max_stop_s')
                        if (logged.shape!=(groups,) or timestamps.shape!=(groups,) or not np.isfinite(timestamps).all() or not np.isfinite(logged).all()
                            or (ages<0).any() or not np.allclose(ages,logged,atol=1e-4) or (timestamps < -1).any() or ((timestamps<0)&(timestamps!=-1)).any()
                            or (timestamps>at+1e-6).any() or ((g[:,1]==2)&(timestamps<0)).any() or not np.allclose(ages,at-np.maximum(timestamps,0),atol=1e-4)
                            or isinstance(maximum,bool) or not isinstance(maximum,(int,float)) or not math.isfinite(maximum) or maximum<0):
                            raise ValueError('Invalid green-history clocks or current maximum stop')
                    if row.get(code_name) != g[:,0].tolist():
                        raise ValueError(f"Missing or inconsistent {code_name}")
                    mask = np.asarray(row.get(mask_name))
                    expected_mask=hard_mask(values,meta['min_green_s'],meta['group_order'],camera_layout,groups,late)
                    if mask.shape != (groups+1,) or not np.isin(mask, [0,1]).all() or not mask.any() or mask[-1]!=expected_mask[-1] or np.any(mask.astype(bool) & ~expected_mask):
                        raise ValueError(f"Invalid {mask_name}: locked/empty/non-red actions must be masked")
                if meta.get('reward_version') in ('mean_max_wait_v2','sum_max_wait_v3'):
                    components=row.get('delay_reward_components',{})
                    costs=[components.get(k) for k in ('stopped_vehicle_seconds','mean_wait_penalty','max_wait_penalty','switch_penalty')]
                    if row.get('reward_version')!=meta['reward_version'] or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) or x < -1e-6 for x in costs):
                        raise ValueError('Invalid mean/maximum-wait reward components')
                    if not math.isclose(row['reward'],-sum(costs),rel_tol=1e-6,abs_tol=1e-5):raise ValueError('Mean/maximum-wait reward breakdown differs from reward')
                    if not math.isclose(row.get('mean_wait_penalty_delta',-1),costs[1],rel_tol=1e-6,abs_tol=1e-5) or not math.isclose(row.get('adaptive_max_wait_penalty_delta',-1),costs[2],rel_tol=1e-6,abs_tol=1e-5):raise ValueError('Mean/maximum-wait cost integrals disagree')
                elif fair:
                    components=row.get('reward_components',{})
                    costs=[components.get(k) for k in ('stopped_vehicle_seconds','max_wait_penalty','switch_penalty')]
                    if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) or x < -1e-6 for x in costs):
                        raise ValueError('Invalid maximum-wait reward components')
                    if not math.isclose(row['reward'],-sum(costs),rel_tol=1e-6,abs_tol=1e-5) or not math.isclose(row.get('max_wait_penalty_delta',-1),costs[1],rel_tol=1e-6,abs_tol=1e-5):
                        raise ValueError('Maximum-wait reward breakdown differs from reward')
                if meta.get('reward_discounting')=='continuous_rate_trace_v1':validate_reward_trace(row)
                if late:
                    for prefix,key in (('', 'observation'),('next_','next_observation')):
                        eligible=hard_mask(row[key],meta['min_green_s'],meta['group_order'],camera_layout,groups,True)
                        kind=row.get(prefix+'decision_kind')
                        if kind not in ('locked','green','select_green') or ((kind=='select_green') != (not eligible[-1])):raise ValueError('Missing or inconsistent decision kind')
                action = row.get("action")
                if type(action) is not int or not 0 <= action <= groups or not row["action_mask"][action]:
                    raise ValueError("Illegal logged action; reject it instead of relabelling it as hold")
                key = (sid, row["time"], row["next_time"])
                encoded = hashlib.sha256(json.dumps(row, sort_keys=True, separators=(",", ":")).encode('utf-8')).digest()
                if key in seen:
                    if seen[key] != encoded:
                        raise ValueError("Conflicting transitions have the same session/time")
                    duplicates += 1
                    continue
                seen[key] = encoded
                records.append(row)
                episodes.setdefault(sid, []).append(row)
    for sid, episode in episodes.items():
        episode.sort(key=lambda r:r["time"])
        end, finished = 0., False
        for row in episode:
            if finished or not math.isclose(row["time"], end, abs_tol=1e-6):
                raise ValueError(f"Incomplete/discontinuous episode {sid}")
            end, finished = row["next_time"], row["done"]
        if not finished:
            raise ValueError(f"Finish recording session {sid} before training")
    forced = sum(r["forced_switch"] for r in records)
    eligible = [r for r in records if not r["forced_switch"] and r["duration_s"] > 1e-8]
    if not eligible:
        raise ValueError("No agent-controlled Stage 1 transitions remain")
    groups = signature['group_count']
    counts = np.bincount([r['action'] for r in eligible],minlength=groups+1).tolist()
    report = dict(total_rows=len(records), stage1_rows=len(eligible), excluded_forced_rows=forced, duplicate_rows=duplicates,
                  sessions=len(metas), action_counts=counts, simulation_seeds=sorted({r['seed'] for r in eligible}))
    if signature.get('fairness_features'):
        report['max_wait_penalty_total']=sum(r['max_wait_penalty_delta'] for r in records)
        report['max_observed_current_stop_s']=max(max(r['current_max_stop_s'],r['next_current_max_stop_s']) for r in records)
    report['decision_coverage']=decision_coverage(eligible,groups+1)
    report['decision_coverage_by_seed']=decision_coverage_by_seed(eligible,groups+1)
    print(json.dumps({k:v for k,v in report.items() if k != "decision_coverage_by_seed"}, indent=2))
    if any(count == 0 for count in counts[:-1]):
        print('Some voluntary actions have no training examples. Collect more legal hold/switch exploration across seeds before scaling training.')
    return dict(rows=eligible, all_rows=records, meta={**next(iter(metas.values())), **signature}, audit=report)


def split_dataset(data, seed=42):
    seeds = sorted({r["seed"] for r in data["rows"]})
    if len(seeds) < 2:
        raise ValueError("Collect at least two simulation seeds for held-out validation; three or more also reserve a test set")
    np.random.default_rng(seed).shuffle(seeds)
    n = max(1, len(seeds)//5)
    validation = set(seeds[:n])
    testing = set(seeds[n:2*n]) if len(seeds) >= 3 else set()
    split = {name: [r for r in data["rows"] if (r["seed"] in reserved)] for name,reserved in (("validation",validation),("test",testing))}
    split["train"] = [r for r in data["rows"] if r["seed"] not in validation|testing]
    print("Whole-seed split:", {name: sorted({r['seed'] for r in rows}) for name,rows in split.items()})
    fractions=[]
    for name,rows in split.items():
        if rows:
            coverage=decision_coverage(rows)
            fraction=coverage['choice_rows']/coverage['rows'];fractions.append(fraction)
            print(f"{name}: {coverage['choice_rows']}/{coverage['rows']} states allow a switch ({fraction:.1%})")
    if fractions and max(fractions)-min(fractions)>.25:
        print('Traffic decision coverage differs substantially between seed splits. Collect both light and busy traffic across seeds; overall TD can be dominated by empty/hold-only states.')
    return split


class TrafficQNetwork(nn.Module):
    def __init__(self, group_count=4, hidden_dims=(256,256,128), min_green_s=5., group_order="free", camera_layout=None, camera_timing=False, green_history=False,late_selection=False):
        super().__init__()
        self.group_count = group_count
        if group_order not in ("free", "fixed"):
            raise ValueError("group_order must be free or fixed")
        self.fixed_order = group_order == "fixed"
        layout = validate_camera_layout(camera_layout,group_count) if camera_layout else []
        self.camera_ids = [c['signal_id'] for c in layout]
        self.camera_groups = [c['group'] for c in layout]
        self.camera_count = len(layout)
        self.late_selection=bool(late_selection)
        if self.late_selection and not green_history:raise ValueError("Late selection requires green-history inputs")
        self.green_history = bool(green_history)
        self.group_features = 6 if self.green_history else 5
        self.state_features = 5 if self.green_history else 4
        self.camera_timing = (bool(camera_timing) or self.green_history) and bool(layout)
        self.camera_state_offset = self.camera_count*(2 if self.camera_timing else 1)
        self.obs_dim, self.act_dim = self.camera_state_offset+group_count*self.state_features if layout else group_count*self.group_features, group_count+1
        if layout:
            membership = torch.zeros(self.camera_count,group_count)
            for i,c in enumerate(layout):membership[i,c['group']]=1
            self.register_buffer('camera_membership',membership)
        self.register_buffer("min_green_t", torch.tensor(float(min_green_s)))
        self.register_buffer("obs_scale", torch.tensor([3.]*self.camera_count+([60.]*self.camera_count if self.camera_timing else [])+([2.,60.,10.,10.]+([60.] if self.green_history else []))*group_count if layout else ([3.,2.,60.,10.,10.]+([60.] if self.green_history else []))*group_count))
        layers, width = [], self.obs_dim
        if not hidden_dims or any(type(h) is not int or h < 1 for h in hidden_dims):
            raise ValueError("Use positive hidden layer widths")
        for hidden in hidden_dims:
            layers.extend([nn.Linear(width,hidden), nn.LayerNorm(hidden), nn.SiLU()])
            width = hidden
        self.trunk = nn.Sequential(*layers)
        self.val_head, self.adv_head = nn.Linear(width,1), nn.Linear(width,self.act_dim)

    def compute_action_mask(self, obs):
        if self.camera_count:
            state = obs[:,self.camera_state_offset:].reshape(-1,self.group_count,self.state_features)[:,:,:4]
            queued = (obs[:,:self.camera_count] > 0).to(obs.dtype) @ self.camera_membership
            g = torch.cat((queued.unsqueeze(2),state),dim=2)
        else:
            g = obs.reshape(-1,self.group_count,self.group_features)[:,:,:5]
        green = g[:,:,1] == 2
        locked = ((g[:,:,1] == 1) | (g[:,:,3] >= 0) | (g[:,:,4] >= 0)).any(dim=1,keepdim=True)
        mature = (~green | (g[:,:,2]+1e-6 >= self.min_green_t)).all(dim=1,keepdim=True)
        ready = (green.sum(dim=1,keepdim=True) == 1) & mature & ~locked
        requests = ready & (g[:,:,1] == 0) & (g[:,:,0] > 0)
        if self.fixed_order:
            ids = torch.arange(self.group_count,device=obs.device).reshape(1,-1)
            current = (green.to(torch.long)*ids).sum(dim=1,keepdim=True)
            distance = (ids-current-1) % self.group_count
            rank = torch.where(g[:,:,1] >= 0,distance,torch.full_like(distance,self.group_count))
            requests = requests & (ids == rank.argmin(dim=1,keepdim=True))
        hold=torch.ones_like(ready)
        if self.late_selection:
            marker=(g[:,:,3]==0)&(g[:,:,1]==0)
            selection=(~green.any(dim=1,keepdim=True)) & (~(g[:,:,1]==1).any(dim=1,keepdim=True)) & (marker.sum(dim=1,keepdim=True)==1) & (~(g[:,:,3]>0).any(dim=1,keepdim=True)) & (~(g[:,:,4]>=0).any(dim=1,keepdim=True))
            queued=(g[:,:,1]==0)&(g[:,:,0]>0)
            has_queue=queued.any(dim=1,keepdim=True)
            chosen=marker if self.fixed_order else ((has_queue & queued) | (~has_queue & marker))
            requests=(selection & chosen) | (~selection & requests);hold=~selection
        return torch.cat((requests,hold),dim=1)

    def forward(self, obs, action_mask=None):
        # Preserve -1 inactive timers so the zero Tr selection marker is visible.
        h = self.trunk((obs if self.late_selection else obs.clamp_min(0))/self.obs_scale)
        advantage = self.adv_head(h)
        mask = self.compute_action_mask(obs)
        if action_mask is not None:
            mask = mask & action_mask
        valid = mask.float()
        scores = self.val_head(h)+advantage-(advantage*valid).sum(-1,keepdim=True)/valid.sum(-1,keepdim=True).clamp_min(1)
        return scores.masked_fill(~mask,-1e9)


def restore_policy_weights(model, path, meta):
    extra={'traffic_policy.json':''}
    saved=torch.jit.load(str(Path(path).expanduser()),map_location='cpu',_extra_files=extra)
    encoded=extra['traffic_policy.json']
    if not encoded:raise ValueError('Resume requires an exported TorchScript policy with embedded metadata')
    contract=json.loads(encoded)
    if contract.get('group_count')!=model.group_count or contract.get('camera_layout',[])!=meta.get('camera_layout',[]) or contract.get('controller',{}).get('group_order','free')!=meta['group_order']:
        raise ValueError('Resume weights have a different group/camera/order contract')
    state=saved.state_dict();expected=model.state_dict()
    for name in ('obs_scale','min_green_t','camera_membership'):
        if name in expected and (name not in state or state[name].shape!=expected[name].shape or not torch.equal(state[name].cpu(),expected[name].cpu())):raise ValueError('Resume normalization/timer/camera mapping differs from the dataset')
    try:model.load_state_dict(state,strict=True)
    except RuntimeError as error:raise ValueError("Resume architecture differs; use the original hidden_dims and input layout") from error
    return model


def validate_reward_trace(row):
    trace=row.get('reward_trace')
    if row.get('reward_discounting')!='continuous_rate_trace_v1' or not isinstance(trace,list):raise ValueError('Missing time-consistent reward trace')
    elapsed=total=0.
    for part in trace:
        if not isinstance(part,(list,tuple)) or len(part)!=3 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in part):raise ValueError('Invalid reward trace segment')
        offset,duration,cost=part
        if duration<0 or cost < -1e-7 or not math.isclose(offset,elapsed,abs_tol=1e-6):raise ValueError('Reward trace has a gap, overlap or negative cost')
        elapsed+=duration;total+=cost
    if not math.isclose(elapsed,row['duration_s'],abs_tol=1e-5) or not math.isclose(total,-row['reward'],rel_tol=1e-6,abs_tol=1e-5):raise ValueError('Reward trace differs from physical time/cost')
    return trace


def learning_reward(row,gamma):
    if 'reward_trace' not in row:return row['reward']
    cached=row.get('_discounted_reward_cache')
    if cached is not None and cached[0]==gamma:return cached[1]
    if not 0<gamma<=1:raise ValueError('Discount must be in (0,1]')
    trace=validate_reward_trace(row);log_gamma=math.log(gamma);total=0.
    for offset,duration,cost in trace:
        factor=1. if duration==0 or log_gamma==0 else math.expm1(log_gamma*duration)/(log_gamma*duration)
        total+=gamma**offset*cost*factor
    result=-total;row['_discounted_reward_cache']=(gamma,result)
    return result


def training_batch(rows, device, reward_scale,gamma=.99):
    tensor = lambda values,dtype=torch.float32: torch.as_tensor(np.asarray(values),dtype=dtype,device=device)
    return (tensor([r['observation'] for r in rows]), tensor([r['next_observation'] for r in rows]),
            tensor([r['action'] for r in rows],torch.long), tensor([learning_reward(r,gamma)/reward_scale for r in rows]),
            tensor([r['duration_s'] for r in rows]), tensor([r['terminated'] for r in rows]),
            tensor([r['action_mask'] for r in rows],torch.bool), tensor([r['next_action_mask'] for r in rows],torch.bool))


def decision_coverage(rows, action_count=None):
    """Count actual switch opportunities, keeping hold-only states separate."""
    count = action_count or (len(rows[0]['action_mask']) if rows else 0)
    masks = np.asarray([r['action_mask'] for r in rows],dtype=bool).reshape(len(rows),count)
    requests=masks[:,:-1].any(axis=1)
    choice=requests & masks[:,-1];selection=requests & ~masks[:,-1]
    actions = np.asarray([r['action'] for r in rows],dtype=int)
    return dict(rows=len(rows), choice_rows=int(choice.sum()), hold_only_rows=int((~requests).sum()),selection_rows=int(selection.sum()),
                logged_action_counts=np.bincount(actions,minlength=count).tolist(),
                logged_choice_action_counts=np.bincount(actions[choice],minlength=count).tolist(),
                logged_selection_action_counts=np.bincount(actions[selection],minlength=count).tolist(),
                legal_action_counts=masks.sum(axis=0).astype(int).tolist())


def sampling_pools(rows):
    choice = np.asarray([any(r['action_mask'][:-1]) for r in rows],dtype=bool)
    return np.flatnonzero(choice),np.flatnonzero(~choice)


def decision_coverage_by_seed(rows, action_count=None):
    grouped={}
    for row in rows:grouped.setdefault(row['seed'],[]).append(row)
    return {str(seed):decision_coverage(group,action_count) for seed,group in sorted(grouped.items())}


def sample_training_indices(rows, cfg, rng, size=None, pools=None):
    """Resample states, never actions, rewards, masks or held-out rows."""
    if cfg.cql_sampling not in ('uniform','decision_balanced') or not 0 < cfg.cql_decision_fraction < 1:
        raise ValueError('Use uniform or decision_balanced sampling and a decision fraction strictly between 0 and 1')
    n = len(rows) if size is None else size
    if not len(rows) or n < 0:
        raise ValueError('Training sampling needs nonempty rows and a nonnegative size')
    if cfg.cql_sampling == 'uniform':
        return rng.permutation(len(rows)) if size is None else rng.integers(len(rows),size=n)
    choices,holds = sampling_pools(rows) if pools is None else pools
    if not len(choices) or not len(holds):
        return rng.permutation(len(rows)) if size is None else rng.integers(len(rows),size=n)
    if n == 0:return np.empty(0,dtype=int)
    choice_count = int(rng.random() < cfg.cql_decision_fraction) if n == 1 else min(n-1,max(1,round(n*cfg.cql_decision_fraction)))
    indices=np.concatenate((rng.choice(choices,choice_count,replace=True),rng.choice(holds,n-choice_count,replace=True)))
    rng.shuffle(indices)
    return indices


def masked_loss(model, target, batch, cfg, alpha=None, per_row=False):
    obs,nxt,action,reward,duration,terminated,mask,next_mask = batch
    mask = mask & model.compute_action_mask(obs)
    next_mask = next_mask & model.compute_action_mask(nxt)
    if not mask.gather(1,action[:,None]).all():
        raise ValueError("Logged action conflicts with model/controller safety mask")
    scores = model(obs,mask)
    selected = scores.gather(1,action[:,None]).squeeze(1)
    with torch.no_grad():
        next_action = model(nxt,next_mask).argmax(1,keepdim=True)
        continuation = target(nxt,next_mask).gather(1,next_action).squeeze(1)
        expected = reward+cfg.gamma**duration*(1-terminated)*continuation
    td = F.smooth_l1_loss(selected,expected,reduction='none')
    cql = cfg.cql_temp*torch.logsumexp(scores/cfg.cql_temp,dim=1)-selected
    if not per_row:td,cql = td.mean(),cql.mean()
    return td+(cfg.cql_alpha if alpha is None else alpha)*cql, td, cql


def validation_metrics(model, rows, cfg, reward_scale):
    if not rows:
        return None
    if getattr(model,'late_selection',False) and rows[0].get('schema')!=9:
        model=copy.deepcopy(model);model.late_selection=False
    total, counts = 0., np.zeros(model.act_dim,dtype=int)
    choice_counts=np.zeros_like(counts);legal_counts=np.zeros_like(counts);phase_counts=np.zeros_like(counts)
    choice_total,choice_rows=0.,0
    phase_total,phase_rows=0.,0
    model.eval()
    with torch.no_grad():
        for start in range(0,len(rows),512):
            chunk = rows[start:start+512]
            batch = training_batch(chunk,cfg.device,reward_scale,cfg.gamma)
            _,td,_ = masked_loss(model,model,batch,cfg,alpha=0,per_row=True)
            total += td.sum().item()
            effective = batch[6] & model.compute_action_mask(batch[0])
            requests=effective[:,:-1].any(dim=1)
            choice=requests & effective[:,-1];phase=requests & ~effective[:,-1]
            phase_rows+=int(phase.sum().item());phase_total+=td[phase].sum().item()
            choice_rows += int(choice.sum().item());choice_total += td[choice].sum().item()
            legal_counts += effective.sum(0).cpu().numpy()
            actions = model(batch[0],batch[6]).argmax(1).cpu().numpy()
            counts += np.bincount(actions,minlength=model.act_dim)
            choice_counts += np.bincount(actions[choice.cpu().numpy()],minlength=model.act_dim)
            phase_counts += np.bincount(actions[phase.cpu().numpy()],minlength=model.act_dim)
    hold_rows=len(rows)-choice_rows-phase_rows
    choice_td=choice_total/choice_rows if choice_rows else None
    hold_td=(total-choice_total-phase_total)/hold_rows if hold_rows else None
    selection=total/len(rows)
    if cfg.cql_sampling == 'decision_balanced' and choice_rows+phase_rows and hold_rows:
        selection=cfg.cql_decision_fraction*(choice_total+phase_total)/(choice_rows+phase_rows)+(1-cfg.cql_decision_fraction)*hold_td
    return dict(td_loss=total/len(rows), selection_td_loss=selection, choice_td_loss=choice_td, hold_only_td_loss=hold_td,
                action_counts=counts.tolist(), rows=len(rows),choice_rows=choice_rows,hold_only_rows=hold_rows,
                selection_rows=phase_rows,selection_action_counts=phase_counts.tolist(),
                choice_action_counts=choice_counts.tolist(),legal_action_counts=legal_counts.tolist(),
                choice_hold_fraction=float(choice_counts[-1]/choice_rows) if choice_rows else None,
                logged_choice_action_counts=decision_coverage(rows,model.act_dim)['logged_choice_action_counts'])


def train_offline_cql(model, split, cfg, traffic_validator=None):
    if cfg.cql_epochs < 1 or cfg.cql_batch_size < 1 or not 0 < cfg.gamma < 1 or cfg.cql_temp <= 0 or not 0 < cfg.tau <= 1 or cfg.cql_alpha < 0 or cfg.cql_lr <= 0:
        raise ValueError("Invalid training epochs, batch size, discount, temperature, tau or learning rate")
    training = split['train']
    # Statistics use training seeds only; no validation/test leakage.
    scale = max(1.,float(np.percentile(np.abs([r['reward'] for r in training]),90)))
    optimizer = torch.optim.AdamW(model.parameters(),lr=cfg.cql_lr,weight_decay=1e-4)
    target = copy.deepcopy(model).eval()
    rng = np.random.default_rng(cfg.seed)
    pools=sampling_pools(training)
    # Validate sampling before any optimizer update; held-out rows are never sampled.
    sample_training_indices(training,cfg,np.random.default_rng(cfg.seed),size=0,pools=pools)
    print('Training decision coverage:',json.dumps(decision_coverage(training)))
    print(f'Offline sampling: {cfg.cql_sampling}; requested decision fraction={cfg.cql_decision_fraction:.0%}')
    history = dict(td_loss=[],cql_loss=[],validation_td=[],validation_selection_td=[],traffic_validation=[],
                   checkpoint_selection='greedy_simulator_validation' if traffic_validator else cfg.cql_sampling)
    display_state={}
    best, best_state, best_epoch, stale = math.inf, None, 0, 0
    for epoch in range(cfg.cql_epochs):
        model.train()
        order, totals = sample_training_indices(training,cfg,rng,pools=pools), np.zeros(3)
        for start in range(0,len(order),cfg.cql_batch_size):
            rows = [training[i] for i in order[start:start+cfg.cql_batch_size]]
            loss,td,cql = masked_loss(model,target,training_batch(rows,cfg.device,scale,cfg.gamma),cfg)
            if not torch.isfinite(loss):
                raise ValueError("Nonfinite loss; inspect dataset reward/timer scales")
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(),cfg.grad_clip,error_if_nonfinite=True)
            optimizer.step()
            with torch.no_grad():
                for a,b in zip(target.parameters(),model.parameters()):
                    a.lerp_(b,cfg.tau)
            totals += [td.item()*len(rows),cql.item()*len(rows),len(rows)]
        metrics = validation_metrics(model,split['validation'],cfg,scale)
        validation = metrics['selection_td_loss']
        history['td_loss'].append(totals[0]/totals[2]);history['cql_loss'].append(totals[1]/totals[2]);history['validation_td'].append(metrics['td_loss']);history['validation_selection_td'].append(validation)
        selected_metric=validation
        if traffic_validator:
            traffic=traffic_validator(epoch+1,model)
            selected_metric=None if traffic is None else traffic['mean_reward_cost_per_s']
            if traffic is not None:
                history['traffic_validation'].append(traffic)
        if selected_metric is not None:
            if selected_metric < best:
                best,best_state,best_epoch,stale = selected_metric,copy.deepcopy(model.state_dict()),epoch+1,0
            else:stale += 1
        history['selected_epoch']=best_epoch
        if traffic_validator and selected_metric is not None:
            save_training_performance(offline=history,output_dir=cfg.output_dir,show=cfg.show_training_plots,display_state=display_state)
        if epoch == 0 or (epoch+1)%max(1,cfg.cql_epochs//20) == 0:
            print(f"CQL {epoch+1}/{cfg.cql_epochs}: TD={history['td_loss'][-1]:.4f}, validation={metrics['td_loss']:.4f}, selection TD={validation:.4f}")
        if cfg.patience > 0 and stale >= cfg.patience:
            break
    if best_state is None:raise ValueError('No evaluated offline checkpoint was available for selection')
    model.load_state_dict(best_state)
    print(f"Restored epoch {best_epoch} by {'greedy simulator traffic cost' if traffic_validator else cfg.cql_sampling+' validation TD'}.")
    return history,scale,best_epoch


def plot_training_diagnostics(history, metrics, groups):
    """Show mandatory holds separately from decisions with legal alternatives."""
    import matplotlib.pyplot as plt
    labels=[f'Group {g+1}' for g in range(groups)]+['Hold']
    panels=4 if metrics.get("selection_rows",0) else 3
    fig,axes=plt.subplots(1,panels,figsize=(6*panels,4))
    axes[0].plot(np.arange(1,len(history['td_loss'])+1),history['td_loss'],label='Training TD')
    axes[0].plot(np.arange(1,len(history['validation_td'])+1),history['validation_td'],label='Held-out TD (all states)')
    if 'validation_selection_td' in history:
        axes[0].plot(np.arange(1,len(history['validation_selection_td'])+1),history['validation_selection_td'],linestyle='--',label='Held-out TD (weighted diagnostic)')
    axes[0].set_xlabel('Epoch');axes[0].legend()
    axes[1].bar(labels,metrics['action_counts'])
    axes[1].set_title(f"Policy: all {metrics['rows']} held-out states")
    ids=np.arange(groups+1)
    axes[2].bar(ids-.2,metrics['logged_choice_action_counts'],width=.4,label='Recorded actions')
    axes[2].bar(ids+.2,metrics['choice_action_counts'],width=.4,label='Model choices')
    axes[2].set_xticks(ids,labels);axes[2].legend()
    axes[2].set_title(f"Switch allowed: {metrics['choice_rows']} states")
    if panels==4:
        axes[3].bar(labels[:-1],metrics["selection_action_counts"][:-1]);axes[3].set_title(f"After-clearance selection: {metrics['selection_rows']} states")
    print(f"Held-out states: {metrics['hold_only_rows']} hold-only; {metrics['choice_rows']} with a legal switch.")
    rate=metrics['choice_hold_fraction']
    if rate is None:print('This split has no voluntary switch opportunities; its hold count cannot diagnose switch preference.')
    else:
        print(f'Model voluntarily holds in {rate:.1%} of switch-eligible states.')
        if rate>=.9:print('Strong voluntary hold preference remains. Compare held-out traffic rollouts; check decision coverage and switch-delay cost before adopting these weights.')
    fig.tight_layout()
    return fig


def live_epsilon(cfg, step):
    values=(cfg.online_epsilon_start,cfg.online_epsilon_end,cfg.online_epsilon_decay_fraction)
    if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in values) or not 0<=values[1]<=values[0]<=1 or not 0<values[2]<=1:
        raise ValueError('Live exploration requires 0 <= end <= start <= 1 and 0 < decay fraction <= 1')
    if type(cfg.online_progress_interval) is not int or cfg.online_progress_interval<1:
        raise ValueError('Live progress interval must be a positive integer')
    fraction=min(1.,step/max(1.,cfg.online_steps*values[2]))
    return values[0]+fraction*(values[1]-values[0])


def select_live_action(model, obs, mask, cfg, rng, epsilon):
    legal=np.flatnonzero(mask)
    if not len(legal):raise ValueError('Live controller has no legal action')
    if len(legal)==1:return int(legal[0]),False
    explored=bool(rng.random()<epsilon)
    if explored:return int(rng.choice(legal)),True
    with torch.no_grad():
        scores=model(torch.as_tensor(obs.reshape(1,-1),device=cfg.device)).cpu().numpy()[0]
    return int(np.where(mask,scores,-np.inf).argmax()),False


def live_validation_seeds(cfg, split):
    """Reserve simulator-validation seeds without borrowing final test episodes."""
    interval=cfg.online_validation_interval
    if type(interval) is not int or interval<0:raise ValueError('Validation interval must be an integer >= 0 (0 disables it)')
    if not interval:return ()
    seeds=cfg.online_validation_seeds
    if isinstance(seeds,str):
        try:seeds=tuple(int(s.strip()) for s in seeds.split(','))
        except ValueError:raise ValueError('Validation seeds need comma-separated integers')
    if (not isinstance(seeds,(tuple,list)) or not seeds
        or any(type(s) is not int or not 0<=s<=2**31-1 for s in seeds) or len(set(seeds))!=len(seeds)):
        raise ValueError('Validation seeds must be unique integers in 0..2147483647')
    forbidden={r['seed'] for name in ('train','test') for r in split.get(name,[])}
    if forbidden.intersection(seeds):raise ValueError('Simulator validation seeds overlap offline training or final test seeds; choose separate seeds')
    duration=cfg.online_validation_duration
    if isinstance(duration,bool) or not isinstance(duration,(int,float)) or not math.isfinite(duration) or not .1<=duration<=86400:
        raise ValueError('Validation duration must be 0.1..86400 simulated seconds')
    if type(cfg.online_validation_max_vehicles) is not int or not 1<=cfg.online_validation_max_vehicles<=10000:
        raise ValueError('Validation vehicle cap must be an integer in 1..10000')
    if type(cfg.online_restore_best_validation) is not bool:raise ValueError('Restore-best-validation must be boolean')
    return tuple(seeds)


def evaluate_live_policy(model, meta, cfg, settings, seeds, step=0,stage='ddqn'):
    """Read-only greedy rollouts in a separate runner; no replay or optimizer use."""
    from traffic_rl_env import TrafficLightEnv
    sampler=LiveEpisodeSampler(cfg)
    overrides=dict(duration=cfg.online_validation_duration,max_vehicles=cfg.online_validation_max_vehicles,
                   min_rate=cfg.online_min_rate,max_rate=cfg.online_max_rate,
                   rate_change_min=cfg.online_rate_change_min,rate_change_max=cfg.online_rate_change_max,
                   zero_probability=cfg.online_zero_probability,speed_factor=1.,road_speed_limit=cfg.online_road_speed_limit,
                   remove_stopped_open_junctions=int(cfg.online_remove_stopped_open_junctions),
                   open_junction_timeout_s=cfg.online_open_junction_timeout_s)
    overrides.update({f'speed_mean_{i}':v for i,v in enumerate(sampler.speed_means)})
    overrides.update({f'speed_std_{i}':v for i,v in enumerate(sampler.speed_stds)})
    environment={'meters_per_pixel':cfg.live_meters_per_pixel,**settings,'duration':cfg.online_validation_duration,'max_vehicles':cfg.online_validation_max_vehicles}
    output=Path(cfg.output_dir)/('live-validation' if stage=='ddqn' else 'cql-validation')/f'{"step" if stage=="ddqn" else "epoch"}-{step:08d}'
    rows=[];was_training=model.training;model.eval()
    try:
        with TrafficLightEnv(cfg.live_map,cfg.live_nodes,cfg.live_signals,output,**environment) as env:
            for seed in seeds:
                obs,info=env.reset(seed,**overrides)
                total_reward=0.;choices=holds=selection_steps=zero_steps=0
                counts=[0]*model.act_dim;queued=set();served=set()
                while True:
                    layout=meta.get('camera_layout',[])
                    if obs.size!=model.obs_dim or (layout and info.get('camera_layout')!=layout):
                        raise ValueError('Validation scenario layout differs from the model')
                    state=camera_group_observation(obs.reshape(-1),model.group_count,layout) if layout else group_summary_observation(obs,model.group_count)
                    queued.update(np.flatnonzero(state[:,0]>0).tolist());served.update(np.flatnonzero(state[:,1]==2).tolist())
                    mask=np.asarray(info['action_mask'],dtype=bool) & hard_mask(obs,meta['min_green_s'],meta['group_order'],layout,model.group_count,model.late_selection)
                    if not mask.any():raise ValueError('Validation has no common legal action')
                    with torch.inference_mode():
                        scores=model(torch.as_tensor(obs.reshape(1,-1),dtype=torch.float32,device=cfg.device)).cpu().numpy()[0]
                    if not np.isfinite(scores).all():raise ValueError('Validation policy returned nonfinite values')
                    action=int(np.where(mask,scores,-np.inf).argmax())
                    choice=bool(mask[:-1].any() and mask[-1]);choices+=int(choice);holds+=int(choice and action==model.group_count)
                    selection_steps+=int(not mask[-1]);counts[action]+=1
                    previous_time=info['time'];obs,_,terminated,truncated,info=env.step(action)
                    total_reward+=info['reward']
                    zero_steps=zero_steps+1 if info['time']<=previous_time+1e-10 else 0
                    if zero_steps>100:raise RuntimeError('Validation stopped advancing simulated time')
                    if terminated or truncated:
                        state=camera_group_observation(obs.reshape(-1),model.group_count,layout) if layout else group_summary_observation(obs,model.group_count)
                        queued.update(np.flatnonzero(state[:,0]>0).tolist());served.update(np.flatnonzero(state[:,1]==2).tolist())
                        break
                seconds=info['time']
                rows.append(dict(engine=info['engine'],seed=seed,steps=sum(counts),simulation_seconds=seconds,
                                 max_vehicles=cfg.online_validation_max_vehicles,
                                 reward_cost_per_s=-total_reward/seconds,
                                 camera_stopped_vehicle_seconds=info['observed_delay_s'],
                                 mean_stopped_s=info['mean_stopped_s'],max_stopped_s=info['max_stopped_s'],
                                 current_max_stop_s=info['current_max_stop_s'],arrivals=info['arrivals'],
                                 current_mean_stop_s=info['current_mean_stop_s'],throughput_per_hour=info['arrivals']*3600/seconds,
                                 removed_open_junction_vehicles=info['removed_open_junction_vehicles'],
                                 physical_collisions=info['physical_collisions'],
                                 choice_steps=choices,voluntary_holds=holds,
                                 voluntary_hold_fraction=holds/choices if choices else None,
                                 selection_steps=selection_steps,action_counts=counts,
                                 queued_but_unserved_groups=[g+1 for g in sorted(queued-served)],directory=info['directory']))
    finally:model.train(was_training)
    if any(row['physical_collisions'] for row in rows):raise RuntimeError('Validation detected physical collisions; inspect its saved episodes')
    return dict(engine='Native',step=step,exploration=0.,seeds=list(seeds),episodes=rows,
                selection_metric='mean_undiscounted_reward_cost_per_s',
                mean_reward_cost_per_s=float(np.mean([r['reward_cost_per_s'] for r in rows])),
                mean_stopped_s=float(np.mean([r['mean_stopped_s'] for r in rows])),
                worst_max_stopped_s=max(r['max_stopped_s'] for r in rows),
                total_arrivals=sum(r['arrivals'] for r in rows),
                total_removals=sum(r['removed_open_junction_vehicles'] for r in rows))


def make_cql_traffic_validator(data,split,cfg):
    """Evaluate offline epochs using the dataset's actual controller/reward contract."""
    import time
    interval=cfg.cql_validation_interval
    if type(interval) is not int or interval<0:raise ValueError('CQL validation interval must be an integer >= 0')
    if not interval:return None
    root=Path(cfg.project_root).expanduser().resolve()
    if not (root/'scripts/traffic_rl_env.py').is_file() or not all((cfg.live_map,cfg.live_nodes,cfg.live_signals)):
        raise ValueError('CQL traffic validation requires the local Native project and map/nodes/signals paths')
    sys.path.insert(0,str(root/'scripts'))
    checked=copy.copy(cfg);checked.online_validation_interval=interval
    seeds=live_validation_seeds(checked,split);meta=data['meta'];run_id=f'cql-{time.time_ns()}'
    settings=dict(duration=cfg.online_validation_duration,max_vehicles=cfg.online_validation_max_vehicles,meters_per_pixel=cfg.live_meters_per_pixel,
        tg=meta['Tg_s'],tr=meta['Tr_s'],yellow=meta['yellow_s'],min_green=meta['min_green_s'],max_red=meta['max_red_s'],
        decision_interval=meta['decision_interval_s'],camera_range=meta['camera_range_m'],short_limit=meta['short_limit_m'],
        moderate_limit=meta['moderate_limit_m'],switch_penalty=meta['switch_penalty'],group_order=meta['group_order'],
        reward_profile=meta.get('reward_version','legacy'),late_selection=meta.get('controller_mode')=='late_green_v1')
    layout=meta.get('camera_layout',[])
    if layout:settings['observation_schema']='cameras-timed' if meta.get('fairness_features') else 'cameras-v2' if meta['observation_schema']==TIMED_CAMERA_SCHEMA else 'cameras'
    else:settings['observation_schema']='practical' if meta.get('fairness_features') else 'practical-v1'
    if cfg.live_groups:settings['groups']=cfg.live_groups
    def evaluate(epoch,model):
        if epoch!=1 and epoch%interval and epoch!=cfg.cql_epochs:return None
        print(f'CQL epoch {epoch}: greedy Native traffic validation, {len(seeds)} seeds, {cfg.online_validation_duration:g} s each.',flush=True)
        result=evaluate_live_policy(model,meta,cfg,settings,seeds,epoch,stage='cql')
        result.update(epoch=epoch,stage='offline_cql',training_run_id=run_id)
        path=Path(cfg.output_dir)/'cql_validation.jsonl';path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('a',encoding='utf-8') as stream:stream.write(json.dumps(result)+'\n')
        print(f"CQL traffic: mean stop={result['mean_stopped_s']:.2f} s, worst max={result['worst_max_stopped_s']:.2f} s, arrivals={result['total_arrivals']}, cost/s={result['mean_reward_cost_per_s']:.3f}",flush=True)
        return result
    return evaluate


def save_live_checkpoint(model,cfg,run_directory,step=None,run_id='recovery',destination=None):
    """Export a verified policy using the live recorder's actual contract, not old CQL metadata."""
    from export_notebook_weights import export_notebook_weights
    directory=Path(run_directory);metadata=json.loads((directory/'metadata.json').read_text(encoding='utf-8-sig'))
    with (directory/'transitions.jsonl').open(encoding='utf-8') as stream:
        first=next((json.loads(line) for line in stream if line.strip()),None)
    if first is None:raise ValueError('The live run has no observation available for checkpoint export')
    label=f'step-{step:09d}' if step is not None else 'current'
    output=Path(destination) if destination is not None else Path(cfg.output_dir)/'checkpoints'/run_id/label
    exported=export_notebook_weights(model,metadata,output,np.asarray([first['observation']],dtype=np.float32))
    checkpoint=dict(step=step,source_run=str(directory),engine='Native',weights=exported['torchscript'],
                    onnx=exported['onnx'],note='Weights-only continuation: optimizer and replay restart when resumed.')
    (output/'checkpoint.json').write_text(json.dumps(checkpoint,indent=2),encoding='utf-8')
    return checkpoint


def save_live_recovery(model,cfg,destination=None):
    """Recover the still-live notebook q_net after a failed trainer call."""
    import time
    log=Path(cfg.output_dir)/'live_episode_settings.jsonl'
    events=[json.loads(line) for line in log.read_text(encoding='utf-8').splitlines() if line.strip()]
    event=next((r for r in reversed(events) if r.get('event')=='started'),None)
    if event is None:raise ValueError('No live episode metadata is available in the output folder')
    output=Path(destination) if destination is not None else Path(cfg.project_root)/'build'/'recovered-policies'/f'live-{time.time_ns()}'
    result=save_live_checkpoint(model,cfg,event['directory'],destination=output)
    print('Recovered current notebook weights:',result['weights'],flush=True)
    print('Set RESUME_WEIGHTS to that file and choose a new OUTPUT_DIR to continue. Optimizer/replay start fresh.',flush=True)
    return result


def train_live_ddqn(model, data, split, cfg, reward_scale,offline_history=None):
    import time
    history = dict(engine='Native',ep_returns=[],ddqn_loss=[],forced_rows=0,training_seeds=[],episodes=[])
    if cfg.online_steps == 0:
        print("Live fine-tuning skipped. Optional Stage 2 uses the real C++ engine, not a queue surrogate.")
        return history
    root = Path(cfg.project_root).expanduser().resolve()
    if cfg.online_steps < 0 or cfg.online_batch_size < 1 or cfg.replay_capacity < 1 or not (root/'scripts/traffic_rl_env.py').is_file() or not all((cfg.live_map,cfg.live_nodes,cfg.live_signals)):
        raise ValueError("Live fine-tuning needs the local project root, built traffic_training runner and map/nodes/signals paths")
    initial_epsilon=live_epsilon(cfg,0)
    if cfg.online_reward_profile not in ('dataset','sum_max_wait_v3','mean_max_wait_v2','max_wait_v1','legacy') or isinstance(cfg.online_switch_penalty,bool) or not isinstance(cfg.online_switch_penalty,(int,float)) or not math.isfinite(cfg.online_switch_penalty) or not 0<=cfg.online_switch_penalty<=100:
        raise ValueError('Invalid live reward profile or switching cost')
    sys.path.insert(0,str(root/'scripts'))
    from traffic_rl_env import TrafficLightEnv
    meta = data['meta']
    if type(cfg.online_late_selection) is not bool:raise ValueError('online_late_selection must be boolean')
    late_mode=cfg.online_late_selection and model.green_history
    if cfg.online_late_selection and not model.green_history:print("Legacy inputs retain committed-phase control. Schema-9 green-history inputs are needed for late selection.",flush=True)
    if not isinstance(model,TrafficQNetwork):raise ValueError('Rebuild the model with the updated TrafficQNetwork and load its saved state before fine-tuning')
    model.late_selection=late_mode
    settings = dict(duration=cfg.online_duration,max_vehicles=cfg.online_max_vehicles,meters_per_pixel=cfg.live_meters_per_pixel,
                    tg=meta['Tg_s'],tr=meta['Tr_s'],yellow=meta['yellow_s'],min_green=meta['min_green_s'],
                    max_red=meta['max_red_s'],decision_interval=meta['decision_interval_s'],camera_range=meta['camera_range_m'],
                    short_limit=meta['short_limit_m'],moderate_limit=meta['moderate_limit_m'],switch_penalty=cfg.online_switch_penalty,
                    group_order=meta['group_order'])
    dataset_reward=data.setdefault('dataset_reward',dict(reward_version=meta.get('reward_version','legacy'),switch_penalty=meta['switch_penalty'],controller_mode=meta.get('controller_mode','committed_v1'),reward_profile=training_reward_profile(meta)))
    dataset_reward.setdefault('controller_mode',meta.get('controller_mode','committed_v1'))
    target_reward=dataset_reward['reward_version'] if cfg.online_reward_profile=='dataset' else cfg.online_reward_profile
    settings['reward_profile']=target_reward
    matching_reward=target_reward==dataset_reward['reward_version'] and math.isclose(cfg.online_switch_penalty,dataset_reward['switch_penalty']) and dataset_reward['controller_mode']==('late_green_v1' if late_mode else 'committed_v1')
    history['dataset_reward']=dict(dataset_reward)
    history['offline_replay_enabled']=matching_reward
    history['validation_reward_matches_live']=matching_reward
    if not matching_reward:print('Live reward differs from the offline dataset: learning uses live transitions only. Held-out action counts remain comparable; held-out TD still uses the old reward.',flush=True)
    layout = meta.get('camera_layout',[])
    settings['late_selection']=late_mode
    if layout:settings['observation_schema']='cameras-timed' if meta['observation_schema'] in (GREEN_CAMERA_SCHEMA,LATE_CAMERA_SCHEMA) else 'cameras-v2' if meta['observation_schema']==TIMED_CAMERA_SCHEMA else 'cameras'
    else:settings['observation_schema']='practical' if meta['observation_schema'] in (GREEN_GROUP_SCHEMA,LATE_GROUP_SCHEMA) else 'practical-v1'
    live_schema=(LATE_CAMERA_SCHEMA if layout else LATE_GROUP_SCHEMA) if late_mode else meta['observation_schema']
    if cfg.live_groups:
        settings['groups'] = cfg.live_groups
    validation_seeds=live_validation_seeds(cfg,split)
    reserved = {r['seed'] for name in ('validation','test') for r in split[name]}|set(validation_seeds)
    reserved.update(seed for r in (offline_history or {}).get('traffic_validation',[]) for seed in r.get('seeds',[]))
    sampler=LiveEpisodeSampler(cfg,{r['seed'] for r in data.get('all_rows',data['rows'])},reserved)
    history['validation_before_live']=validation_metrics(model,split['validation'],cfg,reward_scale)
    history['simulation_config']={name:getattr(cfg,name) for name in cfg.__dataclass_fields__ if name.startswith('online_')}
    rng = np.random.default_rng(cfg.seed+1)
    target = copy.deepcopy(model).eval()
    optimizer = torch.optim.AdamW(model.parameters(),lr=cfg.online_lr)
    replay, replay_slot, episode_return = [], 0, 0.
    history.update(steps=0,simulated_seconds=0.,hold_only_steps=0,choice_steps=0,exploration_steps=0,
                   action_counts=[0]*model.act_dim,choice_action_counts=[0]*model.act_dim,selection_steps=0,selection_action_counts=[0]*model.act_dim,
                   greedy_choice_action_counts=[0]*model.act_dim,progress=[])
    history['validation_rollouts']=[]
    history['validation_run_id']=f'live-{time.time_ns()}'
    display_state={}
    last_graph_signature=None
    def refresh_graphs():
        nonlocal last_graph_signature
        signature=(history['steps'],len(history['validation_rollouts']),history.get('exported_live_step'))
        if signature==last_graph_signature:return
        save_training_performance(history,offline_history,cfg.output_dir,show=cfg.show_training_plots,display_state=display_state)
        last_graph_signature=signature
    best_state=None;best_score=math.inf
    def validate(step):
        nonlocal best_state,best_score
        print(f'Greedy simulator validation at live step {step:,}: {len(validation_seeds)} seeds, {cfg.online_validation_duration:g} s each; training pauses, no learning.',flush=True)
        result=evaluate_live_policy(model,meta,cfg,settings,validation_seeds,step)
        if result.get('episodes'):
            try:
                checkpoint=save_live_checkpoint(model,cfg,result['episodes'][0]['directory'],step,history['validation_run_id'])
                history.setdefault('checkpoints',[]).append(checkpoint);result['checkpoint']=checkpoint['weights']
                print('Recoverable checkpoint:',checkpoint['weights'],flush=True)
            except Exception as error:
                result['checkpoint_error']=str(error)
                print('Checkpoint export failed (validation metrics remain available):',error,flush=True)
        result['training_run_id']=history['validation_run_id']
        result['is_best']=result['mean_reward_cost_per_s']<best_score
        if result['is_best']:
            best_score=result['mean_reward_cost_per_s'];best_state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
            history['best_validation_step']=step;history['best_validation_cost_per_s']=best_score
        history['validation_rollouts'].append(result)
        validation_path=Path(cfg.output_dir)/'live_validation.jsonl';validation_path.parent.mkdir(parents=True,exist_ok=True)
        history['validation_log']=str(validation_path)
        with validation_path.open('a',encoding='utf-8') as stream:stream.write(json.dumps(result)+'\n')
        print(f"Greedy validation: mean stop={result['mean_stopped_s']:.2f} s, worst max={result['worst_max_stopped_s']:.2f} s, arrivals={result['total_arrivals']}, removals={result['total_removals']}, cost/s={result['mean_reward_cost_per_s']:.3f}; best step={history['best_validation_step']:,}.",flush=True)
        refresh_graphs()
    if validation_seeds:
        print(f'Simulator validation seeds are reserved from live training: {list(validation_seeds)}',flush=True)
        if not cfg.online_min_vehicles<=cfg.online_validation_max_vehicles<=cfg.online_max_vehicles:
            print(f'Validation cap {cfg.online_validation_max_vehicles} is outside live training caps {cfg.online_min_vehicles}..{cfg.online_max_vehicles}.',flush=True)
        validate(0)
    print(f'Live DDQN (Native): {cfg.online_steps:,} environment steps; {cfg.online_duration:g} simulated seconds per episode; exploration {initial_epsilon:.0%} -> {cfg.online_epsilon_end:.0%}.',flush=True)
    started=time.perf_counter()
    episode_queued=set();episode_served=set()
    with TrafficLightEnv(cfg.live_map,cfg.live_nodes,cfg.live_signals,Path(cfg.output_dir)/'live-data',**settings) as env:
        log_path=Path(cfg.output_dir)/'live_episode_settings.jsonl'
        history['episode_log']=str(log_path)
        progress_path=Path(cfg.output_dir)/'live_progress.jsonl';history['progress_log']=str(progress_path)
        def log_episode(event,episode):
            with log_path.open('a',encoding='utf-8') as stream:stream.write(json.dumps(dict(event=event,**episode))+'\n')
            if event in ('finished','step_budget_reached'):
                print(f"Training episode {episode['index']}: mean stop={episode.get('mean_stopped_s',0):.2f} s, max stop={episode.get('max_stopped_s',0):.2f} s, arrivals={episode.get('arrivals',0)}, cap={episode['max_vehicles']}, seed={episode['seed']} ({event}).",flush=True)
                refresh_graphs()
        def reset_episode():
            nonlocal episode_queued,episode_served,matching_reward
            episode_queued=set();episode_served=set()
            choice=sampler.next();obs,info=env.reset(**choice)
            actual=json.loads((Path(info['directory'])/'metadata.json').read_text(encoding='utf-8-sig'))
            actual_profile=training_reward_profile(actual)
            # A reward-version label alone cannot detect changed physical scales.
            # Keep the original dataset profile across repeated fine-tuning calls.
            matching_reward=(target_reward==dataset_reward['reward_version'] and
                math.isclose(cfg.online_switch_penalty,dataset_reward['switch_penalty']) and
                dataset_reward['controller_mode']==actual.get('controller_mode','committed_v1') and
                dataset_reward.get('reward_profile')==actual_profile)
            history['offline_replay_enabled']=matching_reward
            history['validation_reward_matches_live']=matching_reward
            history['live_reward_profile']=actual_profile
            episode=dict(engine=info['engine'],index=len(history['episodes'])+1,**choice,directory=info['directory'],initial_spawn_rates=info['spawn_rates'],vehicle_speed_profiles=info['vehicle_speed_profiles'],
                         steps=0,return_sum=0.,simulated_seconds=0.,completed=False,removed_open_junction_vehicles=info['removed_open_junction_vehicles'],
                         training_step_start=history['steps'],training_step_end=history['steps'],epsilon_start=live_epsilon(cfg,history['steps']),
                         choice_steps=0,voluntary_holds=0,greedy_choice_steps=0,greedy_voluntary_holds=0,updates=0,loss_total=0.)
            history['episodes'].append(episode);history['training_seeds'].append(choice['seed']);log_episode('started',episode)
            print(f"Live episode {episode['index']}: seed={choice['seed']}, max vehicles={choice['max_vehicles']}, spawn={choice['min_rate']}..{choice['max_rate']} vehicles/s/node, speed factor={choice['speed_factor']:.3f}")
            return obs,info
        obs,info=reset_episode()
        for step in range(cfg.online_steps):
            if obs.size != model.obs_dim or info.get('observation_schema') != live_schema or (layout and info.get('camera_layout') != layout):
                raise ValueError("Live map group layout/schema differs from training")
            if info.get('group_order','free') != meta['group_order']:
                raise ValueError("Live environment group order differs from the dataset")
            mask = np.asarray(info['action_mask'],dtype=bool) & hard_mask(obs,meta['min_green_s'],meta['group_order'],layout,model.group_count,late_mode)
            epsilon=live_epsilon(cfg,step)
            action,explored=select_live_action(model,obs,mask,cfg,rng,epsilon)
            requests=bool(mask[:-1].any());selection=not bool(mask[-1]);choice=requests and not selection
            history['steps']+=1;history['choice_steps']+=int(choice);history['hold_only_steps']+=int(not requests)
            history['selection_steps']+=int(selection)
            if selection:history['selection_action_counts'][action]+=1
            history['action_counts'][action]+=1;history['exploration_steps']+=int(explored)
            if choice:
                history['choice_action_counts'][action]+=1
                if not explored:history['greedy_choice_action_counts'][action]+=1
            try:nxt,_,terminated,truncated,ni = env.step(action)
            except Exception as error:
                try:
                    recovery=save_live_recovery(model,cfg)
                    detail=' Current weights were recovered to '+recovery['weights']+'.'
                except Exception as recovery_error:
                    detail=' Recovery export also failed: '+str(recovery_error)+'. Keep the kernel/q_net alive for manual recovery.'
                raise RuntimeError('Native live step failed: '+str(error)+detail+' Do not repeat the same STEP: the simulator may already have advanced.') from error
            history['simulated_seconds']+=ni['duration_s']
            episode_return += ni['reward']
            episode=history['episodes'][-1];episode['steps']+=1;episode['return_sum']=episode_return;episode['simulated_seconds']=ni['time']
            episode['removed_open_junction_vehicles']=ni['removed_open_junction_vehicles']
            episode['mean_stopped_s']=ni['mean_stopped_s'];episode['max_stopped_s']=ni['max_stopped_s'];episode['arrivals']=ni['arrivals']
            episode.update(training_step_end=history['steps'],epsilon_end=epsilon,
                current_mean_stop_s=ni['current_mean_stop_s'],current_max_stop_s=ni['current_max_stop_s'],
                camera_stopped_vehicle_seconds=ni['observed_delay_s'],requested_spawns=ni['requested_spawns'],
                inserted_spawns=ni['inserted_spawns'],active_vehicles=ni['active_vehicles'],physical_collisions=ni['physical_collisions'])
            episode['choice_steps']+=int(choice);episode['voluntary_holds']+=int(choice and action==model.group_count)
            episode['greedy_choice_steps']+=int(choice and not explored)
            episode['greedy_voluntary_holds']+=int(choice and not explored and action==model.group_count)
            for measured in (obs,nxt):
                group_state=camera_group_observation(measured.reshape(-1),model.group_count,layout) if layout else group_summary_observation(measured,model.group_count)
                episode_queued.update(np.flatnonzero(group_state[:,0]>0).tolist())
                episode_served.update(np.flatnonzero(group_state[:,1]==2).tolist())
            episode['queued_but_unserved_groups']=[g+1 for g in sorted(episode_queued-episode_served)]
            if ni['forced_switch']:
                history['forced_rows'] += 1
            else:
                row = dict(observation=obs.reshape(-1).tolist(),next_observation=nxt.reshape(-1).tolist(),
                           action=action,reward=ni['reward'],duration_s=ni['duration_s'],terminated=terminated,
                           action_mask=mask.tolist(),next_action_mask=ni['action_mask'])
                row.update(schema=9 if late_mode else meta.get('schema',5),decision_kind=info.get('decision_kind','green'),next_decision_kind=ni.get('decision_kind','green'))
                if 'reward_trace' in ni:row.update(reward_trace=ni['reward_trace'],reward_discounting=ni['reward_discounting'])
                if len(replay) < cfg.replay_capacity:
                    replay.append(row)
                else:
                    replay[replay_slot] = row
                replay_slot = (replay_slot+1)%cfg.replay_capacity
            if replay:
                on_size = min(len(replay),max(1,cfg.online_batch_size//2)) if matching_reward else cfg.online_batch_size
                rows = [replay[int(i)] for i in rng.integers(len(replay),size=on_size)]
                if matching_reward:rows += [split['train'][int(i)] for i in rng.integers(len(split['train']),size=cfg.online_batch_size-on_size)]
                loss,_,_ = masked_loss(model,target,training_batch(rows,cfg.device,reward_scale,cfg.gamma),cfg,alpha=0)
                if not torch.isfinite(loss):
                    raise ValueError("Nonfinite live training loss")
                optimizer.zero_grad(set_to_none=True);loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(),cfg.grad_clip,error_if_nonfinite=True);optimizer.step()
                with torch.no_grad():
                    for a,b in zip(target.parameters(),model.parameters()):
                        a.lerp_(b,cfg.tau)
                history['ddqn_loss'].append(loss.item())
                episode['updates']+=1;episode['loss_total']+=loss.item()
            obs,info = nxt,ni
            if terminated or truncated:
                history['ep_returns'].append(episode_return);episode_return=0.
                episode['completed']=True;log_episode('finished',episode)
            if step==0 or (step+1)%cfg.online_progress_interval==0 or step+1==cfg.online_steps:
                choices=history['choice_steps'];greedy=sum(history['greedy_choice_action_counts'])
                progress=dict(steps=step+1,budget=cfg.online_steps,episodes=len(history['episodes']),
                              completed_episodes=sum(e['completed'] for e in history['episodes']),
                              simulated_seconds=history['simulated_seconds'],elapsed_seconds=time.perf_counter()-started,
                              updates=len(history['ddqn_loss']),epsilon=epsilon,forced_rows=history['forced_rows'],
                              episode_mean_stopped_s=ni['mean_stopped_s'],episode_max_stopped_s=ni['max_stopped_s'],episode_arrivals=ni['arrivals'],
                              hold_only_steps=history['hold_only_steps'],choice_steps=choices,selection_steps=history['selection_steps'],selection_action_counts=list(history['selection_action_counts']),exploration_steps=history['exploration_steps'],
                              choice_action_counts=list(history['choice_action_counts']),
                              greedy_choice_action_counts=list(history['greedy_choice_action_counts']),
                              voluntary_hold_fraction=history['choice_action_counts'][-1]/choices if choices else None,
                              greedy_hold_fraction=history['greedy_choice_action_counts'][-1]/greedy if greedy else None)
                history['progress'].append(progress)
                with progress_path.open('a',encoding='utf-8') as stream:stream.write(json.dumps(progress)+'\n')
                hold='n/a' if not choices else f"{progress['voluntary_hold_fraction']:.1%}"
                print(f"Live DDQN {step+1:,}/{cfg.online_steps:,} | episodes {progress['completed_episodes']}/{progress['episodes']} complete | simulated {progress['simulated_seconds']:,.1f} s | updates {progress['updates']:,} | exploration {epsilon:.1%} | voluntary hold {hold} ({choices:,} eligible states)",flush=True)
                refresh_graphs()
            if validation_seeds and ((step+1)%cfg.online_validation_interval==0 or step+1==cfg.online_steps):validate(step+1)
            if (terminated or truncated) and step+1<cfg.online_steps:obs,info=reset_episode()
        if history['episodes'] and not history['episodes'][-1]['completed']:log_episode('step_budget_reached',history['episodes'][-1])
    if best_state is not None and cfg.online_restore_best_validation:
        model.load_state_dict(best_state)
        history['exported_live_step']=history['best_validation_step'];history['exported_checkpoint_selection']='greedy_simulator_validation'
        print(f"Restored live step {history['exported_live_step']:,} for export using greedy simulator validation.",flush=True)
    else:
        history['exported_live_step']=history['steps'];history['exported_checkpoint_selection']='last_live_step'
    refresh_graphs()
    profile=simulation_profile(dict(remove_stopped_open_junctions=cfg.online_remove_stopped_open_junctions,open_junction_timeout_s=cfg.online_open_junction_timeout_s))
    meta.update(profile,simulation=profile)
    actual=json.loads((Path(history['episodes'][-1]['directory'])/'metadata.json').read_text(encoding='utf-8-sig'))
    for key in training_reward_profile(meta) or {}:meta.pop(key,None)
    actual_profile=training_reward_profile(actual)
    if actual_profile is not None:meta.update(actual_profile)
    meta['reward_profile']=actual_profile;meta['switch_penalty']=cfg.online_switch_penalty
    meta.update(schema=actual['schema'],observation_schema=actual['observation_schema'],controller_mode=actual['controller_mode'])
    history['validation_after_live']=validation_metrics(model,split['validation'],cfg,reward_scale)
    before,after=history['validation_before_live'],history['validation_after_live']
    if before and after:
        print('Live validation comparison:',json.dumps(dict(
            choice_td_before=before['choice_td_loss'],choice_td_after=after['choice_td_loss'],
            voluntary_hold_before=before['choice_hold_fraction'],voluntary_hold_after=after['choice_hold_fraction'])))
    return history

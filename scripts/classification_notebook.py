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

FEATURE_NAMES = ["queue_code", "phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s"]
PROFILE_KEYS = ("Tg_s", "yellow_s", "Tr_s", "min_green_s", "max_red_s", "max_red_enabled", "decision_interval_s",
                "camera_range_m", "short_limit_m", "moderate_limit_m", "switch_penalty")


@dataclass
class TrainConfig:
    root_dir: str = ""
    output_dir: str = ""
    seed: int = 42
    device: str = "cuda" if torch.cuda.is_available() else "cpu"
    hidden_dims: tuple = (256, 256, 128)
    cql_epochs: int = 200
    cql_batch_size: int = 128
    cql_lr: float = 2e-4
    cql_alpha: float = .12
    cql_temp: float = 1.
    gamma: float = .99  # Discount per simulated second, including locked timers.
    tau: float = .005
    grad_clip: float = 5.
    patience: int = 25
    online_steps: int = 0  # Optional REAL C++ environment; no surrogate training.
    online_batch_size: int = 128
    online_lr: float = 1e-4
    replay_capacity: int = 100000
    project_root: str = ""
    live_map: str = ""
    live_nodes: str = ""
    live_signals: str = ""
    live_groups: str = ""
    online_duration: float = 600.
    online_max_vehicles: int = 500


def set_seed(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True


def hard_mask(observation, minimum):
    g = np.asarray(observation).reshape(-1, 5)
    green = g[:, 1] == 2
    locked = np.any((g[:, 1] == 1) | (g[:, 3] >= 0) | (g[:, 4] >= 0))
    ready = green.sum() == 1 and np.all(~green | (g[:, 2]+1e-6 >= minimum)) and not locked
    return np.r_[ready & (g[:, 1] == 0) & (g[:, 0] > 0), True]


def validate_profile(meta):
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
                if row.get("schema") != 5 or row.get("features_per_group") != 5:
                    raise ValueError(f"{path}:{line_number}: expected schema 5 / five features per group")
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
                    if meta.get("group_count") != groups or meta.get("seed") != row["seed"] or meta.get("feature_names") != FEATURE_NAMES or meta.get("observation_schema") != "traffic_queue_class_v1":
                        raise ValueError(f"Metadata/feature order mismatch for {sid}")
                    current = {key: meta[key] for key in PROFILE_KEYS}
                    current["group_count"] = groups
                    if signature is not None and current != signature:
                        raise ValueError("Mixed camera, timer, group-count or reward settings; train separate models")
                    signature = current
                    # If camera snapshots accompany the data, verify their physical ROI.
                    camera = [meta[k] for k in ("camera_range_m", "short_limit_m", "moderate_limit_m")]
                    layout_path = meta_path.parent/"camera_groups.csv"
                    if layout_path.is_file():
                        with layout_path.open(encoding="utf-8-sig") as cameras:
                            layout = list(csv.DictReader(cameras))
                        if not layout or any(not math.isclose(float(r["camera_range_m"]), camera[0]) for r in layout):
                            raise ValueError("camera_groups.csv and metadata camera ranges disagree")
                    for name in ("map.png.signals", "network.nodes.signals"):
                        source = meta_path.parent/name
                        if source.is_file():
                            settings = re.findall(r"camera_range_m ([^ ]+) short_limit_m ([^ ]+) moderate_limit_m ([^\s]+)", source.read_text(encoding="utf-8-sig"))
                            if not settings or any(not np.allclose(list(map(float, values)), camera, rtol=0, atol=1e-6) for values in settings):
                                raise ValueError(f"{name} and metadata camera calibration disagree")
                    metas[sid] = meta
                meta = metas[sid]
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
                    if values.shape != (groups*5,) or not np.isfinite(values).all():
                        raise ValueError(f"Invalid {key} shape/values")
                    g = values.reshape(groups,5)
                    if not np.isin(g[:,0], [0,1,2,3]).all() or not np.isin(g[:,1], [-1,0,1,2]).all() or (g[:,2] < 0).any() or (g[:,3:] < -1).any():
                        raise ValueError("Invalid queue classes, phases or timer values")
                    if row.get(code_name) != g[:,0].tolist():
                        raise ValueError(f"Missing or inconsistent {code_name}")
                    mask = np.asarray(row.get(mask_name))
                    if mask.shape != (groups+1,) or not np.isin(mask, [0,1]).all() or not mask[-1] or np.any(mask.astype(bool) & ~hard_mask(values, meta["min_green_s"])):
                        raise ValueError(f"Invalid {mask_name}: locked/empty/non-red actions must be masked")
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
    print(json.dumps(report, indent=2))
    if any(count == 0 for count in counts[:-1]):
        print('Some voluntary actions have no training examples. Collect more legal hold/switch exploration across seeds before scaling training.')
    return dict(rows=eligible, meta={**next(iter(metas.values())), **signature}, audit=report)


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
    return split


class TrafficQNetwork(nn.Module):
    def __init__(self, group_count=4, hidden_dims=(256,256,128), min_green_s=5.):
        super().__init__()
        self.group_count = group_count
        self.obs_dim, self.act_dim = group_count*5, group_count+1
        self.register_buffer("min_green_t", torch.tensor(float(min_green_s)))
        self.register_buffer("obs_scale", torch.tensor([3.,2.,60.,10.,10.]*group_count))
        layers, width = [], self.obs_dim
        if not hidden_dims or any(type(h) is not int or h < 1 for h in hidden_dims):
            raise ValueError("Use positive hidden layer widths")
        for hidden in hidden_dims:
            layers.extend([nn.Linear(width,hidden), nn.LayerNorm(hidden), nn.SiLU()])
            width = hidden
        self.trunk = nn.Sequential(*layers)
        self.val_head, self.adv_head = nn.Linear(width,1), nn.Linear(width,self.act_dim)

    def compute_action_mask(self, obs):
        g = obs.reshape(-1,self.group_count,5)
        green = g[:,:,1] == 2
        locked = ((g[:,:,1] == 1) | (g[:,:,3] >= 0) | (g[:,:,4] >= 0)).any(dim=1,keepdim=True)
        mature = (~green | (g[:,:,2]+1e-6 >= self.min_green_t)).all(dim=1,keepdim=True)
        ready = (green.sum(dim=1,keepdim=True) == 1) & mature & ~locked
        return torch.cat((ready & (g[:,:,1] == 0) & (g[:,:,0] > 0), torch.ones_like(ready)),dim=1)

    def forward(self, obs, action_mask=None):
        h = self.trunk(obs.clamp_min(0)/self.obs_scale)
        advantage = self.adv_head(h)
        mask = self.compute_action_mask(obs)
        if action_mask is not None:
            mask = mask & action_mask
        valid = mask.float()
        scores = self.val_head(h)+advantage-(advantage*valid).sum(-1,keepdim=True)/valid.sum(-1,keepdim=True).clamp_min(1)
        return scores.masked_fill(~mask,-1e9)


def training_batch(rows, device, reward_scale):
    tensor = lambda values,dtype=torch.float32: torch.as_tensor(np.asarray(values),dtype=dtype,device=device)
    return (tensor([r['observation'] for r in rows]), tensor([r['next_observation'] for r in rows]),
            tensor([r['action'] for r in rows],torch.long), tensor([r['reward']/reward_scale for r in rows]),
            tensor([r['duration_s'] for r in rows]), tensor([r['terminated'] for r in rows]),
            tensor([r['action_mask'] for r in rows],torch.bool), tensor([r['next_action_mask'] for r in rows],torch.bool))


def masked_loss(model, target, batch, cfg, alpha=None):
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
    td = F.smooth_l1_loss(selected,expected)
    cql = (cfg.cql_temp*torch.logsumexp(scores/cfg.cql_temp,dim=1)-selected).mean()
    return td+(cfg.cql_alpha if alpha is None else alpha)*cql, td, cql


def validation_metrics(model, rows, cfg, reward_scale):
    if not rows:
        return None
    total, counts = 0., np.zeros(model.act_dim,dtype=int)
    model.eval()
    with torch.no_grad():
        for start in range(0,len(rows),512):
            chunk = rows[start:start+512]
            batch = training_batch(chunk,cfg.device,reward_scale)
            _,td,_ = masked_loss(model,model,batch,cfg,alpha=0)
            total += td.item()*len(chunk)
            actions = model(batch[0],batch[6]).argmax(1).cpu().numpy()
            counts += np.bincount(actions,minlength=model.act_dim)
    return dict(td_loss=total/len(rows), action_counts=counts.tolist(), rows=len(rows))


def train_offline_cql(model, split, cfg):
    if cfg.cql_epochs < 1 or cfg.cql_batch_size < 1 or not 0 < cfg.gamma < 1 or cfg.cql_temp <= 0 or not 0 < cfg.tau <= 1 or cfg.cql_alpha < 0 or cfg.cql_lr <= 0:
        raise ValueError("Invalid training epochs, batch size, discount, temperature, tau or learning rate")
    training = split['train']
    # Statistics use training seeds only; no validation/test leakage.
    scale = max(1.,float(np.percentile(np.abs([r['reward'] for r in training]),90)))
    optimizer = torch.optim.AdamW(model.parameters(),lr=cfg.cql_lr,weight_decay=1e-4)
    target = copy.deepcopy(model).eval()
    rng = np.random.default_rng(cfg.seed)
    history = dict(td_loss=[],cql_loss=[],validation_td=[])
    best, best_state, best_epoch, stale = math.inf, None, 0, 0
    for epoch in range(cfg.cql_epochs):
        model.train()
        order, totals = rng.permutation(len(training)), np.zeros(3)
        for start in range(0,len(order),cfg.cql_batch_size):
            rows = [training[i] for i in order[start:start+cfg.cql_batch_size]]
            loss,td,cql = masked_loss(model,target,training_batch(rows,cfg.device,scale),cfg)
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
        validation = validation_metrics(model,split['validation'],cfg,scale)['td_loss']
        history['td_loss'].append(totals[0]/totals[2]);history['cql_loss'].append(totals[1]/totals[2]);history['validation_td'].append(validation)
        if validation < best:
            best,best_state,best_epoch,stale = validation,copy.deepcopy(model.state_dict()),epoch+1,0
        else:
            stale += 1
        if epoch == 0 or (epoch+1)%max(1,cfg.cql_epochs//20) == 0:
            print(f"CQL {epoch+1}/{cfg.cql_epochs}: TD={history['td_loss'][-1]:.4f}, validation={validation:.4f}")
        if cfg.patience > 0 and stale >= cfg.patience:
            break
    model.load_state_dict(best_state)
    print(f"Restored epoch {best_epoch}; held-out TD is a diagnostic, not a traffic performance score.")
    return history,scale,best_epoch


def train_live_ddqn(model, data, split, cfg, reward_scale):
    history = dict(ep_returns=[],ddqn_loss=[],forced_rows=0,training_seeds=[])
    if cfg.online_steps == 0:
        print("Live fine-tuning skipped. Optional Stage 2 uses the real C++ engine, not a queue surrogate.")
        return history
    root = Path(cfg.project_root).expanduser().resolve()
    if cfg.online_steps < 0 or cfg.online_batch_size < 1 or cfg.replay_capacity < 1 or not (root/'scripts/traffic_rl_env.py').is_file() or not all((cfg.live_map,cfg.live_nodes,cfg.live_signals)):
        raise ValueError("Live fine-tuning needs the local project root, built traffic_training runner and map/nodes/signals paths")
    sys.path.insert(0,str(root/'scripts'))
    from traffic_rl_env import TrafficLightEnv
    meta = data['meta']
    settings = dict(duration=cfg.online_duration,max_vehicles=cfg.online_max_vehicles,
                    tg=meta['Tg_s'],tr=meta['Tr_s'],yellow=meta['yellow_s'],min_green=meta['min_green_s'],
                    max_red=meta['max_red_s'],decision_interval=meta['decision_interval_s'],camera_range=meta['camera_range_m'],
                    short_limit=meta['short_limit_m'],moderate_limit=meta['moderate_limit_m'],switch_penalty=meta['switch_penalty'])
    if cfg.live_groups:
        settings['groups'] = cfg.live_groups
    reserved = {r['seed'] for name in ('validation','test') for r in split[name]}
    seed = max(r['seed'] for r in data['rows'])+1000
    rng = np.random.default_rng(cfg.seed+1)
    target = copy.deepcopy(model).eval()
    optimizer = torch.optim.AdamW(model.parameters(),lr=cfg.online_lr)
    replay, replay_slot, episode_return = [], 0, 0.
    with TrafficLightEnv(cfg.live_map,cfg.live_nodes,cfg.live_signals,Path(cfg.output_dir)/'live-data',**settings) as env:
        obs,info = env.reset(seed)
        history['training_seeds'].append(seed)
        for step in range(cfg.online_steps):
            if obs.shape != (model.group_count,5) or info.get('observation_schema') != 'traffic_queue_class_v1':
                raise ValueError("Live map group layout/schema differs from training")
            mask = np.asarray(info['action_mask'],dtype=bool) & hard_mask(obs,meta['min_green_s'])
            if rng.random() < max(.02,.15*(1-step/max(1,cfg.online_steps))):
                action = int(rng.choice(np.flatnonzero(mask)))
            else:
                with torch.no_grad():
                    scores = model(torch.as_tensor(obs.reshape(1,-1),device=cfg.device)).cpu().numpy()[0]
                action = int(np.where(mask,scores,-np.inf).argmax())
            nxt,_,terminated,truncated,ni = env.step(action)
            episode_return += ni['reward']
            if ni['forced_switch']:
                history['forced_rows'] += 1
            else:
                row = dict(observation=obs.reshape(-1).tolist(),next_observation=nxt.reshape(-1).tolist(),
                           action=action,reward=ni['reward'],duration_s=ni['duration_s'],terminated=terminated,
                           action_mask=mask.tolist(),next_action_mask=ni['action_mask'])
                if len(replay) < cfg.replay_capacity:
                    replay.append(row)
                else:
                    replay[replay_slot] = row
                replay_slot = (replay_slot+1)%cfg.replay_capacity
            if replay:
                on_size = min(len(replay),max(1,cfg.online_batch_size//2))
                rows = [replay[int(i)] for i in rng.integers(len(replay),size=on_size)]
                rows += [split['train'][int(i)] for i in rng.integers(len(split['train']),size=cfg.online_batch_size-on_size)]
                loss,_,_ = masked_loss(model,target,training_batch(rows,cfg.device,reward_scale),cfg,alpha=0)
                if not torch.isfinite(loss):
                    raise ValueError("Nonfinite live training loss")
                optimizer.zero_grad(set_to_none=True);loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(),cfg.grad_clip,error_if_nonfinite=True);optimizer.step()
                with torch.no_grad():
                    for a,b in zip(target.parameters(),model.parameters()):
                        a.lerp_(b,cfg.tau)
                history['ddqn_loss'].append(loss.item())
            obs,info = nxt,ni
            if terminated or truncated:
                history['ep_returns'].append(episode_return);episode_return=0.
                seed += 1
                while seed in reserved:
                    seed += 1
                obs,info = env.reset(seed)
                history['training_seeds'].append(seed)
    return history

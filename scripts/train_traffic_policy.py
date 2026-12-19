"""CQL + masked Double-DQN for schema-5 camera data and the live C++ engine.

Read the combined dataset once. Split by simulation seed, never by individual
rows. Exported normalization and controller metadata are consumed by the app.
"""
import argparse
import copy
import json
import random
from pathlib import Path

import numpy as np
import torch
from torch import nn
from traffic_observations import FEATURES, SCHEMA, sensor_noise, queue_action_mask
from camera_observations import CAMERA_SCHEMA,TIMED_CAMERA_SCHEMA,GREEN_CAMERA_SCHEMA,GREEN_GROUP_SCHEMA,LATE_CAMERA_SCHEMA,LATE_GROUP_SCHEMA,classified_action_mask,group_summary_observation,camera_group_observation,camera_sensor_noise
from classification_notebook import simulation_profile,learning_reward
from export_notebook_weights import training_reward_profile


class DuelingPolicy(nn.Module):
    def __init__(self, mean, std, actions, min_green=0., group_order="free"):
        super().__init__()
        self.groups = actions-1
        if group_order not in ("free", "fixed"):
            raise ValueError("group_order must be free or fixed")
        self.fixed_order = group_order == "fixed"
        self.classification = len(mean) == self.groups*len(FEATURES)
        self.min_green = float(min_green)
        self.register_buffer("obs_mean", torch.as_tensor(mean, dtype=torch.float32))
        self.register_buffer("obs_std", torch.as_tensor(std, dtype=torch.float32).clamp_min(.1))
        self.backbone = nn.Sequential(nn.Linear(len(mean), 128), nn.LayerNorm(128), nn.ReLU(),
                                      nn.Linear(128, 128), nn.ReLU())
        self.value = nn.Linear(128, 1)
        self.advantage = nn.Linear(128, actions)

    @torch.jit.export
    def compute_action_mask(self, observation: torch.Tensor) -> torch.Tensor:
        if not self.classification:
            return torch.ones((observation.shape[0], self.groups+1), dtype=torch.bool, device=observation.device)
        groups = observation.reshape(observation.shape[0], self.groups, 5)
        queued, phase, age = groups[:, :, 0] > 0, groups[:, :, 1], groups[:, :, 2]
        red, green = phase == 0, phase == 2
        locked = ((groups[:, :, 3] >= 0) | (groups[:, :, 4] >= 0) | (phase == 1)).any(dim=1)
        mature = ((age + 1e-6 >= self.min_green) | ~green).all(dim=1)
        ready = (green.sum(dim=1) == 1) & mature & ~locked
        requests = red & queued & ready.unsqueeze(1)
        if self.fixed_order:
            ids = torch.arange(self.groups,device=observation.device).reshape(1,-1)
            current = (green.to(torch.long)*ids).sum(dim=1,keepdim=True)
            distance = (ids-current-1) % self.groups
            rank = torch.where(phase >= 0,distance,torch.full_like(distance,self.groups))
            requests = requests & (ids == rank.argmin(dim=1,keepdim=True))
        return torch.cat((requests, torch.ones_like(ready.unsqueeze(1))), dim=1)

    def forward(self, observation):
        features = self.backbone((observation-self.obs_mean)/self.obs_std)
        advantage = self.advantage(features)
        scores = self.value(features)+advantage-advantage.mean(dim=-1, keepdim=True)
        return scores.masked_fill(~self.compute_action_mask(observation), -1e9)


def load_dataset(path, groups=None):
    import csv
    import math
    import re
    path = Path(path).resolve()
    combined = path / "transitions.jsonl" if path.is_dir() else path
    with combined.open(encoding="utf-8-sig") as stream:
        first=next((json.loads(line) for line in stream if line.strip()),{})
    if first.get('schema') in (6,7,8,9):
        from classification_notebook import load_schema5_dataset
        data=load_schema5_dataset(path);m=data['meta']
        if groups is not None and groups!=m['group_count']:raise ValueError("Requested group count differs from the camera dataset")
        keys=dict(tg='Tg_s',min_green='min_green_s',tr='Tr_s',yellow='yellow_s',max_red='max_red_s',decision_interval='decision_interval_s',camera_range='camera_range_m',short_limit='short_limit_m',moderate_limit='moderate_limit_m',max_red_enabled='max_red_enabled',group_order='group_order')
        metadata=dict(controller={k:m[v] for k,v in keys.items()},group_count=m['group_count'],switch_penalty=m['switch_penalty'],feature_names=m['feature_names'],camera_layout=m['camera_layout'],source_meta=m,simulation=m.get('simulation'),reward_profile=training_reward_profile(m))
        return data['all_rows'],metadata,data['audit']['duplicate_rows']
    rows, metadata, skipped, metadata_cache, episodes = [], None, 0, {}, {}
    previous_session = None
    with combined.open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            row = json.loads(line)
            if row.get("schema") in (6,7,8,9):raise ValueError("Mixed group-summary and separate-camera schemas; train separate models")
            if row.get("schema") != 5 or (groups is not None and row.get("group_count") != groups):
                skipped += 1
                continue
            count = row["group_count"]
            if type(count) is not int or not 2 <= count <= 64 or row.get("features_per_group") != len(FEATURES):
                raise ValueError(f"Bad classification dimensions at line {number}")
            if rows and count != rows[0]["group_count"]:
                raise ValueError("Dataset has multiple group counts; choose --groups N")
            for key in ("observation", "next_observation"):
                values = np.asarray(row[key], dtype=np.float64)
                if values.shape != (count*len(FEATURES),) or not np.isfinite(values).all() or not np.isin(values[::5], [0, 1, 2, 3]).all():
                    raise ValueError(f"Invalid {key} or queue code at line {number}")
                code_key = "queue_code" if key == "observation" else "next_queue_code"
                if row.get(code_key) != values[::5].tolist():
                    raise ValueError(f"Missing/inconsistent {code_key} at line {number}")
                if not np.isin(values[1::5], [-1, 0, 1, 2]).all() or (values[2::5] < 0).any() or (values[3::5] < -1).any() or (values[4::5] < -1).any():
                    raise ValueError(f"Invalid controller clocks at line {number}")
            for key in ("action_mask", "next_action_mask"):
                values = np.asarray(row[key])
                if values.shape != (count+1,) or not np.isin(values, [0, 1]).all() or values[-1] != 1:
                    raise ValueError(f"Invalid {key} at line {number}")
                observation = row["observation" if key == "action_mask" else "next_observation"]
                eligible = queue_action_mask(np.asarray(observation).reshape(count, len(FEATURES)))
                if (values.astype(bool) & ~eligible).any():
                    raise ValueError(f"{key} permits an empty or non-red group at line {number}; regenerate data with queue-aware masks")
            action = row["action"]
            if type(action) is not int or not 0 <= action <= count or not row["action_mask"][action]:
                raise ValueError(f"Executed action is outside its legal mask at line {number}")
            for key in ("reward", "duration_s", "time", "next_time"):
                if not isinstance(row.get(key), (int, float)) or not math.isfinite(row[key]):
                    raise ValueError(f"Invalid {key} at line {number}")
            if row["duration_s"] < 0 or not math.isclose(row["next_time"]-row["time"], row["duration_s"], abs_tol=1e-6):
                raise ValueError(f"Duration does not match controller time at line {number}")
            if any(type(row.get(key)) is not bool for key in ("done", "terminated", "truncated")):
                raise ValueError(f"Missing episode boundary flags at line {number}")
            if type(row.get("forced_switch")) is not bool:
                raise ValueError(f"Missing/invalid forced_switch flag at line {number}")
            session = row.get("session_id")
            if not isinstance(session, str) or not re.fullmatch(r"[A-Za-z0-9_.-]+", session) or session in (".", ".."):
                raise ValueError(f"Missing/invalid session_id at line {number}; use the indexed transitions.jsonl")
            if session in episodes:
                end, done, seed = episodes[session]
                if done or previous_session != session or seed != row["seed"] or not math.isclose(row["time"], end, abs_tol=1e-6):
                    raise ValueError(f"Duplicate, interleaved or discontinuous session {session} at line {number}")
            elif not math.isclose(row["time"], 0, abs_tol=1e-6):
                raise ValueError(f"Session {session} does not start at time zero")
            episodes[session] = (row["next_time"], row["done"], row["seed"])
            previous_session = session
            directory = (combined.parent/session).resolve()
            if (combined.parent/"metadata.json").is_file():
                local = json.loads((combined.parent/"metadata.json").read_text(encoding="utf-8"))
                if local.get("session_id") == session:
                    directory = combined.parent
            if not directory.is_relative_to(combined.parent):
                raise ValueError("Session metadata must stay inside the dataset")
            if directory not in metadata_cache:
                meta = json.loads((directory/"metadata.json").read_text(encoding="utf-8"))
                if meta.get("schema") != 5 or meta.get("session_id") != session or meta.get("seed") != row.get("seed") or meta.get("group_count") != count or meta.get("observation_schema") != SCHEMA or meta.get("feature_names") != list(FEATURES):
                    raise ValueError("Classification metadata/session/feature order mismatch")
                camera = [meta[k] for k in ("camera_range_m", "short_limit_m", "moderate_limit_m")]
                if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in camera) or not 0 < camera[1] < camera[2] < camera[0]:
                    raise ValueError("Use 0 < short limit < moderate limit < camera range")
                with (directory/"camera_groups.csv").open(encoding="utf-8") as cameras:
                    layout = list(csv.DictReader(cameras))
                if not layout or any(not math.isclose(float(r["camera_range_m"]), camera[0]) for r in layout):
                    raise ValueError("Camera layout and metadata ranges disagree")
                for name in ("map.png.signals", "network.nodes.signals"):
                    text = (directory/name).read_text(encoding="utf-8")
                    settings = re.findall(r"camera_range_m ([^ ]+) short_limit_m ([^ ]+) moderate_limit_m ([^\s]+)", text)
                    if len(settings) != len(layout) or any(not np.allclose(list(map(float, item)), camera, rtol=0, atol=1e-6) for item in settings):
                        raise ValueError("Named signal camera settings and metadata disagree")
                metadata_cache[directory] = meta
            meta = metadata_cache[directory]
            controller = dict(tg=meta["Tg_s"], min_green=meta["min_green_s"], tr=meta["Tr_s"],
                              yellow=meta["yellow_s"], max_red=meta["max_red_s"],
                              decision_interval=meta["decision_interval_s"], camera_range=meta["camera_range_m"],
                              short_limit=meta["short_limit_m"], moderate_limit=meta["moderate_limit_m"])
            maximum = controller["max_red"]
            enabled = meta.get("max_red_enabled",maximum>0)
            if (isinstance(maximum,bool) or not isinstance(maximum,(int,float)) or not math.isfinite(maximum) or not 0 <= maximum <= 3600
                or type(enabled) is not bool or enabled != (maximum>0) or (enabled and (maximum<5 or maximum<controller["tr"]+controller["min_green"]))):
                raise ValueError("Invalid maximum-red setting; 0 and max_red_enabled=false disable it")
            controller["max_red_enabled"] = enabled
            order = meta.get("group_order", "free")
            if order not in ("free","fixed") or row.setdefault("group_order",order) != order:
                raise ValueError("Invalid or conflicting transition/session group order")
            controller["group_order"] = order
            for observation, mask in (("observation","action_mask"),("next_observation","next_action_mask")):
                legal = queue_action_mask(np.asarray(row[observation]).reshape(count,len(FEATURES)),order)
                if np.any(np.asarray(row[mask],dtype=bool) & ~legal):
                    raise ValueError("Action mask conflicts with the session group order")
            if type(row.get("max_red_enabled",enabled)) is not bool or row.get("max_red_enabled",enabled) != enabled or (not enabled and row["forced_switch"]):
                raise ValueError("Transition maximum-red mode/forced switch conflicts with metadata")
            signature = dict(controller=controller, group_count=count,
                             switch_penalty=meta["switch_penalty"], feature_names=list(FEATURES),simulation=simulation_profile(meta),reward_profile=training_reward_profile(meta))
            if metadata is not None and signature != metadata:
                raise ValueError("Mixed controller/camera/reward settings; train each contract separately")
            metadata = signature
            if row["duration_s"] > 1e-8:
                rows.append(row)
    if any(not done for _, done, _ in episodes.values()):
        raise ValueError("Finish every recording before training; an episode is incomplete")
    if not rows:
        raise ValueError("No usable schema-5 transitions; regenerate classification data")
    return rows, metadata, skipped


def split_forced_transitions(rows):
    """Keep safety interventions separate without joining across discarded steps.

    Validate complete episodes with load_dataset before filtering. Each retained
    transition keeps its original next observation, duration, masks and end flags.
    """
    eligible, forced = [], []
    for row in rows:
        flag = row.get("forced_switch")
        if type(flag) is not bool:
            raise ValueError("Every training transition needs a boolean forced_switch flag")
        (forced if flag else eligible).append(row)
    return eligible, forced


def split_by_seed(rows, seed=42):
    seeds = sorted({row["seed"] for row in rows})
    if len(seeds) < 2:
        raise ValueError("Record at least two different simulation seeds for a held-out split")
    rng = np.random.default_rng(seed)
    rng.shuffle(seeds)
    held_out = set(seeds[:max(1, len(seeds)//5)])
    return ([r for r in rows if r["seed"] not in held_out],
            [r for r in rows if r["seed"] in held_out])


def batch_tensors(rows, device, rng=None, camera_range=50, camera_layout=None, group_count=None,gamma=.99):
    obs = np.asarray([r["observation"] for r in rows], dtype=np.float32)
    nxt = np.asarray([r["next_observation"] for r in rows], dtype=np.float32)
    if rng is not None and not camera_layout:
        width=obs.shape[1]//group_count if group_count else len(FEATURES)
        def augment(x):
            groups=x.reshape(-1,width).copy();groups[:,:5]=sensor_noise(groups[:,:5],rng,camera_range);return groups.reshape(-1)
        obs = np.stack([augment(x) for x in obs]);nxt = np.stack([augment(x) for x in nxt])
        # A false-negative camera augmentation must not teach a request that the
        # embedded policy must mask. Preserve presence only for the logged action.
        for i, row in enumerate(rows):
            action = row["action"]
            if action < obs.shape[1]//width and obs[i, action*width] == 0:
                obs[i, action*width] = row["observation"][action*width]
    if rng is not None and camera_layout:
        obs=np.stack([camera_sensor_noise(x,rng,group_count,camera_layout) for x in obs])
        nxt=np.stack([camera_sensor_noise(x,rng,group_count,camera_layout) for x in nxt])
        for i,row in enumerate(rows):
            indices=[k for k,c in enumerate(camera_layout) if c['group']==row['action']]
            if indices and not np.any(obs[i,indices]>0):obs[i,indices]=np.asarray(row['observation'])[indices]
    for i,row in enumerate(rows):
        if row.get('decision_kind')=='select_green':obs[i]=row['observation']
        if row.get('next_decision_kind')=='select_green':nxt[i]=row['next_observation']
    def eligibility(x,row):
        state=camera_group_observation(x,group_count,camera_layout) if camera_layout else group_summary_observation(x,group_count) if group_count else x.reshape(-1,len(FEATURES))
        return classified_action_mask(state,0.,'free',row.get('schema')==9)
    mask = np.asarray([r["action_mask"] for r in rows], dtype=bool)
    next_mask = np.asarray([r["next_action_mask"] for r in rows], dtype=bool)
    mask &= np.stack([eligibility(x,row) for x,row in zip(obs,rows)])
    next_mask &= np.stack([eligibility(x,row) for x,row in zip(nxt,rows)])
    if any(not mask[i, row["action"]] for i, row in enumerate(rows)):
        raise ValueError("A logged voluntary action targets an empty or non-red group")
    def tensor(value, dtype=torch.float32):
        return torch.as_tensor(value, dtype=dtype, device=device)
    return (tensor(obs), tensor(nxt), tensor([r["action"] for r in rows], torch.long),
            tensor([learning_reward(r,gamma) for r in rows]), tensor([r["duration_s"] for r in rows]),
            tensor([r["terminated"] for r in rows], torch.bool),
            tensor(mask, torch.bool), tensor(next_mask, torch.bool))


def loss_for_batch(model, target, batch, gamma=.99, cql=.5):
    obs, nxt, action, reward, duration, terminated, mask, next_mask = batch
    scores = model(obs)
    selected = scores.gather(1, action[:, None]).squeeze(1)
    with torch.no_grad():
        next_action = model(nxt).masked_fill(~next_mask, -1e9).argmax(1)
        continuation = target(nxt).gather(1, next_action[:, None]).squeeze(1)
        # Durations include Tg, yellow, Tr and minimum service. External time
        # limits remain bootstrap-able; only actual MDP termination stops it.
        expected = reward + gamma**duration * (~terminated) * continuation
    td = nn.functional.smooth_l1_loss(selected, expected)
    conservative = (torch.logsumexp(scores.masked_fill(~mask, -1e9), dim=1)-selected).mean()
    return td+cql*conservative, td


def export_policy(model, metadata, output, report):
    if metadata.get('camera_layout') or metadata.get('source_meta',{}).get('schema') in (8,9):
        from export_notebook_weights import export_notebook_weights
        output=Path(output);g=metadata['group_count'];layout=metadata['camera_layout'];state_width=5 if getattr(model,'green_history',False) else 4;offset=len(layout)*(2 if getattr(model,'camera_timing',False) else 1);width=model.obs_dim
        samples=np.zeros((g,width),dtype=np.float32);samples[:,:len(layout)]=2
        for i in range(g):
            states=samples[i,offset:].reshape(g,state_width) if layout else samples[i].reshape(g,model.group_features)[:,1:]
            if not layout:samples[i].reshape(g,model.group_features)[:,0]=2
            states[:,1]=model.min_green_t.item()+2;states[:,2:4]=-1;states[i,0]=2
        export_notebook_weights(model,metadata['source_meta'],output,samples)
        (output/'training_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        return output/'traffic_policy.pt'

    import onnx
    import onnxruntime as ort
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    model = copy.deepcopy(model).cpu().eval()
    count = metadata["group_count"]
    model.min_green = float(metadata["controller"]["min_green"])
    config = dict(schema=1, algorithm="DuelingDQN", observation_schema=SCHEMA,
                  group_count=count, feature_names=list(FEATURES), layout="joint",
                  action_mode="joint_hold_scores", observation_input="observation", output="q_values",
                  voluntary_action_rule="red_and_nonempty_queue",
                  controller=dict(metadata["controller"]), training_report="training_report.json")
    if metadata.get('simulation') is not None:config['simulation']=metadata['simulation']
    if metadata.get('reward_profile') is not None:config['reward_profile']=metadata['reward_profile']
    config['controller']['switch_penalty']=metadata.get('switch_penalty',.5)
    example = torch.zeros(2, count*len(FEATURES))
    pt = output/"traffic_policy.pt"
    encoded = json.dumps(config, indent=2)
    torch.jit.trace(model, example).save(str(pt),_extra_files={"traffic_policy.json":encoded})
    onnx_path = output/"traffic_policy.onnx"
    torch.onnx.export(model, example, str(onnx_path), input_names=["observation"], output_names=["q_values"],
                      dynamic_axes={"observation": {0: "batch"}, "q_values": {0: "batch"}},
                      opset_version=17, dynamo=False)
    graph = onnx.load(onnx_path)
    tag = graph.metadata_props.add();tag.key="traffic.policy";tag.value=encoded
    onnx.checker.check_model(graph);onnx.save(graph,str(onnx_path))
    for path in (pt, onnx_path):
        Path(str(path)+".json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    rng = np.random.default_rng(72)
    samples = model.obs_mean.numpy()+rng.normal(size=(16, count*len(FEATURES))).astype(np.float32)*model.obs_std.numpy()
    states = samples.reshape(16, count, len(FEATURES))
    states[:, :, 0] = rng.integers(0, 4, (16, count))
    states[:, :, 1] = 0
    states[:, :, 2] = rng.uniform(0, 10, (16, count))
    states[:, :, 3:] = -1
    states[:, 0, 1] = 2
    states[:, 0, 2] = model.min_green+2
    states[0, :, 0] = 0  # All empty: hold only.
    states[1, -1, 0] = 3  # A queued red group must stay selectable after export.
    states[2, 0, 4] = 5  # Tg lock.
    states[3, 0, 1] = 1  # Yellow lock.
    states[4, :, 1] = 0;states[4, -1, 3] = 5  # Tr lock.
    states[5, 0, 2] = 0  # Minimum green.
    with torch.no_grad():
        reference = model(torch.from_numpy(samples)).numpy()
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(onnx_path), sess_options=options, providers=["CPUExecutionProvider"])
    actual = session.run(None, {"observation": samples})[0]
    np.testing.assert_allclose(actual, reference, rtol=1e-4, atol=1e-4)
    report["onnx_max_absolute_error"] = float(np.max(np.abs(actual-reference)))
    report.update(torch_version=torch.__version__, numpy_version=np.__version__,
                  onnx_version=onnx.__version__, onnxruntime_version=ort.__version__)
    (output/"training_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return pt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset")
    parser.add_argument("--output", default="build/practical-policy")
    parser.add_argument("--groups", type=int)
    parser.add_argument("--cql-sampling",choices=("uniform","decision_balanced"),default="uniform")
    parser.add_argument("--cql-decision-fraction",type=float,default=.75)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--updates", type=int, default=10000)
    parser.add_argument("--batch-size", type=int, default=128)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--gamma-per-second", type=float, default=.99)
    parser.add_argument("--cql", type=float, default=.5)
    parser.add_argument("--no-sensor-noise", action="store_true")
    parser.add_argument("--online-steps", type=int, default=0)
    parser.add_argument("--online-duration", type=float, default=600)
    parser.add_argument("--online-max-vehicles", type=int, default=500)
    parser.add_argument("--online-min-vehicles",type=int,default=1)
    parser.add_argument("--online-randomize-max-vehicles",action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument("--online-randomize-seed",action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument("--online-seed",type=int,default=42)
    parser.add_argument("--online-min-rate",type=float,default=.02)
    parser.add_argument("--online-max-rate",type=float,default=1.5)
    parser.add_argument("--online-rate-change-min",type=float,default=10.)
    parser.add_argument("--online-rate-change-max",type=float,default=40.)
    parser.add_argument("--online-zero-probability",type=float,default=.15)
    parser.add_argument("--online-speed-means",default="4,7,6,4.5,4.5",help="Mean desired speeds in m/s: Bike,Motorbike,Car,Truck,Bus")
    parser.add_argument("--online-speed-stds",default=".6,1,1,.7,.7")
    parser.add_argument("--online-randomize-speed",action=argparse.BooleanOptionalAction,default=False)
    parser.add_argument("--online-speed-factor-min",type=float,default=.8)
    parser.add_argument("--online-speed-factor-max",type=float,default=1.2)
    parser.add_argument("--online-road-speed-limit",type=float,default=0,help="0 keeps authored road limits; otherwise override in m/s")
    parser.add_argument('--online-remove-stopped-open-junctions',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--online-open-junction-timeout-s',type=float,default=3.)
    parser.add_argument('--online-reward-profile',choices=('sum_max_wait_v3','mean_max_wait_v2','dataset','max_wait_v1'),default='sum_max_wait_v3')
    parser.add_argument('--online-late-selection',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--online-switch-penalty',type=float,default=0.)
    parser.add_argument("--map")
    parser.add_argument("--nodes")
    parser.add_argument("--signals")
    parser.add_argument("--camera-groups", help="Comma-separated group index per signal, matching the training layout")
    args = parser.parse_args()
    if args.updates < 1 or args.batch_size < 1 or not 0 < args.gamma_per_second < 1 or args.cql < 0 or args.online_steps < 0 or args.learning_rate <= 0 or not np.isfinite(args.online_duration) or args.online_duration<=0 or args.online_max_vehicles<1:
        parser.error("Use positive updates/batch/rate, gamma in (0,1), nonnegative CQL/online steps")
    if args.online_steps and not all((args.map, args.nodes, args.signals)):
        parser.error("Live fine-tuning needs --map, --nodes and --signals")
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    random.seed(args.seed)
    rng = np.random.default_rng(args.seed)
    rows, metadata, skipped = load_dataset(args.dataset, args.groups)
    cql_rows, forced_rows = split_forced_transitions(rows)
    if not cql_rows:
        raise ValueError("No Stage 1 transitions remain after excluding forced_switch=true; collect agent-controlled decisions")
    train, validation = split_by_seed(cql_rows, args.seed)
    from classification_notebook import TrainConfig,sampling_pools,sample_training_indices,decision_coverage
    sampling_config=TrainConfig(cql_sampling=args.cql_sampling,cql_decision_fraction=args.cql_decision_fraction)
    pools=sampling_pools(train)
    sample_training_indices(train,sampling_config,rng,size=0,pools=pools)
    print('Training decision coverage:',json.dumps(decision_coverage(train)),flush=True)
    print(f"Stage 1: {len(cql_rows)} eligible transitions; excluded {len(forced_rows)} forced-switch transitions", flush=True)
    raw = np.asarray([r["observation"] for r in train], dtype=np.float32)
    camera_layout=metadata.get('camera_layout',[])
    if camera_layout or metadata.get('source_meta',{}).get('schema') in (8,9):
        from classification_notebook import TrafficQNetwork
        model=TrafficQNetwork(metadata['group_count'],(128,128),metadata['controller']['min_green'],metadata['controller']['group_order'],camera_layout,metadata['source_meta']['observation_schema'] in (TIMED_CAMERA_SCHEMA,GREEN_CAMERA_SCHEMA,LATE_CAMERA_SCHEMA),metadata['source_meta'].get('fairness_features',False),metadata['source_meta'].get('controller_mode')=='late_green_v1')
    else:
        model = DuelingPolicy(raw.mean(0), raw.std(0), metadata["group_count"]+1,
                              metadata["controller"]["min_green"],metadata["controller"]["group_order"])
    target = copy.deepcopy(model).eval()
    optimizer = torch.optim.Adam(model.parameters(), lr=args.learning_rate)
    camera = metadata["controller"]["camera_range"]
    noise_rng = None if args.no_sensor_noise else rng
    replay = list(train)

    def update(cql,offline=False):
        indices=sample_training_indices(train,sampling_config,rng,size=args.batch_size,pools=pools) if offline else rng.integers(0,len(replay),args.batch_size)
        selected = [replay[int(i)] for i in indices]
        batch = batch_tensors(selected, "cpu", noise_rng, camera,camera_layout,metadata["group_count"],args.gamma_per_second)
        optimizer.zero_grad()
        loss, _ = loss_for_batch(model, target, batch, args.gamma_per_second, cql)
        if not torch.isfinite(loss):
            raise ValueError("Nonfinite training loss")
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 10)
        optimizer.step()
        with torch.no_grad():
            for a, b in zip(target.parameters(), model.parameters()):
                a.lerp_(b, .01)
        return float(loss)

    for step in range(args.updates):
        loss = update(args.cql,offline=True)
        if step % 500 == 0:
            print(f"offline update={step} loss={loss:.4f}", flush=True)

    online_seeds = set();online_episodes=[];online_simulation_config={}
    online_forced_rows = 0
    if args.online_steps:
        from traffic_rl_env import TrafficLightEnv
        reserved = {r["seed"] for r in validation}
        from classification_notebook import TrainConfig,LiveEpisodeSampler
        names=('online_duration','online_max_vehicles','online_min_vehicles','online_randomize_max_vehicles','online_randomize_seed','online_seed','online_min_rate','online_max_rate','online_rate_change_min','online_rate_change_max','online_zero_probability','online_speed_means','online_speed_stds','online_randomize_speed','online_speed_factor_min','online_speed_factor_max','online_road_speed_limit','online_remove_stopped_open_junctions','online_open_junction_timeout_s','online_reward_profile','online_switch_penalty','online_late_selection')
        online_simulation_config={name:getattr(args,name) for name in names}
        live_cfg=TrainConfig(**online_simulation_config)
        sampler=LiveEpisodeSampler(live_cfg,{r['seed'] for r in rows},reserved)
        target_reward=(metadata.get('reward_profile') or {}).get('reward_version','legacy') if args.online_reward_profile=='dataset' else args.online_reward_profile
        late_mode=args.online_late_selection and getattr(model,'green_history',False)
        if hasattr(model,'late_selection'):model.late_selection=late_mode
        target=copy.deepcopy(model).eval()
        matching_reward=target_reward==(metadata.get('reward_profile') or {}).get('reward_version','legacy') and np.isclose(args.online_switch_penalty,metadata['switch_penalty']) and metadata.get('source_meta',{}).get('controller_mode','committed_v1')==('late_green_v1' if late_mode else 'committed_v1')
        if not matching_reward:
            replay=[]
            print('Live reward changed: old-reward offline rows are excluded from live replay; held-out TD still uses the original dataset reward.',flush=True)
        timing = metadata["controller"]
        settings = dict(duration=args.online_duration, max_vehicles=args.online_max_vehicles, tg=timing["tg"], tr=timing["tr"], yellow=timing["yellow"],
                        min_green=timing["min_green"], max_red=timing["max_red"],
                        decision_interval=timing["decision_interval"], camera_range=timing["camera_range"], short_limit=timing["short_limit"], moderate_limit=timing["moderate_limit"],
                        switch_penalty=args.online_switch_penalty,group_order=timing["group_order"],reward_profile=target_reward,late_selection=late_mode)
        if camera_layout:settings["observation_schema"]="cameras-timed" if metadata["source_meta"]["observation_schema"]in (GREEN_CAMERA_SCHEMA,LATE_CAMERA_SCHEMA) else "cameras-v2" if metadata["source_meta"]["observation_schema"]==TIMED_CAMERA_SCHEMA else "cameras"
        else:settings["observation_schema"]="practical" if metadata.get('source_meta',{}).get('schema') in (8,9) else "practical-v1"
        if args.camera_groups:
            settings["groups"] = args.camera_groups
        with TrafficLightEnv(args.map, args.nodes, args.signals, Path(args.output)/"online-data", **settings) as env:
            def reset_episode():
                nonlocal matching_reward
                choice=sampler.next();obs,info=env.reset(**choice)
                actual=json.loads((Path(info['directory'])/'metadata.json').read_text(encoding='utf-8-sig'))
                if matching_reward and training_reward_profile(actual)!=metadata.get('reward_profile'):
                    replay.clear();matching_reward=False
                    print('Live physical reward profile differs: offline replay is excluded.',flush=True)
                entry=dict(index=len(online_episodes)+1,**choice,directory=info['directory'],initial_spawn_rates=info['spawn_rates'],vehicle_speed_profiles=info['vehicle_speed_profiles'],removed_open_junction_vehicles=info['removed_open_junction_vehicles'])
                online_episodes.append(entry);online_seeds.add(choice['seed'])
                log=Path(args.output)/'live_episode_settings.jsonl'
                with log.open('a',encoding='utf-8') as stream:stream.write(json.dumps(dict(event='started',**entry))+'\n')
                print(f"Live episode {entry['index']}: seed={choice['seed']}, max vehicles={choice['max_vehicles']}, spawn={choice['min_rate']}..{choice['max_rate']} vehicles/s/node, speed factor={choice['speed_factor']:.3f}",flush=True)
                return obs,info
            observation,info=reset_episode()
            if observation.size != raw.shape[1] or (camera_layout and info.get("camera_layout")!=camera_layout):
                raise ValueError("Live scenario group layout does not match the offline data")
            for step in range(args.online_steps):
                if info.get("group_order","free") != timing["group_order"]:
                    raise ValueError("Live environment group order differs from the dataset")
                mask = np.asarray(info["action_mask"], dtype=bool)
                epsilon = max(.05, 1-step/max(1, args.online_steps*.8))
                if rng.random() < epsilon:
                    action = int(rng.choice(np.flatnonzero(mask)))
                else:
                    measured = observation if noise_rng is None or info.get("decision_kind")=="select_green" else camera_sensor_noise(observation,rng,metadata["group_count"],camera_layout) if camera_layout else np.concatenate((sensor_noise(observation[:,:5],rng,camera),observation[:,5:]),axis=1) if observation.shape[-1]==6 else sensor_noise(observation, rng, camera)
                    with torch.no_grad():
                        scores = model(torch.from_numpy(measured.reshape(1, -1))).numpy()[0]
                    action = int(np.where(mask, scores, -np.inf).argmax())
                nxt, rewards, terminated, truncated, next_info = env.step(action)
                online_episodes[-1]['removed_open_junction_vehicles']=next_info['removed_open_junction_vehicles']
                online_forced_rows += int(next_info["forced_switch"])
                replay.append(dict(observation=observation.reshape(-1).tolist(), next_observation=nxt.reshape(-1).tolist(),
                                   action=action, reward=float(next_info["reward"]), duration_s=next_info["duration_s"],
                                   terminated=terminated, forced_switch=next_info["forced_switch"], action_mask=mask.tolist(), next_action_mask=next_info["action_mask"]))
                replay[-1].update(schema=9 if late_mode else metadata.get('source_meta',{}).get('schema',5),decision_kind=info.get('decision_kind','green'),next_decision_kind=next_info.get('decision_kind','green'))
                if 'reward_trace' in next_info:replay[-1].update(reward_trace=next_info['reward_trace'],reward_discounting=next_info['reward_discounting'])
                if len(replay) > 100000:
                    replay.pop(0)
                update(0)  # Actual C++ dynamics, no hand-written surrogate.
                observation, info = nxt, next_info
                if (terminated or truncated) and step+1<args.online_steps:
                    observation,info=reset_episode()

        profile=simulation_profile(dict(remove_stopped_open_junctions=live_cfg.online_remove_stopped_open_junctions,open_junction_timeout_s=live_cfg.online_open_junction_timeout_s))
        metadata['simulation']=profile
        actual=json.loads((Path(online_episodes[-1]['directory'])/'metadata.json').read_text(encoding='utf-8-sig'))
        metadata['reward_profile']=training_reward_profile(actual);metadata['switch_penalty']=args.online_switch_penalty
        if 'source_meta' in metadata:
            source=metadata['source_meta']
            for key in training_reward_profile(source) or {}:source.pop(key,None)
            source.update(metadata['reward_profile'] or {},switch_penalty=args.online_switch_penalty,**profile,simulation=profile)
            source.update(schema=actual['schema'],observation_schema=actual['observation_schema'],controller_mode=actual['controller_mode'])

    validation_total = 0.
    validation_model=copy.deepcopy(model);validation_target=copy.deepcopy(target)
    if hasattr(validation_model,"late_selection"):
        validation_model.late_selection=validation[0].get("schema")==9;validation_target.late_selection=validation_model.late_selection
    with torch.no_grad():
        for start in range(0, len(validation), 1024):
            chunk = validation[start:start+1024]
            _, td = loss_for_batch(validation_model, validation_target, batch_tensors(chunk, "cpu",camera_layout=camera_layout,group_count=metadata["group_count"],gamma=args.gamma_per_second), args.gamma_per_second, 0)
            validation_total += float(td)*len(chunk)
    report = dict(training_rows=len(train), validation_rows=len(validation), excluded_rows=skipped,
                  cql_sampling=args.cql_sampling,cql_decision_fraction=args.cql_decision_fraction,
                  training_decision_coverage=decision_coverage(train),validation_decision_coverage=decision_coverage(validation),
                  dataset_rows=len(rows), stage1_eligible_rows=len(cql_rows),
                  stage1_excluded_forced_switch_rows=len(forced_rows),
                  stage1_forced_switch_policy="exclude_before_normalization_and_seed_split",
                  online_forced_switch_rows=online_forced_rows,
                  training_seeds=sorted({r["seed"] for r in train}), validation_seeds=sorted({r["seed"] for r in validation}),
                  online_training_seeds=sorted(online_seeds),online_episodes=online_episodes,online_simulation_config=online_simulation_config,
                  held_out_td_loss=validation_total/len(validation), online_steps=args.online_steps,
                  online_duration=args.online_duration, online_max_vehicles=args.online_max_vehicles,
                  sensor_noise=not args.no_sensor_noise, gamma_per_second=args.gamma_per_second,
                  validation_reward_matches_live=not args.online_steps or matching_reward,reward_profile=metadata.get('reward_profile'),switch_penalty=metadata['switch_penalty'],
                  controller=metadata["controller"], note="TD loss is not evidence of improved traffic flow; evaluate held-out rollouts against fixed-time control")
    path = export_policy(model, metadata, args.output, report)
    print(f"Exported {path}; inspect training_report.json and evaluate traffic metrics before adopting weights", flush=True)


if __name__ == "__main__":
    main()

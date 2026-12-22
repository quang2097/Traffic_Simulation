"""Fresh Native training: schema 9, late green selection, physical waiting costs.

No old policy imports, migrations, surrogate traffic or alternate engine. The
deployment output uses the application's current camera-v4 inference contract.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
import time
from dataclasses import asdict, dataclass, field, fields

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from native_runner import native_runner_path
from export_notebook_weights import training_reward_profile

VERSION = "native-20261210-v2"
RETURN_FORMAT = "timed_stratified_returns_with_interventions_v2"
SCHEMA = "traffic_queue_cameras_v4"
ROOT = Path(__file__).resolve().parents[1]


def setting(value, help):
    return field(default=value, metadata={"help": help})


@dataclass
class Paths:
    project_root: str = setting(str(ROOT), "Project containing build/traffic_training and scripts/. Local Native execution is required.")
    output_dir: str = setting(str(ROOT / "build/native-training-12102026/run2-hold-fix"), "New v2 run folder. Start fresh after the Hold fix; v1 checkpoints omitted forced outcomes and cannot be resumed correctly.")
    map: str = setting(str(ROOT / "Map/4_Lanes.png"), "Authored map PNG, paired with the network and signals below.")
    nodes: str = setting(str(ROOT / "Map/4_Lanes.nodes"), "Authored lane network, spawn nodes and road speed limits.")
    signals: str = setting(str(ROOT / "Map/4_Lanes.nodes.signals"), "Authored signals and camera geometry. Runtime calibration below overrides camera depth consistently.")
    groups: str = setting("0,1,0,1,2,3,2,3", "Zero-based group per signal, in ascending signal-ID order; UI labels are one greater. Not a file path.")
    dataset_dir: str = setting("", "Optional matching schema-9 dataset or Native run/report. Run reports import only completed training/demo recordings, never validation/test episodes; returns are rebuilt from raw traces.")
    resume_checkpoint: str = setting("", "Only this trainer's training_state.pt. Restores model, target, optimizer, replay and RNG; never accepts old inference weights.")


@dataclass
class Signals:
    tg_s: float = setting(5., "Full green safety countdown after accepting a switch, before yellow; seconds.")
    yellow_s: float = setting(3., "Full yellow interval; seconds. Never bypassed or removed from reward accounting.")
    tr_s: float = setting(8., "Full all-red clearance after yellow; seconds.")
    min_green_s: float = setting(5., "Minimum service after a group actually becomes green; separate from Tg.")
    max_red_s: float = setting(120., "Hard maximum-red guard in seconds; 0 disables it. Forced interventions and their full waiting costs remain in the original requested action's learning return.")
    decision_interval_s: float = setting(1., "Native decision interval in simulated seconds. Long safety intervals remain variable-duration transitions.")
    group_order: str = setting("free", "free chooses any eligible group; fixed permits only the next cyclic group. Each trained run has one order.")
    camera_range_m: float = setting(50., "Exact physical camera ROI depth in metres, embedded in exported weights; match the deployment camera crop.")
    short_limit_m: float = setting(15., "Short queue upper boundary in metres; none remains queue class 0.")
    moderate_limit_m: float = setting(35., "Moderate queue upper boundary in metres; longer stopped queues are class 3.")
    meters_per_pixel: float = setting(1., "Map scale used by Native; metres per image pixel.")


@dataclass
class Traffic:
    seed: int = setting(42, "Seed of the repeatable episode-settings generator; actual episode seeds are sampled, printed and saved.")
    episode_seconds: float = setting(600., "Simulation duration per training/demo episode, not wall-clock seconds.")
    min_vehicles: int = setting(1, "Smallest simultaneously active vehicle cap sampled at an episode reset.")
    max_vehicles: int = setting(130, "Largest simultaneously active vehicle cap; not total vehicles cleared.")
    sparse_probability: float = setting(.25, "Probability of specifically sampling a cap of 1..5 (within bounds), ensuring single-vehicle coverage; otherwise sample the full cap range.")
    min_rate: float = setting(.02, "Lower positive spawn-rate bound, vehicles/second/node. Native samples node rates independently.")
    max_rate: float = setting(.8, "Upper positive spawn-rate bound, vehicles/second/node.")
    rate_change_min_s: float = setting(150., "Minimum simulated interval before Native redraws a node's spawn rate.")
    rate_change_max_s: float = setting(300., "Maximum interval before a node's next spawn-rate redraw.")
    zero_probability: float = setting(.15, "Probability that a node's newly sampled rate is zero.")
    speed_means_m_s: tuple = setting((5.555, 6.111, 5.555, 5.555, 5.555), "Desired speed means in m/s, in Bike, Motorbike, Car, Truck, Bus order.")
    speed_stds_m_s: tuple = setting((.6, 2., .5, .5, .3), "Desired speed standard deviations in m/s, in the same five vehicle-kind order.")
    speed_factor_min: float = setting(.8, "Lower multiplier on all five speed means/stds, sampled once per episode. Equal bounds disable variation.")
    speed_factor_max: float = setting(1.2, "Upper episode speed multiplier; road limits still apply.")
    road_speed_limit_m_s: float = setting(0., "0 preserves authored road limits; a positive value overrides them in m/s.")
    open_junction_timeout_s: float = setting(3., "Stationary timeout for built-in open-junction cleanup. Cleanup is enabled and removals are reported separately from arrivals.")


@dataclass
class Learning:
    seed: int = setting(42, "Network initialization and learning/exploration RNG seed; separate from traffic episode seeds.")
    device: str = setting("cuda" if torch.cuda.is_available() else "cpu", "cpu or cuda. Native physics runs on CPU; a GPU is optional for the small network.")
    hidden_width: int = setting(128, "Shared group representation width. Camera/group weights are shared to reduce dependence on group numbering.")
    gamma_per_second: float = setting(.997, "Discount per simulated second, including Tg/yellow/Tr. Approximately 333-second horizon; never discount per action count.")
    reward_scale: float = setting(100., "Fixed positive divisor on discounted physical cost for numerical conditioning; does not change the relative waiting objectives.")
    learning_rate: float = setting(.0001, "AdamW learning rate for DDQN and conservative warm-start training.")
    batch_size: int = setting(128, "Replay transitions per gradient update.")
    replay_capacity: int = setting(50000, "Maximum decision-to-decision transitions in replay; saved in resumable checkpoints.")
    replay_warmup: int = setting(512, "Minimum collected transitions before DDQN gradient updates; bootstrap samples count toward this.")
    return_horizon_s: float = setting(60., "Minimum observed simulated-time span of a multi-step return. Includes later waiting/forced switches so one-second Holds are not judged using immediate cost alone.")
    return_max_decisions: int = setting(64, "Maximum decisions per multi-step return. Episode ends flush shorter tails; time-limit tails still bootstrap and no return crosses a reset.")
    greedy_episode_interval: int = setting(5, "Every Nth episode uses exploration zero on a fresh training seed; alternate greedy episodes use the minimum cap to expose sparse repeated-Hold consequences. 0 disables this; evaluation data never enter replay.")
    priority_alpha: float = setting(.6, "Priority exponent within camera-load/action strata. Present sparse/busy and Hold/switch/selection strata get equal coverage; 0 is uniform within each.")
    importance_beta_start: float = setting(.4, "Initial replay importance correction, annealed to 1 over epsilon_decay_decisions.")
    tau: float = setting(.005, "Soft target-network interpolation per update.")
    grad_clip: float = setting(5., "Maximum gradient norm; nonfinite loss/gradients stop training and preserve state.")
    total_decisions: int = setting(60000, "Total learned Native decisions for this run, excluding mandatory-only advancement and demonstration collection. On resume this is a total target, not an additional budget.")
    epsilon_start: float = setting(.8, "Initial probability of a random legal action during DDQN; forced-only actions require no exploration.")
    epsilon_end: float = setting(.05, "Final random-legal-action probability. Greedy validation always uses zero.")
    epsilon_decay_decisions: int = setting(40000, "Fixed decision count over which exploration decays and replay correction rises. Independent of an extended training budget.")
    demonstration_episodes: int = setting(12, "Fresh Native heuristic/exploration episodes for a useful start. Set 0 for pure online DDQN or when importing sufficient NEW data.")
    demonstration_exploration: float = setting(.2, "Random-legal-action fraction in demonstrations, alongside a queue/age actuated policy.")
    cql_epochs: int = setting(8, "Conservative offline warm-start epochs on fresh/current-contract replay; 0 disables this stage.")
    cql_alpha: float = setting(.02, "Small conservative action-value penalty during warm start only. Live DDQN uses no CQL penalty.")
    updates_per_decision: int = setting(1, "DDQN gradient updates per collected decision after replay warmup.")
    progress_every: int = setting(250, "Print/save progress after this many decisions. Full state also saves at every completed episode and validation.")


@dataclass
class Evaluation:
    validation_seeds: tuple = setting((10001, 10002, 730824140), "Fixed seeds for checkpoint selection; includes the previously problematic scenario. Never used for demonstration/DDQN traffic.")
    validation_caps: tuple = setting((1, 20, 70), "One cap per validation seed, in the same order. Includes sparse and 70-vehicle tests.")
    test_seeds: tuple = setting((20001, 20002, 20003), "Final untouched seeds, evaluated only after selecting the best validation policy.")
    test_caps: tuple = setting((1, 70, 130), "One vehicle cap per final test seed.")
    seconds: float = setting(600., "Simulated seconds per validation/test case; fixed across checkpoints.")
    every_decisions: int = setting(2000, "Validate when a completed episode crosses this decision interval. No learning or exploration during evaluation.")
    every_cql_epochs: int = setting(2, "Validate after this many CQL epochs, plus the first/final epoch. Select by measured traffic cost, not TD loss.")
    baseline_green_s: float = setting(12., "Service duration for the demand-aware cyclic baseline and heuristic maximum hold; mandatory safety timers still follow.")
    request_timeout_s: float = setting(180., "Wall-clock response timeout for a Native request. A failed STEP is never resent.")
    show_plots: bool = setting(True, "Update inline measured-performance graphs. PNG/CSV/report files are saved even when False.")


@dataclass
class Config:
    paths: Paths = field(default_factory=Paths)
    signals: Signals = field(default_factory=Signals)
    traffic: Traffic = field(default_factory=Traffic)
    learning: Learning = field(default_factory=Learning)
    evaluation: Evaluation = field(default_factory=Evaluation)


def describe_config(cfg):
    rows = [{"section": section, "variable": f.name, "value": getattr(value, f.name),
             "description": f.metadata["help"]}
            for section, value in vars(cfg).items() for f in fields(value)]
    for row in rows:
        print(f"{row['section']}.{row['variable']} = {row['value']}\n  {row['description']}")
    return rows


def feature_names(layout, groups):
    return ([f"camera_{c['signal_id']}_queue_code" for c in layout] +
            [f"camera_{c['signal_id']}_queue_age_s" for c in layout] +
            [f"group_{g+1}_{k}" for g in range(groups)
             for k in ("phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s", "time_since_green_s")])


def atomic_json(path, value):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(temporary, path)


def discounted_cost(info, gamma):
    """Integrate the actual dense physical-cost trace, including locked timers."""
    if info.get("reward_discounting") != "continuous_rate_trace_v1":
        raise ValueError("Current Native reward traces are required; rebuild traffic_training")
    duration = info["duration_s"]; elapsed = total = discounted = 0.
    log_gamma = math.log(gamma)
    for offset, dt, cost in info["reward_trace"]:
        if not all(math.isfinite(x) for x in (offset, dt, cost)) or dt < 0 or cost < 0 or not math.isclose(offset, elapsed, abs_tol=1e-5):
            raise ValueError("Reward trace has invalid values, gaps or overlaps")
        factor = 1. if dt == 0 or gamma == 1 else math.expm1(log_gamma * dt) / (log_gamma * dt)
        discounted -= gamma ** offset * cost * factor
        elapsed += dt; total += cost
    if not math.isclose(elapsed, duration, abs_tol=1e-5) or not math.isclose(total, -info["reward"], abs_tol=1e-5, rel_tol=1e-6):
        raise ValueError("Reward trace disagrees with elapsed time / physical cost")
    return discounted


def validate_transition_times(start, end, duration):
    """Keep the discount clock tied to Native's actual elapsed physics time."""
    if (any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in (start, end, duration)) or start < 0 or end < start or duration < 0 or
        not math.isclose(end-start, duration, rel_tol=1e-9, abs_tol=1e-5)):
        raise ValueError("Transition duration must equal next_time - time with finite nonnegative clocks")


class CameraGroupQNetwork(nn.Module):
    """Deep Sets cameras + shared group attention + masked dueling heads.

    Input is exactly 2*C+5*G current camera/controller values. No simulation
    timestamps, wait statistics, spawn rate, seed or vehicle counts enter it.
    """
    def __init__(self, layout, groups, signals, width=128):
        super().__init__()
        self.camera_count, self.group_count = len(layout), groups
        self.obs_dim = 2 * len(layout) + 5 * groups
        self.fixed_order = signals.group_order == "fixed"
        self.min_green = float(signals.min_green_s)
        membership = torch.zeros(len(layout), groups)
        for i, camera in enumerate(layout): membership[i, camera["group"]] = 1
        self.register_buffer("membership", membership)
        self.register_buffer("group_ids", torch.arange(groups))
        self.register_buffer("camera_counts", membership.sum(0).clamp_min(1))
        self.camera_encoder = nn.Sequential(nn.Linear(5, 32), nn.SiLU(), nn.Linear(32, 32), nn.SiLU())
        self.group_encoder = nn.Sequential(nn.Linear(44, width), nn.LayerNorm(width), nn.SiLU())
        self.query = nn.Linear(width, width, bias=False)
        self.key = nn.Linear(width, width, bias=False)
        self.value = nn.Linear(width, width, bias=False)
        self.group_head = nn.Sequential(nn.Linear(2 * width, width), nn.SiLU(), nn.Linear(width, 1))
        self.hold_head = nn.Sequential(nn.Linear(width, width), nn.SiLU(), nn.Linear(width, 1))
        self.state_value = nn.Sequential(nn.Linear(width, width), nn.SiLU(), nn.Linear(width, 1))
        self.attention_scale = float(width) ** -.5

    def compute_action_mask(self, x):
        c, g = self.camera_count, self.group_count
        codes = x[:, :c]
        state = x[:, 2*c:].reshape(-1, g, 5)
        phase, age, tr, tg = (state[:, :, i] for i in range(4))
        queued = (codes > 0).float().matmul(self.membership) > 0
        green = phase == 2
        locked = ((phase == 1) | (tr >= 0) | (tg >= 0)).any(1)
        ready = (green.sum(1) == 1) & ~locked & ((~green) | (age + 1e-6 >= self.min_green)).all(1)
        requests = ready[:, None] & (phase == 0) & queued
        marker = (tr == 0) & (phase == 0)
        selecting = (~green.any(1)) & ~(phase == 1).any(1) & (marker.sum(1) == 1) & ~(tr > 0).any(1) & ~(tg >= 0).any(1)
        if self.fixed_order:
            current = green.to(torch.int64).argmax(1)
            distances = (self.group_ids[None, :] - current[:, None] - 1) % g
            distances = torch.where(phase >= 0, distances, torch.full_like(distances, g + 1))
            next_group = distances.argmin(1)
            requests = requests & (self.group_ids[None, :] == next_group[:, None])
            selection_requests = marker
        else:
            candidates = (phase == 0) & queued
            any_queued = candidates.any(1, keepdim=True)
            selection_requests = (any_queued & candidates) | (~any_queued & marker)
        # Boolean Where has no CPU kernel in some ONNX runtimes; logical
        # selection preserves the same mask in both deployment formats.
        requests = (selecting[:, None] & selection_requests) | (~selecting[:, None] & requests)
        return torch.cat((requests, (~selecting)[:, None]), 1)

    def forward(self, x):
        c, g = self.camera_count, self.group_count
        codes = x[:, :c].long().clamp(0, 3)
        camera_age = torch.log1p(x[:, c:2*c].clamp(0, 3600)) / math.log(3601.)
        cameras = self.camera_encoder(torch.cat((F.one_hot(codes, 4).to(x.dtype), camera_age[:, :, None]), 2))
        pooled = cameras.transpose(1, 2).matmul(self.membership).transpose(1, 2) / self.camera_counts[None, :, None]
        state = x[:, 2*c:].reshape(-1, g, 5)
        phase = state[:, :, 0]
        phase_code = F.one_hot((phase.long() + 1).clamp(0, 3), 4).to(x.dtype)
        age = torch.log1p(state[:, :, 1:2].clamp(0, 3600)) / math.log(3601.)
        timers = state[:, :, 2:4]
        timer_values = torch.log1p(timers.clamp(0, 3600)) / math.log(3601.)
        timer_active = (timers >= 0).to(x.dtype)
        since_green = torch.log1p(state[:, :, 4:5].clamp(0, 3600)) / math.log(3601.)
        nonempty = ((x[:, :c] > 0).to(x.dtype).matmul(self.membership) / self.camera_counts)[:, :, None]
        counts = torch.log1p(self.camera_counts)[None, :, None].expand(x.shape[0], -1, -1) / math.log(1025.)
        tokens = self.group_encoder(torch.cat((pooled, phase_code, age, timer_values, timer_active, since_green, nonempty, counts), 2))
        active = phase >= 0
        context = self.group_context(tokens, active)
        global_state = (tokens * active[:, :, None]).sum(1) / active.sum(1, keepdim=True).clamp_min(1)
        advantages = torch.cat((self.group_head(torch.cat((tokens, context), 2)).squeeze(2), self.hold_head(global_state)), 1)
        mask = self.compute_action_mask(x)
        centre = (advantages * mask).sum(1, keepdim=True) / mask.sum(1, keepdim=True).clamp_min(1)
        q = self.state_value(global_state) + advantages - centre
        return q.masked_fill(~mask, -1e9)

    def group_context(self, tokens, active):
        attention = self.query(tokens).matmul(self.key(tokens).transpose(1, 2)) * self.attention_scale
        attention = attention.masked_fill(~active[:, None, :], -1e9).softmax(2)
        return attention.matmul(self.value(tokens))


class Replay:
    """Priority within camera-load/action strata; scarce service examples stay visible."""
    STRATA = ("sparse_hold", "sparse_switch", "sparse_select", "busy_hold", "busy_switch", "busy_select")
    def __init__(self, capacity):
        self.capacity, self.position = capacity, 0
        self.rows, self.priorities = [], np.zeros(capacity, dtype=np.float64)
        self.strata = np.zeros(capacity, dtype=np.int8)

    def add(self, row):
        if len(self.rows) < self.capacity: self.rows.append(row)
        else: self.rows[self.position] = row
        groups = len(row["action_mask"])-1
        cameras = (len(row["observation"])-5*groups)//2
        codes = np.asarray(row["observation"])[:cameras]
        sparse = np.count_nonzero(codes) <= 2 and np.max(codes, initial=0) <= 1
        kind = 2 if not row["action_mask"][-1] else 0 if row["action"] == groups else 1
        self.strata[self.position] = (0 if sparse else 3) + kind
        self.priorities[self.position] = max(1., self.priorities[:len(self.rows)].max())
        self.position = (self.position + 1) % self.capacity

    def sample(self, count, rng, alpha, beta):
        priorities = np.maximum(self.priorities[:len(self.rows)], 1e-5) ** alpha
        present = np.unique(self.strata[:len(self.rows)])
        p = np.zeros(len(self.rows)); objective = np.zeros(len(self.rows))
        for stratum in present:
            members = self.strata[:len(self.rows)] == stratum
            p[members] = priorities[members]/priorities[members].sum()/len(present)
            objective[members] = 1./(len(present)*members.sum())
        ids = rng.choice(len(self.rows), count, p=p)
        # Correct priority oversampling toward an equal-stratum regression
        # objective, rather than undoing the protection for scarce states.
        correction = (objective/p) ** beta
        weights = correction[ids]/correction.max()
        return ids, [self.rows[int(i)] for i in ids], weights.astype(np.float32)


class DecisionReturns:
    """Observed multi-step SMDP returns; interventions stay under the agent action.

    This uses real subsequent behavior and dense physical rewards, not a Hold
    penalty or a fabricated switch bonus. Native safety state is never changed.
    One builder is scoped to one episode, including a partial/failed episode.
    """
    def __init__(self, horizon_s, max_decisions, sink=None):
        if horizon_s <= 0 or max_decisions < 1: raise ValueError("Invalid return horizon")
        self.horizon_s, self.max_decisions, self.sink = horizon_s, max_decisions, sink
        self.pending = []

    def _emit(self):
        first = self.pending[0]; reward = 0.; discount = 1.; elapsed = 0.; forced = False
        for count, row in enumerate(self.pending, 1):
            reward += discount * row["reward"]
            discount *= row["discount"]; elapsed += row["duration_s"]
            forced |= bool(row.get("contains_forced_switch", False))
            if elapsed + 1e-8 >= self.horizon_s or count >= self.max_decisions or row.get("episode_done", False): break
        result = {**first, "reward": reward, "discount": discount, "duration_s": elapsed,
                  "next_observation": row["next_observation"], "next_action_mask": row["next_action_mask"],
                  "terminated": row["terminated"], "episode_done": row.get("episode_done", False),
                  "contains_forced_switch": forced, "return_decisions": count,
                  "one_step_duration_s": first["duration_s"], "return_format": RETURN_FORMAT}
        self.pending.pop(0)
        if self.sink is not None: self.sink(result)
        return result

    def push(self, row):
        if self.pending and self.pending[-1].get("source_episode") != row.get("source_episode"):
            raise ValueError("A learning return cannot cross an episode reset")
        self.pending.append(row)
        if row.get("episode_done", False): return self.finish()
        emitted = []
        while self.pending and (len(self.pending) >= self.max_decisions or
                               sum(r["duration_s"] for r in self.pending) + 1e-8 >= self.horizon_s):
            emitted.append(self._emit())
        return emitted

    def finish(self):
        emitted = []
        while self.pending: emitted.append(self._emit())
        return emitted

    def __enter__(self): return self
    def __exit__(self, *_): self.finish()


class NativeSession:
    """One process/recording collection per episode; never recopy a huge history."""
    def __init__(self, cfg, output, seed, cap, duration, speed_factor=1., rates=None):
        p, s, t = cfg.paths, cfg.signals, cfg.traffic
        binary = native_runner_path(p.project_root)
        settings = dict(map=p.map, nodes=p.nodes, signals=p.signals, output=str(output), append=False,
            groups=p.groups, duration=duration, max_vehicles=cap, meters_per_pixel=s.meters_per_pixel,
            tg=s.tg_s, yellow=s.yellow_s, tr=s.tr_s, min_green=s.min_green_s, max_red=s.max_red_s,
            max_red_enabled=s.max_red_s > 0, decision_interval=s.decision_interval_s, group_order=s.group_order,
            camera_range=s.camera_range_m, short_limit=s.short_limit_m, moderate_limit=s.moderate_limit_m,
            observation_schema="cameras-timed", late_selection=True, reward_profile="sum_max_wait_v3", switch_penalty=0,
            min_rate=t.min_rate, max_rate=t.max_rate, rate_change_min=t.rate_change_min_s, rate_change_max=t.rate_change_max_s,
            zero_probability=t.zero_probability, speed_factor=speed_factor, road_speed_limit=t.road_speed_limit_m_s,
            remove_stopped_open_junctions=True, open_junction_timeout_s=t.open_junction_timeout_s)
        if rates is not None: settings.update(min_rate=rates[0], max_rate=rates[1])
        settings.update({f"speed_mean_{i}": v for i, v in enumerate(t.speed_means_m_s)})
        settings.update({f"speed_std_{i}": v for i, v in enumerate(t.speed_stds_m_s)})
        command = [str(binary), "--interactive"]
        for key, value in settings.items(): command.extend(("--" + key.replace("_", "-"), str(value)))
        self.process = subprocess.Popen(command, cwd=p.project_root, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
        self.responses, self.errors, self.last = queue.Queue(), [], None
        self.timeout = cfg.evaluation.request_timeout_s
        def read_stdout():
            for line in self.process.stdout: self.responses.put(line)
            self.responses.put(None)
        def read_stderr():
            for line in self.process.stderr:
                self.errors.append(line); self.errors[:] = self.errors[-20:]
        self.readers = [threading.Thread(target=read_stdout, daemon=True), threading.Thread(target=read_stderr, daemon=True)]
        for reader in self.readers: reader.start()
        try:
            self.last = self.call(f"RESET {seed}")
            environment = json.loads((Path(self.last["directory"]) / "environment.json").read_text(encoding="utf-8-sig"))
            if environment.get("engine") != "Native": raise ValueError("A current Native runner is required")
        except BaseException:
            self.close(); raise

    def call(self, request):
        self.process.stdin.write(request + "\n"); self.process.stdin.flush()
        try: line = self.responses.get(timeout=self.timeout)
        except queue.Empty: raise TimeoutError(f"Native {request} timed out; STEP will not be repeated") from None
        if line is None: raise RuntimeError("Native exited: " + "".join(self.errors))
        response = json.loads(line)
        if "error" in response:
            directory = (self.last or {}).get("directory", "startup")
            raise RuntimeError(f"Native {request} failed in {directory}: {response['error']}; do not repeat STEP")
        self.last = response
        return response

    def step(self, action):
        # Python negative indices and booleans must never alias legal actions.
        if (isinstance(action, (bool, np.bool_)) or not isinstance(action, (int, np.integer)) or
            not 0 <= action < len(self.last["action_mask"]) or not self.last["action_mask"][action]):
            raise ValueError("Illegal action rejected before Native STEP")
        return self.call(f"STEP {action}")

    def close(self):
        if self.process.poll() is None:
            try: self.process.stdin.write("QUIT\n"); self.process.stdin.flush()
            except (OSError, ValueError): pass
            try: self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.kill(); self.process.wait(timeout=5)
        for reader in self.readers: reader.join(timeout=2)
        for pipe in (self.process.stdin, self.process.stdout, self.process.stderr): pipe.close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()


def is_decision(info):
    return not info["done"] and (sum(info["action_mask"]) > 1 or info["decision_kind"] == "select_green")


def grouped_state(info):
    c, g = len(info["camera_layout"]), info["group_count"]
    observation = np.asarray(info["observation"], dtype=np.float32)
    return observation[:c], observation[2*c:].reshape(g, 5)


def heuristic_action(info, service_seconds=12., cyclic=False, previous_green=0):
    legal = np.flatnonzero(info["action_mask"]); hold = info["group_count"]
    if len(legal) == 1: return int(legal[0])
    codes, state = grouped_state(info)
    queues = np.zeros(hold)
    for code, camera in zip(codes, info["camera_layout"]): queues[camera["group"]] += code
    targets = legal[legal < hold]
    green = np.flatnonzero(state[:, 0] == 2)
    if hold in legal and len(green):
        current = int(green[0]); previous_green = current
        if queues[current] > 0 and state[current, 1] < service_seconds: return hold
    if cyclic:
        return int(min(targets, key=lambda g: (int(g)-previous_green-1) % hold)) if len(targets) else hold
    urgency = queues * (1. + state[:, 4] / 30.)
    return int(max(targets, key=lambda g: urgency[g])) if len(targets) else hold


class NativeTrainer:
    def __init__(self, cfg):
        self.cfg = copy.deepcopy(cfg); self.output = Path(cfg.paths.output_dir)
        self.device = torch.device(cfg.learning.device)
        self.rng = np.random.default_rng(cfg.learning.seed)
        self.traffic_rng = np.random.default_rng(cfg.traffic.seed)
        self.replay = Replay(cfg.learning.replay_capacity)
        self.history = dict(engine="Native", version=VERSION, episodes=[], validation_rollouts=[], progress=[],
                            validation_run_id=VERSION, ddqn_loss=[], checkpoints=[])
        self.offline = dict(td_loss=[], cql_loss=[], traffic_validation=[])
        self.steps = self.updates = self.cql_epoch = self.demonstrations = 0
        self.best_score = math.inf; self.best_state = None; self.meta = None
        self.used_seeds = set(cfg.evaluation.validation_seeds) | set(cfg.evaluation.test_seeds)
        self.display_state = {}; self.stage = "prepared"; self.baseline_rows = []

    def validate_config(self):
        c = self.cfg; l, s, t, e, p = c.learning, c.signals, c.traffic, c.evaluation, c.paths
        def require(condition, message):
            if not condition: raise ValueError(message)
        for section in (l, s, t, e):
            for item in fields(section):
                value = getattr(section, item.name)
                if isinstance(value, (float, int)) and not math.isfinite(value): raise ValueError(item.name + " must be finite")
        for path in (p.map, p.nodes, p.signals): require(Path(path).is_file(), "File not found: " + path)
        native_runner_path(p.project_root)
        require(s.group_order in ("free", "fixed"), "group_order must be free or fixed")
        require(0 <= s.tg_s <= 120 and .1 <= s.yellow_s <= 30 and .1 <= s.tr_s <= 120 and 0 <= s.min_green_s <= 120, "Invalid safety timers")
        require(s.max_red_s == 0 or max(5, s.tr_s+s.min_green_s) <= s.max_red_s <= 3600, "Invalid maximum-red guard")
        require(.1 <= s.decision_interval_s <= 60 and s.meters_per_pixel > 0, "Invalid interval or map scale")
        require(0 < s.short_limit_m < s.moderate_limit_m < s.camera_range_m <= 2000, "Camera cutoffs must satisfy 0 < short < moderate < range")
        require(type(t.min_vehicles) is int and type(t.max_vehicles) is int and 1 <= t.min_vehicles <= t.max_vehicles <= 10000, "Invalid vehicle cap range")
        require(0 <= t.sparse_probability <= 1 and .1 <= t.episode_seconds <= 86400, "Invalid episode duration / sparse probability")
        require(0 <= t.min_rate <= t.max_rate <= 100 and t.max_rate > 0 and 0 <= t.zero_probability <= 1, "Invalid traffic demand")
        require(.1 <= t.rate_change_min_s <= t.rate_change_max_s <= 86400, "Invalid demand-change interval")
        require(.1 <= t.speed_factor_min <= t.speed_factor_max <= 5 and (t.road_speed_limit_m_s == 0 or .1 <= t.road_speed_limit_m_s <= 50), "Invalid speed multiplier / road limit")
        require(len(t.speed_means_m_s) == len(t.speed_stds_m_s) == 5, "Supply all five vehicle speed distributions")
        require(all(math.isfinite(v) and .05 <= v * f <= 50 for v in t.speed_means_m_s for f in (1., t.speed_factor_min, t.speed_factor_max)), "Invalid effective speed mean")
        require(all(math.isfinite(v) and 0 <= v * f <= 50 for v in t.speed_stds_m_s for f in (1., t.speed_factor_min, t.speed_factor_max)), "Invalid effective speed deviation")
        require(1 <= t.open_junction_timeout_s <= 3600, "Invalid junction timeout")
        for name in ("hidden_width", "batch_size", "replay_capacity", "replay_warmup", "epsilon_decay_decisions", "updates_per_decision", "progress_every", "return_max_decisions"):
            require(type(getattr(l, name)) is int and getattr(l, name) > 0, name + " must be a positive integer")
        for name in ("total_decisions", "demonstration_episodes", "cql_epochs", "greedy_episode_interval"):
            require(type(getattr(l, name)) is int and getattr(l, name) >= 0, name + " must be a nonnegative integer")
        require(l.replay_capacity >= l.replay_warmup and 0 < l.gamma_per_second <= 1 and l.reward_scale > 0 and l.learning_rate > 0, "Invalid replay capacity or learning scale")
        require(.1 <= l.return_horizon_s <= 86400, "return_horizon_s must be 0.1-86400 simulated seconds")
        require(0 <= l.epsilon_end <= l.epsilon_start <= 1 and 0 <= l.demonstration_exploration <= 1, "Invalid exploration probabilities")
        require(0 <= l.priority_alpha <= 1 and 0 <= l.importance_beta_start <= 1 and 0 < l.tau <= 1 and l.grad_clip > 0 and l.cql_alpha >= 0, "Invalid learning parameters")
        all_seeds = list(e.validation_seeds) + list(e.test_seeds)
        require(all(type(x) is int and 0 <= x < 2**31 for x in all_seeds + [l.seed, t.seed]), "Seeds must be integers in 0..2147483647")
        require(len(set(all_seeds)) == len(all_seeds), "Validation and final-test seeds must be disjoint and unique")
        require(len(e.validation_seeds) == len(e.validation_caps) > 0 and len(e.test_seeds) == len(e.test_caps) > 0, "Each validation/test seed needs its own vehicle cap")
        require(all(type(x) is int and 1 <= x <= 10000 for x in (*e.validation_caps, *e.test_caps)), "Invalid evaluation cap")
        require(.1 <= e.seconds <= 86400 and e.request_timeout_s > 0 and e.baseline_green_s >= s.min_green_s, "Invalid evaluation duration / baseline service")
        require(type(e.every_decisions) is int and e.every_decisions > 0 and type(e.every_cql_epochs) is int and e.every_cql_epochs > 0, "Validation intervals must be positive integers")

    def semantic_config(self):
        config = asdict(self.cfg)
        # Actual file bytes are fingerprinted separately; allow moving a run.
        config["paths"] = {"groups": self.cfg.paths.groups}
        config["learning"].pop("total_decisions"); config["learning"].pop("device"); config["learning"].pop("progress_every")
        config["evaluation"].pop("show_plots"); config["evaluation"].pop("request_timeout_s")
        return config

    def check_contract(self, info):
        if info.get("observation_schema") != SCHEMA or info.get("controller_mode") != "late_green_v1" or info.get("reward_version") != "sum_max_wait_v3":
            raise ValueError("Only the current camera-v4 / schema-9 / sum_max_wait_v3 Native contract is accepted")
        if self.meta and (info["group_count"] != self.meta["group_count"] or info["camera_layout"] != self.meta["camera_layout"]):
            raise ValueError("Native camera/group mapping changed")
        observation = np.asarray(info["observation"], dtype=np.float32)
        if not np.isfinite(observation).all() or observation.shape != (2 * len(info["camera_layout"]) + 5 * info["group_count"],):
            raise ValueError("Invalid camera-v4 observation")
        cameras = len(info["camera_layout"])
        state = observation[2*cameras:].reshape(info["group_count"], 5)
        if (not np.isin(observation[:cameras], [0, 1, 2, 3]).all() or
            (observation[cameras:2*cameras] < 0).any() or not np.isin(state[:, 0], [-1, 0, 1, 2]).all() or
            (state[:, [1, 4]] < 0).any() or (state[:, 2:4] < -1).any() or (state[:, 0] == 2).sum() > 1):
            raise ValueError("Invalid camera classes, controller phase or signed timing inputs")
        mask = np.asarray(info["action_mask"])
        if mask.shape != (info["group_count"]+1,) or not np.isin(mask, [0, 1]).all() or not mask.any():
            raise ValueError("Invalid Native action mask")
        if (info.get("decision_kind") not in ("locked", "green", "select_green") or
            (info["decision_kind"] == "select_green") != (not mask[-1])):
            raise ValueError("Native decision kind disagrees with the selection mask")
        if hasattr(self, "model"):
            with torch.no_grad(): expected = self.model.compute_action_mask(torch.from_numpy(observation[None]).to(self.device)).cpu().numpy()[0]
            if not np.array_equal(expected, info["action_mask"]): raise ValueError("Native and neural safety masks disagree")

    def prepare(self):
        self.validate_config()
        resume = self.cfg.paths.resume_checkpoint
        if self.output.exists() and any(self.output.iterdir()) and not resume:
            raise ValueError("Output folder is not empty. Choose a new folder or resume its NEW training_state.pt")
        self.output.mkdir(parents=True, exist_ok=True)
        torch.manual_seed(self.cfg.learning.seed)
        if torch.cuda.is_available(): torch.cuda.manual_seed_all(self.cfg.learning.seed)
        torch.set_num_threads(1)
        torch.backends.cudnn.benchmark = False
        self.input_hashes = {name: hashlib.sha256(Path(getattr(self.cfg.paths, name)).read_bytes()).hexdigest() for name in ("map", "nodes", "signals")}
        binary = native_runner_path(self.cfg.paths.project_root)
        self.input_hashes["native_runner"] = hashlib.sha256(binary.read_bytes()).hexdigest()
        with NativeSession(self.cfg, self.output / "preflight" / str(time.time_ns()), 7, 1, 1.) as env:
            info = env.last; self.check_contract(info)
            self.meta = json.loads((Path(info["directory"])/"metadata.json").read_text(encoding="utf-8-sig"))
            while not info["done"]: info = env.step(int(np.flatnonzero(info["action_mask"])[0]))
        if self.meta.get("schema") != 9: raise ValueError("Rebuild Native: schema 9 recordings are required")
        training_reward_profile(self.meta)
        layout, groups = self.meta["camera_layout"], self.meta["group_count"]
        if not 2 <= groups <= 64: raise ValueError("This deployment contract requires 2-64 groups")
        if any(not any(camera["group"] == g for camera in layout) for g in range(groups)):
            raise ValueError("Every group must have a camera in this new trainer")
        self.model = self.make_model(layout, groups).to(self.device)
        self.target = copy.deepcopy(self.model).eval()
        self.optimizer = torch.optim.AdamW(self.model.parameters(), lr=self.cfg.learning.learning_rate, weight_decay=1e-5)
        self.check_contract(info)
        if resume: self.load_checkpoint(resume)
        atomic_json(self.output/"configuration.json", dict(version=VERSION, config=asdict(self.cfg), input_sha256=self.input_hashes))
        self.save_checkpoint(); self.report()
        print(f"Native ready: {groups} groups, {len(layout)} cameras, {self.model.obs_dim} inputs; device={self.device}", flush=True)
        print("Native runner:", binary, flush=True)
        print("Training inputs: camera classes/ages + controller phases/timers/time-since-green. Physical waits are reward/diagnostics only.")
        return self

    def episode_settings(self):
        t = self.cfg.traffic
        low = self.traffic_rng.random() < t.sparse_probability
        high = min(t.max_vehicles, max(t.min_vehicles, 5)) if low else t.max_vehicles
        cap = int(self.traffic_rng.integers(t.min_vehicles, high+1))
        seed = int(self.traffic_rng.integers(0, 2**31))
        while seed in self.used_seeds: seed = int(self.traffic_rng.integers(0, 2**31))
        self.used_seeds.add(seed)
        return seed, cap, float(self.traffic_rng.uniform(t.speed_factor_min, t.speed_factor_max))

    def make_model(self, layout, groups):
        return CameraGroupQNetwork(layout, groups, self.cfg.signals, self.cfg.learning.hidden_width)

    def decision_mask(self, info):
        """Behavior/replay eligibility; Native safety remains checked separately."""
        return np.asarray(info["action_mask"], dtype=bool)

    def choose(self, info, epsilon=0., policy="model", previous_green=0):
        mask = self.decision_mask(info)
        legal = np.flatnonzero(mask)
        if len(legal) == 1: return int(legal[0]), False
        if epsilon and self.rng.random() < epsilon: return int(self.rng.choice(legal)), True
        if policy != "model":
            return heuristic_action({**info, "action_mask": mask}, self.cfg.evaluation.baseline_green_s, policy == "cyclic", previous_green), False
        with torch.inference_mode():
            scores = self.model(torch.as_tensor([info["observation"]], dtype=torch.float32, device=self.device))[0].cpu().numpy()
        return int(np.where(mask, scores, -np.inf).argmax()), False

    def update(self, alpha=0.):
        l = self.cfg.learning
        beta = l.importance_beta_start + (1-l.importance_beta_start) * min(1., self.steps/l.epsilon_decay_decisions)
        ids, rows, weights = self.replay.sample(l.batch_size, self.rng, 0. if alpha else l.priority_alpha, 1. if alpha else beta)
        tensor = lambda name, dtype=torch.float32: torch.as_tensor(np.asarray([r[name] for r in rows]), dtype=dtype, device=self.device)
        obs, nxt = tensor("observation"), tensor("next_observation")
        action, mask, next_mask = tensor("action", torch.int64), tensor("action_mask", torch.bool), tensor("next_action_mask", torch.bool)
        with torch.no_grad():
            chosen = self.model(nxt).masked_fill(~next_mask, -1e9).argmax(1, keepdim=True)
            continuation = self.target(nxt).gather(1, chosen).squeeze(1)
            target = tensor("reward") / l.reward_scale + tensor("discount") * (1-tensor("terminated")) * continuation
        q = self.model(obs); actual = q.gather(1, action[:, None]).squeeze(1)
        td = actual - target
        td_loss = (F.smooth_l1_loss(actual, target, reduction="none") * torch.as_tensor(weights, device=self.device)).mean()
        conservative = (torch.logsumexp(q.masked_fill(~mask, -1e9), 1) - actual).mean()
        loss = td_loss + alpha * conservative
        if not torch.isfinite(loss): raise ValueError("Nonfinite learning loss")
        self.optimizer.zero_grad(set_to_none=True); loss.backward()
        nn.utils.clip_grad_norm_(self.model.parameters(), l.grad_clip, error_if_nonfinite=True)
        self.optimizer.step()
        with torch.no_grad():
            for target_parameter, parameter in zip(self.target.parameters(), self.model.parameters()): target_parameter.lerp_(parameter, l.tau)
        errors = td.detach().abs().cpu().numpy() + 1e-5
        for index, error in zip(ids, errors): self.replay.priorities[index] = float(error)
        self.updates += 1
        return float(td_loss.detach()), float(conservative.detach())

    def rollout(self, seed, cap, duration, policy="model", collect=False, epsilon=0., speed_factor=1., stage="validation"):
        g = self.meta["group_count"]; reward_sum = 0.; decisions = choices = holds = forced = raw_steps = 0
        explored_count = updates = greedy_choices = greedy_holds = 0; loss_sum = 0.; previous_green = 0
        queued, served = set(), set(); last_time = -1.; stagnant = 0
        # Native already names the inner run with its seed. Avoid duplicating
        # long stage/seed names: Windows recorder paths have a finite limit.
        directory = self.output / "r" / f"{time.time_ns():x}"
        with NativeSession(self.cfg, directory, seed, cap, duration, speed_factor) as env, DecisionReturns(
                self.cfg.learning.return_horizon_s, self.cfg.learning.return_max_decisions,
                self.replay.add if collect else None) as returns:
            info = env.last; self.check_contract(info)
            def advance(action):
                nonlocal reward_sum, forced, raw_steps, previous_green, last_time, stagnant
                result = env.step(action); self.check_contract(result)
                validate_transition_times(info["time"], result["time"], result["duration_s"])
                reward_sum += result["reward"]; forced += int(result["forced_switch"]); raw_steps += 1
                stagnant = stagnant + 1 if result["time"] <= last_time + 1e-9 else 0
                last_time = result["time"]
                if stagnant > 100: raise RuntimeError("Native stopped advancing simulation time")
                codes, state = grouped_state(result)
                for code, camera in zip(codes, result["camera_layout"]):
                    if code > 0: queued.add(camera["group"])
                for green in np.flatnonzero(state[:, 0] == 2): served.add(int(green)); previous_green = int(green)
                return result
            while not info["done"]:
                if not is_decision(info):
                    info = advance(int(np.flatnonzero(info["action_mask"])[0])); continue
                initial = info
                action, explored = self.choose(info, epsilon, policy, previous_green)
                choice = bool(info["action_mask"][-1] and any(info["action_mask"][:-1]))
                choices += int(choice); holds += int(choice and action == g); explored_count += int(explored)
                greedy_choices += int(choice and not explored)
                greedy_holds += int(choice and not explored and action == g)
                info = advance(action)
                reward = discounted_cost(info, self.cfg.learning.gamma_per_second)
                elapsed = info["duration_s"]; intervened = info["forced_switch"]
                # Merge required-only advancement into the preceding decision.
                # Keep every second of physical waiting/discounting in its return.
                while not info["done"] and not is_decision(info):
                    info = advance(int(np.flatnonzero(info["action_mask"])[0]))
                    reward += self.cfg.learning.gamma_per_second ** elapsed * discounted_cost(info, self.cfg.learning.gamma_per_second)
                    elapsed += info["duration_s"]; intervened |= info["forced_switch"]
                decisions += 1
                if collect:
                    returns.push(dict(observation=np.asarray(initial["observation"], np.float32), action=action,
                        action_mask=self.decision_mask(initial), reward=reward, duration_s=elapsed,
                        discount=self.cfg.learning.gamma_per_second ** elapsed, terminated=bool(info["terminated"]),
                        next_observation=np.asarray(info["observation"], np.float32), next_action_mask=self.decision_mask(info),
                        episode_done=bool(info["done"]), contains_forced_switch=bool(intervened),
                        decision_kind=initial["decision_kind"], source_episode=info["directory"]))
                if stage == "ddqn":
                    self.steps += 1
                    if len(self.replay.rows) >= self.cfg.learning.replay_warmup:
                        for _ in range(self.cfg.learning.updates_per_decision):
                            loss, _ = self.update(); loss_sum += loss; updates += 1
                            self.history["ddqn_loss"].append(loss)
                    if self.steps % self.cfg.learning.progress_every == 0:
                        print(f"DDQN {self.steps:,}/{self.cfg.learning.total_decisions:,} | updates={self.updates:,} | mean stop={info['mean_stopped_s']:.2f}s | max={info['max_stopped_s']:.2f}s | epsilon={epsilon:.1%}", flush=True)
                        self.save_checkpoint(); self.report()
                    if self.steps >= self.cfg.learning.total_decisions: break
            result = dict(engine="Native", seed=seed, max_vehicles=cap, speed_factor=speed_factor, rollout_kind=stage,
                simulation_seconds=info["time"], simulated_seconds=info["time"], completed=bool(info["done"]),
                steps=decisions, raw_environment_steps=raw_steps, return_sum=reward_sum,
                reward_cost_per_s=-reward_sum/max(info["time"], 1e-6), mean_stopped_s=info["mean_stopped_s"],
                max_stopped_s=info["max_stopped_s"], current_max_stop_s=info["current_max_stop_s"], current_mean_stop_s=info["current_mean_stop_s"],
                arrivals=info["arrivals"], camera_stopped_vehicle_seconds=info["observed_delay_s"],
                removed_open_junction_vehicles=info["removed_open_junction_vehicles"], physical_collisions=info["physical_collisions"],
                forced_switches=forced, choice_steps=choices, voluntary_holds=holds,
                greedy_choice_steps=greedy_choices, greedy_voluntary_holds=greedy_holds,
                voluntary_hold_fraction=holds/choices if choices else None, exploration_steps=explored_count,
                updates=updates, loss_total=loss_sum, requested_spawns=info["requested_spawns"], inserted_spawns=info["inserted_spawns"],
                active_vehicles=info["active_vehicles"], queued_but_unserved_groups=[x+1 for x in sorted(queued-served)], directory=info["directory"])
        if result["physical_collisions"]: raise RuntimeError("Native rollout recorded a physical collision; inspect " + result["directory"])
        return result

    def evaluate(self, stage="ddqn", epoch=None, policy="model", final_test=False):
        e = self.cfg.evaluation
        seeds, caps = (e.test_seeds, e.test_caps) if final_test else (e.validation_seeds, e.validation_caps)
        was_training = self.model.training; self.model.eval()
        try:
            rows = [self.rollout(seed, cap, e.seconds, policy=policy, stage=("test" if final_test else "validation") + "-" + policy) for seed, cap in zip(seeds, caps)]
        finally:
            self.model.train(was_training)
        result = dict(engine="Native", stage=stage, policy=policy, step=self.steps, exploration=0., seeds=list(seeds), episodes=rows,
            mean_reward_cost_per_s=float(np.mean([r["reward_cost_per_s"] for r in rows])),
            mean_stopped_s=float(np.mean([r["mean_stopped_s"] for r in rows])), worst_max_stopped_s=max(r["max_stopped_s"] for r in rows),
            total_arrivals=sum(r["arrivals"] for r in rows), total_removals=sum(r["removed_open_junction_vehicles"] for r in rows))
        if epoch is not None: result["epoch"] = epoch
        if policy == "model" and not final_test:
            reference = next((r for r in self.baseline_rows if r["policy"] == "cyclic"), None)
            if reference is None: raise ValueError("Run baselines() before checkpoint selection")
            baseline = {(r["seed"], r["max_vehicles"]): r for r in reference["episodes"]}
            for row in rows:
                cost = baseline[(row["seed"], row["max_vehicles"])]["reward_cost_per_s"]
                row["cost_relative_to_cyclic"] = (row["reward_cost_per_s"] + .01) / (cost + .01)
            # Equal weight per traffic case: a busy junction must not drown out
            # the sparse/single-vehicle validation case purely through volume.
            result["selection_score"] = float(np.mean([r["cost_relative_to_cyclic"] for r in rows]))
            result["selection_metric"] = "mean_per_case_physical_cost_relative_to_cyclic"
            result["is_best"] = result["selection_score"] < self.best_score
            if result["is_best"]:
                self.best_score = result["selection_score"]
                self.best_state = {k: v.detach().cpu().clone() for k, v in self.model.state_dict().items()}
                self.history["best_validation_step"] = self.steps
                self.history["best_validation_stage"] = stage
                self.history["best_validation_epoch"] = epoch
                self.history["best_validation_score"] = self.best_score
                try:
                    exported = export_policy(self.model, self.meta, self.cfg, self.output/"best_policy")
                    result["checkpoint"] = exported["torchscript"]
                    atomic_json(self.output/"best_policy/selection.json", dict(version=VERSION, step=self.steps,
                        epoch=epoch, stage=stage, selection_score=self.best_score,
                        validation_cost_per_s=result["mean_reward_cost_per_s"]))
                except Exception as error:
                    result["checkpoint_error"] = str(error)
                    print("Best-policy inference export failed; full training state will still be saved:", error, flush=True)
            (self.offline["traffic_validation"] if stage == "cql" else self.history["validation_rollouts"]).append(result)
            self.save_checkpoint(); self.report()
        print(f"{stage} {policy}: mean stop {result['mean_stopped_s']:.2f}s | worst max {result['worst_max_stopped_s']:.2f}s | arrivals {result['total_arrivals']} | cost/s {result['mean_reward_cost_per_s']:.3f}", flush=True)
        return result

    def baselines(self):
        for policy in ("cyclic", "actuated"):
            if not any(row["policy"] == policy for row in self.baseline_rows):
                self.baseline_rows.append(self.evaluate("baseline", policy=policy))
                self.report(); self.save_checkpoint()
        return self.baseline_rows

    def import_dataset(self):
        """Reconstruct current returns from complete Native recordings, not cached replay."""
        root = Path(self.cfg.paths.dataset_dir)
        manifest = root if root.is_file() else root/"training_report.json"
        if manifest.is_file():
            report = json.loads(manifest.read_text(encoding="utf-8"))
            if report.get("engine") != "Native" or not isinstance(report.get("live"), dict):
                raise ValueError("Dataset manifest must be a Native training report")
            live = report["live"]
            recordings = [row for role in ("demonstrations", "episodes") for row in live.get(role, []) if row.get("completed")]
            sessions = sorted({Path(row["directory"])/"metadata.json" for row in recordings})
        else:
            sessions = sorted(root.glob("*/metadata.json"))
            if (root/"metadata.json").is_file(): sessions = [root/"metadata.json"]
        if not sessions: raise ValueError("Dataset needs per-session metadata.json and transitions.jsonl")
        # Import is one transaction. A later bad session must not leave earlier
        # rows/seeds in the learner, or retrying bootstrap silently duplicates them.
        # Rows are immutable here; copy the containers, not every observation.
        replay = copy.copy(self.replay)
        replay.rows = self.replay.rows.copy()
        replay.priorities = self.replay.priorities.copy()
        replay.strata = self.replay.strata.copy()
        used_seeds = self.used_seeds.copy()
        keys = ("schema", "observation_schema", "controller_mode", "group_count", "camera_layout", "feature_names",
                "Tg_s", "yellow_s", "Tr_s", "min_green_s", "max_red_s", "max_red_enabled", "decision_interval_s",
                "camera_range_m", "short_limit_m", "moderate_limit_m", "switch_penalty", "group_order", "reward_version",
                "reward_discounting", "max_wait_scale_s", "delay_population", "green_history_rule")
        added = 0
        for path in sessions:
            meta = json.loads(path.read_text(encoding="utf-8-sig"))
            if any(meta.get(k) != self.meta.get(k) for k in keys):
                raise ValueError("Dataset differs from this fresh schema-9 training contract: " + str(path))
            if training_reward_profile(meta) != training_reward_profile(self.meta):
                raise ValueError("Dataset physical reward profile differs from this Native run: " + str(path))
            if (meta.get("remove_stopped_open_junctions") is not True or
                meta.get("open_junction_timeout_s") != self.cfg.traffic.open_junction_timeout_s):
                raise ValueError("Dataset cleanup differs from this Native run: " + str(path))
            if meta["seed"] in set(self.cfg.evaluation.validation_seeds) | set(self.cfg.evaluation.test_seeds):
                raise ValueError("Dataset overlaps reserved validation/test seeds")
            environment = json.loads((path.parent/"environment.json").read_text(encoding="utf-8-sig"))
            if environment.get("engine") != "Native": raise ValueError("Only Native-generated data is accepted")
            if environment.get("meters_per_pixel") != self.cfg.signals.meters_per_pixel:
                raise ValueError("Dataset map scale differs from this Native run")
            used_seeds.add(meta["seed"])
            rows = [json.loads(line) for line in (path.parent/"transitions.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
            if not rows or not rows[-1]["done"]: raise ValueError("Incomplete dataset episode: " + str(path.parent))
            returns = DecisionReturns(self.cfg.learning.return_horizon_s, self.cfg.learning.return_max_decisions, replay.add)
            pending = None; previous = None
            for row in rows:
                if (row.get("schema") != 9 or row.get("controller_mode") != "late_green_v1" or
                    row.get("reward_version") != "sum_max_wait_v3" or row.get("session_id") != meta.get("session_id") or
                    row.get("seed") != meta.get("seed")):
                    raise ValueError("Transition contract/session differs from its current Native metadata")
                if any(type(row.get(k)) is not bool for k in ("terminated", "truncated", "done", "forced_switch")):
                    raise ValueError("Transition boundary/intervention flags must be booleans")
                if row["done"] != (row["terminated"] or row["truncated"]): raise ValueError("Inconsistent episode boundary flags")
                if previous and previous["done"]: raise ValueError("Dataset has rows after an episode boundary")
                validate_transition_times(row["time"], row["next_time"], row["duration_s"])
                if previous is None and not math.isclose(row["time"], 0., abs_tol=1e-5):
                    raise ValueError("Dataset episode must start at time zero")
                current = dict(row, observation_schema=SCHEMA, controller_mode="late_green_v1", reward_version="sum_max_wait_v3")
                self.check_contract({**current, "camera_layout": meta["camera_layout"]})
                self.check_contract({**current, "observation": row["next_observation"], "action_mask": row["next_action_mask"],
                                     "decision_kind": row["next_decision_kind"], "camera_layout": meta["camera_layout"]})
                if previous and (not math.isclose(previous["next_time"], row["time"], abs_tol=1e-5) or previous["next_observation"] != row["observation"]):
                    raise ValueError("Dataset episode has a time/observation discontinuity")
                action = row["action"]
                if type(action) is not int or not 0 <= action <= meta["group_count"] or not row["action_mask"][action]:
                    raise ValueError("Dataset contains an illegal action")
                # Validate startup/required-only traces too, even when they do
                # not receive a replay action label.
                reward = discounted_cost(row, self.cfg.learning.gamma_per_second)
                if row["done"] and abs(row["duration_s"]) <= 1e-10:
                    # Native manual-close boundary marker has no actual action
                    # consequence; keep the preceding valid transition only.
                    if pending: pending["episode_done"] = True; pending["terminated"] = row["terminated"]
                    previous = row; continue
                decision = is_decision({**row, "done": False})
                if decision:
                    if pending: added += len(returns.push(pending))
                    pending = dict(observation=np.asarray(row["observation"], np.float32), action=row["action"],
                        action_mask=np.asarray(row["action_mask"], bool), reward=0., duration_s=0., discount=1., terminated=False,
                        contains_forced_switch=False, decision_kind=row["decision_kind"], source_episode=str(path.parent))
                if pending:
                    pending["reward"] += pending["discount"] * reward
                    pending["duration_s"] += row["duration_s"]
                    pending["discount"] = self.cfg.learning.gamma_per_second ** pending["duration_s"]
                    pending.update(next_observation=np.asarray(row["next_observation"], np.float32), next_action_mask=np.asarray(row["next_action_mask"], bool), terminated=bool(row["terminated"]), episode_done=bool(row["done"]))
                    pending["contains_forced_switch"] |= row["forced_switch"]
                previous = row
            if pending: added += len(returns.push(pending))
            added += len(returns.finish())
        self.replay = replay; self.used_seeds = used_seeds
        print(f"Imported {added:,} current-contract decision transitions from {len(sessions)} complete Native sessions.")

    def bootstrap(self):
        if self.stage not in ("prepared", "bootstrap"): return
        self.stage = "bootstrap"
        if self.cfg.paths.dataset_dir and not getattr(self, "dataset_imported", False):
            self.import_dataset(); self.dataset_imported = True; self.save_checkpoint()
        while self.demonstrations < self.cfg.learning.demonstration_episodes:
            seed, cap, speed = self.episode_settings()
            print(f"Demonstration {self.demonstrations+1}: seed={seed}, cap={cap}, speed factor={speed:.3f}", flush=True)
            result = self.rollout(seed, cap, self.cfg.traffic.episode_seconds, policy="actuated", collect=True,
                epsilon=self.cfg.learning.demonstration_exploration, speed_factor=speed, stage="demonstration")
            self.history.setdefault("demonstrations", []).append(result)
            self.demonstrations += 1; self.save_checkpoint(); self.report()
        self.stage = "cql"; self.save_checkpoint()

    def pretrain(self):
        if self.stage != "cql": return
        l = self.cfg.learning
        if l.cql_epochs and not self.replay.rows: raise ValueError("CQL needs demonstrations or NEW schema-9 data; collect some or set cql_epochs=0")
        if self.best_state is None and l.cql_epochs: self.evaluate("cql", epoch=0)
        while self.cql_epoch < l.cql_epochs:
            losses = [self.update(l.cql_alpha) for _ in range(max(1, math.ceil(len(self.replay.rows)/l.batch_size)))]
            self.cql_epoch += 1
            self.offline["td_loss"].append(float(np.mean([x[0] for x in losses])))
            self.offline["cql_loss"].append(float(np.mean([x[1] for x in losses])))
            if self.cql_epoch == 1 or self.cql_epoch % self.cfg.evaluation.every_cql_epochs == 0 or self.cql_epoch == l.cql_epochs:
                self.evaluate("cql", epoch=self.cql_epoch)
            self.save_checkpoint()
        if self.best_state is not None: self.model.load_state_dict(self.best_state)
        self.target.load_state_dict(self.model.state_dict())
        self.optimizer = torch.optim.AdamW(self.model.parameters(), lr=l.learning_rate, weight_decay=1e-5)
        self.stage = "ddqn"; self.save_checkpoint()

    def train(self):
        if self.stage not in ("ddqn", "trained"): raise ValueError("Run bootstrap() and pretrain() first")
        self.stage = "ddqn"; l, e = self.cfg.learning, self.cfg.evaluation
        if not self.history["validation_rollouts"]: self.evaluate("ddqn")
        last_validation = self.history["validation_rollouts"][-1]["step"]
        try:
            while self.steps < l.total_decisions:
                seed, cap, speed = self.episode_settings(); start = self.steps
                epsilon = l.epsilon_start + (l.epsilon_end-l.epsilon_start)*min(1., self.steps/l.epsilon_decay_decisions)
                greedy_episode = bool(l.greedy_episode_interval and (len(self.history["episodes"])+1) % l.greedy_episode_interval == 0)
                if greedy_episode:
                    epsilon = 0.
                    if ((len(self.history["episodes"])+1)//l.greedy_episode_interval) % 2:
                        cap = self.cfg.traffic.min_vehicles
                print(f"Episode {len(self.history['episodes'])+1}: seed={seed}, cap={cap}, epsilon={epsilon:.1%}, speed factor={speed:.3f}", flush=True)
                result = self.rollout(seed, cap, self.cfg.traffic.episode_seconds, collect=True, epsilon=epsilon, speed_factor=speed, stage="ddqn")
                result.update(index=len(self.history["episodes"])+1, training_step_start=start, training_step_end=self.steps,
                              epsilon_start=epsilon, epsilon_end=epsilon, greedy_training_episode=greedy_episode)
                self.history["episodes"].append(result)
                print(f"  mean stop={result['mean_stopped_s']:.2f}s, max={result['max_stopped_s']:.2f}s, arrivals={result['arrivals']}, forced={result['forced_switches']}", flush=True)
                if self.steps == start: raise ValueError("Episode has no controllable decisions; increase duration/demand or check cameras and signal groups")
                self.save_checkpoint(); self.report()
                if self.steps-last_validation >= e.every_decisions or self.steps >= l.total_decisions:
                    self.evaluate("ddqn"); last_validation = self.steps
        except BaseException:
            try:
                self.save_checkpoint()
                print("Interrupted: full learning state saved to", self.output/"training_state.pt", "; in-flight physics will restart on resume.", flush=True)
                self.report()
            except Exception as save_error:
                print("Could not finish saving the interruption:", save_error,
                      "; keep the notebook kernel and trainer alive. The previous atomic checkpoint remains available.", flush=True)
            raise
        self.stage = "trained"; self.save_checkpoint(); self.report()
        return self.history

    def save_checkpoint(self):
        if not hasattr(self, "model"): return
        state = dict(version=VERSION, return_format=RETURN_FORMAT, semantic_config=self.semantic_config(), input_sha256=self.input_hashes,
            model=self.model.state_dict(), target=self.target.state_dict(), optimizer=self.optimizer.state_dict(),
            replay=self.replay, rng=self.rng.bit_generator.state, traffic_rng=self.traffic_rng.bit_generator.state,
            torch_rng=torch.get_rng_state(), cuda_rng=torch.cuda.get_rng_state_all() if torch.cuda.is_available() else None,
            steps=self.steps, updates=self.updates, cql_epoch=self.cql_epoch, demonstrations=self.demonstrations,
            stage=self.stage, best_score=self.best_score, best_state=self.best_state, meta=self.meta,
            history=self.history, offline=self.offline, used_seeds=self.used_seeds,
            baselines=self.baseline_rows, dataset_imported=getattr(self, "dataset_imported", False))
        destination = self.output/"training_state.pt"; temporary = destination.with_suffix(".pt.tmp")
        torch.save(state, temporary); os.replace(temporary, destination)

    def load_checkpoint(self, path):
        # Only resume checkpoints produced by this trainer, supplied by the user.
        state = torch.load(path, map_location=self.device, weights_only=False)
        if not isinstance(state, dict) or state.get("version") != VERSION or state.get("return_format") != RETURN_FORMAT:
            raise ValueError("Resume requires a v2 training_state.pt; older weights are not accepted. v1 replay omitted forced-switch outcomes: restart learning in a new output folder, or reuse its raw Native recordings through dataset_dir.")
        if state["semantic_config"] != self.semantic_config() or state["input_sha256"] != self.input_hashes:
            raise ValueError("Resume traffic/camera/learning contract or authored input files changed. Start a new run instead")
        self.model.load_state_dict(state["model"], strict=True); self.target.load_state_dict(state["target"], strict=True)
        self.optimizer.load_state_dict(state["optimizer"]); self.replay = state["replay"]
        self.rng.bit_generator.state = state["rng"]; self.traffic_rng.bit_generator.state = state["traffic_rng"]
        torch.set_rng_state(state["torch_rng"].cpu())
        if state["cuda_rng"] is not None and torch.cuda.is_available(): torch.cuda.set_rng_state_all([x.cpu() for x in state["cuda_rng"]])
        for name in ("steps", "updates", "cql_epoch", "demonstrations", "stage", "best_score", "best_state", "meta", "history", "offline", "used_seeds", "dataset_imported"):
            setattr(self, name, state[name])
        self.baseline_rows = state["baselines"]
        print(f"Restored {self.steps:,} decisions and {self.updates:,} updates, optimizer/replay/RNG included. Next episode receives a fresh reset.")

    def report(self):
        from training_performance import save_training_performance
        self.history.update(steps=self.steps, updates=self.updates, stage=self.stage)
        replay_audit = dict(return_format=RETURN_FORMAT, rows=len(self.replay.rows),
            returns_containing_forced_switch=sum(bool(r.get("contains_forced_switch")) for r in self.replay.rows),
            multi_step_returns=sum(r.get("return_decisions", 1) > 1 for r in self.replay.rows),
            mean_return_seconds=float(np.mean([r["duration_s"] for r in self.replay.rows])) if self.replay.rows else None,
            configured_return_seconds=self.cfg.learning.return_horizon_s)
        replay_audit["strata"] = {name: int(np.count_nonzero(self.replay.strata[:len(self.replay.rows)] == i))
                                  for i, name in enumerate(Replay.STRATA)}
        report = dict(version=VERSION, engine="Native", config=asdict(self.cfg), input_sha256=getattr(self, "input_hashes", {}),
            live=self.history, offline=dict(history=self.offline), baselines=self.baseline_rows,
            replay_audit=replay_audit,
            selection="lowest mean per-case undiscounted physical cost rate relative to the fixed cyclic baseline; equal weight per traffic case",
            resume="Full learning state; in-flight Native physics resets rather than replaying a failed STEP")
        atomic_json(self.output/"training_report.json", report)
        save_training_performance(self.history, self.offline, self.output, show=self.cfg.evaluation.show_plots, display_state=self.display_state)
        records = [("CQL epochs", self.offline["traffic_validation"], "epoch"),
                   ("DDQN decisions", self.history["validation_rollouts"], "step")]
        if any(rows for _, rows, _ in records):
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_agg import FigureCanvasAgg
            figure = Figure(figsize=(11, 4), layout="constrained"); FigureCanvasAgg(figure)
            for axis, (label, rows, key) in zip(figure.subplots(1, 2), records):
                axis.plot([r[key] for r in rows], [r["selection_score"] for r in rows], marker="o", label="Policy / cyclic cost")
                axis.axhline(1, color="gray", linestyle="--", label="Cyclic reference")
                axis.set(title=label, xlabel=label, ylabel="Equal-case relative cost (lower is better)")
                axis.grid(alpha=.2); axis.legend(fontsize=8)
            path = self.output/"validation_selection_performance.png"; figure.savefig(path, dpi=140)
            if self.cfg.evaluation.show_plots:
                try:
                    from IPython import get_ipython
                    from IPython.display import Image, display
                    if get_ipython() is not None:
                        picture = Image(data=path.read_bytes(), format="png")
                        if path.name in self.display_state: self.display_state[path.name].update(picture)
                        else: self.display_state[path.name] = display(picture, display_id=True)
                except ImportError: pass

    def finish(self):
        if self.stage != "trained" or self.best_state is None: raise ValueError("Complete training and validation before final testing/export")
        current = {k: v.detach().cpu().clone() for k, v in self.model.state_dict().items()}
        try:
            self.model.load_state_dict(self.best_state)
            policy_test = self.evaluate("final_test", final_test=True)
            baseline_test = self.evaluate("final_test", policy="cyclic", final_test=True)
            baseline_cost = baseline_test["mean_reward_cost_per_s"]
            improvement = 1-policy_test["mean_reward_cost_per_s"]/baseline_cost if baseline_cost > 1e-9 else None
            self.history["final_test"] = dict(policy=policy_test, cyclic_baseline=baseline_test, cost_improvement_fraction=improvement)
            self.history["exported_live_step"] = self.history.get("best_validation_step")
            self.history["exported_checkpoint_selection"] = "greedy_native_traffic_cost"
            exported = export_policy(self.model, self.meta, self.cfg, self.output/"export")
            self.history["export"] = exported
            self.report()
            print("Final held-out cost improvement over cyclic baseline:",
                  f"{improvement:.1%}" if improvement is not None else "not defined: baseline had zero measurable waiting cost")
            print("Load in RL controller (Model family Auto):", exported["torchscript"])
            return exported
        finally:
            self.model.load_state_dict(current); self.save_checkpoint()


def export_policy(model, meta, cfg, output):
    """Current deployment contract only, verified against TorchScript and ONNX."""
    import onnx
    import onnxruntime as ort
    if not isinstance(model, CameraGroupQNetwork): raise ValueError("Only the new Native camera/group architecture can be exported here")
    if (model.group_count != meta.get("group_count") or model.camera_count != len(meta.get("camera_layout", [])) or
        model.min_green != cfg.signals.min_green_s or model.fixed_order != (cfg.signals.group_order == "fixed")):
        raise ValueError("Export model and current camera/controller contract differ")
    from camera_observations import validate_camera_layout
    layout = validate_camera_layout(meta["camera_layout"], model.group_count)
    membership = torch.zeros(model.camera_count, model.group_count)
    for i, camera in enumerate(layout): membership[i, camera["group"]] = 1
    if not torch.equal(model.membership.detach().cpu(), membership):
        raise ValueError("Export camera bindings differ from the model's trained camera/group mapping")
    output = Path(output); output.mkdir(parents=True, exist_ok=True)
    model = copy.deepcopy(model).cpu().eval(); s = cfg.signals
    g, c = model.group_count, model.camera_count
    if meta.get("reward_version") != "sum_max_wait_v3" or meta.get("green_history_rule") != "since_last_green_start":
        raise ValueError("Export requires the actual current Native reward metadata")
    reward = training_reward_profile(meta)
    contract = dict(schema=1, algorithm="DuelingDQN", architecture=VERSION, observation_schema=SCHEMA,
        group_count=g, camera_count=c, camera_layout=meta["camera_layout"], observation_size=2*c+5*g,
        feature_names=feature_names(meta["camera_layout"], g), layout="joint", action_mode="joint_hold_scores",
        observation_input="observation", output="q_values", controller_mode="late_green_v1", input_preprocessing="signed_timers_v1",
        controller=dict(tg=s.tg_s, yellow=s.yellow_s, tr=s.tr_s, min_green=s.min_green_s, max_red=s.max_red_s,
            max_red_enabled=s.max_red_s > 0, decision_interval=s.decision_interval_s, group_order=s.group_order,
            camera_range=s.camera_range_m, short_limit=s.short_limit_m, moderate_limit=s.moderate_limit_m, switch_penalty=0.),
        reward_profile=reward, simulation=dict(remove_stopped_open_junctions=True, open_junction_timeout_s=cfg.traffic.open_junction_timeout_s))
    if hasattr(model, "selection_policy_contract"):
        contract["selection_policy"] = model.selection_policy_contract
        contract["architecture"] = model.architecture_version
    # Cover green decisions, Tg, yellow, Tr, minimum green, fresh selection and
    # all-empty selection. Independent probes prevent a constant-mask export.
    probes = np.zeros((9, 2*c+5*g), np.float32)
    probes[:, :c] = np.arange(c)[None, :] % 4
    probes[:, c:2*c] = np.arange(9)[:, None] * 11
    state = probes[:, 2*c:].reshape(9, g, 5)
    state[:, :, 1] = s.min_green_s + 4; state[:, :, 2:4] = -1; state[:, 0, 0] = 2
    state[1, 0, 3] = 2; state[2, 0, 0] = 1
    state[3, 0, 0] = 0; state[3, 0, 2] = 3
    state[4, 0, 1] = 0
    state[5:, 0, 0] = 0; state[5:, 0, 2] = 0
    probes[6, :c] = 0; probes[7, :c] = 1; state[8, :, 4] = 500
    sample = torch.from_numpy(probes); encoded = json.dumps(contract)
    pt, graph_path = output/"traffic_policy.pt", output/"traffic_policy.onnx"
    pt_tmp, graph_tmp = output/"traffic_policy.tmp.pt", output/"traffic_policy.tmp.onnx"
    torch.jit.trace(model, sample[:1]).save(str(pt_tmp), _extra_files={"traffic_policy.json": encoded})
    torch.onnx.export(model, sample[:1], str(graph_tmp), input_names=["observation"], output_names=["q_values"],
        dynamic_axes={"observation": {0: "batch"}, "q_values": {0: "batch"}}, opset_version=17, dynamo=False)
    graph = onnx.load(str(graph_tmp))
    for key, value in (("traffic.algorithm", "DuelingDQN"), ("traffic.policy", encoded)):
        item = graph.metadata_props.add(); item.key, item.value = key, value
    onnx.checker.check_model(graph); onnx.save(graph, str(graph_tmp))
    options = ort.SessionOptions(); options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(graph_tmp), sess_options=options, providers=["CPUExecutionProvider"])
    with torch.inference_mode():
        expected = model(sample).numpy(); scripted = torch.jit.load(str(pt_tmp)).eval()(sample).numpy()
    actual = session.run(None, {"observation": probes})[0]
    np.testing.assert_allclose(scripted, expected, atol=1e-5, rtol=1e-5)
    np.testing.assert_allclose(actual, expected, atol=1e-4, rtol=1e-4)
    os.replace(pt_tmp, pt); os.replace(graph_tmp, graph_path)
    for path in (pt, graph_path): atomic_json(Path(str(path)+".json"), contract)
    atomic_json(output/"model_meta.json", dict(version=VERSION, contract=contract))
    return dict(torchscript=str(pt), onnx=str(graph_path), maximum_output_difference=float(np.abs(actual-expected).max()))

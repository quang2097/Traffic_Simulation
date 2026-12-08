"""Regenerate the self-contained Colab notebook from its tested helper sources."""
import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def cell(kind, name, source):
    result = dict(cell_type=kind, id=name, metadata={}, source=source.strip().splitlines(keepends=True))
    if kind == "code":
        result.update(execution_count=None, outputs=[])
    return result


def embedded_helpers():
    helpers=(ROOT/"scripts/classification_notebook.py").read_text(encoding="utf-8")
    helpers="\n".join(line for line in helpers.splitlines() if not line.startswith(("from camera_observations import ","from export_notebook_weights import ")))+"\n"
    exporter=(ROOT/'scripts/export_notebook_weights.py').read_text(encoding='utf-8')
    profile=next(n for n in ast.parse(exporter).body if isinstance(n,ast.FunctionDef) and n.name=='training_reward_profile')
    return (ROOT/"scripts/camera_observations.py").read_text(encoding="utf-8")+"\n"+ast.get_source_segment(exporter,profile)+"\n"+helpers


def main():
    cells = [cell("markdown", "guide", """
# Classification-only traffic policy training

Run cells in order. Set your indexed dataset folder and output folder in Configuration.
The notebook is self-contained for Colab; it also runs locally. Dataset metadata sets
group count, camera ROI, queue cutoffs and all controller timers. Earlier group-summary schema 5 uses 20
inputs for four groups: `[queue_code, phase, phase_age_s, tr_remaining_s, tg_remaining_s]` per group.

New separate-camera schema-7 data uses queue class and seconds since its last class change for each camera, plus four controller values per group (32 inputs for eight cameras/four groups). Schema-5/6 data remains supported; keep observation schemas in separate datasets.

Stage 1 excludes forced-switch outcomes, preserves legal masks and original actions,
and uses `gamma ** duration_s`. It validates complete episodes before filtering and
splits by simulation seed. Collect at least two seeds (three or more for a separate
test set). Mixed timer/camera contracts are rejected instead of silently combined.
Group selection order comes from `group_order`: `free` allows any queued red group;
`fixed` allows only the next assigned group in numeric cyclic order. Both retain
hold and all mandatory timers. Older data defaults to free; keep orders in separate datasets/models.
Maximum-red enforcement comes from `max_red_enabled` / `max_red_s` in the dataset:
`false` / `0` disables deadline switching. The other safety timers still apply.

Optional Stage 2 uses the **real C++ Native simulator** and is off by default. Colab
does not contain the local Windows executable. Run Stage 2 locally with a built
`build/traffic_training.exe` and the matching map, nodes and signals files. The old
class-only surrogate has been removed: its invented rewards/queue dynamics were
not evidence of improved real traffic control. Maximum-red protection and the full
Tg → yellow → Tr pipeline remain enforced by the actual controller.

Exports are TorchScript and ONNX, with embedded camera/timer metadata plus readable
sidecars and a ZIP bundle. Either weight alone carries its calibration even after
renaming. Existing weights without calibration cannot reveal physical camera metres
from their learned parameters. Set those manually in **RL controller → Camera calibration**.
Evaluate new weights against fixed-time control on held-out seeds in **Testing**;
held-out TD loss/action counts alone do not measure traffic improvement.
"""), cell("code", "setup", """
#@title 1. Optional Colab Drive setup
try:
    from google.colab import drive
except ImportError:
    print("Local runtime: use local dataset/output paths in Configuration.")
else:
    drive.mount('/content/drive')
"""), cell("code", "dependencies", """
#@title 2. Install missing training/export dependencies
import importlib.util
import subprocess
import sys
missing = [name for name in ('numpy', 'torch', 'matplotlib', 'onnx', 'onnxruntime')
           if importlib.util.find_spec(name) is None]
if missing:
    subprocess.check_call([sys.executable, '-m', 'pip', 'install', *missing])
"""), cell("code", "helpers", embedded_helpers()),
    cell("code", "configuration", """
#@title 3. Configuration
ROOT_DIR = "/content/drive/MyDrive/shared training folder/Reinforcement learning/dataset5" #@param {type:"string"}
OUTPUT_DIR = "/content/drive/MyDrive/shared training folder/Reinforcement learning/output6" #@param {type:"string"}
SEED = 42 #@param {type:"integer"}
CQL_EPOCHS = 200 #@param {type:"integer"}
CQL_BATCH_SIZE = 128 #@param {type:"integer"}
CQL_ALPHA = 0.12 #@param {type:"number"}
CQL_SAMPLING = "uniform" #@param ["decision_balanced", "uniform"]
CQL_DECISION_FRACTION = 0.75 #@param {type:"number"}
# CQL_DECISION_FRACTION is used only with decision_balanced sampling.
# Decision-balanced sampling gives switch-eligible states more training exposure.
# Hold-only states remain in training; actions, rewards and safety masks stay intact.
ONLINE_STEPS = 60000 #@param {type:"integer"}
# Environment steps across all episodes; 0 skips live training.
ONLINE_DURATION = 600.0 #@param {type:"number"}
# ONLINE_DURATION is simulated seconds per live episode, not total training time.
ONLINE_EPSILON_START = 0.5 #@param {type:"number"}
ONLINE_EPSILON_END = 0.05 #@param {type:"number"}
ONLINE_EPSILON_DECAY_FRACTION = 0.8 #@param {type:"number"}
ONLINE_PROGRESS_INTERVAL = 1000 #@param {type:"integer"}
ONLINE_REWARD_PROFILE = "sum_max_wait_v3" #@param ["sum_max_wait_v3", "mean_max_wait_v2", "dataset", "max_wait_v1"]
ONLINE_LATE_SELECTION = True #@param {type:"boolean"}
RESUME_WEIGHTS = "" #@param {type:"string"}
ONLINE_SWITCH_PENALTY = 0.0 #@param {type:"number"}
# Randomize traffic conditions at each live episode/reset.
ONLINE_RANDOMIZE_MAX_VEHICLES = True #@param {type:"boolean"}
ONLINE_MIN_VEHICLES = 50 #@param {type:"integer"}
ONLINE_MAX_VEHICLES = 500 #@param {type:"integer"}
ONLINE_RANDOMIZE_SEED = True #@param {type:"boolean"}
ONLINE_SIMULATION_SEED = 42 #@param {type:"integer"}
# Spawn-rate bounds are vehicles/second per spawn node.
ONLINE_MIN_RATE = 0.02 #@param {type:"number"}
ONLINE_MAX_RATE = 1.5 #@param {type:"number"}
ONLINE_RATE_CHANGE_MIN = 10.0 #@param {type:"number"}
ONLINE_RATE_CHANGE_MAX = 40.0 #@param {type:"number"}
ONLINE_ZERO_PROBABILITY = 0.15 #@param {type:"number"}
# Desired speeds in m/s, in this order: Bike, Motorbike, Car, Truck, Bus.
# Divide km/h by 3.6 to get m/s. Std dev 0 gives a constant desired speed.
ONLINE_SPEED_MEANS_M_S = "4,7,6,4.5,4.5" #@param {type:"string"}
ONLINE_SPEED_STDDEVS_M_S = "0.6,1,1,0.7,0.7" #@param {type:"string"}
ONLINE_RANDOMIZE_SPEED = False #@param {type:"boolean"}
ONLINE_SPEED_FACTOR_MIN = 0.8 #@param {type:"number"}
ONLINE_SPEED_FACTOR_MAX = 1.2 #@param {type:"number"}
# 0 keeps map road limits; a positive value overrides all live roads in m/s.
ONLINE_ROAD_SPEED_LIMIT_M_S = 0.0 #@param {type:"number"}
ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS = True #@param {type:"boolean"}
ONLINE_OPEN_JUNCTION_TIMEOUT_S = 3.0 #@param {type:"number"}
# Optional live Stage 2: local project + built runner and matching scenario.
PROJECT_ROOT = "" #@param {type:"string"}
LIVE_MAP = "" #@param {type:"string"}
LIVE_NODES = "" #@param {type:"string"}
LIVE_SIGNALS = "" #@param {type:"string"}
LIVE_GROUPS = "" #@param {type:"string"}

cfg = TrainConfig(root_dir=ROOT_DIR, output_dir=OUTPUT_DIR, seed=SEED,
                  cql_epochs=CQL_EPOCHS, cql_batch_size=CQL_BATCH_SIZE, cql_alpha=CQL_ALPHA,
                  cql_sampling=CQL_SAMPLING,cql_decision_fraction=CQL_DECISION_FRACTION,
                  online_steps=ONLINE_STEPS, online_duration=ONLINE_DURATION, project_root=PROJECT_ROOT,
                  online_epsilon_start=ONLINE_EPSILON_START,online_epsilon_end=ONLINE_EPSILON_END,
                  online_epsilon_decay_fraction=ONLINE_EPSILON_DECAY_FRACTION,online_progress_interval=ONLINE_PROGRESS_INTERVAL,
                  online_reward_profile=ONLINE_REWARD_PROFILE,online_switch_penalty=ONLINE_SWITCH_PENALTY,
                  online_late_selection=ONLINE_LATE_SELECTION,resume_weights=RESUME_WEIGHTS,
                  live_map=LIVE_MAP, live_nodes=LIVE_NODES, live_signals=LIVE_SIGNALS, live_groups=LIVE_GROUPS,
                  online_randomize_max_vehicles=ONLINE_RANDOMIZE_MAX_VEHICLES,
                  online_min_vehicles=ONLINE_MIN_VEHICLES, online_max_vehicles=ONLINE_MAX_VEHICLES,
                  online_randomize_seed=ONLINE_RANDOMIZE_SEED, online_seed=ONLINE_SIMULATION_SEED,
                  online_min_rate=ONLINE_MIN_RATE, online_max_rate=ONLINE_MAX_RATE,
                  online_rate_change_min=ONLINE_RATE_CHANGE_MIN, online_rate_change_max=ONLINE_RATE_CHANGE_MAX,
                  online_zero_probability=ONLINE_ZERO_PROBABILITY,
                  online_speed_means=ONLINE_SPEED_MEANS_M_S, online_speed_stds=ONLINE_SPEED_STDDEVS_M_S,
                  online_randomize_speed=ONLINE_RANDOMIZE_SPEED,
                  online_speed_factor_min=ONLINE_SPEED_FACTOR_MIN, online_speed_factor_max=ONLINE_SPEED_FACTOR_MAX,
                  online_road_speed_limit=ONLINE_ROAD_SPEED_LIMIT_M_S,
                  online_remove_stopped_open_junctions=ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS,
                  online_open_junction_timeout_s=ONLINE_OPEN_JUNCTION_TIMEOUT_S)
if not math.isfinite(cfg.online_duration) or cfg.online_duration <= 0:
    raise ValueError('ONLINE_DURATION must be positive simulated seconds per episode')
set_seed(cfg.seed)
if cfg.device == 'cpu':
    torch.set_num_threads(1)
device = torch.device(cfg.device)
print('Device:', device)
"""), cell("code", "dataset", """
#@title 4. Validate data, deduplicate and split by simulation seed
data = load_schema5_dataset(cfg.root_dir)
profiles = data['meta']
splits = split_dataset(data, cfg.seed)
cfg.group_count = profiles['group_count']
cfg.obs_dim, cfg.act_dim = len(data['rows'][0]['observation']), cfg.group_count+1
print('Groups / inputs / actions:', cfg.group_count, cfg.obs_dim, cfg.act_dim)
print('Exact training camera/timers:', json.dumps({k: profiles[k] for k in PROFILE_KEYS}, indent=2))
"""), cell("code", "network", """
#@title 5. Build dynamic-width dueling Q network with hard safety masks
q_net = TrafficQNetwork(cfg.group_count, cfg.hidden_dims, profiles['min_green_s'], profiles['group_order'], profiles.get('camera_layout'), profiles.get('observation_schema') in (TIMED_CAMERA_SCHEMA,GREEN_CAMERA_SCHEMA,LATE_CAMERA_SCHEMA), profiles.get('fairness_features',False),profiles.get('controller_mode')=='late_green_v1').to(device)
if cfg.resume_weights:q_net=restore_policy_weights(q_net,cfg.resume_weights,profiles)
print(q_net)
"""), cell("code", "training", """
#@title 6. Offline CQL, then optional live C++ Double-DQN
if cfg.resume_weights:
    cql_hist=dict(td_loss=[],cql_loss=[],validation_td=[],validation_selection_td=[])
    reward_scale=max(1.,float(np.percentile(np.abs([r['reward'] for r in splits['train']]),90)));best_epoch=None
    print('Loaded existing weights; skipping offline CQL and continuing live DDQN.')
else:
    cql_hist, reward_scale, best_epoch = train_offline_cql(q_net, splits, cfg)
ddqn_hist = train_live_ddqn(q_net, data, splits, cfg, reward_scale)
"""), cell("code", "diagnostics", """
#@title 7. Held-out diagnostics and reproducibility report
from dataclasses import asdict
import matplotlib.pyplot as plt
out_dir = Path(cfg.output_dir)
out_dir.mkdir(parents=True, exist_ok=True)
validation = validation_metrics(q_net, splits['validation'], cfg, reward_scale)
test_metrics = validation_metrics(q_net, splits['test'], cfg, reward_scale)
report = dict(dataset=data['audit'], config=asdict(cfg), reward_scale=reward_scale, best_epoch=best_epoch,
              checkpoint_selection=cfg.cql_sampling,
              training_decision_coverage=decision_coverage(splits['train']),
              seeds={name: sorted({r['seed'] for r in rows}) for name,rows in splits.items()},
              validation=validation, test=test_metrics, live=ddqn_hist,
              controller={k: profiles[k] for k in PROFILE_KEYS},
              simulation=profiles.get('simulation'),
              reward_profile=training_reward_profile(profiles),
              note='TD loss/action counts are diagnostics. Compare held-out simulator rollouts with fixed-time control.')
(out_dir/'training_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps({'validation': validation, 'test': test_metrics}, indent=2))
metrics = test_metrics or validation
plot_training_diagnostics(cql_hist, metrics, cfg.group_count)
plt.show()
"""), cell("code", "export-helper", (ROOT/"scripts/export_notebook_weights.py").read_text(encoding="utf-8")),
    cell("code", "export", """
#@title 8. Export verified weights with embedded camera calibration
import zipfile
samples = np.asarray([r['observation'] for r in splits['train'][:32]], dtype=np.float32)
exported = export_notebook_weights(q_net, profiles, cfg.output_dir, samples)
bundle = out_dir/'traffic_policy_bundle.zip'
with zipfile.ZipFile(bundle, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
    for name in ('traffic_policy.pt', 'traffic_policy.onnx', 'traffic_policy.pt.json',
                 'traffic_policy.onnx.json', 'model_meta.json', 'training_report.json'):
        archive.write(out_dir/name, arcname=name)
print(json.dumps(exported, indent=2))
print('Bundle:', bundle)
print('Load either weight with Model family: Auto. Use camera settings from weights to restore its exact ROI.')
# In Colab, optionally download everything together:
# from google.colab import files
# files.download(str(bundle))
""")]
    notebook = dict(cells=cells, metadata=dict(kernelspec=dict(display_name="Python 3", language="python", name="python3"), language_info=dict(name="python")), nbformat=4, nbformat_minor=5)
    path = ROOT/"training script/train 1232026.ipynb"
    path.write_text(json.dumps(notebook, indent=1, ensure_ascii=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()

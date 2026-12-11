"""Regenerate the local training notebook from tested helper sources."""
import ast
import json
from pathlib import Path
from local_notebook_configuration import configuration_cells

ROOT = Path(__file__).resolve().parents[1]


def cell(kind, name, source):
    result = dict(cell_type=kind, id=name, metadata={}, source=source.strip().splitlines(keepends=True))
    if kind == "code":
        result.update(execution_count=None, outputs=[])
    return result


def embedded_helpers():
    helpers=(ROOT/"scripts/classification_notebook.py").read_text(encoding="utf-8")
    helpers="\n".join(line for line in helpers.splitlines() if not line.startswith(("from camera_observations import ","from export_notebook_weights import ","from training_performance import ")))+"\n"
    exporter=(ROOT/'scripts/export_notebook_weights.py').read_text(encoding='utf-8')
    profile=next(n for n in ast.parse(exporter).body if isinstance(n,ast.FunctionDef) and n.name=='training_reward_profile')
    return (ROOT/"scripts/camera_observations.py").read_text(encoding="utf-8")+"\n"+ast.get_source_segment(exporter,profile)+"\n"+(ROOT/'scripts/training_performance.py').read_text(encoding='utf-8')+"\n"+helpers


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

Optional Stage 2 and periodic simulator validation use **Native only**. Live training
is off by default; enable it in 3A. Colab does not contain the local Windows executable.
Run Stage 2 locally with a built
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
    *configuration_cells(), cell("code", "dataset", """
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
#@title 6. Train and graph Native traffic performance
ddqn_hist = None
if cfg.resume_weights:
    cql_hist=dict(td_loss=[],cql_loss=[],validation_td=[],validation_selection_td=[],traffic_validation=[])
    reward_scale=max(1.,float(np.percentile(np.abs([r['reward'] for r in splits['train']]),90)));best_epoch=None
    print('Loaded existing weights; skipping offline CQL.')
else:
    cql_traffic_validator = make_cql_traffic_validator(data, splits, cfg)
    cql_hist, reward_scale, best_epoch = train_offline_cql(q_net, splits, cfg, cql_traffic_validator)
if RUN_LIVE_TRAINING:
    ddqn_hist = train_live_ddqn(q_net, data, splits, cfg, reward_scale, cql_hist)
else:
    print('Live DDQN is off. Enable RUN_LIVE_TRAINING in 3A for live learning and episode graphs.')
"""), cell("code", "diagnostics", """
#@title 7. Held-out diagnostics and reproducibility report
from dataclasses import asdict
import matplotlib.pyplot as plt
out_dir = Path(cfg.output_dir)
out_dir.mkdir(parents=True, exist_ok=True)
validation = validation_metrics(q_net, splits['validation'], cfg, reward_scale)
test_metrics = validation_metrics(q_net, splits['test'], cfg, reward_scale)
report = dict(dataset=data['audit'], config=asdict(cfg), reward_scale=reward_scale, best_epoch=best_epoch,
              checkpoint_selection=cql_hist.get('checkpoint_selection',cfg.cql_sampling),
              offline=dict(history=cql_hist,selected_epoch=best_epoch),
              training_decision_coverage=decision_coverage(splits['train']),
              seeds={name: sorted({r['seed'] for r in rows}) for name,rows in splits.items()},
              validation=validation, test=test_metrics, live=globals().get('ddqn_hist') or {'status': 'not_run'},
              controller={k: profiles[k] for k in PROFILE_KEYS},
              simulation=profiles.get('simulation'),
              reward_profile=training_reward_profile(profiles),
              note='TD loss/action counts are diagnostics. Compare held-out simulator rollouts with fixed-time control.')
(out_dir/'training_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps({'validation': validation, 'test': test_metrics}, indent=2))
metrics = test_metrics or validation
plot_training_diagnostics(cql_hist, metrics, cfg.group_count)
plt.show()
# Greedy simulator validation is distinct from the offline held-out TD plot above.
live_report = globals().get('ddqn_hist') or {}
for stage, rows in (('Offline CQL epochs', cql_hist.get('traffic_validation', [])),
                    ('Live DDQN checkpoints', live_report.get('validation_rollouts', []))):
    if not rows:
        continue
    print(stage + ' — greedy Native simulation, exploration = 0:')
    for row in rows:
        at = row.get('epoch', row['step'])
        print(f"{at:>7,}: mean stop {row['mean_stopped_s']:.2f} s | worst max {row['worst_max_stopped_s']:.2f} s | arrivals {row['total_arrivals']} | removals {row['total_removals']} | cost/s {row['mean_reward_cost_per_s']:.3f}")
if live_report.get('episodes'):
    print('Training episodes include exploration and randomized traffic; use greedy validation for policy comparisons.')
print('Offline selected epoch:', best_epoch,
      '| Exported live step:', live_report.get('exported_live_step'),
      '| Live selection:', live_report.get('exported_checkpoint_selection'))
performance = save_training_performance(live_report, cql_hist, cfg.output_dir, show=True)
print('Graphs, CSV metrics and performance_summary.json:', cfg.output_dir)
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
# Include the recorded performance artifacts with the model bundle.
with zipfile.ZipFile(bundle, 'a', compression=zipfile.ZIP_DEFLATED) as archive:
    for pattern in ('*performance.png', 'training_episode_context.png', '*metrics.csv', '*per_seed.csv',
                    'performance_summary.json', 'live_validation.jsonl', 'cql_validation.jsonl'):
        for artifact in sorted(out_dir.glob(pattern)):
            if artifact.name not in archive.namelist(): archive.write(artifact, arcname=artifact.name)
print(json.dumps(exported, indent=2))
print('Bundle:', bundle)
print('Load either weight with Model family: Auto. Use camera settings from weights to restore its exact ROI.')
# In Colab, optionally download everything together:
# from google.colab import files
# files.download(str(bundle))""")]
    next(c for c in cells if c['id']=='helpers')['metadata'].update(jupyter={'source_hidden':True},tags=['hide-input'])
    notebook = dict(cells=cells, metadata=dict(kernelspec=dict(display_name="Python 3", language="python", name="python3"), language_info=dict(name="python")), nbformat=4, nbformat_minor=5)
    path = ROOT/"training script/train 1232026.ipynb"
    path.write_text(json.dumps(notebook, indent=1, ensure_ascii=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()

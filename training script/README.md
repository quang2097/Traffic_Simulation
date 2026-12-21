# New Native training workflow

Use **[train 12102026.ipynb](train%2012102026.ipynb)** for a fresh start with the
current Native implementation. Settings with descriptions are in 3A–3E; run the
remaining cells in order. It generates matching demonstrations, uses a new shared
camera/group dueling DDQN, validates physical mean/max waiting and throughput,
and saves complete model/optimizer/replay/RNG checkpoints. Older weights and
datasets are not converted. The default dataset path is empty deliberately.

The default training budget is 60,000 decisions, with randomized caps 1–130,
extra sparse-traffic episodes, and reserved validation/test cases. Exports carry
the actual camera calibration and load in **RL controller → Auto**.
See [the complete new workflow and recovery guide](../docs/NATIVE_TRAINING_12102026.md).
The earlier notebooks below remain separate and intact.

Native training changes must pass the bounded `native_training_20261210` suite
and the `native-training` CTest label, including in headless builds. The suite
guards atomic dataset imports/retries, clocks and reward traces, action types,
and exported camera bindings. See the guide's **Maintenance checks** before
changing import, return reconstruction or export behavior.

**v2 Hold fix:** restart the kernel and training from a new output folder; do not
resume the v1 checkpoint. Forced maximum-red outcomes now remain in replay under
the requested action, and observed returns span 60 simulated seconds by default.
All Tg/yellow/Tr costs remain real. Every fifth live episode collects greedy
behavior on a fresh training seed, alternating with minimum-cap coverage. Replay
balances sparse/busy camera states and Hold/switch/selection samples. Completed raw traffic can be reused by setting
`dataset_dir` to the old Native run folder/report; validation/test recordings are
excluded. The new default output is `build/native-training-12102026/run2-hold-fix`.

# Earlier train 1232026: local training and validation settings

**Engine: Native only.** Live DDQN, periodic greedy validation and the command-line
policy evaluator use the Native `traffic_training` runner. The Python environment
rejects other engines and verifies the runner's recorded engine. No SUMO runtime is
required. SUMO is legacy and is no longer a target for development or optimization.

Open **`train 1232026.ipynb`**, run setup/helpers, and edit the visible settings in **3A–3D**. The helpers contain implementation defaults; you do not need to search inside that code. The old second cell that silently overrode Title 3 has been consolidated into these settings, preserving its effective values.

Every editable setting now has an adjacent description explaining its purpose,
units and when it applies. The local notebook and its generation template are
prefilled with this setup:

| Setting | Path/value |
| --- | --- |
| `ROOT_DIR` | `C:/Users/Uokbr/Downloads/dataset 1292026 processed` |
| `OUTPUT_DIR` | `C:/Users/Uokbr/Downloads/cql_weights_v3_run2` (new run output) |
| `PROJECT_ROOT` | `D:/whateveraboutit/Traffic_Simulation` |
| `LIVE_MAP` | `D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.png` |
| `LIVE_NODES` | `D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.nodes` |
| `LIVE_SIGNALS` | `D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.nodes.signals` |
| `LIVE_GROUPS` | `0,1,0,1,2,3,2,3` |

`RESUME_WEIGHTS` is optional and remains empty for a fresh offline CQL run. Its
description includes the verified existing weight path
`C:/Users/Uokbr/Downloads/cql_weights_v3_run1/traffic_policy.pt`; set that value and
enable live training to fine-tune it. Existing training hyperparameters and the
live-training switch were preserved. The new output folder is created when the
workflow writes results. Replace these user-specific paths when sharing the notebook.

| Cell | Controls |
| --- | --- |
| **3A — Files and live-training switch** | Dataset/output folders, `RESUME_WEIGHTS`, `RUN_LIVE_TRAINING`, map/nodes/signals, `LIVE_METERS_PER_PIXEL` and group mapping |
| **3B — Offline CQL and shared learning** | Offline epochs/sampling, learning rates, discount and architecture |
| **3C — Live DDQN and training traffic** | Live step budget, episode seconds, exploration, vehicle-cap range, spawn rates, seeds and speeds |
| **3D — Greedy simulator validation** | Validation interval, fixed seeds, episode seconds, fixed vehicle cap and best-checkpoint selection |

After editing, run **3A → 3B → 3C → 3D**, then **4 → 5 → 6 → 7 → 8**. Cell 3D applies the settings, so rerun it after changing the earlier settings cells. Set `RUN_LIVE_TRAINING = True` in 3A to enable live training; there is no need to uncomment a call in Title 6. Set it to `False` for offline CQL only. To fine-tune previous weights, also set `RESUME_WEIGHTS` to the exported `traffic_policy.pt`; offline CQL is then skipped. Choose a new output folder to retain earlier model exports.

Set **3A → LIVE_METERS_PER_PIXEL** to the same physical scale used when saving
the map/network in **Project → Files and map scale → Meters / pixel**. The value
is passed to Native for offline CQL validation, live DDQN and greedy validation.
For example, a 1024-pixel image at `0.08` represents 81.92 meters. If this value
defaults to `1.0` for a network authored at `0.08`, reset can fail with “Lane 0
leaves the road mask.” Keep the map, nodes, signals and physical scale matched.
After updating notebook helpers, reload the notebook from disk and rerun the
helpers, settings and model-creation cells before training.

**Periodic simulator validation is in the local notebook, not the viewer's Training data section.** Example settings in 3D:

```python
VALIDATION_ENABLED = True
CQL_VALIDATION_EVERY_EPOCHS = 1
SHOW_TRAINING_PLOTS = True
VALIDATION_EVERY_STEPS = 1000
VALIDATION_SEEDS = "10001,10002,10003"
VALIDATION_DURATION = 600.0
VALIDATION_MAX_VEHICLES = 70
RESTORE_BEST_VALIDATED_WEIGHTS = True
```

Title 6 evaluates CQL after each epoch when `CQL_VALIDATION_EVERY_EPOCHS = 1`. Set a larger interval for less frequent checks, or 0 to retain TD-only offline training. Offline checks use the dataset's actual controller, timers and reward, including committed selection for older data. They select the lowest measured validation traffic cost instead of the lowest TD loss. With traffic validation enabled, early-stopping patience counts those measured validation checks; otherwise it counts held-out TD checks each epoch.

Live DDQN evaluates before its first update, every 1,000 live steps, and at its final step. Every evaluation uses a separate Native process, exploration **0**, the same three seeds, and the same fixed 70-vehicle cap. Validation uses the configured spawn bounds, cleanup policy and base vehicle speed distributions. Live checks use the live model's controller/reward; offline checks retain the offline contract. Training's random speed multiplier is not applied. Each validation checkpoint therefore runs three 600-second episodes; this adds computation time but no learning steps or replay samples. Its traffic cannot advance or reset the training episode. Turning live learning off does not disable CQL's per-epoch simulator checks; use their interval or the master validation switch.

These seeds are reserved from live training. Seeds already used for offline training or the final offline test split are rejected. Keep final test seeds separate from this checkpoint-selection process. For a manual comparison without notebook training, the viewer's **Testing** section can run RL and fixed-time controllers on explicitly chosen seeds/caps; that is separate from dataset recording.

Validation reports mean/max stop times, completed vehicles, summed camera-visible delay, queued groups that never received green, collisions, and cleanup removals. Its selection score is average **undiscounted physical reward cost per simulated second**, using the configured live reward. With `sum_max_wait_v3`, that includes stopped-vehicle seconds, squared maximum-wait urgency and the configured switch cost. This is not TD loss and does not optimize a target Hold percentage.

Title 7 displays the validation history and plots. Per-seed results are saved in `OUTPUT_DIR/live_validation.jsonl` and included under `live.validation_rollouts` in `training_report.json`; raw evaluation recordings are under `OUTPUT_DIR/live-validation/`. By default the best validated weights are restored before Title 8 exports. `live.exported_live_step` identifies that checkpoint; it can be step 0 if later updates perform worse. `best_epoch` still identifies the earlier **offline CQL** selection. Turn `RESTORE_BEST_VALIDATED_WEIGHTS` off to export the final live step instead. Turn `VALIDATION_ENABLED` off to skip the extra simulator runs.

For a 70-vehicle deployment test, ensure the training cap range in **3C** also covers 70. The reorganized notebook preserves your previous cap values; setting the validation cap does not change the training distribution. These controls add evaluation and checkpoint selection, not new waiting penalties or modified safety timers. The Colab notebook remains offline-only.

# Checkpoints and recovery after an interrupted live run

Every completed live greedy validation also exports numerically verified `.pt` and
`.onnx` policies, with their live camera/controller contract, under
`OUTPUT_DIR/checkpoints/<training-run-id>/step-<step-number>/`. This includes step 0,
the periodic checks and the final check. The validation log records each checkpoint
path; a failed checkpoint export is reported explicitly. These files let you
continue from a saved policy without waiting for Title 8. Disabling live validation
also disables these periodic exports.

If Title 6 raises an exception, **keep the notebook kernel alive and save `q_net`
before rerunning Title 5 or restarting the kernel**. The network is updated in
place even when `ddqn_hist = train_live_ddqn(...)` never returns. In a new cell,
run this recovery helper from the updated project:

```python
import sys, importlib
sys.path.insert(0, cfg.project_root + "/scripts")
import classification_notebook as training
importlib.reload(training)
recovery = training.save_live_recovery(q_net, cfg)
```

The helper reads the most recent live episode's actual metadata, including any
change from committed to late green selection; using the older offline dataset's
metadata for this export can produce the wrong contract. It saves a new verified
policy under `PROJECT_ROOT/build/recovered-policies/` and prints its `.pt` path.
It does not overwrite the primary export or reset the current model.

After saving, set **3A → `RESUME_WEIGHTS`** to that path, choose a new
`OUTPUT_DIR`, and rerun the notebook workflow with live training enabled. This
continues from the saved **weights**; the optimizer, replay buffer and exploration
schedule start fresh. `ONLINE_STEPS` is the number of additional steps for the new
run. Unsaved weights cannot be recovered after the kernel has been restarted.

Native recording publication uses a temporary combined file and atomic replacement.
Transient publication I/O failures receive three bounded attempts; simulation
actions are never repeated. If publication still fails, the message identifies the
operation/path and available storage; the completed per-episode recording and the
previous combined file are retained. An environment error also reports the last
acknowledged episode/time. Do not retry the failed `STEP` manually: the simulator
may already have advanced before recording failed. The updated live trainer
attempts a recovery export automatically on a step failure and prints its path.

# Traffic-performance graphs during training

Title 6 saves and, when `SHOW_TRAINING_PLOTS=True`, updates graphs inline as training progresses. It updates the same notebook image slots instead of appending a new chart after every episode. PNGs and CSVs are saved even when inline display is off. Title 7 shows the completed history, and Title 8 includes the performance artifacts in the model ZIP.

| File in `OUTPUT_DIR` | Content |
| --- | --- |
| `training_episode_performance.png` | Mean/max accumulated stop, completed-trip throughput, camera-visible stopped-vehicle seconds, physical cost/s, and current max stop for each exploratory training episode |
| `training_episode_context.png` | Episode vehicle cap, exploration and voluntary Hold fractions, cleanup removals/collisions, and mean DDQN loss |
| `cql_epoch_performance.png` | Measured greedy Native traffic performance versus offline CQL epoch |
| `greedy_validation_performance.png` | Measured greedy Native traffic performance versus live training step |
| `live_episode_metrics.csv` | Per-episode measurements, seed, cap, completion/partial status, start/end training steps, waits, throughput, demand and action statistics |
| `offline_cql_validation_metrics.csv`, `live_ddqn_validation_metrics.csv` | Aggregate fixed-seed measurements per validation checkpoint |
| Corresponding `*_validation_per_seed.csv` files | Individual validation-seed measurements |
| `performance_summary.json` | Complete/partial episode counts, selected checkpoints and first/last validation wait/cost values |

Each episode is a raw point, not a smoothed estimate. A red **X** identifies an incomplete episode stopped by the training-step budget. Comparisons between exploratory training episodes are affected by different traffic seeds, caps and random actions. Use fixed-seed greedy validation to judge improvement. Maximum stop on validation charts is the worst of the measured seeds; faint lines show individual seeds for selected metrics. Offline and live validation have separate graphs because their controller/reward contracts can differ.

**Wait definitions:** average/max accumulated stop uses the simulator's cumulative per-vehicle stopped time, including active and stored completed/removed vehicles. Current max stop is the largest active vehicle wait since its last light crossing, which resets at that crossing. Total camera-visible stopped time is summed vehicle-seconds, so new zero-wait arrivals cannot dilute it. Throughput counts completed trips; cleanup removals are separate. These are actual simulator measurements, not Q-value predictions. Loss and Hold percentage remain diagnostics rather than traffic objectives.

The report includes offline training/traffic history under `offline.history`, and live episode/validation history under `live`. Older reports can be graphed without retraining using:

```powershell
.\.venv-rl313\Scripts\python.exe scripts/plot_training_performance.py `
  "C:/Users/Uokbr/Downloads/cql_weights_v3_run1/training_report.json" `
  --output "build/training-performance-run1"
```

Older reports may lack camera-delay, per-episode Hold/loss or per-epoch rollout measurements. Such panels say **Not recorded**; they are not reconstructed from TD loss or invented. Per-epoch traffic validation requires new measured rollouts. The Colab edition remains offline-only and does not run Native validation.

# Training seed versus simulation seeds

`TRAINING_SEED` in **3B** becomes `cfg.seed`. It controls network initialization,
sampling/exploration draws and the offline whole-seed data split. It is one integer
per model-training run, not a restriction to traffic scenario 42. Keeping it fixed
makes the learning setup repeatable; it does not make every episode identical.

In **3C**, keep `ONLINE_RANDOMIZE_SEED = True` to draw a new unused simulation seed
for each episode/reset. This is already enabled in the local notebook.
`ONLINE_SIMULATION_SEED = 42` initializes the generator of that seed sequence;
the actual episode seeds will be different numbers. Reserved validation/test seeds
are excluded. If randomization is disabled, the value becomes the actual seed
repeated in every episode. These controls are independent of `TRAINING_SEED`.

To train separate models with different learning randomness, rerun with a different
`TRAINING_SEED`, such as 42, 123 or 456, and a separate `OUTPUT_DIR`. The current
workflow accepts one training seed at a time, not a list; it does not automatically
train an ensemble. This also changes the offline split because `cfg.seed` controls
both. Keep the simulator validation seeds in **3D** fixed when comparing the runs.
Actual traffic seeds are printed at reset and saved in `live_episode_settings.jsonl`
and `training_report.json`.

# Open-junction cleanup

Dataset generation and live DDQN use **Delete stopped in open junctions** enabled with a **3-second stationary timeout** by default. In the local notebook's configuration cell, use `ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS` and `ONLINE_OPEN_JUNCTION_TIMEOUT_S` to change live training. The command-line equivalents are `--online-remove-stopped-open-junctions` / `--no-online-remove-stopped-open-junctions` and `--online-open-junction-timeout-s`.

The recorder writes `remove_stopped_open_junctions` and `open_junction_timeout_s` in each session's metadata and environment snapshot. The trainer keeps datasets with different cleanup settings separate. Older datasets without these fields remain readable with an unspecified cleanup profile. Both notebooks embed a known profile in exported weights; after live fine-tuning, the export uses the live profile. The Colab notebook keeps its offline workflow and has no live simulator controls.

Policy loading and evaluation use the weight's profile, or enabled / 3 seconds for older weights. Saved simulation configurations preserve explicit overrides. `removed_open_junction_vehicles` is reported separately in live episode logs and evaluation results; completed trips and throughput exclude these deletions. This setting does not add a neural-network input.

# Longer live DDQN training

Set `ONLINE_STEPS` in **3C** to the total live environment-step budget across episodes, with a learning update when replay data is available. `ONLINE_DURATION` controls simulated seconds per episode. A step can include a complete safety-timer sequence, so the step budget is neither simulated seconds nor wall-clock seconds. Set the budget to 0, or `RUN_LIVE_TRAINING = False` in 3A, to skip live training.

`ONLINE_EPSILON_START = 0.5` and `ONLINE_EPSILON_END = 0.05` control random exploration among legal actions, reaching the final rate after `ONLINE_EPSILON_DECAY_FRACTION = 0.8` of the step budget. Required holds and empty Red groups remain subject to the existing masks. This gives a hold-preferring model more opportunities to observe legal switches without adding a hold penalty.

`ONLINE_PROGRESS_INTERVAL = 1000` prints progress every 1,000 steps, plus the first and final steps, and saves `live_progress.jsonl` in the output folder. It reports completed episodes, simulated time, updates, exploration and voluntary holds separately from required holds. The JSON records also report holds among greedy model choices, excluding random exploration. Run training and diagnostics again to replace plots from the previous shorter run. Compare held-out traffic rollouts to assess the resulting weights; a larger budget alone does not establish better control. The Colab notebook remains offline-only.

# Total-delay reward and late green selection

New data and live training default to `sum_max_wait_v3`. The instantaneous cost is the number of camera-visible stopped vehicles plus `(current maximum stop / 10)^2`. This integrates summed stopped-vehicle seconds and maximum-wait urgency. No average denominator is used: a new zero-wait vehicle cannot reduce the waiting cost. Mean stop remains a diagnostic only. Per-vehicle timers still reset at the light crossing; cumulative costs already incurred are retained. Extra switching cost defaults to zero.

In free-order control, requesting a switch commits the full Tg, yellow and Tr sequence. At the end of Tr, all signals remain red while a separate decision chooses the next green using current queues. Hold is illegal for this selection. If no queues remain, one deterministic fallback is legal so the controller resumes green. Fixed-order and maximum-red transitions retain their prescribed target. Minimum green begins only after the selected group actually becomes green. Simulated time pauses for UI inference at the selection boundary; safety time and recorded waiting costs are never frozen during the actual clearance sequence.

This uses dataset schema 9, `controller_mode: late_green_v1`, observation names `traffic_queue_cameras_v4` / `traffic_queue_class_v3`, and unchanged widths: eight cameras/four groups still use 36 inputs, while four group summaries use 24. A transition's `decision_kind` is `green`, `locked` or `select_green`. Diagnostics separate voluntary Hold choices from compulsory after-clearance selections. Older weights keep their committed-phase controller and remain loadable.

New transitions retain raw physical `reward`, `duration_s` and masks and add `reward_trace`: `[offset_s, duration_s, positive_cost]` per physics interval, with `reward_discounting: continuous_rate_trace_v1`. The trainers discount each interval's cost within the action and then discount the bootstrap by the full action duration. This avoids charging a long switching interval entirely up front. The raw cost and actual waiting statistics remain unchanged by discounting. Traces are checked for gaps, overlaps, duration and cost sums.

# Fine-tune existing weights

Title 7 can also report an offline-only local run when live DDQN was skipped or its call was commented out. Missing live history is saved as `"live": {"status": "not_run"}`; an existing live-training history is retained. Rerun the corrected diagnostics cell to save the report without repeating training. For ordinary offline-only use, set `ONLINE_STEPS = 0` before training.

In the local notebook's Configuration cell, set:

```python
RESUME_WEIGHTS = "C:/path/to/previous/traffic_policy.pt"
OUTPUT_DIR = "C:/path/to/new/model_wait_v3"
ONLINE_REWARD_PROFILE = "sum_max_wait_v3"
ONLINE_LATE_SELECTION = True
ONLINE_SWITCH_PENALTY = 0.0
```

Keep the original model architecture, camera/group mapping, normalization, group order and minimum green compatible with the validated dataset. Reload the updated notebook and run its cells. `RESUME_WEIGHTS` loads the exported TorchScript tensors into the current network implementation, skips offline CQL and begins a new live DDQN fine-tuning run. It initializes weights; optimizer and replay state start fresh. Leave it empty for normal offline CQL followed by optional live training. Set `ONLINE_STEPS` to the additional live-step budget. The Colab notebook retains its simulator-free offline workflow and can train new schema-9 datasets.

Use a new output/dataset folder when changing the reward or controller contract, and preserve prior weights for rollout comparisons. The loader rejects mixed reward/controller contracts. Live DDQN excludes old-reward or old-controller offline rows from replay, including on repeated fine-tuning calls. Held-out action counts remain useful; TD computed on an older objective is explicitly marked as such. After fine-tuning, rerun diagnostics and export, then evaluate mean/max stops, completed trips, per-group service and removals. More learning steps alone do not establish better traffic control.

# Expand recorded group orientations

From the project root, run `python scripts/augment_traffic_dataset.py "path/to/raw_dataset" --output "path/to/new_dataset" --camera-permutations`. Use `--dry-run` first to preview expansion without writing. Set `ROOT_DIR` to the new folder in either notebook; the existing schema, camera layout and weight export stay compatible.

Four equivalent free-order groups with two cameras each yield 384 permutations per episode, including identity. Omit `--camera-permutations` for just 24 group arrangements. The script remaps complete transitions and keeps original seeds, so related copies remain together in the trainers' whole-seed split. Fixed-order data is limited to order-preserving rotations. Different approach types should use `--equivalent-groups "1,3;2,4"` to restrict swaps. These copies teach group/camera orientation coverage; they do not create independent traffic scenarios. See [augmentation details and limits](../docs/TRAINING_DATA.md#expand-group-and-camera-orientations-with-python).

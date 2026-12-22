# Two-agent traffic-light policy controller

**Group display:** the RL panel reports the configured group count separately from the loaded model's group count, input width and request/Hold actions. Group density bars cover every configured group. For queue-class policies these percentages are diagnostics; the actual inputs are the per-camera classes/ages and group phase/timer/history values. The retained two-group density wire format belongs to older policies and does not limit current grouped models.

## Python worker status and inference timing

Loading a policy starts one persistent, hidden Python worker. Each action is sent through its existing pipes; inference does not reload the model or restart Python. The panel keeps a fixed connection/status area, displaying the worker PID, completed inference count and last round-trip milliseconds. Normal action requests do not insert/remove a "busy" line or shift the interpreter controls.

Ordinary playback, paired tests and manual steps wait at the same simulation decision boundary for inference. Wall-clock response time does not advance vehicles, demand, waiting statistics or all-red clearance. After the action arrives, full Tg/yellow/Tr and minimum service continue in simulated time. This wait does not shorten physical timers or erase their traffic costs. A slow interpreter can reduce wall-clock playback speed without altering the simulated controller trajectory for otherwise identical conditions.

Manual Step budgets are consumed only when the engine accepts the requested time quantum; inference waits consume none, while SUMO can accumulate small quanta toward its next physical step. `policy_latency` and `policy_latency_sumo` exercise an actual exported camera Q-network with fast and deliberately delayed Python replies, check a single worker lifetime, and compare observations/actions, phase history and traffic metrics. The worker status is connection activity, not online weight training.

See [reproduction, measured effects and timing regression tests](POLICY_INFERENCE_TIMING.md).

**Practical models:** the new `traffic_queue_class_v1` contract supports 5 inputs per group and 2–64 group slots. Model metadata restores known controller timers. Camera calibration is editable and applied from the model on request; loading and starting control preserve the configured camera by default. See [practical RL control and training](PRACTICAL_RL.md). The two-group contracts below remain supported for existing weights.

Open **RL controller** in `build/traffic_rl.exe`. This is an inference integration for future trained policies, not a trainer or pretrained model collection.

For camera-limited queue categories, phase ages, cumulative signal waits, held phases, final all-red **Tr**, randomized datasets and the live Python training environment, see [Training data and traffic-v2 policies](TRAINING_DATA.md). The updated application is `build/traffic_training_ui.exe`. The density/green-duration contract below remains available as legacy density-v1; traffic-v2 is selected explicitly in the policy sidecar.

## Randomized live DDQN episodes

In the local `train 1232026.ipynb`, **Title 3 → Configuration** exposes the live traffic controls:

| Control | Meaning |
| --- | --- |
| `ONLINE_DURATION` | Simulated seconds per episode; reaching it resets traffic. |
| `ONLINE_RANDOMIZE_MAX_VEHICLES` | Sample the active-vehicle cap on every episode, including the first. |
| `ONLINE_MIN_VEHICLES`, `ONLINE_MAX_VEHICLES` | Inclusive cap range; when randomization is off, the maximum is the fixed cap. |
| `ONLINE_RANDOMIZE_SEED` | Choose a new traffic seed per episode, avoiding recorded and held-out seeds. |
| `ONLINE_SIMULATION_SEED` | Reproducible starting seed for the traffic randomization sequence; separate from model `SEED`. |
| `ONLINE_MIN_RATE`, `ONLINE_MAX_RATE` | Random spawn-rate bounds in vehicles/second per spawn node. |
| `ONLINE_RATE_CHANGE_MIN`, `ONLINE_RATE_CHANGE_MAX` | Simulated-time interval bounds for changing each node's rate. |
| `ONLINE_ZERO_PROBABILITY` | Probability that a rate draw gives a quiet period with zero traffic. |

Vehicle-limit and traffic-seed randomization are enabled by default. Actual node rates are sampled from the configured bounds by the simulator using the new episode seed, and continue changing during the episode. Bounds remain as configured. Disabling seed randomization reproduces the chosen seed's traffic pattern; a fixed held-out seed is rejected.

`ONLINE_STEPS` is still the total number of DDQN interactions, not the number of episodes or seconds. Conditions change at **episode/reset boundaries**, after saving the old transition. No reset observation is substituted for the preceding transition's next observation. The runner stays running while its traffic, counters and controller are reset with the new parameters. Camera layout, group order and safety timers retain the recorded contract.

The notebook prints each episode's seed, cap and rate bounds. It appends actual settings, run directory and initial node rates to `OUTPUT_DIR/live_episode_settings.jsonl`; the returned live history/training report includes the episodes. Each run's `environment.json`, `metadata.json`, and `spawn_rates.csv` record the actual cap and demand configuration/history. Rebuild `traffic_training` before using the new reset settings; the wrapper checks that they were applied.

The Colab-only edition stays an offline trainer. These live controls require the local Native runner.

## Live vehicle speed settings

The local notebook's **Title 3** includes:

- `ONLINE_SPEED_MEANS_M_S`: five mean desired speeds, ordered **Bike, Motorbike, Car, Truck, Bus**. Initial demonstration values are `4,7,6,4.5,4.5` m/s.
- `ONLINE_SPEED_STDDEVS_M_S`: five standard deviations in the same order. Zero gives a constant desired speed. Initial values are `0.6,1,1,0.7,0.7` m/s.
- `ONLINE_RANDOMIZE_SPEED`, `ONLINE_SPEED_FACTOR_MIN/MAX`: optional per-episode multiplication of both means and deviations. Defaults off; the factor range starts at 0.8-1.2. Base profiles are reused on each reset, preventing compounded scaling.
- `ONLINE_ROAD_SPEED_LIMIT_M_S`: **0** respects authored map limits. A positive value (0.1-50 m/s) overrides all road limits for live training and its saved scenario only; original map/network files are not edited.

Convert km/h to m/s by dividing by 3.6. Per-vehicle desired speeds are sampled from a clipped Gaussian (0.05-50 m/s); actual speeds still obey road limits and traffic dynamics. For example, a road limited to 8 m/s caps free flow near 28.8 km/h even if the desired-speed mean is higher.

Each episode logs requested base speeds, factor, effective speed profiles and road override. `vehicle_profiles.csv` records effective means/deviations, while `environment.json` and the saved network record the applied factor/road setup. The runner verifies updates before resetting; invalid speed parameters preserve the current episode. Camera features and safety timers keep their existing contracts.

CLI equivalents are `--online-speed-means`, `--online-speed-stds`, `--online-randomize-speed`, `--online-speed-factor-min/max`, and `--online-road-speed-limit`. The headless generator also accepts `--speed-mean-0` through `--speed-mean-4`, corresponding `--speed-std-N`, `--speed-factor`, and `--road-speed-limit`.

## Camera queue-change clocks

Schema-7 weights (`traffic_queue_cameras_v2`) receive a queue class and seconds since its last change for each camera. Eight cameras/four groups use 32 inputs. Both training notebooks infer this layout from dataset metadata; exported TorchScript and ONNX files embed the timing layout and camera mapping. The RL controller supplies current camera ages automatically and displays them beside each camera class. Its Tg, yellow, Tr, minimum-green and optional maximum-red rules still control legal actions.

A real camera adapter must track each classifier's most recent output and a monotonic change time independently: on a new class, record the current time; supply `now - changed_time` with that class. Start each camera at age zero and update the clock on every classifier observation, including changes between policy decisions. Do not use traffic-light phase age for queue age. New timing features require a newly trained model; older weights retain their original input width. See [recording fields and reset rules](TRAINING_DATA.md#queue-state-timing-and-stop-timers).

## Individual camera models

Schema-6 camera models receive one classification from every signal camera plus four state/timer values per group. Inputs are `camera_count + 4 * group_count`; eight cameras/four groups use 24 inputs. The RL controller displays every camera class. Weight metadata supplies the ordered camera IDs/groups, and enabling control checks the physical bindings. Both training notebooks and the CLI trainer size the model automatically. Record new data with **Training data → Separate queue class for each camera** to train these models; existing group-summary weights retain their original inputs. See [camera data](TRAINING_DATA.md#separate-camera-classifications).

## Group selection order for classification policies

Classification hold/request models support **free** and **fixed cyclic** group selection. Free order can jump to any queued red group. Fixed order can request only the next assigned group in numeric order, wrapping around; hold remains legal. The dataset's `group_order` selects the rule automatically in both notebooks and the CLI trainer. Exported weights carry this controller setting, which is restored on load. Changing the mode requires matching trained weights; datasets from different modes are kept separate. Older datasets/weights mean free order. All modes retain the single-green rule and full safety timers. See [Training data](TRAINING_DATA.md#fixed-or-free-group-selection) for recording controls and empty-group/maximum-red behavior.

## Configure the junction

Up to four physical signals belong to **two control groups**. Opposing approaches on the same axis are grouped automatically: horizontal OUT directions in group 1, vertical OUT directions in group 2. Change membership if the road geometry needs it. Every signal must be enabled and both groups must have a member. The group, rather than an individual light, is an RL agent.

Each physical signal has an upstream rectangle aligned with its controlled OUT direction. Default depth is 30 m; default width is its stop-line length. The UI shows rectangles, vehicle counts and densities on the map. Change depth/width before enabling control, using the same setup used in training.

Density is the sum of vehicle footprint area clipped to the rectangle divided by rectangle area, clamped to `[0,1]`. Only vehicles traveling in the signal's OUT direction count. IN-direction bodies do not contribute. Stationary vehicles retain their travel heading and count normally. This is an instantaneous footprint-area measure, not vehicle count, a rolling queue-detector percentage, or road-mask occupancy. The denominator includes the full rectangle, so fit it to the intended approach. Group density is total occupied area / total observation area across its signals, not the unweighted average of percentages. The simulator normally prevents overlapping bodies; overlapping diagnostic bodies can cause area to be counted twice before the clamp. Overlapping observation rectangles also sample vehicles independently.

Legacy density-v1 models receive exactly **two group densities**, ordered group 1 then group 2. The newer traffic-v2 contract and live training environment are documented in [Training data](TRAINING_DATA.md). `observeSignals` and `SignalTimingController` remain the density-v1 simulator-side API.

## Actions and synchronized timing

The policy chooses **two green durations**, each between **5 and 120 seconds**. Yellow is configured in the UI (1–10 s, default 3 s); all-red clearance is also configured there (0.5–10 s, default 1 s). A shared cycle is:

1. Group 1 green, then yellow, then all-red clearance.
2. Group 2 green, then yellow, then all-red clearance.

Each group's red time is derived from the other group's green/yellow and the two clearance periods. All signals in a group use the same timing and phase. IN/OUT direction, permission gates and detectors are preserved. Existing permissive red-turn rules still apply to vehicles, as they do with manual signals.

Enabling control first finishes a yellow guard and clearance. New green-duration actions are queued until the next common cycle boundary; they never truncate a current green/yellow interval. The decision interval is simulated time (default 5 s). The latest received action supplies the next cycle. Inference runs in a background worker, so UI/physics do not wait for it; if inference is slower than the decision interval, the last valid timings continue. Train against this delayed, cycle-boundary action behavior. The current controller is not a direct phase-switching action interface.

**Stop policy / restore manual timings** restores the original manual durations/offsets. A map/network/engine reset also stops policy timing. Load/inference errors stop policy control and restore manual timings. Editing lights is disabled during policy control. The loaded model can be enabled again after a reset; stale responses from an earlier control session are ignored.

## Policy files and model detection

### train (1).ipynb: embedded safety-mask weights

The newer notebook's `traffic_policy.pt` is supported by **Auto** and **DuelingDQN**. Its network adds a scalar `min_green_t` buffer and a tensor-based action mask to the earlier dueling model. The loader recognizes this signature and executes the exported mask directly: either group's yellow phase or positive Tr countdown permits only hold; an opposing switch is blocked until the active green reaches the model's minimum-green timer. Normalization and masking are not duplicated outside the model. Invalid negative/nonfinite minimum-green buffers are rejected for recognized TorchScript exports.

For `traffic_policy.onnx`, choose **DuelingDQN** (Auto also accepts the compatible joint DQN contract). The exported ONNX graph contains the same mask and normalization; `model_meta.json` is not required. The action indices and raw 28-feature ordering are unchanged. The earlier unmasked dueling and plain DQN exports remain supported.

Before enabling control, open **Training data → Hold / switch and final Tr** and match the notebook's configuration: **Tr 20 s, yellow 3 s, minimum green 5 s** in the supplied file. Tr and yellow durations are environment settings, not values encoded in this notebook's model metadata, so loading weights does not silently change the simulator's timers. Native signal timing still enforces the full yellow/all-red sequence independently of the policy output. Tests export the reference model from this notebook and check TorchScript/ONNX numerical parity, both groups' yellow/Tr interlocks, minimum-green boundaries, worker transport, and a full 20-second simulator clearance.

### train.ipynb: CQL followed by dueling Double-DQN

The supplied `train.ipynb` has a separate **DuelingDQN** implementation in **RL controller → Model family**. Load its exported **traffic_policy.pt** with **Auto** or **DuelingDQN**. Auto recognizes the notebook's exact default normalization buffers, 28 → 256 → 256 backbone (Linear/LayerNorm/SiLU), and separate 128-unit value/advantage heads. Inference executes the exported `V + A - mean(A)` computation directly; the app does not reconstruct or retrain the network.

The notebook's **traffic_policy.onnx** also works. Choose **DuelingDQN** to identify its training family explicitly. **Auto** accepts the shared `observation: [batch,28] → q_values: [batch,3]` contract as **DQN** because that tensor contract alone does not identify a dueling architecture; both selections use the same observation and action mapping. A standard `<weights-path>.json` sidecar or ONNX `traffic.algorithm` tag can explicitly identify `DuelingDQN` as well.

Both formats already contain normalization. Feed the native raw 28 traffic-v2 queue/phase/wait features unchanged. The notebook's sibling **model_meta.json** is informational and is not required for inference or applied a second time. Q-value index **0 requests group 0** (Group 1 in the UI), **1 requests group 1** (Group 2), and **2 holds**. Yellow, minimum green, maximum red and final all-red Tr remain handled by the shared native hold/request controller. Match the camera, queue cutoffs, group order and timing to the training data.

TorchScript needs `torch` and `numpy` in the selected interpreter; ONNX needs `onnxruntime` and `numpy`. The notebook is not executed by the loader. Compatibility checks use the reference network definition from the notebook and verify numerical agreement for exported TorchScript/ONNX, all three action choices, the C++ worker transport, and synchronized simulator lights. These checks validate inference integration rather than the performance of trained weights.

### Supplied Untitled0.ipynb training notebook

Load the notebook's **traffic_policy.pt** with **Model family: Auto**. The loader recognizes its normalization buffers and exact 28 → 128 → 128 → 3 network signature, selects DQN and traffic-v2 observations, and decodes Q-value indices as request group 0, request group 1, hold. No sidecar is needed. Normalization stays inside the model; the native 28 raw queue/phase/wait features are passed unchanged. Yellow, minimum green, maximum red and final all-red Tr remain enforced by the native hold controller. Set camera/group membership and timing in Training data to match your training run; group 0 in the notebook is Group 1 in the UI.

The notebook's ONNX contract is also recognized: one `observation` float input `[batch,28]` and one `q_values` output `[batch,3]`. Modern PyTorch exports may save weights in **traffic_policy.onnx.data**; keep it beside the ONNX file with that exact name. The Downloads export inspected on 2026-11-26 is missing that companion file; use its self-contained `.pt` instead.

The notebook trains partly in a surrogate environment whose phase transitions differ from the native safety controller. Successful loading verifies the inference contract, not traffic performance; evaluate the resulting policy in the native simulation. The notebook itself is not executed by the loader.

Supported inference formats:

- **ONNX `.onnx`**: graph and weights, executed on CPU by ONNX Runtime.
- **TorchScript `.pt`, `.pth`, `.torchscript`**: exported inference module loaded with `torch.jit.load` on CPU.

The model-family list includes **MAPPO, IPPO, QMIX, IDQN, DQN, DuelingDQN, MPLight, CoLight, PressLight, MA2C**. These names identify the policy's training family; they do not specify a unique neural architecture or checkpoint layout. No architecture is guessed or fabricated from the algorithm name. Export the trained inference actor/Q network, or a wrapper matching the contract below. A QMIX mixer is a training component; export the executable per-agent Q inference outputs, not just mixer weights.

Auto detection uses ONNX `traffic.algorithm` metadata, a `<weights-path>.json` sidecar's `algorithm`, or one unambiguous algorithm token in the filename (for example `ippo_actor.onnx`). If none identifies the family, the app opens **Choose policy model**. Explicit metadata conflicts are rejected. Manually choosing a family resolves identification, not input/output incompatibility.

Raw PyTorch `state_dict` files and arbitrary Python-pickled model objects are not loaded. They require the original training architecture and preprocessing; selecting MAPPO or another name alone cannot supply those. Export them from the training project first. Arbitrary framework-native HDF5/checkpoint directories are likewise not accepted.

No recurrent-state, critic-state or optimizer inputs are synthesized. The current contract is a stateless inference call; recurrent/graph implementations must export an appropriate trained adapter with exactly the supported inputs/outputs. Policies trained with queue lengths, phase states, larger traffic networks, different agent ordering, other density definitions or direct phase-switch actions require adaptation/retraining.

## Export contract

Default ONNX input:

```text
densities: float32 [1, 2] = [[group_1_density, group_2_density]]
```

Default output is one tensor of actual green seconds, shape `[2]`, `[1,2]`, or `[2,1]`. Output scaling belongs in the trained model/export wrapper. Nonfinite values and values outside `[5,120]` are rejected, not silently clamped. A sample input/output is validated on load before control can be enabled.

A sidecar changes names/layout/action decoding. For `junction.onnx`, save `junction.onnx.json`:

```json
{
  "schema": 1,
  "algorithm": "QMIX",
  "layout": "joint",
  "observation_input": "densities",
  "output": "q_values",
  "action_mode": "discrete_scores",
  "green_options": [5, 10, 15, 20, 30, 45, 60]
}
```

For `discrete_scores`, export logits/probabilities/Q values of shape `[2,K]` or `[1,2,K]`, with `K == len(green_options)`. Inference deterministically takes the argmax independently for each group and looks up the green duration. Supply the exact action table used in training. This is also suitable for discrete MAPPO/IPPO actors. `green_seconds` is the default action mode for an export that already returns durations.

Optional settings:

| Sidecar key | Behavior |
| --- | --- |
| `layout: "per_group"` | Densities and optional mask are `[2,1]` instead of `[1,2]`. |
| `mask_input: "active_groups"` | Extra float32 input matching the density shape. A configured enabled group is 1; absent is 0. Both must be present to enable the controller. |
| `adjacency_input: "adjacency"` | Extra float32 `[2,2]` input. Defaults to all ones (two mutually connected groups, including self links). |
| `adjacency: [[1,1],[1,1]]` | Explicit graph expected by an exported CoLight/graph adapter; inactive group rows/columns are masked. |
| `output: "name"` | Select one named ONNX output when the graph also exports critics, diagnostics, etc. |

TorchScript takes positional tensors in the order densities, optional mask, optional adjacency, and returns one tensor with the same output contract. It uses the same sidecar options except ONNX input/output names. Use a wrapper if the trained network returns tuples/distributions or requires a larger training state. The same shared network can run on two local observations via `per_group`, or an export can package both agents' separate weights into a joint two-output module.

For a trained actor that already follows this contract, an ONNX export in its training project can look like:

```python
actor.eval()
torch.onnx.export(
    actor, torch.zeros(1, 2), "junction.onnx",
    input_names=["densities"], output_names=["green_seconds"],
    opset_version=17,
)
# Or: torch.jit.trace(actor, torch.zeros(1, 2)).save("junction.pt")
```

The snippet exports an existing trained actor; it does not construct or train one. Use the model's actual dtype, normalization and action table during training/export.

## Runtime setup and validation

Use a Python version supported by the chosen inference runtime (the configured workspace environment uses Python 3.13):

```powershell
python3.13 -m venv .venv-rl313
.\.venv-rl313\Scripts\python.exe -m pip install -r requirements-rl.txt
# Optional TorchScript:
.\.venv-rl313\Scripts\python.exe -m pip install torch
```

Choose another interpreter under **RL controller → Load policy → Python runtime** if needed. CPU inference is isolated in a persistent subprocess. The app does not execute a shell command or unpickle raw checkpoints when loading weights. A worker failure, malformed response or 30-second timeout disables control with an error message.

For export/transport tests, additionally install `onnx`, then build:

```powershell
cmake --build build --target traffic_ui signal_learning_tests policy_runtime_tests sumo_ui_smoke -j 4
.\.venv-rl313\Scripts\python.exe tests/PolicyWorkerTests.py
ctest --test-dir build -R "signal_learning|policy_worker|editor_tools_and_manual" --output-on-failure
```

Tests generate small synthetic policies in temporary directories; these are inference fixtures, not trained traffic policies. Tests cover real exported ONNX execution for all family identifiers, model-selection fallback, action tables, shape/NaN failures, native process transport, and the UI-to-policy-to-synchronized-lights path. Timing tests check two-group exclusion, paired phases, clearance and manual restoration. Density tests check body clipping, area weighting and IN-direction exclusion.

References: [ONNX Runtime inference API](https://onnxruntime.ai/docs/api/python/api_summary.html), [PyTorch model saving/loading](https://docs.pytorch.org/tutorials/beginner/saving_loading_models.html).

## train (3).ipynb exports

Open `build/traffic_max_red.exe`, select **RL controller**, leave the
model family on **Auto** (or select **DuelingDQN**) and load `traffic_policy.pt`
or `traffic_policy.onnx`. This works with renamed downloads too. Assign the same
number and meaning of signal groups as in training, then enable policy control.

The notebook's current code and saved execution outputs describe different models:

| Export | Four-group inputs | Preserved behavior |
| --- | --- | --- |
| Current classifier network | 20 (5/group) | Embedded `obs_scale`, clamping and Tg/yellow/Tr/minimum-green mask |
| Saved earlier dueling run | 56 (14/group) | Embedded `obs_mean`/`obs_std`, original feature order and safety mask |

TorchScript detection supports variable-width and variable-depth classifier trunks,
including the `256 -> 256 -> 128` trunk in `traffic_policy (7).pt`, as well as
the original `128 -> 128` export. It checks layer connectivity, head dimensions,
finite weights and valid normalization/timer buffers. ONNX detection uses its raw `observation` input and
`q_values` output dimensions. Input vectors are sent in their original order;
normalization remains inside the exported network. The 56-input path uses the
legacy schema-3 group features, not a padded classifier observation. Requests
remain subject to the C++ queue-aware mask, maximum-red relief and full Tg,
yellow and Tr pipeline. The current classifier contract uses the existing V5
transport; variable-size legacy groups use V3 transport.

Keep the matching `model_meta.json` beside the weights if it was exported. Group,
input and action dimensions must agree. Known timers are restored; missing values
keep the app's configured settings. A TorchScript minimum-green buffer can be
read directly. The UI shows detected group/input counts and a reminder when
metadata is incomplete. Confirm **Tg, yellow, Tr, minimum green, maximum red,
camera range and queue cutoffs** in Training data before using such an export.
Do not copy an unrelated export's metadata into the folder.

### Corrected export helper

The supplied notebook writes both model files before its metadata block. That
block still references `profiles[0].tr_duration` and `obs_mean`/`obs_std`; the
current classifier uses a metadata dictionary and `obs_scale` instead. Already
written model files can load without that metadata. For future runs, replace the
export cell with the helper below (make `scripts/export_notebook_weights.py`
available in the notebook's Python path):

```python
from export_notebook_weights import export_notebook_weights
result = export_notebook_weights(
    q_net, data["meta"], cfg.output_dir, data["obs"][:16]
)
print(result)
```

The helper supports both model layouts, saves TorchScript/ONNX and a corrected
`model_meta.json`, preserves actual normalization buffers, and checks numerical
parity. When complete timing/camera metadata is supplied, it also creates a
portable `.json` sidecar beside each model and embeds that contract directly into
both formats. Keep sidecars when sharing an editable deployment configuration.
No notebook training or Colab cells are executed by the
simulator when loading a model.

## train 1232026.ipynb and camera calibration

Both notebook editions support optional maximum red. Session metadata records
`max_red_enabled: false` / `max_red_s: 0` when deadline switching is disabled.
Training preserves that contract in both weight formats and rejects mixed modes;
the 20-input four-group layout does not change. Loading known metadata restores
the Training data toggle, and edits afterward survive enabling/restarting control.
See [optional maximum red](TRAINING_DATA.md#optional-maximum-red-switching).

For Google Colab only, use [train 1232026 colab.ipynb](../training%20script/train%201232026%20colab.ipynb).
It includes all Python training/export helpers, mounts Google Drive, selects an
available GPU, and downloads a ZIP of verified weights and calibration metadata.
Set `ROOT_DIR` to the indexed dataset folder containing `transitions.jsonl` and
the per-session metadata folders; the default output folder is `output_colab`.
This separate edition performs offline CQL training only and needs no local
simulator or repository checkout. The original notebook is preserved.

The updated [notebook](../training%20script/train%201232026.ipynb) is self-contained
for Colab and local execution. Set the indexed dataset/output folders and run
cells in order. It reads actual group counts, camera range/cutoffs and Tg/yellow/Tr,
minimum green and maximum red from each session's metadata. Missing calibration
and mixed contracts are rejected. Timer overrides require a matching regenerated
dataset, rather than training on transitions produced by different rules.

The loader reads the combined file once, checks duplicate contents, validates
complete episode boundaries before excluding forced-switch rows, and rejects
illegal actions instead of relabelling them. Stage 1 intersects the network mask
with both recorded action masks, discounts by `gamma ** duration_s`, and bootstraps
time-limit truncations while stopping at genuine termination. Seeds are kept
entirely within one split; two seeds support validation and three or more also
reserve a test set. Reward scaling uses training rows only. The best validation
checkpoint is restored before export. TD loss and action counts are diagnostics;
use **Testing** for a held-out fixed-time/RL comparison.

`ONLINE_STEPS = 0` keeps the notebook usable in Colab. Optional live Double-DQN
exposes `ONLINE_DURATION` in **Title 3 → Configuration** (default 600 simulated
seconds per episode). `ONLINE_STEPS` counts environment steps across episode resets.
Live fine-tuning
requires a local checkout, built `traffic_training` runner and matching
map/nodes/signals paths. It uses actual C++ dynamics and new seeds, keeps held-out
seeds out of replay, and excludes automatic forced-switch outcomes from voluntary
action updates. The controller continues enforcing maximum red and full timers.
The previous class-only surrogate is not used for deployment fine-tuning.

Export writes `traffic_policy.pt`, `traffic_policy.onnx`, their sidecars,
`model_meta.json`, `training_report.json` and `traffic_policy_bundle.zip`.
The TorchScript extra file `traffic_policy.json` and ONNX `traffic.policy` metadata
carry the deployment contract inside each weight. Renaming or copying just the
weight preserves its camera calibration. A complete embedded contract takes
precedence over unrelated sibling `model_meta.json`; an explicit matching sidecar
may override controller settings. Both formats are checked against PyTorch on
observed states and queued/empty/Tg/yellow/Tr/minimum-green probes. Hidden layer
widths/depth and group counts remain configurable within the supported contract.

In **RL controller → Camera calibration for loaded policy**:

- Edit camera range, short cutoff and moderate cutoff before enabling control.
  These are shared with Training data and are preserved on start/restart and in tests.
  Grouped policy observation areas display this same range; linked-light refreshes
  preserve edited widths instead of rebuilding default regions.
- **Use camera settings from weights** applies the complete model calibration once.
- **Use camera settings on load** opts into automatic restoration on future loads;
  it is off by default, so older metadata cannot silently reset your camera.

Queue-class model parameters and `obs_scale` cannot identify physical camera metres:
the same class codes can come from different ROI sizes. Older exports without
calibration keep the configured camera; use their training metadata or enter the
known physical range and cutoffs manually. Changing these values changes the
meaning of queue classes, so match the deployment camera ROI and validate the result.

Helper implementations live in `scripts/classification_notebook.py` and
`scripts/export_notebook_weights.py`. After editing them, run
`python scripts/sync_classification_notebook.py` to refresh the notebook's embedded
copies. `classification_notebook` tests execute its cells with a tiny dataset,
briefly fine-tune against C++, load renamed standalone exports, and verify UI
camera persistence and the full safety pipeline in Native/SUMO paired tests.


## Checking persistent Hold preference in live traffic

`evaluate_traffic_policy.py` supports group-summary, individual-camera and timed-camera weights. Camera models restore their trained group mapping and require matching signal IDs. Use `--max-vehicles`, `--min-rate`, `--max-rate`, `--zero-probability`, and `--rate-change-min/max` to control the compared demand; both controllers use the same seed and conditions. Outputs include switch requests, voluntary holds, throughput and camera-observed stopped time. The `fixed_green` baseline gives a green group its configured service time, then requests the next eligible queued red group; it retains the full Tg/yellow/Tr sequence.

The local notebook also records `live.validation_before_live` and `live.validation_after_live`, including choice-state TD and voluntary hold rates. These distinguish an offline policy's existing bias from a regression during live DDQN. Neither checkpoint selection nor final weights are changed automatically by these diagnostics. Compare traffic rollouts before choosing a policy; a reduction in Hold frequency alone is not a performance measure.


## Built-in long-wait objective and last-green clock

Schema-8 models receive `time_since_green_s` for every group. The clock resets on each entry into green and then increases until the next entry, including time spent green. Camera models (`traffic_queue_cameras_v3`) use 2C + 5G inputs; group summaries (`traffic_queue_class_v2`) use 6G. Eight cameras/four groups use 36 inputs. These models are trained with the automatic excessive-current-wait penalty described in the [dataset guide](TRAINING_DATA.md#built-in-maximum-wait-penalty-and-green-history).

The Training data and RL controller panels display the current maximum stop timer, current extra penalty rate and group green-history clocks. A real controller can maintain these group clocks from its own green activation events. Simulator per-vehicle wait timers are used for the training reward, preserving classifier-only deployment inputs. New weights embed their reward profile and observation layout; old weights retain their previous layout. Regenerate data and retrain to use the new objective and clock inputs.


## Late green selection contract

New `traffic_queue_cameras_v4` / `traffic_queue_class_v3` weights use `controller_mode: late_green_v1` and worker protocol V9. The input widths and group-index actions are unchanged. A request made on green starts the complete safety sequence; it is not the final destination. At completed all-red clearance, the policy receives a fresh observation and a mask requiring a green group selection. The target's zero Tr marker identifies this decision. Active Tr timers remain strictly positive until the controller actually reaches the selection stage. An all-empty decision has one fallback; it cannot Hold all-red indefinitely. Fixed rotation and maximum-red interventions preserve their required target.

The worker, embedded network masks and native controller agree on eligibility. UI inference pauses simulated time at the selection boundary, avoiding additional simulated delay from worker latency. Stale replies of another decision kind are ignored. Older weights retain V5–V8 committed-phase control. To initialize the new decision rules from old learned parameters, use the local notebook's `RESUME_WEIGHTS` workflow and fine-tune before exporting; editing a sidecar cannot convert an old inference graph.

New late-selection graphs retain signed inactive timer values in the network input (`input_preprocessing: signed_timers_v1`), so an inactive Tr value of -1 is distinguishable from the completed-clearance marker 0. This keeps the pending/fallback group visible without adding inputs. Older graphs retain their original nonnegative clamping.

The loader also accepts `clamped_signed_timers_v1` exports. These graphs cap
elapsed timers while retaining the signed inactive markers; their clamping is
embedded in the ONNX/TorchScript model. Load the existing weights again after
updating the policy worker; retraining or changing the metadata is unnecessary.
Nonnegative-only preprocessing remains incompatible with late green selection.
<<<<<<< HEAD
<<<<<<< HEAD
=======
=======
>>>>>>> origin/kma_only_branch

Optional `selection_policy` metadata applies a narrower service mask while
retaining Native safety eligibility. Separate no-repeat and oldest-first exports
are described in [group-selection solutions](GROUP_SELECTION_SOLUTIONS.md).
Their constraints are embedded in the model and checked against sidecar metadata;
ordinary exports retain their original behavior.
<<<<<<< HEAD
>>>>>>> origin/kma_only_branch
=======
>>>>>>> origin/kma_only_branch

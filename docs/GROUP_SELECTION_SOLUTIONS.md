# Alternative group-selection scripts

These are separate Native experiments and wrappers. They leave the existing
training notebooks and original policy files intact. Start with the oldest-first
wrapper when testing the current trained model, then use the many-group trainer
for a new model with more assigned groups.

All alternatives keep the complete **Tg → yellow → Tr**, minimum green, Native
maximum-red guard and recorded physical reward. They restrict choices after
safety eligibility has been computed; they never turn a light green directly.

## The three alternatives

| Alternative | Training script | Existing-policy wrapper | Behavior |
| --- | --- | --- | --- |
| No repeat | `scripts/train_no_repeat.py` | `scripts/wrap_no_repeat_policy.py` | After clearance, exclude the previous green whenever another eligible group has a nonempty camera queue. Retain the model's ranking among the remaining groups. |
| Oldest first | `scripts/train_oldest_first.py` | `scripts/wrap_oldest_first_policy.py` | Apply no-repeat, then serve the queued group with the longest time since its last green started. At an eligible green decision, request service when that gap reaches `--service-gap` (default 60 seconds). |
| Many groups | `scripts/train_many_groups.py` | Use either wrapper with an existing matching many-group model | Train shared camera/group encoders and heads with pooled group context instead of all-to-all group attention, plus oldest-first service. |

If only the previous group has traffic, it may receive green again. If every
queue disappears, Native's existing deterministic clearance fallback remains.
During startup, equal green-history clocks do not imply a known previous green.
The raw history clocks identify the most recently served group; neural timer
clamping does not erase that information.

No-repeat alone cannot prevent groups 1 and 2 from alternating while group 3
waits. Oldest-first addresses that case. Its age is **time since green started**,
an existing controller input, not a privileged vehicle-wait measurement. Tied
oldest groups retain the model's ranking. The 60-second value triggers a service
request; safety intervals and earlier service make it a scheduling preference,
not a promise that every red interval finishes within 60 seconds.

## Use the current weights immediately

Run these commands in PowerShell from the project root. Each output folder must
be new and empty. Both wrappers support current Native camera-v4, free-order,
late-selection ONNX or TorchScript exports, including clamped signed timers.

```powershell
.\.venv-rl313\Scripts\python.exe scripts/wrap_no_repeat_policy.py "C:/Users/Uokbr/Downloads/output/traffic_policy.onnx" --output build/group-selection/no-repeat

.\.venv-rl313\Scripts\python.exe scripts/wrap_oldest_first_policy.py "C:/Users/Uokbr/Downloads/output/traffic_policy.onnx" --output build/group-selection/oldest-first --service-gap 60
```

For TorchScript, substitute the original `traffic_policy.pt`. The resulting
folder contains a new file in the same format, a matching metadata sidecar and
`wrapper_report.json`. Load the new `traffic_policy.onnx` or `.pt` in the app's RL
controller with Model family **Auto**, check the groups, and enable control.
Use the original weights as the source for each alternative, rather than stacking
wrappers. ONNX graph wrapping expects the current opset-17 Native export with one
observation input and one Q-score output.

The wrapper embeds its rule in the inference graph and metadata. It keeps the
learned network's original weights. Export checks compare batched inference and
actual actions, including timer locks, normal green, fresh selection, all-empty
fallback and long raw history clocks. The app applies the same restriction to
its supplied Native action mask. Conflicting sidecar rules are rejected.

Ready-to-load copies created for the current two-group/four-camera model are:

* `build/group-selection/current-no-repeat/traffic_policy.onnx`
* `build/group-selection/current-oldest-first/traffic_policy.onnx`

These files are local build artifacts. Recreate them with the commands above
when sharing the repository or changing the original policy.

## Train independent models

`configs/group_selection_4_way.json` selects the current four-camera/two-group
scenario and its **0.08 meters/pixel** scale. Unspecified values use the documented
fresh Native trainer defaults. The sample enables the existing 120-second
maximum-red guard. Edit these settings for another scenario before training.

```powershell
# Quick configuration/layout check; no training job.
.\.venv-rl313\Scripts\python.exe scripts/train_no_repeat.py --config configs/group_selection_4_way.json --output build/group-selection/preflight --preflight-only

# Choose one experiment, each with a separate output folder.
.\.venv-rl313\Scripts\python.exe scripts/train_no_repeat.py --config configs/group_selection_4_way.json --output build/group-selection/train-no-repeat

.\.venv-rl313\Scripts\python.exe scripts/train_oldest_first.py --config configs/group_selection_4_way.json --output build/group-selection/train-oldest --service-gap 60

.\.venv-rl313\Scripts\python.exe scripts/train_many_groups.py --config configs/group_selection_4_way.json --output build/group-selection/train-many --service-gap 60
```

These commands run fresh Native baselines, demonstrations, optional CQL warm
start, DDQN, held-out validation and final testing. The default 60,000-decision
budget is a full training job. It is not run by export or preflight. To list all
editable settings as JSON before starting:

```powershell
.\.venv-rl313\Scripts\python.exe scripts/train_many_groups.py --write-config configs/my-group-training.json
```

Configuration sections are `paths`, `signals`, `traffic`, `learning` and
`evaluation`. For example, add a `learning` section with `total_decisions`,
`demonstration_episodes`, `cql_epochs` and `device`. The descriptions and workflow
are in [the fresh Native training guide](NATIVE_TRAINING_12102026.md).

Exploration, demonstrations, replay masks, DDQN targets, validation and exported
inference use the same service restriction. Native's original safety mask is
still checked independently on each state. Rewards and the full elapsed-time
cost traces stay unchanged. Raw recordings retain the original Native safety
mask, while learning replay also records the narrower service eligibility.

These experiments collect fresh traffic. Leave `paths.dataset_dir` empty;
earlier datasets can contain actions forbidden by the new service rule. Existing
weights can be used immediately through the wrappers. Resume a new experiment
with `--resume <its output folder>/training_state.pt`, the same script, configuration
and `--service-gap`. Optimizer, replay, priorities and RNG state are preserved.
Checkpoints from a different rule or architecture are rejected.

At completion, load `export/traffic_policy.pt` or `export/traffic_policy.onnx`.
Validation also saves `best_policy/` and the full resumable `training_state.pt`.
Inspect the held-out physical traffic metrics and cyclic comparison; neither a
lower training loss nor these constraints establishes better throughput.

## More signals and groups

The current Native contract supports **2–64 groups and up to 1024 cameras**.
Multiple lights can share a compatible service group. `paths.groups` supplies a
zero-based group per signal in ascending signal-ID order. Every trained group
needs at least one mapped camera. Update map/nodes/signals, scale, camera ranges
and this mapping together.

The many-group model shares learned encoders/heads across all groups and pools
group context linearly in the group count. It removes the G-by-G attention
matrix; the existing camera-to-group binding buffer is still retained and
validated. Parameter counts do not grow with G. The exports bind the exact
camera layout and input width **2*C + 5*G**: eight cameras/four groups use 36,
64 cameras/64 groups use 448. An old two-group dense model cannot be expanded to
64 groups by wrapping it; train a model for the new layout.

All 64 groups still share one globally exclusive green allocation in the
current controller. This is not a multi-junction concurrent controller. Separate
independent junctions need a separate scheduling design. With many competing
groups, account for clearance overhead and service time when setting deadlines:
a full round is at least approximately
`G * (minimum green + Tg + yellow + Tr)` when every group is served. A service-gap
or maximum-red setting shorter than available capacity cannot create that
capacity or bypass safety intervals.

The regression suite checks rule parity, queue-empty exceptions, timer locks,
raw ages, exploration, replay/targets, checkpoint isolation, Native rollouts,
TorchScript/ONNX wrapping and synthetic 64-group deployment. Physical Native
fixtures use bounded small layouts; these checks do not measure the throughput
of a real 64-group road network.

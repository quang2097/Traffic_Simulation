# Practical RL signal control and Tg

New app recordings default to **schema 6 / `traffic_queue_cameras_v1`**, retaining every camera queue class. Use `--observation-schema cameras` for equivalent headless recording. [Separate camera inputs and migration](TRAINING_DATA.md#separate-camera-classifications). The schema-5 group-summary workflow below remains supported.
Use `build/traffic_classification.exe`, **Training data**, or the commands below.
The old 14-feature format and existing weights remain available explicitly.

## Controller contract

An accepted change follows this sequence in simulation time:

```mermaid
flowchart LR
    G[Green / minimum service] -->|Eligible request or maximum-red threshold| TG[Remain green for full Tg]
    TG --> Y[Yellow]
    Y --> TR[All groups red for full Tr]
    TR --> N[Requested group green / minimum service]
```

**Tg defaults to 5 seconds and is configurable from 0 to 120 seconds.**
Edit **Tg countdown (s)** in **Traffic lights → Timing** or near the top of
**Training data → Hold / switch and final Tr**. These RL/training controls edit the same shared value.
For normal fixed-time rotations, set **Tg: green countdown before yellow (s)**
in **Traffic lights → Linked light groups → Fixed-time group rotation**, then
click **Apply fixed-time rotation** or **Apply individual group times**. Stop active
RL control/recording before editing. Loading practical weights supplies their Tg
default; a later edit is used when policy control starts.

Tg starts when a switch is accepted, after minimum green is satisfied. Minimum
green and Tg have separate jobs: minimum green protects initial service; Tg is
the committed countdown before green ends. During Tg, yellow and Tr, further
requests are ignored; they cannot restart a timer, change the committed target
or release green early. Maximum-red relief uses the same sequence and cannot
bypass Tg or clearance. The red threshold begins relief; actual red may extend
by Tg + yellow + Tr. Late physics updates can lengthen an interval, never shorten
mandatory clearance. Pausing does not advance any clock. Startup clears existing
greens through yellow and full Tr; already-red signals remain red during this guard.

Choose the red threshold for the number of occupied groups and their mandatory
service times. An infeasible threshold makes forced rotation dominate and leaves
few choices for the agent; inspect `forced_switch` and `decision` coverage when
reviewing a dataset.

For legacy density policies that select complete green durations, Tg is appended
to each selected green before yellow. Queue/request policies use the state machine
above. Fixed-time group rotations use their saved per-light Tg: each group runs
its base Green time, stays green for full Tg, runs Yellow, then all groups remain
red for full Tr. A base Green of 6 s, Tg 5 s, Yellow 2 s and Tr 3 s gives a
16 s slot per group (64 s for four occupied groups). Both apply buttons include
Tg; lights joining an active rotation inherit its timing. Save the `.signals`
companion to preserve Tg (format 8). Older formats load with fixed-time Tg 0
to preserve their prior schedules.

## Five inputs per group

| Index | Input | Meaning |
| --- | --- | --- |
| 0 | `queue_code` | Image-classifier result: none 0, short 1, moderate 2, long 3 |
| 1 | `phase` | Red 0, yellow 1, green 2; unused group -1 |
| 2 | `phase_age_s` | Controller time since the actual phase changed |
| 3 | `tr_remaining_s` | Target group's clearance countdown; -1 when inactive |
| 4 | `tg_remaining_s` | Current green's committed countdown; -1 when inactive |

Four groups supply **20 inputs** and have five control actions: request group
0/1/2/3, or hold (4). Queue codes are input classes, separate from these actions.
Group slots support 2–64 groups. Keep group meanings/order consistent between
recording, training and deployment.

A moving vehicle that has not joined a stopped queue has `queue_code = 0`.
Counts, flow, occupancy, measured queue metres and wait histories remain diagnostic
CSV fields and simulator reward measurements. They are excluded from the model's
observation vector. The deployed policy needs classifier output and controller
clocks; it does not need a vehicle detector or flow tracker.

### Camera calibration and saved settings

New recordings default to **50 m** upstream, **short <= 15 m**, **moderate <= 35 m**,
and **long > 35 m**. The settings remain configurable; require
`0 < short_limit < moderate_limit < camera_range` so all classes are reachable.
The Training data panel includes **50 m camera: short 15 m / moderate 35 m**
and **25 m camera: short 10 m / moderate 20 m** presets. Choose the one matching
your physical camera ROI, or enter matching custom values such as a 40 m range.

Every recording writes the same range and cutoffs into `metadata.json` and both
signal snapshots. `camera_groups.csv` records that same range per signal. Signal
format 9 adds explicitly named `camera_range_m`, `short_limit_m` and
`moderate_limit_m` fields. Formats 1–8 still load. The older numeric `50` beside
`queueWindowSeconds` is **queue detector occupancy percent**, not camera distance;
that detector setting remains independent. Snapshots do not overwrite the source
map/network files.

The model sidecar includes camera range and both class cutoffs; the app restores
all three when loading the model. Use the same physical camera framing and class
label definitions when preparing the real image classifier.

## Transitions and reward

Metadata explicitly records `mandatory_timer_order: ["Tg", "yellow", "Tr"]` and
`locked_action_rule: "hold_only"`, alongside `Tg_s` and `Tr_s`. Both countdowns
are recorded in CSVs and the five-feature observation vector. They are enforced
by the simulator and action masks, rather than depending on a learned penalty.

Legal `action_mask` / `next_action_mask` arrays have N+1 entries and always permit
hold. Empty slots, mandatory minimum service and committed transitions cannot be
switched. A voluntary request additionally requires **`phase == 0` (red) and
`queue_code > 0`** for its target group. No vehicle counts or occupancy are used.
All-empty approaches therefore have `[0, 0, 0, 0, 1]` for four groups: hold only.
`action_mask` and `next_action_mask` both use this rule. The C++ recorder/runtime,
exported network and policy worker enforce it. The notebook's
`TrafficQNetwork.compute_action_mask` applies the same queue/phase restriction.

Maximum-red relief remains an automatic safety-controller transition. It can
serve an empty red group despite its voluntary mask, through the full Tg, yellow
and Tr sequence. Such events remain flagged `forced_switch: true` and are excluded
from Stage 1 CQL. Masking empty queues does not postpone or disable that relief.

The nominal decision interval is **1 second**. An action that starts Tg is advanced
through Tg, yellow, Tr and the next group's minimum service before control returns.
The UI recorder follows the same rule. Costs accumulated during those locked
periods stay in the original transition. One initial guard transition and a final
partial transition may have locked observations; the data does not contain one
separate "agent decision" row for every mandatory clearance tick.

The practical reward is negative **camera-visible stopped-vehicle seconds**, minus
**0.5 per actual switch** by default. It uses the integral of visible stopped counts,
not per-vehicle exact wait histories. Per-group rewards sum to the global reward.
Longer waiting and repeated unnecessary switches therefore both incur costs.
The safety controller, not the learned reward, enforces conflict and timing rules.

Rows include `duration_s`, `decision`, masks, `terminated`, `truncated`, and legacy
`done` as an episode-boundary flag. A recording time limit or manual close is a
truncation, not an absorbing terminal state. The Python practical environment
returns `(observation, rewards, terminated, truncated, info)`. Stop/reset when
either end flag is true. The trainer uses `gamma_per_second ** duration_s` for
continuation values and bootstraps through truncation. See the
[Gymnasium explanation of time limits](https://gymnasium.farama.org/tutorials/gymnasium_basics/handling_time_limits/).
SUMO likewise separates green control and intermediate phases in its
[traffic-light documentation](https://sumo.dlr.de/docs/Simulation/Traffic_Lights.html).

## Stage 1 and forced safety interventions

The raw dataset retains `forced_switch: true` transitions, including their actual
rewards, durations, switches and ending group. Before Stage 1 CQL, the trainer
separates these rows and excludes them from normalization, seed splitting,
training and held-out TD validation. It reports the eligible/excluded counts in
`training_report.json`; the audit reports those counts and eligible seeds too.
Missing or nonboolean flags in schema-5 data are rejected.

For example, a 52→92 s row containing both the requested switch and an automatic
max-red switch is excluded as one complete transition. Its reward is not split
or relabeled, and neighboring transitions are not joined across the removed row.
Their original observations, durations, action masks and end flags are preserved.
Complete raw episodes are validated before filtering. There must still be usable
non-forced transitions from at least two seeds for the training/held-out split.

When maximum-red enforcement is enabled, `max_red_s` remains active at its
configured value (including 60 s). Disable it in **Training data → Hold / switch
and final Tr** or set `--max-red 0`; datasets/exports record `max_red_enabled:
false` and a zero threshold. Enabled/disabled contracts train separately. The
full Tg/yellow/Tr sequence remains mandatory in both modes. Optional Stage 2 live Double-DQN runs against
that same safety controller and counts its newly observed forced transitions
separately. Original recorded safety events remain available for inspection.

Both `practical-training.ipynb` and the legacy `train.ipynb` loader at `#@title 3`
apply this exclusion to offline learning. The legacy notebook still expects its
28-input format; use the practical notebook for new 20-input/four-group data.

## Record, train and export

Keep the supplied map/network/signals together and assign all lane exits first.
For a four-signal example, use `--groups 0,1,2,3`; omit this flag to use saved groups.

```powershell
.\build\traffic_training.exe --map path/map.png --nodes path/network.nodes --signals path/network.nodes.signals --output build/classification-data --episodes 30 --duration 1200 --seed 100 --groups 0,1,2,3 --tg 8 --min-green 8 --yellow 3 --tr 8 --max-red 60 --decision-interval 1 --camera-range 50 --short-limit 15 --moderate-limit 35 --min-rate 0.5 --max-rate 2.5 --rate-change-min 15 --rate-change-max 45 --zero-probability 0.02 --switch-penalty 0.5

.\.venv-rl313\Scripts\python.exe scripts/train_traffic_policy.py build/classification-data --groups 4 --output build/practical-policy --updates 10000
```

Install training dependencies with `python -m pip install -r requirements-training.txt`.

The trainer reads the **combined root JSONL once**, validates the schema and timing
contract, splits whole simulation seeds into training and validation sets, fits
normalization only on training rows, and runs conservative Q-learning with masked
Double-DQN targets. At least two distinct seeds are required. Use more seeds,
demand levels, quiet periods, vehicle mixes and representative maps than this
minimum. Multiple group counts must be selected explicitly with `--groups N`;
different timing/camera/reward contracts must be trained separately.

Training augmentation simulates adjacent queue-class mistakes (10% probability)
and class dropout (2%), preserving integer classes 0–3. These are optional
starting assumptions; calibrate error rates to your classifier's measured confusion.
Signal states and timers stay exact. Augmented observations can only narrow the
recorded legal masks, and the logged requested group's queue presence is preserved
so its training action remains legal. Next-state masks are recomputed after noise.
The same augmentation is
available with `TrafficLightEnv(..., sensor_noise=True)`. Raw recordings stay
unchanged. `--no-sensor-noise` disables trainer augmentation.

The example above explicitly selects the recommended 8 s Tg / 3 s yellow / 8 s Tr
and 8 s minimum-green contract; application timer defaults are unchanged. Choose
the contract for your junction, then keep it consistent across episodes. Higher
demand varies independently by source to cover congested and quieter approaches.
Thirty consecutive seeds generate thirty separate, reproducible episodes.

Before training, audit class coverage and episode/camera consistency:

```powershell
.\.venv-rl313\Scripts\python.exe scripts/audit_traffic_dataset.py build/classification-data
```

The audit reports per-class frequencies, seeds, sessions and missing classes.
If a class is missing, collect longer or adjust demand/maps before relying on a
model to handle that class. The loader requires consistent `session_id` in per-run
and combined files, rejects repeated/interleaved episodes and invalid durations,
and verifies camera settings across the saved files. Read the combined file once.

The audit also identifies unindexed copies such as `transitions (1).jsonl` by
comparing parsed contents against canonical files, ignoring only `session_id`.
`--quarantine-duplicates` moves proven copies into `.duplicate-archive` under the
dataset, retaining a recoverable copy. Canonical combined/per-run files and
nonidentical files are preserved. The trainer does not recursively merge copies.

Live episodes now randomize their vehicle cap and traffic seed by default. Configure `--online-min-vehicles` / `--online-max-vehicles`, `--online-seed`, `--online-min-rate` / `--online-max-rate`, `--online-rate-change-min` / `--online-rate-change-max`, and `--online-zero-probability`. Use `--no-online-randomize-max-vehicles` or `--no-online-randomize-seed` for fixed settings. The notebook exposes equivalent controls in Title 3. Actual settings are logged per reset; see [live DDQN episode controls](RL_CONTROLLER.md#randomized-live-ddqn-episodes).

For optional online fine-tuning, add `--online-steps 5000 --map ... --nodes ...
--signals ... --camera-groups 0,1,2,3` to the training command. This uses the actual
C++ Native environment with the dataset's timers/camera contract. Set
`--online-duration` (default 600 s) and `--online-max-vehicles` (default 500)
to bound each live episode. Forced rotation under a tight maximum-red rule can
coalesce most of an episode into one environment step. It does not
substitute a hand-written queue surrogate. Fine-tuning seeds are kept separate
from the offline validation seeds. The notebook
`training script/practical-training.ipynb` wraps the same workflow.

Outputs are `traffic_policy.pt`, `traffic_policy.onnx`, a `.json` sidecar beside
**each** model, and `training_report.json`. Normalization is inside both models.
ONNX/PyTorch parity is checked before export completes. Keep sidecars with weights:
the app uses them to restore Tg defaults, Tr, yellow, minimum green, red threshold,
decision interval, camera range, class cutoffs, feature order and group count. An edited Tg is
shared between the two UI sections and takes effect on the next control run.
Action masks are applied again outside the network before the authoritative
controller accepts a request.

## Evaluate before adopting weights

```powershell
.\.venv-rl313\Scripts\python.exe scripts/evaluate_traffic_policy.py build/practical-policy/traffic_policy.onnx --map path/map.png --nodes path/network.nodes --signals path/network.nodes.signals --groups 0,1,2,3 --seeds 10001,10002,10003 --duration 600 --output build/practical-evaluation
```

This compares the model with demand-aware fixed-green service (15 seconds by
default), under the same camera/timing safety rules. Its CSV reports throughput,
completed trips, observed delay, mean/max stopped time, offered/inserted demand,
active traffic and collisions. Evaluation seeds must not overlap offline training
seeds. A lower held-out TD loss alone does not demonstrate better traffic control.
Use representative held-out demand and scenarios; inspect per-group starvation
and congestion as well as aggregate performance. These tools support evaluation
in a practical traffic **simulation**; they do not establish field readiness.

## Existing datasets, notebooks and Gemini's feedback

`--observation-schema legacy` retains the 14-feature order and schema 2/3. The UI
has the equivalent practical-observations checkbox. Tg is still enforced and
recorded in metadata/CSVs. Set `--tg 0` only when reproducing an old timing contract.
Existing notebook and eight-feature schema-4 weights continue to load through
their original observation/wire contracts. New classifier-only models use schema 5
and need new recordings and retraining. Do not reshape or pad older observations
into 20-input data: queue classes depend on the original camera calibration.
Existing append records are preserved; the trainer filters older schemas and
rejects mixed contracts among schema-5 runs. Choose a fresh dataset folder for a
clean classification-only collection.

## Implementation validation

Regression checks cover five-feature ordering, explicit queue codes, camera
serialization without changing detector thresholds, episode IDs and duplicate
rejection, queued-red voluntary masks and forced empty-group relief, duration-aware masked targets,
seed-separated live recording/training, ONNX/TorchScript parity, four/64-group
transport, old eight-feature compatibility and Native/SUMO paired tests. Smoke
training verifies the pipeline, not improved traffic performance.

Regenerate recordings and retrain after adopting queued-red masks. Older rows
that permit voluntary requests to empty/non-red groups are rejected by the loader;
relabeling those switches as hold would retain the wrong reward/outcome. Previously
exported classification weights are also constrained by the updated C++/worker masks.


## Interpreting a dominant Hold bar

The action histogram counts **model predictions**, not which actions were available or how often they were recorded. Hold is the only legal action during locks or when no queued red group is eligible. Do not target equal bars or remove the safety mask to change this histogram.

Both notebooks now show (1) TD diagnostics, (2) predictions over all held-out rows, and (3) recorded actions versus model predictions **only where at least one switch is legal**. `training_report.json` includes `choice_rows`, `hold_only_rows`, `choice_action_counts`, `choice_hold_fraction`, `legal_action_counts`, per-seed dataset coverage and training-split coverage. The loader reports each seed split's switch-opportunity fraction. A model holding in 95% of eligible states is different from a dataset containing 95% mandatory holds. Neither action counts nor TD alone measure traffic performance.

Avoid correlating traffic intensity with seed: collect light and busy demand, vehicle limits, and queue patterns across seeds. Very small vehicle caps on a multi-approach map produce long empty periods and many hold-only rows. Because a switch is recorded as a long macro-transition, one second of hold and a full clearance count as one row each; a row histogram is not a share of simulated time. Use the episode randomization controls to cover the physical operating conditions you intend to control, rather than collecting mostly empty intersections.

Title 3 retains `CQL_SAMPLING = "uniform"` by default. Optional `"decision_balanced"` with `CQL_DECISION_FRACTION = 0.75` resamples actual Stage 1 transitions so about 75% of sampled rows have legal switch alternatives when both pools exist. Hold-only examples remain in the other pool. Recorded actions, rewards, durations, masks and held-out rows are never rewritten. This is state-coverage sampling, not forced action balancing. If a pool is absent, sampling falls back to the available data. The CLI exposes `--cql-sampling` and `--cql-decision-fraction`.

With decision-balanced sampling, checkpoint selection weights the two held-out TD means by that fraction, while the report and plots retain unresampled overall/conditional TD and counts. This prevents a large empty-state pool from being the only useful-looking score; TD remains a diagnostic. The sampling option does **not** guarantee fewer holds or improved traffic flow. Keep uniform for the baseline and compare held-out rollouts before choosing a model.

Long mandatory clearance increases the real cost of switching. With maximum-red enforcement disabled, indefinite holding is legal. Keep physically required Tg/yellow/Tr values and choose the red-limit rule for your intended controller. Additional reward penalties or compulsory switching would change the objective/controller and are not part of these diagnostics.

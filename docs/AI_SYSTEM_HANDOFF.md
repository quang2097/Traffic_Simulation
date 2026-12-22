# Traffic Lab: system and implementation handoff

**Snapshot date:** 2026-12-10, Asia/Saigon.

**Audience:** another developer or AI working on this repository.  
**Scope:** the implemented desktop application, Native/SUMO engines, signal control, dataset generation and augmentation, training, model export/loading, saved configurations, evaluation, and development workflow.

**Project direction, confirmed 2026-12-10:** Native is the sole target for ongoing simulation development and optimization. Live training, greedy validation and training-script evaluation use only Native. SUMO is retained legacy functionality with no further development or optimization planned. Historical SUMO implementation details below document existing code; they are not a request to maintain or extend it. Use Native checks for current training work.

**Fresh training workflow, added 2026-12-10:** `training script/train 12102026.ipynb`
uses the independent `scripts/native_training_20261210.py` implementation. It
accepts only current schema-9 Native camera-v4 / late-green / sum-max-wait data and
its own versioned training checkpoints. It has shared camera/group encoders and
group attention, decision-to-decision reward accumulation, prioritized DDQN,
fresh demonstration/CQL warm start, disjoint greedy validation/final testing,
verified deployment exports and full learning-state recovery. It does not import
the older notebook trainer or support its weight migrations. Earlier notebook
code remains separate. Read [the new workflow guide](NATIVE_TRAINING_12102026.md)
before applying historical training descriptions below to this notebook.

The current fresh trainer version is `native-20261210-v2`: v1 filtered forced
maximum-red outcomes out of replay and learned predominantly one-second Hold
targets against longer clearance actions. v2 retains causal action labels/costs,
builds timed observed multi-step returns (60 seconds / 64 decisions by default),
and collects a fresh-seed greedy training episode every fifth episode. Its
replay balances sparse/busy camera/action strata with importance-corrected
priorities inside each; alternate greedy training episodes use the minimum cap. Its
`DecisionReturns` builder is shared by live collection and raw-data import; forced
events never relabel the action, returns never cross resets, and truncation tails
bootstrap. `replay_audit` reports retained intervention coverage. v1 model/replay
checkpoints require a fresh learning run; completed current-schema raw traffic
can be reconstructed via its training-report manifest, which selects completed
training/demonstration roles only. The Native controller, masks and full timers
are unchanged. Do not remove forced rows in this v2 workflow based on historical
CQL guidance elsewhere in this document.

This describes the working tree, including the recently added dataset augmentation script. It is not a specification of a future system. The checkout inspected when writing this document had base commit `4e714fd327f0b5b42e13c972f2c7825b328eca8c` plus uncommitted changes. A collaborator receiving only that commit may not have every file described here. Share the relevant source changes together with this document.

### Navigation

- [System/source map](#2-architecture-and-source-map), [geometry formats](#3-coordinates-units-and-persisted-geometry), [simulation engines](#4-native-simulation-and-sumo)
- [Signals and safety](#5-signal-identities-groups-and-safety-controller), [exact inputs and clocks](#6-camera-observations-clocks-and-privileged-measurements), [reward and discounting](#7-reward-and-elapsed-time-learning)
- [Dataset storage/schemas](#8-dataset-generation-and-storage), [random traffic/reset sampling](#9-demand-vehicle-sampling-and-episode-resets), [augmentation](#10-dataset-permutation-augmentation)
- [Model/training/notebooks](#11-model-offline-cql-and-live-double-dqn), [export/inference](#12-export-policy-loading-and-camera-overrides), [saved setups](#13-saved-traffic-configurations)
- [Evaluation](#14-evaluation-testing-and-results), [build](#15-build-and-execution), [tests](#16-tests-and-validation-workflow), [notebook maintenance](#17-maintaining-python-and-embedded-notebooks-together)
- [Invariants and troubleshooting](#18-invariants-limitations-and-common-mistakes), [starting another AI task](#19-starting-a-new-task-with-another-ai)

## 1. Read this first

Traffic Lab is a C++17 Windows traffic simulation/editor with two selectable engines and a Python reinforcement-learning pipeline. The current intended policy uses camera queue **classes**, controller phase/timer state, camera queue-change ages, and group green-history clocks. Privileged simulator measurements, including individual waiting times, supply training rewards and evaluation statistics; they are not extra deployment inputs.

The principal implemented decisions are:

1. Only one controlled signal group is green at a time. A group can contain multiple physical signals/cameras.
2. A normal accepted switch runs the complete **Tg → yellow → Tr** sequence. Tg is a green countdown before yellow; Tr is all-red clearance after yellow. Minimum green is a separate service constraint.
3. Free-order policies may request any eligible queued red group. Fixed-order policies may request only the next assigned group in numeric cyclic order.
4. The new `late_green_v1` contract separates starting clearance from selecting the actual next green. It selects from fresh queues after Tr finishes. Fixed-order and forced maximum-red service retain their prescribed target.
5. Current recordings use `sum_max_wait_v3`: summed camera-visible stopped-vehicle seconds plus maximum-wait urgency. Mean wait is diagnostic, with no mean denominator in this reward. Extra switch penalty defaults to zero.
6. Real waiting and costs continue during mandatory timers. Dense cost traces let training discount costs inside long actions correctly. There is no frozen physical wait clock or invented switch bonus.
7. Every camera can provide its own class and class-change age. Eight cameras/four groups use **36 inputs** under the current camera contract, not eight independent signal actions.
8. Model metadata identifies the observation, group/camera mapping, timers, reward and controller contract. Older weights remain supported under their original contracts.
9. Live DDQN training runs the actual Native C++ engine. The Colab-exclusive notebook performs offline training/export only.
10. Permutation augmentation remaps whole recorded episodes consistently. It expands orientation coverage without creating independent traffic scenarios or changing the recorded dynamics.

### Authority and historical documentation

Use current source and relevant tests to resolve ambiguity. Several older guides describe earlier releases, including schema 5/6 defaults, a nonzero default switch penalty, 20/24/28/32-input policies, or a controller whose requested target is committed throughout clearance. Those are compatibility/history descriptions, not the new schema-9 default.

Useful starting points:

| Purpose | Read |
| --- | --- |
| Build/runtime setup | [README](../README.md) |
| Current data, clocks, reward, augmentation | [TRAINING_DATA.md](TRAINING_DATA.md) |
| Inference, exports, camera calibration | [RL_CONTROLLER.md](RL_CONTROLLER.md) |
| Notebook use and fine-tuning | [training script/README.md](../training%20script/README.md) |
| Complete configuration files | [SIMULATION_CONFIGURATION.md](SIMULATION_CONFIGURATION.md) |
| Paired traffic tests/results | [SIMULATION_TESTING.md](SIMULATION_TESTING.md) |
| Native following and validation limits | [CAR_FOLLOWING.md](CAR_FOLLOWING.md) |
| SUMO ownership and differences | [SUMO_BACKEND.md](SUMO_BACKEND.md) |
| Optimization evidence | [PERFORMANCE.md](PERFORMANCE.md) |

## 2. Architecture and source map

```mermaid
flowchart TD
    UI[Windows ImGui application] --> VIEW[SimulationView and editor]
    VIEW --> NATIVE[Native C++ simulation]
    VIEW --> SUMO[SumoBackend and TraCI]
    SUMO --> PROCESS[Headless SUMO process]
    SUMO --> FREE[Native open-junction movement]
    VIEW --> CONTROL[HoldSignalController or fixed timings]
    CONTROL --> PHASES[Signal phases and safety timers]
    PHASES --> NATIVE
    PHASES --> SUMO
    NATIVE --> TRACK[SignalWaitTracker]
    SUMO --> TRACK
    TRACK --> DATA[TrainingRecorder and TrainingDataset]
    RUNNER[traffic_training Native runner] --> NATIVE
    RUNNER --> CONTROL
    RUNNER --> TRACK
    DATA --> FILES[Indexed dataset]
    FILES --> AUG[Optional permutation augmentation]
    AUG --> TRAIN[Offline CQL]
    FILES --> TRAIN
    TRAIN --> DDQN[Optional local live DDQN]
    DDQN --> ENV[traffic_rl_env.py]
    ENV --> RUNNER
    TRAIN --> EXPORT[Model export]
    DDQN --> EXPORT
    EXPORT --> WEIGHTS[TorchScript and ONNX with metadata]
    WEIGHTS --> WORKER[Python policy worker]
    VIEW --> RUNTIME[PolicyRuntime C++ process client]
    RUNTIME --> WORKER
    WORKER --> RUNTIME
    RUNTIME --> CONTROL
```

| Files/directories | Responsibility |
| --- | --- |
| `include/traffic/Simulation.hpp`, `src/Simulation.cpp` | Main simulation state/API, entities, profiles, ticking, insertion and completion |
| `src/CarFollowing.cpp`, `Motion.cpp`, `Geometry.cpp` | Safe following speeds, movement, oriented bodies and clearance checks |
| `src/Lanes.cpp`, `HybridTraffic.cpp`, `TrafficFlow.cpp` | Lane following/changing, guided/free junction behavior, signal/file integration |
| `src/NodeGraph.cpp`, `LaneConnections.cpp`, `RoadBuilder.cpp` | Authored road graph, lane exits/priorities and compilation into directed lanes |
| `src/Navigation.cpp`, `LocalRouting.cpp`, `RouteRefresh.cpp` | Routing/navigation machinery, including retained compatibility paths |
| `src/SignalQueue.cpp`, `SignalApproach.cpp`, `DirectionalSignals.cpp`, `NormalSignalTr.cpp` | Signal approach behavior, directionality and normal fixed-time coordination |
| `src/TrafficMonitoring.cpp`, `StuckVehicles.cpp`, `JunctionGreenCompletion.cpp` | Stop clocks, detector telemetry, removal and special completion rules |
| `include/traffic/SumoBackend.hpp`, `src/SumoBackend.cpp`, `TraCI.cpp` | SUMO export/process ownership, TraCI, telemetry and hybrid handoff |
| `src/UiMain.cpp`, `SimulationView.cpp`, `UserManual.cpp`, `LaneConnectionEditor.cpp` | Desktop/editor/rendering and in-app help |
| `src/TrainingView.cpp`, `SignalLearningView.cpp` | Dataset collection and RL UI integration |
| `include/traffic/TrainingData.hpp`, `src/TrainingData.cpp` | Queue/wait tracking, hard signal controller, feature vectors, rewards and recordings |
| `src/TrainingDataset.cpp`, `TrainingEpisodes.cpp` | Append/publish datasets and randomized episode reset sequences |
| `src/TrainingRunner.cpp` | Headless Native batch recorder and interactive environment process |
| `src/PolicyRuntime.cpp` | Asynchronous C++ client for the Python inference worker |
| `scripts/camera_observations.py` | Camera layouts, observation reconstruction and common NumPy hard masks |
| `scripts/classification_notebook.py` | Current classifier dataset loader, network, CQL, live DDQN and diagnostics |
| `scripts/train_traffic_policy.py` | CLI offline/live training and compatibility handling |
| `scripts/traffic_rl_env.py` | Synchronous Python wrapper around the actual Native runner |
| `scripts/export_notebook_weights.py` | TorchScript/ONNX export, embedded contracts and numerical validation |
| `scripts/rl_policy_worker.py`, `notebook_policy_contract.py` | Runtime inference, metadata resolution and supported older export recognition |
| `scripts/audit_traffic_dataset.py`, `augment_traffic_dataset.py` | Dataset audit/duplicate handling and episode permutation augmentation |
| `scripts/evaluate_traffic_policy.py` | Headless classifier-policy/baseline comparisons on held-out seeds |
| `scripts/sync_classification_notebook.py`, `create_colab_notebook.py` | Generation of embedded notebook implementations and the offline-only edition |
| `src/SimulationTesting.cpp`, `TestingView.cpp`, `SimulationResults.cpp` | Test batches, controlled demand, result snapshots and CSV export |
| `src/ConfigurationBundle.cpp`, `ConfigurationView.cpp` | Portable `.traffic` setup archives and transactional save/load |
| `Map/`, `examples/`, `configs/`, `weight/` | Authored scenarios, demos, saved setups and local model artifacts |
| `tests/`, `docs/*validation*/` | Regression tests, fixtures and historical validation evidence |

The main CMake library target is `traffic`. Desktop target `traffic_ui` links it with ImGui/Win32/OpenGL integration. `traffic_training` is a separate executable; building the viewer alone does not update the runner used by Python.

## 3. Coordinates, units and persisted geometry

- Distances and body sizes are metres. Speeds are metres/second. Timer/duration values are **simulated seconds**.
- PNG maps have an explicit metres-per-pixel scale; raster pixels and world coordinates are different units.
- Native/display coordinates use screen-down Y. SUMO conversion handles its upward Y axis; preserve the conversion at the engine boundary.
- The PNG is the road/background/collision mask. A `.nodes` graph supplies authored roads, spawn/destination nodes, lane widths, directions, exits and junction properties.
- Road nodes can be spawn points, destinations, signal stations, marked turns, open junctions, or guided/internal junctions. Not every lane endpoint is a trip destination.
- Explicit lane-exit rules can close or constrain movements. Missing manual exits warn at each run start and do not block Native simulation, recording or evaluation. Existing inferred connectivity is used where available; explicitly closed exits remain closed, and invalid references are still rejected. Interactive Native resets report missing assignments in `connection_warnings`.
- Road compilation creates directed lanes and internal connections; native planning still respects body width, road masks, dividers, permitted turns and destination reachability.

Current text formats written by the source:

| File | Format |
| --- | --- |
| `*.nodes` | `TRAFFIC_NODES 11`, or 12 when per-node arrival removal is enabled; readers retain older supported versions |
| Saved engine lane network | `TRAFFIC_LANES 9`, or 10 when arrival removal is enabled |
| `*.signals` | `TRAFFIC_SIGNALS 9` |
| Complete setup | Versioned, checksummed binary `.traffic` bundle |

Keep a map/network's corresponding `.signals` companion when moving individual scenario files. The viewer can save `map.png.signals` or `network.nodes.signals`; use the file associated with the actual scenario, not a similarly named older copy. Signal format 9 has named `camera_range_m`, `short_limit_m`, `moderate_limit_m` fields. An older numeric `50` near detector settings can mean occupancy percentage, not camera range.

## 4. Native simulation and SUMO

### Native engine

`Simulation::tick(seconds)` divides Native movement into steps no larger than 0.01 seconds. The runner typically advances in outer increments up to 0.1 seconds, inside which those Native substeps run. Manual `StepBatch` requests subdivide work into ticks no larger than 1/120 second to keep UI work interruptible. These are different layers; do not interpret the runner's `physics_step: 0.1` field as a replacement of the internal Native 10 ms subdivision.

The production following implementation uses deterministic Krauss-style safe speeds, standstill gap, time headway, braking and leader braking capability. It reads a shared pre-movement observation snapshot; final movement commits retain physical clearance protection. Partial safe movement is allowed rather than discarding an entire proposed step. Gap compression, emergency braking, safety limits and actual physical overlap have separate telemetry.

The historical preferred-distance bubble and old route/recovery implementations remain in portions of the code and controlled compatibility tests. They are not a complete description of the current production driving model. New-model body collision checks cannot be bypassed by the old overlap escape flag.

Guided/internal junction movement and open free-space junction movement differ. Open-junction admission considers entry/exit room and conflicts. Body shape and raster masks still matter. Vehicles must reach their intended destination; intermediate handoff is not trip completion. Normal lane changes preserve directional/exit compatibility and physical clearance. Current conservative behavior includes rollback of a stopped merge; consult current source/tests before relying on older overtaking demonstrations or historical cooldown settings.

Native geometry optimizations reuse temporary per-query calculations and telemetry work. They were designed to preserve ordering, braking, geometry sampling, timers and trajectories. [PERFORMANCE.md](PERFORMANCE.md) records finite before/after digest comparisons. That evidence does not establish a new benchmark result for every later edit or engine.

### SUMO engine

On Windows, `SumoBackend` runs a separate headless SUMO process and speaks TraCI over loopback TCP. The C++ program does not link the official SUMO runtime into the MinGW binary and does not use a Python simulation bridge.

SUMO owns normal lane motion, routing and guided-junction behavior. Explicit open junctions retain Native free-space planning with guarded handoff/reinsertion. SUMO advances at 0.1 simulated seconds; retained free movement uses smaller substeps. The engines share the editor, policy/controller interface and reported telemetry, but do not have identical dynamics.

Important boundaries:

- SUMO generated lane geometry/stop locations differ from arbitrary painted Native signal lines.
- Variable widths are imported conservatively; historical Native per-position lane-change restrictions are not fully represented by this exporter.
- SUMO collision/teleport recovery is counted separately. A teleport or open-junction handoff is not an arrival.
- Pending initial insertion differs from a visible Native body waiting for exit reinsertion.
- Only the current session's owned SUMO/netconvert processes should be closed. Generated artifacts/logs live under `build/sumo-live/`.
- Runtime/network errors pause traffic. Engine switching starts a fresh paused setup rather than migrating a live fleet.

**`TrafficLightEnv` is Native-only.** It launches `traffic_training`, rejects other engine requests, and checks the runner's `environment.json` engine at reset. Training histories, episode logs and greedy validation records explicitly identify `engine: Native`. No backend selection or SUMO fallback is part of this Python environment.

### Removal and completion options affect results

The RL collection/live profile defaults to **delete stopped vehicles inside open junctions after 3 seconds**. Approach queues waiting at red are not the intended target of that rule. The setting and timeout travel in dataset/model metadata; saved configurations preserve explicit settings. Older low-level APIs can have different defaults.

Other implemented features are separate:

- Manual selected-vehicle deletion counts as a completed trip and retains its stopped-time statistics.
- Optional junction completion on an actual green transition completes vehicles within the configured junction circle. It is off by default and fires once per transition.
- Stuck/open-junction deletion has its own removal counters and does not become successful destination throughput.

Result schema 3 separates `completed_on_green`, `manually_completed_trips`, and `destination_completed_trips`. Never compare a model using aggressive completion/removal rules with a baseline that has them disabled without reporting the difference.

## 5. Signal identities, groups and safety controller

### Identity and indexing

- A physical light has a stable `signal_id`. A camera is associated with a physical light/region, not a group-wide average image.
- UI group labels are **1-based**. Dataset/action group indices are **0-based**.
- Supported policy group counts are generally 2–64. The current camera loader supports up to 1,024 mapped cameras. Preserve inactive slots and their phase `-1` rather than renumbering features silently.
- Camera feature order is increasing signal ID. Camera indices from different groups can be interleaved.
- `live_groups` is a comma-separated list of group indices in signal-ID order. It is not a filename.

The currently authored `Map/4_Lanes` example has IDs 1–8 and the following assignment:

| Signal IDs | Dataset group | UI group |
| --- | ---: | ---: |
| 1, 3 | 0 | 1 |
| 2, 4 | 1 | 2 |
| 5, 7 | 2 | 3 |
| 6, 8 | 3 | 4 |

Its `live_groups` string is `0,1,0,1,2,3,2,3`. This is a scenario example, not a universal mapping for every eight-signal map. `Map/hallo` has different signal IDs; equal input dimensions alone do not make camera bindings interchangeable.

Group membership is authored configuration. The one-green-group invariant does not by itself prove every movement assigned inside a group is mutually compatible for a real junction.

### Three distinct control paths

| Path | Behavior |
| --- | --- |
| Normal/manual/fixed-time signals | Saved schedules and linked group rotations, implemented partly by `NormalSignalTr.cpp` |
| Current queue-request controller | `HoldSignalController`, with hard masks and optional late selection |
| Older duration-selecting policies | Compatibility timing paths; selected green service can have Tg appended before yellow |

Fixed-time group rotation runs base green, then full Tg while still green, yellow, and full Tr before the next occupied group. Shared red scheduling supersedes independent offsets. Normal coordination is scoped by its linked junction/group settings.

For the queue-request controller, minimum green starts at actual green activation. After it matures, a legal request commits clearance:

```mermaid
flowchart LR
    G[Green and minimum service] -->|Accepted switch or red deadline| TG[Full Tg, still green]
    TG --> Y[Full yellow]
    Y --> TR[Full Tr, all red]
    TR -->|Free order, late contract, unforced| S[Fresh select_green decision]
    S --> N[Selected group green]
    TR -->|Committed, fixed or forced target| N
    N --> G
```

Current `HoldSignalController` stage numbers, useful when debugging:

| Stage | Meaning |
| ---: | --- |
| 0 | Green held; minimum-green check applies |
| 1 | Yellow after committed switch |
| 2 | All-red Tr clearance |
| 3 | Startup yellow guard for previously non-red signals |
| 4 | Tg countdown, current group remains green |
| 5 | Completed clearance awaiting a fresh green selection |

Rules that must survive changes:

- Initial control reconciles existing lights through the startup guard and full clearance. It must not snap an arbitrary current phase directly to green.
- Further actions during Tg/yellow/Tr cannot cancel, restart or shorten those timers.
- Tr starts when the controller actually enters all-red. Late/coarse updates can lengthen an interval; they cannot backdate all-red and shorten clearance.
- At most one group in this controller is green. A group may illuminate several assigned physical heads together.
- `max_red_s = 0`, with `max_red_enabled = false`, disables automatic red-deadline switching. It does not disable minimum green or clearance.
- Maximum red initiates service/relief; actual time until green can also include mandatory clearance. It is not a promise of instant green at the threshold.
- Deadline switches use the full pipeline and are marked forced. Fixed order preserves the cyclic target; free order uses waiting-group relief. Deadline checks also protect the post-clearance selection boundary.
- Layout, light identity or geometry edits cannot silently alter an active hold controller. Stop/reconfigure rather than continuing with stale bindings.

### Late green selection and masks

`controller_mode: late_green_v1` is a different action contract from `committed_v1`, even though vector widths match.

In free order, a request made while green starts clearance and supplies a provisional target. At Tr completion, the final target is chosen from fresh observations. The first action cannot undo clearance; the second does not add another clearance or switch count.

During ordinary service, request group `g` only if its phase is red, at least one camera reports a nonempty queue, the current green is mature, and no safety timer is active. Group-summary models use their group queue code. Fixed order further restricts requests to the next assigned group. The last action, Hold, is legal during ordinary service and locked intervals.

At a free-order `select_green` boundary:

- All controlled groups remain red.
- The provisional target's `tr_remaining_s` marker is exactly **0**; other inactive countdowns are `-1`.
- In-progress Tr remains strictly positive until the controller actually transitions, including a small positive clamp near expiry.
- Hold is **illegal**. Any currently queued red group may be selected.
- If all queues disappeared, the mask permits a single deterministic fallback target, so all-red cannot be held indefinitely by the agent.
- Fixed-order/forced transitions release their required target rather than letting this decision override it.
- The UI pauses simulated time while waiting for inference at this boundary. It still runs the full physical safety sequence before reaching it. Stale replies from a different policy epoch/decision kind are ignored.

All RL inference boundaries now use the same simulated-time wait in ordinary playback and Testing, not just final clearance. Python remains a persistent process across requests. The panel's connected PID, inference count and response milliseconds distinguish connection lifetime from normal asynchronous activity without inserting/removing a busy row. A manual Step consumes its duration only when the engine accepts time, preserving SUMO's accumulated small-step behavior while excluding inference waits. `PolicyLatencyTests.py` checks actual model observations/actions and traffic with controlled fast/delayed replies.

Do not apply the older statement “Hold is always legal” to schema 9. Likewise, do not remove inactive timer signs: the model needs to distinguish inactive `-1` from the completed-Tr `0` marker.

## 6. Camera observations, clocks and privileged measurements

The simulator synthesizes camera queue classes from stopped vehicles inside calibrated upstream regions. It does **not** currently run an image-classification model on real camera images. Real deployment would supply the same classes from an external classifier and maintain the controller clocks.

Queue codes: `0=none`, `1=short`, `2=moderate`, `3=long`. A moving car can be visible while the stopped queue is none. Diagnostic vehicle count/flow and policy queue class are different quantities.

Presets include 25 m with 10/20 m class boundaries and 50 m with 15/35 m boundaries. Require `0 < short_limit_m < moderate_limit_m < camera_range_m`. Camera distance/cutoffs must agree across metadata, camera CSVs and named signal settings. They are not recoverable from learned tensors alone.

### Exact current camera input order

The RL panel shows every configured group's density diagnostic and separately reports the loaded model's group/input/action count. Those density bars are not the classifier input vector. The fixed-size two-group `SignalObservation` structure remains only for older inference contracts; `GroupSignalObservation` supplies the full group display and measurements.

For `C` cameras and `G` groups, schema-8/9 camera observations are:

```text
camera queue_code[0:C]                       # signal-ID order
camera queue_age_s[0:C]                      # same camera order
for group g in 0..G-1:
    phase
    phase_age_s
    tr_remaining_s
    tg_remaining_s
    time_since_green_s
```

Width = `2*C + 5*G`. For eight cameras/four groups, offsets are:

| Indices | Contents |
| --- | --- |
| 0–7 | Eight independent camera queue codes |
| 8–15 | Eight independent queue-class ages |
| 16–20 | Group 0 controller state/history |
| 21–25 | Group 1 controller state/history |
| 26–30 | Group 2 controller state/history |
| 31–35 | Group 3 controller state/history |

The corresponding group-summary layout is six values per group: `[queue_code, phase, phase_age_s, tr_remaining_s, tg_remaining_s, time_since_green_s]`, giving 24 inputs for four groups. Queue aggregation is used for group eligibility; camera models retain each camera's original class/age in their network input.

Clock meanings:

| Field | Meaning |
| --- | --- |
| `phase` | Red 0, yellow 1, green 2, inactive group -1 |
| `phase_age_s` | Elapsed time in the actual controller phase; a group green age continues through Tg |
| `tr_remaining_s` | Target clearance timer, inactive -1, completed-selection marker 0 under the late contract |
| `tg_remaining_s` | Current group's green safety countdown; inactive -1 |
| `queue_age_s` | Elapsed time since this camera last changed class, including a stable none class |
| `camera_queue_changed_at_s` | Recorded episode timestamp of that change; diagnostic alongside the input age |
| `time_since_green_s` | Time since the most recent **entry into green**; resets then, and increases during green as well as later yellow/red |
| `last_green_at_s` | Recorded green-entry timestamp; -1 if the group has not been green in this episode |

Never reset queue age because a signal changes phase unless the camera's class also changes. Each camera clock is independent. Group green history is not simply red age.

### Stop-time measurements

`Entity::signalStopSeconds` accumulates stopped time since the last forward stop-line crossing. It retains that accumulated value while the vehicle rolls toward the light. At a forward crossing by its front, both this timer and the current stopped-burst timer reset to zero. Reversing past a line does not provide the same reset. Trip-wide stopped totals remain available separately.

`current_max_stop_s` is the maximum of those since-light timers among vehicles currently present. It can fall when a waiting vehicle crosses or leaves. It is not the historical maximum over all completed trips. Current mean stop, trip mean/max stop, median waits and per-vehicle histories have different populations and uses.

**The deployment policy does not receive current mean/max vehicle stop time, vehicle speed/count, arrival flow, occupancy, exact queue metres or exact wait history in the current classifier contract.** Those may be recorded, displayed or used to calculate rewards. Adding them to the model would change the observation contract and its real-camera requirements.

## 7. Reward and elapsed-time learning

### Current reward profile

`sum_max_wait_v3` uses the transition cost:

```text
cost = delta(camera_visible_stopped_vehicle_seconds)
     + delta(integral((current_max_stop_s / max_wait_scale_s)^2 dt))
     + switch_penalty * actual_switches
raw reward = -cost
```

Use the recording's validated `max_wait_scale_s`: the current Native build uses
6 seconds, while historical recordings can use 10. Preserve this value through
loading/export and reject mixed-profile replay even when reward versions match.

Stopped vehicles seen by overlapping cameras are deduplicated within each group before accumulating the visible-delay term. Group rewards partition the global terms and sum to the joint reward. Maximum-wait urgency uses the current simulator-wide since-light maximum, including waits outside a particular camera's visibility.

The normal default extra switch penalty is 0. Mean stop fields remain diagnostic; their penalty component is zero under V3. New arrivals with zero stop time cannot dilute a sum through an average denominator. Costs already incurred are not refunded when a vehicle's local timer resets.

All actual waiting still accumulates through Tg, yellow, Tr and minimum service. The learned objective accounts for the real cost of switching. Removing all clearance cost would optimize a different traffic process. The implementation instead fixes temporal discounting and refreshes destination selection after clearance.

Older supported profiles are `max_wait_v1` (thresholded excessive wait), `mean_max_wait_v2` (visible delay plus integrated mean/max urgency), and legacy formats. Schema and reward version are separate fields: schema-8 V3 data is possible, and its controller can still be committed-phase. Read both rather than inferring reward/controller from a filename.

### Reward traces and the SMDP target

Macro actions have variable duration. A switching action can span much more simulated time than a one-second Hold. Retain `duration_s`, current/next masks, and raw reward.

New traces contain `[offset_s, duration_s, positive_cost]` segments with `reward_discounting: continuous_rate_trace_v1`. Costs are treated as average rates inside each recorded physics interval. Zero-duration segments represent instantaneous costs such as a nonzero switch penalty.

For per-second discount `gamma`, a segment contributes:

```text
discounted reward contribution =
    - gamma**offset * cost * expm1(log(gamma)*duration)
      / (log(gamma)*duration)
```

The ratio is 1 for an instantaneous cost or `gamma == 1`. `learning_reward()` sums the segment contributions. Raw physical `reward` remains unchanged for audit.

Double-DQN continuation is:

```text
a_next = argmax_a Q_online(next_observation, legal_next_mask)
target = discounted_learning_reward / reward_scale
       + gamma**duration_s * (1 - terminated)
         * Q_target(next_observation, a_next)
```

Discounting costs inside the action and discounting continuation by the full elapsed duration are both required. Equivalent timed costs should not change merely because they were packaged into different transition lengths. The validator checks trace coverage, finite/nonnegative costs, duration and raw-cost sums.

`truncated` time limits retain continuation; true `terminated` states stop it. `done` marks an episode boundary for dataset validation. A time limit or manual close is not automatically an absorbing traffic state.

## 8. Dataset generation and storage

### Main components and collection modes

- `SignalWaitTracker`: camera/group features, queue-change events, wait episodes, green clocks and cumulative costs.
- `HoldSignalController`: hard state machine and legal action masks.
- `TrainingRecorder`: metadata, diagnostic CSVs, transitions and dense reward traces.
- `TrainingDataset`: exclusive recording lock, per-run directory and atomic combined-index publishing.
- `TrainingEpisodeSequence`: reproducible randomized episode variables and reset sequence.

The UI records the currently configured engine/scenario. The headless recorder uses Native. The batch runner samples legal actions for coverage; the UI also has manual and random hold/switch exploration. Exploration uses actual masks, including compulsory selection after clearance. It does not create rewards by guessing queue dynamics.

New UI collection defaults to classifier observations, separate cameras, green history, V3 reward and late selection. The headless runner defaults to classifier group summaries with green history; request `--observation-schema cameras-timed` for the current separate-camera layout.

Defaults differ deliberately across entry points:

| Entry point | Default/compatibility behavior |
| --- | --- |
| New UI collection | Separate cameras, timed/history inputs, V3 reward, late selection |
| `TrainingRunner` configuration | Group-summary history inputs, V3 reward, late selection; select cameras explicitly |
| Public Python `TrafficLightEnv` constructor | Supplies `late_selection=False` unless explicitly passed, preserving older callers |
| Current local notebook live setup | Passes the configured late-selection mode explicitly for compatible green-history models |
| Low-level C++ `TrainingOptions`/controller APIs | Retain legacy/committed defaults; UI/runner supply their intended practical/profile/late flags explicitly |

Consequently, an ad hoc environment call can still record schema 8 with V3 rewards. Do not "repair" it by changing only its schema number.

### Indexed folder layout

```text
dataset/
  transitions.jsonl               # canonical combined index; read once
  .training-dataset.lock
  run-...-seed-.../
    metadata.json
    transitions.jsonl             # original run recording
    groups.csv
    lights.csv
    camera_queue_changes.csv
    camera_groups.csv
    map.png
    map.png.signals
    network.nodes
    network.nodes.signals
    ... wait/demand/spawn diagnostics and environment/profile snapshots
```

Headless sessions also write `environment.json` and `vehicle_profiles.csv`. Inspect recorder code for exact diagnostic filenames if writing an importer; do not treat every CSV field as a neural input.

The combined index already contains per-run rows. Reading it and recursively reading every run transition file duplicates data. Use its `session_id` to find that session's metadata/calibration. Time and vehicle IDs are local to an episode.

Append behavior:

- New-data mode needs an empty folder. Append preserves existing recordings.
- Each finalized run has its own indexed session identity and terminal/truncation boundary.
- The combined file is published atomically. A failure retains the per-run recording for recovery.
- Publication retries transient file I/O failures up to three times without replaying simulation actions. Errors identify the failing operation/path and available space. Existing combined content is explicitly checked while copying; recorder flush/close errors identify the affected file and all recorder streams are released. Regression coverage blocks temporary output paths, verifies preservation, and then retries finalization successfully.
- Incomplete episodes, conflicting IDs or incompatible rows should be repaired/audited explicitly; do not silently join episodes.
- `TrainingDataset` checks basic append/file integrity. The Python trainer performs deeper cross-session contract validation. A successful append does not prove all appended sessions belong in one model's training set.

### Schemas to recognize

| Data schema | Observation schema | Layout/meaning |
| ---: | --- | --- |
| 2/3 | Legacy `traffic_v2` family | 14 features/group, two-group or general-group legacy recording |
| 4 | Earlier practical flow/continuous contract | 8 features/group; historical compatibility path |
| 5 | `traffic_queue_class_v1` | 5 classifier/controller features/group |
| 6 | `traffic_queue_cameras_v1` | `C + 4*G`; independent camera codes |
| 7 | `traffic_queue_cameras_v2` | `2*C + 4*G`; adds independent queue ages |
| 8 | `traffic_queue_class_v2` or `traffic_queue_cameras_v3` | `6*G` or `2*C + 5*G`; green history, committed controller |
| 9 | `traffic_queue_class_v3` or `traffic_queue_cameras_v4` | Same widths as schema 8, late-selection action contract |

`load_schema5_dataset()` retains its historical name but accepts classifier schemas 5–9. That does not mean the new classifier notebooks train all earlier continuous formats. Legacy loaders/models remain separate compatibility paths.

Key transition fields include `session_id`, `seed`, `schema`, `group_count`, `group_order`, `observation`, `next_observation`, `action`, `action_mask`, `next_action_mask`, `reward`, `duration_s`, `time`, `next_time`, `forced_switch`, termination flags, camera codes/ages, green clocks, diagnostics and reward components. Late rows also declare controller mode and current/next `decision_kind`: `green`, `locked`, or `select_green`.

Important metadata includes ordered feature names and camera layout; camera physical range/cutoffs; Tg/yellow/Tr/minimum green; optional max-red mode/threshold; action codes/Hold index; nominal decision interval; controller mode; reward profile/scales; cleanup profile; actual seed/demand/episode variables. Never guess missing calibration or change feature order to make a model's shape fit.

### Forced interventions and complete episodes

Raw data keeps forced maximum-red transitions and their real outcomes. Stage 1 excludes `forced_switch == true` and zero-duration rows from agent-controlled learning. This prevents attributing the outcome of an automatic extra switch to an earlier voluntary action. Filtering does not stitch neighboring rows or invent a replacement action/reward. Validate raw episode continuity before filtering.

Keep forced-service enforcement in the simulator even though affected rows are excluded from voluntary-action updates. A policy that depends on frequent forced rescue needs scrutiny; the absence of forced rows in Stage 1 is not proof it learned fairness.

## 9. Demand, vehicle sampling and episode resets

### Training demand is different from paired-test demand

| Demand generator | Behavior |
| --- | --- |
| `RandomDemand` for training/live | Each spawn source draws its own rate, log-uniform within bounds, with a quiet/zero probability and randomized next-change time; Poisson arrivals |
| `ProportionalTestDemand` for UI comparisons | One uniform random peak shared across nodes; rate per node preserves its authored proportion; independent seeded arrival streams |

Do not describe the training generator as the shared proportional-peak generator. They have separate purposes and implementations.

The comparison formula is `node_rate = peak * authored_node_rate / max_authored_rate`. Authored rates 2 and 4 with peak 3 produce rates 1.5 and 3. Zero-rate nodes remain zero. Offered arrivals/rate changes are independent of controller choices and insertion success. A vehicle cap blocks insertion rather than accumulating a hidden unbounded queue; pending SUMO initial insertions count toward population limits.

### Reset behavior

UI collection supports automatic episode duration, randomized maximum vehicle count, optional new seed per reset and optional global speed factor. Each reset finalizes/publishes the prior episode, clears vehicles/statistics/spawn clocks/controller clocks and starts a new complete episode. A seed reproduces a configured sampling sequence. Restarts sample enabled variables for the first episode too. A sampling/publishing failure stops the sequence rather than silently losing data.

Local DDQN has corresponding per-episode controls. Vehicle cap, seed and enabled speed factor randomize **per reset**, not after every action. Spawn rates can change within the episode on their own schedule. Resetting after every action was deliberately avoided because it would repeatedly train startup clearance instead of useful traffic decisions.

Vehicle class order is **Bike, Motorbike, Car, Truck, Bus**. Means/stddevs use m/s; convert km/h by dividing by 3.6. Each vehicle draws its own desired speed. Training means/deviations can be multiplied by a sampled episode factor; base profiles do not compound across resets. Desired speeds remain subject to road limits, acceleration, traffic and braking. A zero live road-speed override preserves authored limits.

Changing speed/population/demand is scenario variation, not an addition to the classifier observation vector. Actual settings are recorded so comparisons remain interpretable.

## 10. Dataset permutation augmentation

`scripts/augment_traffic_dataset.py` uses only Python 3.10+ standard libraries. It supports classifier schemas 5–9 and writes a new training dataset without modifying the source.

```powershell
python scripts/augment_traffic_dataset.py "D:/datasets/raw" --camera-permutations --dry-run
python scripts/augment_traffic_dataset.py "D:/datasets/raw" --output "D:/datasets/augmented" --camera-permutations
```

It enumerates mappings for a whole episode, keeping the original camera slot identities and canonical model layout. It moves recorded values into those target slots and remaps:

- Current/next camera codes, camera ages and change timestamps.
- Group controller features, queue summaries, green-history arrays and last-green timestamps.
- Current/next action masks, selected group action, per-group rewards and agent request arrays.

It preserves Hold's action index, global raw reward/cost traces, scalar diagnostics, durations, terminal/forced flags, and the **original seed**. Every generated episode gets a unique indexed session ID and source/mapping provenance.

Permutation constraints and counts:

- Free-order groups can exchange places only inside compatible camera-count/equivalence blocks.
- `--camera-permutations` additionally enumerates camera swaps within each group. Without it, camera order inside the moved group stays canonical.
- Four free-order groups with two cameras each give `4! * (2!)^4 = 384` mappings per episode, including identity; group-only expansion gives 24.
- Fixed-order data permits compatible cyclic rotations, not arbitrary reordering. Four identical two-camera groups give 4 rotations or 64 mappings with camera swaps.
- `--equivalent-groups "1,3;2,4"` uses **1-based UI labels** to restrict swaps. Unlisted groups stay fixed. Different camera counts cannot be forced into one equivalence block.
- The default limit is 10,000 variants per episode; `--max-variants` changes it explicitly. Dry-run reports counts and estimated transition bytes.

The script reads a canonical combined index once, validates continuity/masks, spools source episodes, streams derived rows, and publishes a completed output folder. Output contains one combined index, per-session metadata/calibration and `augmentation.json`; it omits redundant per-run transition copies and physical replay assets.

Matching camera counts establish shape compatibility, not physical symmetry. Exchanging approaches assumes comparable service dynamics, capacity and turning behavior. Restrict asymmetric junctions accordingly. Permutation does not invent an unseen queue class or congestion interaction. Identical recorded histories can yield identical values under multiple mappings. This expands orientation coverage, not independent evidence.

Keep all variants of a source seed in one train/validation/test partition. Existing whole-seed splitting does that because augmentation preserves seeds. Never assign new random seeds to the copies or use random row splitting to make validation look better. Augmentation does not upgrade schema 8 into schema 9 or change a nonzero recorded switch penalty.

## 11. Model, offline CQL and live Double-DQN

### Current network

`TrafficQNetwork` is a dueling Q-network. Default hidden dimensions are `(256, 256, 128)`, with Linear → LayerNorm → SiLU blocks, a scalar value head and `G+1` advantages. The observation normalizer, minimum-green parameter, camera membership and hard masks are part of the exported implementation. Illegal Q outputs are masked to a large negative value.

Current camera/green-history dimensions come from dataset metadata. The class can represent older classifier layouts too. `DuelingDQN` identifies the network/export family; **Double-DQN** identifies the target update rule. **CQL** is the offline conservative regularization objective on that network. These names are related components, not three different physical signal controllers.

Late-selection networks use signed normalized timers (`input_preprocessing: signed_timers_v1`). Older graphs retain their nonnegative clamping. Editing metadata beside an old graph cannot change its forward computation or action-mask logic.

### Offline loader and splitting

The current loader:

1. Reads the root combined index once, or indexed session files when no root index exists.
2. Resolves and validates each session's metadata, feature order, layout, calibration and complete episode.
3. Checks masks/actions, clocks, reward components, traces and terminal flags; rejects conflicting duplicates and mixed contracts.
4. Keeps raw rows for audit and removes forced/zero-duration rows from Stage 1 eligibility.
5. Splits by actual simulation seed. Two eligible seeds support validation; three or more also reserve a test set. Related augmented copies remain together.
6. Computes reward scaling using training rows only. Validation/test rows are not normalization/replay data.

Dataset directories with different shapes, timer settings, group order, camera mappings, reward profiles or cleanup contracts do not become one compatible set merely because they share a combined file.

### Offline learning and diagnostics

Offline training uses masked Double-DQN targets, smooth-L1 TD loss and a CQL conservative action-value term, with AdamW, gradient clipping and soft target updates. CQL temperature/weight and learning parameters are configurable. It restores the selected best validation checkpoint rather than the last epoch unconditionally.

Sampling modes are `uniform` and `decision_balanced`. The latter gives a configurable fraction of samples to states with a legal group request, including post-clearance selection, while retaining hold-only states. It resamples states; it does not rewrite actions, invent rewards or make clearance optional. `cql_decision_fraction` has no balancing effect under uniform sampling.

Diagnostics separate:

- Hold-only states mandated by empty queues/timers/startup.
- Voluntary choice states where Hold and at least one switch request are legal.
- Post-clearance selection states where a group request is compulsory and Hold is masked out.

Use voluntary Hold rate on switch-eligible states when diagnosing Hold preference. Counting compulsory green selections as voluntary switches would hide that bias. Lower TD loss, more switches or a balanced bar chart alone do not establish lower waits or better traffic flow.

### Local live DDQN

`traffic_rl_env.py` launches `build/traffic_training.exe` and communicates synchronously through stdin/stdout. It is not a class-only queue surrogate. The protocol includes:

```text
RESET <seed> [setting value ...]
STEP <action> [optional per-agent binary requests ...]
QUIT
```

Responses are JSON containing observation/masks, actual elapsed time/reward, episode settings and diagnostics. `reset()` returns observation/info. `step()` returns observation, per-group rewards, terminated, truncated, info. The joint trainer uses the scalar reward in info. Group-summary observations can be 2-D while camera observations are flat; recording/export flatten in the declared order.

`ONLINE_STEPS` counts environment actions across episodes. It is neither simulated seconds nor wall-clock seconds. `ONLINE_DURATION` limits each episode in simulated seconds. A step can include complete safety phases; an offline epoch is another unit entirely.

Live training uses epsilon-greedy **legal** action exploration, a replay buffer, online/target networks and actual Native transitions. It logs actual sampled traffic settings and learning progress, including `live_episode_settings.jsonl` and `live_progress.jsonl`. Automatic safety interventions are counted and excluded from voluntary-action learning.

If the live reward, switch penalty or controller contract differs from the original dataset, old offline rows are excluded from live replay. The loader preserves the original dataset contract even after live metadata is updated. Repeated fine-tuning must not accidentally re-enable incompatible replay. The final export reflects the live contract when live training ran.

### Paths and configuration precedence

| Setting | Required meaning |
| --- | --- |
| `root_dir` / `ROOT_DIR` | Indexed dataset folder, including session metadata; not the project root unless data actually lives there |
| `output_dir` / `OUTPUT_DIR` | New model/report/live-data output folder |
| `project_root` | Local repository containing scripts and built runner |
| `live_map`, `live_nodes`, `live_signals` | Matching scenario assets for the Native live environment |
| `live_groups` | Optional group assignment string in signal-ID order |
| `resume_weights` | Compatible exported TorchScript `.pt` for initializing local fine-tuning |

Notebook **Title 3** constructs `cfg` with explicit values, overriding corresponding `TrainConfig` class defaults. Edit Title 3 or apply `cfg.field = value` overrides immediately after it and before dataset/model/training cells. Personal notebook paths/budgets are not universal project defaults. Timers/calibration are taken from the validated dataset; changes to those dynamics need matching data or an intentional supported live transition.

### Warm-start existing weights

The local notebook's `RESUME_WEIGHTS` workflow loads tensors from a validated TorchScript export into the current implementation, skips offline CQL, and runs configured live DDQN. It validates architecture, camera/group layout, normalization buffers, group order and minimum green. Use a fresh output/live-data directory when changing reward/controller contract. Optimizer and replay state start fresh; this is not exact optimizer-state resume.

Older green-history weights can initialize the new late-selection implementation with compatible parameter shapes and then be fine-tuned/re-exported. Older inputs without green history retain their committed compatibility mode; matching the number of parameters is not sufficient for an arbitrary upgrade. Existing weights do not learn the new behavior merely because the viewer was rebuilt.

### Local and Colab notebooks

| Notebook | Intended work |
| --- | --- |
| `training script/train 1232026.ipynb` | Offline CQL plus optional real local Native DDQN and compatible warm-start |
| `training script/train 1232026 colab.ipynb` | Self-contained Python-only Colab offline CQL/export; no local simulator/compiler/platform setup or live fine-tuning |
| Other older notebooks | Legacy formats/experiments; inspect their exact contract before use |

The Colab edition embeds current camera/model/loader/export logic. It can train compatible new schema-9 data without a local C++ process. A GPU is optional; CPU paths exist. Real physical camera image classification and an external live signal-hardware adapter are not delivered by either notebook.

The local notebook now exposes its effective settings once, in 3A (paths/resume/live switch), 3B (offline/shared learning), 3C (live traffic/training), and 3D (greedy simulator validation). `scripts/local_notebook_configuration.py` supplies these cells to the notebook generator; do not reintroduce a later cell of hidden `cfg.*` overrides. Title 6 uses `RUN_LIVE_TRAINING` instead of requiring users to comment/uncomment the trainer call. The current user's paths and effective values were preserved during consolidation.

`online_validation_interval > 0` enables separate greedy Native rollouts before live learning, periodically, and at its final step. Validation seeds are reserved from live training and checked against offline train/test seeds. The independent runner uses fixed cap/duration/seeds and the configured base speed/spawn/timer/reward/cleanup profile, without the training episode's random speed multiplier. It does not update weights, replay or the training RNG/episode. It writes per-seed metrics and physical reward cost rates to `live_validation.jsonl` with a training-run ID; episodes are under `live-validation/`. The helper default interval is 0 for compatibility; the visible notebook enables it in 3D when live training is selected.

By default the model with the lowest mean undiscounted physical reward cost per simulated second is restored after live training. `live.exported_live_step` and `live.exported_checkpoint_selection` identify the weights Title 8 actually exports. Step 0 may win; offline `best_epoch` remains a separate CQL-stage field. Title 7 displays validation traffic metrics/plots. Evaluation is implemented in `evaluate_live_policy` / `train_live_ddqn` in `scripts/classification_notebook.py`, with real-runner and checkpoint-selection coverage in `tests/LiveValidationTests.py`. The Colab generator explicitly excludes these local evaluation helpers.

Each completed live validation now uses `save_live_checkpoint` to export verified TorchScript/ONNX policies under `OUTPUT_DIR/checkpoints/<training-run-id>/step-<step-number>/`, recording the path in the validation result and history. It uses the actual validation recorder metadata rather than stale offline metadata, preserving schema-9 late selection and camera calibration after live conversion. An export failure is logged explicitly without discarding valid traffic measurements. `save_live_recovery(q_net, cfg)` can export the still-live notebook model after an exception using the latest started episode's metadata. Its default output is a new directory under `PROJECT_ROOT/build/recovered-policies/`; it never overwrites the primary export. Live step errors attempt this recovery automatically and must not replay `STEP`, because the simulator may have advanced before a recording failure. Recovery/periodic exports are weights-only continuation: optimizer/replay and exploration schedules restart. See `training script/README.md` for the existing-kernel recovery cell. `tests/LiveCheckpointTests.py` verifies Native metadata, reloaded predictions, unchanged model/RNG and no action retry. Colab excludes both checkpoint/recovery helpers and remains offline-only.

The local notebook also supports measured **CQL-epoch** traffic validation. `CQL_VALIDATION_EVERY_EPOCHS` in 3D defaults to 1; 0 retains TD-only offline training. `make_cql_traffic_validator` builds a Native evaluator with the dataset's controller/reward contract and the configured validation traffic. A callback to `train_offline_cql` runs after measured epochs without changing replay, gradients or RNG state. When present, its physical traffic cost selects the offline checkpoint and early-stopping checks; without the callback, the original held-out-TD selection remains. The Colab generator removes this Native callback factory and these controls, keeping its offline path simulator-free.

`scripts/training_performance.py` is a pure plotting/CSV module embedded with the other notebook helpers. It uses an Agg canvas without opening a GUI, and optionally updates persistent IPython display slots. Training refreshes PNGs/CSV at episode ends, progress intervals and validation checkpoints; repeated identical live snapshots are skipped. `live.episodes` records real mean/max accumulated stop, current per-light waits, camera delay, completions, demand, cleanup/collision counters, exploration/greedy Hold counts and episode-average loss. Partial final episodes remain visible and marked. Separate CQL-epoch and DDQN-checkpoint charts use greedy fixed-seed rollouts; exploratory randomized training episodes are not presented as controlled policy comparisons.

Title 7 saves `offline.history` and live histories to the report and displays all available traffic plots; Title 8 bundles their lightweight PNG/CSV/summary artifacts. `scripts/plot_training_performance.py` can recreate graphs from an older report without simulation or learning. Missing historical measurements remain unknown and show **Not recorded**. Tests in `tests/TrainingPerformanceTests.py` cover metric arithmetic, old reports, actual Native epoch rollouts, plotting and offline traffic-checkpoint restoration. No observation dimensions, rewards or safety timing changed for these diagnostics.

## 12. Export, policy loading and camera overrides

The standard export contains:

```text
traffic_policy.pt
traffic_policy.onnx
matching .json sidecars
model_meta.json
training_report.json
traffic_policy_bundle.zip
```

TorchScript stores its deployment contract in the `traffic_policy.json` extra file; ONNX uses the `traffic.policy` metadata property. The export includes trained normalization, dimensions/feature names, action mapping, camera layout, timer/calibration values, controller mode, reward/cleanup profiles and preprocessing identity. Raw tensors alone cannot identify physical camera distances.

Exporter checks compare TorchScript/ONNX outputs against the network on observed states and safety probes: queued/empty approaches, immature green, Tg, yellow, Tr, inactive groups and new selection boundaries. A shape-only export check is insufficient.

`PolicyRuntime` starts `rl_policy_worker.py` with the chosen interpreter/model family. The worker loads supported TorchScript or ONNX, resolves embedded/sidecar metadata and returns the expected contract. Current late policies advertise worker **V9 HOLD**; V5–V8 cover earlier classifier/camera/history behavior. Additional older DQN/dueling, continuous-duration and multi-agent interfaces remain recognized in explicit compatibility paths. These worker versions are not identical to every historical dataset schema number.

Inference uses recorded/runtime masks intersected with the network's hard mask. The C++ controller still owns actual phase transitions. The model cannot bypass timers by producing a larger Q value for an illegal action. Signal IDs and group bindings must match; do not fix mismatches by padding inputs or renaming a sidecar's schema.

Metadata resolution protects model architecture/layout/controller/preprocessing fields from conflicting configuration. Complete embedded metadata takes precedence over unrelated sibling metadata, with supported explicit matching sidecar controller overrides. Inspect `merge_embedded_config()` when changing precedence.

Camera UI behavior intentionally avoids silently restoring a default range on every load/start:

- Current configured calibration is preserved by default when loading weights.
- **Use camera settings from weights** applies the weight calibration explicitly.
- **Use camera settings on load** opts into applying it on future loads.
- Later user calibration edits survive controller restart and saved-configuration restoration.
- A saved `.traffic` configuration restores its explicit overrides.

Changing ROI/cutoffs changes the meaning of class inputs. The feature shape staying unchanged does not establish equivalent observations.

## 13. Saved `.traffic` configurations

The Configuration section and File menu save/load a complete setup. Bundles embed map pixels/scale, node/lane network, signals/groups/timers, distributions, demand/seed/population options, engine/routing/recovery settings, training/testing/RL preferences and view/editor settings.

Optional embedded policy files include weights and matching metadata/external-data companions. Runtimes remain external: the receiver still needs Python/dependencies and SUMO if selected. Machine-specific interpreter/output paths may need adjustment.

Load validates version/checksums/lengths/assets/settings/backend readiness before replacing the scene. Save writes atomically. Extracted asset names are confined to owned storage; bundle entries are data, not arbitrary extraction paths. Loading starts a **fresh paused episode**, not a saved live fleet or partially finished training/test run. Existing in-memory result history is retained.

When saving during recording, preserve authored demand and original fixed/manual schedules rather than temporary randomized node rates or externally held phases. Older bundles default newly introduced options compatibly, including retaining committed control where the old contract requires it.

## 14. Evaluation, testing and results

The UI Testing section supports Native/SUMO, fixed-time, RL-controlled and paired runs. Stop criteria are simulated duration, completed-vehicle count or whichever comes first, with repetitions, fixed/incremented seeds and a vehicle cap. Paired trials reuse the same offered-demand schedule for the seed and compare controllers against the same authored scene.

Duration is simulated time. Native can clamp a last requested tick to its time bound; SUMO timing is quantized to its step and reports requested/effective duration. Completion targets are checked after a tick and can overshoot when multiple trips finish together. A count-only test needs a manual/time fallback if the target cannot be reached.

Results stay in the current app session across batches/resets. CSV export persists snapshots and rejects incompatible existing headers instead of appending malformed rows. Manual snapshot and batch-test CSVs have different column contracts. Report at least throughput, mean/max stop, active/pending/offered/inserted counts, collisions, removal and special-completion counters alongside controller/scenario/seed settings.

The headless `evaluate_traffic_policy.py` restores classifier model settings and compares on new seeds. Its `fixed_green` baseline is a timed-service/request baseline using eligible queued groups and full safety timers; it should not be described as an identical copy of every UI authored fixed-time program. It reports voluntary holds, switch requests, stop costs, throughput and physical collisions, and guards against known training-seed overlap.

Do not select weights solely because training TD falls, held-out TD falls, Hold frequency decreases or more trips disappear. Evaluate actual held-out traffic rollouts with comparable demand, calibrated cameras and equal removal/completion rules. Include both lone-vehicle and busy/asymmetric traffic cases when investigating adaptability and starvation.

## 15. Build and execution

The supported desktop build is Windows x64 with MSYS2 UCRT64 GCC, CMake 3.20+ and Ninja. ImGui is a Git submodule. The documented executable name is `traffic_lab.exe`; local old builds can have other names. The **target** remains `traffic_ui`.

From PowerShell in the checkout, after installing the tools/submodule:

```powershell
$env:Path = "C:\msys64\ucrt64\bin;$env:Path"
git submodule update --init --recursive
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --target traffic_ui traffic_training --parallel 4
.\build\traffic_lab.exe
```

Close the target viewer before relinking it on Windows. Changing `TRAFFIC_UI_OUTPUT_NAME` allows another executable name, but an old binary elsewhere still contains old code. Configure in a clean build directory when changing source checkout/toolchain/generator. The core/headless library has non-Windows build paths with libpng; that does not make the Win32 desktop/SUMO adapter portable without further work.

Optional training/runtime setup:

```powershell
py -3.13 -m venv .venv-rl313
.\.venv-rl313\Scripts\python.exe -m pip install -r requirements-training.txt
py -3.13 -m pip install --target build/sumo-runtime -r requirements-sumo.txt
```

`requirements-training.txt` includes the inference requirements plus PyTorch/ONNX/plotting. SUMO requirements currently pin `eclipse-sumo` and `traci` to 1.28.0. C++ runtime communication is still TraCI from C++, not Python `traci`. Use the exact interpreter selected in the RL panel; installing dependencies into another Python environment will not fix its imports.

Illustrative new Native camera recording command, from the checkout:

```powershell
.\build\traffic_training.exe --map Map/4_Lanes.png --nodes Map/4_Lanes.nodes --signals Map/4_Lanes.nodes.signals --groups "0,1,0,1,2,3,2,3" --output build/data-camera-v9 --observation-schema cameras-timed --late-selection true --reward-profile sum_max_wait_v3 --switch-penalty 0 --group-order free --episodes 3 --seed 101 --duration 600 --max-vehicles 130 --tg 5 --yellow 3 --tr 8 --min-green 5 --max-red 0
```

This is an example configuration, not a claim that those timers/cameras are calibrated for a real junction. Set physical calibration/demand deliberately and use fresh output folders for changed contracts. `--append false` requests an empty new dataset; the runner otherwise appends when reusing output.

## 16. Tests and validation workflow

CMake registers optional Python integration tests when `TRAFFIC_RL_PYTHON` exists at configure time. Its usual Windows default is `.venv-rl313/Scripts/python.exe`; reconfigure after creating it. Set `-DTRAFFIC_RL_PYTHON=...` for a different environment. SUMO tests require the actual runtime and working local TCP.

Build required test targets first. Useful checks include:

```powershell
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure -j 1 -R "^(tg_training|max_red_training|group_order|late_selection|training_data)$"
ctest --test-dir build --output-on-failure -j 1 -R "^(late_decision_training|dataset_augmentation|adaptive_wait_reward|hold_bias_training|live_randomization)$"
```

Run focused checks appropriate to the change; use the full suite with all dependencies when broad engine/runtime behavior changes. Avoid simultaneous relinks/runs of the same Windows test executable or multiple Ninja jobs mutating one build directory.

| Change area | Tests/source of evidence to inspect |
| --- | --- |
| Timer commitment, clearance and max red | `TgTrainingTests.cpp`, `MaxRedTrainingTests.cpp`, `GroupOrderTests.*`, `LateSelectionTests.cpp` |
| Dense discounting, new masks, old-weight upgrade, live/export integration | `LateDecisionTests.py`, CTest `late_decision_training` |
| Rewards, green history, stop resets and queue changes | `AdaptiveRewardTests.py`, `WaitFairnessTests.*`, `CameraTimingTests.py` |
| Per-camera observations and exports | `CameraObservationTests.py`, `PracticalTrainingTests.py`, `NotebookPolicyTests.py` |
| Hold diagnostics and decision sampling | `HoldBiasTests.py` |
| Augmentation, inverse remapping, fixed-order restrictions, split safety and short CQL run | `DatasetAugmentationTests.py`, CTest `dataset_augmentation` |
| Random episode variables/speeds/cleanup | `TrainingEpisodeDataTests.py`, `LiveRandomizationTests.py`, `SpeedSamplingTests.py`, `JunctionCleanupTests.py` |
| File append and portable setup archives | `TrainingDatasetTests.cpp`, `ConfigurationBundleTests.cpp`, configuration UI smoke modes |
| Results/manual/green completion and paired comparison | Results/testing/green-completion/manual-deletion C++ and UI tests registered in CMake |
| Native following/mask/signal behavior | Car-following/geometry, signal-compliance, lane-routing, junction and telemetry tests |
| SUMO and engine switching | Actual SUMO integration and `SumoUiSmoke.cpp` modes; generated process/network logs |
| Optimization preserving trajectories | `simulation_benchmark` state digests and [PERFORMANCE.md](PERFORMANCE.md) |

**Notebook test caution:** some notebook integration tests execute saved configuration/training cells. A user's notebook can contain real dataset paths and a large live-step budget. Inspect the test before running it wholesale. Use fixture-based tests that override paths/budgets and do not launch an unintended long training job. Do not regenerate notebooks as a test side effect without reviewing the changes.

This handoff documents existing test coverage. It does not claim the complete current suite or a long training/soak experiment was rerun while writing it. The latest augmentation implementation was checked with six targeted tests, including current schema loading and a short CQL run. Historical benchmark tables are dated evidence, not a guarantee of the current machine's performance.

## 17. Maintaining Python and embedded notebooks together

The notebooks embed helper source so they can work independently of a checkout. Editing only a Python module leaves notebook code stale; editing only an embedded class leaves CLI/worker logic stale.

When changing observations, model masks, reward processing or export:

1. Make the source changes in `camera_observations.py`, `classification_notebook.py`, `export_notebook_weights.py` and other affected modules.
2. Update C++ feature writers/controllers/recorders and the worker protocol if the contract changes.
3. Refresh the local notebook's embedded helper/export cells. Keep personal Title 3 values and existing work intact unless the requested change requires editing them.
4. Refresh the separate Colab helper/export cells using the generator's offline stripping rules. Verify it retains no live simulator path/runtime dependencies.
5. Test source and embedded versions on small fixture data, export both formats and load through the actual runtime path where relevant.
6. Update the schema/controller/preprocessing/reward documentation and compatibility tests together.

`sync_classification_notebook.py` and `create_colab_notebook.py` are generators, not harmless read-only validators. They can replace configuration/cell contents and outputs. Review their behavior and preserve user edits before invoking them. The Colab generator reads the local notebook and writes a separate file; it must not overwrite the local original.

The deployment eligibility rule has multiple implementations that must remain equivalent: C++ `HoldSignalController::annotate`, NumPy `classified_action_mask`, Torch `TrafficQNetwork.compute_action_mask`, runtime worker checks, and the standard-library augmentation validator. Exercise normal, locked, fixed-order, selection and empty-fallback states when changing any one of them.

## 18. Invariants, limitations and common mistakes

### Preserve these invariants

- Full physical safety timers remain hard constraints in every training/inference path.
- A forced safety override is never silently recast as the agent's voluntary choice.
- Inactive timer signs and the late-selection zero marker remain distinguishable.
- Camera identity/order, group membership, feature widths and actions travel together through all transformations.
- Simulation/episode time differs from wall time, training epochs and environment-step counts.
- Current since-light stop timers, current stopped bursts and lifetime/trip statistics remain separate.
- Whole-seed data separation survives augmentation and live replay.
- Model metadata describes the graph/data actually used; changing a label alone does not convert it.
- Dataset import failure leaves replay/priorities/ring position and used seeds unchanged; retrying cannot duplicate a partially committed batch.
- Native transition duration agrees with the actual episode-clock advance. Validate all traces, including startup steps, and match export bindings to the network's membership buffer rather than input width alone.
- Both Python training APIs use `native_runner.py` to select the configured single-config or Release output. Do not restore hard-coded build-root paths that can select an old executable after a generator change.
- Preserve finite positive reward scales from recording metadata through export. Equal reward-version labels do not make different scales compatible for live/offline replay; compare full profiles and refresh embedded notebook helpers together.
- Saving/loading or optimizing code must not silently change demand, camera framing or enabled removal/completion rules.

### Implemented boundaries and unresolved validation questions

- Real image classification, camera networking, signal hardware communication and field safety certification are outside this repository's current classifier-policy pipeline.
- Native and hybrid SUMO results are not numerically interchangeable. Source/test coverage documents specific scenarios, not universal jam prevention or guaranteed improvement.
- New reward/late-selection behavior needs appropriate data/fine-tuning and held-out traffic comparisons. Existing saved weights retain the behavior they learned under their contract.
- Heavy voluntary Hold preference can reflect data coverage, learned clearance costs, reward/discount choices and overfitting. Additional epochs or permutation copies alone do not establish a fix.
- Queue-free groups are voluntarily masked. A lone approaching vehicle may need to stop/be classified nonempty before requesting its group through the classifier-only policy.
- Optional maximum red can force service but can also dominate action coverage when its threshold is infeasible for the configured group count and full timers.
- Permutation augmentation assumes symmetry; arbitrary mixing of unrelated camera histories, phases and actions would corrupt transitions.
- Dataset append storage is more permissive than model-level contract validation. Use separate datasets/models for genuinely different contracts.
- Bundled setup files carry geometry and optionally weights, but do not install runtimes or resume a live training optimizer/fleet.
- Some historical docs and notebook introductory text lag the supported current schema. Verify executable logic, metadata and tests before copying an old example.

### Frequent failures and their likely causes

| Symptom | First things to inspect |
| --- | --- |
| Dataset not found after setting `root_dir` to the checkout | It needs the actual indexed dataset/session folders |
| Editing `TrainConfig` defaults seems ineffective | Title 3 or a later `cfg` assignment overrides them |
| Model width appears correct but live loading fails | Signal IDs, camera membership/order, preprocessing/controller mode and recorded timers |
| Camera distance changes unexpectedly on policy load/start | Camera-on-load toggle, matching/embedded metadata, saved configuration overrides and old region rebuild code |
| Hold dominates plotted action counts | Separate hold-only, voluntary choice and required post-clearance selection populations |
| Fine-tuning excludes offline replay | Live reward, switch penalty or controller contract differs from the source dataset |
| Mandatory timers look like agent mistakes | Check macro duration and dense reward trace; do not simply remove physical waiting |
| Augmented validation looks unusually good | Verify source seeds were preserved and no row-based split leaked copies |
| Inference waits forever at all-red selection | Worker reply must be applied to the controller, not immediately trigger another identical request; inspect epoch/decision-kind checks |
| Live code ignores new reset settings | Rebuild `traffic_training`; Python verifies actual returned episode settings |
| Linker cannot replace an executable | Close that viewer/test process; distinguish old executable aliases from the current target output |
| SUMO test cannot connect | Actual runtime/netconvert readiness, local TCP permission, owned-process logs |
| Reported throughput improves through clearing/deletion | Compare destination, manual completion, green completion and removal counters separately |

## 19. Starting a new task with another AI

Give the collaborator this document, the relevant checkout changes, the actual scenario assets or `.traffic` file, and a small representative dataset/model bundle when needed. Do not provide only loose weight tensors or a combined JSONL without its indexed metadata.

A useful task handoff identifies:

- Desired behavior and the engine/controller mode being changed.
- Current dataset schema, observation name, reward profile and camera/group layout.
- Actual timers/camera calibration/removal policy, not an assumed default from an old screenshot.
- Relevant paths, build target/executable, interpreter and dependency setup.
- Reproduction seed, scenario, test/rollout evidence and the acceptance criteria.
- Which files are already modified by the user and must be preserved.

For a new feature spanning simulation and learning, trace it end to end: **C++ state → observation/metadata → recorded transition → loader/model/loss → export contract → worker/runtime → C++ controller → held-out rollout.** Completing only the UI field or only the notebook is not a complete implementation of that pipeline.

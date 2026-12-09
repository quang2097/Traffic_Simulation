# Queue and wait data for traffic-light reinforcement learning

**New UI default:** schema 9 supports separate camera queue classes and ages, group timers and green history, with late green selection after clearance. **Tg (5 s)** remains configurable. Earlier schema layouts remain available for compatible models. Use the [practical RL guide](PRACTICAL_RL.md) for recording, CQL/Double-DQN training, live fine-tuning, export and evaluation. The 14-feature traffic-v2 contract below is retained as an explicit legacy format.

## Schema 9: total delay, time-consistent learning and late green selection

New classifier recordings use schema 9 by default in the UI and headless runner. It preserves schema-8 input dimensions and feature order, but has a new action contract: `controller_mode: late_green_v1`, with observation names `traffic_queue_cameras_v4` and `traffic_queue_class_v3`. Older models and recordings remain committed-phase contracts. The Python environment API preserves that legacy mode unless passed `late_selection=True`; the updated local notebook opts in automatically for models with green-history inputs.

A free-order switch has two recorded decisions. The first ends the current green and runs the full Tg → yellow → Tr sequence. The next observation is all-red with the pending group's Tr marker exactly 0. Only then does a separate `select_green` action choose a queued group using fresh observations; Hold is masked out. An all-empty selection has one deterministic fallback. Fixed-order and forced maximum-red service commit their required target after full clearance. The minimum-green clock starts on actual green activation. Changing the selected destination never restarts, cancels or shortens safety timers.

`sum_max_wait_v3` costs summed camera-visible stopped-vehicle seconds plus the integral of `(current_max_stop_s / 10)^2`. It has no mean denominator and defaults to zero extra switch penalty. Incoming zero-wait vehicles cannot dilute it. Raw vehicle clocks and cost accumulation continue through safety locks. Crossing a stop line resets the vehicle's current stop timer without refunding accumulated costs. The existing mean stop fields remain reporting statistics, not reward terms or additional policy inputs.

Each transition includes `decision_kind` and `next_decision_kind`, plus a dense `reward_trace` of `[offset_s, duration_s, positive_cost]` intervals. `reward_discounting: continuous_rate_trace_v1` declares that interval costs are treated as average rates during each physics interval. For per-second discount gamma, the learning reward is minus the sum of `gamma**offset * cost * expm1(log(gamma)*duration)/(log(gamma)*duration)`. The factor is 1 for gamma=1 or instantaneous costs. The bootstrap uses `gamma**duration_s`. This makes equivalent time/cost traces independent of macro-step packaging. Raw `reward` remains negative physical total cost for auditing.

The validator checks trace coverage, cost sums, decision masks, model/controller mode and reward profile. Schema 9 data must not be merged with other contracts for one model. Existing tensors can warm-start a new network with the new masks, but old exported inference graphs retain their original behavior. See the [notebook fine-tuning workflow](<../training script/README.md>).

## Expand group and camera orientations with Python

Use `scripts/augment_traffic_dataset.py` to create permutations of existing classifier recordings (schemas 5–9). It needs only Python 3.10 or newer; no simulator, GPU, PyTorch or other packages. Run it before training, then point the local or Colab notebook's `ROOT_DIR` at the output folder.

Preview the number of copies without writing files:

```powershell
python scripts/augment_traffic_dataset.py "D:/datasets/traffic_raw" --camera-permutations --dry-run
```

Create all compatible group arrangements and within-group camera arrangements:

```powershell
python scripts/augment_traffic_dataset.py "D:/datasets/traffic_raw" --output "D:/datasets/traffic_augmented" --camera-permutations
```

With four free-order groups and two cameras each, this produces `4! × (2!)⁴ = 384` permutations per source episode, including the original orientation. Omit `--camera-permutations` for only the 24 group arrangements. Camera slot order is the recorded signal-ID order, including when cameras of different groups are interleaved. Groups with different camera counts cannot exchange places. Fixed-order data permits only cyclic rotations that preserve its order; four identical group layouts allow four rotations, or 64 variants with two-camera swaps.

Permutations apply to an entire episode. Current/next observations, queue classes and ages, last-green clocks, timer markers, actions, masks, agent actions and per-group rewards move together. Hold, raw rewards, reward traces, durations, forced-switch flags and terminal boundaries retain their meanings. Every copy gets a unique indexed session ID and provenance in its `metadata.json`. Original seeds are preserved, so **all copies of a source seed stay in the same split** with the existing trainers. A random row-based split would leak copies into held-out data and should not be used.

The exchange assumes comparable approach service dynamics: lane capacity, turning behavior and clearance characteristics. Matching camera counts alone cannot establish physical symmetry. Restrict the groups if the junction has different approach types, using the **1-based UI group numbers**:

```powershell
python scripts/augment_traffic_dataset.py "D:/datasets/traffic_raw" --output "D:/datasets/traffic_augmented" --equivalent-groups "1,3;2,4" --camera-permutations
```

Here only Groups 1/3 and 2/4 may exchange places. Omitted groups stay fixed. The script caps expansion at 10,000 variants per episode; `--max-variants` changes the explicit limit. Use `--dry-run` to check row counts and estimated transition-file bytes first. Permutations may yield identical values where cameras or groups have identical recorded histories; they are not independent new traffic scenarios. New queue levels, vehicle interactions and asymmetric junction behavior still need simulation data and rollout evaluation.

The source folder remains untouched. The output must be a new, separate folder. The script reads a combined index once, preserves complete episodes, and publishes only a finished output. Output contains one combined `transitions.jsonl`, per-session metadata/camera calibration, and `augmentation.json`. It intentionally omits duplicate run transition files and physical map/vehicle CSVs: these are derived training samples, not re-simulated map recordings. Keep the raw data for simulation replay and evaluation.


## Randomized vehicle limits and episode resets

Open **Training data → Training episodes and vehicle limits** before recording:

- Enable **Automatically reset training episodes** and set **Reset after simulated seconds**. Pausing does not consume this interval.
- Enable **Randomize maximum vehicles per episode**, then set the inclusive minimum/maximum limit (1-10000). This limits vehicles present at once, including pending SUMO insertions.
- Optionally enable **Randomize seed on each training reset**. Each episode then gets a different seed. Otherwise every reset keeps **Starting seed**.

Starting seed also controls the randomization sequence: restarting collection with identical settings reproduces the same sequence of limits and seeds. The first episode samples its enabled variables too. With automatic reset disabled, the variables are still sampled when recording starts or when you choose **Reset training episode now**. **Reset traffic** has the same episode-reset behavior while recording. Manual resets preserve pause; automatic resets continue playback.

A reset finishes and publishes the current episode before clearing traffic. Vehicles, pending insertions, simulation/controller clocks, spawn clocks, wait tracking, counters and action state restart. Minimum green and Tg/yellow/Tr guards start afresh. Every episode has its own session ID and terminal/truncated transition; later episodes append to the same dataset, including when the first episode used New dataset mode. Stop recording ends automatic resets. A save/restart failure stops the sequence and preserves the per-run recording for recovery.

`metadata.json` records the actual `seed`, `max_vehicles`, `episode_index` (within the collection batch), `episode_base_seed`, reset interval and randomization settings/range. Transitions also carry the actual `max_vehicles` and episode index; `environment.json` retains the actual `vehicle_limit`. These are scenario settings, so input features and safety rules do not change. Both trainers accept episodes with different population limits and split by their actual seeds. Configuration files preserve the episode controls; older configurations keep automatic/randomized episodes off.

## Vehicle speed sampling

**Training data → Vehicle speed sampling** exposes each type's mean desired speed and standard deviation, in **m/s**. The type order is Bike, Motorbike, Car, Truck, Bus. Multiply by 3.6 for km/h. Every new vehicle draws from its type's Gaussian distribution; draws are clipped to 0.05-50 m/s. Standard deviation zero gives a constant desired speed for that type.

Optionally enable **Randomize speed factor per episode** and configure the factor range. Each episode/reset samples one factor and multiplies all base means and standard deviations by it. Base profiles stay as entered, so scaling does not compound across resets. Invalid combinations that exceed supported speed ranges are rejected before recording. Starting seed reproduces the factor sequence alongside the other episode variables.

Effective means/deviations are written to `vehicle_profiles.csv`. Episode metadata/transitions include the actual `speed_factor` and randomization recipe. Saved configurations retain base profiles and the episode speed controls. Existing recordings/models retain their observation formats; speeds are simulation conditions, not extra policy inputs.

These are **desired free-flow speeds**. Road speed limits, acceleration, traffic, turns and red lights still affect actual speed. The panel shows your map's road-limit range; edit road speeds if they would cap the conditions you need. Native and SUMO use the configured per-vehicle samples.

The local DDQN notebook has equivalent speed controls in Title 3, including an optional live-only road-limit override. See [live speed settings](RL_CONTROLLER.md#live-vehicle-speed-settings).

## Built-in maximum-wait penalty and green history

Schema-8 compatibility recordings retain the earlier committed-phase contract. New classifier recordings use schema 9. No extra checkbox is required. Existing camera/group aggregation controls select only how queue classes are represented.

The simulation tracks `current_max_stop_s`: the largest **stop timer since the last light** among vehicles currently present. This is not the lifetime maximum recorded in trip results. The current maximum can fall as a waiting vehicle crosses a stop line or leaves. The per-vehicle timer accumulates stopped seconds and retains that accumulated value while rolling toward the light; it resets at the forward crossing.

The earlier `mean_max_wait_v2` objective starts charging urgency immediately. Its instantaneous cost is camera-visible stopped-vehicle count plus `current_mean_stop_s / 10` plus `(current_max_stop_s / 10) ** 2`. The mean is over all active vehicles' stopped seconds since their last light, including zeros. The maximum term protects a lone waiting vehicle even in light traffic. Both are privileged training measurements, not neural-network inputs. New recordings default to `sum_max_wait_v3`, described above, which removes this mean term.

The tracker integrates these costs over simulated time. Linear growth is integrated analytically between observations; changing populations use adjacent samples. A single waiting vehicle at 10 seconds incurs a rate of 3 units/second when visible to its camera; at 30 seconds the rate is 13. The actual-switch penalty defaults to **0**, so there is no extra cost for requesting another group. Waiting incurred during Tg, yellow, Tr and minimum green remains part of the objective. These mandatory timers and legal-action masks remain enforced. Maximum-red enforcement remains a separate optional hard rule.

Group rewards share the global mean/maximum cost among active groups so their sum equals the joint reward. The previous `max_wait_v1` objective, with its 60-second threshold, remains available through `--reward-profile max_wait_v1` for compatibility. Older observation layouts remain available independently of the reward profile.

Each group also tracks `time_since_green_s` and `last_green_at_s`. The elapsed clock resets when the group enters green, then increases through green, yellow and red until the next green. Groups not yet served use time since episode start, with `last_green_at_s = -1`. Restarting an episode clears the histories. The input clock is elapsed simulated seconds, suitable for a real controller's local clock.

New camera observations are all queue codes, all queue ages, then `[phase, phase_age_s, tr_remaining_s, tg_remaining_s, time_since_green_s]` per group. Their width is **2 × cameras + 5 × groups**: eight cameras/four groups use **36 inputs**. Group-summary observations use `[queue_code, phase, phase_age_s, tr_remaining_s, tg_remaining_s, time_since_green_s]`, or **24 inputs** for four groups. Actual per-vehicle waiting measurements supply the training reward; they are not additional sensor inputs to the classification-only policy.

Transitions include current/next maximum stop and mean stop, cumulative cost deltas, group elapsed clocks and last-green timestamps. `delay_reward_components` contains the complete v2 decomposition into stopped-vehicle seconds, mean-wait cost, maximum-wait cost and actual-switch cost. Metadata embeds `reward_version: mean_max_wait_v2`, the scales, weights, population and curve. Both notebooks validate the profile and full reward sum and export that contract in TorchScript/ONNX weights. The schema-8 observation width is unchanged.

Use a **new dataset folder and retrain**. Older datasets retain their original rewards/layouts and must not be mixed with schema 9. New headless defaults and `--observation-schema practical` / `cameras-timed` use schema 9; `--late-selection false` retains schema 8. Compatibility names are `practical-v1` (schema 5), `cameras` (schema 6), and `cameras-v2` (schema 7). Older weights still load with their original input contract.

## Queue-state timing and stop timers

Earlier separate-camera recordings use **schema 7**, `traffic_queue_cameras_v2`. Inputs are all camera `queue_code` values in signal-ID order, then all camera `queue_age_s` values in the same order, then each group's `[phase, phase_age_s, tr_remaining_s, tg_remaining_s]`. Width is **2 × cameras + 4 × groups**: eight cameras/four groups use **32 inputs**.

`queue_age_s` is simulated seconds since that camera's latest class change. Every change resets it to zero, including none → short, short → moderate and short → none. A stable empty camera also ages. Each episode starts fresh at zero; the first observed class initializes the clock without inventing a change. Camera clocks are independent of signal phase clocks. The model receives elapsed age, which also works with a real classifier and a local monotonic clock, rather than an absolute episode timestamp.

`transitions.jsonl` contains `camera_queue_age_s`, `camera_queue_changed_at_s` and their `next_` equivalents. `lights.csv` includes `queue_age_s` and `queue_changed_at_s`. **`camera_queue_changes.csv`** records every observed class change at physics-update resolution, even inside a long action transition: `time_s, signal_id, group, previous_queue_code, queue_code, previous_duration_s`. Times are simulated seconds from episode start; group indices in files start at zero.

The vehicle inspector's **Stop timer since last light** accumulates stopped seconds, retains the value while the vehicle starts moving, and resets when its front crosses the controlled stop line forward. Waiting summaries close the signal wait at that crossing, rather than waiting for the vehicle's rear. A later stop starts accumulating again. Trip-wide stopped totals and completed wait episodes remain available for results and reward calculations. Native and SUMO use the same crossing rule.

Both notebooks and the CLI trainer recognize schema 7 automatically and export compatible timed-camera weights. Existing schema-5/6 data and weights keep their earlier layouts. Use a new dataset folder for timed recordings; keep different observation schemas in separate training datasets. Group-summary mode retains schema 5 and does not supply per-camera ages. The batch runner selects the new format with `--observation-schema cameras-timed`; `cameras` retains schema 6 for older policies.

## Separate camera classifications

Enable **Training data → Separate queue class for each camera** (on for new setups). Each existing upstream signal observation region is one camera. Assign three signals/cameras to Group 1 to retain a pattern such as `[short, long, short]`; it is no longer replaced by the group's longest queue in the model input. The Training data and RL controller sections display each camera's current class and group.

The earlier schema **6**, `traffic_queue_cameras_v1`, uses **C + 4 × G** inputs:

1. One `queue_code` per camera, in ascending stable signal-ID order.
2. For each group in numeric order: `phase`, `phase_age_s`, `tr_remaining_s`, `tg_remaining_s`.

For eight cameras and four groups this is **24 inputs** and five actions (four group requests plus hold). Camera identities and their zero-based group assignments are explicit in `camera_layout`. Metadata also records `camera_count`, `observation_size`, and the complete ordered feature names. Every transition includes `camera_queue_code` / `next_camera_queue_code`; the existing group `queue_code` fields are diagnostics. `camera_groups.csv` must match the recorded layout.

Actions remain group-level. A voluntary request requires a red group with **at least one non-empty camera**, in addition to the selected fixed/free order and all timer interlocks. No camera measurements are dropped from the network input when calculating this eligibility rule. Maximum-red relief and the full Tg/yellow/Tr pipeline retain their existing behavior.

Both notebook editions automatically read either schema 5 or 6, size the network, validate camera order/groups, and embed that mapping in exported TorchScript/ONNX weights. Live fine-tuning uses the same schema and camera layout. Loading a camera model requires matching signal IDs/groups and rejects a changed binding instead of silently feeding another camera's class. Camera distance/cutoff controls keep their existing behavior.

Record a **new dataset folder** and retrain to use the additional inputs. Group-summary models/datasets remain supported; keep different schemas and camera layouts in separate datasets/models. Disabling the checkbox produces schema 5. Older saved configurations retain their previous group-summary recording setting.

Headless recording: add `--observation-schema cameras`. The Python environment accepts `observation_schema="cameras"`. The headless default `practical` remains schema 5 for existing clients; `legacy` retains the 14-feature format.

## Fixed or free group selection

Choose **Training data → Hold / switch and final Tr → Group selection order** before recording:

- **Free order** (default): request any assigned red group with a non-empty queue, for example `1 → 3 → 2 → 3 → 1`.
- **Fixed cyclic order**: requests may advance only to the next assigned group in ascending numeric order, wrapping to the first, for example `1 → 2 → 3 → 4 → 1`. Unassigned group numbers are omitted. Hold remains available, so this fixes the order rather than green durations.

Only one group receives green at a time in both modes. Minimum green and the complete `Tg → yellow → Tr` sequence remain mandatory. Empty red groups remain masked for voluntary requests. In fixed mode, an empty next group leaves only hold available; enabled maximum-red relief can advance to that group even when it is empty. With maximum-red relief disabled, the controller can keep holding until a legal request is available. In free mode, maximum-red relief continues to serve the oldest red group.

The existing **Traffic lights → Fixed-time group rotation** uses its configured durations and numeric cyclic order. The selection above affects hold/request training and grouped RL control.

The runner accepts `--group-order free` or `--group-order fixed` (default: free). The Python environment accepts `group_order="fixed"`. Every new transition, session metadata file, and live response records `group_order`. The observation stays at five features per group and actions remain group indices plus hold; no input conversion is required.

Both notebook editions and the CLI trainer read the order from the dataset, enforce it in the network's action mask, and include it in TorchScript/ONNX deployment metadata. Live fine-tuning inherits the recorded order. Use a separate dataset/model for each order; mixing orders is rejected. Older files without this field retain the previous free-order behavior. The simulator restores the order on model load and checks it before enabling control. Configuration files save it too; older configurations default to free order.

Use **Training data** in `build/traffic_classification.exe` to collect from a map you design. For many episodes without rendering, use `build/traffic_training.exe`. For agent-controlled rollouts, use `scripts/traffic_rl_env.py`.

Stage 1 CQL excludes `forced_switch: true` rows before normalization and learning, while raw records preserve them for auditing. Camera presets support 25 m (10/20 m class cutoffs) and 50 m (15/35 m), synchronized in metadata, camera CSV and named signal fields. Match the configured range to your physical ROI.

The practical workflow includes a trainer and model export; no traffic performance is assumed until held-out evaluation.

## Record from the app

1. Load/design a map, mark spawn nodes and destinations, and assign every lane's exits. Assign your physical lights and lane timers to up to 64 synchronized control groups. Saved linked groups are used automatically; camera group assignments can be edited in Training data.
2. Open **Training data**. Set the camera's maximum upstream range and the short/moderate queue cutoffs in metres. Set each light's group; camera width follows the stop line unless a custom region width was configured in RL controller.
3. Choose whether to enforce maximum red, then set its hold limit when enabled, green countdown **Tg**, yellow time, final all-red **Tr**, minimum green and decision interval.
4. Configure independent random spawn rates: seed, minimum/maximum vehicles per second, rate-change intervals, and quiet-period probability.
5. Select your dataset folder. Leave **Append to existing dataset** enabled to add runs, or disable it to require a new empty folder. Click **Start recording and run**. This resets vehicles to the selected seed. Each run gets a unique subfolder containing its original CSVs, transitions and scenario snapshots.
6. **Stop and finish dataset** finalizes the terminal transition, marks uncrossed waits as censored, and restores manual light timings and the original node spawn rates. A map/network/engine reset or closing the app also finishes the current run.

Random hold/switch exploration generates actions without requiring trained weights. Disable it to use the hold button and one request button per occupied group during recording. A change made by a manual request closes the preceding partial transition before recording the new action.

## Append runs to one dataset

Select the same dataset folder each time and enable **Append to existing dataset**. **Stop and finish dataset** finalizes the episode and adds its records to `<dataset>/transitions.jsonl`. Closing/resetting the app also finalizes an active run. The combined file is published only after the run finishes; the run's own files are written during recording.

Each new combined record has a `session_id` matching its run subfolder. Simulation times, vehicle IDs and wait-episode IDs remain local to that run. Terminal `done` records preserve episode boundaries. Practical runs use schema 5 with `5 * group_count` features and masks. With practical mode disabled, two-group runs retain schema 2 and 28 features, while larger legacy runs use schema 3 with `group_count`, `14 * group_count` observation values, and one reward/agent-action per group. Each record identifies its dimensions, so two-group and larger runs can share the append file; filter or pad them appropriately in your trainer. Read the **root combined file once** when training; also recursively reading the run files would duplicate those records. Look up each run's `metadata.json`, CSVs and map/network snapshots in its `session_id` folder.

An existing single-run folder can also be selected: its transition bytes and metadata are preserved, and new run folders are added beneath it. Original legacy combined rows may lack `session_id`; newly appended rows have it. If an older dataset has only episode subfolders, their finished transitions are included when its combined file is first created. Do not manually delete the combined file to add runs; choose that same folder and append.

Only one recorder can publish to a dataset at once. Incompatible, incomplete or unfinished transition files are rejected without changing existing records. Publishing writes a replacement file beside the dataset and replaces the combined file atomically, so it temporarily needs space for a second copy. If publication fails, the per-run recording remains available and the app offers **Retry saving dataset**.

## Hold, forced switch, and Tr

The hold controller does not run a repeating green-duration cycle. The model can continue holding the current allocation. Requesting another occupied group starts the committed green Tg countdown once minimum green is satisfied; yellow follows Tg. The red-age threshold prioritizes the group that has waited longest, even if actions keep requesting hold/current green. With many groups, minimum green, yellow and full Tr still complete before the next green; an infeasible maximum-red target cannot truncate them.

```mermaid
flowchart LR
    A[Current group green / other group red] -->|Request or maximum red reached| TG[Remain green for Tg]
    TG --> B[Current group yellow]
    B --> C[Both groups red for the full Tr]
    C --> D[Waiting group green]
```

**Tr is the final all-red clearance at the end of the waiting group's red phase.** It starts after the previous green group's yellow finishes. No request can cancel or restart an in-progress yellow/Tr transition. After Tr completes, the waiting group receives green. Both physical lights belonging to a group always receive the same held phase.

When enabled, maximum red is the threshold to *begin* the forced switch, not a promise to release the red at that exact instant. Red can therefore last up to that threshold plus Tg plus yellow plus Tr, rounded up by the physics step. An enabled threshold must satisfy `maximum red >= Tr + minimum green`. Boundaries are processed in simulation time; a step spanning a boundary can lengthen clearance but cannot shorten Tr. Pausing does not advance timers.

### Optional maximum-red switching

Open **Training data → Hold / switch and final Tr** and uncheck **Enforce maximum red before forced switch**. The duration field is disabled and retains its previous value for re-enabling. With the toggle off, red ages do not force rotation or block voluntary decisions. A queued red group can still be requested, and minimum green, full Tg, yellow and full all-red Tr remain mandatory. Hold may continue indefinitely.

The UI recorder, batch runner and interactive environment write `max_red_enabled` to session metadata and transition records. Disabled mode uses `max_red_s: 0`; enabled mode uses its positive threshold. The five-feature observation/action layouts are unchanged. Python and headless usage:

```python
# Add to TrafficLightEnv settings:
max_red_enabled=False  # max_red=0 is also supported
```

```powershell
# Add to traffic_training arguments:
--max-red-enabled false
# Or use --max-red 0
```

Both `train 1232026.ipynb` editions and `train_traffic_policy.py` infer the mode from data, preserve it in exports, reject contradictory flags or forced-switch records in disabled mode, and reject mixing enabled/disabled contracts. Older data/weights without the flag retain their positive maximum-red threshold. New TorchScript/ONNX contracts carry `controller.max_red_enabled` and `controller.max_red` (0 when disabled); loading restores the mode. Changing the toggle after loading remains effective when enabling or restarting control, including tests. Generate new disabled-mode data instead of relabelling older forced-switch data.

Defaults: maximum red 60 s, Tg 5 s, yellow 3 s, Tr 8 s, minimum green 5 s, decision interval 1 s. All are configurable. Existing IN/OUT directions and permissive exit rules are preserved. Existing permissive red-turn vehicles may still use their allowed exits; normal vehicle conflict checks continue to apply.

The older density-v1 green-duration controller remains available for existing weights. The queue/wait environment uses the new hold/request contract.

## Camera-limited queues

Only OUT-direction traffic in the upstream camera corridor is considered. The maximum range is configurable (default 50 m in practical app/batch recording); bodies entirely outside it are not observed. A partially visible body at the camera edge is included and queue extent is capped at the camera range.

The queue is the tracked waiting cohort, including vehicles rolling forward after an earlier stop until they clear the line. Length is the distance from the stop line to the furthest visible rear of that cohort. The camera-limit flag means a tracked rear touches the observation limit; it is not a claim that the entire real queue is visible. A queue beyond the camera limit cannot be distinguished from another longer queue through these observations.

| Category | Default rule |
| --- | --- |
| none / 0 | No tracked waiting vehicles |
| short / 1 | Visible queue length up to 20 m |
| moderate / 2 | More than 20 m, up to 60 m |
| long / 3 | More than 60 m, up to the camera range |

The short/moderate cutoffs are editable. Queue length for a group is the **maximum** of its individual approaches, not the sum of opposing road lengths. Group vehicle counts sum those approaches. Density is measured over the same camera-range rectangles, using occupied OUT-direction vehicle footprint area / rectangle area.

## Wait tracking

A stopped vehicle is attributed to the nearest enabled OUT-controlling light ahead within its visible camera corridor when that light is red/yellow, or when an already-tracked residual queue is clearing there. This camera/approach rule includes followers well behind the first stopped vehicle; it does not require their bodies to touch the line. It is an approach-based attribution, so it can also include a visible vehicle delayed by another obstruction on that red approach. It does not attempt counterfactual inference about collision/driver causes.

Each vehicle has one active **signal-wait episode** at a time:

- At sampled speed at or below 0.05 m/s, stopped time accumulates for that signal.
- When the vehicle rolls, accumulation pauses; its previous wait remains.
- If it stops again before clearing the same signal, the new stopped interval is added to that previous wait. `stop_bursts` counts these separate stopped intervals.
- The episode finishes only once the vehicle's **rear** clears the stop line. Speed resuming alone never clears it.
- A disappearing vehicle, a removed signal, leaving the camera corridor, resetting, or ending a run produces a separately labeled censored record rather than a successful crossing.

Maximum/minimum/median/mean in observations describe the cumulative waits of the **currently tracked cohort**, including rolling vehicles that have not cleared the line. Their sample count is also exported. An empty cohort has count 0 and numeric summaries 0. Completed/censored waits are retained individually in `wait_episodes.csv`, so lifetime/completed-only summaries can be computed without mixing them into the current queue state.

Tracking is sampled at the simulation step, so a stop/crossing boundary has that step's time resolution. Headless physics steps are at most 0.1 s. Waiting before a vehicle first enters camera range is not invented retrospectively. The existing whole-trip stopped-time counters remain separate; these new statistics are specifically per signal visit.

## Random demand

Every marked spawn node has its own changing rate and next change time. Nonzero rates are sampled **log-uniformly** within the configured minimum/maximum; quiet periods set that node's rate to zero. Arrivals are **Poisson**, rather than evenly spaced. Rate-change events and arrivals are processed chronologically, including arrivals immediately before a rate change.

The seed controls demand, vehicle sampling and exploration in a repeatable run. Batch episodes use `seed + episode_index`; each episode's exploration stream is seeded independently. Same-seed replay is tested for the same Native execution mode/settings. Different engines/physics-step configurations are separate experiments.

`spawn_rates.csv` records requested rates, and `spawn_attempts.csv` records whether each arrival request was inserted. A full vehicle limit or an infeasible trip can reject insertion; such requests are recorded rather than silently counted as vehicles. Node rates are restored after app recording stops.

## Exported files

| File | Contents |
| --- | --- |
| `groups.csv` | One row per group per approximately one simulated second: queues, phase/red ages, Tr countdown, wait summaries and density |
| `lights.csv` | The same measurements per physical signal ID |
| `wait_episodes.csv` | Vehicle/signal IDs, first stop/end time, cumulative stopped time, stop bursts, outcome |
| `spawn_rates.csv` | Every node's rate-change time and rate |
| `spawn_attempts.csv` | Requested arrival processing time, node, current rate, insertion success |
| `transitions.jsonl` | State, requested/arbitrated action, per-agent actions, reward, next state, done and forced-switch flag |
| `metadata.json` | Dataset schema, seed, cutoffs/range, timing, demand settings and feature/action names |
| `environment.json` | Engine, scale, decision interval and limits |
| `map.png`, `network.nodes`, `.signals` companions | Snapshot of the map/network and original manual light configuration |
| `camera_groups.csv` | Stable signal IDs, group assignment and camera configuration; width 0 means use the stop-line width |
| `vehicle_profiles.csv` | App recorder's current vehicle profiles and spawn percentages; the headless runner uses the built-in Vietnamese profiles |

Machine-readable groups are 0 and 1; the app labels these group 1 and group 2. Signal IDs are stable identities, not the zero-based `L` selection index.

Random exploration data are rollouts, not expert actions. The legacy reward is **negative additional signal-wait seconds during that step**; the practical reward instead integrates camera-visible stopped counts and charges a configurable actual-switch penalty, with one reward per group and a global summed reward. The new delay-focused objective additionally uses privileged mean and maximum stop measurements from all active vehicles, including those outside camera coverage. Arrival counts and spawn request/insertion counts are exposed by the live environment for experiments that need a different objective. No claim is made that this particular reward is sufficient for every traffic-control task.

## Generate many episodes without the UI

```powershell
.\build\traffic_training.exe `
  --map "path\map.png" `
  --nodes "path\network.nodes" `
  --signals "path\map.png.signals" `
  --output "build\training-data\experiment-01" `
  --episodes 100 --duration 600 --seed 42 `
  --camera-range 50 --short-limit 20 --moderate-limit 40 `
  --max-red 60 --tg 5 --tr 8 --yellow 3 --min-green 5 `
  --min-rate 0.02 --max-rate 1.5 `
  --rate-change-min 10 --rate-change-max 40 --zero-probability 0.15 `
  --decision-interval 1 --max-vehicles 500 --meters-per-pixel 1
```

Save the PNG/network/signals before starting this process. Native execution is headless and does not alter those inputs. Reusing `--output` appends to its combined `transitions.jsonl` by default, even across process restarts. Every episode gets a unique folder, including repeated seeds. Use `--append false` to require an empty output folder at the start of a batch; later episodes in that batch still join the same dataset. The Python adapter accepts `append=False` for the same behavior. For custom group membership, supply `--groups 0,1,1` with one value per signal sorted by stable ID. Group values may range from 0 to 63. Saved linked group assignments are used by default; unlinked horizontal/vertical OUT approaches fall back to groups 0/1. For maps at another physical scale, set `--meters-per-pixel` to their actual scale.

## Train through the live Python environment

Use the live interface for rollouts where your learning algorithm supplies the actions. This avoids trying to treat an arbitrary saved random dataset as fresh agent-generated experience.

```python
import sys
sys.path.insert(0, "scripts")
from traffic_rl_env import TrafficLightEnv

with TrafficLightEnv(
    "path/map.png", "path/network.nodes", "path/map.png.signals",
    output="build/training-data/agent-run",
    duration=600, decision_interval=1, camera_range=50,
    max_red=60, tg=5, tr=8, yellow=3, min_green=5,
    min_rate=0.02, max_rate=1.5,
) as env:
    observations, info = env.reset(seed=42)  # float32 [N,8]
    done = False
    while not done:
        requests = trained_or_exploring_agents(observations)  # [0/1, 0/1]
        observations, rewards, terminated, truncated, info = env.step(requests)
        done = terminated or truncated
        # rewards: float32 [2]; store this transition in your trainer.
```

This adapter does not depend on Gym and does not claim a framework-specific multi-agent API. Connect its reset/step calls to the trainer you choose. Practical observations have shape `[N,8]` (legacy `[N,14]`) and rewards `[N]`, where N is the highest configured group index plus one (at least two for backward compatibility). Sparse group slots remain empty; `active_groups` in the response lists the valid requests. Flatten to `8*N` values (legacy `14*N`) when a centralized state is needed. The live process automatically records its transitions too.

Per-agent actions are **0 = hold**, **1 = request my group's green**. If multiple agents request, the oldest-red requested non-green group wins; group order breaks ties. The controller still enforces minimum green, maximum red and non-cancellable yellow/Tr. All original agent requests and the selected global action are exported. Alternatively pass a single global action: **0..N-1 = request that occupied group**, **N = hold**. Two-group runs retain the original 0/1/2 action codes.

Practical steps advance at least the decision interval and coalesce committed Tg/yellow/Tr/minimum-service periods, shortened at episode end. Legacy mode keeps fixed-interval steps. `info` includes time, forced-switch status, completed arrivals, active vehicles, requested/inserted spawn counts, and dataset directory. Reset creates a new simulator/episode; ending or resetting censors visits that did not cross.

## Legacy traffic-v2 policy observation/export contract

There are 14 raw features per agent, ordered as follows:

| Index | Feature |
| --- | --- |
| 0 | Queue category 0/1/2/3 |
| 1 | Visible queue length, metres |
| 2 | Tracked queued vehicle count |
| 3 | Camera-limit flag 0/1 |
| 4 | Actual phase: red 0, yellow 1, green 2; mixed/unavailable -1 |
| 5 | Seconds since that actual phase changed |
| 6 | Current red age in seconds; 0 when not red |
| 7 | Final Tr remaining seconds; -1 when not in that group's release clearance |
| 8 | Wait-summary sample count |
| 9 | Minimum cumulative signal wait, seconds |
| 10 | Maximum cumulative signal wait, seconds |
| 11 | Median cumulative signal wait, seconds |
| 12 | Mean cumulative signal wait, seconds |
| 13 | OUT footprint-area density 0–1 |

No normalization of these raw metres/seconds/counts is guessed. Train/export the same preprocessing with your network. Queue-category thresholds, camera geometry, timing and agent order must match training.

The existing ONNX/TorchScript loader now accepts an explicitly tagged v2 export. For `actor.onnx`, use `actor.onnx.json`:

```json
{
  "schema": 1,
  "algorithm": "MAPPO",
  "observation_schema": "traffic_v2",
  "layout": "per_group",
  "observation_input": "observations",
  "action_mode": "hold_scores"
}
```

`per_group` input is float32 `[2,14]`; `joint` input is `[1,28]`. `hold_scores` output is `[2,2]` or `[1,2,2]`, with hold/request logits or Q values per group. `hold_requests` alternatively returns two exact 0/1 actions, shape `[2]`, `[1,2]` or `[2,1]`. Optional mask remains `[2,1]`/`[1,2]`, and optional graph adjacency remains `[2,2]`. All nine model-family identifiers and the unknown-model selection dialog remain supported.

**DQN** is also supported, separately from IDQN. A centralized DQN can export one three-action Q head with `layout: "joint"` and `action_mode: "joint_hold_scores"`. Its input is `[1,28]`; output is `[3]` or `[1,3]`, ordered **request group 0, request group 1, hold**. Inference takes the argmax and passes the chosen request through the same minimum-green, maximum-red, yellow and Tr constraints. Set `algorithm: "DQN"` in the sidecar or `traffic.algorithm = DQN` in ONNX metadata; an unambiguous `dqn` filename token is also auto-detected. Per-group DQN exports can continue using `hold_scores` or legacy `discrete_scores` as appropriate. Export the trained Q network; raw state dictionaries still require their training architecture.

The sidecar's `schema: 1` identifies the policy-metadata format; `observation_schema: traffic_v2` identifies these new 28 inputs. Two-group dataset rows use `schema: 2`; larger training runs use `schema: 3`. These existing exported-policy adapters still require their original two-group input shape; a larger training dataset requires a model with matching input/output dimensions. Legacy density-v1 exports continue to use the old two-density/green-duration contract, so they are not silently fed incompatible features.

## Checks

```powershell
cmake --build build --target traffic_ui traffic_training training_data_tests sumo_ui_smoke policy_runtime_tests -j 4
ctest --test-dir build -R "training_data|training_environment|training_ui|policy_worker" --output-on-failure
```

Checks cover repeated-stop accumulation, rear-clearance completion, median/mean values, camera clipping, forced hold switching, the full Tr interval, seeded rate/arrival replay, non-overwriting exports, live Python reset/step, original joint actions, v2 model inference and UI recording/restoration. Trial episodes on the supplied junction are in `build/training-validation-v2`.

## Hide the live display

The main toolbar **Simulation display** checkbox can be turned off during Native, SUMO, training or RL runs. Map, road, light and vehicle drawing and the vehicle inspector are skipped while physics, signal timers, demand, statistics and recording continue. Turn it on to resume drawing the current state; it does not reset or pause the run. This reduces rendering work; physics and training observation costs remain.

For hold-heavy datasets, inspect switch opportunities and traffic coverage by seed before changing action frequencies. Both notebooks and the dataset auditor now distinguish hold-only rows from real choices. See [interpreting Hold diagnostics and optional sampling](PRACTICAL_RL.md#interpreting-a-dominant-hold-bar).

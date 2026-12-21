# Fresh Native training: train 12102026.ipynb

This is the new local training workflow requested on 2026-12-10. It is independent
of the older notebooks and their weight/data migration code. Open
[`training script/train 12102026.ipynb`](../training%20script/train%2012102026.ipynb).
Its implementation is `scripts/native_training_20261210.py`; its reproducible
generator is `scripts/create_native_notebook_20261210.py`.

## Hold fix: restart from v1

The current implementation is **`native-20261210-v2`**. v1 dropped transitions
containing automatic maximum-red switches. It also relied on one-decision
bootstrapping while most Holds lasted one second and switches lasted about 16
seconds. The missing deadline outcomes and slow propagation of later costs could
make repeatedly holding appear attractive early in learning.

v2 retains those outcomes under the original requested action and constructs
observed multi-step returns spanning 60 simulated seconds by default, bounded
by 64 decisions and the episode end. Waiting through Tg, yellow and Tr remains
fully included and discounted at its actual time. There is no added Hold penalty,
switch bonus or frozen wait clock. Replay gives sparse/busy camera states and
Hold/switch/selection actions equal stratum coverage, with priorities and
importance correction inside each stratum. High-cost busy states therefore cannot
consume nearly all updates while single-vehicle switch examples are neglected.
These strata use the recorded camera classes, not privileged vehicle counts.
Every fifth training episode also runs the current greedy policy on a fresh
training seed; alternate greedy episodes use the configured minimum vehicle cap.
Validation/test traffic remains excluded from replay.

**Restart learning after this upgrade.** Interrupt v1, restart the Python kernel,
reopen the updated notebook, keep `resume_checkpoint=''`, and use the new default
`build/native-training-12102026/run2-hold-fix`. v1 checkpoints are rejected because
their cached replay omitted outcomes; continuing a loaded v1 kernel does not
activate the fix. No Native timer/controller change or rebuild is required.

To reuse completed raw training traffic, set 3A's `dataset_dir` to the old Native
run folder (for example `D:/whateveraboutit/Traffic_Simulation/build/native-training-12102026/run1`)
or its `training_report.json`. The importer reads only completed demonstration and
training episodes listed in that report, excludes evaluation/test roles, validates
the unchanged schema-9 physical contract, and reconstructs the returns from raw
reward traces. It does not reuse the old model, optimizer, priorities or cached
replay. Set `demonstration_episodes=0` if you want to skip collecting extra demos.
An old standalone current-schema episode/dataset can also be imported directly.

`training_report.json` now includes `replay_audit`, with counts of multi-step
returns, camera/action strata and returns containing forced interventions. These are overlapping
learning windows, not counts of physical switches. Physical intervention counts
remain in individual episode records. v2 checkpoints resume normally thereafter.

## Run it

1. Compile the current Native `traffic_training` executable using the root README.
2. Select a local Python kernel with `requirements-training.txt` installed.
3. Run notebook cells 1–2, then edit and run 3A–3E. Every field has an adjacent
   description, unit and default. Use a new output folder.
4. Run 4 for preflight, 5 for baselines, 6 for fresh demonstrations/CQL, 7 for live
   DDQN, and 8–9 for final tests and the deployment bundle.

Default map files are `Map/4_Lanes.*`, with groups `0,1,0,1,2,3,2,3` in ascending
signal-ID order. The output is under `build/native-training-12102026/run2-hold-fix` on the
project drive. No earlier weights or processed dataset are loaded by default.

Native simulation is required for this notebook, including its validation and
test stages. It is not the separate offline-only Colab notebook. A GPU is optional;
Native physics remains on CPU. The 60,000-decision default is a long training
budget, not 60,000 wall-clock seconds or a guarantee of model quality.

## Current contract only

Only schema-9, `traffic_queue_cameras_v4`, `late_green_v1` and `sum_max_wait_v3`
are accepted. There is no older-weight loader, schema conversion, alternate
engine, invented queue surrogate or fallback runtime in the new implementation.
Older notebooks/files are retained separately.

For C cameras and G groups the input width is `2*C + 5*G`:

| Input block | Values |
| --- | --- |
| C camera queue classes | 0 none, 1 short, 2 moderate, 3 long; signal-ID order |
| C camera queue-state ages | Seconds since that particular camera's class changed |
| Five values per group | Phase, phase age, Tr remaining, Tg remaining, time since green started |

Eight cameras and four groups use 36 inputs. No absolute episode clock, timestamp,
seed, spawn rate, vehicle count, average wait or maximum vehicle wait is passed to
the network. Wait statistics are available to the reward and evaluation only.
Inactive timer `-1` and completed-clearance `0` remain distinguishable.

An accepted voluntary switch retains the complete Tg → yellow → Tr sequence.
After clearance the next green is selected using fresh queues. Fixed order, if
configured, retains its cyclic restriction. Required holds cannot cancel timers.
Empty red groups are masked. Native masks must agree exactly with the model mask
on every observed state; disagreement stops the run. The default maximum-red
guard is 120 seconds; set `max_red_s=0` to disable it. Guard interventions are
reported and their costs remain in the requested action's return. The action is
never relabeled as the group that the guard ultimately made green. Initial
uncontrollable startup costs are measured but receive no invented agent label.

Camera defaults are 50 m with 15/35 m class cutoffs. Native applies that same ROI
to the recording and signal snapshots; exports embed the exact calibration. Match
the real camera crop to it, or choose suitable values in 3B before training.

## Architecture and objective

The camera encoder uses each camera's one-hot class and queue-state age. A shared
Deep Sets encoder pools the cameras within each group, retaining a camera-count
feature and fraction of nonempty cameras. The group encoder includes phase,
timers and green history. Shared group attention provides competing-approach
context. Dueling heads produce one score per group plus Hold, centered over legal
actions and masked before action selection.

There is no learned arbitrary group-ID embedding. With free order, consistently
permuting group/camera inputs and their bindings permutes group scores and leaves
Hold unchanged. This is tested numerically. It reduces the need to enumerate
orientation permutations, but does not establish geometric equivalence between
different junctions or generate independent traffic scenarios.

The reward remains actual summed camera-visible stopped-vehicle seconds plus
the existing squared maximum-wait urgency. The extra switch penalty is zero.
Waiting continues during Tg/yellow/Tr; the reward is never frozen and no switch
bonus is invented. The average-stop metric cannot dilute this summed reward when
new vehicles arrive with zero wait.

Dense Native cost traces are integrated with `gamma_per_second` at their actual
positions inside a transition. Consecutive mandatory-only actions are merged into
the preceding decision-to-decision transition. Their full reward and elapsed time
remain present, while required holds do not flood replay. Startup and idle periods
with no controllable action are measured but do not become arbitrary Hold labels.
Real subsequent decision transitions are then accumulated until the configured
simulated-time horizon or decision bound is reached. Full final action intervals
are retained rather than cutting a safety sequence in the middle. These are
observed behavior returns, not counterfactual predictions. Episode tails flush
shorter windows. True termination stops bootstrapping; time-limit and interrupted
episode tails retain continuation. No return crosses a traffic reset.

Learning uses masked Double-DQN targets, Huber loss, gradient clipping, soft target
updates and stratum-balanced prioritized replay. Importance weights correct
priority sampling toward the equal-stratum regression objective. The fixed reward divisor is
numerical conditioning. CQL is a small, short conservative warm start; live DDQN
has no conservative penalty. The default per-second gamma is .997 to give delayed
service outcomes a longer horizon than .99.

## Fresh data and traffic coverage

The default 12 demonstration episodes combine a queue/green-age actuated policy
with 20% random legal exploration. They use the same current Native reward,
camera layout, masks and safety pipeline as live DDQN.

At every episode reset the trainer draws a new unused seed, an active-vehicle cap
and a speed multiplier. A quarter of episodes specifically draw caps 1–5, within
the configured bounds; other episodes use the full cap range, default 1–130. Native
randomizes node spawn rates within the configured bounds/change intervals. Base
vehicle speeds and their deviations remain explicitly editable in m/s. Resets
replace the traffic; settings do not change in the middle of an episode.

Optional `dataset_dir` accepts complete current-contract Native session folders,
or a Native run/report's completed training/demo manifest.
It checks schema, camera/timers/reward, session identities, episode continuity,
legal masks, map scale and cleanup. Reserved validation/test seeds are forbidden.
The combined file is not reread on top of its per-run copies. Older processed data
are rejected, not relabeled into the new contract. Fresh collection is the default.

Every rollout has a separate short directory under `OUTPUT/r/`; Native's inner
run name contains its seed. This prevents repeated copying of an ever-growing
combined dataset and keeps Windows recording paths short. Reports link each raw
recording to its stage, seed and cap. Requests have a wall-clock timeout, and a
failed STEP is never resent because the simulator may already have advanced.

Both training APIs resolve the executable through `scripts/native_runner.py`.
Single-config builds use `build/traffic_training.exe` on Windows; multi-config
builds such as Visual Studio use `build/Release/traffic_training.exe` according to
`build/CMakeCache.txt`. The trainer prints and fingerprints the selected runner.
A missing Release executable stops the run even if an older executable remains
in the build root. Build with `cmake --build build --config Release --target
traffic_training`; do not copy an old executable over the configured output.

## Selection, graphs and final testing

Validation has exploration zero, separate Native processes and fixed traffic cases:

| Role | Seed | Active vehicle cap |
| --- | ---: | ---: |
| Validation: sparse | 10001 | 1 |
| Validation: moderate | 10002 | 20 |
| Validation: reported difficult case | 730824140 | 70 |
| Final test | 20001 | 1 |
| Final test | 20002 | 70 |
| Final test | 20003 | 130 |

Cases run 600 simulated seconds by default. Base speeds, spawn bounds, cleanup and
safety settings stay fixed across checks; speed-factor randomization is disabled
for evaluation. All validation/test seeds are reserved from training and imported
data. Changing validation cases halfway through an ongoing run is rejected.

For checkpoint selection, each validation case uses the ratio
`(policy_cost_per_s + 0.01) / (cyclic_cost_per_s + 0.01)`. The small shared offset
keeps zero-cost cases stable and makes equal performance score 1. The lowest mean of these per-case ratios selects the
policy across CQL and DDQN checks. Each case gets equal weight, so heavy traffic
cannot drown out the single-vehicle case purely through its larger volume. Raw
physical costs and all stop metrics remain recorded without that normalization.
`validation_selection_performance.png` plots this score alongside the raw traffic
graphs. The cyclic reference line is 1.
CQL checks run after the first,
interval and final epochs. DDQN checks run before live learning and at completed
episode boundaries after crossing the configured interval, plus the final budget.
Evaluation consumes no replay, learning updates or exploration RNG.

The cyclic baseline requests the next eligible queued group after a fixed green
service duration; the actuated baseline uses queue/green-age urgency. Both obey
the same masks and complete timers. The cyclic baseline is **demand aware**; it
does not reproduce the viewer's separate fixed-time scheduler when groups are
empty. The report uses explicit baseline names to preserve that distinction.

Graphs/CSVs show actual mean/max accumulated stop, current max/mean wait since
the last light, camera stopped-vehicle seconds, cost rate, arrivals/throughput,
Hold choices, exploration, caps, losses, collisions and cleanup removals.
`training_report.json` also records forced switches and queued-but-never-served
groups. Raw training episodes include exploration and different demands; use the
separate fixed-case greedy charts to judge improvement. No target Hold percentage
or decreasing TD curve is treated as evidence of effective traffic control.

After selection, final untouched seeds compare the selected policy with the
cyclic baseline. The reported cost improvement may be negative. The final test
does not feed checkpoint selection. Inspect each seed's max wait, arrivals and
cleanup counts alongside aggregate cost before adopting the model.

## Resume and deployment

`training_state.pt` is atomically replaced at completed episodes, validation,
progress intervals and on a live-training exception. It contains model/target
states, optimizer, replay/priorities, learning and traffic RNGs, stage progress,
used seeds, history and the best validated model. It is a trainer checkpoint,
not an inference policy for the RL panel.

Set 3A's `resume_checkpoint` to it and rerun the notebook with matching settings.
The actual map/network/signals and Native runner bytes are fingerprinted. You may
move the output/project paths, change CPU/GPU, change progress/plot display, or
increase `total_decisions`; the traffic, evaluation, architecture and learning
contract must remain the same. Exploration, replay and optimizer do not restart.
The in-flight Native physics episode receives a new reset, rather than attempting
to reconstruct or repeat an uncertain last action.

The deployment export is the best validated model, while the resume checkpoint
retains the most recent training model. Each new validation best also publishes
verified inference weights immediately under `best_policy/`, with `selection.json`
identifying its stage, epoch/decision and traffic score. An export failure is
reported explicitly and the full learning checkpoint is still saved. TorchScript and ONNX predictions are
checked against Python across all safety stages and variable batch sizes before
their final filenames are published. Each standalone weight embeds camera
bindings, calibration, timers, masks, cleanup and reward metadata.

In **RL controller**, select **Auto**, load `export/traffic_policy.pt` or `.onnx`,
and explicitly use camera settings from the weight. The notebook also produces
`native_policy_bundle.zip` containing exports, configuration, reports and graphs.
The new exports use the application's current inference contract; supporting
their deployment does not require loading earlier training weights.

## Maintenance checks

Training integrity guards reject invalid clocks/actions/decision kinds and
camera-binding mismatches before they reach replay or deployment. Importing a
batch is transactional: an invalid later session leaves the existing replay,
priorities, ring position and used seeds unchanged. Correct the source and retry;
earlier sessions will not be duplicated. All dense reward traces are validated,
including required-only startup steps that receive no replay label. Live responses
must also report duration equal to the actual simulated-time advance. Negative
indices and boolean actions are rejected before any Native `STEP` is sent.
Camera ages again follow their documented class-change contract: every class
change resets the affected clock, and stable None classes continue aging. The
Native `camera_timing` check covers short/moderate transitions, independent clocks
and recorded event durations; the learner suite also checks real empty-camera
inputs. Rebuild Native after this C++ fix. Recordings collected with the regressed
occupied/empty clocks cannot be repaired by changing metadata; recollect those
episodes for a consistent class-age training dataset.

Keep these guards when editing the loader or export path. In particular, validate
both the current and next decision kind against their own masks, and compare
export metadata with the network's actual camera membership buffer. Equal input
widths and successful numerical export alone cannot detect mislabeled bindings.
These checks retain the v2 checkpoint format and current valid datasets/weights.
The configured runner's byte fingerprint must still match when resuming.
Reward scales come from validated recording metadata, including the current
Native 6-second scale and historical 10-second recordings. Exports retain that
actual profile. Earlier live DDQN and the CLI compare the complete offline/live reward
profiles before reusing offline replay; the same version name with different
scales is a different learning objective. A dataset still cannot mix profiles.
They do not retrospectively repair replay already imported by older code; if a
previous import failed, restart from a checkpoint saved before that import or
rebuild a fresh run from corrected raw recordings.

```powershell
.\.venv-rl313\Scripts\python.exe tests/NativeTraining20261210Tests.py
ctest --test-dir build -C Release --output-on-failure -j 1 -L native-training
```

Configure with the correct `TRAFFIC_RL_PYTHON` and build `traffic_training`,
`tg_training_tests`, `max_red_training_tests`, `group_order_tests`,
<<<<<<< HEAD
<<<<<<< HEAD
`late_selection_tests`, `camera_timing_tests` and `training_data_tests` first. Confirm that
=======
`late_selection_tests`, `camera_timing_tests`, `training_data_tests` and
`destination_removal_tests` first. Confirm that
>>>>>>> TestBranch
=======
`late_selection_tests`, `camera_timing_tests` and `training_data_tests` first. Confirm that
>>>>>>> 0805818a04309cb52f7ebf25f06cd408828eecc0
`ctest --test-dir build -C Release -N -L native-training` lists
`native_training_20261210`; an absent Python interpreter skips that suite.
Its registration also applies with `TRAFFIC_BUILD_UI=OFF`.
The current Native notebook imports this trainer module. The four earlier
classification notebooks embed helpers; their reward-profile and live-replay
functions were refreshed without changing settings or saved outputs. The suite
checks these functions against their tested Python sources. When editing them,
update both embedded helper/export cells while preserving user configuration.
Use `scripts/create_native_notebook_20261210.py` only when intentionally updating
the Native notebook template.

The tests exercise real Native collection/learning, continuous-time reward
accounting, mask parity, group/camera symmetry, both exported formats, full-state
resume and rejection of a changed calibration. They also retain forced costs under
the original action, compare live and imported returns, prevent returns crossing
resets, protect sparse replay coverage, and exclude evaluation roles during raw
data reuse. They use small explicit budgets
and never run the notebook's default 60,000-decision job. Earlier notebooks are
checked for byte preservation by the generator test.

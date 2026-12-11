# CQL Hold preference: supplied weights and saved scenario

Audit date: 2026-12-09. This investigation reads the supplied exports and datasets; it does not retrain the policy or change the saved configuration, rewards, action masks, or safety timers.

The export folder was subsequently overwritten with a completed 4,000-step live DDQN export. The initial reproduction below describes the earlier approximately 22:59 offline export. The follow-up section records the approximately 23:41 live-trained export at the same path; rerunning the command now tests that newer file.

## Reproduction

Inputs:

- Configuration: `configs/simulation_4_lane.traffic`.
- Export: `C:/Users/Uokbr/Downloads/cql_weights_v3_run1/traffic_policy.pt`.
- Seed: `730824140`; simultaneous vehicle cap: `70`.
- Engine: Native, as saved in the configuration.
- Ordinary automatic spawning and the embedded map, node network, signal bindings, and vehicle profiles from the configuration. This is ordinary playback, not the separate Testing section's demand generator.

The audit explicitly loads the supplied export rather than the older model embedded in the configuration. It waits for inference at decision boundaries using the current runtime. All four groups and eight cameras are present, with signal IDs 1–8 assigned to zero-based groups `[0,1,0,1,2,3,2,3]`.

### Observed results

| Measurement after 600 simulated seconds | Supplied policy | Authored fixed-time control |
| --- | ---: | ---: |
| Vehicles completed | 40 | 225 |
| Active vehicles | 70 | 70 |
| Mean cumulative stopped time | 347.12 s | 87.40 s |
| Maximum cumulative stopped time | 588.66 s | 288.83 s |
| Current maximum stop since the last light | 588.66 s | 181.38 s |
| Camera-visible stopped vehicle seconds | 37,786.40 | 22,505.40 |
| Open-junction cleanup removals | 1 | 3 |

The policy made 571 decisions: 570 Holds and one request for Group 4. The first request appears in the one-second trace at approximately 276 s; Group 4 is green by the 295 s sample. Groups 2 and 3 never receive green during this run. The startup begins serving Group 1 around 11 s.

The shorter 120 s reproduction made 109 decisions, all Hold, and completed 12 vehicles versus 54 under fixed-time control.

Mean cumulative stopped time is `Simulation::stopStatistics()` over active vehicles and the stored completed/removed population, not the current per-light mean used in training diagnostics. The fixed-time comparison uses the authored fixed schedule; it is not a timing-matched optimal controller. Cleanup removals differ, and the vehicle cap causes accepted traffic populations to diverge when throughput differs. This is a concrete failure reproduction, not a multi-seed performance estimate. Seed `730824140` is actually in the offline training split, so it must not be reported as an independent held-out benchmark.

### It is the learned action ranking

At 120 s the action mask is `[0,1,1,1,1]`: Groups 2–4 and Hold are legal. The exported Q-values are:

| Action | Q-value |
| --- | ---: |
| Group 2 | -0.56770 |
| Group 3 | -0.20538 |
| Group 4 | -0.14538 |
| Hold | +0.02500 |

The eight camera classes are `[0,2,0,3,2,2,1,2]`. The red approaches have detected queues, but the model ranks Hold above every legal request. Group 1's request is correctly masked while it is green. The request path is functional: the later Group 4 request executes its full timers.

Direct TorchScript and ONNX comparison on the 121 sampled observations produces identical greedy actions; maximum valid Q-value difference is `4.77e-7`. This is not an export-format discrepancy on those states.

## What the export actually optimizes

The embedded contract identifies `sum_max_wait_v3`, not a reward based on the current average wait. Its physical cost is:

```
camera-visible stopped vehicle seconds
+ integral((current maximum stop since last light / 10 s)^2 dt)
+ 0.05 per actual switch
```

The reward is the negative cost increment. New arrivals with zero stopped time do not dilute either term. The maximum-wait penalty already exists. This objective encourages lower total delay and penalizes long individual waits, but a learned Q-network can fail to approximate its long-term consequences. It does not guarantee minimum mean or maximum wait.

The input contains camera queue classes, ages since camera class changes, and group phase/timer/green-history values. Exact individual waits are training reward measurements, not camera-derived deployment inputs.

Training handles variable-duration transitions with a discounted reward trace and `gamma ** duration_s` continuation. The supported code does not simply forget the 19 seconds spent switching. Physically incurred delay remains part of the objective.

## Why this run favors Hold

### Augmentation adds symmetry, not independent experience

The exact command's equivalent-group blocks `{1,3}` and `{2,4}` permit four group arrangements. Two cameras in each of four groups permit `2^4 = 16` camera arrangements. Together these produce 64 variants per episode.

The augmentation report confirms 20 source episodes / 1,493 transitions becoming 1,280 sessions / 95,552 rows. After the seed split, training has only 12 independent source episodes and 575 source transitions, expanded to 36,800 rows. Validation has 301 source transitions and test has 617.

Actions, masks, observations, and next observations are permuted together; Hold and scalar costs remain unchanged. The command does not remove groups, invent better outcomes, or convert Holds to switches. Its validity still depends on the exchanged groups/cameras having equivalent service dynamics; equal camera counts alone do not prove physical equivalence. Seed preservation keeps the variants of a source run in one split.

### The chart contains both mandatory and voluntary Holds

Of 39,488 test rows, 30,016 are hold-only. More importantly, among the 9,472 rows that allow a switch, the policy voluntarily Holds in 7,118: **75.15%**. The recorded actions Hold in only 3,136 of those states: **33.11%**. Required Holds therefore do not explain the learned preference.

### Switching has a large immediate cost and delayed benefit

This export still uses schema 8 / `committed_v1`, with `8 s Tg -> 3 s yellow -> 8 s Tr`, zero additional minimum green, and the destination committed at the request. The ordinary Hold step is about one second; a completed switch macro-step is about 19 seconds. The outgoing green can still discharge vehicles during Tg, but yellow/clearance delay and the future value of serving another approach must be learned.

The source-data median switch transition lasts 19.008 s versus 1 s for Hold. Those action populations also have different congestion levels, so comparing their mean immediate rewards is not a causal comparison of switching versus holding in the same state. Sparse independent experience and approximate future values can nevertheless leave the model preferring the cheaper-looking short action.

CQL adds a conservative action-value regularizer. Hold is a single action shared across all group label permutations, whereas requests are divided among four action IDs. That can reinforce a Hold preference when future service benefits are uncertain; CQL itself has no traffic-specific requirement to Hold. See the [original CQL paper](https://arxiv.org/abs/2006.04779).

The reward normalization scale is `19592.47`, with `cql_alpha=0.12`. Their interaction deserves a controlled sweep rather than assuming more penalty or more epochs must help.

### Historical finding: the first export preceded the completed live run

This paragraph applies only to the first export inspected around 22:59, before the completed live run replaced it. That earlier report said `live: {status: not_run}` and its controller used committed selection and a 0.05 switch penalty. At that inspection, newer logs around 23:26 showed live training underway but the export still contained the earlier policy.

The subsequent approximately 23:41 export **does contain all 4,000 live DDQN optimizer updates**, uses `late_green_v1`, and has zero switch penalty. The user completed live training and export through Title 8. The historical `not_run` finding does not apply to those newer weights; see the follow-up below.

In the earlier offline CQL stage, training TD decreases while held-out TD rises. This is consistent with poor transfer/generalization, although bootstrapped TD targets also change during learning. Lowest held-out TD is not necessarily the best traffic policy. `best_epoch: 1` refers to the offline CQL checkpoint selected **before** live DDQN. It remains recorded after live training; it does not mean Title 8 discarded the live updates or exported the original epoch-1 policy.

Maximum-red enforcement is disabled in the exported contract. Consequently, no controller guard forces service when the learned policy keeps choosing Hold.

## Recommended next run

1. Use the already implemented schema-9 late-green-selection controller for new recordings/live fine-tuning, retaining all physical Tg/yellow/Tr durations. It allows the destination decision after clearance rather than relying only on a target chosen 19 seconds earlier.
2. Collect more independent episodes before augmentation, covering single waiting vehicles, changing demand, and the 70-vehicle regime. Include competent service behavior as well as legal random exploration; permutations cannot supply missing counterfactual traffic outcomes.
3. Actually execute live DDQN and export afterward. Confirm the new report has live update/episode counts and the new export metadata names `late_green_v1` and the intended reward/switch penalty. Old and new controller/reward transitions should not be mixed as though their contracts were identical; the existing trainer disables offline replay when those settings differ.
4. Compare candidate checkpoints and a small CQL-strength sweep using separate simulator validation seeds, cumulative delay, current/maximum stop, throughput, unserved groups, and cleanup removals. Reserve test seeds for the final comparison. Keep decision-balanced sampling; do not interpret a lower Hold percentage by itself as better control.
5. If starvation must be prevented while evaluating, enable the existing maximum-red guard. Safety locks can delay actual green beyond the configured trigger. This is a controller protection, not evidence that the policy learned fairness.

Increasing the max-wait coefficient or removing the 0.05 switch penalty alone does not establish that the Q-values will learn the missing future benefit. Freezing waiting costs during clearance would change the objective away from actual traffic delay. No such workaround was applied in this audit.

## Follow-up: completed 4,000-step live DDQN export

The newer report confirms 4,000 optimizer updates over 13,139 simulated seconds, across 22 episodes (21 complete and one ended by the step budget). Its metadata correctly identifies schema 9 / `traffic_queue_cameras_v4`, `late_green_v1`, signed inactive timers, `sum_max_wait_v3`, and zero switch penalty. Maximum-red enforcement remains disabled. The previous missing-live-export explanation no longer applies to this file.

Repeating the same 600-second saved-configuration audit at seed `730824140`, cap `70`, gives:

| Measurement | Offline export | New 4,000-step export | Authored fixed-time |
| --- | ---: | ---: | ---: |
| Vehicles completed | 40 | 36 | 225 |
| Mean cumulative stopped time | 347.12 s | 361.54 s | 87.40 s |
| Maximum cumulative stopped time | 588.66 s | 588.66 s | 288.83 s |
| Camera-visible stopped vehicle seconds | 37,786.40 | 37,697.70 | 22,505.40 |
| Open-junction cleanup removals | 1 | 1 | 3 |

The new model initially selects Group 4, then serves Group 3 by the 32 s sample and Group 4 again by the 56 s sample. It never changes green again through 600 s. Groups 1 and 2 receive no green. The five non-Hold inference results comprise the startup green selection, two clearance requests, and their two after-clearance selections: these represent two switches, not five switches. There are also 548 Hold inference results. Audit files are in `build/policy-audit-730824140/ddqn-4000/`.

At 600 s, Groups 1–3 have legal requests. Their Q-values are approximately `[-0.43688, +0.03157, -0.30400]`, while Hold is `+0.04901`. This confirms the learned ranking still prefers Hold after long waits; the safety mask does not block those requests.

### What the live run reveals

- Greedy switch-eligible training decisions: 2,374 Holds out of 2,481 = **95.69%**. Including exploration, 2,603 of 3,104 switch-eligible choices Hold = **83.86%**. These exclude required holds and after-clearance selection decisions. Exploratory switches can therefore make training appear more active than the policy deployed without exploration.
- Configuration samples vehicle caps uniformly from 1 to 50; the actual episode caps were `[5,33,22,5,11,27,37,36,26,42,26,10,40,21,28,23,5,45,43,14,9,36]`, averaging 24.73. No live episode reaches the tested cap of 70. This is a coverage gap, although the very long waits in several smaller-cap training episodes show that density mismatch is not the sole explanation.
- The controller changes from committed to late selection, and the switch penalty changes from 0.05 to zero. Consequently `offline_replay_enabled=false` is correct: the old transitions describe a different decision process. The fine-tune receives 4,000 fresh transitions rather than supplementing them with compatible schema-9 offline experience.
- Epsilon falls from 0.5 to 0.05 over the first 3,200 steps. The final 1,000-step interval contains only 46 additional exploratory actions. The cumulative greedy Hold fraction grows from 89.67% at step 1,000 to 95.69% at step 4,000; because traffic differs by episode, these figures describe behavior rather than a controlled before/after causal test.
- The live trainer starts updating with the first available replay row, samples replay uniformly, uses one-transition Double-DQN targets, and exports its final model without selecting a live checkpoint by greedy simulator rollout performance. A low minibatch TD loss does not catch this starvation failure. These are plausible improvement points, not proof that any one setting alone caused it.
- On old offline validation states, voluntary Hold actually falls from 74.71% to 64.28%. This coexists with the failed new-controller rollout. That diagnostic does not measure the new policy's closed-loop traffic performance, and the report correctly marks the old validation reward as different from the live reward.

### Next experiment should address coverage and credit assignment

Do not treat an arbitrary larger step count as the acceptance criterion. Collect schema-9 examples under the intended deployment settings, covering both sparse traffic and the 70-vehicle regime, and include successful service behavior rather than relying only on the current policy plus a declining random exploration rate. Use separate simulator validation seeds to track greedy throughput, summed delay, maximum waits, unserved groups, and cleanup removals throughout training, retaining the best traffic-performing checkpoint.

For changes to the live learner, test replay warm-up, decision/selection-aware replay coverage, and multi-step returns against the current learner in controlled runs. Multi-step returns must discount by accumulated simulated duration and preserve all Tg/yellow/Tr cost; the reward definition and legal-action rules should remain consistent. These learner changes were not silently introduced or claimed to have solved the failure in this read-only investigation.

If an operational bound on starvation is required while training is improved, the existing maximum-red guard is available. Enabling it does not establish that the neural policy itself learned to minimize long waits.

## Repeating the saved-configuration test

The test harness accepts explicit seed and cap arguments; its output directory receives `summary.json` and one-second `states.jsonl` observations/masks.

```powershell
cmake --build build --target sumo_ui_smoke --parallel 4
& .\build\sumo_ui_smoke.exe audit-policy-setup `
  "D:/whateveraboutit/Traffic_Simulation/configs/simulation_4_lane.traffic" `
  "D:/whateveraboutit/Traffic_Simulation/.venv-rl313/Scripts/python.exe" `
  "C:/Users/Uokbr/Downloads/cql_weights_v3_run1/traffic_policy.pt" `
  "D:/whateveraboutit/Traffic_Simulation/build/policy-audit-730824140/model-600" `
  600 model 730824140 70
```

Use `fixed` instead of `model` and a different output directory for the authored fixed-time baseline. Audit artifacts for this investigation are under `build/policy-audit-730824140/` (ignored by Git).

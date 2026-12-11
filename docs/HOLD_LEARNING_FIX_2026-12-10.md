# train 12102026: Hold learning fix, 2026-12-10

The corrected trainer is `native-20261210-v2`. This changes learning returns and
sampling. The Native engine, Tg/yellow/Tr/minimum-green safety pipeline, classifier
input width, camera calibration and maximum-red enforcement are unchanged.

## Findings

An isolated snapshot of the active v1 run had 5,090 cached replay entries after
4,479 live decisions. Its Hold entries averaged one simulated second; voluntary
switch entries averaged 15.72 seconds. Their mean discounted costs were about
164 and 2,647 respectively, before the existing reward divisor. Correct per-second
discounting was present, but future costs still had to propagate through many
one-step targets while the critic was initially optimistic.

Both live collection and raw-data import dropped a transition if any automatic
maximum-red switch occurred in it. This censored actual outcomes, including the
cost of waiting until a guard intervened. Relabeling that outcome as the group
which the guard released would also be incorrect: the recorded agent request
must remain the action being learned.

Prioritized replay also allowed large busy-traffic errors to compete globally
with sparse service examples. The sparse validation case remained important to
checkpoint selection, but selection alone did not guarantee adequate learning
coverage of those states/actions.

## Implementation

- Keep forced outcomes and all physical waiting costs under the original request.
  Mark them with `contains_forced_switch`; never turn the forced green group into
  an invented agent action. Uncontrollable startup intervals still have no
  arbitrary agent label.
- The shared `DecisionReturns` builder forms observed multi-step returns spanning
  at least `return_horizon_s=60` seconds, bounded by `return_max_decisions=64` and
  the episode boundary. It integrates already time-discounted cost traces with
  their actual offsets, retains complete final actions, flushes shorter tails,
  and never crosses resets. True termination stops bootstrapping; truncation does
  not. These are observed behavior returns, not counterfactual rewards.
- Sample present sparse/busy camera-load and Hold/switch/select-green strata
  equally; apply priorities within strata and importance correction toward that
  balanced regression objective. Sparse means at most two nonempty cameras and
  no class above Short. This uses the actual model observation, not hidden vehicle
  counts. Costs, action labels and safety masks are unchanged by sampling.
- Every fifth training episode uses the current greedy policy on a fresh training
  seed. Alternate greedy episodes use the configured minimum vehicle cap. This
  supplies the actual consequences of repeated learned Holds while randomized
  episodes continue to provide exploration. Validation/test seeds remain reserved.
- `replay_audit` records target format, stratum counts, multi-step coverage and
  returns containing interventions. Overlapping return counts must not be read
  as physical switch counts.

No Hold-specific reward penalty, artificial switch bonus, frozen waiting clock or
new restriction on legal Hold actions is introduced.

## Isolated diagnostic

The original run and checkpoint were left intact. A frozen report selected 85
completed training/demo recordings; validation/test roles were not imported.
Reconstructing them produced 5,536 return starts, of which 2,836 windows contained
an intervention. The isolated model started fresh, received 1,000 replay updates,
two additional fresh-seed greedy sparse training episodes, and 500 more updates.

The evaluation used the same three 600-second validation cases: seed 10001/cap 1,
10002/cap 20, and 730824140/cap 70, with exploration zero and unchanged physics,
timers, demand and speeds.

| Metric | Reported v1 validation at step 2,062 | Isolated corrected check |
| --- | ---: | ---: |
| Mean stop across cases | 81.21 s | 46.21 s |
| Worst accumulated vehicle stop | 349.48 s | 252.82 s |
| Completed trips, all three cases | 214 | 293 |
| Throughput averaged across cases | 428/hour | 586/hour |
| Mean physical cost per second | 185.60 | 63.38 |
| Equal-case cost relative to cyclic baseline | 2.812 | 1.086 |

The corrected check made voluntary requests instead of exhibiting the approximately
99% Hold collapse. Its zero voluntary Hold percentage is not a success criterion;
use actual waits, cost and throughput. Some cases still exceeded the cyclic
baseline's cost. It is a short diagnostic, not a full 60,000-decision run, a
comparison at equal data/update exposure, or proof of an optimal final policy.
The original v1 validation checkpoint and the corrected model have different
training histories. Final test seeds were not used in this diagnostic.

Reproduction artifacts are local under `build/hold-learning-audit/`: frozen
`v1_report.json` / `v1_state.pt`, `replay_audit.json`, and
`v2_balanced_probe_results.json` with per-case metrics and raw recording paths.
They are experiment artifacts, not production weights to resume blindly.

## Restart instructions

1. Interrupt the v1 job, restart the Python kernel and reopen the updated
   `training script/train 12102026.ipynb` from disk. Setup must print
   `native-20261210-v2`.
2. Leave `resume_checkpoint=''` and use the new
   `build/native-training-12102026/run2-hold-fix` output folder. v1 checkpoints
   omitted outcomes and are explicitly rejected by the corrected trainer.
3. Run the notebook in order. To reuse completed raw traffic instead of recollecting
   it, set `dataset_dir` to the old Native run folder/report and optionally
   `demonstration_episodes=0`. The importer reconstructs returns; it does not load
   the old model, optimizer or replay. Input/camera/timer/cleanup contracts must
   still match.

Current v2 checkpoints retain full learning-state recovery. The old recordings,
weights, reports and running kernel were not modified by the isolated experiments.

Tests cover causal forced-action retention, time-consistent returns, episode
boundaries, truncation, sparse replay coverage, training/evaluation seed separation,
live/import parity, manifest role filtering, current exports and Native transport.

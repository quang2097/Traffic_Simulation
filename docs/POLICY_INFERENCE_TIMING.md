# Python worker flicker and inference timing

Implementation and regression note, 2026-12-09.

## Observed causes

The RL panel previously inserted `Policy worker is busy...` only while an asynchronous request was pending. Repeated requests added/removed that row and moved the surrounding interpreter controls. The loaded Python worker itself stays alive across requests: `PolicyRuntime::load()` starts it once and requests use its existing stdin/stdout pipes. Windows process creation already uses `CREATE_NO_WINDOW`.

A separate timing issue affected ordinary playback. Testing paused simulation while waiting for an action; ordinary playback could continue advancing vehicles, spawn clocks and waiting statistics until a reply was polled. Playback/render speed and inference latency could therefore change the observation used, the switch instant, and time spent all-red. A selection-wait guard was misplaced inside reset after control had already been stopped.

## Implemented correction

- The panel reserves stable status rows for the connected Python PID, completed inferences and last round-trip milliseconds. Ordinary inference does not show/hide an extra busy row.
- All RL decision boundaries wait for the pending action before accepting further simulated time, in normal playback as well as Testing.
- Replies are applied at that boundary with the existing epoch/decision-kind checks. Minimum green and full Tg/yellow/Tr remain enforced.
- Waiting is wall-clock computation time. Actual safety timers and their associated traffic costs still run for their full simulated durations.
- Manual Step preserves its remaining duration during inference waits. `advanceTick()` reports whether the engine accepted the requested quantum; this also preserves SUMO's accumulated sub-step behavior when a small manual quantum has not yet produced its next 0.1-second engine step.
- The same Python process and loaded weights are reused throughout control. No retraining or inference-time weight updates were introduced.

## Reproduction and measurements

`tests/PolicyLatencyTests.py` exports an actual 36-input, four-group/eight-camera Q-network with deterministic test weights. `tests/fixtures/policy-delay-worker.py` runs the real policy implementation, logs its process/model lifetime and observations/actions, and optionally adds 80 ms to every prediction. The C++ UI harness runs the authored `Map/hallo` scenario with seed 900, a 30-vehicle cap, and identical demand for both cases.

The pre-fix Native reproduction ran 30 simulated seconds:

| Measurement | No artificial delay | Added 80 ms/request |
| --- | ---: | ---: |
| Simulated seconds advanced while an action was pending | 2.8 | 7.8 |
| Mean stopped seconds | 4.431875 | 3.9309375 |
| Maximum stopped seconds | 15.74 | 15.74 |
| Camera-observed stopped-vehicle seconds | 142.0 | 124.8 |

The different traffic results demonstrate the unintended timing dependency. The direction of these differences does not establish a benefit from slower inference.

After correction, the Native regression also completes a two-second manual Step, for 32 simulated seconds total:

| Measurement | No artificial delay | Added 80 ms/request |
| --- | ---: | ---: |
| Simulated seconds advanced while an action was pending | 0 | 0 |
| Mean stopped seconds | 5.1216145833 | 5.1216145833 |
| Maximum stopped seconds | 17.74 | 17.74 |
| Camera-observed stopped-vehicle seconds | 164.1416666667 | 164.1416666667 |

The test requires exact equality of complete model observations, masks, decisions, recorded phase history and result metrics between the two worker-delay cases. It also checks one model load/worker PID, successful green choices, stable worker-status text, and the complete manual-step duration. A separate SUMO variant exercises the same assertions using the actual SUMO backend. The fixed test weights isolate inference scheduling; trained policy quality remains a separate held-out traffic evaluation.

## Run the checks

Build `sumo_ui_smoke`, `traffic_training` and `step_batch_tests` with the documented toolchain, with the Python training/export dependencies installed. Then:

```powershell
ctest --test-dir build --output-on-failure -j 1 -R "^(policy_latency|step_batch)$"
ctest --test-dir build --output-on-failure -j 1 -R "^policy_latency_sumo$"
```

The SUMO variant needs the installed runtime and local TCP permission. Older policy/metadata compatibility and timer regressions are registered separately in CMake. A slow worker can still reduce wall-clock playback throughput; its inference time no longer adds simulated traffic delay in this control path.

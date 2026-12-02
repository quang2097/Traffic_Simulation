# Native simulation performance

The native engine reuses path-segment geometry within each car-following query,
vehicle diagonals within each collision-statistics scan, and displacement within
each telemetry update. Collision checks calculate merge-claim headings only when
a sublane reservation needs them. Temporary path geometry is discarded after
each query, so edits, lane changes, recovery plans and vehicle removal cannot
leave stale geometry behind.

The physics step remains 10 ms. Braking equations, route sampling, candidate
order, swept collision checks, traffic-light rules and recovery settings retain
their existing behavior. SUMO stepping is unchanged.

## Reproduce the benchmarks

```powershell
cmake -S . -B build/optimization -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAFFIC_BUILD_UI=OFF -DTRAFFIC_BUILD_BENCHMARKS=ON
cmake --build build/optimization --target simulation_benchmark -j 4
.\build\optimization\simulation_benchmark.exe all 42 500
.\build\optimization\simulation_benchmark.exe junction 42 3000
```

`straight` simulates 96 vehicles queuing on eight parallel tracks. `sampled`
uses the same traffic with paths sampled every 5 cm to stress repeated segment
work. `junction` loads the saved seven-lane signal-compliance fixture, offers
mixed vehicle classes once per simulated second and exercises congested roads
and junction approaches. Routing refresh, automatic stuck deletion and recovery
searches are disabled in these benchmarks to isolate repeatable physics work.
Scenario setup is outside the timer; demand insertion and state hashing are
inside it. The benchmark also rejects physical collisions and final poses
outside the map.

CSV output includes a `state_digest` built from raw floating-point vehicle poses,
speeds, stop times, route progress, queue flags and counters after **every** step.
Compare digests only for the same scenario, seed, step count, compiler and build
options. Preserve a baseline executable before changing the engine, then run both
versions with identical arguments. Matching final fleet sizes alone is not an
adequate behavior check. Timings are measurements, not pass/fail thresholds.

## Measured results

Local Windows Release builds with GCC 16.1.0, measured on 2026-12-02. Each row
shows the median wall time across seeds 7, 42 and 123; the synthetic queue setup
is identical across seeds. All nine before/after per-step state digests matched.

| Scenario | Physics steps | Before | After | Speedup |
| --- | ---: | ---: | ---: | ---: |
| Straight queue | 500 | 1.115 s | 0.626 s | 1.78x |
| Densely sampled queue | 500 | 11.644 s | 3.303 s | 3.53x |
| Congested junction | 3,000 | 16.489 s | 11.560 s | 1.43x |

[Raw measurements and state digests](simulation-performance.csv). These workloads
measure native stepping; they do not predict UI frame rates or SUMO performance.

## Regression coverage

```powershell
cmake --build build/optimization -j 4
ctest --test-dir build/optimization --output-on-failure
```

`car_following_geometry` covers short and densely sampled paths, repeated points,
different leader lengths and braking horizons, a leader beyond a path corner,
equal-speed queue ordering, and both the snapshot and live-entity query paths.
The existing suite covers saved red/all-red signal compliance, vehicle classes,
lane-change rollback, junction priority, completion/deletion statistics, training
data, and native/SUMO integration.

Validation for this change: all 55 tests in the UI-enabled build passed, along
with the existing stopped-time telemetry and parallel-collision determinism test.

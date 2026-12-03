# Simulation testing

Launch `build/traffic_testing.exe` and open **Testing** in the top navigation.
Configure the map, destinations, spawn nodes, lane exits, vehicle profiles and
signals first. Testing uses the current design, including unsaved edits.

1. Choose **Native** or **SUMO** as the engine.
2. Choose **Fixed time**, **RL controlled**, or **Paired: fixed time + RL**.
   Fixed time uses your configured signal timings and linked group rotations.
   For RL, load weights and assign groups in **RL controller** first. Testing
   uses the same controller and mandatory Tg, yellow and Tr sequence.
3. Choose a stop rule: **Simulated time**, **Completed vehicles**, or
   **Whichever comes first**, then enter the applicable limits. Duration is
   simulated seconds. Completed trips include configured green junction
   clearing, as in the main simulation; inspect the full snapshot for the
   separate destination and green-clearance counts.
4. Set the seed, repetitions and maximum active + pending vehicles. Increment
   seed per repetition gives independent repetitions. In paired mode each
   repetition runs fixed time, then RL, using the same seed and offered arrivals.
5. Set minimum/maximum random peak rates and the interval between new draws.
   Click **Start test batch**.

## Proportional random demand

Each interval draws one uniformly distributed peak rate `R` between the configured
bounds. Every spawn node uses its original authored rate as a weight:

```
node rate = R * original node rate / highest original spawn-node rate
```

For authored rates 2 and 4 vehicles/s, a peak of 3 produces rates 1.5 and 3.
Zero-rate nodes stay at zero. At least one spawn node must have a positive rate.
Setting identical bounds gives a constant peak.

Each node generates Poisson arrivals from its own seeded random stream. Peak
draws and offered arrival times are independent of controller choices, insertion
success and the vehicle cap. When the cap is reached, arrivals are counted as
offered but not inserted; they do not form a hidden queue. The cap includes SUMO
requests waiting for network insertion. Authored node rates are restored between
runs and after the batch.

## Execution and results

Every trial resets vehicles, statistics, simulation time and random seeds. Map
and controller edits are disabled during a batch. Pause/resume and playback speed
remain available. RL inference waits do not advance simulated time. A duration
limit clamps the last Native simulation tick. SUMO durations round up to its
0.1-second step boundary, shown before starting and recorded in the CSV alongside
the requested duration. A completed-vehicle limit stops on the
first tick that reaches the target and can exceed it if several trips finish
together. A count-only test keeps running until the target is reached or you
stop it; use **Whichever comes first** for a time bound.

The **Results** section retains every finished run for the current app session,
including runs from later batches. The Testing section also shows the live run
and a compact results table. Results include seed, controller, stop reason,
duration, completed trips, throughput, mean/maximum stopped time, active/pending
vehicles, offered arrivals, successful insertions, peak population and collisions.
Select a row and open its full snapshot for all settings and engine diagnostics.
Stopped-time averages include active, completed and removed trips, including
vehicles that never stopped; pending SUMO insertions are separate.

**Stop test batch** retains the current partial run and cancels remaining trials.
Completed results survive traffic resets. They remain in memory until explicitly
cleared or the app closes. Use **Append unsaved test results to CSV** in Results
to preserve them; repeated export to the same path in the same session skips
already exported runs. The default file is `results/testing-session.csv`, relative
to the app's working directory. Test CSVs add batch, stop-rule, demand and policy
settings to the standard result snapshot. Use a separate CSV from manual result
snapshots because their headers differ. An incompatible existing header is
rejected without modifying the file.

# Save and load complete simulation setups

Open **Configuration** in the main toolbar. Finish or cancel any map/lane editing
action first (Esc cancels it), then:

1. Choose a filename ending in `.traffic`.
2. Click **Save current configuration**, or **Save configuration as...** to browse.
3. Next time, click **Load configuration...** and select that single file.
4. Press **Play** to start the restored setup from its saved seed.

The File menu also provides **Save current configuration...** and **Load simulation
configuration...**. From the project folder, a configuration can be opened directly:

```powershell
.\build\traffic_lab.exe "C:\Scenarios\my-junction.traffic"
```

## What the file contains

| Configuration | Saved content |
| --- | --- |
| Map | Embedded road/marking pixels and physical scale, including unsaved map edits |
| Network | Nodes, roads, widths, lane connections/priorities, spawn/destination nodes and authored spawn rates |
| Lights | Signal identities/directions, lane assignments, detectors, junction completion options, fixed-time timing, linked groups, Tg and Tr |
| Vehicles | Applied class percentages plus pending mix edits; length/width, speed/acceleration distributions, following gaps/headways and deceleration settings |
| Simulation | Native/SUMO selection, seed, population cap, automatic spawning, clock/speed and collision/traffic/routing/recovery options |
| Training | Camera range/class cutoffs, group cameras, random-demand ranges/intervals/seed, action exploration, maximum-red toggle, Tg/yellow/Tr/minimum green and output preferences |
| Testing/results preferences | Controller/stop criteria, repetitions, seeds, population/rate limits, CSV paths, labels and notes |
| RL setup | Model family, interpreter/model paths, decision settings, camera display/calibration choices and whether policy control was enabled |
| View/editor preferences | Workspace, map zoom/pan, display/route/clearance options and authoring defaults |

Map, network and signal data are embedded, so loading does not need the original
PNG, `.nodes` or `.signals` files at their previous paths. Saving during randomized
recording preserves authored node rates and demand settings rather than one
temporary randomized rate. Active signal controllers are saved with their original
manual/fixed-time schedules, so a temporary held phase does not replace the design.

## Policy weights and installed runtimes

**Include policy weights** is enabled by default. If a model is selected, the file
includes its weights and any matching `<weights>.json`, `<weights>.data`, and
sibling `model_meta.json`. Loaded models are reopened from a private extracted copy;
if policy control was enabled, it is prepared again while simulation stays paused.
The saved camera/timer overrides take precedence over model metadata during this
restore. Turning off this checkbox saves the model path as a reference instead.

Python and its inference packages, and the SUMO runtime for SUMO setups, must still
be installed on the machine. Interpreter/output paths remain the configured values;
when sharing across computers, choose the receiving machine's interpreter/output
paths if needed. The model files and map/network geometry themselves travel inside
the `.traffic` file.

## Run behavior and file handling

Loading starts a fresh, paused run at time zero with the saved seed. It does not
resume live vehicle positions, an unfinished manual step, recording or a test batch.
Existing in-memory comparison results are retained. Finish recording/testing
before loading another setup; saving configuration does not stop the current run.

Files have a format version and per-entry checksums. Map/settings/network/lights
and backend readiness are checked before replacing the current setup. Invalid or
truncated files are rejected. Saving validates settings and atomically replaces
the destination, preserving the previous file if validation or writing fails.

The native seeded replay, complete setting round-trip, Unicode/moved files,
corruption handling, model restoration and Native/SUMO loading are covered by
`configuration_bundle`, `configuration_ui`, `configuration_sumo_ui` and the policy
integration checks.

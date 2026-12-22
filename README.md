# Traffic Lab — Native simulation

The desktop application runs on Windows and includes the Native traffic engine,
dataset recording, and RL policy control. The build below
produces **`traffic_lab.exe` with all current features**.

**Development direction (2026-12-10): Native is the engine used for training,
validation, and ongoing simulation development and optimization.** The retained
SUMO integration is legacy; no further SUMO development or optimization is planned.
Training and validation scripts launch only the Native runner and require no SUMO runtime.

**New training workflow:** [train 12102026.ipynb](training%20script/train%2012102026.ipynb)
starts fresh with the current Native camera inputs, safety pipeline and waiting
objective. It collects new demonstrations, trains a shared camera/group DDQN,
selects weights using measured traffic rollouts, and saves full learning state.
It does not load older policies or convert older datasets. See the
[new training guide](docs/NATIVE_TRAINING_12102026.md).

For repeated green → red → same-green loops, separate [group-selection scripts](docs/GROUP_SELECTION_SOLUTIONS.md)
provide no-repeat and oldest-first wrappers for existing weights, fresh training
variants, and a shared model for larger group layouts.

For developers and AI collaborators, start with the detailed
[system implementation handoff](docs/AI_SYSTEM_HANDOFF.md), covering architecture,
signal safety, dataset/model contracts, training, augmentation, persistence and tests.

## Build on Windows

Use **64-bit Windows, MSYS2 UCRT64 GCC, CMake 3.20+ and Ninja**. The desktop uses
Win32/OpenGL and includes ImGui as a Git submodule. Native simulation can be built
and run with these tools alone; SUMO and Python setup are optional sections below.

### 1. Install the build tools

Install [MSYS2](https://www.msys2.org/), then open **MSYS2 UCRT64** from the Start
menu. Run this in that terminal:

```bash
pacman -Syu
```

If the update asks you to close the terminal, reopen **MSYS2 UCRT64** and run
`pacman -Syu` again. Then install the compiler, build tools and Git:

```bash
pacman -S --needed git mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja
```

The compiler and build tools target the UCRT64 environment. See the
[official MSYS2 CMake guide](https://www.msys2.org/docs/cmake/) for details.

### 2. Download the source, including ImGui

In **MSYS2 UCRT64**, navigate to the parent directory where you want the project,
then run:

```bash
git clone --recurse-submodules https://github.com/quang2097/Traffic_Simulation.git
cd Traffic_Simulation
```

If you already cloned the repository, open its folder and initialize the submodule:

```bash
git submodule update --init --recursive
```

You should now have `CmakeLists.txt` and `libs/imgui/imgui.cpp` in the checkout.
All commands below run from this project folder.

### 3. Compile and launch

Run these commands in **MSYS2 UCRT64**:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --target traffic_ui traffic_training --parallel 4
./build/traffic_lab.exe
```

| Program | CMake target | Output file |
| --- | --- | --- |
| Desktop application, including all features below | `traffic_ui` | `build/traffic_lab.exe` |
| Headless dataset/live-training runner | `traffic_training` | `build/traffic_training.exe` |

The target name stays `traffic_ui` even when you change the executable's name.
Run the application from the checkout so its scripts and examples remain available.
The application starts paused on **Native**; click **Start** to run. Switching
engines and loading a saved configuration pause traffic. After updating or editing source files, repeat the configure
and build commands above. Close the running executable before rebuilding it.

### PowerShell alternative

After installing the tools and cloning the repository, you can build from
PowerShell opened in the project folder. Add the compiler/tools to this terminal's
`PATH` first (adjust the path if MSYS2 was installed elsewhere):

```powershell
$env:Path = "C:\msys64\ucrt64\bin;$env:Path"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --target traffic_ui traffic_training --parallel 4
.\build\traffic_lab.exe
```

## Optional SUMO runtime (legacy)

Install a 64-bit [Python for Windows](https://www.python.org/downloads/windows/).
The examples below use the tested Python 3.13 interpreter. In **PowerShell**, from
the project folder:

```powershell
py -3.13 -m pip install --target build/sumo-runtime -r requirements-sumo.txt
.\build\sumo-runtime\sumo\bin\sumo.exe --version
```

Then open the app and choose **Project → Legacy SUMO → Use SUMO**. The app finds the
runtime in `build/sumo-runtime/sumo`; you can also point `SUMO_HOME` to an existing
SUMO installation. Installing SUMO does not require rebuilding the app.
`scripts/install-sumo.ps1` performs the same installation when `python` is on `PATH`.

## Optional RL weights and local training

Python is used for model inference/training. In **PowerShell**, from the project
folder, create the environment used by the app and its Python integration tests:

```powershell
py -3.13 -m venv .venv-rl313
.\.venv-rl313\Scripts\python.exe -m pip install -r requirements-training.txt
```

This installs ONNX Runtime, PyTorch and the training/export dependencies. Select
this environment's `python.exe` under **RL controller → Load policy → Python
runtime** if it is not selected automatically. See [RL controller setup](docs/RL_CONTROLLER.md)
for inference-only dependencies. The [Colab notebook](training%20script/train%201232026%20colab.ipynb)
includes its own dependency setup and can be used separately.

## Build and run tests

From the project folder, configure again after creating the Python environment
so CMake registers the Python tests, then build all targets:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --parallel 4
```

For a short Native-only check, with no SUMO or Python runtime needed:

```bash
ctest --test-dir build --output-on-failure -j 1 -R "^(tg_training|max_red_training|training_data|native_ui_startup)$"
```

After installing the optional SUMO and Python dependencies, run the full suite:

```bash
ctest --test-dir build --output-on-failure -j 1
```

If you use a different Python environment, add
`-DTRAFFIC_RL_PYTHON="C:/path/to/venv/Scripts/python.exe"` to the configure command.

## Build troubleshooting

| Problem | Fix |
| --- | --- |
| `cmake`, `g++` or `ninja` is not found | Open **MSYS2 UCRT64**, install the packages in step 1, or apply the PowerShell `PATH` line above. |
| `ImGui missing` / empty `libs/imgui` | Run `git submodule update --init --recursive` from a Git clone of the repository. |
| CMake reports a different generator/compiler or an old source path | Configure a fresh build directory, such as `-B build/clean`, then use that same directory for building, testing and launching. CMake caches belong to one checkout/toolchain. |
| Linker cannot overwrite the `.exe` | Close the running app, or configure another name with `-DTRAFFIC_UI_OUTPUT_NAME=traffic_lab_new`. |
| Missing `libstdc++-6.dll`, `libgcc_s_seh-1.dll` or `libwinpthread-1.dll` | Launch from **MSYS2 UCRT64**, or add `C:\msys64\ucrt64\bin` to the launching terminal's `PATH`. |
| Legacy SUMO mode reports a missing runtime | Follow **Optional SUMO runtime (legacy)** above, or set `SUMO_HOME` to the folder containing `bin/sumo.exe`. Current Native training/validation does not require this. |
| Python/model dependencies are missing | Install them into the exact interpreter selected in the RL panel; rerun CMake configuration to register Python tests. |

## Features

**Optional lane connections:** Manual lane-exit assignments are optional for
Native simulation, recording and evaluation. Starting with assignments missing
shows a warning every time and lists the affected lanes. Traffic uses available
inferred routes; explicitly closed exits remain closed. Invalid lane references
and invalid geometry still require correction. Interactive Native runner resets
include missing assignments in `connection_warnings`.

**Remove arrivals at a destination:** In **Design → Roads and nodes**, click a
node and open **General → Remove all arriving vehicles**. Enabling it also marks
the node as a trip destination. Every incoming vehicle finishes there; no manual
lane-exit connections are required at that destination. Existing onward roads
and exit assignments stay in the design, and vehicles spawned at the node can
still depart. Arrivals count as completed destination trips and retain their
stopped-time statistics. This Native setting is saved in `.nodes`, lane snapshots
and complete `.traffic` configurations; older files leave it off.

**Workflow navigation:** The desktop groups its pages under **Design** (roads,
nodes, lights), **Simulate** (Native, vehicles), **Train** (data, RL controller),
**Evaluate** (results, testing), and **Project** (configuration, files, legacy SUMO).
Drag the divider beside settings to resize the form; training and policy forms
open wider by default. Double-click the divider to restore its default width.
Setup checklists link to missing lane exits, lights and groups. Detailed guidance
is expandable, and timer tooltips explain the full Tg → yellow → Tr pipeline.
Map options include a legend and editing overlays. Results shows current metric
cards, a first-comparison action and charts for completed test runs. Current
recording, policy and evaluation controls use Native.

**Complete setup files:** Open **Configuration**, choose a `.traffic` filename and click **Save current configuration** (or **Save configuration as...**). Next time, **Load configuration...** restores the embedded map, node/lane network, lights and groups, vehicle percentages/distributions, demand rates/seeds, engine options, camera/timers, training/testing preferences and view settings. **Include policy weights** packs the selected model and its matching metadata/companions; previously loaded policy control is restored with the saved overrides. Loading prepares a fresh paused run. You can also use **File → Load simulation configuration...** or pass the file to the executable. [Save/load guide](docs/SIMULATION_CONFIGURATION.md).

**Randomized training episodes:** In **Training data → Training episodes and vehicle limits**, set a vehicle-limit range and simulated reset interval, with optional seed randomization. Each reset saves a complete episode, clears traffic and starts the next episode in the same dataset. Starting seed reproduces the sequence, and settings are included in saved configurations. [Details](docs/TRAINING_DATA.md#randomized-vehicle-limits-and-episode-resets).

**Individual camera queues:** New setups enable **Training data → Separate queue class for each camera**. Models receive every camera's none/short/moderate/long class independently, plus group states/timers. Both notebooks, live fine-tuning and the CLI trainer support this schema and export the camera mapping in the weights. The RL section displays each camera and checks its binding before control starts. Record into a new dataset folder and retrain; older group-summary models remain supported. [Details](docs/TRAINING_DATA.md#separate-camera-classifications).

**Fixed/free group order:** Choose **Training data → Hold / switch and final Tr → Group selection order**. Free order allows any queued red group; fixed order permits only the next assigned group cyclically, while retaining hold. Both preserve minimum green, Tg, yellow and Tr. Datasets, both notebooks, CLI training, exported weights and saved configurations carry the selected order. The runner accepts `--group-order free|fixed`. Train separate models for each mode. [Details](docs/TRAINING_DATA.md#fixed-or-free-group-selection).

**Optional maximum red:** In **Training data → Hold / switch and final Tr**, turn off **Enforce maximum red before forced switch** to hold green until an accepted voluntary request. Minimum green, Tg, yellow and full Tr still apply. Datasets and model metadata record the mode (`max_red_enabled: false`, `max_red_s: 0`); both notebook editions and the CLI trainer preserve it and reject mixed modes. The headless runner accepts `--max-red-enabled false` or `--max-red 0`. Known model metadata restores the toggle when loading; edits afterward remain in effect when control starts. [Details](docs/TRAINING_DATA.md#optional-maximum-red-switching).

**Colab-only training:** [train 1232026 colab.ipynb](training%20script/train%201232026%20colab.ipynb) is a separate, self-contained Google Colab edition. Mount Drive, set dataset/output folders, run offline CQL training, and download the verified TorchScript/ONNX bundle with embedded camera/timer metadata. It uses Python packages only, selects a GPU when available, and has no local simulator, compiler or platform setup. The original `train 1232026.ipynb` is unchanged.

**Training speed sampling:** **Training data → Vehicle speed sampling** exposes per-type mean desired speed and standard deviation, with optional speed-factor randomization at episode resets. The local notebook's **Title 3** has equivalent speed controls and an optional live road-limit override. Speeds use m/s; effective profiles are recorded per episode. [Details](docs/TRAINING_DATA.md#vehicle-speed-sampling).

**Live DDQN traffic controls:** The local notebook's **Title 3** now exposes randomized vehicle limits and traffic seeds, spawn-rate bounds/change intervals, quiet probability and episode duration. Conditions are sampled at each episode/reset; the Native runner applies them and logs the actual settings. Equivalent CLI flags are available. Rebuild `traffic_training` before using the new controls. [Details](docs/RL_CONTROLLER.md#randomized-live-ddqn-episodes).

**Updated training notebook:** [train 1232026.ipynb](training%20script/train%201232026.ipynb) validates schema-5 episodes, excludes forced-switch outcomes, honors recorded masks/durations, splits whole seeds and restores the best validation checkpoint. Optional Stage 2 uses the real C++ simulator. TorchScript/ONNX exports embed the actual training camera/timers, with a ZIP bundle. Load with **Auto** in `build/traffic_lab.exe`. **RL controller → Camera calibration for loaded policy** lets you edit range/cutoffs or explicitly use the weight's calibration. Loading preserves the current camera by default; starting/restarting control preserves edits. [Notebook and camera guide](docs/RL_CONTROLLER.md#train-1232026ipynb-and-camera-calibration).

**traffic_policy (7).pt:** `build/traffic_lab.exe` supports its 20-input, five-action export with a 256 → 256 → 128 trunk. Auto detection reads the exported layer widths/depth and preserves the trained graph, normalization and safety masks.

**train (3).ipynb weights:** `build/traffic_lab.exe` auto-loads the current 20-input classifier export and the saved 56-input four-group dueling export, in TorchScript or ONNX. Existing normalization stays embedded; known metadata restores settings, while missing timers/camera settings stay configurable. [Loading and corrected export helper](docs/RL_CONTROLLER.md#train-3ipynb-exports).

**Simulation testing:** Run `build/traffic_lab.exe` and open **Testing** for fixed-time, RL or paired comparisons in Native. Set simulated duration and/or completed-vehicle limits, seed, repetitions, vehicle cap and proportional random spawn rates. Every run is retained in **Results**, with CSV export. [Testing guide](docs/SIMULATION_TESTING.md).

**Dataset preparation:** Use `build/traffic_lab.exe`. Voluntary requests require a red group with `queue_code > 0`, enforced in recording and model masks; all-empty groups yield hold-only. Maximum-red relief can still serve empty groups. Stage 1 CQL excludes forced-switch outcomes and reports excluded counts. Camera presets support 25 m (10/20 m cutoffs) and 50 m (15/35 m), with consistent named settings in exported files. Maximum-red and Tg/yellow/Tr safety remain enforced. [Details](docs/PRACTICAL_RL.md#stage-1-and-forced-safety-interventions).

**Practical RL + Tg:** `build/traffic_lab.exe` adds a configurable green countdown (Tg, default 5 s) before yellow and full all-red Tr. New recordings use five queue-class/controller features per group, legal masks and duration-aware transitions. Includes CQL/Double-DQN training, live C++ fine-tuning, ONNX/TorchScript export and held-out evaluation. [Workflow and migration guide](docs/PRACTICAL_RL.md).

**Fixed-time group rotation:** Click a light and open **Linked light groups**. Assign lights to groups at the same junction, set **Green for every group**, **Tg: green countdown before yellow**, **Yellow for every group** and **Tr: all-red between groups**, then **Apply fixed-time rotation**. Only one group is green at a time. After its base green, it remains green for the full Tg countdown before yellow. After yellow ends, every group stays red for the full Tr before the next occupied group turns green. Supports up to 64 groups with multiple physical lights per group in Native and SUMO; save the map/network's `.signals` companion to keep settings. Independent offsets are ignored during rotation. [Normal Tr controls](docs/DUAL_ENGINE_UI.md#shared-tr-for-normal-traffic-lights).

**train (1).ipynb weights:** DuelingDQN also recognizes its embedded safety-mask model (`min_green_t`). Load the exported `traffic_policy.pt` with **Auto** or **DuelingDQN**, or its ONNX file with **DuelingDQN**. The exported yellow/Tr/minimum-green action mask is preserved. Match the supplied notebook's **Tr 20 s / yellow 3 s / minimum green 5 s** in Training data before enabling policy control. [Masked policy details](docs/RL_CONTROLLER.md#train-1ipynb-embedded-safety-mask-weights).

**train.ipynb policy:** The RL controller now supports its dueling DQN trained with CQL followed by Double-DQN. Load `traffic_policy.pt` with **Auto** or **DuelingDQN**. Its ONNX export also works; choose **DuelingDQN** explicitly or use Auto's compatible joint DQN contract. Embedded normalization, 28-feature queue/wait observations and all three hold/switch actions are preserved. The previous DQN export remains supported. See [model format and action mapping](docs/RL_CONTROLLER.md#trainipynb-cql-followed-by-dueling-double-dqn).

**Append training data:** In **Training data**, choose your existing dataset folder and leave **Append to existing dataset** enabled. Each finalized run is added to the folder's combined `transitions.jsonl`, with a `session_id` identifying its own CSVs, metadata and scenario snapshot subfolder. Earlier records are preserved. Disable the checkbox to require a new empty dataset folder. The batch/live runner also appends when reusing `--output` (use `--append false` for a new dataset). See [dataset append and episode layout](docs/TRAINING_DATA.md#append-runs-to-one-dataset).

**Time-consistent RL and late green selection:** New data default to schema 9 and `sum_max_wait_v3`: summed stopped-vehicle seconds plus maximum-wait urgency, with no average denominator and zero extra switching cost. Physical waiting continues through the full Tg/yellow/Tr sequence. Dense cost traces make discounting consistent across long and short actions. In free-order control, the model selects the next green from fresh queues after clearance; fixed order and maximum-red service retain their restrictions. The local notebook can warm-start exported TorchScript weights through `RESUME_WEIGHTS` and skip offline CQL. Older weights keep committed-phase control. See [training and fine-tuning settings](<training script/README.md>).

**Dataset orientation augmentation:** `python scripts/augment_traffic_dataset.py "path/to/raw_dataset" --output "path/to/new_dataset" --camera-permutations` expands complete episodes across compatible group/camera permutations without changing the source. Four equivalent groups with two cameras each allow 384 permutations. Use `--dry-run` to preview and point the notebook's `ROOT_DIR` at the new folder. Fixed-order data only rotates; original seeds keep copies in one training split. See [augmentation settings and symmetry assumptions](docs/TRAINING_DATA.md#expand-group-and-camera-orientations-with-python).

**Open-junction cleanup:** **Delete stopped in open junctions** defaults to enabled with a **3-second** stationary timeout in the viewer, dataset runner and live DDQN training. Adjust it under **Native simulation / SUMO → Monitoring**. It applies to vehicles stopped inside open junctions; approach queues waiting at red remain. Deletions have their own counter and do not count as completed trips. New datasets record the setting, and exported weights restore it when loaded. Older weights use the enabled, 3-second default. Loading a saved `.traffic` configuration keeps that configuration's explicit settings.

**Manually delete a vehicle:** Click a vehicle on the map, then press **Delete** or use **Delete vehicle (complete trip)** in the inspector. This works while running or paused, in Native and SUMO. Only the selected vehicle is removed; it counts as one completed trip, including its stopped-time statistics, without advancing the clock. The Delete shortcut is inactive while typing, dragging controls, using a map tool or a popup. Live statistics, Results and CSV schema 3 report `manually_completed_trips` separately; total completed trips and throughput include them, while `destination_completed_trips` excludes manual and green-clearance completions. Choose a new comparison CSV if an older file has a different header.

**Complete a junction on green:** In **Traffic lights**, select a light and open **Junction completion**. Its downstream connected junction is selected automatically when the signal has a road-station link; otherwise choose **Junction to clear**. Enable **Complete junction vehicles on green** and adjust **Clear radius (m)** to cover the junction. The orange circle shows the affected area. Each change from red/yellow to green removes every vehicle whose center is inside that circle and counts it as completed, retaining stopped-time statistics. It fires once per green change, so vehicles entering during that green remain in the simulation. Outside queues, other junctions and pending SUMO insertions are preserved. Works in Native and SUMO, including external/RL phase control. Save the map/network's `.signals` companion to preserve the setting. The option is off by default; installing or enabling an already-green light does not clear traffic. Results CSV schema 2 reports `completed_on_green` and `destination_completed_trips` separately, with both included in total completed trips and throughput. Choose a new CSV if an older comparison file has a different header.

Native lane changes are conservative: slower evaluation, a 15-second cooldown, substantial speed gains, and no automatic keep-right weaving. A vehicle that stops during a merge returns fully to its original lane and disables further lane changes for that trip. The original return position is protected during the merge so rollback has a clear fallback.

**Optional overlap recovery:** In **Native simulation → Native recovery**, enable **Allow vehicles to overlap when stuck** to clear persistent blockages. Normal spacing applies first; after **Reservation timeout** (15 seconds by default), one vehicle releases stale reservations. If still stopped after **Extra wait before overlap** (3 seconds by default), it may pass through other vehicles at low speed until clear. Road boundaries, red lights, and priority yields still apply. This option is off by default and works independently of **Release stale reservations**. Turning it off prevents new overlap escapes; a vehicle already overlapping finishes separating. Intentional overlaps remain visible in collision statistics.

**Save results for comparison:** Open **Results** (also **File → Simulation results**), enter a run label and notes, then click **Save snapshot to CSV**. Each click appends one row to the chosen file; the default is `results/comparison.csv` relative to the application's working directory. The panel shows the absolute saved path. Change settings, reset traffic, run for the same simulated duration, and save to that same CSV with a different label. Open it in Excel or another spreadsheet application to compare completed trips/hour, stopped seconds, active/pending/completed/removed vehicles, speed, native collisions/overlaps and separate SUMO counters. Rows include UTC save time, a run ID, the seed used at reset, controller, source paths, demand rates, signal timings, vehicle profiles and key recovery settings. Saving neither pauses nor resets traffic. Multiple saves within one run retain its ID; reset or engine activation starts a new ID. Stop averages always include active, completed and removed trips, including zero-stop trips; pending vehicles are reported separately. Settings are snapshots at save time and paths do not save design edits. Save the PNG/network separately when preserving a scenario. Existing CSVs with incompatible headers or incomplete final rows are rejected without modification.

**Simulation display** in the main toolbar toggles map/vehicle rendering during any simulation. Turning it off skips drawing and the inspector while physics, timers, statistics and recording continue; turning it back on preserves the current run.

**Training data** supports up to 64 groups and multiple lights/lane timers per group, using saved linked assignments. The UI, batch runner and live Python environment export all groups. Two-group data stays schema 2; larger runs use schema 3 with explicit group counts and variable observation/reward/action lengths. It records camera-limited queue categories, phase/red ages, cumulative per-signal wait statistics, randomized node demand and RL transitions. Hold/request control keeps a phase until requested or the maximum-red threshold forces yellow followed by a full all-red **Tr**. Use `build/traffic_lab.exe`, the batch `traffic_training` runner, or the live Python environment. See [training/data export guide](docs/TRAINING_DATA.md).

**RL controller** loads exported ONNX/TorchScript policies for two synchronized signal groups (up to four physical lights). Each agent observes its group's upstream packing density and chooses a green duration; yellow and clearance are handled by the shared cycle. Model-family auto detection falls back to a selection dialog for MAPPO, IPPO, QMIX, IDQN, DQN, MPLight, CoLight, PressLight or MA2C. See [policy formats, observation/action contract, and runtime setup](docs/RL_CONTROLLER.md).

The C++/ImGui application includes both implementations. Open **Native simulation** or **SUMO simulation**, then click **Use Native** / **Use SUMO**. Browsing a section does not change engines. Activation resets vehicles and counters, preserves the common map, signals and vehicle profiles, and pauses.

- **Native** runs the previous C++ traffic controller, including native lanes, tapered widths, restriction sections, recovery controls and free junctions.
- **SUMO** runs actual headless Eclipse SUMO 1.28.0 through C++ TraCI for lane traffic, while keeping native free-junction handoffs. See [SUMO import boundaries](docs/SUMO_BACKEND.md).
- **Help → User manual**, the toolbar's **User manual** button, or **F1** opens the searchable in-app guide. Instruction paragraphs have moved there; the sidebars contain controls and live data.
- An active map tool shows **Cancel (Esc)** at the bottom-left of the map. It cancels connection, sever, sketch, insertion, painting and line-placement modes without changing committed geometry. Sketches also support Undo last point.
- Roads support up to **32 lanes per direction**. In a node popup, **Lane exits** assigns each incoming lane to specific outgoing node IDs and lane numbers. **File → Examples → Seven-lane routing** demonstrates this. See [lane connections and directional signals](docs/LANE_CONNECTIONS.md).
- Lane exits opens a visual editor beside the map: select one incoming lane by number, then click outgoing lanes or their numbered buttons. Gold marks the source; teal arrows show only its chosen exits. Apply or discard before switching source lanes. Links cross free road-mask space even when roads have no common junction. Birth chooses only reachable trip destinations. Fixed-size node badges stay visible above lights and traffic.
- Manual lane-exit connections are optional. Each run started with connections missing shows a warning listing the affected nodes, roads and lanes; available inferred routes remain usable. Explicitly closed exits stay closed, and malformed lane references still block the run. Set per-target-lane priority in **Lane exits**; **Native simulation → Junction priority** offers optional starvation relief, off by default.
- **Place signal node on road** inserts a station on the road guide. In **Signals**, choose the **Incoming approach**, select 1–3 **Timers on this approach**, set consecutive lane-group boundaries, and click **Apply road timers**. Each group has independent green/yellow/red/offset settings in **Traffic lights**; lane 1 is leftmost facing travel. One-way lights can cover all lanes; two-way lights cover only lanes entering the node. The **INCOMING** arrow points toward the node. Save the `.signals` companion to preserve groups and allowed-exit links.
- **Linked light groups → Add group** creates more synchronization groups (up to 64). Assign lights and lane timers from any road in the membership table, then **Apply fixed-time rotation**. Lights in a group turn green together; occupied groups take turns in number order with all-red Tr between them. Save the `.signals` companion to retain assignments.
- **Individual group timing → Apply individual group times** supports different green/yellow durations for different groups while preserving exclusive rotation and full Tr. Independent red/offset settings remain stored for use when the shared cycle is disabled; they cannot shift a rotating group's green into another group's turn.

See [Build on Windows](#build-on-windows) above for build commands, executable paths and optional checks.

Native mode does not start a SUMO process. SUMO searches `SUMO_HOME`, `sumo-runtime/sumo` beside the executable, then this project's `build/sumo-runtime/sumo`. A missing runtime does not silently switch engines: choose Native explicitly if desired. Python/pip is only the runtime installer; the running application and bridge are C++.

Use File for opening/saving PNG maps and .nodes networks. Keep their .signals companions together. The common vehicle profiles, independent spawn-node rates, light timings and detector controls work with the active implementation. The toolbar identifies that engine. Model-specific native controls appear only in its own simulation section.

[UI and engine-selection guide](docs/DUAL_ENGINE_UI.md) · [SUMO backend](docs/SUMO_BACKEND.md) · [Performance benchmarks](docs/PERFORMANCE.md) · [Earlier native documentation](docs/LEGACY_NATIVE_README.md)

**Camera queue timing:** New separate-camera training data includes queue-class ages and group green-history clocks; eight cameras/four groups use 36 model inputs. Both notebooks, live DDQN and exported weights support this layout. Vehicle stop timers reset at forward stop-line crossings while trip-wide results retain cumulative delay. See [timing data and model compatibility](docs/TRAINING_DATA.md#queue-state-timing-and-stop-timers).

**Built-in wait fairness:** New classification recordings use schema 8, an escalating penalty above 60 seconds of current vehicle stop time, and a group clock that resets whenever green starts. Eight cameras/four groups now use 36 inputs. Both training notebooks and the RL controller infer this layout automatically. See [reward and green-history details](docs/TRAINING_DATA.md#built-in-maximum-wait-penalty-and-green-history).

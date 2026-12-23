# Code file guide

This guide explains the source, executable scripts, notebooks, tests and build code in this checkout. Paths are relative to the project root. Files are grouped by responsibility so that related declarations and implementations are easy to find.

**Development direction:** Native is the engine for current simulation development, training, validation and policy evaluation. SUMO and TraCI files below document retained legacy integration. The current fresh-training entry point is `training script/train 12102026.ipynb`; older trainers and model contracts remain separate for compatibility.

Generated build files, IDE project metadata, installed Python packages, bytecode caches, office application profiles, model weights, recorded datasets, maps and configuration assets are outside the source inventory. The report-generation scripts under `output/` are included because they contain project-specific code. Bundled ImGui source and example build scripts are listed in the final section.

## Navigation

- [Build and program entry points](#build-and-program-entry-points)
- [Public C++ headers](#public-c-headers)
- [Native simulation implementation](#native-simulation-implementation)
- [Desktop interface](#desktop-interface)
- [Training, recording and evaluation in C++](#training-recording-and-evaluation-in-c)
- [Legacy integration and prototype files](#legacy-integration-and-prototype-files)
- [Python and PowerShell tools](#python-and-powershell-tools)
- [Training notebooks](#training-notebooks)
- [C++ regression tests and benchmarks](#c-regression-tests-and-benchmarks)
- [Python regression tests and fixtures](#python-regression-tests-and-fixtures)
- [Report-generation utilities](#report-generation-utilities)
- [Bundled ImGui code](#bundled-imgui-code)

## Build and program entry points

| File | What it does |
| --- | --- |
| [CmakeLists.txt](CmakeLists.txt) | Defines the C++17 `traffic` library, desktop and runner executables, ImGui integration, optional archived tests and CTest registration. Python integration tests depend on an existing `TRAFFIC_RL_PYTHON` interpreter. |
| [src/UiMain.cpp](src/UiMain.cpp) | Starts the Windows desktop application: creates the Win32 window and OpenGL context, initializes ImGui, handles window messages and drives `SimulationView`. This builds the `traffic_ui` target, normally named `traffic_lab.exe`. |
| [src/TrainingRunner.cpp](src/TrainingRunner.cpp) | Starts the headless Native `traffic_training` program. Loads scenarios, configures demand and signal control, records episodes, and exposes the JSON reset/step protocol used by Python training and evaluation. |
| [src/main.cpp](src/main.cpp) | Starts the retained `traffic_demo` command-line program, which uses the legacy SUMO backend on Windows and prints run statistics. It is separate from the Native training runner. |

## Public C++ headers

Headers declare shared types and APIs; most implementation lives in the corresponding `.cpp` files. Some small helpers are implemented entirely in their headers.

| File | What it does |
| --- | --- |
| [include/traffic/Simulation.hpp](include/traffic/Simulation.hpp) | Central simulation API and state: maps, footprints, vehicles, motion profiles, directed lanes, routes, signals, physics settings, recovery, telemetry and the `Simulation` class. |
| [include/traffic/Geometry.hpp](include/traffic/Geometry.hpp) | Declares convex polygon, swept-body, map-fit, line-intersection and clearance operations used for physical safety checks. |
| [include/traffic/NodeGraph.hpp](include/traffic/NodeGraph.hpp) | Defines authored road nodes, connections, lane sections, lane-exit rules and priorities, plus APIs for persistence, road compilation and signal geometry. |
| [include/traffic/Demo.hpp](include/traffic/Demo.hpp) | Declares the built-in example maps, junction network and demo lane generators. |
| [include/traffic/Parallel.hpp](include/traffic/Parallel.hpp) | Declares bounded parallel predicate processing and worker-count helpers; callers receive results only after every job has joined. |
| [include/traffic/SpawnClock.hpp](include/traffic/SpawnClock.hpp) | Implements the fractional spawn-credit helper, including floating-point tolerance that prevents duplicate arrivals near whole-credit boundaries. |
| [include/traffic/StepBatch.hpp](include/traffic/StepBatch.hpp) | Implements a cancellable requested-duration batch, divided into equal physics ticks no larger than 1/120 second for responsive manual stepping. |
| [include/traffic/SignalLearning.hpp](include/traffic/SignalLearning.hpp) | Defines camera regions, density observations and the older two-agent signal-duration controller with synchronized green, yellow and all-red timing. |
| [include/traffic/TrainingData.hpp](include/traffic/TrainingData.hpp) | Defines camera queues, wait tracking, reward profiles, snapshots, demand sampling, recording and the hold/switch controller, including group order and Tg/yellow/Tr safety. |
| [include/traffic/TrainingDataset.hpp](include/traffic/TrainingDataset.hpp) | Declares indexed dataset-session management, cancellation and atomic publication of completed recordings. |
| [include/traffic/TrainingEpisodes.hpp](include/traffic/TrainingEpisodes.hpp) | Defines validated episode-randomization settings and reproducible choices of vehicle caps and seeds. |
| [include/traffic/SimulationResults.hpp](include/traffic/SimulationResults.hpp) | Defines result context and metric snapshots, with CSV creation/appending and schema validation. |
| [include/traffic/SimulationTesting.hpp](include/traffic/SimulationTesting.hpp) | Defines fixed-time/RL test configurations, stopping rules, trial schedules and proportional seeded demand for comparisons. |
| [include/traffic/ConfigurationBundle.hpp](include/traffic/ConfigurationBundle.hpp) | Declares the versioned `.traffic` asset bundle, its save/load functions and temporary materialization of embedded assets. |
| [include/traffic/PolicyRuntime.hpp](include/traffic/PolicyRuntime.hpp) | Declares the persistent Python policy-worker client, asynchronous requests/replies, supported observation requests and process lifecycle. |
| [include/traffic/SimulationView.hpp](include/traffic/SimulationView.hpp) | Declares the desktop editor/controller, its UI state and the shared methods implemented across the view-related source files. |
| [include/traffic/UiWidgets.hpp](include/traffic/UiWidgets.hpp) | Implements reusable ImGui presentation helpers for cards, forms, guidance and other shared UI elements. |
| [include/traffic/SumoBackend.hpp](include/traffic/SumoBackend.hpp) | Declares the legacy SUMO backend, process ownership, road-traffic synchronization, open-junction handoffs and backend telemetry. |
| [include/traffic/TraCI.hpp](include/traffic/TraCI.hpp) | Declares legacy TraCI wire buffers, typed values, commands and the socket connection used to communicate with SUMO. |

## Native simulation implementation

### Core state, maps and geometry

| File | What it does |
| --- | --- |
| [src/Simulation.cpp](src/Simulation.cpp) | Implements the main simulation lifecycle: map queries, profiles and sampled vehicle motion, spawning, route installation, reservations, ticking, movement/collision checks and completion statistics. |
| [src/Geometry.cpp](src/Geometry.cpp) | Implements convex hulls, polygon distance, swept footprints and map-fit tests; supplies exact and accelerated geometric clearance checks. |
| [src/Motion.cpp](src/Motion.cpp) | Builds executable motion paths with smoothed corners, curves and footprint checks, avoiding instantaneous turns and movement outside the road mask. |
| [src/PngMap.cpp](src/PngMap.cpp) | Reads and writes PNG maps and translates semantic colors into map tiles; uses Windows imaging APIs on Windows and libpng elsewhere. |
| [src/MapFeatures.cpp](src/MapFeatures.cpp) | Rebuilds semantic map components, identifies destinations and implements painting/erasing of authored map features. |
| [src/Demo.cpp](src/Demo.cpp) | Constructs the built-in sample road masks, junction graph and curved demonstration lanes used by the application and tests. |
| [src/Parallel.cpp](src/Parallel.cpp) | Implements the reusable worker pool and parallel predicate batches, including exception handling that drains outstanding jobs before returning. |

### Road topology and route planning

| File | What it does |
| --- | --- |
| [src/NodeGraph.cpp](src/NodeGraph.cpp) | Implements road-node editing, connecting/splitting roads, U-turn openings, graph-to-lane conversion and `.nodes` save/load. |
| [src/LaneConnections.cpp](src/LaneConnections.cpp) | Parses and validates lane selections and explicit exit rules, resolves allowed target roads, preserves movement priorities and reports missing exit assignments. |
| [src/RoadBuilder.cpp](src/RoadBuilder.cpp) | Compiles the authored graph into directed lane geometry and junction transfers, applying lane widths, direction, sections, destinations and turn permissions. |
| [src/Lanes.cpp](src/Lanes.cpp) | Manages lane installation and snapshots, source/destination policies, lane spawning, turn braking and merge-speed decisions. |
| [src/Navigation.cpp](src/Navigation.cpp) | Builds the walkable-region navigation graph and shared goal fields used for map routing; validates routing settings. |
| [src/LocalRouting.cpp](src/LocalRouting.cpp) | Finds local avoidance detours and following-speed limits while preserving committed bends and distinguishing adjacent traffic from true longitudinal leaders. |
| [src/RouteRefresh.cpp](src/RouteRefresh.cpp) | Reissues moving routes at configured intervals, removes stale detours and preserves committed Native trips, momentum and fair access to the replanning budget. |

### Following, junction movement and recovery

| File | What it does |
| --- | --- |
| [src/CarFollowing.cpp](src/CarFollowing.cpp) | Computes braking distances, safe following/approach speeds and movement limits from a driving snapshot; records compressed gaps and emergency-braking statistics. |
| [src/HybridTraffic.cpp](src/HybridTraffic.cpp) | Implements Native guided-lane/free-junction transitions, committed crossing curves, junction admission, lane-change progression and rollback of stopped lane changes. The name also covers Native movement. |
| [src/TrafficFlow.cpp](src/TrafficFlow.cpp) | Implements sublane motion, compatible parallel departures and predictive crossing admission; also saves/loads traffic-light definitions and their associated settings. |
| [src/JunctionPriority.cpp](src/JunctionPriority.cpp) | Determines conflicting movement corridors and priority yields, including configured starvation relief and allowing obstructing vehicles to clear an admitted movement. |
| [src/TurnNegotiation.cpp](src/TurnNegotiation.cpp) | Coordinates curved-turn ownership, reservations, compatible turn streams, yielding and negotiated movement speeds. |
| [src/UrbanTraffic.cpp](src/UrbanTraffic.cpp) | Applies the urban/Vietnamese traffic settings and bend-speed behavior used by mixed traffic. |
| [src/TrafficRecovery.cpp](src/TrafficRecovery.cpp) | Diagnoses why vehicles stopped and plans cooperative recovery/yield movements while checking the actual geometry and signal state. |
| [src/GridlockEscapes.cpp](src/GridlockEscapes.cpp) | Applies optional gridlock escape stages, reservation release and configured overlap escape behavior, with separate escape counters. |
| [src/StuckVehicles.cpp](src/StuckVehicles.cpp) | Implements configurable removal of persistent blockers and stationary open-junction vehicles, protecting legitimate red-light queues and tracking removals separately from arrivals. |
| [src/TugPhysics.cpp](src/TugPhysics.cpp) | Implements the optional force/torque recovery model, including vehicle mass, rotational inertia, activation and collision-constrained tug movement. |

### Signals and traffic measurements

| File | What it does |
| --- | --- |
| [src/DirectionalSignals.cpp](src/DirectionalSignals.cpp) | Resolves which directions and movements a signal controls, stop-line crossings and directional signal geometry without depending on the physics step length. |
| [src/TrafficPermissions.cpp](src/TrafficPermissions.cpp) | Determines route-specific permission to pass a red/yellow light and validates vehicle-type spawn percentages. |
| [src/SignalApproach.cpp](src/SignalApproach.cpp) | Finds the first relevant stopping light along the committed route and plans its approach, braking target and subsequent departure. |
| [src/SignalQueue.cpp](src/SignalQueue.cpp) | Allocates and releases spread-out stop positions for free-mask traffic while preserving the committed lane/crossing paths of Native lane vehicles. |
| [src/SignalBatch.cpp](src/SignalBatch.cpp) | Plans multiple signal approaches together from a frozen simulation snapshot, preparing queue routes without advancing physical state or clocks. |
| [src/NormalSignalTr.cpp](src/NormalSignalTr.cpp) | Coordinates normal fixed-time signal groups, Tg countdowns, yellow and complete all-red Tr intervals, including multi-group rotation. |
| [src/JunctionGreenCompletion.cpp](src/JunctionGreenCompletion.cpp) | Identifies and completes vehicles in configured open junctions when a relevant signal changes to green; keeps this special completion mechanism separately countable. |
| [src/TrafficMonitoring.cpp](src/TrafficMonitoring.cpp) | Updates stopped-time clocks, rolling detector occupancy, detector identity histories and traffic-light queue status. |

## Desktop interface

These files implement different parts of the `SimulationView` declared in `include/traffic/SimulationView.hpp`.

| File | What it does |
| --- | --- |
| [src/SimulationView.cpp](src/SimulationView.cpp) | Implements the main desktop workspace: navigation, menus, simulation stepping, road/node/light editing, canvas rendering, vehicle inspection, engine selection and current result snapshots. |
| [src/LaneConnectionEditor.cpp](src/LaneConnectionEditor.cpp) | Implements lane-exit editing and road-signal popups, draft application, scenario validation and loading of lane demonstrations. |
| [src/TrainingView.cpp](src/TrainingView.cpp) | Implements dataset-recording controls, training snapshots and updates, randomized episode starts/resets, vehicle sampling and recording lifecycle. |
| [src/SignalLearningView.cpp](src/SignalLearningView.cpp) | Implements policy loading and selection, camera calibration, metadata restoration, worker polling and applying accepted model decisions through the signal controller. |
| [src/TestingView.cpp](src/TestingView.cpp) | Implements fixed-time, RL and paired trials in the testing UI, including demand generation, trial transitions and result export. |
| [src/ConfigurationView.cpp](src/ConfigurationView.cpp) | Serializes and validates desktop/scenario settings, packs maps/networks/signals and optional policy assets into `.traffic` files, and restores a validated configuration. |
| [src/UserManual.cpp](src/UserManual.cpp) | Provides the in-application manual and task-specific guidance for editing, simulation, recording, signal timing and policy workflows. |
| [src/PolicyRuntime.cpp](src/PolicyRuntime.cpp) | Starts and maintains the Python inference subprocess, sends versioned requests, reads asynchronous replies and handles cancellation, errors and shutdown. |

## Training, recording and evaluation in C++

| File | What it does |
| --- | --- |
| [src/TrainingData.cpp](src/TrainingData.cpp) | Implements camera/group observations and class-change ages, vehicle wait episodes, the hold/switch/late-green safety controller, random demand and reward/transition recording. |
| [src/TrainingDataset.cpp](src/TrainingDataset.cpp) | Validates dataset compatibility, manages immutable per-run recordings and publishes combined transitions/index updates atomically with bounded retries. |
| [src/TrainingEpisodes.cpp](src/TrainingEpisodes.cpp) | Validates randomized episode settings and generates repeatable episode vehicle caps and optional randomized seeds. |
| [src/SignalLearning.cpp](src/SignalLearning.cpp) | Measures density observations and implements the older signal-duration learning controller, synchronizing groups through guarded cycle boundaries. |
| [src/SimulationResults.cpp](src/SimulationResults.cpp) | Builds metric snapshots and serializes result CSV rows, including throughput, stopping statistics and separate completion/removal/backend counters. |
| [src/SimulationTesting.cpp](src/SimulationTesting.cpp) | Validates test limits, creates reproducible trial schedules and generates proportional demand streams independent of controller or insertion success. |
| [src/ConfigurationBundle.cpp](src/ConfigurationBundle.cpp) | Implements the size-bounded, versioned, checksummed configuration container, atomic save/load and safe temporary storage of embedded assets. |

The runner entry point is described above under `src/TrainingRunner.cpp`. Current signal control preserves the complete Tg → yellow → Tr sequence; learned actions do not directly bypass those phases.

## Legacy integration and prototype files

| File | What it does |
| --- | --- |
| [src/SumoBackend.cpp](src/SumoBackend.cpp) | Implements retained SUMO network export, process startup, road vehicles, signal synchronization, telemetry and transfer to/from Native open junctions. This is legacy integration. |
| [src/TraCI.cpp](src/TraCI.cpp) | Implements the legacy binary TraCI protocol, typed command serialization and socket communication with a SUMO process. |
| [include/src/Block.hpp](include/src/Block.hpp) | Early prototype definitions for block categories, dimensions and a basic `Block` structure; outside the current `traffic` API. |
| [include/src/Vehicle.hpp](include/src/Vehicle.hpp) | Early prototype vehicle types, size, speed and a sequence of direction flags; separate from current `traffic::Entity` vehicles. |
| [include/src/Table.hpp](include/src/Table.hpp) | Early combined table/block/vehicle model with road and direction enums; retained prototype code rather than the current simulator architecture. |
| [include/src/Sub_Block.hpp](include/src/Sub_Block.hpp) | Empty prototype placeholder; contains no implementation. |
| [include/src/main.hpp](include/src/main.hpp) | Empty prototype placeholder; contains no declarations. |
| [src/utils/Create_Table.cpp](src/utils/Create_Table.cpp) | Empty prototype placeholder; contains no executable code. |

## Python and PowerShell tools

### Native training and model deployment

| File | What it does |
| --- | --- |
| [scripts/native_training_20261210.py](scripts/native_training_20261210.py) | Implements the fresh schema-9 Native trainer: shared camera/group attention model, prioritized DDQN, timed multi-decision returns, demonstration/data import, greedy evaluation, full-state checkpoints and verified deployment exports. |
| [scripts/native_runner.py](scripts/native_runner.py) | Resolves the Native executable from the configured CMake build layout, honoring multi-config `Release` output and rejecting a stale root-level runner alias. |
| [scripts/traffic_rl_env.py](scripts/traffic_rl_env.py) | Provides a synchronous Python environment around the real Native runner, with reset/step, validated actions, scenario controls and recorded episode metadata for up to 64 groups. |
| [scripts/classification_notebook.py](scripts/classification_notebook.py) | Implements the older classification notebook's dataset loading, model, offline CQL, live Native DDQN, validation, diagnostics and policy/recovery checkpoints; its helpers are embedded into generated notebooks. |
| [scripts/train_traffic_policy.py](scripts/train_traffic_policy.py) | Provides the earlier CLI CQL/masked-DDQN trainer, seed-based splits, forced-transition handling and exports for compatible recorded camera data. |
| [scripts/camera_observations.py](scripts/camera_observations.py) | Defines camera-level features, layout validation, group summaries, legal action masks and observation noise for per-camera model contracts. |
| [scripts/traffic_observations.py](scripts/traffic_observations.py) | Defines the versioned group-summary classifier/controller masks and sensor noise shared by compatible training and export paths. |
| [scripts/rl_policy_worker.py](scripts/rl_policy_worker.py) | Runs the persistent inference process used by C++. Detects supported policy contracts, loads ONNX/TorchScript models, merges metadata, validates inputs and returns legal actions over the worker protocol. |
| [scripts/notebook_policy_contract.py](scripts/notebook_policy_contract.py) | Recognizes exported historical notebook architectures and inference contracts without executing training notebooks. |
| [scripts/export_notebook_weights.py](scripts/export_notebook_weights.py) | Exports supported 20/56-input historical notebook models with recorded camera/controller/reward metadata and numerical inference checks. |
| [scripts/evaluate_traffic_policy.py](scripts/evaluate_traffic_policy.py) | Compares an exported practical policy with a demand-aware fixed-green baseline using Native rollouts and traffic-outcome measurements. |

### Optional group-selection variants

| File | What it does |
| --- | --- |
| [scripts/group_selection_rules.py](scripts/group_selection_rules.py) | Defines optional no-repeat and oldest-first eligibility rules layered on the Native controller's existing safety masks. |
| [scripts/group_selection_models.py](scripts/group_selection_models.py) | Implements selection constraints as model masks/scores, wrappers around existing exports and trainable shared camera/group Q networks. |
| [scripts/group_selection_training.py](scripts/group_selection_training.py) | Implements independent Native training variants, configuration loading and a CLI for the optional service rules. |
| [scripts/group_selection_export.py](scripts/group_selection_export.py) | Wraps existing Native exports with service constraints and checks deployment behavior without retraining their learned scores. |
| [scripts/train_no_repeat.py](scripts/train_no_repeat.py) | Small CLI entry point for fresh training that serves another queued group after clearance when an alternative exists. |
| [scripts/train_oldest_first.py](scripts/train_oldest_first.py) | Small CLI entry point for training with no-repeat selection plus oldest-service-first fairness. |
| [scripts/train_many_groups.py](scripts/train_many_groups.py) | Small CLI entry point for shared camera/group training with linear pooling and fairness on larger group layouts. |
| [scripts/wrap_no_repeat_policy.py](scripts/wrap_no_repeat_policy.py) | Small CLI entry point that adds no-repeat eligibility to an existing policy export. |
| [scripts/wrap_oldest_first_policy.py](scripts/wrap_oldest_first_policy.py) | Small CLI entry point that adds no-repeat and oldest-service-first eligibility to an existing policy export. |

### Dataset preparation, notebook generation and plots

| File | What it does |
| --- | --- |
| [scripts/augment_traffic_dataset.py](scripts/augment_traffic_dataset.py) | Validates indexed recordings and writes consistently permuted group/camera episodes to a separate dataset, remapping observations, actions, masks and metadata. |
| [scripts/audit_traffic_dataset.py](scripts/audit_traffic_dataset.py) | Fingerprints classification datasets, reports proven duplicate files and optionally quarantines duplicates. |
| [scripts/create_native_notebook_20261210.py](scripts/create_native_notebook_20261210.py) | Generates the fresh local Native notebook and its documented configuration cells without editing the older notebook workflows. |
| [scripts/sync_classification_notebook.py](scripts/sync_classification_notebook.py) | Regenerates the earlier local classification notebook from its tested helper sources and configuration-cell generator. |
| [scripts/create_colab_notebook.py](scripts/create_colab_notebook.py) | Generates a self-contained offline Colab edition, including dependency/Drive/export cells, without adding a local simulator runtime. |
| [scripts/local_notebook_configuration.py](scripts/local_notebook_configuration.py) | Generates the older local notebook's readable configuration cells so each editable setting has one visible source. |
| [scripts/training_performance.py](scripts/training_performance.py) | Converts recorded training/validation traffic metrics into tables, CSV files and headless plots without running simulation or training. |
| [scripts/plot_training_performance.py](scripts/plot_training_performance.py) | CLI for rendering performance plots from an existing `training_report.json`. |
| [scripts/plot_data.py](scripts/plot_data.py) | Exploratory dataset analysis: aggregates per-session stopping/removal metrics, prints percentile and cutoff-retention summaries, and plots distributions. |

### Scenario diagnostics and retained legacy tools

| File | What it does |
| --- | --- |
| [scripts/prepare_wassup.py](scripts/prepare_wassup.py) | Encodes the authored road interpretation of the Wassup5 map and produces its network description using image-pixel coordinates. |
| [scripts/prepare-soak-reference.py](scripts/prepare-soak-reference.py) | Prepares a retained historical controller reference for paired local soak measurements; deliberately restores earlier behavior for comparison. |
| [scripts/replay-soak-snapshot.py](scripts/replay-soak-snapshot.py) | Reconstructs stopped poses and routes from a `MapSoak` diagnostic log for geometry/liveness investigation; it is not a full engine checkpoint restore. |
| [scripts/sumo_project.py](scripts/sumo_project.py) | Legacy tool that reads `.nodes` graphs, writes SUMO project XML and builds/runs a real SUMO project. |
| [scripts/install-sumo.ps1](scripts/install-sumo.ps1) | Legacy installer that places the optional SUMO Python runtime under `build/sumo-runtime` and checks that its executable starts. |

## Training notebooks

| File | What it does |
| --- | --- |
| [training script/train 12102026.ipynb](training%20script/train%2012102026.ipynb) | Current fresh local Native workflow: configures schema-9 collection/import, runs shared-camera/group DDQN training and measured validation, exports policies and resumes full learning-state checkpoints. Generated by `create_native_notebook_20261210.py`. |
| [training script/train 1232026.ipynb](training%20script/train%201232026.ipynb) | Earlier self-contained classification workflow with offline CQL, optional live Native DDQN, diagnostics, validation and verified export. Generated from the classification helpers. |
| [training script/train 1232026 colab.ipynb](training%20script/train%201232026%20colab.ipynb) | Offline-only Colab edition of the earlier classification workflow, with Drive/dependency setup and downloadable model bundles; it does not launch the simulator. |
| [training script/practical-training.ipynb](training%20script/practical-training.ipynb) | Practical schema-5 camera-classification workflow using the CLI training/evaluation helpers, optional Native fine-tuning and a fixed-green traffic comparison. |
| [training script/train.ipynb](training%20script/train.ipynb) | Retained original Colab training workflow using an older observation/model contract; useful for historical weights and compatibility context. |
| [training script/train_1232026_updated.ipynb](training%20script/train_1232026_updated.ipynb) | Retained updated variant of the earlier classification notebook, containing its configuration, offline/live training, diagnostics and export cells. |
| [training script/train_1232026_updated copy.ipynb](training%20script/train_1232026_updated%20copy.ipynb) | Retained copy of that updated classification workflow; a separate notebook artifact from the current fresh Native notebook. |

Notebook files contain executable code as well as prose. Changes to generated helpers must keep the relevant embedded notebook code synchronized.

## C++ regression tests and benchmarks

Each file is an executable test or diagnostic harness. CMake controls which are built by default; some archived experiments require `TRAFFIC_BUILD_LEGACY_TESTS`. Several tests retain optional SUMO modes, while the current development workflow uses Native modes.

### Core simulation, geometry and road authoring

| File | What it checks or measures |
| --- | --- |
| [tests/SimulationTests.cpp](tests/SimulationTests.cpp) | Core footprint geometry, motion and arcs, Gaussian sampling, minimum clearance, navigation, signals and queue spreading. |
| [tests/SimulationBenchmark.cpp](tests/SimulationBenchmark.cpp) | Configurable simulation throughput and wall-time benchmark with traffic/recovery measurements. |
| [tests/MaskTests.cpp](tests/MaskTests.cpp) | Road-mask containment and physical spacing under mixed traffic, including eventual drain after arrivals stop. |
| [tests/MaskQueryBenchmark.cpp](tests/MaskQueryBenchmark.cpp) | Benchmarks accelerated map-fit queries against a reference implementation and checks result agreement. |
| [tests/MapAuthoringTests.cpp](tests/MapAuthoringTests.cpp) | Semantic PNG loading/roundtrip, painted annotations, dividers, exit behavior and routing around authored mask features. |
| [tests/MapNetworkAudit.cpp](tests/MapNetworkAudit.cpp) | Audits supplied map/network geometry and reports problems for manual investigation. |
| [tests/MapSoak.cpp](tests/MapSoak.cpp) | Runs a configurable seeded map soak, records traffic/performance data and emits terminal vehicle/route diagnostics for stalled runs. |
| [tests/RoadNetworkTests.cpp](tests/RoadNetworkTests.cpp) | Two-way lane compilation, carriageway sides, explicit lane indexing, persistence and the supplied Wassup road geometry. |
| [tests/RoadSectionTests.cpp](tests/RoadSectionTests.cpp) | Section-specific lane-change/turn restrictions, reverse-direction stationing, U-turn openings and persistence. |
| [tests/LaneTests.cpp](tests/LaneTests.cpp) | Directed lane construction, turn smoothing, endpoint selection, shared-vertex branching and merging. |
| [tests/LaneConnectionTests.cpp](tests/LaneConnectionTests.cpp) | Lane-selection parsing, allowed/closed exits, direction-aware lane counts, saved rules and directional signals, with optional legacy modes. |
| [tests/VariableLaneTests.cpp](tests/VariableLaneTests.cpp) | Variable road widths, interpolation, safe lane transitions and preservation of widths/destination metadata. |
| [tests/SemanticLaneTests.cpp](tests/SemanticLaneTests.cpp) | Explicit semantic target directions, nonlocal permitted transfers and rejecting unreachable or unchosen destinations. |
| [tests/DestinationPolicyTests.cpp](tests/DestinationPolicyTests.cpp) | Source/destination exclusions, live policy edits, reachable trip choices and persistence without disturbing active trips. |
| [tests/DestinationRemovalTests.cpp](tests/DestinationRemovalTests.cpp) | Remove-all-arrivals destination behavior, routing termination, optional lane exits, completion statistics and saved configuration compatibility. |
| [tests/RouteGeometryTests.cpp](tests/RouteGeometryTests.cpp) | Junction route geometry and completion for larger vehicles, including trucks. |
| [tests/RouteRefreshTests.cpp](tests/RouteRefreshTests.cpp) | Route-refresh timing, stale-detour replacement and preserving pose, momentum, heading and committed endpoints. |
| [tests/TripPlanningTests.cpp](tests/TripPlanningTests.cpp) | Committed multi-stage trips through authored networks and correct eventual destinations. |
| [tests/ZeroRadiusJunctionTests.cpp](tests/ZeroRadiusJunctionTests.cpp) | Guided junction routing and safe completion when a node has no open-junction radius. |

### Traffic dynamics, recovery and throughput

| File | What it checks or measures |
| --- | --- |
| [tests/CarFollowingTests.cpp](tests/CarFollowingTests.cpp) | Safe braking/following, entity-order independence, compressed-gap/emergency counters and honest overlap accounting. |
| [tests/CarFollowingGeometryTests.cpp](tests/CarFollowingGeometryTests.cpp) | Leader detection around path corners and beyond short-body horizons, plus stable ordering of equal-speed traffic. |
| [tests/CarFollowingBenchmark.cpp](tests/CarFollowingBenchmark.cpp) | Measures car-following performance on road traffic scenarios. |
| [tests/FlowBenchmark.cpp](tests/FlowBenchmark.cpp) | Measures traffic-flow performance under configurable scenario conditions. |
| [tests/TrafficFlowTests.cpp](tests/TrafficFlowTests.cpp) | Sublane passing, signal/link persistence, route permissions and physical spacing in mixed traffic. |
| [tests/ContinuousFlowTests.cpp](tests/ContinuousFlowTests.cpp) | Sustained startup traffic remains mobile under signals and fully drains without vehicle deletion. |
| [tests/StartupFlowTests.cpp](tests/StartupFlowTests.cpp) | Default mixed Gaussian traffic sustains arrivals, uses a correct spawn clock and drains without deletion. |
| [tests/StartupRoutingTests.cpp](tests/StartupRoutingTests.cpp) | Startup avoidance follows accelerating leaders, avoids needless sideways detours and resolves stale signal waits. |
| [tests/NativeHybridTests.cpp](tests/NativeHybridTests.cpp) | Native lane/free-junction handoffs, blocked downstream exits, safe admission and restarting after a blockage clears. |
| [tests/NativeWassupTests.cpp](tests/NativeWassupTests.cpp) | Supplied Wassup5 Native network traffic stays inside the mask, respects spacing and drains without deletion. |
| [tests/JunctionConnectionTests.cpp](tests/JunctionConnectionTests.cpp) | Through, turn and merge connections at junctions, with safe trip completion under mixed movements. |
| [tests/JunctionHandoffTests.cpp](tests/JunctionHandoffTests.cpp) | Curved junction handoffs, release of blocking claims and forward-clearance recovery without spacing violations. |
| [tests/JunctionPriorityTests.cpp](tests/JunctionPriorityTests.cpp) | Authored movement priorities, nonconflicting crossings, default-off starvation relief and cleanup of priority grants. |
| [tests/JunctionCapacityTests.cpp](tests/JunctionCapacityTests.cpp) | Junction admission/capacity keeps disjoint crossings available and does not rely on deleting vehicles. |
| [tests/ParallelDepartureTests.cpp](tests/ParallelDepartureTests.cpp) | Compatible parallel departures preserve physical spacing, trip source identities and true destinations. |
| [tests/LaneChangeAbortTests.cpp](tests/LaneChangeAbortTests.cpp) | Safe passing opportunities remain available, while a stopped merge rolls back completely without rewinding telemetry or retrying indefinitely. |
| [tests/TurnAndLaneDecisionTests.cpp](tests/TurnAndLaneDecisionTests.cpp) | Turn/lane-change decisions in constrained traffic, with safe geometry and continued progress. |
| [tests/LaneEdgeRecoveryTests.cpp](tests/LaneEdgeRecoveryTests.cpp) | A stopped lane-edge departure finds executable movement and escapes without leaving the mask or deleting its vehicle. |
| [tests/LateralClearanceTests.cpp](tests/LateralClearanceTests.cpp) | Tight side-by-side traffic and tiny separating movements use correct physical-clearance tolerances. |
| [tests/ManeuverQueueTests.cpp](tests/ManeuverQueueTests.cpp) | Vehicles approach a reserved turn entry before waiting and never enter a contested curved maneuver without permission. |
| [tests/TurnNegotiationTests.cpp](tests/TurnNegotiationTests.cpp) | Turning vehicles creep and clear their reservations while conflicting traffic yields and later resumes. |
| [tests/TrafficRecoveryTests.cpp](tests/TrafficRecoveryTests.cpp) | Stop diagnosis and cooperative recovery preserve the physical gap, including separation from pre-existing short gaps. |
| [tests/CongestionRecoveryTests.cpp](tests/CongestionRecoveryTests.cpp) | Circular/angled blockage triggers a valid coordinated yield while actual red-light queues stay protected. |
| [tests/GridlockTests.cpp](tests/GridlockTests.cpp) | Mixed preset traffic drains without permanent physical gridlock after arrivals stop. |
| [tests/GridlockEscapeTests.cpp](tests/GridlockEscapeTests.cpp) | Optional reservation/overlap escape stages obey their settings, preserve normal behavior when disabled and report separate categories. |
| [tests/StuckVehicleTests.cpp](tests/StuckVehicleTests.cpp) | Blocker removal chooses the queue front, honors cooldown/default-off behavior and protects legitimate signal waits. |
| [tests/TugPhysicsTests.cpp](tests/TugPhysicsTests.cpp) | Force recovery respects mass, inertia, road boundaries and minimum physical spacing. |
| [tests/UrbanTrafficTests.cpp](tests/UrbanTrafficTests.cpp) | Urban preset proportions and bend braking preserve rolling motion, spacing and destination completion. |
| [tests/SpawnMixTests.cpp](tests/SpawnMixTests.cpp) | Vehicle percentages match the requested mix, reject invalid edits atomically and leave existing vehicles intact. |

### Signals, recording, results and UI integration

| File | What it checks or measures |
| --- | --- |
| [tests/SignalComplianceTests.cpp](tests/SignalComplianceTests.cpp) | Stop-line contact, red/yellow compliance and supplied multi-lane/junction route fixtures, including large-vehicle exit merges. |
| [tests/PermissiveLightsTests.cpp](tests/PermissiveLightsTests.cpp) | Only routes crossing their own allowed exit may pass a red/yellow signal; permission cannot bypass unrelated lights or physical spacing. |
| [tests/SignalApproachTests.cpp](tests/SignalApproachTests.cpp) | Stop selection follows route order, nearer red targets replace stale ones and approach/green transitions preserve the trip endpoint. |
| [tests/SignalBatchTests.cpp](tests/SignalBatchTests.cpp) | Frozen-clock batch planning changes queue routes without moving vehicles or clocks and preserves concurrent approach spacing. |
| [tests/LaneSignalTimerTests.cpp](tests/LaneSignalTimerTests.cpp) | Per-approach timers cover incoming lanes only, preserve opposite signals and release the intended traffic. |
| [tests/NormalSignalTrTests.cpp](tests/NormalSignalTrTests.cpp) | Normal grouped rotation preserves Tg, yellow, full Tr and one green group, including saved offsets and additional groups. |
| [tests/SignalLearningTests.cpp](tests/SignalLearningTests.cpp) | Density measurements, group weighting, initial clearance, synchronized timing changes and restoring manual timing after policy stop. |
| [tests/TgTrainingTests.cpp](tests/TgTrainingTests.cpp) | Tg countdowns, yellow, full Tr, hard action locks, forced switching and camera settings in training control. |
| [tests/MaxRedTrainingTests.cpp](tests/MaxRedTrainingTests.cpp) | Enabled/disabled maximum-red behavior retains minimum green and the complete switch clearance sequence. |
| [tests/GroupOrderTests.cpp](tests/GroupOrderTests.cpp) | Free/fixed group-order masks, cyclic service, rejected illegal requests and single-green safety. |
| [tests/MultiGroupTrainingTests.cpp](tests/MultiGroupTrainingTests.cpp) | Larger group counts retain valid observations/actions and maximum-red service without starvation or skipped minimum green. |
| [tests/CameraObservationTests.cpp](tests/CameraObservationTests.cpp) | Per-camera classifications and camera/group bindings survive observation construction and recording. |
| [tests/CameraTimingTests.cpp](tests/CameraTimingTests.cpp) | Camera class-change ages, including None, stay independent; wait/reward history and queue-change events retain correct timing. |
| [tests/ClassificationDataTests.cpp](tests/ClassificationDataTests.cpp) | Classification inputs and queue-aware masks select only eligible queued red groups and retain controller safety locks. |
| [tests/WaitFairnessTests.cpp](tests/WaitFairnessTests.cpp) | Waiting reward integrity and green-history clocks under the fairness observation/reward contract. |
| [tests/LateSelectionTests.cpp](tests/LateSelectionTests.cpp) | The next green uses queues measured after clearance while fixed order, maximum-red service, minimum green and waiting rewards remain correct. |
| [tests/TrainingDataTests.cpp](tests/TrainingDataTests.cpp) | Queue filtering, accumulated wait episodes across stop/move bursts, crossing finalization and recording/reward/controller behavior. |
| [tests/TrainingDatasetTests.cpp](tests/TrainingDatasetTests.cpp) | Dataset-session append, compatible metadata, finalized publication and avoiding duplicate or damaged combined data. |
| [tests/TrainingEpisodeTests.cpp](tests/TrainingEpisodeTests.cpp) | Reproducible randomized vehicle caps/seeds and validation of episode settings. |
| [tests/TrainingSpeedTests.cpp](tests/TrainingSpeedTests.cpp) | Vehicle speed distributions, episode speed scaling and validation of recorded motion settings. |
| [tests/TrafficMonitoringTests.cpp](tests/TrafficMonitoringTests.cpp) | Detector-body intersection, time-weighted occupancy windows, stable detector identities and persisted ownership/settings. |
| [tests/TelemetryTests.cpp](tests/TelemetryTests.cpp) | Active/completed stopped-time statistics and the parallel collision-worker execution path. |
| [tests/ManualVehicleDeletionTests.cpp](tests/ManualVehicleDeletionTests.cpp) | Manual deletion releases state, retains stopped-time telemetry and stays distinct from destination arrival, with optional legacy modes. |
| [tests/JunctionGreenCompletionTests.cpp](tests/JunctionGreenCompletionTests.cpp) | Configured green-triggered junction completion uses the correct topology/phase transition and separate counters; default-off behavior preserves traffic. |
| [tests/StepBatchTests.cpp](tests/StepBatchTests.cpp) | Requested simulation durations, small physics quanta, manual-step parity, partial progress and cancellation without counter underflow. |
| [tests/ConfigurationBundleTests.cpp](tests/ConfigurationBundleTests.cpp) | Binary/Unicode configuration assets, validation, roundtrips and atomic replacement that preserves an existing file after failed saves. |
| [tests/SimulationResultsTests.cpp](tests/SimulationResultsTests.cpp) | Result metric fields, CSV schema/escaping, append behavior and separate removal/completion/backend counters. |
| [tests/SimulationTestingTests.cpp](tests/SimulationTestingTests.cpp) | Test stop rules, paired seeds, proportional demand and arrival streams independent of polling or controller behavior. |
| [tests/PolicyRuntimeTests.cpp](tests/PolicyRuntimeTests.cpp) | Real C++/Python policy loading, contract detection, observation/action transport and cancellation. |
| [tests/PracticalPolicyRuntimeTests.cpp](tests/PracticalPolicyRuntimeTests.cpp) | Practical classifier-policy inference through the C++ worker client and its observation/action contract. |
| [tests/SumoUiSmoke.cpp](tests/SumoUiSmoke.cpp) | Desktop rendering and workflow integration harness with Native modes for startup, recording, policy/notebook control, configuration, testing and other UI behaviors. Also retains legacy SUMO modes. |
| [tests/SumoIntegrationTests.cpp](tests/SumoIntegrationTests.cpp) | Legacy SUMO road/free-junction handoffs, signal permissions, process/backend behavior and manual-step error handling. |

## Python regression tests and fixtures

### Training, data and notebook tests

| File | What it checks |
| --- | --- |
| [tests/NativeTraining20261210Tests.py](tests/NativeTraining20261210Tests.py) | Fresh Native trainer contracts, atomic rejected imports, legal actions, runner resolution, recorded reward scales, timed returns, replay coverage, symmetry, notebook synchronization, exports and full-state recovery. |
| [tests/AdaptiveRewardTests.py](tests/AdaptiveRewardTests.py) | Waiting-focused reward scales roundtrip correctly and incompatible reward profiles cannot enter live replay. |
| [tests/CameraObservationTests.py](tests/CameraObservationTests.py) | Per-camera layouts and masks work across recording, both compatible trainers, exports, notebooks and actual Native/UI deployment. |
| [tests/CameraTimingTests.py](tests/CameraTimingTests.py) | Timed camera ages reach model inputs, recordings, exports, notebook training and Native/UI control. |
| [tests/ClassificationNotebookTests.py](tests/ClassificationNotebookTests.py) | Executes the actual classification notebook with bounded data, checking validation, whole-seed splits, elapsed discounts, locks and standalone exports. |
| [tests/ColabNotebookTests.py](tests/ColabNotebookTests.py) | Executes the offline Colab workflow with Drive/download calls stubbed and checks that generation excludes local runtime dependencies. |
| [tests/DatasetAugmentationTests.py](tests/DatasetAugmentationTests.py) | Permutations remap every indexed field consistently, preserve seed/contracts and timed costs, respect fixed order and never publish partial output on failure. |
| [tests/DatasetPreparationTests.py](tests/DatasetPreparationTests.py) | Empty/invalid target masks, forced-transition filtering, raw-session preservation and camera calibration in training exports. |
| [tests/GroupOrderTests.py](tests/GroupOrderTests.py) | Recorded free/fixed order agrees across masks, training, exports and Native inference; mixed or invalid order metadata is rejected. |
| [tests/GroupSelectionTests.py](tests/GroupSelectionTests.py) | Optional no-repeat/oldest-first constraints, permutation behavior, exploration/replay masks, export parity, Native rollouts and scaling to 64 groups. |
| [tests/HoldBiasTests.py](tests/HoldBiasTests.py) | Legal exploration and replay sampling retain voluntary switch coverage without changing real rewards; diagnostics distinguish required and voluntary holds. |
| [tests/JunctionCleanupTests.py](tests/JunctionCleanupTests.py) | Stationary-junction cleanup settings are validated and preserved through runner reset, recordings, training/export and UI restoration. |
| [tests/LateDecisionTests.py](tests/LateDecisionTests.py) | Post-clearance selection masks and dense elapsed-time reward accounting survive packaging, recording, model upgrades, notebooks and deployment. |
| [tests/LiveCheckpointTests.py](tests/LiveCheckpointTests.py) | Recovery exports use the live contract/current weights, and failure recovery does not modify the model or retry a possibly executed action. |
| [tests/LiveRandomizationTests.py](tests/LiveRandomizationTests.py) | Native-only environment selection, repeatable demand sampling, reset validation, actual randomized metadata and live CLI options. |
| [tests/LiveValidationTests.py](tests/LiveValidationTests.py) | Reserved validation seeds, repeatable greedy Native rollouts, map scale, measured checkpoint selection, single-source settings and complete reward-profile compatibility. |
| [tests/NotebookDiagnosticsTests.py](tests/NotebookDiagnosticsTests.py) | Offline-only notebook diagnostics do not require live history, disabled live cells clear stale history and Colab stays offline-only. |
| [tests/OptionalConnectionsTests.py](tests/OptionalConnectionsTests.py) | Missing manual lane exits warn on every Native reset while valid inferred routes remain runnable. |
| [tests/OptionalMaxRedTests.py](tests/OptionalMaxRedTests.py) | A disabled maximum-red deadline survives recording, both compatible trainers, exports and actual UI policy control. |
| [tests/PracticalTrainingTests.py](tests/PracticalTrainingTests.py) | Classifier masks/noise, duplicate quarantine, elapsed discounts, truncation bootstrap, multi-group exports and bounded live Native training. |
| [tests/SpeedSamplingTests.py](tests/SpeedSamplingTests.py) | Speed distributions/scaling, invalid settings, actual Native sampled speeds, recorded profiles and CLI speed controls. |
| [tests/TrainingEnvTests.py](tests/TrainingEnvTests.py) | Native environment reset/step recording, multiple group counts, episode boundaries, process-restart append and reproducible transitions. |
| [tests/TrainingEpisodeDataTests.py](tests/TrainingEpisodeDataTests.py) | UI-randomized episodes preserve replay settings and episode boundaries consumable by the compatible trainers. |
| [tests/TrainingPerformanceTests.py](tests/TrainingPerformanceTests.py) | Performance reports/plots use actual traffic outcomes, handle partial historical data and select CQL checkpoints using measured Native rollouts. |
| [tests/WaitFairnessTests.py](tests/WaitFairnessTests.py) | Fairness-era rewards and green-history clocks are preserved across recordings, models, exports, notebooks and the CLI trainer. |

### Inference tests and executable fixtures

| File | What it checks or supplies |
| --- | --- |
| [tests/NotebookPolicyTests.py](tests/NotebookPolicyTests.py) | Historical notebook TorchScript/ONNX exports load through the C++ worker/UI with valid normalization, camera and timer metadata. |
| [tests/PolicyWorkerTests.py](tests/PolicyWorkerTests.py) | Supported model families, automatic detection, masks, action decoding, metadata conflicts, malformed inputs, embedded metadata and real worker/C++/UI integration. |
| [tests/PolicyLatencyTests.py](tests/PolicyLatencyTests.py) | Real policy decisions and simulated traffic remain equivalent with fast versus deliberately delayed persistent inference. |
| [tests/fixtures/policy-delay-worker.py](tests/fixtures/policy-delay-worker.py) | Runs the real policy worker with a configurable inference delay and process/action logging for latency tests. |
| [tests/fixtures/train-dueling/network.py](tests/fixtures/train-dueling/network.py) | Reference unmasked 28-input/three-action historical notebook network used to test architecture recognition and inference. |
| [tests/fixtures/train-dueling/masked_network.py](tests/fixtures/train-dueling/masked_network.py) | Reference masked 28-input/three-action historical notebook network, including controller interlocks. |
| [tests/fixtures/train-dueling/grouped_network.py](tests/fixtures/train-dueling/grouped_network.py) | Reference 56-input/five-action grouped historical notebook network with normalization and dueling heads. |
| [tests/fixtures/train-dueling/classification_network.py](tests/fixtures/train-dueling/classification_network.py) | Reference four-group, 20-input classification network with five actions and embedded safety masking. |

## Report-generation utilities

These are retained document-production helpers under `output/traffic_system_report/work/`. They generate or revise report artifacts and are separate from the simulator, training and normal build. Their local paths/dependencies reflect the report-production environment.

| File | What it does |
| --- | --- |
| [output/traffic_system_report/work/build_report.py](output/traffic_system_report/work/build_report.py) | Draws architecture/UML figures, parses report content, creates styled Word/PDF reports with contents and tables, and renders pages for review. |
| [output/traffic_system_report/work/use_kma_cover.py](output/traffic_system_report/work/use_kma_cover.py) | Reuses the reference KMA cover in the original report, updates Word/PDF artifacts and records cover/layout checks. |
| [output/traffic_system_report/work/expanded/build_expanded.py](output/traffic_system_report/work/expanded/build_expanded.py) | Builds the expanded report, its diagrams, structured tables and navigation; exports PDF, renders pages and records the source manifest. |
| [output/traffic_system_report/work/expanded/cache_references.py](output/traffic_system_report/work/expanded/cache_references.py) | Resolves native PDF destinations and caches the corresponding Word page-reference fields for the expanded report. |
| [output/traffic_system_report/work/expanded/compare_layout.py](output/traffic_system_report/work/expanded/compare_layout.py) | Compares repaired report pagination with previously reviewed page images while excluding page-number footer changes. |
| [output/traffic_system_report/work/expanded/finalize_expanded.py](output/traffic_system_report/work/expanded/finalize_expanded.py) | Re-exports cached Word fields, rerenders changed pages and prepares page-pair images and quality records for review. |
| [output/traffic_system_report/work/expanded/uml_sequence.py](output/traffic_system_report/work/expanded/uml_sequence.py) | Draws monochrome UML sequence diagrams using the report's existing messages and return-message styling. |
| [output/traffic_system_report/work/expanded/restyle_sequence_artifacts.py](output/traffic_system_report/work/expanded/restyle_sequence_artifacts.py) | Replaces four sequence-diagram images in staged Word/PDF artifacts and checks preservation of report text and cover. |
| [output/traffic_system_report/work/expanded/publish_sequence_style.py](output/traffic_system_report/work/expanded/publish_sequence_style.py) | Copies a staged sequence-style revision into the report output, verifies hashes and updates preview/provenance files. |
| [output/traffic_system_report/work/expanded/update_student_names.py](output/traffic_system_report/work/expanded/update_student_names.py) | Stages a focused student-list change while preserving the approved cover/body and records visual/text checks. |
| [output/traffic_system_report/work/expanded/publish_student_names.py](output/traffic_system_report/work/expanded/publish_student_names.py) | Publishes the staged student-name revision, verifies report structure and updates the associated report records. |
| [output/traffic_system_report/work/expanded/verify_expanded.py](output/traffic_system_report/work/expanded/verify_expanded.py) | Checks expanded-report links, bookmarks, cached references, page bounds, text coverage and preservation of the approved cover. |

## Bundled ImGui code

`libs/imgui/` is a third-party Git submodule. The application currently builds its four core implementation files (`imgui.cpp`, `imgui_draw.cpp`, `imgui_tables.cpp`, `imgui_widgets.cpp`) and the Win32/OpenGL3 backends. Other backends, examples and tools are supplied upstream; their presence does not mean Traffic Lab builds or targets those platforms.

### ImGui core and support headers

| File | What it does |
| --- | --- |
| [libs/imgui/imconfig.h](libs/imgui/imconfig.h) | Compile-time configuration switches and application customization hooks. |
| [libs/imgui/imgui.cpp](libs/imgui/imgui.cpp) | Core context, frame lifecycle, windows, input, layout, navigation and settings. |
| [libs/imgui/imgui.h](libs/imgui/imgui.h) | Public widget APIs, input/output state and shared drawing/font types. |
| [libs/imgui/imgui_demo.cpp](libs/imgui/imgui_demo.cpp) | Upstream interactive widget demonstrations and example windows; outside the current Traffic Lab ImGui target. |
| [libs/imgui/imgui_draw.cpp](libs/imgui/imgui_draw.cpp) | Draw lists, shape tessellation, font atlas construction and text rendering data. |
| [libs/imgui/imgui_internal.h](libs/imgui/imgui_internal.h) | Internal implementation types and shared widget/layout helper APIs. |
| [libs/imgui/imgui_tables.cpp](libs/imgui/imgui_tables.cpp) | Table/column layout, resizing, sorting, clipping and saved table settings. |
| [libs/imgui/imgui_widgets.cpp](libs/imgui/imgui_widgets.cpp) | Interactive buttons, inputs, trees, menus, tabs, sliders and text-editing widgets. |
| [libs/imgui/imstb_rectpack.h](libs/imgui/imstb_rectpack.h) | Bundled rectangle-packing implementation used for font atlas content. |
| [libs/imgui/imstb_textedit.h](libs/imgui/imstb_textedit.h) | Bundled text-editing state and operations for text-input widgets. |
| [libs/imgui/imstb_truetype.h](libs/imgui/imstb_truetype.h) | Bundled TrueType font parsing and rasterization implementation. |

### Platform/renderer backends and shaders

| File | What it does |
| --- | --- |
| [libs/imgui/backends/imgui_impl_allegro5.cpp](libs/imgui/backends/imgui_impl_allegro5.cpp) | Implements the renderer + Platform Backend for Allegro 5. |
| [libs/imgui/backends/imgui_impl_allegro5.h](libs/imgui/backends/imgui_impl_allegro5.h) | Declares the renderer + Platform Backend for Allegro 5. |
| [libs/imgui/backends/imgui_impl_android.cpp](libs/imgui/backends/imgui_impl_android.cpp) | Implements the platform Binding for Android native app. |
| [libs/imgui/backends/imgui_impl_android.h](libs/imgui/backends/imgui_impl_android.h) | Declares the platform Binding for Android native app. |
| [libs/imgui/backends/imgui_impl_dx10.cpp](libs/imgui/backends/imgui_impl_dx10.cpp) | Implements the renderer Backend for DirectX10. |
| [libs/imgui/backends/imgui_impl_dx10.h](libs/imgui/backends/imgui_impl_dx10.h) | Declares the renderer Backend for DirectX10. |
| [libs/imgui/backends/imgui_impl_dx11.cpp](libs/imgui/backends/imgui_impl_dx11.cpp) | Implements the renderer Backend for DirectX11. |
| [libs/imgui/backends/imgui_impl_dx11.h](libs/imgui/backends/imgui_impl_dx11.h) | Declares the renderer Backend for DirectX11. |
| [libs/imgui/backends/imgui_impl_dx12.cpp](libs/imgui/backends/imgui_impl_dx12.cpp) | Implements the renderer Backend for DirectX12. |
| [libs/imgui/backends/imgui_impl_dx12.h](libs/imgui/backends/imgui_impl_dx12.h) | Declares the renderer Backend for DirectX12. |
| [libs/imgui/backends/imgui_impl_dx9.cpp](libs/imgui/backends/imgui_impl_dx9.cpp) | Implements the renderer Backend for DirectX9. |
| [libs/imgui/backends/imgui_impl_dx9.h](libs/imgui/backends/imgui_impl_dx9.h) | Declares the renderer Backend for DirectX9. |
| [libs/imgui/backends/imgui_impl_glfw.cpp](libs/imgui/backends/imgui_impl_glfw.cpp) | Implements the platform Backend for GLFW. |
| [libs/imgui/backends/imgui_impl_glfw.h](libs/imgui/backends/imgui_impl_glfw.h) | Declares the platform Backend for GLFW. |
| [libs/imgui/backends/imgui_impl_glut.cpp](libs/imgui/backends/imgui_impl_glut.cpp) | Implements the platform Backend for GLUT/FreeGLUT. |
| [libs/imgui/backends/imgui_impl_glut.h](libs/imgui/backends/imgui_impl_glut.h) | Declares the platform Backend for GLUT/FreeGLUT. |
| [libs/imgui/backends/imgui_impl_metal.h](libs/imgui/backends/imgui_impl_metal.h) | Declares the renderer Backend for Metal. |
| [libs/imgui/backends/imgui_impl_metal.mm](libs/imgui/backends/imgui_impl_metal.mm) | Implements the renderer Backend for Metal. |
| [libs/imgui/backends/imgui_impl_metal4.h](libs/imgui/backends/imgui_impl_metal4.h) | Declares the renderer Backend for Metal 4. |
| [libs/imgui/backends/imgui_impl_metal4.mm](libs/imgui/backends/imgui_impl_metal4.mm) | Implements the renderer Backend for Metal 4. |
| [libs/imgui/backends/imgui_impl_null.cpp](libs/imgui/backends/imgui_impl_null.cpp) | Implements the null Platform+Renderer Backends. |
| [libs/imgui/backends/imgui_impl_null.h](libs/imgui/backends/imgui_impl_null.h) | Declares the null Platform+Renderer Backends. |
| [libs/imgui/backends/imgui_impl_opengl2.cpp](libs/imgui/backends/imgui_impl_opengl2.cpp) | Implements the renderer Backend for OpenGL2 (legacy OpenGL, fixed pipeline). |
| [libs/imgui/backends/imgui_impl_opengl2.h](libs/imgui/backends/imgui_impl_opengl2.h) | Declares the renderer Backend for OpenGL2 (legacy OpenGL, fixed pipeline). |
| [libs/imgui/backends/imgui_impl_opengl3.cpp](libs/imgui/backends/imgui_impl_opengl3.cpp) | Implements the renderer Backend for modern OpenGL with shaders / programmatic pipeline. |
| [libs/imgui/backends/imgui_impl_opengl3.h](libs/imgui/backends/imgui_impl_opengl3.h) | Declares the renderer Backend for modern OpenGL with shaders / programmatic pipeline. |
| [libs/imgui/backends/imgui_impl_opengl3_loader.h](libs/imgui/backends/imgui_impl_opengl3_loader.h) | Embedded OpenGL function declarations and loader for the OpenGL3 renderer backend. |
| [libs/imgui/backends/imgui_impl_osx.h](libs/imgui/backends/imgui_impl_osx.h) | Declares the platform Backend for OSX / Cocoa. |
| [libs/imgui/backends/imgui_impl_osx.mm](libs/imgui/backends/imgui_impl_osx.mm) | Implements the platform Backend for OSX / Cocoa. |
| [libs/imgui/backends/imgui_impl_qnx.cpp](libs/imgui/backends/imgui_impl_qnx.cpp) | Implements the platform Backend for QNX Screen. |
| [libs/imgui/backends/imgui_impl_qnx.h](libs/imgui/backends/imgui_impl_qnx.h) | Declares the platform Backend for QNX Screen. |
| [libs/imgui/backends/imgui_impl_sdl2.cpp](libs/imgui/backends/imgui_impl_sdl2.cpp) | Implements the platform Backend for SDL2. |
| [libs/imgui/backends/imgui_impl_sdl2.h](libs/imgui/backends/imgui_impl_sdl2.h) | Declares the platform Backend for SDL2. |
| [libs/imgui/backends/imgui_impl_sdl3.cpp](libs/imgui/backends/imgui_impl_sdl3.cpp) | Implements the platform Backend for SDL3. |
| [libs/imgui/backends/imgui_impl_sdl3.h](libs/imgui/backends/imgui_impl_sdl3.h) | Declares the platform Backend for SDL3. |
| [libs/imgui/backends/imgui_impl_sdlgpu3.cpp](libs/imgui/backends/imgui_impl_sdlgpu3.cpp) | Implements the renderer Backend for SDL_GPU. |
| [libs/imgui/backends/imgui_impl_sdlgpu3.h](libs/imgui/backends/imgui_impl_sdlgpu3.h) | Declares the renderer Backend for SDL_GPU. |
| [libs/imgui/backends/imgui_impl_sdlgpu3_shaders.h](libs/imgui/backends/imgui_impl_sdlgpu3_shaders.h) | Embedded compiled shader data consumed by the SDL3 GPU renderer backend. |
| [libs/imgui/backends/imgui_impl_sdlrenderer2.cpp](libs/imgui/backends/imgui_impl_sdlrenderer2.cpp) | Implements the renderer Backend for SDL_Renderer for SDL2. |
| [libs/imgui/backends/imgui_impl_sdlrenderer2.h](libs/imgui/backends/imgui_impl_sdlrenderer2.h) | Declares the renderer Backend for SDL_Renderer for SDL2. |
| [libs/imgui/backends/imgui_impl_sdlrenderer3.cpp](libs/imgui/backends/imgui_impl_sdlrenderer3.cpp) | Implements the renderer Backend for SDL_Renderer for SDL3. |
| [libs/imgui/backends/imgui_impl_sdlrenderer3.h](libs/imgui/backends/imgui_impl_sdlrenderer3.h) | Declares the renderer Backend for SDL_Renderer for SDL3. |
| [libs/imgui/backends/imgui_impl_vulkan.cpp](libs/imgui/backends/imgui_impl_vulkan.cpp) | Implements the renderer Backend for Vulkan. |
| [libs/imgui/backends/imgui_impl_vulkan.h](libs/imgui/backends/imgui_impl_vulkan.h) | Declares the renderer Backend for Vulkan. |
| [libs/imgui/backends/imgui_impl_wgpu.cpp](libs/imgui/backends/imgui_impl_wgpu.cpp) | Implements the renderer for WebGPU. |
| [libs/imgui/backends/imgui_impl_wgpu.h](libs/imgui/backends/imgui_impl_wgpu.h) | Declares the renderer for WebGPU. |
| [libs/imgui/backends/imgui_impl_win32.cpp](libs/imgui/backends/imgui_impl_win32.cpp) | Implements the platform Backend for Windows (standard windows API for 32-bits AND 64-bits applications). |
| [libs/imgui/backends/imgui_impl_win32.h](libs/imgui/backends/imgui_impl_win32.h) | Declares the platform Backend for Windows (standard windows API for 32-bits AND 64-bits applications). |
| [libs/imgui/backends/sdlgpu3/shader.frag](libs/imgui/backends/sdlgpu3/shader.frag) | SDL3 GPU fragment shader: samples the font/image texture and applies vertex color. |
| [libs/imgui/backends/sdlgpu3/shader.vert](libs/imgui/backends/sdlgpu3/shader.vert) | SDL3 GPU vertex shader: transforms positions and forwards UV/color data. |
| [libs/imgui/backends/vulkan/generate_spv.sh](libs/imgui/backends/vulkan/generate_spv.sh) | Compiles Vulkan GLSL shaders into SPIR-V word arrays for embedding in the backend. |
| [libs/imgui/backends/vulkan/glsl_shader.frag](libs/imgui/backends/vulkan/glsl_shader.frag) | Vulkan fragment shader: samples the font/image texture and applies vertex color. |
| [libs/imgui/backends/vulkan/glsl_shader.vert](libs/imgui/backends/vulkan/glsl_shader.vert) | Vulkan vertex shader: transforms positions and forwards UV/color data. |

### Upstream examples and their build scripts

| File | What it does |
| --- | --- |
| [libs/imgui/examples/example_allegro5/imconfig_allegro5.h](libs/imgui/examples/example_allegro5/imconfig_allegro5.h) | Compile-time configuration specific to the Allegro 5 example. |
| [libs/imgui/examples/example_allegro5/main.cpp](libs/imgui/examples/example_allegro5/main.cpp) | Standalone upstream ImGui sample using Allegro 5; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_android_opengl3/android/app/build.gradle](libs/imgui/examples/example_android_opengl3/android/app/build.gradle) | Configures the Android app, SDK settings and native CMake build. |
| [libs/imgui/examples/example_android_opengl3/android/app/src/main/java/MainActivity.kt](libs/imgui/examples/example_android_opengl3/android/app/src/main/java/MainActivity.kt) | Android NativeActivity bridge for the OpenGL ES sample, including keyboard and Unicode input. |
| [libs/imgui/examples/example_android_opengl3/android/build.gradle](libs/imgui/examples/example_android_opengl3/android/build.gradle) | Declares Android root Gradle plugins. |
| [libs/imgui/examples/example_android_opengl3/android/settings.gradle](libs/imgui/examples/example_android_opengl3/android/settings.gradle) | Configures Android plugin/dependency repositories and included Gradle modules. |
| [libs/imgui/examples/example_android_opengl3/CMakeLists.txt](libs/imgui/examples/example_android_opengl3/CMakeLists.txt) | CMake build configuration for the standalone Android + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_android_opengl3/main.cpp](libs/imgui/examples/example_android_opengl3/main.cpp) | Standalone upstream ImGui sample using Android + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_apple_metal/main.mm](libs/imgui/examples/example_apple_metal/main.mm) | Standalone upstream ImGui sample using macOS + Metal; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_apple_metal/Makefile](libs/imgui/examples/example_apple_metal/Makefile) | Make build rules for the standalone macOS + Metal example. |
| [libs/imgui/examples/example_apple_metal4/main.mm](libs/imgui/examples/example_apple_metal4/main.mm) | Standalone upstream ImGui sample using macOS + Metal 4; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_apple_metal4/Makefile](libs/imgui/examples/example_apple_metal4/Makefile) | Make build rules for the standalone macOS + Metal 4 example. |
| [libs/imgui/examples/example_apple_opengl2/main.mm](libs/imgui/examples/example_apple_opengl2/main.mm) | Standalone upstream ImGui sample using macOS + OpenGL 2; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_apple_opengl2/Makefile](libs/imgui/examples/example_apple_opengl2/Makefile) | Make build rules for the standalone macOS + OpenGL 2 example. |
| [libs/imgui/examples/example_apple_opengl3/main.mm](libs/imgui/examples/example_apple_opengl3/main.mm) | Standalone upstream ImGui sample using macOS + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_apple_opengl3/Makefile](libs/imgui/examples/example_apple_opengl3/Makefile) | Make build rules for the standalone macOS + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_glfw_metal/main.mm](libs/imgui/examples/example_glfw_metal/main.mm) | Standalone upstream ImGui sample using GLFW + Metal; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glfw_metal/Makefile](libs/imgui/examples/example_glfw_metal/Makefile) | Make build rules for the standalone GLFW + Metal example. |
| [libs/imgui/examples/example_glfw_opengl2/build_win.bat](libs/imgui/examples/example_glfw_opengl2/build_win.bat) | Windows batch build using Microsoft Visual C++ for the GLFW + OpenGL 2 example. |
| [libs/imgui/examples/example_glfw_opengl2/main.cpp](libs/imgui/examples/example_glfw_opengl2/main.cpp) | Standalone upstream ImGui sample using GLFW + OpenGL 2; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glfw_opengl2/Makefile](libs/imgui/examples/example_glfw_opengl2/Makefile) | Make build rules for the standalone GLFW + OpenGL 2 example. |
| [libs/imgui/examples/example_glfw_opengl3/build_win.bat](libs/imgui/examples/example_glfw_opengl3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the GLFW + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_glfw_opengl3/main.cpp](libs/imgui/examples/example_glfw_opengl3/main.cpp) | Standalone upstream ImGui sample using GLFW + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glfw_opengl3/Makefile](libs/imgui/examples/example_glfw_opengl3/Makefile) | Make build rules for the standalone GLFW + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_glfw_opengl3/Makefile.emscripten](libs/imgui/examples/example_glfw_opengl3/Makefile.emscripten) | Emscripten build rules for the GLFW + OpenGL 3/OpenGL ES example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_glfw_vulkan/build_win.bat](libs/imgui/examples/example_glfw_vulkan/build_win.bat) | Windows batch build using Microsoft Visual C++ for the GLFW + Vulkan example. |
| [libs/imgui/examples/example_glfw_vulkan/CMakeLists.txt](libs/imgui/examples/example_glfw_vulkan/CMakeLists.txt) | CMake build configuration for the standalone GLFW + Vulkan example. |
| [libs/imgui/examples/example_glfw_vulkan/main.cpp](libs/imgui/examples/example_glfw_vulkan/main.cpp) | Standalone upstream ImGui sample using GLFW + Vulkan; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glfw_vulkan/Makefile](libs/imgui/examples/example_glfw_vulkan/Makefile) | Make build rules for the standalone GLFW + Vulkan example. |
| [libs/imgui/examples/example_glfw_wgpu/CMakeLists.txt](libs/imgui/examples/example_glfw_wgpu/CMakeLists.txt) | CMake build configuration for the standalone GLFW + WebGPU example. |
| [libs/imgui/examples/example_glfw_wgpu/main.cpp](libs/imgui/examples/example_glfw_wgpu/main.cpp) | Standalone upstream ImGui sample using GLFW + WebGPU; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glfw_wgpu/Makefile.emscripten](libs/imgui/examples/example_glfw_wgpu/Makefile.emscripten) | Emscripten build rules for the GLFW + WebGPU example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_glut_opengl2/main.cpp](libs/imgui/examples/example_glut_opengl2/main.cpp) | Standalone upstream ImGui sample using GLUT + OpenGL 2; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_glut_opengl2/Makefile](libs/imgui/examples/example_glut_opengl2/Makefile) | Make build rules for the standalone GLUT + OpenGL 2 example. |
| [libs/imgui/examples/example_null/build_win.bat](libs/imgui/examples/example_null/build_win.bat) | Windows batch build using Microsoft Visual C++ for the headless operation example. |
| [libs/imgui/examples/example_null/main.cpp](libs/imgui/examples/example_null/main.cpp) | Standalone upstream ImGui sample using headless operation; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_null/Makefile](libs/imgui/examples/example_null/Makefile) | Make build rules for the standalone headless operation example. |
| [libs/imgui/examples/example_qnx_opengl3/common.mk](libs/imgui/examples/example_qnx_opengl3/common.mk) | Shared QNX source, include and link settings for the QNX + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_qnx_opengl3/main.cpp](libs/imgui/examples/example_qnx_opengl3/main.cpp) | Standalone upstream ImGui sample using QNX + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_qnx_opengl3/Makefile](libs/imgui/examples/example_qnx_opengl3/Makefile) | Make build rules for the standalone QNX + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_qnx_opengl3/nto/aarch64/Makefile](libs/imgui/examples/example_qnx_opengl3/nto/aarch64/Makefile) | QNX recursive CPU/variant build rules for the QNX + OpenGL 3/OpenGL ES example at this directory level. |
| [libs/imgui/examples/example_qnx_opengl3/nto/aarch64/o.le/Makefile](libs/imgui/examples/example_qnx_opengl3/nto/aarch64/o.le/Makefile) | QNX recursive CPU/variant build rules for the QNX + OpenGL 3/OpenGL ES example at this directory level. |
| [libs/imgui/examples/example_qnx_opengl3/nto/Makefile](libs/imgui/examples/example_qnx_opengl3/nto/Makefile) | QNX recursive CPU/variant build rules for the QNX + OpenGL 3/OpenGL ES example at this directory level. |
| [libs/imgui/examples/example_qnx_opengl3/nto/x86_64/Makefile](libs/imgui/examples/example_qnx_opengl3/nto/x86_64/Makefile) | QNX recursive CPU/variant build rules for the QNX + OpenGL 3/OpenGL ES example at this directory level. |
| [libs/imgui/examples/example_qnx_opengl3/nto/x86_64/o/Makefile](libs/imgui/examples/example_qnx_opengl3/nto/x86_64/o/Makefile) | QNX recursive CPU/variant build rules for the QNX + OpenGL 3/OpenGL ES example at this directory level. |
| [libs/imgui/examples/example_qnx_vulkan/common.mk](libs/imgui/examples/example_qnx_vulkan/common.mk) | Shared QNX source, include and link settings for the QNX + Vulkan example. |
| [libs/imgui/examples/example_qnx_vulkan/main.cpp](libs/imgui/examples/example_qnx_vulkan/main.cpp) | Standalone upstream ImGui sample using QNX + Vulkan; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_qnx_vulkan/Makefile](libs/imgui/examples/example_qnx_vulkan/Makefile) | Make build rules for the standalone QNX + Vulkan example. |
| [libs/imgui/examples/example_qnx_vulkan/nto/aarch64/Makefile](libs/imgui/examples/example_qnx_vulkan/nto/aarch64/Makefile) | QNX recursive CPU/variant build rules for the QNX + Vulkan example at this directory level. |
| [libs/imgui/examples/example_qnx_vulkan/nto/aarch64/o.le/Makefile](libs/imgui/examples/example_qnx_vulkan/nto/aarch64/o.le/Makefile) | QNX recursive CPU/variant build rules for the QNX + Vulkan example at this directory level. |
| [libs/imgui/examples/example_qnx_vulkan/nto/Makefile](libs/imgui/examples/example_qnx_vulkan/nto/Makefile) | QNX recursive CPU/variant build rules for the QNX + Vulkan example at this directory level. |
| [libs/imgui/examples/example_qnx_vulkan/nto/x86_64/Makefile](libs/imgui/examples/example_qnx_vulkan/nto/x86_64/Makefile) | QNX recursive CPU/variant build rules for the QNX + Vulkan example at this directory level. |
| [libs/imgui/examples/example_qnx_vulkan/nto/x86_64/o/Makefile](libs/imgui/examples/example_qnx_vulkan/nto/x86_64/o/Makefile) | QNX recursive CPU/variant build rules for the QNX + Vulkan example at this directory level. |
| [libs/imgui/examples/example_sdl2_directx11/build_win.bat](libs/imgui/examples/example_sdl2_directx11/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL2 + DirectX 11 example. |
| [libs/imgui/examples/example_sdl2_directx11/main.cpp](libs/imgui/examples/example_sdl2_directx11/main.cpp) | Standalone upstream ImGui sample using SDL2 + DirectX 11; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_metal/main.mm](libs/imgui/examples/example_sdl2_metal/main.mm) | Standalone upstream ImGui sample using SDL2 + Metal; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_metal/Makefile](libs/imgui/examples/example_sdl2_metal/Makefile) | Make build rules for the standalone SDL2 + Metal example. |
| [libs/imgui/examples/example_sdl2_opengl2/build_win.bat](libs/imgui/examples/example_sdl2_opengl2/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL2 + OpenGL 2 example. |
| [libs/imgui/examples/example_sdl2_opengl2/main.cpp](libs/imgui/examples/example_sdl2_opengl2/main.cpp) | Standalone upstream ImGui sample using SDL2 + OpenGL 2; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_opengl2/Makefile](libs/imgui/examples/example_sdl2_opengl2/Makefile) | Make build rules for the standalone SDL2 + OpenGL 2 example. |
| [libs/imgui/examples/example_sdl2_opengl3/build_win.bat](libs/imgui/examples/example_sdl2_opengl3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL2 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_sdl2_opengl3/main.cpp](libs/imgui/examples/example_sdl2_opengl3/main.cpp) | Standalone upstream ImGui sample using SDL2 + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_opengl3/Makefile](libs/imgui/examples/example_sdl2_opengl3/Makefile) | Make build rules for the standalone SDL2 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_sdl2_opengl3/Makefile.emscripten](libs/imgui/examples/example_sdl2_opengl3/Makefile.emscripten) | Emscripten build rules for the SDL2 + OpenGL 3/OpenGL ES example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_sdl2_sdlrenderer2/build_win.bat](libs/imgui/examples/example_sdl2_sdlrenderer2/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL2 + SDL2 SDL_Renderer example. |
| [libs/imgui/examples/example_sdl2_sdlrenderer2/main.cpp](libs/imgui/examples/example_sdl2_sdlrenderer2/main.cpp) | Standalone upstream ImGui sample using SDL2 + SDL2 SDL_Renderer; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_sdlrenderer2/Makefile](libs/imgui/examples/example_sdl2_sdlrenderer2/Makefile) | Make build rules for the standalone SDL2 + SDL2 SDL_Renderer example. |
| [libs/imgui/examples/example_sdl2_vulkan/build_win.bat](libs/imgui/examples/example_sdl2_vulkan/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL2 + Vulkan example. |
| [libs/imgui/examples/example_sdl2_vulkan/main.cpp](libs/imgui/examples/example_sdl2_vulkan/main.cpp) | Standalone upstream ImGui sample using SDL2 + Vulkan; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_vulkan/Makefile](libs/imgui/examples/example_sdl2_vulkan/Makefile) | Make build rules for the standalone SDL2 + Vulkan example. |
| [libs/imgui/examples/example_sdl2_wgpu/CMakeLists.txt](libs/imgui/examples/example_sdl2_wgpu/CMakeLists.txt) | CMake build configuration for the standalone SDL2 + WebGPU example. |
| [libs/imgui/examples/example_sdl2_wgpu/main.cpp](libs/imgui/examples/example_sdl2_wgpu/main.cpp) | Standalone upstream ImGui sample using SDL2 + WebGPU; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl2_wgpu/Makefile.emscripten](libs/imgui/examples/example_sdl2_wgpu/Makefile.emscripten) | Emscripten build rules for the SDL2 + WebGPU example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_sdl3_directx11/build_win.bat](libs/imgui/examples/example_sdl3_directx11/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL3 + DirectX 11 example. |
| [libs/imgui/examples/example_sdl3_directx11/main.cpp](libs/imgui/examples/example_sdl3_directx11/main.cpp) | Standalone upstream ImGui sample using SDL3 + DirectX 11; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_metal/main.mm](libs/imgui/examples/example_sdl3_metal/main.mm) | Standalone upstream ImGui sample using SDL3 + Metal; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_metal/Makefile](libs/imgui/examples/example_sdl3_metal/Makefile) | Make build rules for the standalone SDL3 + Metal example. |
| [libs/imgui/examples/example_sdl3_metal4/main.mm](libs/imgui/examples/example_sdl3_metal4/main.mm) | Standalone upstream ImGui sample using SDL3 + Metal 4; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_metal4/Makefile](libs/imgui/examples/example_sdl3_metal4/Makefile) | Make build rules for the standalone SDL3 + Metal 4 example. |
| [libs/imgui/examples/example_sdl3_opengl3/build_win.bat](libs/imgui/examples/example_sdl3_opengl3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL3 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_sdl3_opengl3/main.cpp](libs/imgui/examples/example_sdl3_opengl3/main.cpp) | Standalone upstream ImGui sample using SDL3 + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_opengl3/Makefile](libs/imgui/examples/example_sdl3_opengl3/Makefile) | Make build rules for the standalone SDL3 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_sdl3_opengl3/Makefile.emscripten](libs/imgui/examples/example_sdl3_opengl3/Makefile.emscripten) | Emscripten build rules for the SDL3 + OpenGL 3/OpenGL ES example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_sdl3_sdlgpu3/build_win.bat](libs/imgui/examples/example_sdl3_sdlgpu3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL3 + SDL3 GPU example. |
| [libs/imgui/examples/example_sdl3_sdlgpu3/main.cpp](libs/imgui/examples/example_sdl3_sdlgpu3/main.cpp) | Standalone upstream ImGui sample using SDL3 + SDL3 GPU; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_sdlgpu3/Makefile](libs/imgui/examples/example_sdl3_sdlgpu3/Makefile) | Make build rules for the standalone SDL3 + SDL3 GPU example. |
| [libs/imgui/examples/example_sdl3_sdlrenderer3/build_win.bat](libs/imgui/examples/example_sdl3_sdlrenderer3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL3 + SDL3 SDL_Renderer example. |
| [libs/imgui/examples/example_sdl3_sdlrenderer3/main.cpp](libs/imgui/examples/example_sdl3_sdlrenderer3/main.cpp) | Standalone upstream ImGui sample using SDL3 + SDL3 SDL_Renderer; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_sdlrenderer3/Makefile](libs/imgui/examples/example_sdl3_sdlrenderer3/Makefile) | Make build rules for the standalone SDL3 + SDL3 SDL_Renderer example. |
| [libs/imgui/examples/example_sdl3_vulkan/build_win.bat](libs/imgui/examples/example_sdl3_vulkan/build_win.bat) | Windows batch build using Microsoft Visual C++ for the SDL3 + Vulkan example. |
| [libs/imgui/examples/example_sdl3_vulkan/main.cpp](libs/imgui/examples/example_sdl3_vulkan/main.cpp) | Standalone upstream ImGui sample using SDL3 + Vulkan; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_vulkan/Makefile](libs/imgui/examples/example_sdl3_vulkan/Makefile) | Make build rules for the standalone SDL3 + Vulkan example. |
| [libs/imgui/examples/example_sdl3_wgpu/CMakeLists.txt](libs/imgui/examples/example_sdl3_wgpu/CMakeLists.txt) | CMake build configuration for the standalone SDL3 + WebGPU example. |
| [libs/imgui/examples/example_sdl3_wgpu/main.cpp](libs/imgui/examples/example_sdl3_wgpu/main.cpp) | Standalone upstream ImGui sample using SDL3 + WebGPU; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_sdl3_wgpu/Makefile.emscripten](libs/imgui/examples/example_sdl3_wgpu/Makefile.emscripten) | Emscripten build rules for the SDL3 + WebGPU example and browser HTML/JavaScript/WebAssembly output. |
| [libs/imgui/examples/example_win32_directx10/build_win.bat](libs/imgui/examples/example_win32_directx10/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + DirectX 10 example. |
| [libs/imgui/examples/example_win32_directx10/main.cpp](libs/imgui/examples/example_win32_directx10/main.cpp) | Standalone upstream ImGui sample using Win32 + DirectX 10; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_win32_directx11/build_win.bat](libs/imgui/examples/example_win32_directx11/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + DirectX 11 example. |
| [libs/imgui/examples/example_win32_directx11/main.cpp](libs/imgui/examples/example_win32_directx11/main.cpp) | Standalone upstream ImGui sample using Win32 + DirectX 11; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_win32_directx12/build_win.bat](libs/imgui/examples/example_win32_directx12/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + DirectX 12 example. |
| [libs/imgui/examples/example_win32_directx12/main.cpp](libs/imgui/examples/example_win32_directx12/main.cpp) | Standalone upstream ImGui sample using Win32 + DirectX 12; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_win32_directx9/build_win.bat](libs/imgui/examples/example_win32_directx9/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + DirectX 9 example. |
| [libs/imgui/examples/example_win32_directx9/main.cpp](libs/imgui/examples/example_win32_directx9/main.cpp) | Standalone upstream ImGui sample using Win32 + DirectX 9; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_win32_opengl3/build_mingw.bat](libs/imgui/examples/example_win32_opengl3/build_mingw.bat) | Windows batch build using MSYS2 MinGW for the Win32 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_win32_opengl3/build_win.bat](libs/imgui/examples/example_win32_opengl3/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + OpenGL 3/OpenGL ES example. |
| [libs/imgui/examples/example_win32_opengl3/main.cpp](libs/imgui/examples/example_win32_opengl3/main.cpp) | Standalone upstream ImGui sample using Win32 + OpenGL 3/OpenGL ES; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/example_win32_vulkan/build_win.bat](libs/imgui/examples/example_win32_vulkan/build_win.bat) | Windows batch build using Microsoft Visual C++ for the Win32 + Vulkan example. |
| [libs/imgui/examples/example_win32_vulkan/main.cpp](libs/imgui/examples/example_win32_vulkan/main.cpp) | Standalone upstream ImGui sample using Win32 + Vulkan; initializes the platform/rendering loop and demo widgets. |
| [libs/imgui/examples/libs/emscripten/emscripten_mainloop_stub.h](libs/imgui/examples/libs/emscripten/emscripten_mainloop_stub.h) | Adapts the example application loop to the browser callback model used by Emscripten. |
| [libs/imgui/examples/libs/emscripten/shell_minimal.html](libs/imgui/examples/libs/emscripten/shell_minimal.html) | Browser HTML/CSS/JavaScript shell for Emscripten examples, including the canvas and runtime hooks. |
| [libs/imgui/examples/libs/glfw/include/GLFW/glfw3.h](libs/imgui/examples/libs/glfw/include/GLFW/glfw3.h) | Bundled GLFW public declarations for window/input examples. |
| [libs/imgui/examples/libs/glfw/include/GLFW/glfw3native.h](libs/imgui/examples/libs/glfw/include/GLFW/glfw3native.h) | Bundled GLFW declarations for native platform windows and graphics contexts. |
| [libs/imgui/examples/libs/usynergy/uSynergy.c](libs/imgui/examples/libs/usynergy/uSynergy.c) | Implements the bundled uSynergy client for shared keyboard/mouse input. |
| [libs/imgui/examples/libs/usynergy/uSynergy.h](libs/imgui/examples/libs/usynergy/uSynergy.h) | Declares the uSynergy client API, context and input callbacks. |

### Optional tools and upstream maintenance

| File | What it does |
| --- | --- |
| [libs/imgui/.github/workflows/build_windows_vulkan_libs.ps1](libs/imgui/.github/workflows/build_windows_vulkan_libs.ps1) | Upstream maintenance script that downloads Vulkan headers/loader and builds Windows libraries for CI artifacts. |
| [libs/imgui/misc/cpp/imgui_stdlib.cpp](libs/imgui/misc/cpp/imgui_stdlib.cpp) | Implements text-input wrappers that resize and edit std::string values. |
| [libs/imgui/misc/cpp/imgui_stdlib.h](libs/imgui/misc/cpp/imgui_stdlib.h) | Declares the std::string text-input wrappers. |
| [libs/imgui/misc/debuggers/imgui.gdb](libs/imgui/misc/debuggers/imgui.gdb) | Provides GDB pretty-printers for ImGui types. |
| [libs/imgui/misc/debuggers/imgui.natstepfilter](libs/imgui/misc/debuggers/imgui.natstepfilter) | Defines Visual Studio debugger step filters for ImGui utility functions. |
| [libs/imgui/misc/debuggers/imgui.natvis](libs/imgui/misc/debuggers/imgui.natvis) | Defines Visual Studio debugger visualizations for ImGui types. |
| [libs/imgui/misc/debuggers/imgui_lldb.py](libs/imgui/misc/debuggers/imgui_lldb.py) | Provides LLDB synthetic children and readable summaries for ImGui containers and types. |
| [libs/imgui/misc/fonts/binary_to_compressed_c.cpp](libs/imgui/misc/fonts/binary_to_compressed_c.cpp) | Converts binary files, commonly fonts, into compressed C arrays for embedding. |
| [libs/imgui/misc/freetype/imgui_freetype.cpp](libs/imgui/misc/freetype/imgui_freetype.cpp) | Implements the optional FreeType font builder as an alternative to stb_truetype. |
| [libs/imgui/misc/freetype/imgui_freetype.h](libs/imgui/misc/freetype/imgui_freetype.h) | Declares optional FreeType font-builder flags and APIs. |
| [libs/imgui/misc/single_file/imgui_single_file.h](libs/imgui/misc/single_file/imgui_single_file.h) | Includes core implementation sources together for a single translation unit/unity build. |


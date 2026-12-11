"""Generate the fresh local Native notebook; earlier notebooks are never edited."""
import json
import ast
from pathlib import Path
import textwrap

from native_training_20261210 import Paths, Signals, Traffic, Learning, Evaluation, VERSION
from dataclasses import fields

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "training script/train 12102026.ipynb"


def cell(kind, name, source):
    item = dict(cell_type=kind, id=name, metadata={}, source=source.strip().splitlines(keepends=True))
    if kind == "code": item.update(execution_count=None, outputs=[])
    return item


def configuration(cls, name, title, overrides=None):
    value = cls()
    lines = [f"# {title}", f"{name} = {cls.__name__}(\n"]
    for item in fields(value):
        lines.extend("    # " + text for text in textwrap.wrap(item.metadata["help"], width=92))
        expression = repr(getattr(value, item.name))
        if cls is Paths and item.name == "project_root": expression = "PROJECT_ROOT"
        elif cls is Paths and item.name in ("output_dir", "map", "nodes", "signals"):
            relative = Path(getattr(value, item.name)).relative_to(ROOT).as_posix()
            expression = f"str(Path(PROJECT_ROOT) / {relative!r})"
        expression = (overrides or {}).get(item.name, expression)
        lines.append(f"    {item.name}={expression},")
        lines.append("")
    lines.append(")")
    return "\n".join(lines)


def main():
    # Preserve edited visible settings without executing notebook code. A v1
    # upgrade deliberately gets a fresh output and no censored checkpoint.
    existing = {}; project_root_expression = repr(str(ROOT))
    if OUTPUT.is_file() and OUTPUT.stat().st_size:
        previous = json.loads(OUTPUT.read_text(encoding="utf-8"))
        upgrading = previous.get("metadata", {}).get("native_training_version") != VERSION
        for item in previous["cells"]:
            if item["cell_type"] != "code": continue
            source = "".join(item["source"])
            for node in ast.parse(source).body:
                if not isinstance(node, ast.Assign) or len(node.targets) != 1 or not isinstance(node.targets[0], ast.Name): continue
                name = node.targets[0].id
                if name == "PROJECT_ROOT": project_root_expression = ast.get_source_segment(source, node.value)
                if name in ("paths", "signals", "traffic", "learning", "evaluation") and isinstance(node.value, ast.Call):
                    existing[name] = {k.arg: ast.get_source_segment(source, k.value) for k in node.value.keywords if k.arg}
        if upgrading:
            existing.get("paths", {}).pop("output_dir", None)
            existing.get("paths", {})["resume_checkpoint"] = "''"
    cells = [cell("markdown", "guide", """
# Fresh Native traffic-policy training — 10 December 2026

Run locally with the current compiled **Native** simulator. Start at 1 and run
downward. All editable settings and descriptions are in **3A–3E**. There is no
dependency on earlier notebooks, old weights, old observation schemas or an
alternate simulation engine. This is a new shared-camera/group dueling DDQN.

**v2 Hold fix:** forced-switch costs remain under the requested action; observed
multi-step returns span 60 simulated seconds by default. Every fifth live episode
uses a fresh training seed with exploration zero. Interrupt the old v1 job and
restart the kernel before running this version. v1 checkpoints cannot resume
the corrected learner; their completed raw Native recordings can be reused.
Replay balances sparse/busy camera states and Hold/switch/selection examples.
Alternate greedy training episodes use the minimum cap for sparse coverage.

**What it learns:** every camera's queue class and time since that class changed,
plus each group's phase, phase age, Tr, Tg and time since green started. Four
groups/eight cameras have **36 inputs**. Simulation timestamps, vehicle counts,
traffic seeds and measured vehicle wait statistics are not model inputs.

**What it optimizes:** actual summed stopped-vehicle seconds and squared maximum
wait urgency (`sum_max_wait_v3`). No average-wait denominator, extra switch penalty,
invented switch reward or frozen wait clocks. The complete **Tg → yellow → Tr**
pipeline and minimum green are hard constraints. After clearance the policy chooses
the next green from fresh queues. Empty red groups are masked. Maximum red is an
explicit guard, with interventions counted separately.

**Why the new architecture:** camera encoders and group decisions share weights;
group attention uses no arbitrary group ID. It can learn from equivalent queue
patterns without enumerating every group/camera permutation. This symmetry does
not create new traffic scenarios or prove that different road geometries are
equivalent. Deployment still binds the exact saved camera mapping and calibration.

**Workflow:** preflight → cyclic/actuated Native baselines → fresh demonstrations
and optional current-data CQL → live DDQN → untouched test seeds → verified exports.
Validation always disables exploration, uses fixed cases and selects by measured
physical traffic cost relative to the same cyclic baseline, giving each traffic
case equal weight so heavy demand cannot drown out the single-vehicle case.
Test results can show that the learned policy is worse;
training loss or a preferred Hold percentage is never treated as success.

The current defaults cover caps 1–130, specifically oversample sparse traffic,
randomize seeds/speeds at episode reset and validate the previously problematic
seed **730824140 / cap 70**. A GPU is optional. Long training runs can take hours;
decision budgets are not wall-clock seconds.
"""), cell("code", "dependencies", """
# 1. Check Python dependencies (run in your local notebook kernel)
import importlib.util
import sys
missing = [name for name in ('numpy', 'torch', 'matplotlib', 'onnx', 'onnxruntime')
           if importlib.util.find_spec(name) is None]
if missing:
    raise RuntimeError('Install into this kernel, then rerun: ' + sys.executable
                       + ' -m pip install ' + ' '.join(missing))
print('Python:', sys.executable)
"""), cell("code", "setup", f"""
# 2. Locate the local project. Edit this path if sharing with another computer.
from pathlib import Path
PROJECT_ROOT = {project_root_expression}
sys.path.insert(0, str(Path(PROJECT_ROOT) / 'scripts'))
from native_training_20261210 import (
    Config, Paths, Signals, Traffic, Learning, Evaluation, NativeTrainer, VERSION
)
print('Training implementation:', VERSION)
"""), cell("code", "paths", configuration(Paths, "paths", "3A. Files and NEW checkpoint resume", existing.get("paths"))),
        cell("code", "signals", configuration(Signals, "signals", "3B. Safety, group order and real camera calibration", existing.get("signals"))),
        cell("code", "traffic", configuration(Traffic, "traffic", "3C. Randomized Native traffic at each episode reset", existing.get("traffic"))),
        cell("code", "learning", configuration(Learning, "learning", "3D. Fresh demonstrations, CQL warm start and live DDQN", existing.get("learning"))),
        cell("code", "evaluation", configuration(Evaluation, "evaluation", "3E. Greedy validation, untouched tests and graphs", existing.get("evaluation")) + "\n\ncfg = Config(paths, signals, traffic, learning, evaluation)\n"),
        cell("markdown", "before-preflight", """
If `build/traffic_training.exe` is missing or outdated, compile the Native runner
using the project README. Set **3A → output_dir** to a new folder. This notebook
never starts long training until you run the training cells below.

Leave `dataset_dir=''` for fresh Native demonstrations. Optional datasets must
already be complete **schema 9**, camera-v4, late-selection, current-reward Native
sessions with exactly matching cameras/timers/cleanup. The older processed dataset
is deliberately not prefilled or converted.
"""), cell("code", "preflight", """
# 4. Validate settings/files and run a one-second Native contract check
trainer = NativeTrainer(cfg).prepare()
print('Output:', trainer.output)
print('Full state:', trainer.output / 'training_state.pt')
print('Each new validation best will also export deployable weights under best_policy/.')
"""), cell("code", "baselines", """
# 5. Measure demand-aware cyclic and actuated baselines on validation cases
# These obey the same hard masks/timers. Cyclic is not the viewer's independent
# fixed-time scheduler: empty groups are skipped under the request controller.
baseline_results = trainer.baselines()
"""), cell("code", "bootstrap", """
# 6. Collect fresh Native demonstrations and conservative warm-start epochs
# Re-running resumes completed stages; it does not recollect completed episodes.
trainer.bootstrap()
trainer.pretrain()
"""), cell("code", "ddqn", """
# 7. Live DDQN: real Native traffic, periodic greedy rollouts and episode graphs
# Required-only actions are merged into the preceding learning transition, with
# their full waiting costs and duration retained. Multi-step returns preserve
# later costs and forced maximum-red outcomes under the original requested action.
live_history = trainer.train()
"""), cell("code", "final", """
# 8. Test the best validated policy on untouched cases and export it
# The resume checkpoint retains the latest training state; deployment exports
# use the best measured validation model, which can be an earlier checkpoint.
exported = trainer.finish()
print(exported)
"""), cell("code", "bundle", """
# 9. Bundle deployable weights, configuration, report and measured graphs
import zipfile
bundle = trainer.output / 'native_policy_bundle.zip'
with zipfile.ZipFile(bundle, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
    for artifact in sorted((trainer.output / 'export').iterdir()):
        if artifact.is_file(): archive.write(artifact, artifact.name)
    for pattern in ('configuration.json', 'training_report.json', '*performance.png',
                    'training_episode_context.png', '*metrics.csv', '*per_seed.csv',
                    'performance_summary.json'):
        for artifact in sorted(trainer.output.glob(pattern)):
            archive.write(artifact, artifact.name)
print('Bundle:', bundle)
print('RL controller → Model family: Auto → load export/traffic_policy.pt or .onnx')
print('Camera calibration is embedded; use camera settings from weights.')
"""), cell("markdown", "recovery", """
## Resume after an interruption

**Upgrading from v1:** interrupt that run, restart the kernel, leave
`resume_checkpoint=''` and use the new `run2-hold-fix` output. Cached v1 replay
omitted forced-switch outcomes and cannot be resumed faithfully. To reuse traffic,
set `dataset_dir` to the old run folder or its `training_report.json`, and optionally
set `demonstration_episodes=0`. Only completed training/demo recordings are read;
reserved validation/test recordings are excluded and returns are rebuilt.

Full learning state is atomically saved as **`output_dir/training_state.pt`** at
episode boundaries, progress intervals and validation, and on a live-training
exception. It contains the online and target networks, optimizer, prioritized
replay, random generators, stage progress and the best validation model. It is
different from the inference `.pt` loaded by the simulator.

Set **3A → resume_checkpoint** to that file, retain the same settings/input files,
and rerun from 2 downward. You may increase **total_decisions** to extend training.
The exploration schedule does not restart. An in-flight physics episode receives
a new reset; the failed STEP is never repeated. Older weights/checkpoints are
rejected. Keep the original directory to retain raw recordings; a new output
folder is also allowed. Exported inference weights are portable on their own.

Each new validation best also publishes verified `.pt`/`.onnx` weights immediately
under `best_policy/`, so you can test a checkpoint in the RL controller before
the long run ends. `selection.json` identifies its measured selection point.

Graphs and CSVs persist throughout training. Training episodes include exploration
and randomized traffic; use the separate fixed-case greedy validation graphs to
judge policy improvement. Cleanup removals, forced interventions and unserved
groups remain visible in the report alongside average/max stop times and arrivals.
""")]
    notebook = dict(cells=cells, metadata=dict(native_training_version=VERSION, kernelspec=dict(display_name="Python 3", language="python", name="python3"),
                    language_info=dict(name="python")), nbformat=4, nbformat_minor=5)
    OUTPUT.write_text(json.dumps(notebook, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(OUTPUT)


if __name__ == "__main__": main()

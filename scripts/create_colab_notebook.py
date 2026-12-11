"""Create an offline, self-contained Colab variant without changing the original."""
import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ORIGINAL = ROOT/"training script/train 1232026.ipynb"
OUTPUT = ROOT/"training script/train 1232026 colab.ipynb"


def cell(kind, name, source):
    result = dict(cell_type=kind, id=name, metadata={}, source=source.strip().splitlines(keepends=True))
    if kind == "code":
        result.update(execution_count=None, outputs=[])
    return result


def offline_helpers(source):
    """Retain the tested data/model/CQL code and remove all live runtime support."""
    module = ast.parse(source)
    class DatasetFilesOnly(ast.NodeTransformer):
        def visit_For(self,node):
            # Colab validates the data contract and optional camera CSV; it has
            # no dependency on simulator-specific signal snapshot files.
            if isinstance(node.iter,(ast.Tuple,ast.List)) and node.iter.elts and all(isinstance(x,ast.Constant) and isinstance(x.value,str) and x.value.endswith('.signals') for x in node.iter.elts):
                return None
            return self.generic_visit(node)
    module = DatasetFilesOnly().visit(module)
    excluded = {"online_steps", "online_batch_size", "online_lr", "replay_capacity",
                "resume_weights", "project_root", "live_map", "live_nodes", "live_signals", "live_groups",
                "online_duration", "online_max_vehicles", "cql_validation_interval", "show_training_plots"}
    body = []
    for node in module.body:
        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            continue
        if isinstance(node, ast.Import) and any(alias.name == "sys" for alias in node.names):
            continue
        if isinstance(node, ast.FunctionDef) and node.name in ("train_live_ddqn", "live_epsilon", "select_live_action", "live_validation_seeds", "evaluate_live_policy", "make_cql_traffic_validator", "save_live_checkpoint", "save_live_recovery"):
            continue
        if isinstance(node, ast.ClassDef) and node.name == "LiveEpisodeSampler":
            continue
        if isinstance(node, ast.ClassDef) and node.name == "TrainConfig":
            node.body = [field for field in node.body if not (isinstance(field, ast.AnnAssign) and isinstance(field.target, ast.Name) and (field.target.id in excluded or field.target.id.startswith("online_")))]
        body.append(node)
    module.body = body
    return '"""Offline schema-5/6/7/8 dataset validation, safety-masked network and CQL training."""\n'+ast.unparse(module)+"\n"


def offline_diagnostics(source):
    """Remove optional local live-history reporting from either notebook revision."""
    source=source.split('\n# Greedy simulator validation is distinct from the offline held-out TD plot above.',1)[0]
    for live in ("live=ddqn_hist,", "live=globals().get('ddqn_hist') or {'status': 'not_run'},"):
        source=source.replace(live,"training_mode='offline_cql',")
    return source


def main():
    original_bytes = ORIGINAL.read_bytes()
    original = json.loads(original_bytes)
    sources = {item["id"]: "".join(item["source"]) for item in original["cells"]}
    helpers = offline_helpers(sources["helpers"])
    export_helper = sources["export-helper"]
    # Only replace the legacy notebook-specific module description.
    parsed_export = ast.parse(export_helper)
    doc = parsed_export.body[0]
    if isinstance(doc, ast.Expr) and isinstance(doc.value, ast.Constant) and isinstance(doc.value.value, str):
        lines = export_helper.splitlines(keepends=True)
        export_helper = '"""Self-contained TorchScript/ONNX export with embedded calibration."""\n'+''.join(lines[doc.end_lineno:])
    cells = [cell("markdown", "guide", """
# Traffic policy training — Google Colab edition

Upload this notebook to Colab, select a GPU runtime if available, and run cells in
order. Everything needed for offline training and export is included in this file.

Timed schema-7 data includes independent camera queue classes and queue-state ages. The model width is inferred from metadata; eight cameras/four groups use 32 inputs. Existing schema-5/6 data keeps its original input layout.

1. Mount Google Drive and install missing Python packages.
2. Set `ROOT_DIR` to your indexed schema-5, schema-6, schema-7 or schema-8 dataset folder and `OUTPUT_DIR` to a
   separate folder for this notebook's results.
3. Run training, inspect held-out diagnostics, and export/download the ZIP bundle.

Your dataset must include `transitions.jsonl` and each indexed session's
`metadata.json`. Optional camera CSV files are checked when present. At least two
simulation seeds are required for validation; three or more also reserve a test
set. Schema 6 uses one class per camera plus four state/timer values per group
(`camera_count + 4 * group_count` inputs). Schema 5 retains five features per group. Group count and camera/timer calibration come from the
dataset metadata rather than guessed defaults.
Group selection order comes from `group_order`: `free` allows any queued red group;
`fixed` allows only the next assigned group in numeric cyclic order. Both retain
hold and all mandatory timers. Older data defaults to free; keep orders in separate datasets/models.
`max_red_enabled: false` and `max_red_s: 0` mean deadline switching was disabled;
this mode is preserved in exports. Enabled and disabled datasets are trained separately.

This edition trains offline CQL with masked Double-DQN targets. It preserves the
Tg → yellow → Tr/minimum-green safety masks, excludes forced-switch outcomes,
uses `gamma ** duration_s`, and keeps whole seeds in separate splits. There is no
online fine-tuning or surrogate environment in this edition. Held-out TD loss and
action counts are diagnostics, not evidence of improved traffic flow.

Both exported weights contain their normalization and camera/timer calibration.
The ZIP includes TorchScript, ONNX, readable metadata and the training report.
The original `train 1232026.ipynb` remains a separate notebook.
"""), cell("code", "setup", """
#@title 1. Mount Google Drive
from google.colab import drive
drive.mount('/content/drive')
"""), cell("code", "dependencies", sources["dependencies"]),
    cell("code", "helpers", helpers), cell("code", "configuration", """
#@title 3. Colab training configuration
ROOT_DIR = "/content/drive/MyDrive/shared training folder/Reinforcement learning/dataset5" #@param {type:"string"}
OUTPUT_DIR = "/content/drive/MyDrive/shared training folder/Reinforcement learning/output_colab" #@param {type:"string"}
SEED = 42 #@param {type:"integer"}
CQL_EPOCHS = 200 #@param {type:"integer"}
CQL_BATCH_SIZE = 128 #@param {type:"integer"}
CQL_ALPHA = 0.12 #@param {type:"number"}
CQL_SAMPLING = "uniform" #@param ["decision_balanced", "uniform"]
CQL_DECISION_FRACTION = 0.75 #@param {type:"number"}
# CQL_DECISION_FRACTION is used only with decision_balanced sampling.
# Decision-balanced sampling gives switch-eligible states more training exposure.
# Hold-only states remain in training; actions, rewards and safety masks stay intact.
EARLY_STOPPING_PATIENCE = 25 #@param {type:"integer"}
USE_GPU = True #@param {type:"boolean"}

cfg = TrainConfig(root_dir=ROOT_DIR, output_dir=OUTPUT_DIR, seed=SEED,
                  cql_epochs=CQL_EPOCHS, cql_batch_size=CQL_BATCH_SIZE, cql_alpha=CQL_ALPHA,
                  cql_sampling=CQL_SAMPLING,cql_decision_fraction=CQL_DECISION_FRACTION,
                  patience=EARLY_STOPPING_PATIENCE,
                  device='cuda' if USE_GPU and torch.cuda.is_available() else 'cpu')
set_seed(cfg.seed)
if cfg.device == 'cpu':
    torch.set_num_threads(1)
device = torch.device(cfg.device)
print('Training device:', torch.cuda.get_device_name(0) if cfg.device == 'cuda' else 'CPU')
print('Output folder:', cfg.output_dir)
"""), cell("code", "dataset", sources["dataset"]),
    cell("code", "network", sources["network"].replace("if cfg.resume_weights:q_net=restore_policy_weights(q_net,cfg.resume_weights,profiles)\n", "")), cell("code", "training", """
#@title 6. Offline safety-masked CQL training
cql_hist, reward_scale, best_epoch = train_offline_cql(q_net, splits, cfg)
"""), cell("code", "diagnostics", offline_diagnostics(sources["diagnostics"])),
    cell("code", "export-helper", export_helper), cell("code", "export", """
#@title 8. Export verified weights and package results
import zipfile
samples = np.asarray([r['observation'] for r in splits['train'][:32]], dtype=np.float32)
exported = export_notebook_weights(q_net, profiles, cfg.output_dir, samples)
bundle = out_dir/'traffic_policy_bundle.zip'
with zipfile.ZipFile(bundle, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
    for name in ('traffic_policy.pt', 'traffic_policy.onnx', 'traffic_policy.pt.json',
                 'traffic_policy.onnx.json', 'model_meta.json', 'training_report.json'):
        archive.write(out_dir/name, arcname=name)
print(json.dumps(exported, indent=2))
print('Saved to Google Drive:', bundle)
"""), cell("code", "download", """
#@title 9. Download the results bundle
DOWNLOAD_BUNDLE = True #@param {type:"boolean"}
if DOWNLOAD_BUNDLE:
    from google.colab import files
    files.download(str(bundle))
""")]
    # Keep data-only validation; signal-layout snapshots are unnecessary here.
    helper_cell = next(item for item in cells if item["id"] == "helpers")
    tree = ast.parse(''.join(helper_cell["source"]))
    class RemoveSignalSnapshots(ast.NodeTransformer):
        def visit_For(self, node):
            if isinstance(node.target, ast.Name) and node.target.id == 'name' and isinstance(node.iter, ast.Tuple) and any(isinstance(value, ast.Constant) and value.value == 'map.png.signals' for value in node.iter.elts):
                return None
            return self.generic_visit(node)
    tree = RemoveSignalSnapshots().visit(tree)
    helper_cell["source"] = (ast.unparse(ast.fix_missing_locations(tree))+"\n").splitlines(keepends=True)
    for item in cells:
        if item['cell_type'] == 'code':
            compile(''.join(item['source']),str(OUTPUT)+':'+item['id'],'exec')
    notebook = dict(cells=cells,metadata=dict(colab=dict(name=OUTPUT.name,provenance=[]),
                    accelerator="GPU",kernelspec=dict(display_name="Python 3",language="python",name="python3"),
                    language_info=dict(name="python")),nbformat=4,nbformat_minor=5)
    OUTPUT.write_text(json.dumps(notebook,indent=1,ensure_ascii=False)+"\n",encoding="utf-8")
    if ORIGINAL.read_bytes() != original_bytes:
        raise RuntimeError("Original notebook changed while generating the Colab version")
    print(f"Created {OUTPUT.name}; original notebook unchanged")


if __name__ == "__main__":
    main()

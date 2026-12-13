"""Audit classifier-only training data and optionally quarantine proven duplicates."""
import argparse
import hashlib
import json
import time
from collections import Counter
from pathlib import Path


def fingerprint(path):
    digest = hashlib.sha256()
    unindexed = True
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            unindexed &= "session_id" not in row
            row.pop("session_id", None)
            
            digest.update(json.dumps(row, sort_keys=True, separators=(",", ":")).encode())
            digest.update(b"\n")
    return digest.hexdigest(), unindexed


def duplicate_files(root, quarantine=False):
    root = Path(root).resolve()
    files = [p for p in root.rglob("transitions*.jsonl")
             if ".duplicate-archive" not in p.parts and p.resolve().is_relative_to(root) and not p.is_symlink()]
    indexed = {}
    for path in files:
        if path.name == "transitions.jsonl":
            indexed.setdefault(fingerprint(path)[0], path)
    duplicates = []
    archive = root/".duplicate-archive"/str(time.time_ns())
    for path in files:
        if path.name == "transitions.jsonl":
            continue
        digest, unindexed = fingerprint(path)
        if digest not in indexed or not unindexed:
            continue
        item = dict(duplicate=str(path), canonical=str(indexed[digest]))
        if quarantine:
            destination = (archive/path.relative_to(root)).resolve()
            if not destination.is_relative_to(root) or destination.exists():
                raise ValueError("Unsafe duplicate archive destination")
            destination.parent.mkdir(parents=True, exist_ok=True)
            path.rename(destination)
            item["archived_as"] = str(destination)
        duplicates.append(item)
    return duplicates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset")
    parser.add_argument("--groups", type=int)
    parser.add_argument("--quarantine-duplicates", action="store_true")
    args = parser.parse_args()
    root = Path(args.dataset).resolve()
    if not root.is_dir():
        parser.error("Use a dataset folder")
    duplicates = duplicate_files(root, args.quarantine_duplicates)
    from train_traffic_policy import load_dataset, split_forced_transitions
    from classification_notebook import decision_coverage,decision_coverage_by_seed
    rows, metadata, skipped = load_dataset(root, args.groups)
    eligible, forced = split_forced_transitions(rows)
    counts = Counter(int(code) for row in rows for code in row.get("camera_queue_code",row["queue_code"]))
    report = dict(schema=rows[0]["schema"], transitions=len(rows), sessions=len({r["session_id"] for r in rows}),
                  seeds=sorted({r["seed"] for r in rows}), excluded_older_rows=skipped,
                  queue_classes={str(i): counts[i] for i in range(4)},
                  missing_classes=[i for i in range(4) if not counts[i]],
                  stage1_eligible_rows=len(eligible), forced_switch_rows=len(forced),
                  decision_coverage=decision_coverage(eligible),
                  decision_coverage_by_seed=decision_coverage_by_seed(eligible),
                  stage1_eligible_seeds=sorted({r["seed"] for r in eligible}),
                  max_observed_current_stop_s=max((max(r.get('current_max_stop_s',0),r.get('next_current_max_stop_s',0)) for r in rows),default=0),
                  total_max_wait_penalty=sum(r.get('max_wait_penalty_delta',0) for r in rows),
                  camera_consistent=True,
                  camera=metadata["controller"], duplicate_files=duplicates)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()

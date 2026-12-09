"""Expand indexed traffic datasets by consistent group/camera permutations.

Python 3.10+, standard library only. Source recordings are never modified.
The output is training data, not a new physical simulation recording.
"""
import argparse
import copy
import csv
import hashlib
import itertools
import json
import math
import re
import shutil
import tempfile
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path


GROUP_FIELDS = ("queue_code", "time_since_green_s", "last_green_at_s")
CAMERA_FIELDS = ("camera_queue_code", "camera_queue_age_s", "camera_queue_changed_at_s")
CONTRACT_FIELDS = (
    "schema", "group_count", "observation_schema", "camera_layout", "feature_names",
    "Tg_s", "yellow_s", "Tr_s", "min_green_s", "max_red_s", "max_red_enabled",
    "decision_interval_s", "camera_range_m", "short_limit_m", "moderate_limit_m",
    "switch_penalty", "group_order", "controller_mode", "reward_version",
    "max_wait_threshold_s", "max_wait_penalty_weight", "max_wait_penalty_curve",
    "max_wait_scale_s", "mean_wait_scale_s", "mean_wait_penalty_weight",
    "mean_wait_population", "delay_population", "reward_discounting", "green_history_rule",
    "remove_stopped_open_junctions", "open_junction_timeout_s", "simulation",
)


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


@dataclass
class Session:
    meta: dict
    directory: Path
    spool: Path | None
    rows: int = 0
    serialized_bytes: int = 0
    end: float = 0.
    done: bool = False


def dimensions(meta):
    schema, groups = meta.get("schema"), meta.get("group_count")
    if schema not in (5, 6, 7, 8, 9) or type(groups) is not int or not 2 <= groups <= 64:
        raise ValueError("Only classifier datasets (schemas 5–9, 2–64 groups) are supported")
    layout = meta.get("camera_layout", [])
    if not isinstance(layout, list):
        raise ValueError("Invalid camera_layout")
    if schema in (6, 7) and not layout:
        raise ValueError("Camera schemas require camera_layout")
    previous = 0
    for camera in layout:
        if (not isinstance(camera, dict) or type(camera.get("signal_id")) is not int
                or camera["signal_id"] <= previous or type(camera.get("group")) is not int
                or not 0 <= camera["group"] < groups):
            raise ValueError("Camera IDs must be sorted/unique with valid group assignments")
        previous = camera["signal_id"]
    timed = bool(layout) and schema >= 7
    width = (5 if schema >= 8 else 4) if layout else (6 if schema >= 8 else 5)
    expected = ("traffic_queue_cameras_v4" if schema == 9 else "traffic_queue_cameras_v3" if schema == 8
                else "traffic_queue_cameras_v2" if schema == 7 else "traffic_queue_cameras_v1") if layout else (
                    "traffic_queue_class_v3" if schema == 9 else "traffic_queue_class_v2" if schema == 8 else "traffic_queue_class_v1")
    if meta.get("observation_schema") != expected:
        raise ValueError("Schema/observation layout mismatch")
    return groups, layout, timed, width


def mask_for(observation, meta):
    """Standard-library equivalent of the classifier controller's hard mask."""
    groups, layout, timed, width = dimensions(meta)
    offset = len(layout) * (2 if timed else 1)
    states = [observation[offset+g*width:offset+(g+1)*width] for g in range(groups)]
    if layout:
        codes = [0] * groups
        for index, camera in enumerate(layout):
            codes[camera["group"]] = max(codes[camera["group"]], observation[index])
        states = [[codes[g]] + state[:4] for g, state in enumerate(states)]
    green = [g for g, state in enumerate(states) if state[1] == 2]
    locked = any(s[1] == 1 or s[3] >= 0 or s[4] >= 0 for s in states)
    ready = len(green) == 1 and states[green[0]][2] + 1e-6 >= meta["min_green_s"] and not locked
    requests = [bool(ready and s[1] == 0 and s[0] > 0) for s in states]
    fixed = meta.get("group_order", "free") == "fixed"
    if fixed and ready:
        active = [g for g, s in enumerate(states) if s[1] >= 0]
        following = [g for g in active if g > green[0]]
        target = following[0] if following else active[0]
        requests = [value and g == target for g, value in enumerate(requests)]
    marker = [s[3] == 0 and s[1] == 0 for s in states]
    selection = (meta["schema"] == 9 and not green and not any(s[1] == 1 for s in states)
                 and sum(marker) == 1 and not any(s[3] > 0 or s[4] >= 0 for s in states))
    if selection:
        queued = [s[1] == 0 and s[0] > 0 for s in states]
        requests = marker if fixed or not any(queued) else queued
    return [int(x) for x in requests] + [int(not selection)]


def validate_row(row, meta):
    groups, layout, timed, width = dimensions(meta)
    if any(row.get(key) != meta.get(key) for key in ("schema", "seed", "group_count", "session_id")):
        raise ValueError("Transition does not match its session metadata")
    if (row.get("features_per_group") != width or row.get("group_order", "free") != meta.get("group_order", "free")
            or (layout and row.get("camera_count") != len(layout))):
        raise ValueError("Transition group/camera contract differs from metadata")
    for key in ("time", "next_time", "duration_s", "reward"):
        value = row.get(key)
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(f"Invalid {key}")
    if row["time"] < 0 or row["duration_s"] < 0 or not math.isclose(row["next_time"]-row["time"], row["duration_s"], abs_tol=1e-6):
        raise ValueError("Invalid transition duration")
    for key in ("done", "terminated", "truncated", "forced_switch"):
        if type(row.get(key)) is not bool:
            raise ValueError(f"Missing boolean {key}; use finished, indexed recordings")
    if row["done"] != (row["terminated"] or row["truncated"]):
        raise ValueError("Inconsistent episode boundary flags")
    size = groups*width + len(layout)*(2 if timed else 1)
    for prefix in ("", "next_"):
        observation = row.get(prefix+"observation")
        if (not isinstance(observation, list) or len(observation) != size
                or any(type(x) not in (int, float) or not math.isfinite(x) for x in observation)):
            raise ValueError(f"Invalid {prefix}observation")
        mask = row.get(prefix+"action_mask")
        expected = mask_for(observation, meta)
        if (not isinstance(mask, list) or len(mask) != groups+1 or not any(mask)
                or any(x not in (0, 1) for x in mask) or mask[-1] != expected[-1]
                or any(value and not legal for value, legal in zip(mask, expected))):
            raise ValueError(f"Illegal {prefix}action_mask")
        for key in GROUP_FIELDS + CAMERA_FIELDS:
            if prefix+key in row:
                count = len(layout) if key in CAMERA_FIELDS else groups
                if not isinstance(row[prefix+key], list) or len(row[prefix+key]) != count:
                    raise ValueError(f"Invalid {prefix+key} dimensions")
    for key in ("rewards", "agent_actions"):
        if key in row and (not isinstance(row[key], list) or len(row[key]) != groups):
            raise ValueError(f"Invalid {key} dimensions")
    action = row.get("action")
    if type(action) is not int or not 0 <= action <= groups or not row["action_mask"][action]:
        raise ValueError("Illegal logged action")


def transition_paths(root):
    # Prefer each combined index and prune its descendants: never count run copies twice.
    if (root/"transitions.jsonl").is_file():
        yield root/"transitions.jsonl"
    else:
        for child in sorted(root.iterdir()):
            if child.is_dir() and not child.is_symlink() and not child.name.startswith("."):
                yield from transition_paths(child)


def read_sessions(root, spool_dir=None):
    sessions, signature, paths = {}, None, list(transition_paths(root))
    if not paths:
        raise ValueError(f"No transitions.jsonl found in {root}")
    handles = OrderedDict()
    try:
        for path in paths:
            with path.open(encoding="utf-8-sig") as stream:
                for number, line in enumerate(stream, 1):
                    if not line.strip():
                        continue
                    try:
                        row = json.loads(line)
                        if not isinstance(row, dict):
                            raise ValueError("Each transition must be a JSON object")
                        sid = row.get("session_id")
                        if not isinstance(sid, str) or not re.fullmatch(r"[A-Za-z0-9_-][A-Za-z0-9_.-]*", sid) or sid in (".", ".."):
                            raise ValueError("Every transition needs a safe indexed session_id")
                        if sid not in sessions:
                            candidates = (path.parent/sid/"metadata.json", path.parent/"metadata.json")
                            metadata = next((p for p in candidates if p.is_file() and json.loads(p.read_text(encoding="utf-8-sig")).get("session_id") == sid), None)
                            if metadata is None:
                                raise ValueError(f"Missing metadata.json for {sid}")
                            meta = json.loads(metadata.read_text(encoding="utf-8-sig"))
                            dimensions(meta)
                            meta.setdefault("group_order", "free")
                            meta.setdefault("max_red_enabled", meta.get("max_red_s", 0) > 0)
                            meta.setdefault("controller_mode", "committed_v1")
                            if meta["group_order"] not in ("free", "fixed"):
                                raise ValueError("group_order must be free or fixed")
                            if bool(meta["schema"] == 9) != (meta["controller_mode"] == "late_green_v1"):
                                raise ValueError("Schema/controller mode mismatch")
                            camera_csv = metadata.parent/"camera_groups.csv"
                            if camera_csv.is_file():
                                with camera_csv.open(encoding="utf-8-sig", newline="") as cameras:
                                    entries = list(csv.DictReader(cameras))
                                if not entries or any(not math.isclose(float(c["camera_range_m"]), meta["camera_range_m"]) for c in entries):
                                    raise ValueError("Camera CSV range differs from metadata")
                                if meta.get("camera_layout") and sorted((int(c["signal_id"]), int(c["group"])) for c in entries) != [(c["signal_id"], c["group"]) for c in meta["camera_layout"]]:
                                    raise ValueError("Camera CSV mapping differs from metadata")
                            current = {k: meta.get(k) for k in CONTRACT_FIELDS}
                            if signature is not None and signature != current:
                                raise ValueError("Mixed dataset contracts; augment different camera/timer/reward settings separately")
                            signature = current
                            spool = spool_dir/f"source-{len(sessions)}.jsonl" if spool_dir else None
                            sessions[sid] = Session(meta, metadata.parent, spool)
                        session = sessions[sid]
                        validate_row(row, session.meta)
                        if session.done or not math.isclose(row["time"], session.end, abs_tol=1e-6):
                            raise ValueError(f"Duplicate or discontinuous session {sid}; use one canonical index per episode")
                        session.rows += 1
                        session.end, session.done = row["next_time"], row["done"]
                        encoded = encode(row)+"\n"
                        session.serialized_bytes += len(encoded.encode("utf-8"))
                        if spool_dir:
                            handle = handles.pop(sid, None)
                            if handle is None:
                                if len(handles) >= 32:
                                    handles.popitem(last=False)[1].close()
                                handle = session.spool.open("a", encoding="utf-8", newline="\n")
                            handles[sid] = handle
                            handle.write(encoded)
                    except (ValueError, TypeError, KeyError) as error:
                        raise ValueError(f"{path}:{number}: {error}") from error
    finally:
        for handle in handles.values():
            handle.close()
    if not sessions or any(not s.done for s in sessions.values()):
        raise ValueError("Finish every source episode before augmentation")
    return sessions


def equivalence_blocks(groups, layout, specification=None):
    counts = [sum(c["group"] == g for c in layout) for g in range(groups)]
    if specification is None:
        return [tuple(g for g in range(groups) if counts[g] == n) for n in sorted(set(counts))]
    blocks, seen = [], set()
    for text in specification.split(";"):
        try:
            block = tuple(int(x.strip())-1 for x in text.split(","))
        except ValueError as error:
            raise ValueError("Use 1-based equivalent groups, e.g. --equivalent-groups '1,3;2,4'") from error
        if not block or len(set(block)) != len(block) or any(g < 0 or g >= groups or g in seen for g in block):
            raise ValueError("Equivalent groups must be in range and appear only once")
        if len({counts[g] for g in block}) != 1:
            raise ValueError("Groups can only exchange places when their camera counts match")
        blocks.append(tuple(sorted(block)))
        seen.update(block)
    return sorted(blocks + [(g,) for g in range(groups) if g not in seen])


class Permutations:
    def __init__(self, meta, camera_permutations=False, equivalent_groups=None):
        self.groups, self.layout, _, _ = dimensions(meta)
        self.blocks = equivalence_blocks(self.groups, self.layout, equivalent_groups)
        self.slots = [tuple(i for i, c in enumerate(self.layout) if c["group"] == g) for g in range(self.groups)]
        self.camera_permutations = camera_permutations
        self.rotations = None
        if meta.get("group_order", "free") == "fixed":
            owner = {g: i for i, block in enumerate(self.blocks) for g in block}
            self.rotations = [tuple((g+shift) % self.groups for g in range(self.groups)) for shift in range(self.groups)
                              if all(owner[g] == owner[(g+shift) % self.groups] for g in range(self.groups))]
        self.group_count = len(self.rotations) if self.rotations is not None else math.prod(math.factorial(len(b)) for b in self.blocks)
        self.camera_count = math.prod(math.factorial(len(slots)) for slots in self.slots) if camera_permutations else 1
        self.count = self.group_count*self.camera_count

    def group_maps(self):
        if self.rotations is not None:
            yield from self.rotations
        else:
            for choices in itertools.product(*(itertools.permutations(b) for b in self.blocks)):
                mapping = list(range(self.groups))
                for block, targets in zip(self.blocks, choices):
                    for source, target in zip(block, targets):
                        mapping[source] = target
                yield tuple(mapping)

    def __iter__(self):
        for groups in self.group_maps():
            choices = [itertools.permutations(self.slots[groups[g]]) if self.camera_permutations else [self.slots[groups[g]]]
                       for g in range(self.groups)]
            for targets in itertools.product(*choices):
                cameras = [0]*len(self.layout)
                for sources, destinations in zip(self.slots, targets):
                    for source, target in zip(sources, destinations):
                        cameras[source] = target
                yield groups, tuple(cameras)


def relocate(values, mapping):
    result = [None]*len(mapping)
    for source, target in enumerate(mapping):
        result[target] = values[source]
    return result


def permute_row(row, meta, groups, cameras, session_id):
    """Mappings are source index -> target index; Hold and scalar costs stay fixed."""
    _, layout, timed, width = dimensions(meta)
    result = dict(row)
    result["session_id"] = session_id
    for prefix in ("", "next_"):
        observation = row[prefix+"observation"]
        offset = len(layout)*(2 if timed else 1)
        states = [observation[offset+i*width:offset+(i+1)*width] for i in range(len(groups))]
        head = relocate(observation[:len(layout)], cameras)
        if timed:
            head += relocate(observation[len(layout):offset], cameras)
        result[prefix+"observation"] = head + list(itertools.chain.from_iterable(relocate(states, groups)))
        mask = row[prefix+"action_mask"]
        result[prefix+"action_mask"] = relocate(mask[:-1], groups) + mask[-1:]
        for key in GROUP_FIELDS:
            if prefix+key in row:
                result[prefix+key] = relocate(row[prefix+key], groups)
        for key in CAMERA_FIELDS:
            if prefix+key in row:
                result[prefix+key] = relocate(row[prefix+key], cameras)
    result["action"] = groups[row["action"]] if row["action"] < len(groups) else row["action"]
    for key in ("rewards", "agent_actions"):
        if key in row:
            result[key] = relocate(row[key], groups)
    return result


def build_report(sessions, camera_permutations, equivalent_groups, max_variants):
    if type(max_variants) is not int or max_variants < 1:
        raise ValueError("max_variants must be a positive integer")
    first = next(iter(sessions.values()))
    plan = Permutations(first.meta, camera_permutations, equivalent_groups)
    if plan.count > max_variants:
        raise ValueError(f"This would produce {plan.count} variants per episode (limit {max_variants}). "
                         "Restrict --equivalent-groups, omit --camera-permutations, or explicitly raise --max-variants.")
    rows = sum(s.rows for s in sessions.values())
    report = dict(format="traffic_permutation_augmentation_v1", source_sessions=len(sessions), source_rows=rows,
                  group_order=first.meta.get("group_order", "free"), group_arrangements=plan.group_count,
                  camera_arrangements_per_group_map=plan.camera_count, variants_per_episode=plan.count,
                  output_sessions=len(sessions)*plan.count, output_rows=rows*plan.count,
                  estimated_transition_bytes=sum(s.serialized_bytes for s in sessions.values())*plan.count,
                  equivalent_groups_1_based=[[g+1 for g in block] for block in plan.blocks],
                  seeds=sorted({s.meta["seed"] for s in sessions.values()}),
                  split_rule="preserve_source_seed_for_all_variants", includes_identity=True,
                  assumption="Exchanged groups/cameras have equivalent traffic service dynamics")
    return plan, report


def augment_dataset(dataset, output=None, *, camera_permutations=False, equivalent_groups=None,
                    max_variants=10000, dry_run=False):
    source = Path(dataset).expanduser().resolve()
    if not source.is_dir():
        raise ValueError("Use the original dataset folder, including indexed session metadata")
    destination = Path(output).expanduser().resolve() if output is not None else None
    if destination and (destination.is_relative_to(source) or source.is_relative_to(destination)):
        raise ValueError("Output must be separate from the source folder (use a sibling folder)")
    if dry_run:
        sessions = read_sessions(source)
        return build_report(sessions, camera_permutations, equivalent_groups, max_variants)[1]
    if destination is None:
        raise ValueError("Provide --output for the new dataset, or use --dry-run")
    if destination.exists():
        raise ValueError("Output already exists; choose a new folder. No files were changed.")
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Publish only a finished dataset; failed runs clean up their own temporary files.
    with tempfile.TemporaryDirectory(prefix=".traffic-augment-", dir=destination.parent) as temporary:
        staging = Path(temporary)
        sessions = read_sessions(source, staging)
        plan, report = build_report(sessions, camera_permutations, equivalent_groups, max_variants)
        generated = staging/"dataset"
        generated.mkdir()
        with (generated/"transitions.jsonl").open("w", encoding="utf-8", newline="\n") as combined:
            for sid, session in sessions.items():
                digest = hashlib.sha256(sid.encode()).hexdigest()[:20]
                for index, (groups, cameras) in enumerate(plan):
                    new_sid = f"aug-{digest}-p{index:06d}"
                    directory = generated/new_sid
                    directory.mkdir()
                    meta = copy.deepcopy(session.meta)
                    meta["session_id"] = new_sid
                    meta["augmentation"] = dict(format=report["format"], synthetic=True, source_session_id=sid,
                        source_seed=meta["seed"], source_metadata=str(session.directory/"metadata.json"),
                        group_source_to_target=list(groups), camera_source_to_target=list(cameras))
                    (directory/"metadata.json").write_text(encode(meta)+"\n", encoding="utf-8")
                    camera_csv = session.directory/"camera_groups.csv"
                    if camera_csv.is_file():
                        # Slot identities/layout remain canonical; only their recorded states move.
                        shutil.copyfile(camera_csv, directory/camera_csv.name)
                    with session.spool.open(encoding="utf-8") as stream:
                        for line in stream:
                            row = permute_row(json.loads(line), session.meta, groups, cameras, new_sid)
                            validate_row(row, meta)
                            combined.write(encode(row)+"\n")
        report["source"] = str(source)
        report["output"] = str(destination)
        (generated/"augmentation.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
        generated.rename(destination)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", help="Original indexed dataset folder")
    parser.add_argument("--output", help="New training dataset folder; must not exist")
    parser.add_argument("--dry-run", action="store_true", help="Validate/count without writing files")
    parser.add_argument("--camera-permutations", action="store_true", help="Also permute camera slots within each group")
    parser.add_argument("--equivalent-groups", help="Restrict equivalent groups using UI numbers, e.g. '1,3;2,4'; omitted groups stay fixed")
    parser.add_argument("--max-variants", type=int, default=10000, help="Maximum variants per source episode (default: 10000)")
    args = parser.parse_args()
    try:
        report = augment_dataset(args.dataset, args.output, camera_permutations=args.camera_permutations,
            equivalent_groups=args.equivalent_groups, max_variants=args.max_variants, dry_run=args.dry_run)
    except (OSError, ValueError) as error:
        parser.exit(1, f"Error: {error}\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()

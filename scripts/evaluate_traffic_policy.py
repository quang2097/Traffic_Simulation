"""Compare exported practical weights with demand-aware fixed-green control."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv


def evaluate(policy, args, seed, baseline=False):
    timing = policy.timing
    settings = dict(duration=args.duration, tg=timing["tg"], tr=timing["tr"], yellow=timing["yellow"],
                    min_green=timing["min_green"], max_red=timing["max_red"],
                    camera_range=timing["camera_range"], decision_interval=timing["decision_interval"],
                    short_limit=timing["short_limit"], moderate_limit=timing["moderate_limit"], switch_penalty=args.switch_penalty)
    if args.groups:
        settings["groups"] = args.groups
    name = "fixed_green" if baseline else "model"
    with TrafficLightEnv(args.map, args.nodes, args.signals, Path(args.output)/name, **settings) as env:
        observation, info = env.reset(seed)
        if observation.shape != (policy.groups, 5):
            raise ValueError("Evaluation layout must match the exported model")
        finished = False
        while not finished:
            mask = info["action_mask"]
            if baseline:
                action = policy.groups
                green = np.flatnonzero(observation[:, 1] == 2)
                if len(green) and observation[green[0], 2] >= args.fixed_green:
                    candidates = [(int(green[0])+i) % policy.groups for i in range(1, policy.groups)]
                    action = next((g for g in candidates if mask[g]), policy.groups)
            else:
                requests = policy.predict(observation.reshape(-1).tolist(), mask)
                action = next((g for g, request in enumerate(requests) if request), policy.groups)
            observation, _, terminated, truncated, info = env.step(action)
            finished = terminated or truncated
    return dict(controller=name, seed=seed, simulation_seconds=info["time"],
                completed=info["arrivals"], throughput_per_hour=info["arrivals"]*3600/info["time"],
                camera_stopped_vehicle_seconds=info["observed_delay_s"],
                mean_stopped_seconds=info["mean_stopped_s"], max_stopped_seconds=info["max_stopped_s"],
                active=info["active_vehicles"], offered=info["requested_spawns"], inserted=info["inserted_spawns"],
                physical_collisions=info["physical_collisions"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights")
    for key in ("map", "nodes", "signals"):
        parser.add_argument("--"+key, required=True)
    parser.add_argument("--groups")
    parser.add_argument("--seeds", default="10001,10002,10003")
    parser.add_argument("--duration", type=float, default=600)
    parser.add_argument("--fixed-green", type=float, default=15)
    parser.add_argument("--switch-penalty", type=float, default=.5)
    parser.add_argument("--output", default="build/practical-evaluation")
    args = parser.parse_args()
    if args.duration <= 0 or args.fixed_green <= 0:
        parser.error("Duration and fixed green must be positive")
    policy = Policy(args.weights)
    if not policy.classification:
        parser.error("This evaluator requires schema-5 classification weights; older weights can be compared in the app Testing section")
    seeds = [int(seed) for seed in args.seeds.split(",")]
    report = Path(args.weights).parent/"training_report.json"
    if report.exists():
        training_report = json.loads(report.read_text())
        trained = set(training_report.get("training_seeds", [])) | set(training_report.get("online_training_seeds", []))
        if trained.intersection(seeds):
            parser.error("Evaluation seeds overlap the offline training seeds")
    results = []
    for seed in seeds:
        for baseline in (True, False):
            row = evaluate(policy, args, seed, baseline)
            results.append(row)
            print(json.dumps(row), flush=True)
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    with (output/"comparison.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    if any(row["physical_collisions"] for row in results):
        raise RuntimeError("Evaluation found physical collisions; inspect the saved runs")


if __name__ == "__main__":
    main()

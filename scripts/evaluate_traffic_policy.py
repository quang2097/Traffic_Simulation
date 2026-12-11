"""Compare exported practical weights with demand-aware fixed-green control."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv
from camera_observations import camera_group_observation,group_summary_observation


def evaluate(policy, args, seed, baseline=False):
    timing = policy.timing
    settings = dict(duration=args.duration, tg=timing["tg"], tr=timing["tr"], yellow=timing["yellow"],
                    min_green=timing["min_green"], max_red=timing["max_red"],
                    camera_range=timing["camera_range"], decision_interval=timing["decision_interval"],
                    short_limit=timing["short_limit"], moderate_limit=timing["moderate_limit"], switch_penalty=args.switch_penalty if args.switch_penalty is not None else policy.config.get('controller',{}).get('switch_penalty',.5),
                    group_order=timing.get('group_order','free'),max_vehicles=args.max_vehicles,
                    min_rate=args.min_rate,max_rate=args.max_rate,zero_probability=args.zero_probability,
                    rate_change_min=args.rate_change_min,rate_change_max=args.rate_change_max,**policy.simulation_settings)
    settings['late_selection']=policy.late_selection
    settings['reward_profile']=policy.config.get('reward_profile',{}).get('reward_version','legacy')
    if policy.camera_schema:settings['observation_schema']='cameras-timed' if policy.green_history else 'cameras-v2' if policy.camera_timing else 'cameras'
    if not policy.camera_schema:settings['observation_schema']='practical' if policy.green_history else 'practical-v1'
    if args.groups:
        settings["groups"] = args.groups
    elif policy.camera_schema:
        settings['groups']=','.join(str(c['group']) for c in policy.camera_layout)
    name = "fixed_green" if baseline else "model"
    with TrafficLightEnv(args.map, args.nodes, args.signals, Path(args.output)/name, **settings) as env:
        observation, info = env.reset(seed)
        if observation.size != policy.observation_size or (policy.camera_schema and info.get('camera_layout')!=policy.camera_layout):
            raise ValueError("Evaluation layout must match the exported model")
        counts=[0]*(policy.groups+1);choice_rows=hold_only=voluntary_holds=0
        finished = False
        while not finished:
            mask = info["action_mask"]
            choice=any(mask[:-1]);choice_rows+=int(choice);hold_only+=int(not choice)
            if baseline:
                action = policy.groups
                state=camera_group_observation(observation,policy.groups,policy.camera_layout) if policy.camera_schema else group_summary_observation(observation,policy.groups)
                green = np.flatnonzero(state[:, 1] == 2)
                if info.get("decision_kind")=="select_green":
                    action=next(g for g in range(policy.groups) if mask[g])
                elif len(green) and state[green[0], 2] >= args.fixed_green:
                    candidates = [(int(green[0])+i) % policy.groups for i in range(1, policy.groups)]
                    action = next((g for g in candidates if mask[g]), policy.groups)
            else:
                requests = policy.predict(observation.reshape(-1).tolist(), mask)
                action = next((g for g, request in enumerate(requests) if request), policy.groups)
            counts[action]+=1;voluntary_holds+=int(choice and action==policy.groups)
            observation, _, terminated, truncated, info = env.step(action)
            finished = terminated or truncated
    return dict(engine=info['engine'],controller=name, seed=seed, simulation_seconds=info["time"],
                completed=info["arrivals"], throughput_per_hour=info["arrivals"]*3600/info["time"],
                removed_open_junction_vehicles=info['removed_open_junction_vehicles'],
                camera_stopped_vehicle_seconds=info["observed_delay_s"],
                mean_stopped_seconds=info["mean_stopped_s"], max_stopped_seconds=info["max_stopped_s"],
                active=info["active_vehicles"], offered=info["requested_spawns"], inserted=info["inserted_spawns"],
                physical_collisions=info["physical_collisions"],choice_rows=choice_rows,hold_only_rows=hold_only,
                current_max_stop_s=info['current_max_stop_s'],max_wait_penalty_total=info['max_wait_penalty_total'],
                current_mean_stop_s=info['current_mean_stop_s'],mean_wait_penalty_total=info['mean_wait_penalty_total'],
                voluntary_holds=voluntary_holds,switch_requests=sum(counts[:-1]),action_counts=counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights")
    for key in ("map", "nodes", "signals"):
        parser.add_argument("--"+key, required=True)
    parser.add_argument("--groups")
    parser.add_argument("--seeds", default="10001,10002,10003")
    parser.add_argument("--duration", type=float, default=600)
    parser.add_argument("--fixed-green", type=float, default=15)
    parser.add_argument("--switch-penalty", type=float, default=None)
    parser.add_argument('--max-vehicles',type=int,default=500)
    parser.add_argument('--min-rate',type=float,default=.02)
    parser.add_argument('--max-rate',type=float,default=1.5)
    parser.add_argument('--zero-probability',type=float,default=.15)
    parser.add_argument('--rate-change-min',type=float,default=10)
    parser.add_argument('--rate-change-max',type=float,default=40)
    parser.add_argument("--output", default="build/practical-evaluation")
    args = parser.parse_args()
    if args.duration <= 0 or args.fixed_green <= 0:
        parser.error("Duration and fixed green must be positive")
    policy = Policy(args.weights)
    if not policy.classification:
        parser.error("This evaluator requires classification weights (group-summary or individual cameras)")
    seeds = [int(seed) for seed in args.seeds.split(",")]
    report = Path(args.weights).parent/"training_report.json"
    if report.exists():
        training_report = json.loads(report.read_text())
        trained = set(training_report.get("training_seeds", [])) | set(training_report.get("online_training_seeds", []))
        trained.update(training_report.get('seeds',{}).get('train',[]))
        trained.update(training_report.get('live',{}).get('training_seeds',[]))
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

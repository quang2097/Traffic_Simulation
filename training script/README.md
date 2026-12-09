# Open-junction cleanup

Dataset generation and live DDQN use **Delete stopped in open junctions** enabled with a **3-second stationary timeout** by default. In the local notebook's configuration cell, use `ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS` and `ONLINE_OPEN_JUNCTION_TIMEOUT_S` to change live training. The command-line equivalents are `--online-remove-stopped-open-junctions` / `--no-online-remove-stopped-open-junctions` and `--online-open-junction-timeout-s`.

The recorder writes `remove_stopped_open_junctions` and `open_junction_timeout_s` in each session's metadata and environment snapshot. The trainer keeps datasets with different cleanup settings separate. Older datasets without these fields remain readable with an unspecified cleanup profile. Both notebooks embed a known profile in exported weights; after live fine-tuning, the export uses the live profile. The Colab notebook keeps its offline workflow and has no live simulator controls.

Policy loading and evaluation use the weight's profile, or enabled / 3 seconds for older weights. Saved simulation configurations preserve explicit overrides. `removed_open_junction_vehicles` is reported separately in live episode logs and evaluation results; completed trips and throughput exclude these deletions. This setting does not add a neural-network input.

# Longer live DDQN training

The local `train 1232026.ipynb` configuration now uses `ONLINE_STEPS = 60000`. This is the total number of environment steps across episodes, with a learning update when replay data is available. `ONLINE_DURATION` controls simulated seconds per episode; your current 1,000-second episode setting is preserved. A step can include a complete safety-timer sequence, so 60,000 steps does not mean 60,000 simulated seconds or wall-clock seconds. Set the step budget to 0 to skip live training.

`ONLINE_EPSILON_START = 0.5` and `ONLINE_EPSILON_END = 0.05` control random exploration among legal actions, reaching the final rate after `ONLINE_EPSILON_DECAY_FRACTION = 0.8` of the step budget. Required holds and empty Red groups remain subject to the existing masks. This gives a hold-preferring model more opportunities to observe legal switches without adding a hold penalty.

`ONLINE_PROGRESS_INTERVAL = 1000` prints progress every 1,000 steps, plus the first and final steps, and saves `live_progress.jsonl` in the output folder. It reports completed episodes, simulated time, updates, exploration and voluntary holds separately from required holds. The JSON records also report holds among greedy model choices, excluding random exploration. Run training and diagnostics again to replace plots from the previous shorter run. Compare held-out traffic rollouts to assess the resulting weights; a larger budget alone does not establish better control. The Colab notebook remains offline-only.

# Total-delay reward and late green selection

New data and live training default to `sum_max_wait_v3`. The instantaneous cost is the number of camera-visible stopped vehicles plus `(current maximum stop / 10)^2`. This integrates summed stopped-vehicle seconds and maximum-wait urgency. No average denominator is used: a new zero-wait vehicle cannot reduce the waiting cost. Mean stop remains a diagnostic only. Per-vehicle timers still reset at the light crossing; cumulative costs already incurred are retained. Extra switching cost defaults to zero.

In free-order control, requesting a switch commits the full Tg, yellow and Tr sequence. At the end of Tr, all signals remain red while a separate decision chooses the next green using current queues. Hold is illegal for this selection. If no queues remain, one deterministic fallback is legal so the controller resumes green. Fixed-order and maximum-red transitions retain their prescribed target. Minimum green begins only after the selected group actually becomes green. Simulated time pauses for UI inference at the selection boundary; safety time and recorded waiting costs are never frozen during the actual clearance sequence.

This uses dataset schema 9, `controller_mode: late_green_v1`, observation names `traffic_queue_cameras_v4` / `traffic_queue_class_v3`, and unchanged widths: eight cameras/four groups still use 36 inputs, while four group summaries use 24. A transition's `decision_kind` is `green`, `locked` or `select_green`. Diagnostics separate voluntary Hold choices from compulsory after-clearance selections. Older weights keep their committed-phase controller and remain loadable.

New transitions retain raw physical `reward`, `duration_s` and masks and add `reward_trace`: `[offset_s, duration_s, positive_cost]` per physics interval, with `reward_discounting: continuous_rate_trace_v1`. The trainers discount each interval's cost within the action and then discount the bootstrap by the full action duration. This avoids charging a long switching interval entirely up front. The raw cost and actual waiting statistics remain unchanged by discounting. Traces are checked for gaps, overlaps, duration and cost sums.

# Fine-tune existing weights

In the local notebook's Configuration cell, set:

```python
RESUME_WEIGHTS = "C:/path/to/previous/traffic_policy.pt"
OUTPUT_DIR = "C:/path/to/new/model_wait_v3"
ONLINE_REWARD_PROFILE = "sum_max_wait_v3"
ONLINE_LATE_SELECTION = True
ONLINE_SWITCH_PENALTY = 0.0
```

Keep the original model architecture, camera/group mapping, normalization, group order and minimum green compatible with the validated dataset. Reload the updated notebook and run its cells. `RESUME_WEIGHTS` loads the exported TorchScript tensors into the current network implementation, skips offline CQL and begins a new live DDQN fine-tuning run. It initializes weights; optimizer and replay state start fresh. Leave it empty for normal offline CQL followed by optional live training. Set `ONLINE_STEPS` to the additional live-step budget. The Colab notebook retains its simulator-free offline workflow and can train new schema-9 datasets.

Use a new output/dataset folder when changing the reward or controller contract, and preserve prior weights for rollout comparisons. The loader rejects mixed reward/controller contracts. Live DDQN excludes old-reward or old-controller offline rows from replay, including on repeated fine-tuning calls. Held-out action counts remain useful; TD computed on an older objective is explicitly marked as such. After fine-tuning, rerun diagnostics and export, then evaluate mean/max stops, completed trips, per-group service and removals. More learning steps alone do not establish better traffic control.

# Expand recorded group orientations

From the project root, run `python scripts/augment_traffic_dataset.py "path/to/raw_dataset" --output "path/to/new_dataset" --camera-permutations`. Use `--dry-run` first to preview expansion without writing. Set `ROOT_DIR` to the new folder in either notebook; the existing schema, camera layout and weight export stay compatible.

Four equivalent free-order groups with two cameras each yield 384 permutations per episode, including identity. Omit `--camera-permutations` for just 24 group arrangements. The script remaps complete transitions and keeps original seeds, so related copies remain together in the trainers' whole-seed split. Fixed-order data is limited to order-preserving rotations. Different approach types should use `--equivalent-groups "1,3;2,4"` to restrict swaps. These copies teach group/camera orientation coverage; they do not create independent traffic scenarios. See [augmentation details and limits](../docs/TRAINING_DATA.md#expand-group-and-camera-orientations-with-python).

import json
import sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

DATASET_DIR = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("C:/Users/Uokbr/Downloads/dataset 12132026")
TRANSITIONS_PATH = DATASET_DIR / "transitions.jsonl"

# 1. Load transitions and aggregate per episode (session_id)
records = []
with TRANSITIONS_PATH.open("r", encoding="utf-8") as f:
    for line in f:
        line = line.strip()
        if not line:
            continue
        row = json.loads(line)
        records.append({
            "session_id": row.get("session_id", "unknown"),
            "seed": row.get("seed", -1),
            "max_stop_s": row.get("next_current_max_stop_s", row.get("current_max_stop_s", np.nan)),
            "mean_stop_s": row.get("next_current_mean_stop_s", row.get("current_mean_stop_s", np.nan)),
            "removed_junction": row.get("next_removed_open_junction_vehicles", 0),
            "forced_switch": int(bool(row.get("forced_switch", False))),
        })

df = pd.DataFrame(records)
episodes = (
    df.groupby("session_id", as_index=False)
    .agg(
        seed=("seed", "first"),
        steps=("max_stop_s", "count"),
        peak_max_stop_s=("max_stop_s", "max"),
        avg_max_stop_s=("max_stop_s", "mean"),
        removed_junction=("removed_junction", "max"),
        forced_rate=("forced_switch", "mean"),
    )
    .sort_values("peak_max_stop_s", ascending=False)
)

# 2. Load vehicle-level wait_episodes.csv across run-* folders if present
wait_frames = []
for csv_path in sorted(DATASET_DIR.glob("run-*/wait_episodes.csv")):
    w = pd.read_csv(csv_path)
    if not w.empty:
        w["session_id"] = csv_path.parent.name
        wait_frames.append(w)
waits = pd.concat(wait_frames, ignore_index=True) if wait_frames else pd.DataFrame()

# 3. Print summary percentiles & cutoff trade-off table
peaks = episodes["peak_max_stop_s"].dropna().to_numpy()
p50, p90, p95, p99 = np.percentile(peaks, [50, 90, 95, 99])
print(f"Total episodes: {len(episodes)} | Total transitions: {len(df)}")
print(f"Episode Peak Max Stop -> P50: {p50:.1f}s | P90: {p90:.1f}s | P95: {p95:.1f}s | P99: {p99:.1f}s | Max: {peaks.max():.1f}s\n")

print("Cutoff Trade-Off Table:")
for cut in [120, 180, 240, 300, 420, 600, 900]:
    kept = episodes[episodes["peak_max_stop_s"] <= cut]
    pct_ep = 100.0 * len(kept) / len(episodes)
    pct_tr = 100.0 * kept["steps"].sum() / len(df)
    rem_max = kept["peak_max_stop_s"].max() if len(kept) else 0.0
    print(f"  <= {cut:4d}s : keep {len(kept):3d}/{len(episodes)} episodes ({pct_ep:5.1f}%), {pct_tr:5.1f}% transitions | worst kept: {rem_max:6.1f}s")

print("\nTop 10 Highest Max-Stop Episodes:")
print(episodes.head(10).to_string(index=False))

# 4. Plot 3-panel distribution & retention diagnostic
fig, axes = plt.subplots(1, 3, figsize=(16, 4.8), dpi=140)

# Panel A: Episode peak max_stop histogram (log-spaced bins expose both normal & gridlock tails)
ax = axes[0]
bins = np.geomspace(max(1.0, peaks.min()), peaks.max() * 1.05, 35)
ax.hist(peaks, bins=bins, color="#2b6cb0", edgecolor="white", alpha=0.88)
ax.set_xscale("log")
for val, lbl, col in [(p90, f"P90 ({p90:.0f}s)", "#38a169"), (p95, f"P95 ({p95:.0f}s)", "#d69e2e"), (p99, f"P99 ({p99:.0f}s)", "#e53e3e")]:
    ax.axvline(val, color=col, linestyle="--", linewidth=1.5, label=lbl)
ax.set_title("Episode Peak Max Stop Time (Log Scale)")
ax.set_xlabel("Peak next_current_max_stop_s per Episode (s)")
ax.set_ylabel("Episode Count")
ax.legend(fontsize=8)
ax.grid(True, which="both", alpha=0.25)

# Panel B: Retention curve (% episodes kept vs cutoff threshold)
ax = axes[1]
grid = np.linspace(0, peaks.max(), 400)
kept_pct = [100.0 * np.mean(peaks <= t) for t in grid]
ax.plot(grid, kept_pct, color="#2f855a", linewidth=2)
for cut in [180, 240, 300, 600]:
    if cut < peaks.max():
        y_val = 100.0 * np.mean(peaks <= cut)
        ax.scatter([cut], [y_val], color="#c53030", zorder=5, s=28)
        ax.annotate(f"{cut}s ({y_val:.1f}%)", (cut, y_val), textcoords="offset points", xytext=(5, -10), fontsize=8)
ax.set_title("Data Retention vs. Max-Stop Cutoff")
ax.set_xlabel("Max-Stop Cutoff Threshold (s)")
ax.set_ylabel("Episodes Retained (%)")
ax.set_ylim(0, 102)
ax.grid(True, alpha=0.25)

# Panel C: Vehicle-level cumulative_wait_s by outcome (if wait_episodes.csv exists) or Junction Removals scatter
ax = axes[2]
if not waits.empty:
    crossed = waits.loc[waits["outcome"] == "crossed", "cumulative_wait_s"].clip(lower=0.1)
    censored = waits.loc[waits["outcome"] != "crossed", "cumulative_wait_s"].clip(lower=0.1)
    wbins = np.geomspace(0.5, max(crossed.max(), censored.max() if len(censored) else 1.0) * 1.05, 35)
    ax.hist(crossed, bins=wbins, alpha=0.75, label=f"crossed (n={len(crossed)})", color="#3182ce")
    if len(censored):
        ax.hist(censored, bins=wbins, alpha=0.65, label=f"censored/removed (n={len(censored)})", color="#dd6b20")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_title("Vehicle Wait Episodes (wait_episodes.csv)")
    ax.set_xlabel("cumulative_wait_s (s, log)")
    ax.set_ylabel("Vehicle Count (log)")
    ax.legend(fontsize=8)
else:
    ax.scatter(episodes["peak_max_stop_s"], episodes["removed_junction"], alpha=0.7, color="#805ad5")
    ax.set_title("Peak Max Stop vs. Junction Removals")
    ax.set_xlabel("Peak next_current_max_stop_s (s)")
    ax.set_ylabel("Removed Open-Junction Vehicles")
ax.grid(True, which="both", alpha=0.25)

plt.tight_layout()
out_img = DATASET_DIR / "max_stop_distribution.png"
plt.savefig(out_img)
print(f"\nSaved distribution chart to: {out_img}")
plt.show()
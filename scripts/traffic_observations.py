"""Versioned image-classifier/controller inputs shared by training and export."""
import numpy as np

SCHEMA = "traffic_queue_class_v1"
FEATURES = ("queue_code", "phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s")
LEGACY_SCHEMA = "traffic_practical_v1"
LEGACY_FEATURES = ("visible_queue_m", "visible_vehicles", "lane_occupancy", "phase",
                   "phase_age_s", "tr_remaining_s", "tg_remaining_s", "approach_flow_rate")
TRAINING_FEATURES = ("queue_code", "visible_queue_m", "queued_vehicles", "camera_limit",
                     "phase", "phase_age_s", "red_age_s", "tr_remaining_s", "wait_count",
                     "wait_min_s", "wait_max_s", "wait_median_s", "wait_mean_s", "density")


def queue_action_mask(observation, group_order="free"):
    """Voluntary requests target queued red groups; hold is always allowed.

    Intersect this with the controller's clock/occupied-group mask. Maximum-red
    relief is an automatic controller transition, separate from policy requests.
    """
    x = np.asarray(observation)
    if x.ndim != 2 or x.shape[1] != len(FEATURES):
        raise ValueError("Expected classification observations with five features per group")
    if group_order not in ("free", "fixed"):
        raise ValueError("group_order must be free or fixed")
    requests = (x[:, 0] > 0) & (x[:, 1] == 0)
    if group_order == "fixed":
        green = np.flatnonzero(x[:, 1] == 2)
        if len(green) != 1:
            requests[:] = False
        else:
            active = np.flatnonzero(x[:, 1] >= 0)
            after = active[active > green[0]]
            target = after[0] if len(after) else active[0]
            requests &= np.arange(len(x)) == target
    return np.concatenate((requests, [True]))


def sensor_noise(observation, rng, camera_range=50.0, dropout=0.02, confusion=0.1):
    """Optional adjacent-class mistakes/dropout; controller clocks stay exact."""
    x = np.array(observation, dtype=np.float32, copy=True)
    if x.ndim != 2 or x.shape[1] != len(FEATURES):
        raise ValueError("Expected classification observations with five features per group")
    if not np.isfinite(x).all() or not np.isin(x[:, 0], [0, 1, 2, 3]).all():
        raise ValueError("Queue codes must be integer classes 0..3")
    if not 0 <= dropout <= 1 or not 0 <= confusion <= 1:
        raise ValueError("Classification noise probabilities must be in [0,1]")
    changed = rng.random(len(x)) < confusion
    x[changed, 0] = np.clip(x[changed, 0] + rng.choice([-1, 1], changed.sum()), 0, 3)
    x[rng.random(len(x)) < dropout, 0] = 0
    x[x[:, 1] < 0, 0] = 0
    return x

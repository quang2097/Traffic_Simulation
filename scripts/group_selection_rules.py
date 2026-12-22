"""Optional service rules layered on top of Native's unchanged safety mask."""
import math
import numpy as np


def validate_selection_policy(policy, schema, order):
    if policy is None:
        return None
    if (not isinstance(policy, dict) or type(policy.get('version')) is not int or policy['version'] != 1 or
        policy.get('mode') not in ('no_repeat', 'oldest_first') or
        policy.get('empty') != 'reuse_if_only_demand'):
        raise ValueError('Unknown selection_policy contract')
    if schema != 'traffic_queue_cameras_v4' or order != 'free':
        raise ValueError('Selection policies require Native camera-v4 late selection with free group order')
    gap = policy.get('service_gap_s')
    if isinstance(gap, bool) or not isinstance(gap, (int, float)) or not math.isfinite(gap) or not .1 <= gap <= 86400:
        raise ValueError('selection_policy service_gap_s must be 0.1..86400 seconds')
    return dict(policy)


def selection_mask(observation, native_mask, layout, groups, policy):
    """Restrict eligible actions; never add actions or shorten a safety stage.

    The smallest raw time-since-green identifies the last served group. Ties
    during startup mean no previous service is known yet. Elapsed ages are read
    before any neural preprocessing/clamping, so long episodes retain history.
    """
    mask = np.asarray(native_mask, dtype=bool).copy()
    if policy is None:
        return mask
    x = np.asarray(observation)
    cameras = len(layout)
    state = x[2*cameras:].reshape(groups, 5)
    phase, tr, tg, age = state[:, 0], state[:, 2], state[:, 3], state[:, 4]
    marker = (tr == 0) & (phase == 0)
    selecting = (not (phase == 2).any() and not (phase == 1).any() and marker.sum() == 1 and
                 not (tr > 0).any() and not (tg >= 0).any())
    queued = np.zeros(groups, dtype=bool)
    np.logical_or.at(queued, [c['group'] for c in layout], x[:cameras] > 0)
    candidates = mask[:-1] & queued & (phase == 0)
    if selecting:
        active_age = np.where(phase >= 0, age, np.inf)
        recent = (phase >= 0) & (active_age == active_age.min())
        if recent.sum() == 1 and (candidates & ~recent).any():
            mask[:-1] &= ~recent
        if policy['mode'] == 'oldest_first':
            candidates &= mask[:-1]
            if candidates.any():
                mask[:-1] &= candidates & (age == age[candidates].max())
    elif policy['mode'] == 'oldest_first' and candidates.any() and age[candidates].max() >= policy['service_gap_s']:
        mask[:-1] &= candidates & (age == age[candidates].max())
        mask[-1] = False
    if not mask.any():
        raise ValueError('Selection policy has no action in common with Native safety')
    return mask

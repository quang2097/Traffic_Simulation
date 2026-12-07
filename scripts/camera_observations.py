"""Stable per-camera classifier inputs with group-level controller state."""
import numpy as np

CAMERA_SCHEMA = "traffic_queue_cameras_v1"
TIMED_CAMERA_SCHEMA = "traffic_queue_cameras_v2"
CAMERA_SCHEMAS = (CAMERA_SCHEMA, TIMED_CAMERA_SCHEMA)
GROUP_STATE_FEATURES = ("phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s")


def validate_camera_layout(layout, groups):
    if type(groups) is not int or not 2 <= groups <= 64 or not isinstance(layout,list) or not 1 <= len(layout) <= 1024:
        raise ValueError("Camera observations require 2-64 groups and 1-1024 mapped cameras")
    previous = 0
    for camera in layout:
        if (not isinstance(camera,dict) or type(camera.get('signal_id')) is not int or
            not previous < camera['signal_id'] <= 2**64-1 or type(camera.get('group')) is not int or
            not 0 <= camera['group'] < groups):
            raise ValueError("Camera IDs must be unique and sorted, with a valid group for each camera")
        previous = camera['signal_id']
    return layout


def camera_feature_names(layout, groups, timing=False):
    return ([f"camera_{c['signal_id']}_queue_code" for c in layout] +
            ([f"camera_{c['signal_id']}_queue_age_s" for c in layout] if timing else []) +
            [f"group_{g+1}_{name}" for g in range(groups) for name in GROUP_STATE_FEATURES])


def camera_group_observation(observation, groups, layout):
    """Summarize only for eligibility checks; the network receives every camera."""
    x = np.asarray(observation)
    offset = x.size-4*groups
    if x.ndim != 1 or offset not in (len(layout),2*len(layout)):
        raise ValueError("Observation width differs from the camera/group layout")
    result = np.zeros((groups,5),dtype=x.dtype)
    result[:,1:] = x[offset:].reshape(groups,4)
    for i,camera in enumerate(layout):
        result[camera['group'],0] = max(result[camera['group'],0],x[i])
    return result


def camera_sensor_noise(observation, rng, groups, layout, dropout=.02, confusion=.1):
    x=np.asarray(observation,dtype=np.float32).copy()
    codes=x[:len(layout)]
    original=codes.copy()
    changed=rng.random(len(codes)) < confusion
    codes[changed]=np.clip(codes[changed]+rng.choice([-1,1],changed.sum()),0,3)
    codes[rng.random(len(codes)) < dropout]=0
    if len(x)==2*len(layout)+4*groups:
        ages=x[len(layout):2*len(layout)]
        ages[codes!=original]=0
    return x

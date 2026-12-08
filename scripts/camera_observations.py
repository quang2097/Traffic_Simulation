"""Stable per-camera classifier inputs with group-level controller state."""
import numpy as np

CAMERA_SCHEMA = "traffic_queue_cameras_v1"
TIMED_CAMERA_SCHEMA = "traffic_queue_cameras_v2"
GREEN_CAMERA_SCHEMA = "traffic_queue_cameras_v3"
GREEN_GROUP_SCHEMA = "traffic_queue_class_v2"
LATE_CAMERA_SCHEMA = "traffic_queue_cameras_v4"
LATE_GROUP_SCHEMA = "traffic_queue_class_v3"
CAMERA_SCHEMAS = (CAMERA_SCHEMA, TIMED_CAMERA_SCHEMA, GREEN_CAMERA_SCHEMA, LATE_CAMERA_SCHEMA)
GROUP_STATE_FEATURES = ("phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s")


def classified_action_mask(groups, minimum=0., group_order='free', late_selection=False):
    g=np.asarray(groups).reshape(-1,5)
    green=g[:,1]==2
    locked=np.any((g[:,1]==1)|(g[:,3]>=0)|(g[:,4]>=0))
    ready=green.sum()==1 and np.all(~green|(g[:,2]+1e-6>=minimum)) and not locked
    requests=ready & (g[:,1]==0) & (g[:,0]>0)
    if group_order not in ('free','fixed'):raise ValueError('group_order must be free or fixed')
    if group_order=='fixed' and ready:
        active=np.flatnonzero(g[:,1]>=0);current=int(np.flatnonzero(green)[0]);after=active[active>current]
        requests &= np.arange(len(g))==int(after[0] if len(after) else active[0])
    marker=(g[:,3]==0)&(g[:,1]==0)
    selection=late_selection and not green.any() and not (g[:,1]==1).any() and marker.sum()==1 and not (g[:,3]>0).any() and not (g[:,4]>=0).any()
    if selection:
        queued=(g[:,1]==0)&(g[:,0]>0)
        requests=marker if group_order=='fixed' or not queued.any() else queued
    return np.r_[requests,not selection]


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


def camera_feature_names(layout, groups, timing=False, green_history=False):
    return ([f"camera_{c['signal_id']}_queue_code" for c in layout] +
            ([f"camera_{c['signal_id']}_queue_age_s" for c in layout] if timing else []) +
            [f"group_{g+1}_{name}" for g in range(groups) for name in GROUP_STATE_FEATURES+(('time_since_green_s',) if green_history else ())])


def group_summary_observation(observation, groups):
    x=np.asarray(observation)
    if x.size not in (5*groups,6*groups):raise ValueError('Observation width differs from group count')
    return x.reshape(groups,-1)[:,:5]


def camera_group_observation(observation, groups, layout):
    """Summarize only for eligibility checks; the network receives every camera."""
    x = np.asarray(observation)
    features=5 if x.size==2*len(layout)+5*groups else 4
    offset = x.size-features*groups
    if x.ndim != 1 or offset not in (len(layout),2*len(layout)):
        raise ValueError("Observation width differs from the camera/group layout")
    result = np.zeros((groups,5),dtype=x.dtype)
    result[:,1:] = x[offset:].reshape(groups,features)[:,:4]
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
    if len(x) in (2*len(layout)+4*groups,2*len(layout)+5*groups):
        ages=x[len(layout):2*len(layout)]
        ages[codes!=original]=0
    return x

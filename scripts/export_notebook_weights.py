"""Replacement export helper for the 20/56-input train (3) notebook networks.

In the notebook, call export_notebook_weights(q_net, data['meta'], cfg.output_dir,
data['obs'][:16]). No training cells or raw checkpoint loading are performed here.
"""
import copy
import json
from pathlib import Path


def training_reward_profile(meta):
    """Validate the objective separately from the neural observation contract."""
    import math
    version=meta.get('reward_version')
    if version is None:return None
    if version=='max_wait_v1':
        expected=dict(reward_version=version,max_wait_threshold_s=60.,max_wait_penalty_weight=1.,max_wait_penalty_curve='squared_excess')
    elif version=='mean_max_wait_v2':
        expected=dict(reward_version=version,max_wait_threshold_s=0.,max_wait_penalty_weight=1.,max_wait_penalty_curve='squared_wait',
                      mean_wait_penalty_weight=1.,mean_wait_population='active_vehicles_since_last_signal')
    elif version=='sum_max_wait_v3':
        expected=dict(reward_version=version,max_wait_threshold_s=0.,max_wait_penalty_weight=1.,max_wait_penalty_curve='squared_wait',
                      delay_population='camera_visible_stopped_vehicles',reward_discounting='continuous_rate_trace_v1')
    else:raise ValueError('Unsupported training reward profile')
    for key in (('max_wait_scale_s','mean_wait_scale_s') if version=='mean_max_wait_v2' else ('max_wait_scale_s',) if version=='sum_max_wait_v3' else ()):
        value=meta.get(key)
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
            raise ValueError('Training reward scale must be finite and positive: '+key)
        expected[key]=value
    if 'green_history_rule' in meta:expected['green_history_rule']='since_last_green_start'
    if any(meta.get(k)!=v or (isinstance(v,(int,float)) and isinstance(meta.get(k),bool)) for k,v in expected.items()):
        raise ValueError('Missing or incompatible training reward profile')
    return {k:meta[k] for k in expected}


def export_notebook_weights(model, metadata, output, observations):
    import numpy as np
    import torch
    import onnxruntime as ort
    model = copy.deepcopy(model).cpu().eval()
    separate = getattr(model,'camera_count',0) > 0
    timing = getattr(model,'camera_timing',False) if separate else False
    green_history = getattr(model,'green_history',False)
    late_selection = getattr(model,'late_selection',False)
    if hasattr(model, "obs_scale"):
        features, width = (6 if green_history else 5), len(model.obs_scale)
        names = ["queue_code", "phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s"]+(["time_since_green_s"] if green_history else [])
    elif hasattr(model, "obs_mean") and hasattr(model, "obs_std"):
        features, width = 14, len(model.obs_mean)
        names = ["queue_code", "visible_queue_m", "queued_vehicles", "camera_limit", "phase", "phase_age_s",
                 "red_age_s", "tr_remaining_s", "wait_count", "wait_min_s", "wait_max_s", "wait_median_s", "wait_mean_s", "density"]
    else:
        raise ValueError("Expected the notebook's obs_scale or obs_mean/obs_std inference network")
    groups = model.group_count if separate or green_history else width//features
    layout = [{'signal_id':i,'group':g} for i,g in zip(model.camera_ids,model.camera_groups)] if separate else []
    if separate:
        features = 5 if green_history else 4
        names = ([f"camera_{c['signal_id']}_queue_code" for c in layout] +
                 ([f"camera_{c['signal_id']}_queue_age_s" for c in layout] if timing else []) +
                 [f"group_{g+1}_{f}" for g in range(groups) for f in ('phase','phase_age_s','tr_remaining_s','tg_remaining_s')+(('time_since_green_s',) if green_history else ())])
    if width != (len(layout)*(2 if timing else 1)+groups*features if separate else groups*features) or not 2 <= groups <= 64:
        raise ValueError("Invalid notebook observation/group dimensions")
    samples = np.asarray(observations, dtype=np.float32)
    if samples.ndim != 2 or samples.shape[1] != width or not len(samples) or not np.isfinite(samples).all():
        raise ValueError("Supply raw observations with the same width as the trained network")
    meta = dict(metadata) if isinstance(metadata, dict) else {}
    if late_selection != (meta.get('controller_mode','committed_v1')=='late_green_v1'):
        raise ValueError('Model and dataset use different green-selection contracts')
    order = meta.setdefault("group_order", "free")
    if order not in ("free", "fixed") or (features in (4,5,6) and getattr(model,"fixed_order",False) != (order == "fixed")):
        raise ValueError("Dataset group order differs from the rule embedded in the network")
    if meta.get("group_count", groups) != groups or meta.get("features_per_group", features) != features:
        raise ValueError("Dataset metadata differs from the trained network's input layout")
    if separate and (meta.get('camera_layout') != layout or meta.get('feature_names') != names):
        raise ValueError("Camera mapping/order differs from the trained network")
    minimum = float(model.min_green_t.item())
    if features in (4,5,6):
        # Cover active requests and every safety lock, not just all-zero input
        # where all exported Q values except hold could be constant -1e9.
        count=9 if late_selection else 7
        probes = np.zeros((count,groups,5),dtype=np.float32)
        probes[:,:,0] = 2;probes[:,:,2] = minimum+2;probes[:,:,3:] = -1
        probes[:,0,1] = 2
        probes[1,:,0] = 0
        probes[2,0,4] = 4  # Tg.
        probes[3,0,1] = 1  # Yellow.
        probes[4,0,1] = 0;probes[4,-1,3] = 4  # All-red Tr.
        probes[5,0,2] = 0  # Minimum green (when positive).
        probes[6,-1,1] = -1;probes[6,-1,0] = 0  # Unused group.
        if late_selection:
            probes[7:,0,1]=0;probes[7:,:,3:]=-1;probes[7:,-1,3]=0
            probes[8,:,0]=0  # Empty clearance: deterministic fallback, no hold.
        if green_history:
            history=np.arange(count,dtype=np.float32)[:,None,None]*np.ones((1,groups,1),dtype=np.float32)*17
            probes=np.concatenate((probes,history),axis=2)
        if separate:
            codes=np.stack([probes[:,c['group'],0] for c in layout],axis=1)
            ages=np.arange(count,dtype=np.float32)[:,None]*np.ones((1,len(layout)),dtype=np.float32)*13
            probes = np.concatenate((codes,*([ages] if timing else []),probes[:,:,1:].reshape(count,(5 if green_history else 4)*groups)),axis=1)
        samples = np.concatenate((samples,probes.reshape(count,width)))
    if "min_green_s" in meta and not np.isclose(meta["min_green_s"], minimum):
        raise ValueError("Dataset minimum green differs from the timer embedded in the network")
    meta.update(schema=3, group_count=groups, obs_dim=width, act_dim=groups+1,
                hold_action=groups, features_per_group=features, min_green_seconds=minimum, min_green_s=minimum)
    if features == 14:
        meta.update(obs_mean=model.obs_mean.tolist(), obs_std=model.obs_std.tolist())
    else:
        meta["obs_scale"] = model.obs_scale.tolist()
    out = Path(output);out.mkdir(parents=True, exist_ok=True)
    pt, onnx = out/"traffic_policy.pt", out/"traffic_policy.onnx"
    keys = dict(tg="Tg_s", min_green="min_green_s", tr="Tr_s", yellow="yellow_s", max_red="max_red_s",
                decision_interval="decision_interval_s", camera_range="camera_range_m",
                short_limit="short_limit_m", moderate_limit="moderate_limit_m")
    config = None
    if all(key in meta for key in keys.values()):
        enabled = meta.setdefault("max_red_enabled",meta["max_red_s"]>0)
        if type(enabled) is not bool or enabled != (meta["max_red_s"]>0):
            raise ValueError("max_red_enabled must agree with max_red_s (0 disables forced switching)")
        config = dict(schema=1, algorithm="DuelingDQN", observation_schema="traffic_queue_cameras_v4" if late_selection and separate else "traffic_queue_class_v3" if late_selection else "traffic_queue_cameras_v3" if green_history and separate else "traffic_queue_class_v2" if green_history else "traffic_queue_cameras_v2" if timing else "traffic_queue_cameras_v1" if separate else "traffic_queue_class_v1" if features==5 else "traffic_v3",
                      group_count=groups, feature_names=names, layout="joint", action_mode="joint_hold_scores",
                      observation_input="observation", output="q_values", controller={key: meta[value] for key, value in keys.items()})
        config["controller"]["max_red_enabled"] = enabled
        config["controller"]["group_order"] = order
        config["controller"]["switch_penalty"] = meta.get('switch_penalty',.5)
        config['controller_mode']='late_green_v1' if late_selection else 'committed_v1'
        config['input_preprocessing']='signed_timers_v1' if late_selection else 'clamp_nonnegative_v1'
        simulation=meta.get('simulation')
        cleanup_keys=('remove_stopped_open_junctions','open_junction_timeout_s')
        if simulation is None and any(k in meta for k in cleanup_keys):simulation={k:meta.get(k) for k in cleanup_keys}
        if simulation is not None:
            if not isinstance(simulation,dict) or type(simulation.get(cleanup_keys[0])) is not bool:
                raise ValueError('Open-junction deletion must be boolean')
            timeout=simulation.get(cleanup_keys[1])
            if isinstance(timeout,bool) or not isinstance(timeout,(int,float)) or not np.isfinite(timeout) or not 1<=timeout<=3600:
                raise ValueError('Open-junction timeout must be 1-3600 seconds')
            config['simulation']={k:simulation[k] for k in cleanup_keys}
        profile=training_reward_profile(meta)
        if green_history and (profile is None or meta.get('green_history_rule')!='since_last_green_start'):raise ValueError('Missing maximum-wait reward/green-history metadata')
        if profile is not None:config['reward_profile']=profile
        if separate:
            config.update(camera_layout=layout,camera_count=len(layout),observation_size=width)
        limits = dict(tg=(0,120), min_green=(0,120), tr=(.1,120), yellow=(.1,30),
                      max_red=(0,3600), decision_interval=(.1,60), camera_range=(5,2000))
        for name, (low, high) in limits.items():
            value = config["controller"][name]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or not low <= value <= high:
                raise ValueError(f"Invalid {name} in deployment metadata")
        short, moderate, camera = (config["controller"][key] for key in ("short_limit", "moderate_limit", "camera_range"))
        if not 0 < short < moderate < camera or (enabled and (config["controller"]["max_red"]<5 or config["controller"]["max_red"] < config["controller"]["tr"]+minimum)):
            raise ValueError("Invalid camera cutoffs or maximum red in deployment metadata")
    example = torch.from_numpy(samples[:1])
    encoded = json.dumps(config, indent=2) if config else None
    torch.jit.trace(model, example).save(str(pt), _extra_files={"traffic_policy.json": encoded} if encoded else {})
    torch.onnx.export(model, example, str(onnx), input_names=["observation"], output_names=["q_values"],
                      dynamic_axes={"observation": {0: "batch"}, "q_values": {0: "batch"}}, opset_version=17, dynamo=False)
    if config:
        import onnx as onnx_lib
        graph = onnx_lib.load(str(onnx))
        for key, value in (("traffic.algorithm", "DuelingDQN"), ("traffic.policy", encoded)):
            tag = graph.metadata_props.add();tag.key=key;tag.value=value
        onnx_lib.checker.check_model(graph);onnx_lib.save(graph, str(onnx))
        for path in (pt, onnx):
            Path(str(path)+".json").write_text(encoded, encoding="utf-8")
    else:
        # Do not let an earlier export's sidecar supply invented calibration.
        for path in (pt, onnx):
            Path(str(path)+".json").unlink(missing_ok=True)
    (out/"model_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    options = ort.SessionOptions();options.intra_op_num_threads=options.inter_op_num_threads=1
    actual = ort.InferenceSession(str(onnx), sess_options=options, providers=["CPUExecutionProvider"]).run(None, {"observation": samples})[0]
    with torch.no_grad():
        expected = model(torch.from_numpy(samples)).numpy()
        scripted = torch.jit.load(str(pt)).eval()(torch.from_numpy(samples)).numpy()
    np.testing.assert_allclose(scripted, expected, atol=1e-5, rtol=1e-5)
    np.testing.assert_allclose(actual, expected, atol=1e-4, rtol=1e-4)
    return {"torchscript": str(pt), "onnx": str(onnx), "groups": groups, "inputs": width,
            "maximum_output_difference": float(np.abs(actual-expected).max())}

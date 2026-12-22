"""Add service constraints to existing Native exports without retraining."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import numpy as np
import torch
from group_selection_models import SelectionRule, SelectionScores, WrappedPolicy
from group_selection_rules import selection_mask, validate_selection_policy
from rl_policy_worker import Policy


def probes(cameras, groups, minimum):
    x = np.zeros((10, 2*cameras+5*groups), dtype=np.float32)
    x[:, :cameras] = 2
    x[:, cameras:2*cameras] = np.arange(10)[:, None]*19
    state = x[:, 2*cameras:].reshape(10, groups, 5)
    state[:, :, 1] = minimum+3
    state[:, :, 2:4] = -1
    state[:, :, 4] = np.arange(groups)[None, :]*7+30
    state[:, 0, 4] = 5
    state[:5, 0, 0] = 2
    state[1, 0, 3] = 2                 # Tg: hold only.
    state[2, 0, 0] = 1                 # Yellow: hold only.
    state[3, 0, 0] = 0; state[3, 0, 2] = 2  # Tr: hold only.
    state[4, 0, 1] = 0
    state[5:, 1, 2] = 0               # After-clearance selection.
    x[6, :cameras] = 0                 # Empty fallback.
    state[7, :, 4] = 300               # Startup/tied history.
    state[8, :, 4] += 1000             # Read raw ages beyond any neural cap.
    return x


def _rename(graph, names):
    for node in graph.node:
        for values in (node.input, node.output):
            for i, name in enumerate(values):
                values[i] = names.get(name, name)
    for collection in (graph.input, graph.output, graph.value_info, graph.initializer):
        for value in collection:
            value.name = names.get(value.name, value.name)


def wrap_existing(weights, output, mode='no_repeat', service_gap_s=60.):
    import onnx
    import onnxruntime as ort
    from onnx import compose, helper
    source = Policy(weights)
    policy = validate_selection_policy(dict(version=1, mode=mode, empty='reuse_if_only_demand',
        service_gap_s=service_gap_s), source.schema, source.timing.get('group_order', 'free'))
    if source.selection_policy is not None:
        raise ValueError('Use the original unwrapped weights for each alternative, rather than stacking service rules')
    if source.format not in ('.onnx', '.pt', '.pth', '.torchscript'):
        raise ValueError('Supply exported ONNX or TorchScript inference weights')
    destination = Path(output).resolve()
    if destination.exists() and any(destination.iterdir()):
        raise ValueError('Choose a new, empty output folder; original weights are never overwritten')
    config = copy.deepcopy(source.config)
    config['selection_policy'] = policy
    config['policy_wrapper'] = 'native-group-selection-v1'
    config['source_weights_sha256'] = hashlib.sha256(source.path.read_bytes()).hexdigest()
    encoded = json.dumps(config, indent=2)
    rule = SelectionRule(source.camera_layout, source.groups, source.timing['min_green'], policy).eval()
    samples = probes(len(source.camera_layout), source.groups, source.timing['min_green'])
    tensor = torch.from_numpy(samples)
    torch.set_num_threads(1)
    destination.mkdir(parents=True, exist_ok=True)
    final = destination/('traffic_policy.onnx' if source.format == '.onnx' else 'traffic_policy.pt')
    temporary = final.with_name('traffic_policy.tmp'+final.suffix)
    if source.format == '.onnx':
        base = onnx.load(source.path)
        if len(base.graph.input) != 1 or len(base.graph.output) != 1 or base.functions:
            raise ValueError('This wrapper requires one observation input and one Q-score output')
        if {(op.domain, op.version) for op in base.opset_import} != {('', 17)}:
            raise ValueError('Use the current Native opset-17 export for graph wrapping')
        base_input, base_output = base.graph.input[0].name, base.graph.output[0].name
        base = compose.add_prefix(base, 'base/')
        _rename(base.graph, {'base/'+base_input: base_input})
        graph_path = destination/'selection-rule.tmp.onnx'
        torch.onnx.export(SelectionScores(rule), (tensor[:1], torch.zeros(1, source.groups+1)), str(graph_path),
            input_names=['observation', 'base_scores'], output_names=['q_values'],
            dynamic_axes={name: {0: 'batch'} for name in ('observation', 'base_scores', 'q_values')},
            opset_version=17, dynamo=False)
        extra = compose.add_prefix(onnx.load(graph_path), 'service/')
        _rename(extra.graph, {'service/observation': base_input,
            'service/base_scores': 'base/'+base_output, 'service/q_values': base_output})
        graph = helper.make_graph([*base.graph.node, *extra.graph.node], 'native_group_selection',
            list(base.graph.input), list(extra.graph.output), [*base.graph.initializer, *extra.graph.initializer])
        model = helper.make_model(graph, opset_imports=list(base.opset_import),
            ir_version=max(base.ir_version, extra.ir_version))
        helper.set_model_props(model, {'traffic.algorithm': source.algorithm, 'traffic.policy': encoded})
        onnx.checker.check_model(model); onnx.save(model, temporary)
        graph_path.unlink()
        options = ort.SessionOptions(); options.intra_op_num_threads = options.inter_op_num_threads = 1
        session = ort.InferenceSession(str(temporary), sess_options=options, providers=['CPUExecutionProvider'])
        base_scores = source.model.run([base_output], {base_input: samples})[0]
        actual = session.run(None, {base_input: samples})[0]
        with torch.inference_mode():
            expected = SelectionScores(rule)(tensor, torch.from_numpy(base_scores)).numpy()
    else:
        wrapped = WrappedPolicy(source.model, rule).eval()
        torch.jit.trace(wrapped, tensor[:1]).save(str(temporary), _extra_files={'traffic_policy.json': encoded})
        with torch.inference_mode():
            expected = wrapped(tensor).numpy()
            actual = torch.jit.load(str(temporary)).eval()(tensor).numpy()
    np.testing.assert_allclose(actual, expected, rtol=1e-4, atol=1e-4)
    # Loading without a sidecar proves the rule and full calibration travel in
    # the weight itself. Verify actual requested actions, not just Q parity.
    deployed = Policy(temporary)
    from native_training_20261210 import CameraGroupQNetwork
    for observation, scores in zip(samples, expected):
        with torch.no_grad():
            native = CameraGroupQNetwork.compute_action_mask(rule, torch.from_numpy(observation[None])).numpy()[0]
        eligible = selection_mask(observation, native, source.camera_layout, source.groups, policy)
        action = int(np.where(eligible, scores, -np.inf).argmax())
        requests = deployed.predict(observation.tolist(), native.astype(int).tolist())
        assert requests == [int(action == group) for group in range(source.groups)]
    temporary.replace(final)
    Path(str(final)+'.json').write_text(encoded+'\n', encoding='utf-8')
    report = dict(weights=str(final), source=str(source.path), source_sha256=config['source_weights_sha256'],
        selection_policy=policy, groups=source.groups, cameras=len(source.camera_layout),
        maximum_output_difference=float(np.max(np.abs(actual-expected))), retrained=False)
    (destination/'wrapper_report.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    return report


def main(mode='no_repeat'):
    parser = argparse.ArgumentParser(description='Wrap existing Native weights with '+mode+'; no training is run.')
    parser.add_argument('weights', help='Original Native camera-v4 .onnx or TorchScript .pt')
    parser.add_argument('--output', required=True, help='New, empty folder for an independently loadable wrapped policy')
    parser.add_argument('--service-gap', type=float, default=60., help='Oldest-first service request threshold in seconds; safety stages still finish')
    args = parser.parse_args()
    print(json.dumps(wrap_existing(args.weights, args.output, mode, args.service_gap), indent=2))

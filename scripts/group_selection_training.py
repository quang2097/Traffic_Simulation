"""Independent Native training entry points; existing notebooks keep their rules."""
import argparse
from dataclasses import asdict, fields
import json
from pathlib import Path
import numpy as np
from native_training_20261210 import Config, NativeTrainer
from group_selection_models import SelectionQNetwork
from group_selection_rules import selection_mask, validate_selection_policy


class SelectionTrainer(NativeTrainer):
    def __init__(self, cfg, mode='no_repeat', service_gap_s=60., scalable=False):
        self.selection_policy = validate_selection_policy(dict(version=1, mode=mode,
            empty='reuse_if_only_demand', service_gap_s=service_gap_s), 'traffic_queue_cameras_v4', cfg.signals.group_order)
        self.scalable = bool(scalable)
        super().__init__(cfg)
        self.history.update(selection_policy=self.selection_policy, scalable_group_pooling=self.scalable)

    def validate_config(self):
        super().validate_config()
        if self.cfg.paths.dataset_dir:
            raise ValueError('These separate experiments collect fresh Native traffic. Leave dataset_dir empty; old datasets may contain actions forbidden by the new service rule.')

    def semantic_config(self):
        return {**super().semantic_config(), 'selection_policy': self.selection_policy,
                'scalable_group_pooling': self.scalable}

    def make_model(self, layout, groups):
        return SelectionQNetwork(layout, groups, self.cfg.signals, self.cfg.learning.hidden_width,
                                 self.selection_policy, self.scalable)

    def decision_mask(self, info):
        mask = selection_mask(info['observation'], info['action_mask'], info['camera_layout'],
                              info['group_count'], self.selection_policy)
        # The same restriction drives epsilon exploration, demonstrations,
        # replay, Bellman targets, validation and exported inference graphs.
        if hasattr(self, 'model'):
            import torch
            with torch.no_grad():
                tensor = torch.as_tensor(np.asarray(info['observation'])[None], dtype=torch.float32, device=self.device)
                expected = self.model.rule(tensor).cpu().numpy()[0]
            if not np.array_equal(mask, expected):
                raise ValueError('Training and exported service masks disagree')
        return mask


def load_config(filename):
    config = Config()
    raw = json.loads(Path(filename).read_text(encoding='utf-8'))
    if not isinstance(raw, dict) or set(raw)-set(vars(config)):
        raise ValueError('Configuration must contain only paths, signals, traffic, learning and evaluation sections')
    for section, values in raw.items():
        target = getattr(config, section)
        if not isinstance(values, dict) or set(values)-{f.name for f in fields(target)}:
            raise ValueError('Unknown setting in configuration section '+section)
        for key, value in values.items():
            setattr(target, key, value)
    return config


def main(mode='no_repeat', scalable=False):
    parser = argparse.ArgumentParser(description=(
        'Native shared-group DDQN with '+('linear group pooling and ' if scalable else '')+mode+
        '. All Tg/yellow/Tr times and physical rewards are retained.'))
    parser.add_argument('--config', help='JSON sections matching native_training_20261210.Config')
    parser.add_argument('--output', help='New experiment directory, or the original directory when resuming')
    parser.add_argument('--resume', default='', help='This exact variant\'s training_state.pt')
    parser.add_argument('--service-gap', type=float, default=60., help='Oldest-first: request service after this many seconds since last green start; safety timers still finish')
    parser.add_argument('--preflight-only', action='store_true', help='Validate files/layout and save initial state, without a training job')
    parser.add_argument('--write-config', help='Write all documented trainer defaults as JSON and exit')
    args = parser.parse_args()
    if args.write_config:
        destination = Path(args.write_config)
        if destination.exists():
            parser.error('--write-config destination already exists')
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(asdict(Config()), indent=2)+'\n', encoding='utf-8')
        print(destination)
        return
    if not args.config or not args.output:
        parser.error('--config and --output are required; see configs/group_selection_4_way.json')
    cfg = load_config(args.config)
    cfg.paths.output_dir, cfg.paths.resume_checkpoint = args.output, args.resume
    trainer = SelectionTrainer(cfg, mode, args.service_gap, scalable).prepare()
    if args.preflight_only:
        print('Preflight passed; no training run started.')
        return
    trainer.baselines()
    trainer.bootstrap()
    trainer.pretrain()
    trainer.train()
    print(json.dumps(trainer.finish(), indent=2))

"""Trainable/shared and deployment-only forms of the same service constraints."""
import torch
from torch import nn
from native_training_20261210 import CameraGroupQNetwork


class SelectionRule(nn.Module):
    def __init__(self, layout, groups, minimum, policy):
        super().__init__()
        self.camera_count, self.group_count = len(layout), groups
        self.min_green, self.fixed_order = float(minimum), False
        self.oldest_first = policy['mode'] == 'oldest_first'
        self.service_gap = float(policy['service_gap_s'])
        membership = torch.zeros(len(layout), groups)
        for i, camera in enumerate(layout):
            membership[i, camera['group']] = 1
        self.register_buffer('membership', membership)
        self.register_buffer('group_ids', torch.arange(groups))

    def forward(self, x):
        # Reuse the tested Native-equivalent eligibility computation. The rule
        # only removes choices from it; required Tg/yellow/Tr Holds survive.
        mask = CameraGroupQNetwork.compute_action_mask(self, x)
        c, g = self.camera_count, self.group_count
        state = x[:, 2*c:].reshape(-1, g, 5)
        phase, tr, tg, age = state[:, :, 0], state[:, :, 2], state[:, :, 3], state[:, :, 4]
        marker = (tr == 0) & (phase == 0)
        selecting = ~(phase == 2).any(1) & ~(phase == 1).any(1) & (marker.sum(1) == 1) & ~(tr > 0).any(1) & ~(tg >= 0).any(1)
        queued = (x[:, :c] > 0).to(x.dtype).matmul(self.membership) > 0
        candidates = mask[:, :-1] & queued & (phase == 0)
        active_age = torch.where(phase >= 0, age, torch.full_like(age, float('inf')))
        recent = (phase >= 0) & (active_age == active_age.amin(1, keepdim=True))
        exclude = selecting & (recent.sum(1) == 1) & (candidates & ~recent).any(1)
        requests = mask[:, :-1] & ~(exclude[:, None] & recent)
        hold = mask[:, -1:]
        if self.oldest_first:
            candidates = candidates & requests
            oldest = torch.where(candidates, age, torch.full_like(age, -1.)).amax(1, keepdim=True)
            due = candidates.any(1, keepdim=True) & (selecting[:, None] | (oldest >= self.service_gap))
            requests = requests & (~due | (candidates & (age == oldest)))
            hold = hold & ~due
        return torch.cat((requests, hold), 1)


class SelectionScores(nn.Module):
    """Append to an existing inference graph without changing learned weights."""
    def __init__(self, rule):
        super().__init__()
        self.rule = rule

    def forward(self, observation, base_scores):
        return base_scores.masked_fill(~self.rule(observation), -1e9)


class WrappedPolicy(nn.Module):
    def __init__(self, model, rule):
        super().__init__()
        self.model, self.selection = model, SelectionScores(rule)

    def forward(self, observation):
        return self.selection(observation, self.model(observation))


class SelectionQNetwork(CameraGroupQNetwork):
    def __init__(self, layout, groups, signals, width, policy, scalable=False):
        super().__init__(layout, groups, signals, width)
        self.rule = SelectionRule(layout, groups, signals.min_green_s, policy)
        self.selection_policy_contract = dict(policy)
        self.architecture_version = 'shared-linear-selection-v1' if scalable else 'shared-attention-selection-v1'
        self.scalable = bool(scalable)
        if self.scalable:
            # No G by G attention matrix or group-specific learned parameters.
            del self.query, self.key, self.value

    def group_context(self, tokens, active):
        if not self.scalable:
            return super().group_context(tokens, active)
        context = (tokens * active[:, :, None]).sum(1, keepdim=True) / active.sum(1, keepdim=True)[:, :, None].clamp_min(1)
        return context.expand_as(tokens)

    def forward(self, x):
        return super().forward(x).masked_fill(~self.rule(x), -1e9)

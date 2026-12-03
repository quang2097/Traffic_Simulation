# Reference inference class from train (3).ipynb; no notebook cells run.
import torch
from torch import nn

class TrafficQNetwork(nn.Module):

    def __init__(self, group_count: int=4, hidden_dim: int=128, min_green_s: float=5.0):
        super().__init__()
        self.group_count = group_count
        self.obs_dim = group_count * 5
        self.act_dim = group_count + 1
        self.register_buffer('min_green_t', torch.tensor(float(min_green_s), dtype=torch.float32))
        obs_scale = torch.tensor([3.0, 2.0, 60.0, 10.0, 10.0] * group_count, dtype=torch.float32)
        self.register_buffer('obs_scale', obs_scale)
        self.trunk = nn.Sequential(nn.Linear(self.obs_dim, hidden_dim), nn.LayerNorm(hidden_dim), nn.SiLU(), nn.Linear(hidden_dim, hidden_dim), nn.LayerNorm(hidden_dim), nn.SiLU())
        self.val_head = nn.Linear(hidden_dim, 1)
        self.adv_head = nn.Linear(hidden_dim, self.act_dim)

    def compute_action_mask(self, obs: torch.Tensor) -> torch.Tensor:
        g = obs.view(-1, self.group_count, 5)
        qc = torch.round(g[:, :, 0])
        ph = torch.round(g[:, :, 1])
        age = g[:, :, 2]
        tr = g[:, :, 3]
        tg = g[:, :, 4]
        any_yellow = (ph == 1).any(dim=-1, keepdim=True)
        any_tr = (tr > 0.0).any(dim=-1, keepdim=True)
        any_tg = (tg > 0.0).any(dim=-1, keepdim=True)
        immature_green = ((ph == 2) & (age < self.min_green_t)).any(dim=-1, keepdim=True)
        locked = any_yellow | any_tr | any_tg | immature_green
        can_switch = ~locked & (ph == 0) & (qc > 0)
        can_hold = torch.ones_like(locked, dtype=torch.bool)
        return torch.cat([can_switch, can_hold], dim=-1)

    def forward(self, obs: torch.Tensor, action_mask: torch.Tensor | None=None) -> torch.Tensor:
        x = torch.clamp(obs, min=0.0) / self.obs_scale
        h = self.trunk(x)
        v = self.val_head(h)
        a = self.adv_head(h)
        if action_mask is None:
            action_mask = self.compute_action_mask(obs)
        valid_f = action_mask.float()
        mean_a = (a * valid_f).sum(dim=-1, keepdim=True) / valid_f.sum(dim=-1, keepdim=True).clamp(min=1.0)
        q = v + (a - mean_a)
        return q.masked_fill(~action_mask, -1000000000.0)


class DeepTrafficQNetwork(TrafficQNetwork):
    """Three-layer scaled export used by traffic_policy (7).pt."""
    def __init__(self, group_count=4, hidden_dims=(256, 256, 128), min_green_s=5.0):
        super().__init__(group_count=group_count, hidden_dim=hidden_dims[-1], min_green_s=min_green_s)
        layers = []
        width = self.obs_dim
        for hidden in hidden_dims:
            layers += [nn.Linear(width, hidden), nn.LayerNorm(hidden), nn.SiLU()]
            width = hidden
        self.trunk = nn.Sequential(*layers)

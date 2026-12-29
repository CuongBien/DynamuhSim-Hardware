"""Gumbel Social Transformer (Huang et al., RA-L 2022) in one module without loops over people, for training and export.

Same layers as the authors: node embedding, masked multi-head attention between people, optional selector that lets
everybody attend to one neighbour or to nobody (sparse, the Gumbel part), masked LSTM, Gaussian steps fed back until the
horizon. crowdnav() gives the numbers of the authors' code to 1e-6, see check_benchmark.py. With real=True the decoder
predicts the change from the step before, so before training it is a constant-velocity model.
"""

import hashlib

import numpy as np
import torch
from torch import nn

OBSERVED, PREDICTED = 8, 12
CROWDNAV = "gst_updated/results/100-gumbel_social_transformer-faster_lstm-lr_0.001-init_temp_0.5-edge_head_0-ebd_64-snl_1-snh_8-seed_1000_rand/sj/checkpoint/epoch_100.pt"
CROWDNAV_SHA = "0f176bd724fdd3b16faeff02efdba43321e3a00719b277f05683711ad42657f2"


class Attention(nn.Module):
    """VanillaMultiheadAttention of the authors: weights are masked and normalised after the softmax."""

    def __init__(self, d, heads):
        super().__init__()
        self.d, self.heads = d, heads
        self.in_proj_weight, self.in_proj_bias = nn.Parameter(torch.empty(3 * d, d)), nn.Parameter(torch.zeros(3 * d))
        self.out_proj = nn.Linear(d, d)
        nn.init.xavier_uniform_(self.in_proj_weight)

    def split(self, x, k):
        w, b = self.in_proj_weight[k * self.d:(k + 1) * self.d], self.in_proj_bias[k * self.d:(k + 1) * self.d]
        y = nn.functional.linear(x, w, b)
        return y.reshape(*y.shape[:-1], self.heads, self.d // self.heads).transpose(-2, -3)

    def forward(self, query, key, mask):
        """query (..., T, d), key (..., S, d), mask (..., T, S). Returns the heads before the last projection too."""
        w = torch.softmax(self.split(query, 0) @ self.split(key, 1).transpose(-1, -2) * (self.d // self.heads) ** -.5, -1)
        w = w * mask.unsqueeze(-3)
        w = w / (w.sum(-1, keepdim=True) + 1e-10)
        heads = w @ self.split(key, 2)
        return self.out_proj(heads.transpose(-2, -3).flatten(-2)), heads


class Selector(nn.Module):
    """Which one neighbour matters to whom. The last choice is a ghost: nobody does."""

    def __init__(self, d, heads=4):
        super().__init__()
        self.embedding, self.norm, self.self_attn = nn.Linear(6, d), nn.LayerNorm(d), Attention(d, heads)
        self.linear1, self.linear2 = nn.Linear(d // heads, d // heads), nn.Linear(d // heads, 1)

    def forward(self, x, mask, position, tau):
        s, n, _ = x.shape
        neighbour, target = x[:, None].expand(s, n, n, 2), x[:, :, None].expand(s, n, n, 2)
        edge = torch.cat([neighbour, target, position[:, None] - position[:, :, None]], -1) * mask[..., None]
        ghost = torch.cat([torch.zeros_like(x), x, torch.zeros_like(x)], -1)[:, :, None]
        edge = self.norm(self.embedding(torch.cat([edge, ghost], 2)))
        open_ = torch.cat([mask, torch.ones_like(mask[:, :, :1])], 2)
        _, heads = self.self_attn(edge, edge, open_[:, :, None] * open_[..., None])
        score = self.linear2(torch.relu(self.linear1(heads))).squeeze(-1).mean(2)
        score = score.masked_fill(open_ < .5, -1e4)
        if tau is None:  # always the same graph for the same people
            return nn.functional.one_hot(score.argmax(-1), n + 1).to(x.dtype)
        noise = -torch.log(-torch.log(torch.rand_like(score).clamp(1e-10, 1 - 1e-7)))
        soft = torch.softmax((score + noise) / tau, -1)
        hard = nn.functional.one_hot(soft.argmax(-1), n + 1).to(x.dtype)
        return hard - soft.detach() + soft


class Gst(nn.Module):
    def __init__(self, d=64, heads=8, layers=1, sparse=False, real=True):
        """real: masked LSTM that waits through missing steps and a decoder that starts from constant velocity.
        Otherwise the variant of the CrowdNav weights."""
        super().__init__()
        self.d, self.real = d, real
        self.node_embedding, self.selector = nn.Linear(2, d), Selector(32) if sparse else None
        self.layers = nn.ModuleList(nn.ModuleDict({"self_attn": Attention(d, heads), "norm_node": nn.LayerNorm(d), "norm1_node": nn.LayerNorm(d),
                                                   "linear1": nn.Linear(d, 128), "linear2": nn.Linear(128, d)}) for _ in range(layers))
        self.lstm, self.hidden2pos = nn.LSTM(d, d), nn.Linear(d, 5)
        if real:
            nn.init.zeros_(self.hidden2pos.weight)
            self.hidden2pos.bias.data = torch.tensor([0., 0., -2.5, -2.5, 0.])

    def spatial(self, x, valid, position, tau):
        """x, position (S, N, 2), valid (S, N) to (S, N, d)."""
        mask = valid[:, :, None] * valid[:, None]
        if self.selector is not None:
            mask = self.selector(x, mask, position, tau) * valid[:, :, None]
        h = self.node_embedding(x)
        for layer in self.layers:
            h = layer["norm_node"](h) * valid[..., None]
            key = h if self.selector is None else torch.cat([h, torch.zeros_like(h[:, :1])], 1)
            h = h + layer["self_attn"](h, key, mask)[0]
            h = h + layer["linear2"](torch.relu(layer["linear1"](layer["norm1_node"](h))))
        return h

    def cell(self, x, state):
        net, (h, c) = self.lstm, state
        i, f, g, o = (x @ net.weight_ih_l0.T + net.bias_ih_l0 + h @ net.weight_hh_l0.T + net.bias_hh_l0).chunk(4, -1)
        c = torch.sigmoid(f) * c + torch.sigmoid(i) * torch.tanh(g)
        return torch.sigmoid(o) * torch.tanh(c), c

    def forward(self, position, seen, steps=PREDICTED, tau=None):
        """position (B, T, N, 2) in metres, seen (B, T, N) 1 or 0 to (B, steps, N, 5): step, log sigma x and y, correlation.

        A step counts only when both of its ends were seen. Positions of unseen steps are never read.
        """
        b, t, n, _ = position.shape
        position = position * seen[..., None]
        valid = torch.cat([seen[:, :1], seen[:, 1:] * seen[:, :-1]], 1)
        x = torch.cat([torch.zeros_like(position[:, :1]), position[:, 1:] - position[:, :-1]], 1) * valid[..., None]
        h = self.spatial(x.flatten(0, 1), valid.flatten(0, 1), position.flatten(0, 1), tau).reshape(b, t, -1, self.d)
        state = (torch.zeros_like(h[:, 0]),) * 2
        for k in range(t):
            now, new = valid[:, k, :, None], self.cell(h[:, k] * valid[:, k, :, None], state)
            state = tuple(a * now + z * (1 - now) for a, z in zip(new, state)) if self.real else new
        known, at, out = valid[:, -1], position[:, -1], []
        # The last two steps, or the last one alone, against the noise of the tracker.
        pair = valid[:, -2:] * valid[:, -1:]
        step = (x[:, -2:] * pair[..., None]).sum(1) / pair.sum(1).clamp_min(1)[..., None]
        for k in range(steps):
            if k:
                h = self.spatial(step, known, at, tau)
                new = self.cell(h * known[..., None], state)
                state = tuple(a * known[..., None] + z * (1 - known[..., None]) for a, z in zip(new, state))
            elif not self.real:
                state = tuple(z * known[..., None] for z in state)
            raw = self.hidden2pos(state[0])
            step = raw[..., :2] * known[..., None] + (step if self.real else 0.)
            at = at + step * known[..., None]
            out.append(torch.cat([step if self.real else raw[..., :2], raw[..., 2:]], -1))
        return torch.stack(out, 1)


def crowdnav(checkout):
    """The authors' network trained on 20 simulated people with random speeds, loaded without running any code of the file."""
    path = checkout / CROWDNAV
    if hashlib.sha256(path.read_bytes()).hexdigest() != CROWDNAV_SHA:
        raise ValueError(f"Expected {path} of commit 3907731")
    import numpy.core.multiarray as multiarray

    kinds = [(multiarray.scalar, "numpy.core.multiarray.scalar"), np.dtype, type(np.dtype("float64")), type(np.dtype("float32"))]
    with torch.serialization.safe_globals(kinds):
        weights = torch.load(path, map_location="cpu", weights_only=True)["model_state_dict"]
    net = Gst(real=False)
    net.load_state_dict({k.replace("gumbel_social_transformer.node_encoder_layers", "layers").replace("gumbel_social_transformer.", ""): v
                         for k, v in weights.items()}, strict=True)
    return net.eval()

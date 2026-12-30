"""The original JMID (Samavi et al., SICNav-Diffusion, arXiv 2503.08858, MIT licence) on the windows of eth_benchmark.py.

    jmid_original.py fetch    FOLDER                      the authors' code, their published weights and the ETH training split
    jmid_original.py zeroshot FOLDER                      published weights as they are, 2 s ahead
    jmid_original.py prepare  FOLDER                      training examples, made by the authors' own code
    jmid_original.py check    FOLDER                      our faster training step gives the numbers of the authors' step
    jmid_original.py train    FOLDER [--keep DIR]         their ETH configuration, 500 epochs, goes on where it stopped
    jmid_original.py eth      FOLDER --weights FILE       the usual 4.8 s ahead, next to published numbers

The authors published weights trained on JRDB and on simulation: 0.25 s steps, 1.25 s seen, 2 s ahead. They name the weights for
ETH/UCY in their README but did not publish them, so a comparison at 4.8 s needs the training. Made for Colab, needs no ROS.
"""

import argparse
import collections
import collections.abc
import contextlib
import hashlib
import io
import json
import multiprocessing
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import urllib.request

import numpy as np
import torch

import eth_benchmark as bench

collections.Sequence = collections.abc.Sequence  # their code is for Python 3.8

CODE = ("https://github.com/sepsamavi/safe-interactive-crowdnav", "c702fb8ac9ba6439ca61da7dde68b8524bbc6a1f")
WEIGHTS = {  # name: (file, SHA-256, everybody in one attention)
    "original JMID, JRDB": ("jrdb_bev_0_25_multi_class_epoch16.pt",
                            "acd756285291e4911dfb950e5ca10800865c6e38fa53b1c5c394f6fdc05544e4", True),
    "original JMID, simulation": ("sim_inference_checkpoints/sim_gen_sicnav_p_midjp_cvg_epoch121.pt",
                                  "4b52475f73380368acf8965fd1bdae17e03c898da077aa5c76a09feb5e8dea3f", True),
    "original iMID, simulation": ("sim_inference_checkpoints/sim_gen_sicnav_p_mid_cvg_epoch169.pt",
                                  "f0f6544cb53bcc2fda04cd5762755f1f7806e0141f2ff9b16444cd8c3f5832e3", False)}
SPLIT = "https://raw.githubusercontent.com/abduallahmohamed/Social-STGCNN/333d3a57b4d2705e129b21aefefa09c79b2b9ae1/datasets/eth/train/"
SPLIT_FILES = {"biwi_hotel_train.txt": 117490, "crowds_zara01_train.txt": 171116, "crowds_zara02_train.txt": 306018,
               "crowds_zara03_train.txt": 146945, "students001_train.txt": 738442, "students003_train.txt": 629898,
               "uni_examples_train.txt": 89740}
CONFIG = "ddim_jp_p3_bs64_lr0001_eth.yaml"
DEVICE = "cuda" if torch.cuda.is_available() else "cpu"
PED = "PEDESTRIAN"
PUBLISHED = {  # paper copy of ETH, 20 samples, from the paper named: ADE, FDE of the best sample, and of the best joint sample
    "JMID, DDIM 2 steps (arXiv 2503.08858)": (0.59, 1.00, 0.61, 1.05), "JMID, DDPM 100 steps (same)": (0.53, 0.91, 0.54, 0.93),
    "iMID, DDIM 2 steps (same)": (0.63, 1.02, 0.66, 1.13), "Trajectron++ (same)": (0.53, 0.92, 0.59, 1.09),
    "AgentFormer (same)": (0.45, 0.75, 0.48, 0.79)}


# The authors' code

def fetch(folder):
    bench.download(folder)
    repo = folder / "original"
    if not (repo / ".git").is_dir():
        subprocess.run(["git", "clone", "--quiet", CODE[0], str(repo)], check=True)
    subprocess.run(["git", "-C", str(repo), "checkout", "--quiet", CODE[1]], check=True)
    for file, digest, _ in WEIGHTS.values():
        found = hashlib.sha256((mid(folder) / "checkpoints" / file).read_bytes()).hexdigest()
        if found != digest:
            raise ValueError(f"{file}: SHA-256 {found}, expected {digest}")
    raw = mid(folder) / "raw_data/eth/train"
    raw.mkdir(parents=True, exist_ok=True)
    for name, size in SPLIT_FILES.items():
        if not (raw / name).is_file() or (raw / name).stat().st_size != size:
            with urllib.request.urlopen(SPLIT + name, timeout=120) as reply:
                (raw / name).write_bytes(reply.read())
        if (raw / name).stat().st_size != size:
            raise ValueError(f"{name} is incomplete")
    print("original JMID ready in", repo)


def mid(folder):
    return folder / "original/sicnav_diffusion/JMID/MID"


@contextlib.contextmanager
def inside(folder, quiet=True):
    """Their code imports from, and writes to, the current directory."""
    before = os.getcwd()
    os.chdir(folder)
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))
    os.environ.setdefault("MPLBACKEND", "Agg")
    try:
        with contextlib.redirect_stdout(io.StringIO() if quiet else sys.stdout), contextlib.redirect_stderr(io.StringIO() if quiet else sys.stderr):
            yield
    finally:
        os.chdir(before)


def environment(types, dt):
    from environment import Environment
    from process_data import standardization_all_class

    env = Environment(node_type_list=types, standardization={t: standardization_all_class[t] for t in types}, dt=dt)
    env.attention_radius = {(a, b): 3.0 for a in env.NodeType for b in env.NodeType}
    return env


def network(folder, env, history, horizon, weights=None, joint=True):
    """Their encoder and diffusion network. weights: a checkpoint of theirs, or None for a new one."""
    import yaml
    from easydict import EasyDict

    from mid import MID

    here = mid(folder).resolve()
    config = EasyDict(yaml.safe_load((here.parent / "test_time_configs/mid_jp.yaml").read_text()))
    config.update(maximum_history_length=history - 1, prediction_horizon=horizon, eval_mode=weights is not None, load_chkpt="None",
                  diffnet="JointPredictionTransformerConcatLinear" if joint else "TransformerConcatLinear")
    load = torch.load
    with tempfile.TemporaryDirectory() as scratch:
        config.model_path = str(weights or Path(scratch) / "new.pt")
        if weights is None:
            torch.save({"encoder": torch.nn.ModuleDict()}, config.model_path)
        torch.load = lambda *a, **k: load(*a, **{**k, "weights_only": False})  # old files of whole modules, checked by SHA-256
        try:
            agent = MID(config, init_env=env, num_history=history, prediction_horizon=horizon, sicnav_inference=True)
        finally:
            torch.load = load
    return agent


# The same network, computed for many groups of people at once

def latents(agent, x, first, around, edge, train):
    """encode of their MultimodalGenerativeCVAE. x: N x T x 6, first: missing steps, around: sum over the neighbours, edge: N."""
    model = agent.encoder.node_models_dict[PED]
    keep = model.hyperparams["rnn_kwargs"]["dropout_keep_prob"]
    n, steps, _ = x.shape
    at = (torch.arange(steps, device=x.device)[None] + first[:, None]).clamp(max=steps - 1)
    last = steps - 1 - first

    def run(name, sequence):  # their loop packs x[first:]; here the sequence moves to the front and the rest is not used
        out, _ = model.node_modules[name](sequence.gather(1, at[..., None].expand(-1, -1, sequence.shape[2])))
        return torch.nn.functional.dropout(out[torch.arange(n, device=x.device), last], 1 - keep, train)
    own = run(PED + "/node_history_encoder", x)
    edges = []
    for edge_type in model.edge_types:
        name = "->".join(t.name for t in edge_type)
        people = edge_type[1].name == PED  # no bicycles and no robots in this recording: their part is an empty neighbourhood
        states = around if people else torch.zeros_like(around)
        size = model.node_modules[name + "/edge_encoder"].input_size - x.shape[2]
        out = run(name + "/edge_encoder", torch.cat([states[..., :size], x], -1))
        edges.append(out * (edge if people else torch.zeros_like(edge))[:, None])
    both, _ = model.node_modules[PED + "/edge_influence_encoder"](torch.stack(edges, 1), own)
    both = torch.nn.functional.dropout(both, 1 - keep, train)
    return torch.cat([both, own], 1)


def denoise(net, x, context, beta, real):
    """forward of their (Joint)TransformerConcatLinear for B groups of up to A people. x: B x A x T x 2, real: B x A.
    They put all groups of a batch in one attention with a block mask of (B A T)^2. This is the same sum without the zeros."""
    b, a, t, _ = x.shape
    beta = beta.reshape(b * a, 1, 1)
    condition = torch.cat([beta, beta.sin(), beta.cos(), context.reshape(b * a, 1, -1)], -1)
    h = net.pos_emb(net.concat1(condition, x.reshape(b * a, t, 2)).permute(1, 0, 2)).permute(1, 0, 2)
    h = h.reshape(b, a * t, -1).transpose(0, 1)
    hidden = None if real.all() else ~real.repeat_interleave(t, 1)
    h = net.transformer_encoder(h, src_key_padding_mask=hidden).transpose(0, 1).reshape(b * a, t, -1)
    return net.linear(condition, net.concat4(condition, net.concat3(condition, h))).reshape(b, a, t, 2)


def pad(values, sizes):
    """People one after another to B x A x ..., and who is real."""
    real = torch.arange(int(sizes.max()), device=values.device)[None] < sizes[:, None]
    out = values.new_zeros(*real.shape, *values.shape[1:])
    out[real] = values
    return out, real


def by_size(sizes):
    """People of groups of similar size, so that couples are not filled up to the largest crowd: (indices, sizes) of each part."""
    owner = torch.repeat_interleave(sizes, sizes)
    parts, low = [], 0
    for high in (1, 2, 4, 8, 16, int(sizes.max())):
        if high > low:
            people = ((owner > low) & (owner <= high)).nonzero()[:, 0]
            if len(people):
                parts.append((people, sizes[(sizes > low) & (sizes <= high)]))
            low = high
    return parts


def denoise_all(net, x, context, beta, parts):
    """x: people x T x 2, all groups one after another."""
    out = torch.empty_like(x)
    for people, sizes in parts:
        many, real = pad(x[people], sizes)
        out[people] = denoise(net, many, pad(context[people], sizes)[0], pad(beta[people], sizes)[0], real)[real].to(x.dtype)
    return out


@torch.no_grad()
def sample(agent, context, sizes, horizon, n, seed, steps=2):
    """n samples of velocity, n x N x T x 2, by DDIM as in their DiffusionTraj.sample. Groups are independent, samples too."""
    net, plan = agent.model.vel_predictor.net, agent.model.vel_predictor.var_sched
    generator = torch.Generator(context.device).manual_seed(seed)
    people, out = len(context), []
    most = max(1, 3000 // people)
    for begin in range(0, n, most):
        m = min(most, n - begin)
        x = torch.randn(m * people, horizon, 2, device=context.device, generator=generator)
        c, parts = context.repeat(m, 1), by_size(sizes.repeat(m))
        stride = plan.num_steps // steps
        for t in range(plan.num_steps, 0, -stride):
            now, after = plan.alpha_bars[t], plan.alpha_bars[t - stride]
            noise = denoise_all(net, x, c, plan.betas[t].expand(len(x)), parts)
            x = after.sqrt() * (x - noise * (1 - now).sqrt()) / now.sqrt() + (1 - after).sqrt() * noise
        out.append(x.reshape(m, people, horizon, 2))
    return torch.cat(out)


# Forecasts

class Original:
    """A checkpoint of the original as a model of eth_benchmark. As in their evaluation, everybody gets an own scene: the people
    within 3 m, and only the forecast of its centre counts. ours to them: 8 positions every 0.4 s, or the last 1.25 s every 0.25 s."""

    environments, last = {}, (None, None)  # shared by checkpoints that see the same things

    def __init__(self, folder, weights, joint=True, history=8, horizon=12, dt=0.4):
        self.folder, self.history, self.horizon, self.dt, self.joint = folder, history, horizon, dt, joint
        with inside(mid(folder)):
            load = torch.load(weights, map_location="cpu", weights_only=False)
            types = sorted({t for k in load["encoder"].keys() for t in k.split("/")[0].split("->")}, key=[PED, "BICYCLE", "JRDB_ROBOT"].index)
            self.env = self.environments.setdefault((*types, dt), None) or environment(types, dt)
            self.environments[(*types, dt)] = self.env
            self.agent = network(folder, self.env, history, horizon, weights, joint)
        self.agent.model.eval()
        self.calls = 0

    def past(self, h, exact):
        if exact is not None:
            return exact
        if self.dt == bench.DT:
            return h[:, -self.history:]
        step = h.shape[1] - 1 + np.arange(1 - self.history, 1) * self.dt / bench.DT
        low = np.floor(step).astype(int).clip(0, h.shape[1] - 2)
        u = (step - low)[None, :, None]
        return h[:, low] * (1 - u) + h[:, low + 1] * u

    def batch(self, h, exact):
        """Their own preprocessing. The people of each scene, and what the encoder needs of them."""
        import pandas as pd
        from dataset.preprocessing import collate, get_node_timestep_data, get_scenes_in_att_rad
        from environment import Node, Scene, derivative_of

        x, t = self.past(h, exact), self.history - 1
        scene = Scene(timesteps=t + 1, dt=self.dt, name="eth")
        columns = pd.MultiIndex.from_product([["position", "velocity", "acceleration"], ["x", "y"]])
        for i, p in enumerate(x):
            v = [derivative_of(p[:, j], self.dt) for j in (0, 1)]
            a = [derivative_of(w, self.dt) for w in v]
            node = Node(node_type=self.env.NodeType.PEDESTRIAN, node_id=str(i),
                        data=pd.DataFrame(np.column_stack([p, *v, *a]), columns=columns))
            node.first_timestep = np.int64(0)
            scene.nodes.append(node)
        hyper, edges = self.agent.hyperparams, [e for e in self.env.get_edge_types() if e[0].name == PED]
        scenes, _ = get_scenes_in_att_rad(env=self.env, scene=scene, t=np.array([t]), node_type=PED, state=hyper["state"],
                                          pred_state=hyper["pred_state"], edge_types=edges, min_ht=t, max_ht=t, min_ft=0, max_ft=0,
                                          hyperparams=hyper, gen_one_scene_per_node=True)
        items, groups = [], []
        for s in scenes:
            graph = s.get_scene_graph(t, self.env.attention_radius, hyper["edge_addition_filter"], hyper["edge_removal_filter"])
            groups.append([int(node.id) for node in s.nodes])
            items += [get_node_timestep_data(self.env, s, t, node, hyper["state"], hyper["pred_state"], edges, t, 0, hyper, scene_graph=graph)
                      for node in s.nodes]
        return collate(items), groups

    def __call__(self, h, ids, rng, exact=None):
        from models.encoders.model_utils import ModeKeys

        self.calls += 1
        with inside(mid(self.folder)), torch.no_grad(), warnings_off():
            key = (id(self.env), self.history, h.tobytes())
            if Original.last[0] != key:
                with once_per_step():
                    Original.last = key, self.batch(h, exact)
            batch, groups = Original.last[1]
            context = self.agent.model.encode(ModeKeys.PREDICT, batch, PED)
            order = np.concatenate(groups)
            sizes = torch.tensor([len(g) for g in groups] if self.joint else [1] * len(order), device=context.device)
            v = sample(self.agent, context, sizes, self.horizon, bench.K + bench.DRAWS, self.calls)
        paths = h[order, -1][None, :, None] + v.double().cpu().numpy().cumsum(2) * self.dt
        first = np.cumsum([0, *map(len, groups)])
        self.scenes = [(g, paths[:bench.K, i:i + len(g)]) for g, i in zip(groups, first)]
        centre = paths[:, first[:-1]]
        many = centre[bench.K:]
        return many.mean(0), centre[:bench.K], many, bench.spread(many)


@contextlib.contextmanager
def warnings_off():
    import warnings

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        yield


def steps_of_0_4_s(paths, now, dt, count):
    """Paths every dt at 0.4, 0.8, ... s, on straight lines. now: positions at 0 s, N x 2."""
    paths = np.concatenate([np.broadcast_to(now[:, None], (*paths.shape[:-2], 1, 2)), paths], -2)
    step = np.arange(1, count + 1) * bench.DT / dt
    low = np.minimum(np.floor(step + 1e-9).astype(int), paths.shape[-2] - 2)
    u = (step - low)[:, None]
    return paths[..., low, :] * (1 - u) + paths[..., low + 1, :] * u


def nearby(scenes, truth):
    """Joint errors as the authors score them: the mean error of everybody within 3 m of a person, in the best common sample."""
    ade, fde, meet = [], [], []
    for group, few in scenes:
        e = np.linalg.norm(few - truth[group], axis=-1)
        ade.append(e.mean((1, 2)).min())
        fde.append(e[:, :, -1].mean(1).min())
        meet.append(bench.meets(few)[0])
    return {"SADE20": np.array(ade), "SFDE20": np.array(fde), "meets_somebody_near": np.array(meet)}


def compare(found, others, originals, ahead):
    """Every model on every window of bench.windows(). The groups within 3 m come from the authors' code and are the same for all.
    A window may go on with the last 0.7 s at 10 Hz for our networks and the last 1.25 s every 0.25 s for the originals."""
    out = {n: [] for n in [*others, *originals]}
    facts = {"block": [], "people": [], "person": []}
    rngs = {n: np.random.default_rng(0) for n in out}
    begin = said = time.time()
    work = np.cumsum([len(w[1])**2 for w in found])  # a crowd takes far longer than a couple
    for k, (start, ids, x, *more) in enumerate(found):
        near, quarter = more or (None, None)
        h, truth = x[:, :bench.SEEN], x[:, bench.SEEN:][:, :ahead]
        facts["block"] += [int(start // bench.BLOCK_S)] * len(ids)
        facts["people"] += [len(ids)] * len(ids)
        facts["person"] += ids
        groups = None
        for name, model in {**originals, **others}.items():
            mean, few, many, cov = model(h, ids, rngs[name], quarter if name in originals else near)
            if name in originals:
                if model.dt != bench.DT:
                    mean, few, many = (steps_of_0_4_s(p, h[:, -1], model.dt, ahead) for p in (mean, few, many))
                    cov = bench.spread(many)
                    scenes = [(g, steps_of_0_4_s(p, h[g, -1], model.dt, ahead)) for g, p in model.scenes]
                else:
                    scenes = model.scenes
                groups = groups or [g for g, _ in scenes]
            else:
                mean, few, many, cov = mean[:, :ahead], few[:, :, :ahead], many[:, :, :ahead], cov[:, :ahead]
                scenes = [(g, few[:, g]) for g in groups]
            out[name].append({**bench.score((mean, few, many, cov), truth), **nearby(scenes, truth)})
        if time.time() - said > 60:
            said = time.time()
            print(f"  {k + 1}/{len(found)} windows, about {(said - begin) * (work[-1] / work[k] - 1) / 60:.1f} min left", flush=True)
    data = {n: {m: np.concatenate([np.asarray(s[m], float) for s in rows]) for m in rows[0]} for n, rows in out.items()}
    return data, {k: np.array(v) for k, v in facts.items()}


def summary(data, facts, use=None):
    use = np.ones(len(facts["block"]), bool) if use is None else use
    block = facts["block"][use]
    return {"n": int(use.sum()), "persons": len(set(facts["person"][use])),
            "rows": {n: {m: bench.interval(v[use], block) for m, v in d.items()} for n, d in data.items()},
            "jmid_minus": {n: {m: bench.interval(data["jmid"][m][use], block, v[use]) for m, v in d.items()} for n, d in data.items() if n != "jmid"}}


def networks(models):
    return {n: m for n, m in bench.networks(models).items() if n in ("constant velocity", "near_far", "jmid")}


def show(title, result, measures=("ADE", "FDE", "minADE20", "minFDE20", "SADE20", "SFDE20", "miss_2m", "meets_somebody_near", "NLL", "inside_80")):
    print(f"\n{title}: {result['n']} forecasts of {result['persons']} people\n{'':34}" + "".join(f"{m[:13]:>14}" for m in measures))
    for name, row in result["rows"].items():
        print(f"{name:34}" + "".join(f"{row[m][0]:14.3f}" for m in measures))


def published(folder, names=tuple(WEIGHTS)):
    return {n: Original(folder, mid(folder).resolve() / "checkpoints" / WEIGHTS[n][0], WEIGHTS[n][2], 6, 8, 0.25) for n in names}


def zeroshot(folder, models, limit=None):
    """Nobody here learned from the scene ETH. True speed, 2 s ahead because the published weights see no further."""
    data, facts = compare(bench.windows(bench.rows(folder, "real"))[:limit], networks(models), published(folder), 5)
    result = summary(data, facts)
    show("true speed, 2 s ahead", result)
    (folder / "original-zeroshot.json").write_text(json.dumps(result, indent=1))
    return result


def eth(folder, models, weights, limit=None):
    """The usual setting, 3.2 s seen and 4.8 s ahead, with an original trained by train()."""
    note = json.loads(Path(str(weights) + ".json").read_text()) if Path(str(weights) + ".json").is_file() else {}
    result = {"weights": note, "published": PUBLISHED}
    name = "original JMID, trained here"
    for copy in ("paper", "real"):
        data, facts = compare(bench.windows(bench.rows(folder, copy))[:limit], networks(models), {name: Original(folder, weights)}, 12)
        result[copy] = summary(data, facts)
        show(f"{copy} copy, 4.8 s ahead", result[copy])
    print("\npublished for the paper copy:")
    for paper, v in PUBLISHED.items():
        print(f"{paper:42} minADE {v[0]:.2f}  minFDE {v[1]:.2f}  SADE {v[2]:.2f}  SFDE {v[3]:.2f}")
    (folder / "original-eth.json").write_text(json.dumps(result, indent=1))
    return result


# Training

def training_env(folder):
    """Their process_data.py on the training split. It also stores 24 turned copies of every scene, which joint training never uses."""
    import dill

    path = mid(folder) / "processed_data/eth_train.pkl"
    with inside(mid(folder)):
        if not path.is_file():
            import process_data

            process_data.augment_scene = lambda scene, angle: None
            before, sys.argv = sys.argv, ["process_data.py", "--desired_sources", "eth", "--splits", "train"]
            try:
                process_data.main()
            finally:
                sys.argv = before
        with open("processed_data/eth_train.pkl", "rb") as handle:
            return dill.load(handle)


def their_dataset(folder, env):
    from dataset import EnvironmentDataset
    from utils.trajectron_hypers import get_traj_hypers

    hyper = get_traj_hypers()
    hyper.update(maximum_history_length=7, prediction_horizon=12)
    index = mid(folder).resolve() / "processed_data/eth_train_index.pkl"
    whole = EnvironmentDataset(env, hyper["state"], hyper["pred_state"], scene_freq_mult=False, node_freq_mult=False, hyperparams=hyper,
                               min_history_timesteps=1, min_future_timesteps=12, return_robot=True, is_joint_pred=True,
                               regenerate_index=not index.is_file(), index_path=str(index))
    return next(iter(whole))


@contextlib.contextmanager
def once_per_step():
    """Their code lists the people of a scene, and builds its graph, again for every person. Keep the last few answers."""
    from environment import Scene

    def keep(slow):
        recent = collections.OrderedDict()

        def cached(self, timestep, *rest, **more):
            key = (id(self), *np.atleast_1d(timestep).tolist(), *(str(v) for v in more.values()))
            if key not in recent:
                recent[key] = (self, slow(self, timestep, *rest, **more))  # holds the scene, so its id stays its own
                if len(recent) > 8:
                    recent.popitem(last=False)
            return recent[key][1]
        return cached
    before = Scene.get_scene_graph, Scene.present_nodes
    Scene.get_scene_graph, Scene.present_nodes = map(keep, before)
    try:
        yield
    finally:
        Scene.get_scene_graph, Scene.present_nodes = before


STD = np.array([3.0, 3.0, 2.0, 2.0, 1.0, 1.0])  # 3 m for positions relative to a person, 2 m/s, 1 m/s2


def pack(item, target):
    """One example of theirs as plain arrays. unseen counts neighbours without a position at a step: they stand at (0, 0) there."""
    first, x, y, x_st, _, around, edge, *_ = item
    now = x[:, -1].numpy()
    total, unseen = np.zeros((len(x), 8, 6), np.float32), np.zeros((len(x), 8), np.float32)
    (states,), (edges,) = around.values(), edge.values()
    for i, neighbours in enumerate(states):
        for s in neighbours:
            total[i] += s.numpy()
            unseen[i] += (np.abs(s.numpy() * STD + now[i]) < 2e-4).all(1)
    value = [min(float(e.sum()), 1.0) for e in edges]
    return (np.asarray(first, np.int64).reshape(-1), np.nan_to_num(x_st.numpy()), y.numpy(), total, unseen, np.array(value, np.float32),
            np.repeat(target[None], len(x), 0).astype(np.float32))


_shared = {}


def _pack_many(chunk):
    dataset = _shared["dataset"]
    with warnings_off(), once_per_step():
        return [pack(dataset[i], dataset.index[i][0].nodes[0].get(np.array([dataset.index[i][1]] * 2), {"position": ["x", "y"]})[0]) for i in chunk]


def examples_file(folder, limit):
    return folder / ("original-train.npz" if limit is None else f"original-train-first-{limit}.npz")


def prepare(folder, limit=None):
    path = examples_file(folder, limit)
    if path.is_file():
        print("already there:", path)
        return
    begin = time.time()
    env = training_env(folder)
    print("the authors' code lists the examples, some minutes", flush=True)
    with inside(mid(folder)), once_per_step():
        _shared["dataset"] = dataset = their_dataset(folder, env)
    print(f"  {len(dataset)} examples listed, {time.time() - begin:.0f} s", flush=True)
    n = min(len(dataset), limit or len(dataset))
    chunks, said, items = [range(i, min(i + 200, n)) for i in range(0, n, 200)], 0, []
    with multiprocessing.get_context("fork").Pool(min(len(os.sched_getaffinity(0)), 4)) as pool:
        for part in pool.imap(_pack_many, chunks):
            items += part
            if time.time() - said > 20:
                said = time.time()
                print(f"  {len(items)}/{n} examples, {said - begin:.0f} s", flush=True)
    names = ("first", "x", "y", "around", "unseen", "edge", "centre")
    np.savez(path, sizes=[len(i[0]) for i in items], **{k: np.concatenate([i[j] for i in items]) for j, k in enumerate(names)})
    print(n, "examples in", f"{time.time() - begin:.0f} s")


class Examples:
    """All examples on the GPU. Turning by a multiple of 15 degrees around the first person is what their augment_scene does."""

    def __init__(self, folder, limit=None):
        data = np.load(examples_file(folder, limit))
        self.data = {k: torch.from_numpy(data[k]).to(DEVICE) for k in data.files}
        self.begin = torch.cat([self.data["sizes"].new_zeros(1), self.data["sizes"].cumsum(0)])

    def __len__(self):
        return len(self.data["sizes"])

    def batch(self, which, angle):
        d, sizes = self.data, self.data["sizes"][which]
        people = torch.repeat_interleave(self.begin[which] - torch.cat([sizes.new_zeros(1), sizes.cumsum(0)[:-1]]), sizes)
        people = people + torch.arange(len(people), device=people.device)
        a = torch.repeat_interleave(angle, sizes)
        turn = torch.stack([torch.stack([a.cos(), -a.sin()], -1), torch.stack([a.sin(), a.cos()], -1)], -2)

        def turned(v):
            n, t, c = v.shape
            return torch.einsum("nij,ntkj->ntki", turn, v.reshape(n, t, c // 2, 2)).reshape(n, t, c)
        around, centre = turned(d["around"][people]), d["centre"][people]
        shift = centre - torch.einsum("nij,nj->ni", turn, centre)
        around[..., :2] -= d["unseen"][people][..., None] * shift[:, None] / 3.0
        return turned(d["x"][people]), d["first"][people], around, d["edge"][people], turned(d["y"][people]), sizes


def loss_of(agent, batch, t=None, noise=None, train=True):
    """get_loss of their DiffusionTraj: every person has an own diffusion step, the mean is over real people."""
    x, first, around, edge, y, sizes = batch
    plan = agent.model.vel_predictor.var_sched
    context = latents(agent, x, first, around, edge, train)
    t = torch.randint(1, plan.num_steps + 1, (len(y),), device=y.device) if t is None else t
    noise = torch.randn_like(y) if noise is None else noise
    bar = plan.alpha_bars.to(y.device)[t][:, None, None]
    guess = denoise_all(agent.model.vel_predictor.net, bar.sqrt() * y + (1 - bar).sqrt() * noise, context, plan.betas.to(y.device)[t], by_size(sizes))
    return ((guess - noise)**2).mean()


def new_agent(folder, seed=0):
    import random

    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    with inside(mid(folder)):
        return network(folder, environment([PED], 0.4), 8, 12)


def parameters(agent):
    """The two groups of their optimiser: the encoder and everything else, without counting anything twice."""
    encoder = list(agent.registrar.get_all_but_name_match("map_encoder").parameters())
    known = {id(p) for p in encoder}
    return [{"params": encoder}, {"params": [p for p in agent.model.parameters() if id(p) not in known]}]


def check(folder, count=48):
    """Turned examples, history code, denoiser and loss against the authors' functions, without dropout."""
    from dataset.preprocessing import augment_scene, generate_mask, joint_pred_train_collate, masked_fill
    from models.encoders.model_utils import ModeKeys

    agent = new_agent(folder)
    agent.model.eval()
    env = training_env(folder)
    with inside(mid(folder)):
        dataset = their_dataset(folder, env)
    examples, rng, worst = Examples(folder), np.random.default_rng(1), {}
    which = rng.choice(len(examples), count, replace=False)
    degrees = rng.integers(0, 24, count) * 15
    plain, theirs = list(dataset.index), []
    with warnings_off(), inside(mid(folder)):
        for i, angle in zip(which, degrees):
            scene, t = plain[i]
            dataset.index[i] = (augment_scene(scene, angle, t), t)
            theirs.append(dataset[i])
            dataset.index[i] = plain[i]
        batch, size = joint_pred_train_collate(theirs)
        attention, hidden = generate_mask(batch, size, 12)
        batch = masked_fill(batch)
        with torch.no_grad():
            context = agent.model.encode(ModeKeys.EVAL, batch, PED)
            ours = examples.batch(torch.tensor(which, device=DEVICE), torch.tensor(np.radians(degrees), device=DEVICE, dtype=torch.float32))
            mine, real = pad(latents(agent, *ours[:4], False), ours[5])
            worst["history code"] = float((context.reshape(mine.shape) - mine)[real].abs().max())
            worst["target"] = float((batch[2].to(DEVICE).reshape(*real.shape, 12, 2) - pad(ours[4], ours[5])[0])[real].abs().max())
            t, noise = torch.randint(1, 101, real.shape, device=DEVICE), torch.randn(*real.shape, 12, 2, device=DEVICE)
            predictor = agent.model.vel_predictor
            draw, normal = predictor.var_sched.uniform_sample_t, torch.randn_like
            predictor.var_sched.uniform_sample_t = lambda n: t.reshape(-1).tolist()
            torch.randn_like = lambda x, **k: noise.reshape(x.shape)
            try:
                reference = float(predictor.get_loss(batch[2].to(DEVICE), context, size, attention.to(DEVICE), hidden.to(DEVICE)))
            finally:
                predictor.var_sched.uniform_sample_t, torch.randn_like = draw, normal
            loss = float(loss_of(agent, ours, t[real], noise[real], False))
    worst["loss"] = abs(loss - reference)
    print(f"{count} random examples, turned: loss of the authors' code {reference:.6f}, ours {loss:.6f}; largest differences",
          {k: f"{v:.1e}" for k, v in worst.items()})
    if max(worst.values()) > 2e-3 or worst["loss"] > 1e-4:
        raise SystemExit("not the same computation")
    return worst


def train(folder, keep, epochs=500, batch=64, rate=1e-4, minutes=None, seed=0, limit=None):
    """Their loop: Adam, constant rate, no choice of an epoch by the test scene. Stops after `minutes` and goes on next time.
    Unlike theirs it computes in half precision, 1.8 times faster with the same loss."""
    keep.mkdir(parents=True, exist_ok=True)
    agent, examples = new_agent(folder, seed), Examples(folder, limit)
    optimiser = torch.optim.Adam(parameters(agent), lr=rate)
    half = torch.bfloat16 if DEVICE == "cuda" and torch.cuda.is_bf16_supported(including_emulation=False) else torch.float16
    scaler = torch.amp.GradScaler("cuda", enabled=DEVICE == "cuda" and half == torch.float16)
    state, begin, first, history = keep / "original-jmid-eth.state", time.time(), 1, []
    if state.is_file():
        saved = torch.load(state, map_location=DEVICE, weights_only=True)
        agent.registrar.model_dict.load_state_dict(saved["encoder"])
        agent.model.load_state_dict(saved["ddpm"])
        optimiser.load_state_dict(saved["optimiser"])
        first, history = saved["epoch"] + 1, saved["history"]
        print("going on after epoch", first - 1)

    def save(epoch):
        torch.save({"encoder": agent.registrar.model_dict.state_dict(), "ddpm": agent.model.state_dict(),
                    "optimiser": optimiser.state_dict(), "epoch": epoch, "history": history}, str(state) + ".new")
        os.replace(str(state) + ".new", state)
        final = keep / "original-jmid-eth.pt"
        torch.save({"encoder": agent.registrar.model_dict, "ddpm": agent.model.state_dict()}, final)
        Path(str(final) + ".json").write_text(json.dumps({"epoch": epoch, "of": epochs, "config": CONFIG, "loss": history[-1]}))
        return final
    saved_at, epoch = time.time(), first - 1
    for epoch in range(first, epochs + 1):
        agent.model.train()
        order, total = torch.randperm(len(examples), device=DEVICE), torch.zeros((), device=DEVICE)
        parts = order.split(batch)
        for which in parts:
            optimiser.zero_grad(set_to_none=True)
            angle = torch.randint(0, 24, (len(which),), device=DEVICE) * (np.pi / 12)
            with torch.autocast("cuda", dtype=half, enabled=DEVICE == "cuda"):
                loss = loss_of(agent, examples.batch(which, angle.float()))
            scaler.scale(loss).backward()
            scaler.step(optimiser)
            scaler.update()
            total += loss.detach()
        history.append(float(total) / len(parts))
        spent = (time.time() - begin) / (epoch - first + 1)
        if epoch - first < 3 or epoch % 10 == 0:
            print(f"epoch {epoch}/{epochs}  loss {history[-1]:.4f}  {spent:.1f} s each, about {spent * (epochs - epoch) / 3600:.1f} h left", flush=True)
        late = minutes is not None and (time.time() - begin) / 60 > minutes
        if late or epoch == epochs or time.time() - saved_at > 300:
            save(epoch)
            saved_at = time.time()
        if late:
            break
    print("trained to epoch", epoch, "of", epochs, "in", keep)
    return keep / "original-jmid-eth.pt"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["fetch", "zeroshot", "prepare", "check", "train", "eth"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("--models", type=Path, default=bench.PKG / "model")
    parser.add_argument("--keep", type=Path)
    parser.add_argument("--weights", type=Path)
    parser.add_argument("--epochs", type=int, default=500)
    parser.add_argument("--minutes", type=float)
    parser.add_argument("--limit", type=int, help="only so many windows or examples, to try it out")
    args = parser.parse_args()
    args.folder = args.folder.resolve()
    if args.command == "fetch":
        fetch(args.folder)
    elif args.command == "zeroshot":
        zeroshot(args.folder, args.models, args.limit)
    elif args.command == "prepare":
        prepare(args.folder, args.limit)
    elif args.command == "check":
        with inside(mid(args.folder), quiet=False):
            check(args.folder)
    elif args.command == "train":
        train(args.folder, (args.keep or args.folder).resolve(), args.epochs, minutes=args.minutes, limit=args.limit)
    else:
        eth(args.folder, args.models, (args.weights or args.folder / "original-jmid-eth.pt").resolve(), args.limit)

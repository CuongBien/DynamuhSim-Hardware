"""Data, network and scores of tools/benchmark. Needs PyTorch, no robot and no ROS.

python check_benchmark.py
DYNAMUHSIM_CROWDNAV=/path/to/CrowdNav_Prediction_AttnGraph python check_benchmark.py    also against the authors' own code
"""

import argparse
import contextlib
import io
import os
from pathlib import Path
import pickle
import sys
import tempfile
import unittest

import numpy as np
import torch

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path[:0] = [str(TOOLS / "benchmark")]
import gst_net
import score
import standard
import train_gst


def walkers(count=3, steps=40, dt=.4, speed=1.0):
    t = np.arange(steps) * dt
    return np.stack([np.stack([speed * t + i, np.full(steps, 2. * i)], 1) for i in range(count)]).astype(np.float32)


def recording(xy, dt=.4, name="made", split="eth/test"):
    return standard.Recording("eth_ucy", name, split, dt, xy, "0")


class DataTests(unittest.TestCase):
    def test_every_row_of_a_file_is_kept(self):
        rows = [(10 * f, p, p + .1 * f, 2.) for p in (4, 9) for f in range(25) if not (p == 9 and f == 7)]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "made.txt"
            path.write_text("".join("\t".join(map(str, r)) + "\n" for r in rows))
            r = standard.table(path, "eth_ucy", "made", "eth/test")
            self.assertEqual((r.xy.shape, int(np.isfinite(r.xy).all(-1).sum())), ((2, 25, 2), len(rows)))
            self.assertAlmostEqual(float(r.xy[1, 10, 0]), 10., places=5)
            path.write_text(path.read_text() + "0\t4\t1.0\t1.0\n")
            with self.assertRaisesRegex(ValueError, "twice"):
                standard.table(path, "eth_ucy", "made", "eth/test")

    def test_all_windows_are_cut_and_whoever_has_a_hole_is_partly_seen(self):
        xy = walkers()
        xy[1, 12:14] = np.nan  # a hole
        xy[2, :15] = np.nan    # came later
        windows = list(standard.scenes(recording(xy)))
        self.assertEqual(len(windows), 21)
        full, part = (sum(int(k[i].sum()) for k in (standard.kinds(*w) for w in windows)) for i in (0, 1))
        self.assertEqual(full, 21 + 7 + 6)  # everything of the first, without the hole of the second, late starts of the third
        self.assertGreater(part, 0)
        fine = standard.Recording("thor_magni", "made", "val", .1, walkers(steps=160, dt=.1), "0")
        past, future = next(standard.scenes(fine))
        np.testing.assert_allclose(np.diff(np.concatenate([past, future], 1)[0, :, 0]), .4, atol=1e-5)

    def test_the_eth_video_gets_its_real_clock(self):
        slow = standard.real_time(recording(walkers(speed=2.5)))
        np.testing.assert_allclose(np.diff(slow.xy[0, :, 0]) / .4, 1.5, atol=1e-4)

    def test_audit_finds_a_wrong_clock_and_a_leak(self):
        rng = np.random.default_rng(0)
        fast = walkers(20, 40, speed=2.5) + rng.normal(0, .01, (20, 40, 2)).astype(np.float32)
        a, b = recording(fast, split="eth/train"), recording(fast, split="eth/test")
        b.source = "1"
        self.assertEqual([r["clock_ok"] for r in standard.audit([a])], [False])
        self.assertIn(("eth", "train", "test", 0, 20), standard.shared([a, b]))

    def test_neighbourhoods_hold_everybody_once(self):
        groups = train_gst.neighbourhoods(np.random.default_rng(1).uniform(-9, 9, (31, 2)))
        self.assertEqual(sorted(np.concatenate(groups)), list(range(31)))
        self.assertLessEqual(max(map(len, groups)), 12)

    def test_batches_use_every_window_once(self):
        windows = [(walkers(n)[:, :8] + 100 * k, walkers(n)[:, 8:20] + 100 * k) for k, n in enumerate([1, 3, 2, 5, 4] * 30)]
        count = sum(int(seen[:, -1].sum()) for _, seen, _ in train_gst.batches(windows, np.random.default_rng(0), None, 16, turn=True))
        self.assertEqual(count, sum(len(p) for p, _ in windows))


class NetworkTests(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(0)
        self.position, self.seen = torch.randn(4, 8, 5, 2).cumsum(1), (torch.rand(4, 8, 5) > .3).float()
        self.seen[:, -2:] = 1

    def test_it_starts_as_constant_velocity(self):
        xy = torch.from_numpy(walkers(2, 20)[:, :8].transpose(1, 0, 2)[None].copy())
        out = gst_net.Gst()(xy, torch.ones(1, 8, 2))[0, ..., :2]
        torch.testing.assert_close(out, torch.tensor([.4, 0.]).expand(12, 2, 2))

    def test_masks_padding_and_order(self):
        for sparse in (False, True):
            net = gst_net.Gst(sparse=sparse).eval()
            torch.nn.init.normal_(net.hidden2pos.weight, std=.1)
            with torch.no_grad():
                out = net(self.position, self.seen)
                hidden = torch.where(self.seen[..., None] > 0, self.position, torch.tensor(77.))
                torch.testing.assert_close(net(hidden, self.seen), out)
                more = net(torch.cat([self.position, torch.randn(4, 8, 3, 2)], 2), torch.cat([self.seen, torch.zeros(4, 8, 3)], 2))
                torch.testing.assert_close(more[:, :, :5], out, atol=1e-5, rtol=1e-4)
                order = [3, 0, 4, 1, 2]
                torch.testing.assert_close(net(self.position[:, :, order], self.seen[:, :, order]), out[:, :, order], atol=1e-5, rtol=1e-4)

    def test_the_sparse_graph_has_one_edge_or_none_and_is_repeatable(self):
        select = gst_net.Selector(32).eval()
        mask = torch.ones(2, 5, 5)
        mask[:, :, 4] = mask[:, 4] = 0
        x, p = torch.randn(2, 5, 2), torch.randn(2, 5, 2)
        edges = select(x, mask, p, None)
        self.assertEqual(edges.shape, (2, 5, 6))
        torch.testing.assert_close(edges.sum(-1), torch.ones(2, 5))
        self.assertEqual(float(edges[..., 4].sum()), 0.)  # nobody attends to somebody who is not there
        torch.testing.assert_close(select(x, mask, p, None), edges)

    @unittest.skipUnless(os.environ.get("DYNAMUHSIM_CROWDNAV"), "needs a checkout of CrowdNav_Prediction_AttnGraph")
    def test_the_published_weights_give_the_numbers_of_the_authors_code(self):
        root = Path(os.environ["DYNAMUHSIM_CROWDNAV"])
        sys.path.insert(0, str(root))
        from gst_updated.src.gumbel_social_transformer.st_model import st_model

        class Arguments(pickle.Unpickler):
            def find_class(self, module, name):
                if (module, name) != ("argparse", "Namespace"):
                    raise pickle.UnpicklingError(f"{module}.{name}")
                return argparse.Namespace
        with open(root / gst_net.CROWDNAV.replace("epoch_100.pt", "args.pickle"), "rb") as handle, contextlib.redirect_stdout(io.StringIO()):
            theirs = st_model(Arguments(handle).load(), device="cpu").eval()
        mine, rng = gst_net.crowdnav(root), np.random.default_rng(0)
        theirs.load_state_dict({("gumbel_social_transformer." + k.replace("layers.", "node_encoder_layers.", 1) if k.startswith(("layers", "node_embedding")) else k): v
                                for k, v in mine.state_dict().items()})
        for _ in range(60):
            n = int(rng.integers(1, 13))
            x = torch.from_numpy(rng.normal(0, .2, (1, 5, n, 2)).cumsum(1).astype(np.float32))
            seen = torch.from_numpy((rng.random((1, 5, n)) > .25).astype(np.float32))
            seen[:, -2:, 0] = 1
            valid = torch.cat([seen[:, :1], seen[:, 1:] * seen[:, :-1]], 1)
            v = torch.cat([torch.zeros(1, 1, n, 2), x[:, 1:] - x[:, :-1]], 1) * valid[..., None]
            with torch.no_grad():
                (mu, sx, _, _), _, _ = theirs(v, x[:, :, :, None] - x[:, :, None], valid[..., None] * valid[:, :, None],
                                              torch.cat([valid, valid[:, -1:].expand(1, 5, n)], 1).permute(0, 2, 1), tau=.03, hard=True, sampling=False, device="cpu")
                out = mine(x, seen, 5)
            known = valid[0, -1] > 0
            torch.testing.assert_close(out[0, :, known, :2], mu[0][:, known], atol=2e-5, rtol=1e-4)
            torch.testing.assert_close(out[0, :, known, 2].exp(), sx[0][:, known, 0], atol=2e-5, rtol=1e-4)


class ScoreTests(unittest.TestCase):
    def test_errors_of_constant_velocity(self):
        xy = walkers(3, 20)
        self.assertLess(score.errors(score.straight, [recording(xy)])[:, 4:].max(), 1e-4)
        xy[0, 8:, 1] += .5 * np.arange(1, 13)
        rows = score.errors(score.straight, [recording(xy)])
        np.testing.assert_allclose(rows[0, 4:], .5 * np.arange(1, 13), atol=1e-4)
        self.assertEqual(rows[:, 3].tolist(), [1, 0, 0])  # only the first one turned

    def test_missing_steps_are_extended_backwards(self):
        past = walkers(2, 8)
        hidden = past.copy()
        hidden[1, :5] = np.nan
        np.testing.assert_allclose(score.extended(hidden), past, atol=1e-5)


if __name__ == "__main__":
    unittest.main()

"""The merge must not change what each branch did: same input, the code of the branch from a git worktree, and this checkout.

check_merge.py [--backend cpu] [--models]     forecast node, every field of every published message must be equal
check_merge.py --critic WORKSPACE             also the C++ planner, inside the real MPPI with the same seed

E0 is compared with 1678a65, E1-E3 with feat/update-ai (1e94bed), V4 with feat/social-v4-uncertainty (9a2e09c).
Synthetic people. Needs a sourced workspace. Nothing is sent to a robot.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "tools/ablation"), str(PKG / "tools/dataset"), str(PKG / "test")]

SECOND = 10**9
T0 = 1_800_000_000 * SECOND
E0, UPDATE_AI, V4 = "1678a65", "1e94bed", "9a2e09c"
OFF = {"social_fused_ids": False, "social_warm_start": False}
E1 = {"social_fused_ids": True, "social_warm_start": False}
E2 = {"social_fused_ids": True, "social_warm_start": True}
# name: (commit it must equal, parameters there, parameters here). 1678a65 and 9a2e09c have no switches.
NODES = {"E0": (E0, {"social_profile": "full52"}, {"social_profile": "full52", **OFF}),
         "E1": (UPDATE_AI, {"social_profile": "full52", **E1}, {"social_profile": "full52", **E1}),
         "E2": (UPDATE_AI, {"social_profile": "full52", **E2}, {"social_profile": "full52", **E2}),
         "V4": (V4, {"social_profile": "dual"}, {"social_profile": "dual", **OFF})}
MODELS = {f"E2-{p}": (UPDATE_AI, {"social_profile": p, **E2}, {"social_profile": p, **E2}) for p in ("cv8", "tutr", "imm")}
# name: (commit of the critic, forecasts it reads, model_veto). E3 is E2 with the switch of the critic on.
CRITICS = {"E0": (E0, "E0", False), "E1": (UPDATE_AI, "E1", False), "E2": (UPDATE_AI, "E2", False),
           "E3": (UPDATE_AI, "E2", True), "V4": (V4, "V4", True)}
DELAY_NS = 130_000_000  # from the stamp of a grid to its arrival at the critic
STEPS, STEP_NS = 120, 50_000_000


def git(*args):
    return subprocess.run(["git", "-C", str(PKG), *args], check=True, capture_output=True, text=True).stdout.strip()


@contextmanager
def worktrees(commits, folder):
    """Checked out commits by name. Removed at the end, also after an error."""
    found = {}
    try:
        for commit in commits:
            path = Path(folder) / commit
            git("worktree", "add", "--detach", "--force", str(path), commit)
            found[commit] = path / "ros2/mecanum_social_grid"
        yield found
    finally:
        for commit in found:
            git("worktree", "remove", "--force", str(Path(folder) / commit))


def write_runs(folder):
    """Fused messages of 12 s with late measurements, lost people and changing velocities, in the format of replay.py."""
    from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray
    from rclpy.serialization import serialize_message
    from replay import save

    runs = []
    for seed, n in ((1, 1), (2, 4), (3, 9)):
        rng, run = np.random.default_rng(seed), Path(folder) / f"run{seed}"
        run.mkdir()
        # The first crosses the route of the robot, the second walks towards it, the rest are anywhere.
        xy = np.r_[[[1.9, -2.4], [6.0, 0.2]], rng.uniform(-2.5, 2.8, (7, 2))][:n]
        heading = np.r_[np.pi / 2, np.pi, rng.uniform(0, 2 * np.pi, 7)][:n]
        speed = np.r_[.6, .7, 0, rng.uniform(.3, 1.4, 6)][:n]
        born, dead = np.r_[0, 0, rng.uniform(0, 5, 7)][:n], np.r_[12, 12, rng.uniform(8, 12, 7)][:n]
        seen, base, messages = np.full(n, -1.0), [], []
        for k in range(120):
            t, stamp = k / 10, T0 + k * SECOND // 10
            heading = heading + rng.normal(0, .08, n)
            velocity = speed[:, None] * np.c_[np.cos(heading), np.sin(heading)]
            xy = xy + velocity * .1
            base.append((stamp + 5_000_000, stamp, 0.0, 0.0, 0.0))
            msg = FusedObjectArray()
            msg.header.frame_id = "odom"
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, SECOND)
            for i in range(n):
                if not born[i] <= t <= dead[i]:
                    continue
                if rng.random() > .2:
                    seen[i] = t
                if seen[i] < 0 or t - seen[i] > .9:
                    continue
                row = FusedObject(id=100 + i, class_id=1, semantic_confidence=.9, tracking_state=1,
                                  lidar_age_s=float(t - seen[i]), camera_age_s=-1.0)
                row.position.x, row.position.y = map(float, xy[i] + rng.normal(0, .03, 2))
                row.velocity.x, row.velocity.y = map(float, velocity[i] + rng.normal(0, .05, 2))
                std = .2 if t - born[i] > .3 else .5
                cov = np.diag([.01, .01, std**2, std**2])
                cov[0, 2] = cov[2, 0] = cov[1, 3] = cov[3, 1] = .01
                row.covariance = cov.ravel().tolist()
                row.last_lidar_stamp.sec, row.last_lidar_stamp.nanosec = divmod(T0 + round(seen[i] * 10) * SECOND // 10, SECOND)
                msg.objects.append(row)
            messages.append((stamp + 40_000_000, serialize_message(msg)))
        save(run / "head.pkl", {"run": run.name, "base": base})
        save(run / "recorded.pkl", messages)
        runs.append(str(run))
    return runs


def forecast(task):
    """replay.py on one tree, keeping the published messages. Runs in its own process."""
    import replay
    from rclpy.serialization import serialize_message

    scores = replay.output

    def output(state, grid, *rest):
        return {**scores(state, grid, *rest), "message": serialize_message(grid)}
    replay.output = output
    replay.forecast(task)


def compare_nodes(chosen, trees, runs, folder, backend, domain):
    """Run every pair and compare. Returns the messages by name and the differences found."""
    from mecanum_social_grid.msg import TimedGrid
    from rclpy.serialization import deserialize_message
    from replay import load

    jobs = []
    for name, (commit, there, here) in chosen.items():
        for side, scripts, parameters in (("branch", trees[commit], there), ("merged", PKG, here)):
            out = Path(folder) / f"{name}-{side}.pkl"
            jobs.append((out, {"scripts": str(scripts / "scripts"), "parameters": parameters, "runs": runs,
                               "conditions": ["recorded"], "measure": True, "out": str(out)}))

    def run(numbered):
        i, (out, task) = numbered
        path = out.with_suffix(".json")
        path.write_text(json.dumps(task))
        done = subprocess.run([sys.executable, __file__, "--task", str(path)], capture_output=True, text=True, env={
            **os.environ, "ROS_DOMAIN_ID": str(domain + i), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "DYNAMUHSIM_SOCIAL_BACKEND": backend, "PYTHONDONTWRITEBYTECODE": "1"})
        if done.returncode:
            raise RuntimeError(f"{out.stem}: {done.stderr[-1500:]}")
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(run, enumerate(jobs)))
    published, wrong = {}, []
    for name, (commit, _, _) in chosen.items():
        branch, merged = (load(Path(folder) / f"{name}-{side}.pkl") for side in ("branch", "merged"))
        # CV8 and IMM have no network and always run on the CPU.
        assert branch["backend"] == merged["backend"] == ("cpu" if name in ("E2-cv8", "E2-imm") else backend), name
        count = people = different = 0
        for key in branch["runs"]:
            a, b = branch["runs"][key]["frames"], merged["runs"][key]["frames"]
            different += len(a) != len(b)
            for x, y in zip(a, b):
                count, people = count + 1, people + len(x["sent"])
                # Decoded, because the serializer leaves its padding bytes uninitialized.
                different += deserialize_message(x["message"], TimedGrid) != deserialize_message(y["message"], TimedGrid)
        if count < 300 or not people:
            wrong.append(f"{name}: only {count} messages with {people} forecasts, too few to compare")
        if different:
            wrong.append(f"{name}: {different} of {count} messages differ from {commit}")
        print(f"{name:8s} node    {commit}  {count} messages, {people} forecasts, {different} different", flush=True)
        published[name] = merged["runs"]
    if all(x["message"] == y["message"] for key, run in published["E1"].items() for x, y in zip(run["frames"], published["E2"][key]["frames"])):
        wrong.append("Control: E1 and E2 send the same, the switches do nothing")
    return published, wrong


def build_critic(workspace, tree, folder):
    """Critic of another tree, with the compiler flags of the built one and the messages of this checkout.

    The messages only gained fields, so all critics read the same grids.
    """
    build = Path(workspace) / "build/mecanum_social_grid"
    rules = (build / "CMakeFiles/social_grid_critic.dir/flags.make").read_text().splitlines()
    flags = [f for key in ("CXX_DEFINES", "CXX_INCLUDES", "CXX_FLAGS") for line in rules if line.startswith(f"{key} = ")
             for f in shlex.split(line.split(" = ", 1)[1])]
    link = shlex.split((build / "CMakeFiles/social_grid_critic.dir/link.txt").read_text())
    digest = hashlib.sha256(" ".join(flags + link).encode())
    for path in (*sorted((tree / "src").glob("*pp")), *sorted((PKG / "msg").iterdir())):
        digest.update(path.name.encode() + path.read_bytes())
    prefix = Path.home() / ".cache/dynamuhsim_ablation" / f"critic-{digest.hexdigest()[:16]}"
    if not (prefix / "done").is_file():
        shutil.rmtree(prefix, ignore_errors=True)
        share, index = prefix / "share/mecanum_social_grid", prefix / "share/ament_index/resource_index"
        for path in (share, prefix / "lib", index / "packages", index / "nav2_mppi_controller__pluginlib__plugin"):
            path.mkdir(parents=True)
        shutil.copy(PKG / "critics.xml", share)
        shutil.copy(PKG / "package.xml", share)
        (index / "packages/mecanum_social_grid").touch()
        (index / "nav2_mppi_controller__pluginlib__plugin/mecanum_social_grid").write_text("share/mecanum_social_grid/critics.xml\n")
        part = Path(folder) / f"{prefix.name}.o"
        subprocess.run([link[0], *flags, "-c", str(tree / "src/critic.cpp"), "-o", str(part)], check=True)
        library = str(prefix / "lib/libsocial_grid_critic.so")
        subprocess.run([library if a == "libsocial_grid_critic.so" else str(part) if a.endswith("critic.cpp.o") else a
                        for a in link], check=True, cwd=build)
        (prefix / "done").touch()
    return prefix


def scenes(runs):
    """6 s of messages, each at the first control step after it arrived, from three moments of every run."""
    out = []
    for key, run in runs.items():
        for second in (1, 3, 5):
            start, used, grids = T0 + second * SECOND, None, []
            ready = np.array([f["stamp"] + DELAY_NS for f in run["frames"]], np.int64)
            for k in range(STEPS):
                i = int(np.searchsorted(ready, start + k * STEP_NS, "right")) - 1
                grids.append(run["frames"][i]["message"] if i >= 0 and i != used else b"")
                used = i
            out.append((f"{key.split('|')[0]}-{second}s", second, start, grids))
    return out


def compare_critics(published, trees, workspace, folder, domain):
    from check_optimizer import critic_parameters, drive_scenes
    from dynamuhsim_control.social import DEFAULT_WEIGHT

    program = Path(workspace) / "build/mecanum_social_grid/optimizer_probe"
    installed = os.environ["AMENT_PREFIX_PATH"]
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")

    def drive(frames, veto, prefix=None):
        os.environ["AMENT_PREFIX_PATH"] = f"{prefix}:{installed}" if prefix else installed
        path = Path(folder) / "probe.yaml"
        critic_parameters(path, True, "predictive", DEFAULT_WEIGHT, veto, "/ablation/grid")
        return drive_scenes(program, path, scenes(published[frames]))

    def same(a, b):
        return all(np.array_equal(x, y) for name in a for x, y in zip(a[name], b[name], strict=True))
    prefixes, wrong = {c: build_critic(workspace, trees[c], folder) for c in (E0, UPDATE_AI, V4)}, []
    for name, (commit, frames, veto) in CRITICS.items():
        merged = drive(frames, veto)
        if not same(merged, drive(frames, veto)):
            wrong.append(f"{name}: the same critic gives two results, the comparison means nothing")
        equal = same(drive(frames, veto, prefixes[commit]), merged)
        actions = sorted({a for _, _, rows in merged.values() for a in rows} - {"NONE"})
        reacting = sum(bool(np.isin(rows, ("YIELD", "STOP", "LEFT", "RIGHT")).any()) for _, _, rows in merged.values())
        print(f"{name:8s} critic  {commit}  {len(merged)} drives of 6 s, {reacting} with a reaction ({', '.join(actions)}), "
              f"{'identical' if equal else 'DIFFERENT'}", flush=True)
        if not equal:
            wrong.append(f"{name}: the planner drives differently from {commit}")
        if not reacting:
            wrong.append(f"{name}: no scene makes the robot react, the comparison means nothing")
    # The original critic has no E3. If it also matched here, the library of the branch was never loaded.
    if same(drive("E2", True, prefixes[E0]), drive("E2", True)):
        wrong.append("Control: the critic of 1678a65 cannot be told from E3")
    else:
        print("control  critic  1678a65 differs from E3, as it must", flush=True)
    return wrong


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--backend", choices=["tensorrt", "cpu"], default="tensorrt")
    parser.add_argument("--models", action="store_true", help="also cv8, tutr and imm against feat/update-ai")
    parser.add_argument("--critic", metavar="WORKSPACE", help="built workspace with the optimizer_probe target")
    parser.add_argument("--domain", type=int, default=80, help="first of 20 unused ROS domains")
    parser.add_argument("--task", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.task:
        forecast(json.loads(Path(args.task).read_text()))
        return
    signal.signal(signal.SIGTERM, lambda *_: sys.exit("Stopped"))  # still removes the worktrees
    chosen = NODES | (MODELS if args.models else {})
    with tempfile.TemporaryDirectory(prefix="check-merge-") as folder:
        with worktrees(dict.fromkeys(c for c, _, _ in chosen.values()), folder) as trees:
            published, wrong = compare_nodes(chosen, trees, write_runs(folder), folder, args.backend, args.domain)
            if args.critic:
                wrong += compare_critics(published, trees, args.critic, folder, args.domain + 19)
    if wrong:
        raise SystemExit("\n".join(["FAILED", *wrong]))
    print("OK")


if __name__ == "__main__":
    main()

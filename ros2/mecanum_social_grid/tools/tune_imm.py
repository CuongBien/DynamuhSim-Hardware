"""Search IMM parameters on validation data only. Rows of other splits are never parsed or scored.

tune_imm.py --data raw.csv --output imm.yaml          recorded raw detections with split=val
tune_imm.py --output /tmp/imm.yaml                    synthetic validation walks, to try the script
tune_imm.py --data fused.csv --filtered --output ...  also searches fused_covariance_scale

The score is the ADE averaged over straight walks, turns and the rest, so that many straight walks do not hide the
turns. Try the result with social_imm_config:=/path/imm.yaml, and judge it once on the test split with
forecast_eval.py --split test --config /path/imm.yaml. config/imm.yaml is never overwritten.
"""

import argparse
import dataclasses
from pathlib import Path

import numpy as np
import yaml
from forecast_eval import PKG, add_data_arguments, errors, hold, load_config, predict_imm, replay, scenes_from
from imm_core import Config, Imm

RANGES = {"cv_accel_psd": (.01, 5), "ct_accel_psd": (.01, 10), "turn_rate_std_radps": (.2, 3),
          "turn_time_constant_s": (.2, 5), "cv_mean_time_s": (.5, 20), "ct_mean_time_s": (.2, 5),
          "init_ct_probability": (.02, .8)}
FILTERED_RANGES = {"fused_covariance_scale": (.2, 20)}
# Limits, sensor noise and start values are measured or shared with the tracker, not fitted.
FIXED = {f.name for f in dataclasses.fields(Config)} - set(RANGES) - set(FILTERED_RANGES)


def score(windows, config):
    e = errors(hold(predict_imm(Imm(config), windows), windows), windows)
    return float(np.mean([e[windows.group == group].mean() for group in np.unique(windows.group)]))


def search(scenes, config, trials, seed=0):
    """Random search: a third over the whole range, then ever closer to the best. Returns config, error before, after."""
    windows, rng = replay(scenes), np.random.default_rng(seed)
    ranges = {**RANGES, **(FILTERED_RANGES if windows.filtered else {})}
    low, high = np.log(list(ranges.values())).T
    best, point = config, np.clip(np.log([getattr(config, name) for name in ranges]), low, high)
    before = after = score(windows, config)
    for trial in range(trials):
        if trial < trials / 3:
            candidate = rng.uniform(low, high)
        else:
            width = .25 * (1 - trial / trials) + .02
            candidate = np.clip(point + rng.normal(0, width, len(low)) * (high - low), low, high)
        values = {name: float(f"{v:.4g}") for name, v in zip(ranges, np.exp(candidate))}
        tried = dataclasses.replace(config, **values)
        if (result := score(windows, tried)) < after:
            best, point, after = tried, candidate, result
    return best, before, after


def dump(config, note):
    return "".join(f"# {line}\n" for line in note.splitlines()) + yaml.safe_dump(dataclasses.asdict(config), sort_keys=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_data_arguments(parser, ["val"])
    parser.add_argument("--trials", type=int, default=150)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve() == (PKG / "config/imm.yaml").resolve():
        parser.error("write to another file, check it on the test split, then copy it by hand")
    scenes = scenes_from(args)
    best, before, after = search(scenes, load_config(args.config), args.trials, args.seed)
    source = f"{args.data}" if args.data else f"SYNTHETIC walks ({args.source}), not real people"
    note = (f"Written by tune_imm.py: {args.trials} trials, seed {args.seed}, split val only, {len(scenes)} people\n"
            f"Data: {source}\nValidation ADE averaged over motions: {100 * before:.1f} -> {100 * after:.1f} cm")
    args.output.write_text(dump(best, note))
    print(f"{note}\nWrote {args.output}")

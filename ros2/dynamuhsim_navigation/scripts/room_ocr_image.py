#!/usr/bin/env python3
"""Run the E11 room OCR pipeline on images, without ROS (evaluation / benchmark).

  room_ocr_image.py ~/e2_photos/                    # every .jpg/.png in the folder
  room_ocr_image.py img1.jpg img2.jpg --out /tmp/ocr_vis
  room_ocr_image.py ~/e2_photos --resize 640x480    # simulate the robot camera
  room_ocr_image.py --export-safetensors ~/.dynamuhsim/models/room_ocr/trocr-base-str

Ground truth is read from the file name when it contains a room id
(E2.104_far.jpg, e2-104_blur.png -> E2.104); files without one are counted as
"no room" images, where any accepted read is a false positive.
"""
import argparse
from pathlib import Path
import re
import sys
import time

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # run from the source tree too

from dynamuhsim_control.room_ocr import DEFAULT_ROOM_PATTERN, RoomNameFilter  # noqa: E402

TRUTH_RE = re.compile(r"([A-Za-z])(\d+)[._\-]?(\d{3})(?!\d)")
IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def truth_from_name(path: Path, name_filter: RoomNameFilter):
    m = TRUTH_RE.search(path.stem)
    if not m:
        return None
    candidate = f"{m.group(1).upper()}{m.group(2)}.{m.group(3)}"
    return candidate if name_filter.pattern.match(candidate) else None


def export_safetensors(model_dir: str):
    import torch
    from transformers import VisionEncoderDecoderModel

    path = Path(model_dir).expanduser()
    try:
        model = VisionEncoderDecoderModel.from_pretrained(str(path), local_files_only=True,
                                                          dtype=torch.float32)
    except TypeError:   # transformers < 4.56
        model = VisionEncoderDecoderModel.from_pretrained(str(path), local_files_only=True,
                                                          torch_dtype=torch.float32)
    model.save_pretrained(str(path), safe_serialization=True)
    print(f"Wrote {path / 'model.safetensors'}. pytorch_model.bin can now be removed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("inputs", nargs="*")
    parser.add_argument("--model-dir", default="~/.dynamuhsim/models/room_ocr")
    parser.add_argument("--device", default="auto")
    parser.add_argument("--pattern", default=DEFAULT_ROOM_PATTERN)
    parser.add_argument("--allowed", default="", help="comma-separated known rooms")
    parser.add_argument("--min-confidence", type=float, default=0.5)
    parser.add_argument("--det-limit-side-len", type=int, default=736)
    parser.add_argument("--det-limit-type", default="min", choices=["min", "max"])
    parser.add_argument("--resize", help="WxH applied before OCR, e.g. 640x480 like the D435i")
    parser.add_argument("--repeat", type=int, default=1, help="runs per image for timing")
    parser.add_argument("--out", help="folder for annotated images")
    parser.add_argument("--export-safetensors", metavar="TROCR_DIR")
    args = parser.parse_args()

    if args.export_safetensors:
        export_safetensors(args.export_safetensors)
        return 0
    files = []
    for item in args.inputs:
        p = Path(item).expanduser()
        files += sorted(f for f in p.rglob("*") if f.suffix.lower() in IMAGE_EXT) if p.is_dir() else [p]
    if not files:
        parser.error("no images given")

    from dynamuhsim_control.room_ocr_engine import RoomOcrEngine, draw_reads

    t0 = time.perf_counter()
    engine = RoomOcrEngine(args.model_dir, device=args.device,
                           det_limit_side_len=args.det_limit_side_len, det_limit_type=args.det_limit_type)
    print(f"Loaded in {time.perf_counter() - t0:.1f}s - {engine.describe()}")
    name_filter = RoomNameFilter(args.pattern, [a for a in args.allowed.split(",") if a.strip()])
    out = Path(args.out).expanduser() if args.out else None
    if out:
        out.mkdir(parents=True, exist_ok=True)

    first = cv2.imread(str(files[0]))
    if first is not None:
        engine(first)   # warm-up, excluded from timing
    totals = {"det_ms": 0.0, "rec_ms": 0.0, "total_ms": 0.0, "runs": 0}
    score = {"correct": 0, "wrong": 0, "missed": 0, "false_pos": 0, "true_neg": 0}
    for path in files:
        bgr = cv2.imread(str(path))
        if bgr is None:
            print(f"{path.name}: cannot read")
            continue
        if args.resize:
            w, h = (int(v) for v in args.resize.lower().split("x"))
            bgr = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)
        for _ in range(max(1, args.repeat)):
            reads, timings = engine(bgr)
            for key in ("det_ms", "rec_ms", "total_ms"):
                totals[key] += timings[key]
            totals["runs"] += 1
        names = [name_filter(r.text) for r in reads]
        accepted = {n.room for n, r in zip(names, reads) if n.accepted and r.confidence >= args.min_confidence}
        truth = truth_from_name(path, name_filter)
        if truth is None:
            verdict = "false_pos" if accepted else "true_neg"
        elif truth in accepted:
            verdict = "correct" if len(accepted) == 1 else "wrong"
        else:
            verdict = "wrong" if accepted else "missed"
        score[verdict] += 1
        detail = ", ".join(f"'{r.text}'->{n.room or n.status}({r.confidence:.2f})" for r, n in zip(reads, names))
        print(f"{path.name:40s} truth={truth or '-':8s} {verdict:9s} {timings['total_ms']:6.0f} ms  {detail}")
        if out:
            labels = [n.room if n.accepted else f"x {r.text}" for r, n in zip(reads, names)]
            cv2.imwrite(str(out / f"{path.stem}_ocr.jpg"), draw_reads(bgr, reads, labels))

    runs = max(1, totals["runs"])
    print(f"\nTiming per frame: DBNet {totals['det_ms'] / runs:.0f} ms, TrOCR {totals['rec_ms'] / runs:.0f} ms, "
          f"total {totals['total_ms'] / runs:.0f} ms ({1000.0 * runs / max(totals['total_ms'], 1e-6):.2f} fps)")
    labelled = score["correct"] + score["wrong"] + score["missed"]
    print(f"Room images: {score['correct']}/{labelled} correct, {score['wrong']} wrong, {score['missed']} missed | "
          f"no-room images: {score['false_pos']} false positives, {score['true_neg']} clean")
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""E11 room-sign OCR engine: PP-OCRv4 DBNet (ONNX Runtime) + TrOCR (PyTorch).

Same pipeline as the validated notebook (DBNet -> crop +20% -> 4x cubic ->
CLAHE -> TrOCR), with these deployment changes:

* DBNet runs straight on onnxruntime with RapidOCR's pre/post-processing, so
  the robot does not need the rapidocr package (it pulls opencv-python, which
  would shadow ROS' cv2/numpy and break cv_bridge).
* All crops of a frame are recognised in ONE batched TrOCR generate call.
* Boxes are filtered (size, aspect, score, sharpness) before TrOCR, the
  expensive step, and each read gets a confidence from the token scores.

torch / transformers / onnxruntime are imported lazily so the rest of the
package keeps working on machines without them.
"""
from dataclasses import dataclass
import os
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


DET_MODEL_NAME = "ch_PP-OCRv4_det_infer.onnx"
REC_MODEL_DIR = "trocr-base-str"
DEFAULT_MODEL_DIR = "~/.dynamuhsim/models/room_ocr"


@dataclass
class TextBox:
    poly: np.ndarray                 # (4, 2) float32, image pixels
    box: Tuple[int, int, int, int]   # x1, y1, x2, y2 (tight, axis aligned)
    score: float


@dataclass
class TextRead:
    box: Tuple[int, int, int, int]
    poly: np.ndarray
    det_score: float
    text: str
    confidence: float
    sharpness: float


def _order_points(pts: np.ndarray) -> np.ndarray:
    pts = pts[np.argsort(pts[:, 0])]
    left, right = pts[:2], pts[2:]
    left = left[np.argsort(left[:, 1])]
    right = right[np.argsort(right[:, 1])]
    return np.array([left[0], right[0], right[1], left[1]], dtype=np.float32)


class DBNetDetector:
    """PP-OCR DB text detector with RapidOCR's default post-processing."""

    MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    def __init__(self, model_path: str, limit_side_len: int = 736, limit_type: str = "min",
                 thresh: float = 0.3, box_thresh: float = 0.5, unclip_ratio: float = 1.6,
                 max_candidates: int = 200, providers="auto", threads: int = 0):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        if threads > 0:
            options.intra_op_num_threads = int(threads)
        available = ort.get_available_providers()
        if providers in ("auto", "", None):
            wanted = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        else:
            wanted = [p.strip() for p in str(providers).split(",") if p.strip()]
        chosen = [p for p in wanted if p in available] or ["CPUExecutionProvider"]
        self.session = ort.InferenceSession(str(model_path), options, providers=chosen)
        self.providers = self.session.get_providers()
        self.input_name = self.session.get_inputs()[0].name
        self.limit_side_len = int(limit_side_len)
        self.limit_type = limit_type
        self.thresh = float(thresh)
        self.box_thresh = float(box_thresh)
        self.unclip_ratio = float(unclip_ratio)
        self.max_candidates = int(max_candidates)

    def _resize(self, img: np.ndarray):
        h, w = img.shape[:2]
        if self.limit_type == "max":
            ratio = min(1.0, self.limit_side_len / max(h, w))
        else:
            ratio = max(1.0, self.limit_side_len / min(h, w))
        rh = max(32, int(round(h * ratio / 32) * 32))
        rw = max(32, int(round(w * ratio / 32) * 32))
        return cv2.resize(img, (rw, rh))

    def __call__(self, bgr: np.ndarray) -> List[TextBox]:
        h, w = bgr.shape[:2]
        resized = self._resize(bgr)
        x = (resized.astype(np.float32) / 255.0 - self.MEAN) / self.STD
        x = x.transpose(2, 0, 1)[None]
        pred = self.session.run(None, {self.input_name: x})[0][0, 0]
        mask = (pred > self.thresh).astype(np.uint8)
        mask = cv2.dilate(mask, np.ones((2, 2), np.uint8))
        return self._boxes(pred, mask, w, h)

    def _boxes(self, pred, mask, dest_w, dest_h) -> List[TextBox]:
        mh, mw = mask.shape
        contours, _ = cv2.findContours(mask * 255, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        boxes = []
        for contour in contours[: self.max_candidates]:
            rect = cv2.minAreaRect(contour)
            if min(rect[1]) < 3:
                continue
            pts = cv2.boxPoints(rect)
            score = self._box_score(pred, pts)
            if score < self.box_thresh:
                continue
            # Unclip: offset by area * ratio / perimeter (pyclipper equivalent for a rectangle).
            area = rect[1][0] * rect[1][1]
            perimeter = 2.0 * (rect[1][0] + rect[1][1])
            d = area * self.unclip_ratio / max(perimeter, 1e-6)
            grown = (rect[0], (rect[1][0] + 2 * d, rect[1][1] + 2 * d), rect[2])
            if min(grown[1]) < 5:
                continue
            pts = _order_points(cv2.boxPoints(grown))
            pts[:, 0] = np.clip(np.round(pts[:, 0] / mw * dest_w), 0, dest_w - 1)
            pts[:, 1] = np.clip(np.round(pts[:, 1] / mh * dest_h), 0, dest_h - 1)
            x1, y1 = pts.min(axis=0)
            x2, y2 = pts.max(axis=0)
            boxes.append(TextBox(pts, (int(x1), int(y1), int(x2), int(y2)), float(score)))
        return boxes

    @staticmethod
    def _box_score(pred, pts) -> float:
        h, w = pred.shape
        xmin = int(np.clip(np.floor(pts[:, 0].min()), 0, w - 1))
        xmax = int(np.clip(np.ceil(pts[:, 0].max()), 0, w - 1))
        ymin = int(np.clip(np.floor(pts[:, 1].min()), 0, h - 1))
        ymax = int(np.clip(np.ceil(pts[:, 1].max()), 0, h - 1))
        mask = np.zeros((ymax - ymin + 1, xmax - xmin + 1), dtype=np.uint8)
        shifted = pts.copy()
        shifted[:, 0] -= xmin
        shifted[:, 1] -= ymin
        cv2.fillPoly(mask, [shifted.astype(np.int32)], 1)
        return float(cv2.mean(pred[ymin:ymax + 1, xmin:xmax + 1], mask)[0])


class TrOCRRecognizer:
    def __init__(self, model_dir: str, device: str = "auto", fp16: bool = True,
                 max_new_tokens: int = 12, num_beams: int = 1):
        import torch
        from transformers import TrOCRProcessor, VisionEncoderDecoderModel

        if device in ("auto", "", None):
            device = "cuda" if torch.cuda.is_available() else "cpu"
        self.torch = torch
        self.device = torch.device(device)
        self.dtype = torch.float16 if (fp16 and self.device.type == "cuda") else torch.float32
        self.processor = TrOCRProcessor.from_pretrained(model_dir, local_files_only=True)
        try:
            model = VisionEncoderDecoderModel.from_pretrained(
                model_dir, local_files_only=True, dtype=self.dtype)
        except TypeError:   # transformers < 4.56
            model = VisionEncoderDecoderModel.from_pretrained(
                model_dir, local_files_only=True, torch_dtype=self.dtype)
        except (OSError, ValueError) as error:
            if "torch.load" in str(error) or "weights_only" in str(error):
                raise RuntimeError(
                    f"{error}\nThis torch cannot load pytorch_model.bin safely. Convert once with:\n"
                    f"  room_ocr_image.py --export-safetensors {model_dir}"
                ) from error
            raise
        self.model = model.to(self.device).eval()
        self.max_new_tokens = int(max_new_tokens)
        self.num_beams = int(num_beams)

    def __call__(self, rgb_crops: List[np.ndarray]) -> List[Tuple[str, float]]:
        if not rgb_crops:
            return []
        from PIL import Image

        torch = self.torch
        images = [Image.fromarray(c) for c in rgb_crops]
        with torch.inference_mode():
            pixel_values = self.processor(images=images, return_tensors="pt").pixel_values
            pixel_values = pixel_values.to(self.device, dtype=self.dtype)
            out = self.model.generate(
                pixel_values, max_new_tokens=self.max_new_tokens, num_beams=self.num_beams,
                do_sample=False, output_scores=True, return_dict_in_generate=True,
            )
            texts = self.processor.batch_decode(out.sequences, skip_special_tokens=True)
            try:
                scores = self.model.compute_transition_scores(
                    out.sequences, out.scores, normalize_logits=True)
                pad = self.processor.tokenizer.pad_token_id
                tokens = out.sequences[:, 1:]
                valid = tokens != pad if pad is not None else torch.ones_like(tokens, dtype=torch.bool)
                logp = (scores.float() * valid).sum(dim=1) / valid.sum(dim=1).clamp(min=1)
                confidences = torch.exp(logp).cpu().tolist()
            except Exception:   # noqa: BLE001 - confidence is optional
                confidences = [1.0] * len(texts)
        return [(t.strip(), float(c)) for t, c in zip(texts, confidences)]


def preprocess_crop(bgr_crop: np.ndarray, upscale: float = 4.0, clahe: bool = True) -> np.ndarray:
    """Notebook preprocessing: cubic upscale + CLAHE on luma. Returns RGB."""
    up = bgr_crop
    if upscale and upscale != 1.0:
        up = cv2.resize(bgr_crop, None, fx=upscale, fy=upscale, interpolation=cv2.INTER_CUBIC)
    if clahe:
        y, cr, cb = cv2.split(cv2.cvtColor(up, cv2.COLOR_BGR2YCrCb))
        y = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(4, 4)).apply(y)
        up = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)
    return cv2.cvtColor(up, cv2.COLOR_BGR2RGB)


def sharpness(bgr_crop: np.ndarray) -> float:
    gray = cv2.cvtColor(bgr_crop, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


class RoomOcrEngine:
    def __init__(self, model_dir: str = DEFAULT_MODEL_DIR, device: str = "auto",
                 det_providers: str = "auto", det_limit_side_len: int = 736,
                 det_limit_type: str = "min", det_thresh: float = 0.3, box_thresh: float = 0.5,
                 unclip_ratio: float = 1.6, det_threads: int = 0, max_boxes: int = 6,
                 min_box_height: int = 8, min_aspect: float = 1.2, max_aspect: float = 15.0,
                 min_sharpness: float = 0.0, pad_ratio: float = 0.20, upscale: float = 1.0,
                 clahe: bool = True, fp16: bool = True, max_new_tokens: int = 12):
        root = Path(os.path.expanduser(model_dir))
        det_path = root / DET_MODEL_NAME
        rec_dir = root / REC_MODEL_DIR
        if not det_path.is_file():
            raise FileNotFoundError(f"DBNet model not found: {det_path}")
        if not (rec_dir / "config.json").is_file():
            raise FileNotFoundError(f"TrOCR model directory not found: {rec_dir}")
        self.detector = DBNetDetector(
            str(det_path), det_limit_side_len, det_limit_type, det_thresh, box_thresh,
            unclip_ratio, providers=det_providers, threads=det_threads)
        self.recognizer = TrOCRRecognizer(str(rec_dir), device, fp16, max_new_tokens)
        self.max_boxes = int(max_boxes)
        self.min_box_height = int(min_box_height)
        self.min_aspect = float(min_aspect)
        self.max_aspect = float(max_aspect)
        self.min_sharpness = float(min_sharpness)
        self.pad_ratio = float(pad_ratio)
        self.upscale = float(upscale)
        self.clahe = bool(clahe)

    def describe(self) -> str:
        return (f"DBNet providers={self.detector.providers}, TrOCR device={self.recognizer.device} "
                f"dtype={str(self.recognizer.dtype).replace('torch.', '')}")

    def _keep(self, box: TextBox) -> bool:
        x1, y1, x2, y2 = box.box
        bw, bh = x2 - x1, y2 - y1
        if bh < self.min_box_height or bw <= 0:
            return False
        aspect = bw / bh
        return self.min_aspect <= aspect <= self.max_aspect

    def __call__(self, bgr: np.ndarray) -> Tuple[List[TextRead], Dict[str, float]]:
        timings = {}
        t0 = time.perf_counter()
        boxes = self.detector(bgr)
        timings["det_ms"] = (time.perf_counter() - t0) * 1000.0
        timings["boxes"] = float(len(boxes))
        boxes = sorted((b for b in boxes if self._keep(b)), key=lambda b: -b.score)[: self.max_boxes]

        h, w = bgr.shape[:2]
        crops, kept = [], []
        for b in boxes:
            x1, y1, x2, y2 = b.box
            px = max(4, int((x2 - x1) * self.pad_ratio))
            py = max(4, int((y2 - y1) * self.pad_ratio))
            crop = bgr[max(0, y1 - py):min(h, y2 + py), max(0, x1 - px):min(w, x2 + px)]
            if crop.size == 0:
                continue
            sharp = sharpness(crop)
            if sharp < self.min_sharpness:
                continue
            crops.append(preprocess_crop(crop, self.upscale, self.clahe))
            kept.append((b, sharp))

        t1 = time.perf_counter()
        reads = self.recognizer(crops)
        timings["rec_ms"] = (time.perf_counter() - t1) * 1000.0
        timings["crops"] = float(len(crops))
        timings["total_ms"] = (time.perf_counter() - t0) * 1000.0
        results = [
            TextRead(b.box, b.poly, b.score, text, conf, sharp)
            for (b, sharp), (text, conf) in zip(kept, reads)
        ]
        return results, timings


def draw_reads(bgr: np.ndarray, reads: List[TextRead], labels: Optional[List[str]] = None) -> np.ndarray:
    """Annotated copy: yellow DBNet polygon, green text (accepted) or red (rejected)."""
    vis = bgr.copy()
    for k, r in enumerate(reads):
        label = labels[k] if labels else r.text
        ok = bool(labels and labels[k] and not labels[k].startswith("x "))
        cv2.polylines(vis, [r.poly.astype(np.int32)], True, (0, 255, 255), 2)
        color = (0, 200, 0) if ok else (0, 0, 255)
        x1, y1 = r.box[0], max(12, r.box[1] - 6)
        cv2.putText(vis, f"{label} {r.confidence:.2f}", (x1, y1), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, color, 2, cv2.LINE_AA)
    return vis


__all__ = [
    "DBNetDetector", "TrOCRRecognizer", "RoomOcrEngine", "TextBox", "TextRead",
    "preprocess_crop", "sharpness", "draw_reads", "DEFAULT_MODEL_DIR",
]

"""One-shot Linux USB webcam capture. Never probe unrelated video devices."""
from pathlib import Path
import subprocess
import sys
import time


DEFAULT_CAMERA_NAME = "Wed Camera: Wed Camera"


def find_webcam(name: str = DEFAULT_CAMERA_NAME, sys_class=Path("/sys/class/video4linux")) -> int:
    """Look up the current OpenCV index by full V4L2 card name on every shot."""
    wanted = name.strip().casefold()
    if not wanted:
        raise ValueError("camera_name must not be empty")
    matches = []
    for entry in sys_class.glob("video[0-9]*"):
        try:
            # UVC also exposes metadata and sometimes secondary streams.
            if (entry / "index").read_text().strip() != "0":
                continue
            card = (entry / "name").read_text().strip().casefold()
        except OSError:
            continue  # a device may have disappeared during enumeration
        if card == wanted and "realsense" not in card:
            matches.append(int(entry.name.removeprefix("video")))
    if not matches:
        raise RuntimeError(f"USB webcam '{name}' not found. Check /sys/class/video4linux/video*/name")
    if len(matches) != 1:
        raise RuntimeError(f"Multiple webcams named '{name}'. No camera opened.")
    return matches[0]


def read_jpeg(name: str, quality: int):
    """Open only the selected path, discard startup frames and release it immediately."""
    import cv2

    index = find_webcam(name)
    camera = cv2.VideoCapture(index, cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open '{name}'. Check video permissions and other users.")
        if find_webcam(name) != index:
            raise RuntimeError("Webcam changed while opening. Capture canceled.")
        for _ in range(4):
            if not camera.grab():
                raise RuntimeError(f"Webcam '{name}' did not start streaming")
        ok, frame = camera.read()
        stamp_ns = time.time_ns()
        if not ok or frame is None or not frame.size:
            raise RuntimeError(f"No frame from webcam '{name}'")
    finally:
        camera.release()
    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    height, width = frame.shape[:2]
    return stamp_ns, width, height, jpeg.tobytes()


def capture_webcam(name: str, quality: int, timeout_s: float):
    """Isolate blocking V4L2 reads so even a stalled USB device has a deadline."""
    try:
        result = subprocess.run(
            [sys.executable, __file__, name, str(quality)],
            capture_output=True, timeout=timeout_s, check=False,
        )
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f"Webcam '{name}' timed out after {timeout_s:g}s") from error
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors="replace").strip() or "Webcam capture failed")
    header, _, jpeg = result.stdout.partition(b"\n")
    stamp_ns, width, height = map(int, header.split())
    return stamp_ns, width, height, jpeg


if __name__ == "__main__":
    try:
        if len(sys.argv) == 1:
            find_webcam()
            print(f"Found USB webcam '{DEFAULT_CAMERA_NAME}'")
            sys.exit(0)
        stamp, w, h, image = read_jpeg(sys.argv[1], int(sys.argv[2]))
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(str(exc))
    sys.stdout.buffer.write(f"{stamp} {w} {h}\n".encode() + image)

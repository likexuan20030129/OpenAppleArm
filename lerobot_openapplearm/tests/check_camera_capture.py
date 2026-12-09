"""Capture real cameras via LeRobot, without constructing a robot or opening CAN.

Defaults to the front camera alone. --camera all checks simultaneous capture.
Connections use one attempt, with no automatic RealSense hardware reset.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import time

import cv2
from lerobot.cameras import make_cameras_from_configs
from record_with_fake_leader import DEFAULT_CONFIG, load_follower


def check_capture(configs, duration, timeout_ms, warmup_seconds=2.0):
    cameras = make_cameras_from_configs(configs)
    report = {"can_opened": False, "motors_enabled": False, "passed": False, "cameras": {}}
    started = {}
    try:
        for name, camera in cameras.items():
            # Public warmup=False avoids RealSense's built-in retry/reset path.
            camera.connect(warmup=False)
            frame = camera.async_read(timeout_ms=timeout_ms)
            report["cameras"][name] = {"first_frame_shape": list(frame.shape), "frames": 1}
            report["cameras"][name]["configured_profile"] = {
                "width": camera.width, "height": camera.height, "fps": camera.fps,
            }
            serial = getattr(camera, "serial_number", None)
            if serial:
                report["cameras"][name]["serial_number"] = str(serial)
            capture = getattr(camera, "videocapture", None)
            if capture is not None:
                code = int(capture.get(cv2.CAP_PROP_FOURCC))
                fourcc = "".join(chr((code >> 8 * i) & 0xFF) for i in range(4))
                report["cameras"][name]["capture_profile"] = {
                    "width": int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
                    "height": int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                    "fps": capture.get(cv2.CAP_PROP_FPS), "fourcc": fourcc,
                    "exposure_raw": capture.get(cv2.CAP_PROP_EXPOSURE),
                    "auto_exposure_raw": capture.get(cv2.CAP_PROP_AUTO_EXPOSURE),
                }
                requested = getattr(configs[name], "fourcc", None)
                if requested and fourcc != requested:
                    raise RuntimeError(f"{name}: requested {requested}, camera returned {fourcc}")
            started[name] = time.monotonic()
        time.sleep(warmup_seconds)
        def sample(camera):
            begin = time.monotonic()
            count = 0
            while time.monotonic() - begin < duration:
                frame = camera.async_read(timeout_ms=timeout_ms)
                count += 1
            return count, time.monotonic() - begin, list(frame.shape)

        # One reader per camera avoids counting a slow/unsynchronized partner's
        # blocking wait as the other camera's own frame interval.
        with ThreadPoolExecutor(max_workers=len(cameras)) as readers:
            futures = {name: readers.submit(sample, camera) for name, camera in cameras.items()}
            samples = {name: future.result() for name, future in futures.items()}
        for name, (count, elapsed, shape) in samples.items():
            values = report["cameras"][name]
            values["frames"] += count
            values["last_frame_shape"] = shape
            values["elapsed_s"] = round(time.monotonic() - started[name], 3)
            values["host_read_fps"] = round(count / elapsed, 2)
        report["passed"] = True
    except BaseException as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        failures = []
        for name, camera in reversed(list(cameras.items())):
            try:
                if camera.is_connected:
                    camera.disconnect()
            except Exception as exc:
                failures.append(f"{name}: {exc}")
        if failures:
            report["passed"] = False
            report["cleanup_errors"] = failures
        print(json.dumps(report, indent=2), flush=True)
        if failures:
            raise RuntimeError(f"Camera cleanup failed: {failures}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--camera", nargs="+", default=["front"],
                        help="Camera names, or all for simultaneous capture (default: front)")
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--timeout-ms", type=int, default=5000)
    parser.add_argument("--opencv-threads", type=int, help="Optional OpenCV pixel-processing thread count")
    parser.add_argument("--warmup-seconds", type=float, default=2.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0 or args.timeout_ms <= 0:
        parser.error("duration and timeout-ms must be positive")
    if not math.isfinite(args.warmup_seconds) or args.warmup_seconds < 0:
        parser.error("warmup-seconds must be nonnegative")
    if args.opencv_threads is not None:
        if args.opencv_threads < 1:
            parser.error("opencv-threads must be positive")
        cv2.setNumThreads(args.opencv_threads)
    cameras = load_follower(args.robot_config).cameras
    if args.camera != ["all"]:
        unknown = set(args.camera) - cameras.keys()
        if unknown:
            parser.error(f"Unknown cameras {sorted(unknown)}; available: {list(cameras)}")
        cameras = {name: cameras[name] for name in args.camera}
    if not cameras:
        parser.error("No cameras configured")
    check_capture(cameras, args.duration, args.timeout_ms, args.warmup_seconds)


if __name__ == "__main__":
    main()

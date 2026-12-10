"""Record with the real follower and a constant software leader via LeRobot.

Without --run this prints the plan and opens no hardware. --run enables all
selected follower motors (including grippers) and sends position targets.
--mock --run explicitly replaces motors and cameras for an offline smoke test.
"""
from __future__ import annotations

import argparse
import copy
from datetime import datetime
from enum import Enum
import json
import math
from pathlib import Path

import draccus
import yaml

# Register production types; neither config decoding nor importing opens CAN.
from lerobot.cameras.opencv import OpenCVCameraConfig  # noqa: F401
from lerobot.cameras.realsense import RealSenseCameraConfig  # noqa: F401
from lerobot_robot_openapplearm.config_robot import JOINT_NAMES, OpenAppleArmRobotConfig
from lerobot_robot_openapplearm.robot import OpenAppleArmRobot
from fake_leader import ConstantLeaderConfig


WORKSPACE = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = Path(__file__).with_name("fake_leader_record.yaml")


def plain_data(value):
    """Convert config enums/paths to portable YAML/JSON scalar values."""
    if isinstance(value, Enum):
        return plain_data(value.value)
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, dict):
        return {key: plain_data(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain_data(item) for item in value]
    return value


def load_follower(path):
    """Accept either a full recording config or a standalone robot mapping."""
    data = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Expected a robot configuration mapping")
    raw = copy.deepcopy(data.get("robot", data))
    if raw.pop("type", None) != "openapplearm":
        raise ValueError("This test requires the production openapplearm follower")
    config = draccus.decode(OpenAppleArmRobotConfig, raw)
    if any(b.backend != "socketcan" for b in config.buses.values()):
        raise ValueError("Input must be a real follower config; select --mock for simulation")
    if config.calibration_format != "lerobot":
        raise ValueError("Use the current follower's official lerobot calibration format")
    return config


def mock_follower(config, run_root):
    """Keep the same joint/gain configuration; explicitly swap transports/images."""
    from mock_devices import MockCameraConfig, register_mock_devices
    register_mock_devices()
    config = copy.deepcopy(config)
    config.id = "fake_leader_mock_follower"
    config.calibration_format = "si"
    config.calibration_dir = run_root / "mock_calibration"
    for bus in config.buses.values():
        bus.backend = "mock"
    config.cameras = {
        name: MockCameraConfig(fps=cam.fps, width=cam.width, height=cam.height, seed=i)
        for i, (name, cam) in enumerate(config.cameras.items())
    }
    return config


def make_targets(config, positions, mode):
    names = [name for name in JOINT_NAMES if name in config.joints]
    if set(positions) != {f"{name}.pos" for name in names}:
        raise ValueError("Startup positions must match every selected follower joint")
    targets = {}
    for name in names:
        spec = config.joints[name]
        current = float(positions[f"{name}.pos"])
        if not math.isfinite(current):
            raise ValueError(f"{name}: non-finite startup position")
        goal = 0.0 if mode == "zero" else min(max(current, spec.min_rad), spec.max_rad)
        if not spec.min_rad <= goal <= spec.max_rad:
            raise ValueError(f"{name}: fake target outside configured limits")
        if abs(goal - current) > config.max_target_step_rad:
            raise ValueError(
                f"{name}: startup {current:.4f} rad -> target {goal:.4f} rad exceeds "
                f"max_target_step_rad={config.max_target_step_rad}; use --target current "
                "or place the arm near the requested pose before this test"
            )
        targets[f"{name}.pos"] = goal
    return targets


def read_startup(config):
    """Check saved calibration and read poses without enables or goal writes."""
    passive = copy.deepcopy(config)
    passive.cameras = {}
    for bus in passive.buses.values():
        bus.allow_motion = False
    robot = OpenAppleArmRobot(passive)
    try:
        if not robot.is_calibrated:
            missing = {side: str(path) for side, path in robot.calibration_paths.items()
                       if not path.is_file()}
            legacy = robot.calibration_dir / f"{robot.id}.json"
            hint = (f" Unpaired legacy file {legacy} exists, but does not identify an arm; "
                    "it cannot automatically replace a missing side record."
                    if legacy.is_file() else "")
            raise RuntimeError(
                f"Missing follower calibration files: {missing}. No CAN connection was opened."
                f"{hint} Restore the correct side record or explicitly run native "
                "lerobot-calibrate (which sets hardware zero)."
            )
        # calibrate=False also prevents the explicit mock backend from enabling.
        robot.connect(calibrate=False)
        positions = robot.get_observation()
        # Match the production connect()/enable() boundary check, which is
        # stricter than the running observation's 0.5-degree tolerance.
        for name, spec in passive.joints.items():
            position = positions[f"{name}.pos"]
            tolerance = robot.buses[name.split("_")[0]].position_lsb(name)
            if not spec.min_rad - tolerance <= position <= spec.max_rad + tolerance:
                raise ValueError(
                    f"{name}: startup pose {math.degrees(position):.4f} deg outside "
                    f"connect limits [{math.degrees(spec.min_rad):.4f}, "
                    f"{math.degrees(spec.max_rad):.4f}] deg "
                    f"(position tolerance {math.degrees(tolerance):.4f} deg); "
                    "no motors enabled. Adjust the supported arm pose before retrying."
                )
        return positions
    finally:
        robot.disconnect()


def recording_config(config, targets, args, run_root):
    from lerobot.configs.dataset import DatasetRecordConfig
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.scripts.lerobot_record import RecordConfig

    active = copy.deepcopy(config)
    for bus in active.buses.values():
        bus.allow_motion = True
    return RecordConfig(
        robot=active,
        teleop=ConstantLeaderConfig(id="software_constant_leader", targets=targets),
        dataset=DatasetRecordConfig(
            repo_id=args.repo_id, root=run_root / "dataset", no_stamp=True,
            single_task=f"TEST ONLY: synthetic constant {args.target} position targets; no human demonstration",
            fps=args.fps, episode_time_s=args.duration, num_episodes=args.episodes,
            reset_time_s=0, push_to_hub=False, video=True,
            num_image_writer_processes=0, num_image_writer_threads_per_camera=2,
            rgb_encoder=RGBEncoderConfig(vcodec="h264", preset="ultrafast", crf=23),
            encoder_threads=1,
        ),
        display_data=args.display_data, play_sounds=False,
    )


def verify_recording(config, targets, root, repo_id, episodes):
    """Reload native metadata, state/actions and first/last encoded RGB frames."""
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    dataset = LeRobotDataset(repo_id, root=root, video_backend="pyav")
    if dataset.num_episodes != episodes or len(dataset) == 0:
        raise AssertionError("The requested nonempty episodes were not finalized")
    names = list(targets)
    for key in ("action", "observation.state"):
        if dataset.features[key]["names"] != names:
            raise AssertionError(f"Wrong joint order: {key}")
        values = np.asarray(dataset.hf_dataset.with_format("numpy")[key])
        if values.shape != (len(dataset), len(names)) or not np.isfinite(values).all():
            raise AssertionError(f"Invalid recorded {key}")
        if key == "action":
            np.testing.assert_allclose(values, np.broadcast_to(list(targets.values()), values.shape), atol=1e-6)
    images = {}
    for index in {0, len(dataset) - 1}:
        sample = dataset[index]
        for name, cam in config.cameras.items():
            if not getattr(cam, "use_rgb", True):
                continue
            shape = tuple(sample[f"observation.images.{name}"].shape)
            if shape != (3, cam.height, cam.width):
                raise AssertionError(f"Wrong decoded image shape for {name}: {shape}")
            images[name] = list(shape)
    return {"episodes": dataset.num_episodes, "frames": len(dataset), "fps": dataset.fps,
            "action_shape": [len(names)], "state_shape": [len(names)],
            "decoded_rgb_shapes": images, "root": str(root)}


def make_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", type=Path, default=DEFAULT_CONFIG,
                        help="Production robot mapping or full recording YAML; unrelated fields are ignored")
    parser.add_argument("--target", choices=("current", "zero"), default="current",
                        help="Constant startup-pose hold (default), or all-zero rad position goals")
    parser.add_argument("--run", action="store_true", help="Enable follower motors and record; otherwise print plan only")
    parser.add_argument("--mock", action="store_true", help="Explicit all-mock test; never access physical devices")
    parser.add_argument("--cameras", nargs="+", help="Record only these configured cameras; default: all")
    parser.add_argument("--duration", type=float, default=10.0, help="Seconds per episode")
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--opencv-threads", type=int, default=1,
                        help="OpenCV pixel-processing threads; 1 avoids oversubscription with multiple cameras")
    parser.add_argument("--output-root", type=Path, help="New run directory (must not exist)")
    parser.add_argument("--repo-id", default="local/openapplearm_fake_leader")
    parser.add_argument("--display-data", action="store_true")
    return parser


def main(argv=None):
    parser = make_parser()
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration <= 0 or args.episodes <= 0 or args.fps <= 0:
        parser.error("duration, episodes and fps must be positive")
    if args.opencv_threads < 1:
        parser.error("opencv-threads must be positive")
    config = load_follower(args.robot_config)
    if args.cameras:
        unknown = set(args.cameras) - config.cameras.keys()
        if unknown:
            parser.error(f"Unknown cameras: {sorted(unknown)}; available: {list(config.cameras)}")
        config.cameras = {name: config.cameras[name] for name in args.cameras}
    run_root = (args.output_root or WORKSPACE / "OpenAppleArm_Dataset" /
                f"fake_leader_{datetime.now():%Y%m%d_%H%M%S_%f}").expanduser().resolve()
    if args.mock:
        config = mock_follower(config, run_root)
    plan = {"mode": "all_mock" if args.mock else "physical_follower",
            "target_mode": args.target, "duration_s": args.duration, "episodes": args.episodes,
            "fps": args.fps, "run_root": str(run_root), "robot": plain_data(draccus.encode(config)),
            "opencv_threads": args.opencv_threads,
            "gravity_feedforward": config.gravity_compensation, "will_enable_motors": args.run,
            "action_source": "constant software targets in rad; not measured positions or ACK",
            "observation_source": "follower feedback and camera frames"}
    print(yaml.safe_dump(plan, sort_keys=False, allow_unicode=True), flush=True)
    if not args.run:
        print("Plan only: no hardware opened. Add --run to enable and record; --mock for offline testing.")
        return None
    # Do not overwrite recordings, and never switch a failed real device to mock.
    if run_root.exists():
        raise FileExistsError(f"Run directory already exists: {run_root}")
    import cv2
    cv2.setNumThreads(args.opencv_threads)
    print("Reading startup pose without enabling; checking calibration and target step.", flush=True)
    positions = read_startup(config)
    targets = make_targets(config, positions, args.target)
    cfg = recording_config(config, targets, args, run_root)
    run_root.mkdir(parents=True, exist_ok=False)
    (run_root / "record_config.yaml").write_text(
        yaml.safe_dump(plain_data(draccus.encode(cfg)), sort_keys=False), encoding="utf-8")
    report = {**plan, "targets_rad": targets, "startup_positions_rad": positions,
              "passed": False, "physical_hardware_accessed": not args.mock}
    try:
        from lerobot.scripts.lerobot_record import record
        print(f"Starting official LeRobot record: position commands, zero target velocity; "
              f"gravity feedforward={config.gravity_compensation}.", flush=True)
        record(cfg)
        report["dataset_readback"] = verify_recording(
            config, targets, run_root / "dataset", args.repo_id, args.episodes)
        report["passed"] = True
    except BaseException as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        (run_root / "test_report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report["dataset_readback"], ensure_ascii=False, indent=2))
    return report


if __name__ == "__main__":
    main()

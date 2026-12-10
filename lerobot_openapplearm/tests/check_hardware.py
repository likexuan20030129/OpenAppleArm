"""Read-only hardware inspection, or an explicitly requested all-mock CLI smoke test.

No option in this script enables, moves, or zeros a physical motor. --mock-flow
runs upstream LeRobot teleoperate/record commands with mock buses and cameras.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback


PROJECT = Path(__file__).resolve().parents[1]
WORKSPACE = PROJECT.parent
DATASETS = WORKSPACE / "OpenAppleArm_Dataset"
CAMERAS = ("left_wrist", "right_wrist", "front")


def _version(package):
    try:
        return importlib.metadata.version(package)
    except importlib.metadata.PackageNotFoundError:
        return "not installed"


def _new_run_root(base):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = Path(base).expanduser().resolve() / f"mock_smoke_{stamp}"
    path.mkdir(parents=True, exist_ok=False)
    return path


def _mock_robot_config(calibration_dir):
    return {
        "type": "openapplearm", "id": "mock_smoke_follower",
        "calibration_format": "si",
        "calibration_dir": str(calibration_dir / "follower"),
        "buses": {side: {"backend": "mock", "channel": f"can{i}"}
                  for i, side in enumerate(("left", "right"))},
        "cameras": {name: {"type": "openapplearm_mock", "seed": i,
                           "fps": 30, "width": 160, "height": 120}
                    for i, name in enumerate(CAMERAS)},
    }


def _mock_teleop_config(calibration_dir):
    return {
        "type": "openapplearm_leader", "id": "mock_smoke_leader",
        "calibration_format": "si",
        "calibration_dir": str(calibration_dir / "leader"),
        "buses": {side: {"backend": "mock", "channel": f"can{i}"}
                  for i, side in enumerate(("left", "right"))},
    }


def _run_cli(module, config, run_root, name, timeout=180):
    import yaml
    config_path = run_root / f"{name}_config.yaml"
    config_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    command = [sys.executable, str(PROJECT / "tests/mock_devices.py"), module,
               f"--config_path={config_path}"]
    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONUNBUFFERED"] = "1"
    start = time.monotonic()
    completed = subprocess.run(command, cwd=PROJECT, env=env, capture_output=True,
                               text=True, encoding="utf-8", errors="replace", timeout=timeout)
    log = run_root / f"{name}.log"
    log.write_text(completed.stdout + "\n--- stderr ---\n" + completed.stderr, encoding="utf-8")
    result = {"command": command, "returncode": completed.returncode,
              "elapsed_s": round(time.monotonic()-start, 3), "log": str(log)}
    if completed.returncode:
        raise RuntimeError(f"Official {name} CLI failed ({completed.returncode}); see {log}\n"
                           + completed.stderr[-2500:])
    return result


def _from_template(filename, overrides):
    import yaml
    path = PROJECT / "configs" / filename
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError(f"Expected a LeRobot configuration mapping: {path}")
    def merge(destination, updates):
        for key, value in updates.items():
            if isinstance(value, dict) and isinstance(destination.get(key), dict):
                merge(destination[key], value)
            else:
                destination[key] = value
    merge(config, overrides)
    return config


def _as_numpy(value):
    import numpy as np
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return np.asarray(value)


def inspect_calibration(path):
    from lerobot_robot_openapplearm.config_robot import JOINT_NAMES
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or data.get("position_unit") != "rad" or data.get("torque_unit") != "N.m":
        raise AssertionError(f"Invalid SI calibration schema: {path}")
    if set(data.get("joints", {})) != set(JOINT_NAMES):
        raise AssertionError(f"Calibration does not cover all sixteen joints: {path}")
    for name, row in data["joints"].items():
        if row["direction"] not in (-1, 1) or row["min_rad"] >= row["max_rad"]:
            raise AssertionError(f"Invalid direction/range in calibration: {name}")
        if name.endswith("joint_4") and row["min_rad"] < 0:
            raise AssertionError("Calibration crosses the J4 zero mechanical stop")
    return {"path": str(path), "joints": len(data["joints"]),
            "schema_version": 1, "position_unit": "rad", "torque_unit": "N.m"}


def inspect_recording(dataset_root, repo_id, expected_episodes=2, fps=15):
    import av
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot_robot_openapplearm.config_robot import JOINT_NAMES, default_joints

    dataset = LeRobotDataset(repo_id, root=dataset_root, video_backend="pyav")
    if dataset.num_episodes != expected_episodes:
        raise AssertionError(f"Expected {expected_episodes} finalized episodes, got {dataset.num_episodes}")
    if len(dataset) < expected_episodes * 3:
        raise AssertionError(f"Too few recorded frames: {len(dataset)}")
    wanted_names = [f"{n}.pos" for n in JOINT_NAMES]
    for key in ("action", "observation.state"):
        names = dataset.features[key].get("names")
        if names != wanted_names:
            raise AssertionError(f"Wrong joint order for {key}: {names}")
    actions, episodes, indices, stamps = [], [], [], []
    pixels = {name: [] for name in CAMERAS}
    for i in range(len(dataset)):
        item = dataset[i]
        action = _as_numpy(item["action"]).reshape(-1)
        state = _as_numpy(item["observation.state"]).reshape(-1)
        if action.shape != (16,) or state.shape != (16,):
            raise AssertionError(f"Wrong joint tensor shapes: {action.shape}, {state.shape}")
        if not np.isfinite(action).all() or not np.isfinite(state).all():
            raise AssertionError("Dataset contains non-finite joint values")
        actions.append(action)
        episodes.append(int(_as_numpy(item["episode_index"]).item()))
        indices.append(int(_as_numpy(item["frame_index"]).item()))
        stamps.append(float(_as_numpy(item["timestamp"]).item()))
        for name in CAMERAS:
            image = _as_numpy(item[f"observation.images.{name}"])
            if image.shape != (3, 120, 160):
                raise AssertionError(f"Wrong decoded video shape {name}: {image.shape}")
            if not np.isfinite(image).all():
                raise AssertionError(f"Invalid decoded pixels for {name}")
            pixels[name].append(image.astype(float))
    actions = np.stack(actions)
    specs = default_joints()
    neutral = np.zeros(len(JOINT_NAMES))
    neutral[JOINT_NAMES.index('left_gripper')] = specs['left_gripper'].max_rad
    neutral[JOINT_NAMES.index('right_gripper')] = specs['right_gripper'].min_rad
    if np.max(np.abs(actions - neutral)) >= .2:
        raise AssertionError("Mock action magnitude violates the small SI trajectory")
    for name, spec in specs.items():
        values = actions[:, JOINT_NAMES.index(name)]
        if np.min(values) < spec.min_rad-1e-6 or np.max(values) > spec.max_rad+1e-6:
            raise AssertionError(f"Recorded action crosses the V2 joint limits: {name}")
        if np.ptp(values) < .0001:
            raise AssertionError(f"Leader joint did not vary during recording: {name}")
    # Both mock arms use the same trajectory, with only a small sequential-connect phase offset.
    np.testing.assert_allclose(actions[:, :7], actions[:, 8:15], atol=.005)
    # Official V2 finger joints use opposite angle signs on the two sides.
    np.testing.assert_allclose(actions[:, 7], -actions[:, 15], atol=.005)
    for episode in range(expected_episodes):
        rows = [i for i, value in enumerate(episodes) if value == episode]
        np.testing.assert_array_equal(np.asarray(indices)[rows], np.arange(len(rows)))
        np.testing.assert_allclose(np.asarray(stamps)[rows], np.arange(len(rows))/fps, atol=1e-6)
    changes = {}
    for name, images in pixels.items():
        delta = float(np.mean(np.abs(images[-1]-images[0])))
        if delta <= .005:
            raise AssertionError(f"Recorded video did not change: {name}, delta={delta}")
        changes[name] = delta
    if np.array_equal(pixels["left_wrist"][0], pixels["right_wrist"][0]):
        raise AssertionError("Two distinct mock camera streams became identical")
    video_files = sorted(Path(dataset_root).glob("videos/**/*.mp4"))
    if len(video_files) < 3:
        raise AssertionError(f"Expected three encoded video streams, found {video_files}")
    streams = []
    for video in video_files:
        with av.open(str(video)) as container:
            decoded_count = sum(1 for _ in container.decode(video=0))
        if decoded_count < 1:
            raise AssertionError(f"Finalized MP4 has no decodable frames: {video}")
        streams.append({"path": str(video), "decoded_frames": decoded_count})
    if not (Path(dataset_root)/"meta/info.json").is_file() or not list(Path(dataset_root).glob("data/**/*.parquet")):
        raise AssertionError("Dataset finalization did not produce its metadata/parquet files")
    return {
        "repo_id": repo_id, "root": str(dataset_root), "episodes": dataset.num_episodes,
        "frames": len(dataset), "fps": dataset.fps, "action_shape": [16],
        "state_shape": [16], "decoded_rgb_shape": [3, 120, 160],
        "joint_names": wanted_names, "video_mean_absolute_changes": changes,
        "action_peak_rad": float(np.max(np.abs(actions))), "videos": streams,
        "timestamp_rule": "frame_index / fps (LeRobot sampling timeline, not hardware exposure sync)",
        "observation_source": "follower public API test-double positions via get_observation() (rad)",
        "action_source": "passive leader queries with leader-to-follower position mapping (rad)",
    }


def run_mock_flow(base=DATASETS):
    run_root = _new_run_root(base)
    # Keep model and dataset caches inside the workspace.
    for key, relative in {
        "HF_HOME": ".hf", "HF_LEROBOT_HOME": ".hf/lr",
        "HF_DATASETS_CACHE": ".hf/ds", "HF_HUB_CACHE": ".hf/hub",
    }.items():
        path = WORKSPACE / relative
        path.mkdir(parents=True, exist_ok=True)
        os.environ[key] = str(path)
    report = {
        "mode": "all_mock", "physical_hardware_accessed": False,
        "motor_backend": "Public LeRobot motor API test double (no physical CAN access)",
        "mock_devices": "tests/mock_devices.py (registered only by test entrypoints)",
        "python": sys.executable, "lerobot": _version("lerobot"),
        "torch": _version("torch"),
        "root": str(run_root), "checks": {}, "passed": False,
        "dataset_cache": os.environ["HF_DATASETS_CACHE"],
    }
    report_path = run_root / "test_report.json"
    try:
        calibration = run_root / "calibration"
        for key, config in (("robot", _mock_robot_config(calibration)),
                            ("teleop", _mock_teleop_config(calibration))):
            result = _run_cli("lerobot.scripts.lerobot_calibrate", {key: config},
                              run_root, f"calibrate_{key}")
            result["calibration"] = inspect_calibration(
                Path(config["calibration_dir"]) / f"{config['id']}.json")
            report["checks"][f"official_calibrate_{key}"] = result
        teleop_cfg = _from_template("teleoperate.yaml", {"robot": _mock_robot_config(calibration),
                      "teleop": _mock_teleop_config(calibration),
                      "fps": 30, "teleop_time_s": .8, "display_data": False})
        report["checks"]["official_teleoperate"] = _run_cli(
            "lerobot.scripts.lerobot_teleoperate", teleop_cfg, run_root, "teleoperate")
        repo_id = "local/openapplearm_mock_smoke"
        dataset_root = run_root / "dataset"
        record_cfg = _from_template("record.yaml", {"robot": _mock_robot_config(calibration),
                      "teleop": _mock_teleop_config(calibration),
                      "display_data": False, "play_sounds": False,
                      "dataset": {"repo_id": repo_id, "root": str(dataset_root),
                                  "single_task": "offline mock bimanual one-to-one demonstration",
                                  "fps": 15, "num_episodes": 2, "episode_time_s": .6,
                                  "reset_time_s": 0, "video": True, "push_to_hub": False,
                                  "no_stamp": True, "num_image_writer_processes": 0,
                                  "num_image_writer_threads_per_camera": 1,
                                  "rgb_encoder": {"vcodec": "h264", "preset": "ultrafast"},
                                  "encoder_threads": 1}})
        report["checks"]["official_record"] = _run_cli(
            "lerobot.scripts.lerobot_record", record_cfg, run_root, "record")
        report["checks"]["dataset_readback"] = inspect_recording(dataset_root, repo_id)
        report["passed"] = True
    except BaseException as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        report["traceback"] = traceback.format_exc()
        raise
    finally:
        report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"Mock flow report: {report_path}")
    return report


def read_only_check(args):
    from lerobot_robot_openapplearm.config_robot import default_joints
    from lerobot_robot_openapplearm.motor_bus import BusConfig, MotorBus

    if args.backend == "mock":
        from mock_devices import register_mock_devices
        register_mock_devices()
    specs = {n: s for n, s in default_joints(leader=args.leader).items() if n.startswith(args.side+"_")}
    config = BusConfig(backend=args.backend, channel=args.interface or ("can0" if args.side == "left" else "can1"), bitrate=args.bitrate,
                       data_bitrate=args.data_bitrate, fd=not args.classic_can,
                       allow_motion=False)
    bus = MotorBus(config, specs, role="leader" if args.leader else "follower")
    states, errors = {}, {}
    try:
        bus.native.connect(handshake=False)
        for name in specs:
            try:
                states.update(bus.read_states([name]))
            except (ConnectionError, TimeoutError) as exc:
                errors[name] = str(exc)
        rows = {n: {"position_rad": s.position, "velocity_rad_s": s.velocity,
                    "torque_nm": s.torque, "temperature_c": s.temperature,
                    "host_read_elapsed_ms": (time.monotonic()-s.timestamp)*1000}
                for n, s in states.items()}
        print(json.dumps({"mode": "read_only", "backend": args.backend, "interface": config.channel,
                          "models": {n: spec.model for n, spec in specs.items()},
                          "states": rows, "errors": errors,
                          "motor_bus": "LeRobot DamiaoMotorsBus SI adapter"}, indent=2))
    finally:
        if bus.native.is_connected:
            bus.native.disconnect(disable_torque=False)
    if errors:
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mock-flow", action="store_true", help="Run complete official CLI flows using mock motors and video only")
    parser.add_argument("--output-root", type=Path, default=DATASETS)
    parser.add_argument("--backend", choices=("mock", "socketcan"), default=None)
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--interface", help="Linux interface name; default left=can0, right=can1; verify wiring")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    parser.add_argument("--data-bitrate", type=int, default=5_000_000)
    parser.add_argument("--classic-can", action="store_true")
    parser.add_argument("--leader", action="store_true", help="Inspect DM-H3510 leaders instead of the OpenArm V2 followers")
    args = parser.parse_args()
    if args.mock_flow:
        if args.backend not in (None, "mock"):
            parser.error("--mock-flow requires --backend mock; it cannot touch physical hardware")
        report = run_mock_flow(args.output_root)
        print(f"PASS: {report['checks']['dataset_readback']['frames']} frames, three RGB streams, two episodes")
    else:
        args.backend = args.backend or "socketcan"
        read_only_check(args)


if __name__ == "__main__":
    main()

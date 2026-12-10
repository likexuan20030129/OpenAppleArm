"""Replay one local LeRobot v3 episode's measured joint positions on OpenAppleArm."""

import argparse
from contextlib import nullcontext
import csv
from datetime import datetime
import json
import logging
import math
from pathlib import Path
from time import monotonic, sleep

import numpy as np
import pyarrow.parquet as pq
from lerobot.robots.utils import make_robot_from_config

from record_with_fake_leader import WORKSPACE, load_follower, read_startup
from replay_plot import live_plot


DEFAULT_DATASET = WORKSPACE / "OpenAppleArm_Dataset" / "fake_leader_20261210_155832_157738" / "dataset"
STATE = "observation.state"
TRACE_DIR = WORKSPACE / "lerobot_openapplearm" / "calibration" / "logs"


def load_episode(root, episode, config):
    info = json.loads((root / "meta/info.json").read_text(encoding="utf-8"))
    if info["codebase_version"] != "v3.0" or info["robot_type"] != "openapplearm":
        raise ValueError("Expected a local LeRobot v3.0 OpenAppleArm dataset")
    if not 0 <= episode < info["total_episodes"]:
        raise ValueError(f"Episode index out of range: {episode}")
    names = info["features"][STATE]["names"]
    specs = {f"{name}.pos": spec for name, spec in config.joints.items()}
    if len(names) != len(specs) or set(names) != set(specs):
        raise ValueError("Dataset joint names do not match the configured follower")

    files = sorted((root / "data").glob("chunk-*/file-*.parquet"))
    if not files:
        raise FileNotFoundError(f"No episode data under {root / 'data'}")
    table = pq.read_table(
        files, columns=["frame_index", "timestamp", STATE],
        filters=[("episode_index", "=", episode)],
    ).sort_by("frame_index")
    count = table.num_rows
    if count == 0 or table["frame_index"].to_pylist() != list(range(count)):
        raise ValueError("Episode has missing or duplicate frame indices")
    times = np.asarray(table["timestamp"].to_pylist(), dtype=float)
    states = np.asarray(table[STATE].to_pylist(), dtype=float)
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Episode timestamps must be finite and strictly increasing")
    if states.shape != (count, len(names)) or not np.isfinite(states).all():
        raise ValueError("Invalid joint position values in observation.state")
    for name, values in zip(names, states.T, strict=True):
        spec = specs[name]
        if np.any((values < spec.min_rad) | (values > spec.max_rad)):
            raise ValueError(f"{name}: recorded position outside configured joint limits")
        if np.any(np.abs(np.diff(values)) >= config.max_target_step_rad):
            raise ValueError(f"{name}: step between recorded positions exceeds the target step budget")
    return names, times - times[0], states, info["fps"]


def write_trace(file, samples):
    writer = csv.writer(file)
    writer.writerow([
        "phase", "frame_index", "dataset_time_s", "command_start_s", "command_return_s",
        "observed_s", "joint", "target_rad", "submitted_rad", "measured_rad", "error_rad",
    ])
    for timing, target, submitted, measured in samples:
        for name, requested in target.items():
            writer.writerow((*timing, name, requested, submitted[name], measured[name],
                             measured[name] - submitted[name]))


def sample_command(robot, target, interval, started, phase, frame, dataset_time):
    issued_at = monotonic()
    submitted = robot.send_action(target)
    returned_at = monotonic()
    sleep(max(0.0, issued_at + interval - monotonic()))
    # Read the latest CAN snapshot at the end of this command's interval.
    measured = robot.get_observation()
    timing = (phase, frame, dataset_time, issued_at - started, returned_at - started, monotonic() - started)
    return timing, target, submitted, measured


def approach_first_frame(robot, first, period, duration, started, record):
    present = robot.get_observation()
    initial = {}
    for name in first:
        spec = robot.config.joints[name.removesuffix(".pos")]
        # A measured position may be just outside a command boundary by one
        # encoder step. Interpolate within the configured command limits.
        initial[name] = min(max(present[name], spec.min_rad), spec.max_rad)
    travel = max(abs(first[name] - position) for name, position in initial.items())
    # Smoothstep's maximum slope is 1.5. Keep each step below half the
    # driver's configured target-jump limit, including if duration is short.
    steps = max(1, math.ceil(duration / period), math.ceil(3 * travel / robot.config.max_target_step_rad))
    print(f"Approaching first frame over {steps * period:.2f} s, largest move {math.degrees(travel):.2f}°",
          flush=True)
    for step in range(1, steps + 1):
        progress = step / steps
        blend = progress * progress * (3 - 2 * progress)
        target = first if step == steps else {
            name: position + blend * (first[name] - position) for name, position in initial.items()
        }
        sample = sample_command(robot, target, period, started, "approach", None, None)
        record(sample)

    timing, _, submitted, measured = sample
    deadline = monotonic() + 2.0
    while True:
        errors = {name: abs(measured[name] - goal) for name, goal in first.items()}
        worst = max(errors, key=errors.get)
        error_deg = math.degrees(errors[worst])
        if error_deg <= 3.0:
            print(f"First frame reached: {worst} differs by {error_deg:.2f}°", flush=True)
            return
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise RuntimeError(f"First frame not reached: {worst} still differs by {error_deg:.2f}°")
        sleep(min(period, remaining))
        measured = robot.get_observation()
        record((("approach_hold", *timing[1:-1], monotonic() - started), first, submitted, measured))


def replay(robot, targets, times, period, speed, samples, settle_s=0.0, approach_s=0.0, publish=None):
    def record(sample):
        samples.append(sample)
        if publish is not None:
            publish(sample)

    try:
        robot.connect()
        started = monotonic()
        if approach_s > 0:
            approach_first_frame(robot, targets[0], period, approach_s, started, record)
        replay_started = monotonic()
        for i, target in enumerate(targets):
            interval = times[i + 1] - times[i] if i + 1 < len(times) else period
            sample = sample_command(robot, target, interval / speed, started, "replay", i, times[i])
            record(sample)

        replay_duration = monotonic() - replay_started
        timing, target, submitted, measured = sample
        # The existing background thread continues holding the last command.
        settle_until = monotonic() + settle_s
        while (remaining := settle_until - monotonic()) > 0:
            sleep(min(period, remaining))
            measured = robot.get_observation()
            record((("settle", *timing[1:-1], monotonic() - started), target, submitted, measured))
        errors = {name: abs(measured[name] - goal) for name, goal in submitted.items()}
        worst_joint = max(errors, key=errors.get)
        return {"frames_submitted": len(targets), "elapsed_s": round(replay_duration, 3),
                "final_max_error_joint": worst_joint,
                "final_max_position_error_deg": round(math.degrees(errors[worst_joint]), 3)}
    finally:
        robot.disconnect()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET, help="Local LeRobot dataset root")
    parser.add_argument("--robot-config", type=Path, help="Follower YAML; defaults to record_config.yaml alongside dataset/")
    parser.add_argument("--episode", type=int, default=0)
    parser.add_argument("--speed", type=float, default=0.5, help="Playback rate multiplier (default: 0.5)")
    parser.add_argument("--trace-csv", type=Path, help="CSV destination for --run; defaults to a timestamped file in the test logs")
    parser.add_argument("--settle", type=float, default=0.0, help="Seconds to hold and sample the final target after replay")
    parser.add_argument("--approach-duration", type=float, default=0.0,
                        help="Seconds to move smoothly toward the first frame before replay (0 skips the approach)")
    parser.add_argument("--plot", action="store_true", help="Show live target and measured positions in a desktop window")
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--inspect", action="store_true", help="Compare current pose with the first frame without enabling")
    operation.add_argument("--run", action="store_true", help="Enable both arms and grippers and replay once")
    args = parser.parse_args(argv)
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be finite and positive")
    if not math.isfinite(args.settle) or args.settle < 0:
        parser.error("--settle must be finite and nonnegative")
    if not math.isfinite(args.approach_duration) or args.approach_duration < 0:
        parser.error("--approach-duration must be finite and nonnegative")
    if args.plot and not args.run:
        parser.error("--plot requires --run")
    logging.basicConfig(level=logging.INFO)

    root = args.dataset.expanduser().resolve()
    config = load_follower(args.robot_config or root.parent / "record_config.yaml")
    config.cameras = {}
    if not config.gravity_compensation:
        raise ValueError("Replay requires gravity_compensation=true in the follower configuration")
    names, times, states, fps = load_episode(root, args.episode, config)
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("Dataset fps must be finite and positive")
    duration = (times[-1] + 1 / fps) / args.speed
    if not math.isfinite(duration):
        raise ValueError("Playback duration is too large")
    targets = [dict(zip(names, map(float, row), strict=True)) for row in states]
    print(json.dumps({"dataset": str(root), "episode": args.episode, "source": STATE,
                      "frames": len(targets), "speed": args.speed, "planned_duration_s": round(duration, 3),
                      "approach_duration_s": args.approach_duration,
                      "first_pose_deg": {name: round(math.degrees(q), 2) for name, q in targets[0].items()},
                      "max_travel_deg": {name: round(math.degrees(span), 2)
                                         for name, span in zip(names, np.ptp(states, axis=0), strict=True)}},
                     indent=2), flush=True)
    if args.inspect:
        current = read_startup(config)
        differences = {name: round(math.degrees(target - current[name]), 2)
                       for name, target in targets[0].items()}
        print(json.dumps({"first_frame_delta_deg": differences}, indent=2), flush=True)
    if args.run:
        for bus in config.buses.values():
            bus.allow_motion = True
        trace_path = args.trace_csv or TRACE_DIR / f"replay_observation_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
        trace_path = trace_path.expanduser().resolve()
        trace_path.parent.mkdir(parents=True, exist_ok=True)
        samples = []
        plotting = live_plot(names) if args.plot else nullcontext()
        with trace_path.open("x", newline="", encoding="utf-8") as file, plotting as publish:
            print(f"Tracking trace: {trace_path}", flush=True)
            try:
                result = replay(make_robot_from_config(config), targets, times, 1 / fps, args.speed,
                                samples, settle_s=args.settle, approach_s=args.approach_duration, publish=publish)
            finally:
                write_trace(file, samples)
        print(json.dumps(result, indent=2), flush=True)


if __name__ == "__main__":
    main()

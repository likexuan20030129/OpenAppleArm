#!/usr/bin/env python3
"""Reapply local Damiao MIT, leader model and explicit calibration patches."""
from importlib.metadata import distribution
from pathlib import Path
import shutil
import subprocess


def apply_patch(target, patch, backup_suffix):
    command = ["patch", "--batch", str(target), str(patch)]
    check = subprocess.run(command + ["--forward", "--dry-run"], capture_output=True, text=True)
    if check.returncode:
        reverse = subprocess.run(command + ["--reverse", "--dry-run"], capture_output=True, text=True)
        if reverse.returncode:
            raise RuntimeError(f"Installed source differs from {patch.name}:\n{check.stdout}{check.stderr}")
        print(f"LeRobot patch already applied: {target}")
        return
    backup = target.with_suffix(backup_suffix)
    if not backup.exists():
        shutil.copy2(target, backup)
    subprocess.run(command + ["--forward"], check=True)
    print(f"Applied {patch.name}: {target}\nOriginal source: {backup}")


def is_applied(target, patch):
    return subprocess.run(
        ["patch", "--batch", str(target), str(patch), "--reverse", "--dry-run"],
        capture_output=True, text=True,
    ).returncode == 0


def main():
    package = distribution("lerobot")
    if package.version != "0.7.0":
        raise RuntimeError(f"Local patches target LeRobot 0.7.0, installed: {package.version}")
    patch_dir = Path(__file__).resolve().parents[1] / "patches"
    damiao = Path(package.locate_file("lerobot/motors/damiao/damiao.py")).resolve()
    feedback_patch = patch_dir / "lerobot-0.7.0-damiao-feedback.patch"
    if is_applied(damiao, feedback_patch):
        print(f"LeRobot MIT and feedback patches already applied: {damiao}")
    else:
        apply_patch(damiao, patch_dir / "lerobot-0.7.0-damiao-mit.patch", ".py.before_openapplearm_mit")
        apply_patch(damiao, feedback_patch, ".py.before_openapplearm_feedback")
    apply_patch(damiao, patch_dir / "lerobot-0.7.0-damiao-leader.patch", ".py.before_openapplearm_leader")
    leader = Path(package.locate_file("lerobot/teleoperators/openarm_leader/openarm_leader.py")).resolve()
    leader_flash = patch_dir / "lerobot-0.7.0-leader-flash.patch"
    if not is_applied(leader, leader_flash):
        apply_patch(leader, patch_dir / "lerobot-0.7.0-openarm-leader-connect.patch", ".py.before_openapplearm_connect")
    apply_patch(leader, leader_flash, ".py.before_openapplearm_flash")
    for source, patch_name, backup_suffix in (
        ("lerobot/motors/damiao/tables.py",
         "lerobot-0.7.0-dmh3510-limits.patch", ".py.before_openapplearm_dmh3510"),
        ("lerobot/teleoperators/openarm_leader/config_openarm_leader.py",
         "lerobot-0.7.0-openarm-leader-dmh3510.patch", ".py.before_openapplearm_dmh3510"),
        ("lerobot/teleoperators/openarm_leader/config_openarm_leader.py",
         "lerobot-0.7.0-leader-flash-config.patch", ".py.before_openapplearm_flash"),
        ("lerobot/teleoperators/bi_openarm_leader/bi_openarm_leader.py",
         "lerobot-0.7.0-bi-leader-flash.patch", ".py.before_openapplearm_flash"),
        ("lerobot/robots/openarm_follower/openarm_follower.py",
         "lerobot-0.7.0-openarm-follower-connect.patch", ".py.before_openapplearm_connect"),
        ("lerobot/scripts/lerobot_record.py", "lerobot-0.7.0-record-no-leader.patch", ".py.before_openapplearm_no_leader"),
    ):
        target = Path(package.locate_file(source)).resolve()
        apply_patch(target, patch_dir / patch_name, backup_suffix)


if __name__ == "__main__":
    main()

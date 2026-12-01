#!/usr/bin/env python3
"""Reapply the additive Damiao MIT API extension after installing LeRobot."""
from importlib.metadata import distribution
from pathlib import Path
import shutil
import subprocess


def main():
    package = distribution("lerobot")
    if package.version != "0.7.0":
        raise RuntimeError(f"MIT patch targets LeRobot 0.7.0, installed: {package.version}")
    target = Path(package.locate_file("lerobot/motors/damiao/damiao.py")).resolve()
    patch = Path(__file__).resolve().parents[1] / "patches/lerobot-0.7.0-damiao-mit.patch"
    command = ["patch", "--batch", str(target), str(patch)]
    check = subprocess.run(command + ["--forward", "--dry-run"], capture_output=True, text=True)
    if check.returncode:
        reverse = subprocess.run(command + ["--reverse", "--dry-run"], capture_output=True, text=True)
        if reverse.returncode:
            raise RuntimeError(f"Installed Damiao source differs from the patch:\n{check.stdout}{check.stderr}")
        print(f"LeRobot MIT extension already applied: {target}")
        return
    backup = target.with_suffix(".py.before_openapplearm_mit")
    if not backup.exists():
        shutil.copy2(target, backup)
    subprocess.run(command + ["--forward"], check=True)
    print(f"Extended LeRobot Damiao API: {target}\nOriginal source: {backup}")


if __name__ == "__main__":
    main()

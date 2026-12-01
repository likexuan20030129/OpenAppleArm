#!/usr/bin/env bash
# Install only into this project's virtual environment.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_dir"
if [[ ! -x .venv/bin/python ]]; then
    python_bin="${OPENAPPLEARM_PYTHON:-python3.12}"
    "$python_bin" -c 'import sys; assert sys.version_info[:2] == (3, 12), "Python 3.12 is required"'
    "$python_bin" -m venv .venv
fi
.venv/bin/python -c 'import sys; assert sys.version_info[:2] == (3, 12), "The project environment must use Python 3.12"'
.venv/bin/python -m ensurepip --upgrade
.venv/bin/python -m pip install --config-settings editable_mode=compat -r requirements.txt
.venv/bin/python scripts/apply_lerobot_mit_patch.py
.venv/bin/python -m pip check
.venv/bin/python -c 'import lerobot, can, torch, cv2, av, pyrealsense2, transformers, accelerate, diffusers; print("Core libraries imported")'
.venv/bin/python -c 'from torchcodec.decoders import VideoDecoder; print("Video decoding libraries imported")' || {
    echo "TorchCodec needs system FFmpeg shared libraries: sudo apt-get install -y ffmpeg" >&2
    exit 1
}
printf '\nEnvironment ready. Activate with: source %s/.venv/bin/activate\n' "$project_dir"

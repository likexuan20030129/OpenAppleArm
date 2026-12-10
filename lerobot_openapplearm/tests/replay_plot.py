"""Draw replay telemetry in a separate Tk process on the local desktop."""

from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys


@contextmanager
def live_plot(joints):
    process = subprocess.Popen(
        [sys.executable, str(Path(__file__).resolve()), *joints],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        bufsize=0, start_new_session=True,
    )
    with process.stdin, process.stdout:
        ready, _, _ = select.select([process.stdout], [], [], 8)
        if not ready or process.stdout.readline().strip() != b"ready":
            if process.poll() is None:
                process.terminate()
            process.wait()
            raise RuntimeError("Could not open the live plot. Check Tk and the local desktop display.")

        fd = process.stdin.fileno()
        os.set_blocking(fd, False)
        connected = True

        def publish(sample):
            nonlocal connected
            if not connected:
                return
            timing, desired, _, measured = sample
            record = (timing[0], timing[-1], [desired[n] for n in joints], [measured[n] for n in joints])
            data = (json.dumps(record, separators=(",", ":")) + "\n").encode()
            try:
                # One sample fits in an atomic Linux pipe write. If the UI
                # falls behind, only its copy may be dropped; CSV keeps it.
                os.write(fd, data)
            except BlockingIOError:
                pass
            except BrokenPipeError:
                connected = False

        yield publish
    # EOF marks the end of telemetry. Leave the final view open for review.


def show(joints):
    import tkinter as tk

    window = tk.Tk()
    window.title("OpenAppleArm replay · live joint positions")
    window.geometry(f"{min(1360, window.winfo_screenwidth() - 80)}x{min(920, window.winfo_screenheight() - 100)}")
    window.minsize(640, 440)
    status = tk.Label(window, text="Waiting for replay", anchor="w", padx=12, pady=8)
    status.pack(fill="x")
    canvas = tk.Canvas(window, background="#eff3f7", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    desired_color, measured_color = "#1557b6", "#d35400"
    phases = {"approach": "Preparing start pose", "approach_hold": "Waiting for start pose",
              "replay": "Replaying trajectory", "settle": "Holding final pose"}
    times, desired, measured = [], [[] for _ in joints], [[] for _ in joints]
    phase = "waiting"
    partial = b""
    finished = False
    fd = sys.stdin.fileno()
    os.set_blocking(fd, False)

    def redraw(_event=None):
        canvas.delete("all")
        columns = min(4, len(joints))
        rows = math.ceil(len(joints) / columns)
        width = canvas.winfo_width() / columns
        height = canvas.winfo_height() / rows
        if width < 80 or height < 65:
            return
        xmax = max(1.0, math.ceil(times[-1])) if times else 1.0
        for index, name in enumerate(joints):
            x, y = (index % columns) * width, (index // columns) * height
            left, top, right, bottom = x + 49, y + 26, x + width - 15, y + height - 25
            canvas.create_rectangle(x + 4, y + 4, x + width - 4, y + height - 4,
                                    fill="white", outline="#d0dae4")
            title = name.removesuffix(".pos").replace("_joint_", " J").replace("_", " ").title()
            canvas.create_text(x + 12, y + 15, anchor="w", text=title, fill="#24374d")
            canvas.create_line(left, top, left, bottom, right, bottom, fill="#9caebb")
            canvas.create_text(left, bottom + 10, anchor="w", text="0", fill="#45566a")
            canvas.create_text(right, bottom + 10, anchor="e", text=f"{xmax:.0f} s", fill="#45566a")
            if not times:
                continue
            target, actual = desired[index], measured[index]
            lo, hi = min(min(target), min(actual)), max(max(target), max(actual))
            margin = max(.15, (hi - lo) * .07)
            lo, hi = lo - margin, hi + margin
            for y_axis, value in ((top, hi), (bottom, lo)):
                canvas.create_text(left - 4, y_axis, anchor="e", text=f"{value:.1f}°", fill="#45566a")
            for values, color, dash in ((target, desired_color, (4, 3)), (actual, measured_color, ())):
                points = [(left + t / xmax * (right - left), bottom - (v - lo) / (hi - lo) * (bottom - top))
                          for t, v in zip(times, values, strict=True)]
                if len(points) > 1:
                    canvas.create_line(*points, fill=color, width=2, dash=dash)
                else:
                    px, py = points[0]
                    canvas.create_oval(px - 2, py - 2, px + 2, py + 2, fill=color, outline="")
        label = "Replay ended" if finished else phases.get(phase, "Waiting for replay")
        status.config(text=f"{label}    |    Blue dashed: target    Orange: measured    |    degrees")

    def poll():
        nonlocal partial, phase, finished
        changed = False
        while True:
            try:
                data = os.read(fd, 65536)
            except BlockingIOError:
                break
            if not data:
                finished = changed = True
                break
            lines = (partial + data).split(b"\n")
            partial = lines.pop()
            for line in lines:
                phase, observed, target, actual = json.loads(line)
                times.append(observed)
                for index, (wanted, read) in enumerate(zip(target, actual, strict=True)):
                    desired[index].append(math.degrees(wanted))
                    measured[index].append(math.degrees(read))
                changed = True
        if changed:
            redraw()
        if not finished:
            window.after(100, poll)

    canvas.bind("<Configure>", redraw)
    window.update()
    print("ready", flush=True)
    window.after(100, poll)
    window.mainloop()


if __name__ == "__main__":
    show(sys.argv[1:])

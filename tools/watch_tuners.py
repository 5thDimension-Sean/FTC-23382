"""Save completed Axon, flywheel and intake runs over ADB."""

import argparse
import csv
import os
from pathlib import Path
import re
from statistics import median
import subprocess
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from plot_flywheel import plot_runs
from plot_intake import plot_intake


def plot_axon(path):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("No servo sample was started")
    t, target, command, position = [
        [float(row[key]) for row in rows]
        for key in ("time_s", "target_deg", "command_deg", "servo_position")
    ]
    fig, (angles, output) = plt.subplots(2, 1, figsize=(9, 5), sharex=True,
                                       height_ratios=[2, 1], layout="constrained")
    rates = [abs((command[i] - command[i-1]) / (t[i] - t[i-1]))
             for i in range(1, len(t)) if t[i] > t[i-1] and command[i] != command[i-1]]
    rate = f"  /  Command ramp {median(rates):.0f}°/s" if rates else ""
    angles.set_title(f"Axon  /  {path.stem}{rate}  /  No measured angle")
    angles.step(t, target, where="post", label="Target", color="#64748b", linestyle="--")
    angles.plot(t, command, label="Command", color="#0369a1")
    angles.legend(loc="upper right")
    angles.set_ylabel("Ring angle (°)")
    output.plot(t, position, color="#0f766e")
    output.set_ylabel("Servo command\n(0–1)")
    output.set_xlabel("Elapsed time (s)")
    for ax in (angles, output):
        ax.grid(alpha=0.2)
    return fig


def adb(*args):
    result = subprocess.run(["adb", *args], capture_output=True, text=True, timeout=20)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip() or "ADB unavailable")
    return result.stdout.splitlines()


def select_hub():
    if os.environ.get("ANDROID_SERIAL"):
        return os.environ["ANDROID_SERIAL"]
    hubs = []
    for line in adb("devices", "-l"):
        fields = line.split()
        if len(fields) >= 2 and fields[1] == "device" and "model:Control_Hub" in line:
            hubs.append(fields[0])
    if not hubs:
        raise RuntimeError("Waiting for an authorized Control Hub")
    if len(hubs) > 1:
        # USB and Wi-Fi can both refer to the same physical Hub.
        ids = {tuple(adb("-s", hub, "shell", "getprop", "ro.serialno")) for hub in hubs}
        if len(ids) != 1 or next(iter(ids)) in ((), ("",), ("unknown",)):
            raise RuntimeError("Multiple Control Hubs found. Set ANDROID_SERIAL to select one")
    return min(hubs, key=lambda serial: ":" in serial)


def sync(folder, local=False):
    if not local:
        serial = select_hub()
    for device, plot in (("intake", plot_intake), ("axon", plot_axon),
                         ("flywheel", lambda path: plot_runs([path]))):
        dest = folder / device
        dest.mkdir(parents=True, exist_ok=True)
        remote = f"/sdcard/FIRST/{device}"
        if not local:
            names = adb("-s", serial, "shell", f"if [ -d {remote} ]; then ls -1 {remote}; fi")
            for name in names:
                if re.fullmatch(r"run-\d+\.csv", name) and not (dest / name).exists():
                    temp = dest / (name + ".part")
                    adb("-s", serial, "pull", f"{remote}/{name}", str(temp))
                    temp.replace(dest / name)
        for path in sorted(dest.glob("run-*.csv")):
            png = path.with_suffix(".png")
            if png.exists() and png.stat().st_mtime >= path.stat().st_mtime:
                continue
            try:
                fig = plot(path)
                fig.savefig(png, dpi=160)
                print(f"Saved {png}", flush=True)
            except (KeyError, ValueError, TypeError) as exc:
                print(f"Skipping {path} ({exc})")
            finally:
                plt.close("all")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("tuner-plots"))
    parser.add_argument("--once", action="store_true", help="Fetch and plot once, then exit")
    parser.add_argument("--local", action="store_true", help="Plot local files once without ADB")
    args = parser.parse_args()
    if args.local or args.once:
        sync(args.output, args.local)
        print("Sync complete.")
        return
    print(f"Watching for completed runs. Saving to {args.output.resolve()}. Ctrl+C stops.")
    previous = None
    while True:
        try:
            sync(args.output)
            if previous != "":
                print("Connected. Watching for completed CSV files.", flush=True)
            previous = ""
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
            if str(exc) != previous:
                print(f"{exc} (retrying)")
                previous = str(exc)
        time.sleep(3)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

"""Plot the latest FTC flywheel log or compare named CSV files side by side."""

import argparse
import csv
from pathlib import Path
import subprocess

import matplotlib.pyplot as plt


def read_run(path):
    keys = "time_s target_tps setpoint_tps measured_tps error_tps kp ki kd kf".split()
    data = {key: [] for key in keys}
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if not set(keys).issubset(reader.fieldnames or []):
            raise ValueError(f"{path} is missing flywheel log columns")
        for row in reader:
            try:
                for key in keys:
                    data[key].append(float(row[key]))
            except (ValueError, TypeError) as exc:
                raise ValueError(f"{path} has invalid data on line {reader.line_num}") from exc
    if not data["time_s"]:
        raise ValueError(f"{path} has no samples")
    return data


def plot_runs(paths):
    fig, axes = plt.subplots(3, len(paths), squeeze=False, sharex=True, sharey="row",
                             figsize=(7 * len(paths), 8), layout="constrained",
                             height_ratios=[2, 1, 1])
    for path, (speed, error, gains) in zip(paths, axes.T):
        data = read_run(path)
        t = data["time_s"]
        active = [i for i, (target, measured) in enumerate(zip(data["target_tps"], data["measured_tps"]))
                  if target or measured]
        if active:
            start = max(0, t[active[0]] - 0.5)
            end = min(t[-1], t[active[-1]] + 0.5)
            keep = [i for i, ts in enumerate(t) if start <= ts <= end]
            data = {key: values[keep[0]:keep[-1]+1] for key, values in data.items()}
            t = [ts - start for ts in data["time_s"]]
        speed.set_title(f"Turret flywheel  /  {path.stem}")
        speed.step(t, data["target_tps"], where="post", linestyle="--", color="#64748b", label="Target")
        speed.plot(t, data["setpoint_tps"], color="#d97706", label="Ramped setpoint")
        speed.plot(t, data["measured_tps"], color="#0369a1", label="Measured")
        error.axhline(0, color="#64748b", linewidth=0.8)
        error.plot(t, [e if target else float("nan") for e, target in
                       zip(data["error_tps"], data["target_tps"])], color="#be123c")
        error.fill_between(t, 0, 1, where=[v == 0 for v in data["target_tps"]],
                           transform=error.get_xaxis_transform(), step="post",
                           color="#edf2f7", label="Power off", zorder=-1)
        error.legend(fontsize=8, loc="upper right")
        for key in ("kp", "ki", "kd", "kf"):
            gains.step(t, data[key], where="post",
                       label=f"{key.upper()} {data[key][-1]:g}")
        gains.set_xlabel("Time from start of displayed interval (s)")
        speed.legend(ncol=3, fontsize=9)
        gains.legend(title="Final values", ncol=4, fontsize=9)
        for ax in (speed, error, gains):
            ax.grid(alpha=0.2)
    axes[0, 0].set_xlim(left=0)
    axes[0, 0].set_ylabel("Velocity (ticks/s)")
    axes[1, 0].set_ylabel("Powered error\n(ticks/s)")
    axes[2, 0].set_ylabel("PIDF gains")
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="*", type=Path)
    parser.add_argument("--pull", action="store_true", help="Copy runs from a connected ADB device")
    parser.add_argument("--save", type=Path, help="Write a plot file instead of opening a window")
    args = parser.parse_args()
    folder = Path("build/flywheel")
    try:
        if args.pull:
            folder.mkdir(parents=True, exist_ok=True)
            subprocess.run(["adb", "pull", "/sdcard/FIRST/flywheel/.", str(folder)], check=True)
        paths = args.files or sorted(folder.glob("run-*.csv"))[-1:]
        if not paths:
            parser.error("No runs found. Specify a CSV or use --pull after a run.")
        fig = plot_runs(paths)
        if args.save:
            fig.savefig(args.save, dpi=160)
        else:
            plt.show()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

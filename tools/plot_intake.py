"""Paired encoder and current checks for one mechanically coupled intake."""
import csv
from math import isfinite
from statistics import mean, median

import matplotlib.pyplot as plt


def analyze(rows):
    if not rows:
        raise ValueError("No intake samples")
    full = bool(rows[0].get("open_loop", 0))
    target = rows[0]["reference_tps"] if full else max(r["target_tps"] for r in rows)
    reversals = 0
    reverse = False
    settled_after = 0.5
    steady = []
    for r in rows:
        if r["reversing"]:
            reversals += not reverse
        reverse = bool(r["reversing"])
        ramping = r["power"] < .999 if full else r["target_tps"] < target - 1
        if reverse or ramping:
            settled_after = r["time_s"] + 0.5
        elif r["time_s"] >= settled_after:
            steady.append(r)
    mode = "100% open loop" if full else "Velocity PIDF"
    report = [f'{mode} | Duration {rows[-1]["time_s"]:.2f} s | Jam reversals {reversals}']
    if full and rows[-1]["time_s"] < 9.8:
        report.append("Short run. Check for early release or a high-current stop.")
    if len(steady) < 10 or target <= 0 or (full and steady[-1]["time_s"] - steady[0]["time_s"] < 3):
        return report + ["Too few steady samples. Repeat with RT held for 10 seconds."]
    l, r, la, ra, volts = [[s[k] for s in steady] for k in
                          ("left_tps", "right_tps", "left_a", "right_a", "volts")]
    if not all(isfinite(v) for series in (l, r, la, ra, volts) for v in series):
        return report + ["Invalid sensor data. Check encoder, current and voltage readings."]
    report += [
        f"TeleOp target {target:.0f} ticks/s | Median L {median(l):.0f}, R {median(r):.0f}",
        f"Mean current L {mean(la):.2f} A, R {mean(ra):.2f} A | Peak L {max(la):.2f} A, R {max(ra):.2f} A",
        f"Minimum supply {min(volts):.2f} V | Mean absolute encoder gap {mean(abs(a-b) for a,b in zip(l,r)):.0f} ticks/s"
    ]
    if min(median(l), median(r)) <= 0 or abs(median(l)-median(r)) > target * .1:
        report.append("Check encoder direction, connection and gearing before tuning.")
    else:
        speeds = [(a+b)/2 for a,b in zip(l,r)]
        if full:
            sustained = median(speeds)
            report.append(f"Full power median {sustained:.0f} ticks/s | Peak {max(speeds):.0f} ticks/s | "
                          f"Margin vs TeleOp {sustained-target:+.0f} ticks/s ({sustained/target-1:+.1%})")
            report.append(f"Samples reaching TeleOp target {mean(s >= target for s in speeds):.1%} | "
                          f"Median supply {median(volts):.2f} V")
            return report
        report.append(f"Median speed error {median(speeds)-target:+.0f} ticks/s | "
                      f"Steady samples below 90% of target {mean(s < target*.9 for s in speeds):.1%}")
    return report


def plot_intake(path):
    with path.open(newline="") as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    report = analyze(rows)
    summary = chr(10).join(report)
    path.with_suffix(".txt").write_text(summary + chr(10), encoding="utf-8")
    print(summary, flush=True)
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True,
                             height_ratios=[2, 1, 1], layout="constrained")
    t = [r["time_s"] for r in rows]
    axes[0].set_title("Intake on shared axle  /  " + report[0])
    full = bool(rows[0].get("open_loop", 0))
    key = "reference_tps" if full else "target_tps"
    axes[0].plot(t, [r[key] for r in rows], "--", color="gray", label="TeleOp target")
    for side, label, color in (("left", "Left · Control", "#0369a1"), ("right", "Right · Expansion", "#c2410c")):
        for ax, unit in zip(axes, ("tps", "a")):
            ax.plot(t, [r[f"{side}_{unit}"] for r in rows], label=label, color=color)
    axes[2].plot(t, [r["volts"] for r in rows], color="#0f766e")
    for ax, label in zip(axes, ("Encoder (ticks/s)", "Current (A)", "Supply (V)")):
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
        ax.fill_between(t, 0, 1, where=[bool(r["reversing"]) for r in rows],
                        transform=ax.get_xaxis_transform(), color="gray", alpha=.18)
    axes[0].legend(ncol=3)
    axes[2].set_xlabel("Elapsed time (s)" if full else "Elapsed time (s) · shaded intervals indicate jam reversal")
    return fig

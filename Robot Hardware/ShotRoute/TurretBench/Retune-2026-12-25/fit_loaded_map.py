"""Fit a relative E3-to-pulse inverse from completed, settled loaded bench holds.

This script never controls hardware and never changes the encoder reference.
Training interpolation and leave-one-pose-out diagnostics are not shot accuracy
or a substitute for a new physical holdout run.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path

BASE = Path(__file__).resolve().parent
DESIRED = [-92, -85, -75, -60, -50, -45, -35, -25, -20, -14.59,
           -7, 0, 7, 14.59, 20, 22, 25, 35, 45, 60, 75, 85, 92]
TARGET_P, TARGET_N = 3035.0, 3245.0
TAIL_MS = 2000
MAX_TAIL_SPREAD = 0.30
MAX_SLOPE_DPS = 0.10
MAX_HALF_CHANGE = 0.15
MAX_SPEED_FRACTION = 0.02


def finite_values(rows, key):
    result = []
    for row in rows:
        try:
            value = float(row[key])
        except (KeyError, ValueError, TypeError):
            continue
        if math.isfinite(value):
            result.append(value)
    return result


def slope(points):
    """Least-squares slope; x units are supplied by the caller."""
    if len(points) < 2:
        return None
    mx = statistics.mean(x for x, _ in points)
    my = statistics.mean(y for _, y in points)
    den = sum((x - mx) ** 2 for x, _ in points)
    return sum((x - mx) * (y - my) for x, y in points) / den if den else None


def interp(x, y, value):
    """Monotone piecewise linear interpolation. Never extrapolates."""
    if not x or not math.isfinite(value) or value < x[0] or value > x[-1]:
        return None
    if value == x[-1]:
        return y[-1]
    for i in range(1, len(x)):
        if value <= x[i]:
            f = (value - x[i - 1]) / (x[i] - x[i - 1])
            return y[i - 1] + f * (y[i] - y[i - 1])
    return None


def read_plan(path):
    result = []
    for raw in path.read_text(encoding="utf-8-sig").splitlines():
        line = raw.strip()
        if not line or line.startswith(("goal,", "mode,", "trim,", "load,", "gains,", "start,")):
            continue
        goal, pulse, duration = line.split(",")[:3]
        result.append(dict(goal=float(goal), pulse=float(pulse), hold_ms=int(duration)))
    return result


def summarize_step(step, rows, expected):
    issues, warnings = [], []
    end = max(int(row["step_ms"]) for row in rows)
    if end < expected["hold_ms"] - 150:
        issues.append("incomplete hold")
    pulses = finite_values(rows, "pulse_deg")
    if not pulses or max(pulses) - min(pulses) > 1e-6:
        issues.append("commanded final pulse is not constant")
    elif abs(pulses[0] - expected["pulse"]) > 1e-5:
        issues.append("pulse differs from the plan")
    tail = [r for r in rows if int(r["step_ms"]) >= end - TAIL_MS]
    if len(tail) < 8:
        issues.append("fewer than eight tail samples")
    if not tail or end - int(tail[0]["step_ms"]) < TAIL_MS - 150:
        issues.append("short final window")
    if any(r.get("load_active") != "true" for r in tail):
        issues.append("load inactive during final window")
    if any(r.get("preparing") == "true" for r in tail):
        issues.append("still preparing during final window")
    angles = finite_values(tail, "encoder_deg")
    if len(angles) != len(tail) or not angles:
        issues.append("invalid E3 angle in final window")
    if not angles:
        return dict(step=step, goal=expected["goal"], pulse=expected["pulse"],
                    valid=False, issues=issues, warnings=warnings)
    median = statistics.median(angles)
    spread = max(angles) - min(angles)
    angle_slope = slope([(int(r["step_ms"]) / 1000, float(r["encoder_deg"])) for r in tail])
    middle = end - TAIL_MS / 2
    first = [float(r["encoder_deg"]) for r in tail if int(r["step_ms"]) < middle]
    second = [float(r["encoder_deg"]) for r in tail if int(r["step_ms"]) >= middle]
    half_change = statistics.median(second) - statistics.median(first) if first and second else None
    if spread > MAX_TAIL_SPREAD:
        issues.append("E3 tail spread exceeds %.2f deg" % MAX_TAIL_SPREAD)
    if angle_slope is None or abs(angle_slope) > MAX_SLOPE_DPS:
        issues.append("E3 tail slope exceeds %.2f deg/s" % MAX_SLOPE_DPS)
    if half_change is None or abs(half_change) > MAX_HALF_CHANGE:
        issues.append("tail half-window medians differ by more than %.2f deg" % MAX_HALF_CHANGE)
    wheel = {}
    for label, speed_key, position_key, target in [("p", "p_rpm", "p_ticks", TARGET_P),
                                                  ("n", "n_rpm", "n_ticks", TARGET_N)]:
        values = finite_values(tail, speed_key)
        mean = statistics.mean(values) if values else None
        raw_slope = slope([(int(r["ms"]), int(r[position_key])) for r in tail]) if all(position_key in r for r in tail) else None
        raw_rpm = raw_slope * 60000 / 28 if raw_slope is not None else None
        wheel[label + "_rpm_mean"] = mean
        wheel[label + "_rpm_median"] = statistics.median(values) if values else None
        wheel[label + "_rpm_from_counts"] = raw_rpm
        wheel[label + "_request_mean"] = statistics.mean(finite_values(tail, "command_" + label + "_rpm"))
        if mean is None or abs(mean / target - 1) > MAX_SPEED_FRACTION:
            issues.append(label.upper() + " mean wheel speed outside +/-2% of desired")
        if raw_rpm is None or abs(raw_rpm / target - 1) > MAX_SPEED_FRACTION:
            issues.append(label.upper() + " count-derived wheel speed outside +/-2% of desired")
        if raw_rpm is not None and mean is not None and abs(raw_rpm - mean) > target * .03:
            issues.append(label.upper() + " raw-count and reported velocity disagree by more than3%")
    volts = finite_values(tail, "volts")
    if volts and max(volts) - min(volts) > .25:
        warnings.append("tail supply varies by more than0.25V")
    current = {}
    for label, key in [("p", "p_amps"), ("n", "n_amps"), ("belt", "belt_amps")]:
        values = finite_values(tail, key)
        current[label + "_amps_mean"] = statistics.mean(values) if values else None
        current[label + "_amps_max"] = max(values) if values else None
        if values and max(values) > 4.5:
            warnings.append(label.upper() + " tail current sample exceeds4.5A")
    return dict(step=step, goal=expected["goal"], pulse=expected["pulse"],
                tail_samples=len(tail), tail_duration_ms=end - int(tail[0]["step_ms"]),
                angle_median=median, angle_spread=spread, angle_slope_dps=angle_slope,
                angle_half_change=half_change, volts_mean=statistics.mean(volts) if volts else None,
                volts_min=min(volts) if volts else None, volts_max=max(volts) if volts else None,
                valid=not issues, issues=issues, warnings=warnings, **wheel, **current)


def analyze(path, plan):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    positive = [r for r in rows if int(r["step"]) > 0]
    expected = read_plan(plan)
    actual_steps = sorted({int(r["step"]) for r in positive})
    complete = actual_steps == list(range(1, len(expected) + 1))
    run_issues = [] if complete else ["missing or unexpected positive steps; run is partial"]
    meta_path = path.with_suffix(".meta.txt")
    metadata = {}
    if meta_path.exists():
        for line in meta_path.read_text(encoding="utf-8-sig").splitlines():
            if line.startswith(("startStaggerMs=", "P_PIDF=", "N_PIDF=", "scale=")):
                key, value = line.split("=", 1)
                metadata[key] = value
        for line in plan.read_text(encoding="utf-8-sig").splitlines():
            if not line.startswith(("gains,p,", "gains,n,")):
                continue
            entries = line.split(",")
            lane, expected_gains = entries[1].upper(), list(map(float, entries[2:]))
            actual_text = metadata.get(lane + "_PIDF", "")
            actual_gains = []
            for key in ("p", "i", "d", "f"):
                match = re.search(r"\b" + key + r"=([-+\d.eE]+)", actual_text)
                if match:
                    actual_gains.append(float(match[1]))
            if len(actual_gains) != 4 or any(abs(a - b) > .001 for a, b in zip(actual_gains, expected_gains)):
                run_issues.append(lane + " actual PIDF differs from plan or is unverified")
            if "alg=PIDF" not in actual_text:
                run_issues.append(lane + " actual control algorithm is not verified PIDF")
    else:
        run_issues.append("missing bench metadata; actual gain profile is unverified")
    angle_values = finite_values(positive, "encoder_deg")
    if len(angle_values) != len(positive) or any(abs(v) > 105 for v in angle_values):
        run_issues.append("invalid or out-of-bounds positive-step encoder samples")
    if any(abs((float(r["servo"]) - .39335) * 840) > 105.00001 for r in rows):
        run_issues.append("observed servo request outside105-deg pulse limit")
    zero_values = [int(r["raw_ticks"]) + float(r["encoder_deg"]) * 8192 / 360
                   for r in positive if math.isfinite(float(r["encoder_deg"]))]
    zero_spread = max(zero_values) - min(zero_values) if zero_values else None
    if zero_spread is None or zero_spread > .01:
        run_issues.append("encoder reference changes within positive steps")
    steps = []
    for i, entry in enumerate(expected, 1):
        step_rows = [r for r in positive if int(r["step"]) == i]
        if step_rows:
            steps.append(summarize_step(i, step_rows, entry))
        else:
            steps.append(dict(step=i, goal=entry["goal"], pulse=entry["pulse"], valid=False,
                              issues=["missing step"], warnings=[]))
    valid = sorted([s for s in steps if s["valid"]], key=lambda s: s["pulse"])
    measured = [s["angle_median"] for s in valid]
    pulses = [s["pulse"] for s in valid]
    monotone = len(valid) >= 2 and all(b > a for a, b in zip(measured, measured[1:])) and all(b > a for a, b in zip(pulses, pulses[1:]))
    if not monotone:
        run_issues.append("valid measured-angle/pulse knots are not strictly monotone")
    support = [measured[0], measured[-1]] if monotone else None
    table = [dict(goal=q, pulse=interp(measured, pulses, q)) for q in DESIRED] if monotone else []
    bracketed = bool(table) and all(point["pulse"] is not None for point in table)
    if not bracketed:
        run_issues.append("valid measured support does not bracket every desired knot; no extrapolation")
    loo = []
    if monotone:
        for i in range(1, len(valid) - 1):
            left = valid[:i] + valid[i + 1:]
            predicted = interp([s["pulse"] for s in left], [s["angle_median"] for s in left], valid[i]["pulse"])
            loo.append(dict(step=valid[i]["step"], goal=valid[i]["goal"], pulse=valid[i]["pulse"],
                            measured=valid[i]["angle_median"], predicted=predicted,
                            error_deg=predicted - valid[i]["angle_median"]))
    result = dict(source=path.name, plan=plan.name, complete=complete,
                  metadata_source=meta_path.name if meta_path.exists() else None, metadata=metadata,
                  expected_steps=len(expected), valid_steps=len(valid), steps=steps,
                  zero_reference_ticks=statistics.median(zero_values) if zero_values else None,
                  zero_reference_spread_ticks=zero_spread, measured_support=support,
                  monotone=monotone, desired_support_bracketed=bracketed,
                  all_training_conditions_valid=complete and len(valid) == len(expected) and not run_issues,
                  run_issues=run_issues, proposed_table=table,
                  leave_one_internal_pose_out=loo,
                  loo_mae_deg=statistics.mean(abs(x["error_deg"]) for x in loo) if loo else None,
                  loo_peak_deg=max(abs(x["error_deg"]) for x in loo) if loo else None,
                  caveat="Interpolation fits training medians by construction. LOO is descriptive; new physical holdouts and real shots remain unvalidated.")
    return result


def reports(result, source):
    stem = BASE / (source.stem + "-fit")
    stem.with_suffix(".json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    fmt = lambda x: "missing" if x is None else ("%.6f" % x)
    lines = ["# Loaded relative turret inverse fit", "", "Source: `" + result["source"] + "`.", "",
             "Complete planned run: **" + str(result["complete"]) + "**. Valid settled points: **%d/%d**." % (result["valid_steps"], result["expected_steps"]), "",
             "Encoder zero is preserved. This is a pulse-compensation map relative to that reference, not a new chassis-forward calibration.", ""]
    for issue in result["run_issues"]:
        lines.append("- " + issue)
    lines += ["", "| Step | Nominal label | Final pulse | E3 median | Tail spread | Tail slope deg/s | P mean/count RPM | N mean/count RPM | Valid |",
              "| --- | ---: | ---: | ---: | ---: | ---: | --- | --- | --- |"]
    for row in result["steps"]:
        lines.append("| %d | %.2f | %.6f | %s | %s | %s | %s/%s | %s/%s | %s |" %
                     (row["step"], row["goal"], row["pulse"], fmt(row.get("angle_median")),
                      fmt(row.get("angle_spread")), fmt(row.get("angle_slope_dps")),
                      fmt(row.get("p_rpm_mean")), fmt(row.get("p_rpm_from_counts")),
                      fmt(row.get("n_rpm_mean")), fmt(row.get("n_rpm_from_counts")), row["valid"]))
    details = [(row["step"], text) for row in result["steps"] for text in row["issues"] + row["warnings"]]
    if details:
        lines += ["", "Point rejection details and warnings", ""]
        lines += ["- Step%d: %s" % (step, text) for step, text in details]
    lines += ["", "## Derived inverse table", "",
              "Use only as a candidate for fresh physical validation. No extrapolation is performed.", "",
              "Measured support: `" + str(result["measured_support"]) + "` degrees.", "",
              "| Desired E3 angle | Requested pulse angle |", "| ---: | ---: |"]
    for point in result["proposed_table"]:
        lines.append("| %.2f | %s |" % (point["goal"], fmt(point["pulse"])))
    lines += ["", "## Descriptive leave-one-internal-pose-out check", "",
              "Forward-map MAE: %s deg; peak: %s deg. Endpoints are excluded because predicting them would extrapolate." % (fmt(result["loo_mae_deg"]), fmt(result["loo_peak_deg"])), "",
              result["caveat"], "",
              "Sample counts in each hold are correlated measurements. They are not independent trials, shots, or a confidence estimate of hit probability."]
    stem.with_suffix(".md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        valid = [r for r in result["steps"] if r["valid"]]
        fig, axes = plt.subplots(2, 1, figsize=(10, 9))
        if valid:
            axes[0].errorbar([r["angle_median"] for r in valid], [r["pulse"] for r in valid],
                             xerr=[r["angle_spread"] / 2 for r in valid], marker="o", label="Loaded training medians")
        else:
            axes[0].text(.5, .5, "NO VALID LOADED POINTS\nNO FIT PRODUCED", transform=axes[0].transAxes,
                         ha="center", va="center", fontsize=14, color="darkred")
        supported = [r for r in result["proposed_table"] if r["pulse"] is not None]
        if supported:
            axes[0].scatter([r["goal"] for r in supported], [r["pulse"] for r in supported], marker="x", color="tab:orange", label="Derived candidate knots")
        axes[0].plot([-105, 105], [-105, 105], "--", color="grey", linewidth=.8)
        axes[0].set(xlabel="Relative measured/desired E3 angle (deg)", ylabel="Commanded final pulse angle (deg)", title="Monotone inverse, no encoder-zero adjustment")
        if valid or supported:
            axes[0].legend(fontsize=8)
        loo = result["leave_one_internal_pose_out"]
        axes[1].axhline(0, color="grey", linewidth=.8)
        axes[1].axhline(2, color="grey", linestyle="--", linewidth=.7)
        axes[1].axhline(-2, color="grey", linestyle="--", linewidth=.7)
        axes[1].scatter([r["measured"] for r in loo], [r["error_deg"] for r in loo])
        axes[1].set(xlabel="Held-out training-pose E3 median (deg)", ylabel="Forward interpolation deviation (deg)", title="Descriptive LOO; not new physical validation")
        for ax in axes:
            ax.grid(alpha=.2)
        status = "TRAINING CANDIDATE; physical holdouts pending" if result["all_training_conditions_valid"] else "REJECTED; no accepted model"
        fig.suptitle(status + "\n" + result["source"] + "\nP3035 RPM / N3245 RPM / conveyor95%", fontsize=11)
        fig.tight_layout(rect=(0, 0, 1, .94))
        fig.savefig(stem.with_suffix(".png"), dpi=160)
        fig.savefig(stem.with_suffix(".pdf"))
        plt.close(fig)
    except ImportError:
        print("Matplotlib unavailable; JSON and Markdown reports saved.")
    return stem


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path)
    parser.add_argument("--plan", type=Path, default=BASE / "loaded-map-plan.csv")
    args = parser.parse_args()
    candidates = sorted(BASE.glob("loaded-map-run-*.csv"))
    candidates = [p for p in candidates if ".summary." not in p.name and ".validation." not in p.name]
    source = args.input or (candidates[-1] if candidates else None)
    if source is None:
        print("Ready. No loaded-map-run raw CSV exists yet; no fit produced.")
        return
    result = analyze(source, args.plan)
    stem = reports(result, source)
    print(json.dumps({k: result[k] for k in ["source", "complete", "valid_steps", "expected_steps", "measured_support", "all_training_conditions_valid", "run_issues", "loo_mae_deg", "loo_peak_deg"]}, indent=2))
    print("Reports:", stem)
    if result["all_training_conditions_valid"]:
        print("Candidate pulse knots:", ", ".join("%.7f" % r["pulse"] for r in result["proposed_table"]))


if __name__ == "__main__":
    main()

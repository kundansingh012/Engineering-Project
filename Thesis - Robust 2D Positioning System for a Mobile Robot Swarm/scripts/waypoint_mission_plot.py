"""
Plots the most recent waypoint_mission.py run as a single image: the full
IMU-fused path, the mission's intermediate waypoint targets, and the home
convergence attempts - for explaining the closed-loop waypoint convergence
result clearly.

Standalone, independent of homing_plot.py/final_comparison_plot.py (duplicates
their idle-gap run-isolation and front-axle-to-center correction rather than
importing/editing them, so those already-validated scripts are never touched).

Usage:
    python waypoint_mission_plot.py --waypoints "1.0,0.0;1.0,-0.5;0.5,-0.5;0.5,0.5"
    python waypoint_mission_plot.py --waypoints "1.0,0.0;1.0,-0.5;0.5,-0.5;0.5,0.5" \
        --measured-x 0.0 --measured-y 0.0 --measured-heading 0.0
"""
import os
import math
import argparse
import datetime
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
TELEMETRY_CSV = os.path.join(HERE, "pose_telemetry_log.csv")
COMMAND_CSV = os.path.join(HERE, "command_log.csv")
OUT_PNG = os.path.join(HERE, "waypoint_mission.png")
TODAY = datetime.date.today().isoformat()
RUN_GAP_THRESHOLD_S = 30
FRONT_AXLE_OFFSET_M = 0.07875


def correct_measured_to_center(measured_x, measured_y, measured_heading_deg, start_heading_deg=0.0):
    h_start = math.radians(start_heading_deg)
    h_end = math.radians(measured_heading_deg) if measured_heading_deg is not None else h_start
    dx = FRONT_AXLE_OFFSET_M * (math.cos(h_end) - math.cos(h_start))
    dy = FRONT_AXLE_OFFSET_M * (math.sin(h_end) - math.sin(h_start))
    return measured_x - dx, measured_y - dy


def find_last_run_commands():
    """Returns (timestamp, ts_dt, cmd, param) rows for the most recent
    contiguous run only (idle-gap isolated, same approach as
    final_comparison_plot.py / homing_plot.py)."""
    rows = []
    with open(COMMAND_CSV, "r") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(TODAY):
                continue
            parts = line.split(",")
            if len(parts) != 3:
                continue
            try:
                ts = datetime.datetime.fromisoformat(parts[0])
                param = int(parts[2])
            except ValueError:
                continue
            rows.append((parts[0], ts, parts[1], param))
    if not rows:
        return []
    last_start_idx = 0
    for i in range(1, len(rows)):
        gap = (rows[i][1] - rows[i - 1][1]).total_seconds()
        if gap > RUN_GAP_THRESHOLD_S:
            last_start_idx = i
    return rows[last_start_idx:]


def load_telemetry_between(ts_start, ts_end):
    xs, ys, headings = [], [], []
    with open(TELEMETRY_CSV, "r") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(TODAY):
                continue
            parts = line.split(",")
            if len(parts) != 15:
                continue
            try:
                ts = datetime.datetime.fromisoformat(parts[0])
            except ValueError:
                continue
            if ts < ts_start or (ts_end is not None and ts > ts_end):
                continue
            try:
                xs.append(float(parts[1]))
                ys.append(float(parts[2]))
                headings.append(float(parts[3]))
            except ValueError:
                continue
    return xs, ys, headings


def parse_waypoints(spec):
    waypoints = []
    for token in spec.split(";"):
        token = token.strip()
        if not token:
            continue
        x_str, y_str = token.split(",")
        waypoints.append((float(x_str), float(y_str)))
    return waypoints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--waypoints", type=str, required=True,
                         help='Same --waypoints string passed to waypoint_mission.py for this run, '
                              'e.g. "1.0,0.0;1.0,-0.5;0.5,-0.5;0.5,0.5" (home (0,0) is implied, do not include it)')
    parser.add_argument("--measured-x", type=float, default=None)
    parser.add_argument("--measured-y", type=float, default=None)
    parser.add_argument("--measured-heading", type=float, default=None)
    args = parser.parse_args()
    targets = parse_waypoints(args.waypoints) + [(0.0, 0.0)]

    rows = find_last_run_commands()
    if not rows:
        print("No commands found for today - nothing to plot.")
        return
    run_start_ts = rows[0][1]
    run_end_ts = rows[-1][1]
    print(f"Run start: {run_start_ts}, run end: {run_end_ts}, {len(rows)} commands")

    margin = datetime.timedelta(seconds=6)
    xs, ys, headings = load_telemetry_between(run_start_ts, run_end_ts + margin)
    if not xs:
        print("No telemetry found for this run - check pose_telemetry_log.csv.")
        return

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect('equal')
    ax.plot(xs, ys, 'b-', linewidth=1.2, label='IMU-fused path')
    ax.plot(xs[0], ys[0], 'g^', markersize=14, label='start / home target')

    for i, (tx, ty) in enumerate(targets[:-1]):
        ax.plot(tx, ty, 'o', color='orange', markersize=10,
                 label='intermediate target' if i == 0 else None)
        ax.annotate(f"wp{i+1}", (tx, ty), textcoords="offset points", xytext=(6, 6), fontsize=9)

    ax.plot(xs[-1], ys[-1], 'rs', markersize=10, label='final pose (odometry)')

    pos_error = math.hypot(xs[-1], ys[-1])
    heading_error = (headings[-1] + 180) % 360 - 180
    lines = [f"Odometry-estimated homing error: {pos_error*100:.1f}cm, {heading_error:.1f}deg"]

    if args.measured_x is not None and args.measured_y is not None:
        cx, cy = correct_measured_to_center(args.measured_x, args.measured_y, args.measured_heading)
        ax.plot(cx, cy, 'k*', markersize=20, label='measured (ground truth)')
        measured_pos_error = math.hypot(cx, cy)
        line = f"Measured homing error: {measured_pos_error*100:.1f}cm"
        if args.measured_heading is not None:
            line += f", {args.measured_heading:.1f}deg"
        lines.append(line)

    ax.text(0.02, 0.02, "\n".join(lines), transform=ax.transAxes, fontsize=9,
             verticalalignment='bottom', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Closed-Loop Waypoint Convergence Mission')
    ax.grid(True)
    ax.legend(loc='best')
    fig.savefig(OUT_PNG, dpi=150)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()

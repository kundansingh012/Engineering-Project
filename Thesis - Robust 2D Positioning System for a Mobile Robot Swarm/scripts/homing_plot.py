"""
Plots the most recent homing_test.py run as two SEPARATE images: the outbound
(forward) path and the homing (return) path - for explaining Step 3's
waypoint-based homing results clearly (one figure per leg, rather than one
cluttered combined plot).

Splits command_log.csv's most recent run at the Nth command (--outbound-count,
default 8 = a 4-leg F/T/F/T/F/T/F/T square) into outbound vs homing commands,
then splits pose_telemetry_log.csv at that same timestamp boundary.

Usage:
    python homing_plot.py
    python homing_plot.py --outbound-count 4
    python homing_plot.py --measured-x 0.05 --measured-y 0.0 --measured-heading 0.0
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
OUTBOUND_OUT = os.path.join(HERE, "homing_outbound.png")
HOMING_OUT = os.path.join(HERE, "homing_return.png")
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
    """Returns the list of (timestamp_str, cmd, param) for the most recent
    contiguous run only (idle-gap isolated, same approach as
    final_comparison_plot.py)."""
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--outbound-count", type=int, default=8,
                         help="number of F/T commands in the outbound leg (default 8 = 4-leg square)")
    parser.add_argument("--measured-x", type=float, default=None)
    parser.add_argument("--measured-y", type=float, default=None)
    parser.add_argument("--measured-heading", type=float, default=None)
    args = parser.parse_args()

    rows = find_last_run_commands()
    if len(rows) <= args.outbound_count:
        print("Not enough commands in the most recent run to split outbound/homing.")
        return
    run_start_ts = rows[0][1]
    outbound_end_ts = rows[args.outbound_count - 1][1]
    homing_end_ts = rows[-1][1]
    print(f"Run start: {run_start_ts}, outbound ends: {outbound_end_ts}, homing ends: {homing_end_ts}")

    # Generous settle margin so the trailing telemetry of each phase (the robot
    # finishing its last move) is included, not cut off exactly at the command timestamp.
    margin = datetime.timedelta(seconds=6)

    out_x, out_y, out_h = load_telemetry_between(run_start_ts, outbound_end_ts + margin)
    home_x, home_y, home_h = load_telemetry_between(outbound_end_ts + margin, homing_end_ts + margin)

    if not out_x or not home_x:
        print("Missing telemetry for one of the two phases - check pose_telemetry_log.csv.")
        return

    # --- Outbound plot ---
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_aspect('equal')
    ax.plot(out_x, out_y, 'b-', linewidth=1.5, label='IMU-fused path')
    ax.plot(out_x[0], out_y[0], 'g^', markersize=12, label='start')
    ax.plot(out_x[-1], out_y[-1], 'bs', markersize=10, label='outbound end')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Step 3: Outbound Path')
    ax.grid(True)
    ax.legend(loc='best')
    fig.savefig(OUTBOUND_OUT, dpi=150)
    print(f"Saved {OUTBOUND_OUT}")

    # --- Homing plot ---
    fig2, ax2 = plt.subplots(figsize=(7, 7))
    ax2.set_aspect('equal')
    ax2.plot(home_x, home_y, 'r-', linewidth=1.5, label='IMU-fused path')
    ax2.plot(home_x[0], home_y[0], 'bs', markersize=10, label='outbound end (homing start)')
    ax2.plot(0, 0, 'g^', markersize=12, label='true start')
    ax2.plot(home_x[-1], home_y[-1], 'rs', markersize=10, label='homing end (odometry)')

    pos_error = math.hypot(home_x[-1], home_y[-1])
    heading_error = (home_h[-1] + 180) % 360 - 180
    lines = [f"Odometry homing error: {pos_error*100:.1f}cm, {heading_error:.1f}deg"]

    if args.measured_x is not None and args.measured_y is not None:
        cx, cy = correct_measured_to_center(args.measured_x, args.measured_y, args.measured_heading)
        ax2.plot(cx, cy, 'k*', markersize=18, label='measured (ground truth)')
        measured_pos_error = math.hypot(cx, cy)
        line = f"Measured homing error: {measured_pos_error*100:.1f}cm"
        if args.measured_heading is not None:
            line += f", {args.measured_heading:.1f}deg"
        lines.append(line)

    ax2.text(0.02, 0.02, "\n".join(lines), transform=ax2.transAxes, fontsize=9,
              verticalalignment='bottom', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    ax2.set_xlabel('x (m)')
    ax2.set_ylabel('y (m)')
    ax2.set_title('Step 3: Homing Return (waypoint-based)')
    ax2.grid(True)
    ax2.legend(loc='best')
    fig2.savefig(HOMING_OUT, dpi=150)
    print(f"Saved {HOMING_OUT}")


if __name__ == "__main__":
    main()

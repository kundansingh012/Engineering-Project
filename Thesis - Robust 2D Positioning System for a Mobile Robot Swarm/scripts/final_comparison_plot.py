"""
Final comparison plot: commanded (ideal) path vs. the two odometry-estimated
tracks (IMU-fused and wheel-only), with auto-calculated error - plus an optional
physically-measured point for spot-checking the calculated error against reality.

Reads command_log.csv (what was actually commanded: 'F'/'T' + parameter, written
by keyborad_gem.py's send_command()) and pose_telemetry_log.csv (the odometry
estimates), filtered to AFTER_TIMESTAMP so old/contaminated runs don't leak in.

Usage:
    python final_comparison_plot.py
    python final_comparison_plot.py --measured-x 1.10 --measured-y 0.95 --measured-heading 5.0

The --measured-* args are optional: a physical tape/protractor measurement of
where the robot actually ended up (position relative to the start, heading
offset in degrees from the start heading) for comparison against the
auto-calculated error. Only needed as an occasional spot-check, not every run.

IMPORTANT - measurement reference point: --measured-x/--measured-y must be the
displacement of the robot's FRONT AXLE marker (the visible front edge/wheel
line - the natural thing to mark with tape), NOT the robot's center. The
kinematic model (and therefore the commanded/IMU/wheel tracks here) all track
the robot's CENTER, which sits FRONT_AXLE_OFFSET_M behind the front axle along
the robot's heading direction. These only coincide when heading is unchanged -
for any path involving a turn (e.g. a square loop), the axle-to-center offset
vector itself rotates, so a raw front-axle measurement must be corrected before
comparing against the center-tracked paths. correct_measured_to_center() below
does this automatically using --measured-heading (falls back to 0 i.e. no
rotation correction if heading wasn't measured).

Heading convention note: empirically confirmed (2026-10-08) that a positive 'T'
command increases the RAW/compass heading, but position math here runs in the
CCW convention (ccw = -raw) to match the wheel-only track - so a positive 'T'
command DECREASES the CCW heading used to build the commanded path below.
"""
import os
import sys
import math
import argparse
import datetime
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
TELEMETRY_CSV = os.path.join(HERE, "pose_telemetry_log.csv")
COMMAND_CSV = os.path.join(HERE, "command_log.csv")
OUT_PATH = os.path.join(HERE, "final_comparison.png")
TODAY = datetime.date.today().isoformat()
# Idle gap (seconds) between command timestamps that marks a boundary between
# separate test runs on the same day - used to auto-isolate just the most
# recent run instead of accumulating every run from today (which otherwise
# silently stitched multiple square-test runs, and the idle gap between them,
# into one contaminated comparison).
RUN_GAP_THRESHOLD_S = 30

# Measured robot geometry: half the front-to-rear wheel axle spacing (157.5mm),
# i.e. how far the front axle sits ahead of the robot's CENTER - which is what
# the kinematic model (and therefore every track plotted here) actually tracks.
FRONT_AXLE_OFFSET_M = 0.07875


def correct_measured_to_center(measured_x, measured_y, measured_heading_deg, start_heading_deg=0.0):
    """Converts a front-axle-referenced tape measurement into the robot-center
    frame used by the commanded/IMU/wheel tracks. A physical measurement marks
    the front axle (the visible edge) at start and end; the center sits
    FRONT_AXLE_OFFSET_M behind it along the heading direction. Since that
    offset vector rotates with the robot, a raw axle-to-axle displacement only
    equals the true center-to-center displacement when heading hasn't changed
    - for a path with any turn in it, this correction matters."""
    h_start = math.radians(start_heading_deg)
    h_end = math.radians(measured_heading_deg) if measured_heading_deg is not None else h_start
    dx = FRONT_AXLE_OFFSET_M * (math.cos(h_end) - math.cos(h_start))
    dy = FRONT_AXLE_OFFSET_M * (math.sin(h_end) - math.sin(h_start))
    return measured_x - dx, measured_y - dy

# Default/fallback filter - find_last_run_start() below overrides this at runtime
# to auto-isolate just the most recent run instead of every run from today.
AFTER_TIMESTAMP = TODAY + "T00:00:00"


def find_last_run_start():
    """Returns the timestamp (ISO string) marking the start of the most recent
    contiguous run in COMMAND_CSV, using RUN_GAP_THRESHOLD_S idle gaps between
    F/T commands as the run boundary - so a comparison run doesn't silently
    stitch together multiple separate test sessions from the same day (found
    via a stray cross-plot line connecting two square-test runs 25 minutes
    apart). Falls back to the start of today if nothing usable is found."""
    fallback = TODAY + "T00:00:00"
    if not os.path.exists(COMMAND_CSV):
        return fallback
    timestamps = []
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
            except ValueError:
                continue
            timestamps.append((parts[0], ts))
    if not timestamps:
        return fallback
    last_start = timestamps[0][0]
    for i in range(1, len(timestamps)):
        gap = (timestamps[i][1] - timestamps[i - 1][1]).total_seconds()
        if gap > RUN_GAP_THRESHOLD_S:
            last_start = timestamps[i][0]
    return last_start


def build_commanded_path():
    """Simulate the IDEAL trajectory from the recorded command sequence, assuming
    perfect execution of every F(distance)/T(signed angle) command."""
    x, y, heading_rad = 0.0, 0.0, 0.0
    xs, ys = [x], [y]
    if not os.path.exists(COMMAND_CSV):
        return xs, ys, math.degrees(heading_rad)
    with open(COMMAND_CSV, "r") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(TODAY) or line < AFTER_TIMESTAMP:
                continue
            parts = line.split(",")
            if len(parts) != 3:
                continue
            _, cmd, param_str = parts
            try:
                value = int(param_str) / 100.0
            except ValueError:
                continue
            if cmd == 'F':
                x += value * math.cos(heading_rad)
                y += value * math.sin(heading_rad)
            elif cmd == 'T':
                heading_rad -= math.radians(value)
            xs.append(x)
            ys.append(y)
    return xs, ys, math.degrees(heading_rad) % 360.0


def load_telemetry():
    imu_x, imu_y, imu_heading = [], [], 0.0
    wheel_x, wheel_y, wheel_heading = [], [], 0.0
    with open(TELEMETRY_CSV, "r") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(TODAY) or line < AFTER_TIMESTAMP:
                continue
            parts = line.split(",")
            if len(parts) != 15:
                continue
            try:
                _, x, y, heading, _, _, _, _, _, _, _, _, wx, wy, wtheta = parts
                imu_x.append(float(x))
                imu_y.append(float(y))
                imu_heading = float(heading)
                wheel_x.append(float(wx))
                wheel_y.append(float(wy))
                wheel_heading = float(wtheta)
            except ValueError:
                continue
    return imu_x, imu_y, imu_heading, wheel_x, wheel_y, wheel_heading


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--measured-x", type=float, default=None,
                         help="Physically measured final x position (m), relative to start")
    parser.add_argument("--measured-y", type=float, default=None,
                         help="Physically measured final y position (m), relative to start")
    parser.add_argument("--measured-heading", type=float, default=None,
                         help="Physically measured final heading offset from start (deg)")
    args = parser.parse_args()

    global AFTER_TIMESTAMP
    AFTER_TIMESTAMP = find_last_run_start()
    print(f"Analyzing most recent run only (starting {AFTER_TIMESTAMP})")

    cmd_x, cmd_y, cmd_heading = build_commanded_path()
    imu_x, imu_y, imu_heading_raw, wheel_x, wheel_y, wheel_heading = load_telemetry()

    # Convert IMU heading (logged compass/CW-positive) to the same CCW-positive
    # convention used by the commanded path and wheel-only track, matching the
    # firmware's own thetaRad=-radians(heading) internal convention.
    imu_heading_ccw = (-imu_heading_raw) % 360.0

    cmd_final = (cmd_x[-1], cmd_y[-1], cmd_heading)
    imu_final = (imu_x[-1] if imu_x else None, imu_y[-1] if imu_y else None, imu_heading_ccw)
    wheel_final = (wheel_x[-1] if wheel_x else None, wheel_y[-1] if wheel_x else None, wheel_heading)

    def pos_error(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def heading_error(a_deg, b_deg):
        d = (a_deg - b_deg + 180) % 360 - 180
        return d

    print(f"Commanded final pose:  x={cmd_final[0]:.3f} y={cmd_final[1]:.3f} heading={cmd_final[2]:.2f} deg (CCW)")
    if imu_x:
        print(f"IMU-fused final pose:  x={imu_final[0]:.3f} y={imu_final[1]:.3f} heading={imu_final[2]:.2f} deg (CCW, converted)")
        print(f"  -> Auto-calculated error vs commanded: position={pos_error(cmd_final, imu_final)*100:.1f} cm, "
              f"heading={heading_error(imu_final[2], cmd_final[2]):.2f} deg")
    if wheel_x:
        print(f"Wheel-only final pose: x={wheel_final[0]:.3f} y={wheel_final[1]:.3f} heading={wheel_final[2]:.2f} deg (CCW)")
        print(f"  -> Auto-calculated error vs commanded: position={pos_error(cmd_final, wheel_final)*100:.1f} cm, "
              f"heading={heading_error(wheel_final[2], cmd_final[2]):.2f} deg")

    measured_final = None
    if args.measured_x is not None and args.measured_y is not None:
        center_x, center_y = correct_measured_to_center(args.measured_x, args.measured_y, args.measured_heading)
        measured_final = (center_x, center_y, args.measured_heading)
        print(f"Measured final pose (front-axle, raw): x={args.measured_x:.3f} y={args.measured_y:.3f}")
        print(f"Measured final pose (center, corrected): x={measured_final[0]:.3f} y={measured_final[1]:.3f} "
              f"heading={measured_final[2] if measured_final[2] is not None else 'n/a'}")
        print(f"  -> Error vs commanded (ground truth): position={pos_error(cmd_final, measured_final)*100:.1f} cm"
              + (f", heading={heading_error(measured_final[2], cmd_final[2]):.2f} deg" if measured_final[2] is not None else ""))

    # --- Plot ---
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect('equal')
    ax.plot(cmd_x, cmd_y, 'g--', linewidth=1.5, marker='o', markersize=4, label='Commanded (ideal)')
    if imu_x:
        ax.plot(imu_x, imu_y, 'b-', linewidth=1.2, label='IMU-fused (control)')
        ax.plot(imu_x[-1], imu_y[-1], 'bs', markersize=9)
    if wheel_x:
        ax.plot(wheel_x, wheel_y, 'r-', linewidth=1.2, label='Wheel-only (comparison)')
        ax.plot(wheel_x[-1], wheel_y[-1], 'rs', markersize=9)
    if measured_final is not None:
        ax.plot(measured_final[0], measured_final[1], 'k*', markersize=16, label='Measured (manual)')
    ax.plot(0, 0, 'g^', markersize=10, label='start')

    error_lines = []
    if imu_x:
        error_lines.append(f"IMU error: {pos_error(cmd_final, imu_final)*100:.1f}cm, {heading_error(imu_final[2], cmd_final[2]):.1f}deg")
    if wheel_x:
        error_lines.append(f"Wheel error: {pos_error(cmd_final, wheel_final)*100:.1f}cm, {heading_error(wheel_final[2], cmd_final[2]):.1f}deg")
    if measured_final is not None:
        line = f"Measured error: {pos_error(cmd_final, measured_final)*100:.1f}cm"
        if measured_final[2] is not None:
            line += f", {heading_error(measured_final[2], cmd_final[2]):.1f}deg"
        error_lines.append(line)
    ax.text(0.02, 0.02, "\n".join(error_lines), transform=ax.transAxes,
            fontsize=9, verticalalignment='bottom',
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))

    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(f"Commanded vs Estimated vs Measured Pose - {TODAY}")
    ax.grid(True)
    ax.legend(loc='upper left')
    fig.savefig(OUT_PATH, dpi=150)
    print(f"Saved plot to {OUT_PATH}")


if __name__ == "__main__":
    main()

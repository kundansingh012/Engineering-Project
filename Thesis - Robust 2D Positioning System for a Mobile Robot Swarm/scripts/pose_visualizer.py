"""
Live 2D visualization of the rover's pose - the IMU-fused pose (computed on the
Arduino, used for actual robot control), the wheel-only pose (computed here on
the PC, following the mentor's reference-lab method - comparison/verification
track only, per thesis_odometry_plan.md), AND the commanded/ideal path (built
live from command_log.csv as F/T commands are sent) - plus a live text readout
of position error vs the commanded path. This is Step 1's live equivalent of
final_comparison_plot.py's static end-of-run comparison.

Reads live from pose_telemetry_log.csv and command_log.csv, both written by
keyborad_gem.py or square_test.py - this script only reads these log files,
never touches the serial port, so it runs as its own process alongside
whichever script is driving, with no conflict.

Start this AFTER the driving script, ideally right as you start driving - it
seeks to the end of both log files on startup so only this session's new data
is plotted, not older history from previous runs.

Heading convention note: the IMU heading (logged in degrees) is compass-convention
(clockwise-positive, matching the BNO055 and the firmware's own thetaRad=-radians(heading)
rotation), while wheel_theta and the commanded path (also logged/built in degrees)
use standard math convention (counter-clockwise-positive). The three tracks'
heading arrows and the error calculation convert consistently for this.
"""

import os
import math
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
EXPECTED_COLUMNS = 15  # timestamp,x,y,heading,cal_sys,cal_gyro,cal_accel,cal_mag,rpm_fl,rpm_fr,rpm_bl,rpm_br,wheel_x,wheel_y,wheel_theta
ARROW_LEN = 0.15  # meters, visual length of heading arrows

imu_x, imu_y = [], []
wheel_x, wheel_y = [], []
cmd_x, cmd_y = [0.0], [0.0]
cmd_heading_rad = 0.0
imu_heading_deg = 0.0
wheel_heading_deg = 0.0

fig, ax = plt.subplots(figsize=(7, 7))
ax.set_aspect('equal')
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.set_title('Live Rover Pose: Commanded (green) vs IMU-fused (blue) vs Wheel-only (red)')
ax.grid(True)

cmd_line, = ax.plot([0.0], [0.0], 'g--', linewidth=1.5, marker='o', markersize=4, label='Commanded (ideal)')
imu_line, = ax.plot([], [], 'b-', linewidth=1.5, label='IMU-fused (control)')
wheel_line, = ax.plot([], [], 'r-', linewidth=1.5, label='Wheel-only (comparison)')
imu_marker = ax.annotate('', xy=(0, 0), xytext=(0, 0),
                          arrowprops=dict(facecolor='blue', edgecolor='blue', width=2, headwidth=8))
wheel_marker = ax.annotate('', xy=(0, 0), xytext=(0, 0),
                            arrowprops=dict(facecolor='red', edgecolor='red', width=2, headwidth=8))
error_text = ax.text(0.02, 0.02, '', transform=ax.transAxes, fontsize=9,
                      verticalalignment='bottom',
                      bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
ax.legend(loc='upper left')

log_file = open(LOG_PATH, "r")
log_file.seek(0, os.SEEK_END)
print(f"Watching {LOG_PATH} for new telemetry (existing history ignored)...")

if not os.path.exists(COMMAND_LOG_PATH):
    open(COMMAND_LOG_PATH, "a").close()
command_log_file = open(COMMAND_LOG_PATH, "r")
command_log_file.seek(0, os.SEEK_END)
print(f"Watching {COMMAND_LOG_PATH} for new commands (existing history ignored)...")


def arrow_points(x, y, heading_deg, ccw_convention, length=ARROW_LEN):
    rad = math.radians(heading_deg)
    if not ccw_convention:
        rad = -rad  # compass (CW-positive) -> standard plot math (CCW-positive)
    return (x, y), (x + length * math.cos(rad), y + length * math.sin(rad))


def pos_error(x1, y1, x2, y2):
    return math.hypot(x1 - x2, y1 - y2)


def update():
    global imu_heading_deg, wheel_heading_deg, cmd_heading_rad
    new_lines = log_file.readlines()
    for line in new_lines:
        parts = line.strip().split(",")
        if len(parts) != EXPECTED_COLUMNS:
            continue
        try:
            _, x, y, heading, _, _, _, _, _, _, _, _, wx, wy, wtheta = parts
            imu_x.append(float(x))
            imu_y.append(float(y))
            imu_heading_deg = float(heading)
            wheel_x.append(float(wx))
            wheel_y.append(float(wy))
            wheel_heading_deg = float(wtheta)
        except ValueError:
            continue

    new_cmd_lines = command_log_file.readlines()
    for line in new_cmd_lines:
        parts = line.strip().split(",")
        if len(parts) != 3:
            continue
        _, cmd, param_str = parts
        try:
            value = int(param_str) / 100.0
        except ValueError:
            continue
        if cmd == 'F':
            cmd_x.append(cmd_x[-1] + value * math.cos(cmd_heading_rad))
            cmd_y.append(cmd_y[-1] + value * math.sin(cmd_heading_rad))
        elif cmd == 'T':
            # Empirically confirmed (2026-10-08): a positive T command increases the
            # RAW/compass heading, but position math here runs in the CCW convention
            # (ccw = -raw) to match the wheel-only track - so a positive T command
            # DECREASES the CCW heading. Using += here mirrored the commanded path
            # left-right relative to the real driven square.
            cmd_heading_rad -= math.radians(value)
            cmd_x.append(cmd_x[-1])
            cmd_y.append(cmd_y[-1])

    cmd_line.set_data(cmd_x, cmd_y)

    if imu_x:
        imu_line.set_data(imu_x, imu_y)
        (sx, sy), (ex, ey) = arrow_points(imu_x[-1], imu_y[-1], imu_heading_deg, ccw_convention=False)
        imu_marker.set_position((sx, sy))
        imu_marker.xy = (ex, ey)
    if wheel_x:
        wheel_line.set_data(wheel_x, wheel_y)
        (sx, sy), (ex, ey) = arrow_points(wheel_x[-1], wheel_y[-1], wheel_heading_deg, ccw_convention=True)
        wheel_marker.set_position((sx, sy))
        wheel_marker.xy = (ex, ey)

    lines = []
    cx, cy = cmd_x[-1], cmd_y[-1]
    if imu_x:
        imu_err = pos_error(imu_x[-1], imu_y[-1], cx, cy)
        lines.append(f"IMU error vs commanded: {imu_err*100:.1f} cm")
    if wheel_x:
        wheel_err = pos_error(wheel_x[-1], wheel_y[-1], cx, cy)
        lines.append(f"Wheel error vs commanded: {wheel_err*100:.1f} cm")
    error_text.set_text("\n".join(lines))

    all_x = imu_x + wheel_x + cmd_x
    all_y = imu_y + wheel_y + cmd_y
    if all_x:
        margin = 0.5
        ax.set_xlim(min(all_x) - margin, max(all_x) + margin)
        ax.set_ylim(min(all_y) - margin, max(all_y) + margin)


# Manual update loop instead of matplotlib.animation.FuncAnimation - FuncAnimation's
# internal Tkinter timer was found to call its callback exactly once then silently
# stop rescheduling (no exception, confirmed via explicit exception trapping), a
# known flaky pattern on some TkAgg setups. This plt.ion()-based loop is a more
# robust, well-established alternative for this "tail a growing file" use case.
plt.ion()
print("Window open - press Ctrl+C here to stop.")
try:
    while True:
        update()
        fig.canvas.draw()
        fig.canvas.flush_events()
        plt.pause(0.3)
except KeyboardInterrupt:
    pass
print("Visualizer stopped.")

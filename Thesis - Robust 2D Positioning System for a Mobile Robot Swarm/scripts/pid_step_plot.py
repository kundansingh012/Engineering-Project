"""
Plots the per-wheel speed response from rover_test_log.txt (wired four-wheel PID
test, 2026-08-19) - for the thesis's low-level control section (wheel-level PID
step response, wheel-to-wheel mismatch).

Each log line is one control period for all four wheels, e.g.:
    FL FWD Target: 80.00 Measured: 39.37 PWM: 50   FR FWD Target: ...
The log has no timestamps, so the x-axis assumes CONTROL_PERIOD = 100ms per line
(PID/four_wheel_PID/four_wheel_PID.ino). Also prints per-step peak/final RPM for
each wheel so the numbers quoted in the report trace back to this script.

Usage:
    python pid_step_plot.py
"""
import os
import re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_TXT = os.path.join(HERE, "rover_test_log.txt")
OUT_PNG = os.path.join(HERE, "pid_step_response.png")
CONTROL_PERIOD_S = 0.1
WHEELS = ["FL", "FR", "BL", "BR"]
WHEEL_RE = re.compile(
    r"(FL|FR|BL|BR) (FWD|BWD) Target: (-?[\d.]+) Measured: (-?[\d.]+) PWM: (-?\d+)")


def load_log():
    """Returns {wheel: {"target": [...], "measured": [...], "pwm": [...]}},
    keeping only lines that contain all four wheels."""
    data = {w: {"target": [], "measured": [], "pwm": []} for w in WHEELS}
    with open(LOG_TXT, "r", errors="ignore") as f:
        for line in f:
            matches = WHEEL_RE.findall(line)
            if len(matches) != 4:
                continue
            for wheel, direction, target, measured, pwm in matches:
                sign = -1.0 if direction == "BWD" else 1.0
                data[wheel]["target"].append(sign * float(target))
                data[wheel]["measured"].append(sign * float(measured))
                data[wheel]["pwm"].append(int(pwm))
    return data


def find_steps(target):
    """Returns (start, end) index pairs for each contiguous non-zero target block."""
    steps = []
    start = None
    for i, t in enumerate(target):
        if t != 0 and start is None:
            start = i
        elif t == 0 and start is not None:
            steps.append((start, i))
            start = None
    if start is not None:
        steps.append((start, len(target)))
    return steps


def main():
    data = load_log()
    n = len(data["FL"]["target"])
    if n == 0:
        print("No four-wheel lines found in rover_test_log.txt.")
        return
    t = [i * CONTROL_PERIOD_S for i in range(n)]
    print(f"Loaded {n} samples ({n * CONTROL_PERIOD_S:.1f}s at {CONTROL_PERIOD_S*1000:.0f}ms/line)")

    steps = find_steps(data["FL"]["target"])
    print(f"Found {len(steps)} non-zero target steps")
    for k, (s, e) in enumerate(steps, 1):
        summary = []
        for w in WHEELS:
            # Include the coast-down after the step ends, where overshoot can still peak.
            window = data[w]["measured"][s:min(e + 3, n)]
            peak = max(window, key=abs)
            summary.append(f"{w} peak={peak:.1f}")
        print(f"  step {k}: target={data['FL']['target'][s]:.0f}rpm, "
              f"{(e - s) * CONTROL_PERIOD_S:.1f}s, " + ", ".join(summary))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    ax1.plot(t, data["FL"]["target"], 'k--', linewidth=1.2, label='target')
    for w in WHEELS:
        ax1.plot(t, data[w]["measured"], linewidth=1.2, label=f'{w} measured')
        ax2.plot(t, data[w]["pwm"], linewidth=1.0, label=f'{w} PWM')
    ax1.set_ylabel('wheel speed (RPM)')
    ax1.set_title('Per-wheel PID response to 80 RPM command bursts (wired test, 2026-08-19)')
    ax1.grid(True)
    ax1.legend(loc='upper right', fontsize=8)
    ax2.set_xlabel('time (s, assuming 100ms per log line)')
    ax2.set_ylabel('PWM command')
    ax2.grid(True)
    ax2.legend(loc='upper right', fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=150)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()

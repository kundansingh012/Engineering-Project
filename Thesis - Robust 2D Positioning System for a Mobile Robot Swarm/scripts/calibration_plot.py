"""
Plots the odometry scale-calibration results from calibration_tests/SUMMARY.md
(2026-08-27, on the mat, TICKS_PER_REV = 15470) - for the thesis's odometry
calibration results section. Two panels:
  1. Estimated/actual % vs run length (shows the run-length dependence).
  2. Manual vs controlled forward/backward comparison (shows the apparent
     direction asymmetry disappearing once timing is controlled).

Values are copied from SUMMARY.md, which derives them from the raw Pose: lines in
calibration_tests/*.txt (Test 6 Run 2 was recorded live, not logged - see SUMMARY.md).
Test 1 (TICKS_PER_REV = 15500, pre-tuning) is excluded as a different configuration.

Usage:
    python calibration_plot.py
"""
import os
import statistics
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_PNG = os.path.join(HERE, "calibration_accuracy.png")

# (label, actual_m, estimated_m) - SUMMARY.md Tests 2-6
FWD_MANUAL = [("T2 r1", 0.60, 0.516), ("T2 r2", 0.60, 0.521), ("T2 r3", 0.60, 0.547),
              ("T2 r4", 0.60, 0.526), ("T2 r5", 0.65, 0.580)]
BWD_MANUAL = [("T3 r1", 0.60, 0.750), ("T3 r2", 0.60, 0.795), ("T3 r3", 0.60, 0.725),
              ("T3 r4", 0.60, 0.753), ("T3 r5", 0.60, 0.728)]
FWD_CONTROLLED = ("T4 fwd", 0.34, 0.273)
BWD_CONTROLLED = ("T4 bwd", 0.35, 0.280)
LONG_RUNS = [("T5", 1.5, 1.448), ("T6 r2", 1.5, 1.443)]


def pct(actual, estimated):
    return 100.0 * estimated / actual


def main():
    fwd_pct = [pct(a, e) for _, a, e in FWD_MANUAL]
    bwd_pct = [pct(a, e) for _, a, e in BWD_MANUAL]
    long_pct = [pct(a, e) for _, a, e in LONG_RUNS]
    ctrl_fwd = pct(FWD_CONTROLLED[1], FWD_CONTROLLED[2])
    ctrl_bwd = pct(BWD_CONTROLLED[1], BWD_CONTROLLED[2])

    print(f"Manual 0.6m fwd: mean {statistics.mean(fwd_pct):.1f}%  ({', '.join(f'{p:.1f}' for p in fwd_pct)})")
    print(f"Manual 0.6m bwd: mean {statistics.mean(bwd_pct):.1f}%  ({', '.join(f'{p:.1f}' for p in bwd_pct)})")
    print(f"Controlled 2.5s: fwd {ctrl_fwd:.1f}%, bwd {ctrl_bwd:.1f}%")
    print(f"1.5m runs: mean {statistics.mean(long_pct):.2f}%  ({', '.join(f'{p:.1f}' for p in long_pct)})")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

    # --- Panel 1: accuracy vs run length (controlled + forward manual + long runs) ---
    ax1.plot([FWD_CONTROLLED[1], BWD_CONTROLLED[1]], [ctrl_fwd, ctrl_bwd], 'bs', markersize=8,
             label='controlled 2.5s burst')
    ax1.plot([a for _, a, _ in FWD_MANUAL], fwd_pct, 'go', markersize=7, label='manual ~0.6m (fwd)')
    ax1.plot([a for _, a, _ in LONG_RUNS], long_pct, 'r^', markersize=9, label='manual 1.5m')
    ax1.axhline(100, color='k', linestyle='--', linewidth=1, label='perfect scale (100%)')
    ax1.set_xlabel('actual distance travelled (m)')
    ax1.set_ylabel('odometry estimate / actual (%)')
    ax1.set_title('Scale accuracy vs run length (mat, 15470 ticks/rev)')
    ax1.set_xlim(0, 1.7)
    ax1.set_ylim(70, 105)
    ax1.grid(True)
    ax1.legend(loc='lower right', fontsize=8)

    # --- Panel 2: direction asymmetry, manual vs controlled ---
    labels = ['manual ~0.6m', 'controlled 2.5s']
    fwd_vals = [statistics.mean(fwd_pct), ctrl_fwd]
    bwd_vals = [statistics.mean(bwd_pct), ctrl_bwd]
    x = range(len(labels))
    width = 0.35
    bars_f = ax2.bar([i - width / 2 for i in x], fwd_vals, width, label='forward')
    bars_b = ax2.bar([i + width / 2 for i in x], bwd_vals, width, label='backward')
    for bars in (bars_f, bars_b):
        for b in bars:
            ax2.text(b.get_x() + b.get_width() / 2, b.get_height() + 1, f'{b.get_height():.1f}%',
                     ha='center', fontsize=9)
    ax2.axhline(100, color='k', linestyle='--', linewidth=1)
    ax2.set_xticks(list(x))
    ax2.set_xticklabels(labels)
    ax2.set_ylabel('odometry estimate / actual (%)')
    ax2.set_title('Apparent fwd/bwd asymmetry vs controlled timing')
    ax2.set_ylim(0, 140)
    ax2.grid(True, axis='y')
    ax2.legend(loc='upper left', fontsize=8)

    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=150)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()

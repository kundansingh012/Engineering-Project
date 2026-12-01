"""Open-loop speed vs PWM (camera-measured, 5-13 Aug 2026). Data copied from
Code/Robot linear test_w2/Linear_Vx_record.xlsx (sheets 'Vx 0.2 m', 'Vy') and
Code/Robot omega_w2/omega_record.xlsx (Sheet2, average column)."""
import sys, math, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
OUT = sys.argv[1]
INK, INK2, GRID, C, DB = "#0b0b0b", "#52514e", "#e1e0d9", "#2a78d6", "#ecebe6"
plt.rcParams.update({"font.family": "Times New Roman", "font.size": 12, "axes.edgecolor": INK2, "mathtext.fontset": "stix",
                     "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2})
vx = [(15,0),(35,0),(55,0),(75,0),(95,.444),(115,.56),(135,.68),(155,.744),(175,.835),(195,.972),(215,1.061),(235,1.171),(255,1.263)]
vy = [(p,0) for p in range(5,145,5)] + [(145,.357),(155,.464),(165,.473),(175,.505),(185,.574),(195,.553),(205,.602),(215,.606),(225,.669),(235,.707),(245,.717),(255,.814)]
wz = [(p,0) for p in range(5,90,5)] + list(zip(range(90,256,5), [87.43,107.5,123.4,142.9,157.1,169.1,185.1,202.1,206.2,219.7,225.8,231.4,243,251.5,251.4,265.1,277.2,279.7,286.8,291.6,293.4,307.5,304.6,305.7,306.4,309.7,316.7,320.5,325.9,329.4,333.6,337.9,343.4,364.4]))
v60 = 60/60*math.pi*0.075                      # 0.236 m/s
w60 = math.degrees(v60/(0.095+0.07875))         # ~77.7 deg/s
fig, axs = plt.subplots(1, 3, figsize=(8.7, 2.9))
JOG = {0: 120, 1: 160}
panels = [(axs[0], vx, 75, "(a) Forward, $v_x$", "Speed (m/s)", v60, f"60 RPM cruise" + chr(10) + f"({v60:.2f} m/s)"),
          (axs[1], vy, 140, "(b) Sideways, $v_y$", "Speed (m/s)", None, None),
          (axs[2], wz, 85, "(c) Rotation in place, |ω|", "Rate (°/s)", w60, f"60 RPM cruise" + chr(10) + f"({w60:.0f}°/s)")]
for k, (ax, data, db, title, yl, ref, rl) in enumerate(panels):
    x, y = zip(*data)
    ax.axvspan(0, db + 2.5, color=DB, zorder=0)
    ax.text((db + 2.5)/2, max(y)*0.93, "no\nmotion", ha="center", va="top", fontsize=10, color=INK2)
    ax.plot(x, y, color=C, lw=2, marker="o", ms=4, zorder=3)
    if ref:
        ax.axhline(ref, color=INK, lw=1, ls="--", zorder=2)
        ax.text(252, ref - max(y)*0.03, rl, ha="right", va="top", fontsize=9.5, color=INK)
    if k in JOG:
        ax.axvline(JOG[k], color=INK2, lw=1, ls=":", zorder=2)
        ax.text(JOG[k] + 4, max(y)*(0.98 if k == 0 else 0.38), "chosen" + chr(10) + f"PWM {JOG[k]}", ha="left", va="top", fontsize=9.5, color=INK)
    ax.set_title(title, fontsize=12, color=INK)
    ax.set_xlabel("PWM (0–255)"); ax.set_ylabel(yl)
    ax.set_xlim(0, 260); ax.set_ylim(0, max(y)*1.08)
    ax.yaxis.grid(True, color=GRID, lw=0.8); ax.set_axisbelow(True)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
fig.tight_layout(w_pad=1.5)
fig.savefig(OUT, dpi=250)
print("v60", round(v60,3), "w60", round(w60,1), "vy/vx at 255", round(.814/1.263,2))

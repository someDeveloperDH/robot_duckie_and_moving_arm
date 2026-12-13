"""R3 명령값-측정값 그래프 (보고서용)

사용: python r3_plot.py r3_logs/run_20261212_174208.csv [출력.png]
6개 관절의 명령(점선)·측정(실선)을 그리고, 경로점 구간을 배경 띠로 표시.
"""
import csv
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def main():
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + "_plot.png"
    rows = list(csv.DictReader(open(src, encoding="utf-8")))
    t = [float(r["t"]) for r in rows]

    # 경로점 구간
    spans, start = [], 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i]["waypoint"] != rows[start]["waypoint"]:
            spans.append((rows[start]["waypoint"], t[start], t[i - 1]))
            start = i

    fig, axes = plt.subplots(6, 1, figsize=(12, 13), sharex=True)
    for ax, j in zip(axes, JOINTS):
        cmd = [float(r["cmd_" + j]) for r in rows]
        meas = [float(r["meas_" + j]) for r in rows]
        for k, (name, a, b) in enumerate(spans):
            if k % 2 == 0:
                ax.axvspan(a, b, color="0.93", lw=0)
        ax.plot(t, cmd, "--", color="#1f6fb4", lw=1.6, label="명령 /joint_command")
        ax.plot(t, meas, "-", color="#d1495b", lw=1.2, label="측정 /joint_states")
        ax.set_ylabel(f"{j}\n[rad]")
        ax.grid(alpha=0.3)
    ymax = axes[0].get_ylim()[1]
    for name, a, b in spans:
        axes[0].text((a + b) / 2, ymax, name, ha="center", va="bottom", fontsize=8, rotation=30)
    axes[0].legend(loc="lower right", fontsize=9)
    axes[-1].set_xlabel("시간 [s]")
    fig.suptitle(f"R3 경로점 실행: 관절 명령값 vs 측정값 ({os.path.basename(src)})", y=0.995)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print("saved", out)


if __name__ == "__main__":
    main()

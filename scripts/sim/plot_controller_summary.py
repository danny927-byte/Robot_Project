"""README summary charts for the RPP vs MPPI walker runs, from the per-run tables in docs/08.

Usage: python3 scripts/sim/plot_controller_summary.py docs/figures
Values are copied from docs/08-implementation-log.md (sections of 2026-12-02/03); raw pose logs are on the
server under results/contact_poses_{walkfix,crowd2,wide}_20261202/ (Git-ignored).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

for cand in ("NanumGothic", "NanumSquareRound", "Noto Sans CJK KR", "Noto Sans KR", "Noto Sans CJK JP"):
    if cand in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = cand
        break
plt.rcParams.update({"axes.unicode_minus": False, "font.size": 12, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.edgecolor": "#9c9c9c", "axes.grid": True,
                     "axes.axisbelow": True, "grid.color": "#e6e6e6", "xtick.color": "#5a5a5a",
                     "ytick.color": "#5a5a5a", "axes.labelcolor": "#3a3a3a", "savefig.dpi": 200})
COL = {"RPP": "#257de0", "MPPI": "#f47230"}
MARK = {"RPP": "o", "MPPI": "s"}
INK, MUTED = "#2b2b2b", "#7a7a7a"

# passerby_1 (head-on walker) minimum gap per run, cm. <= 0: robot circle and walker box overlap.
GAP = {
    "행인 2명\n(12-02 낮)": {"RPP": [-9.4, -12.7, -12.6, -6.3, -12.7], "MPPI": [7.1, -6.6, 4.2, -4.1, -5.0]},
    "행인 4명\n(12-02 밤)": {"RPP": [-12.1, -9.2, -10.3, -12.7, -8.5], "MPPI": [-11.1, -3.5, -6.7, 4.4, 3.9]},
    "행인 4명 + 여유 거리 확대\n(inflation 0.9 m)": {"RPP": [-5.4, -2.4, -11.9, -5.1, -3.8],
                                               "MPPI": [-6.8, -0.7, 0.3, 1.0, -7.4]},
}
# Time within 20 cm of any walker (all 4), s.
NEAR = {
    "행인 4명": {"RPP": [24.66, 14.16, 12.56, 29.43, 21.56], "MPPI": [13.24, 14.87, 11.29, 36.50, 12.67]},
    "행인 4명 + 여유 거리 확대": {"RPP": [18.77, 21.64, 19.36, 22.21, 15.75], "MPPI": [27.04, 24.97, 20.80, 22.75, 19.48]},
}
SRC = "출처: docs/08-implementation-log.md 회차별 표 (Gazebo 실제 자세, 각 제어기 5회, 행인은 로봇이 약국을 떠날 때 출발)"


def strip(ax, groups, ylabel):
    for gi, (name, d) in enumerate(groups.items()):
        for ci, ctl in enumerate(("RPP", "MPPI")):
            x = gi + (ci - 0.5) * 0.32
            vals = sorted(d[ctl])
            xs = [x + (i - 2) * 0.035 for i in range(len(vals))]
            ax.scatter(xs, vals, s=70, marker=MARK[ctl], color=COL[ctl], edgecolor="white", linewidth=1.5,
                       zorder=3, label=ctl if gi == 0 else None)
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels(list(groups))
    ax.set_xlim(-0.6, len(groups) - 0.4)
    ax.set_ylabel(ylabel)
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left", frameon=False, ncol=2, bbox_to_anchor=(0, 1.02))


def main(out):
    os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(figsize=(9, 5.2))
    ax.axhspan(-15, 0, color="#f3f3f3", zorder=0)
    ax.axhline(0, color=INK, lw=1.1, zorder=1)
    strip(ax, GAP, "정면 행인(passerby_1)과의 최소 틈 (cm)")
    ax.set_ylim(-15, 10)
    ax.text(len(GAP) - 0.45, -14.2, "0 아래 = 로봇과 행인 충돌 형상이 겹침", ha="right", color=MUTED, fontsize=10)
    ax.set_title("정면으로 마주친 행인과의 최소 틈, 회차별", loc="left", color=INK, fontsize=14, pad=22)
    fig.text(0.01, 0.01, SRC, fontsize=8, color=MUTED)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, "walkers_rpp_mppi_gap.png"))
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 5.0))
    strip(ax, NEAR, "행인 20 cm 안에 머문 시간, 4명 합계 (s)")
    ax.set_ylim(0, 40)
    ax.set_title("행인 가까이(20 cm 미만) 머문 시간, 회차별", loc="left", color=INK, fontsize=14, pad=22)
    fig.text(0.01, 0.01, SRC, fontsize=7.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, "walkers_rpp_mppi_near.png"))
    plt.close(fig)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "docs/figures")

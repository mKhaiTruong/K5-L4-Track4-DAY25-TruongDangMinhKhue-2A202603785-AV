"""Charts for the report, drawn only from results/*.csv (run from src/av/: python figures/plot.py).

cte_vs_delay.png   experiment A: CTE rms vs actuator delay, one line per law, one panel per speed
                   (a failed run, completed = 0, is drawn as an open marker at its CTE rms before leaving the road)
eval_delay.png     experiment B: completed runs and median CTE rms of the controller on the eval seeds,
                   with and without the safety filter
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"


def read(name):
    with open(RES / f"{name}.csv", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def fig_delay_sweep():
    rows = read("delay_sweep")
    series = {"pure_pursuit": ("pure pursuit", "#2e548a", "o"), "stanley": ("Stanley", "#c83538", "s"),
              "mpc": ("MPC (không bù trễ)", "#667085", "^"), "mpc+comp": ("MPC bù trễ", "#2f8f5b", "D")}
    speeds = sorted({float(r["v_set"]) for r in rows})
    fig, axes = plt.subplots(1, len(speeds), figsize=(12, 3.8), sharey=True)
    for ax, v in zip(axes, speeds):
        for key, (label, color, mk) in series.items():
            kind, comp = (key.split("+")[0], key.endswith("comp"))
            sub = [r for r in rows if r["kind"] == kind and float(r["v_set"]) == v
                   and bool(r["comp_delay"] and float(r["comp_delay"]) > 0) == comp]
            if comp:   # the compensated MPC has no 0 s row: at 0 s it is the plain MPC
                sub += [r for r in rows if r["kind"] == kind and float(r["v_set"]) == v and float(r["delay"]) == 0.0]
            sub.sort(key=lambda r: float(r["delay"]))
            if not sub:
                continue
            d = np.array([float(r["delay"]) for r in sub])
            c = np.array([float(r["cte_rms"]) for r in sub])
            ok = np.array([r["completed"] == "1" for r in sub])
            ax.plot(d, c, color=color, lw=1.6, label=label)
            ax.scatter(d[ok], c[ok], color=color, marker=mk, zorder=3)
            ax.scatter(d[~ok], c[~ok], facecolors="white", edgecolors=color, marker=mk, zorder=3)
        ax.set_yscale("log")
        ax.set_title(f"v_set = {v:.0f} m/s")
        ax.set_xlabel("trễ actuator τ (s)")
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(alpha=0.3, which="both")
    axes[0].set_ylabel("CTE rms (m, thang log)")
    axes[-1].legend(fontsize=8, loc="lower right")
    fig.suptitle("TN A · CTE rms theo trễ, đường trống (điểm rỗng = off_road, không hoàn thành)", fontsize=11)
    fig.tight_layout()
    fig.savefig(HERE / "cte_vs_delay.png", dpi=110)
    plt.close(fig)


def fig_eval():
    rows = read("eval")
    delays = sorted({float(r["delay"]) for r in rows})
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.5))
    for safety, label, color in (("0", "controller", "#c83538"), ("1", "controller + safety filter", "#2f8f5b")):
        n_ok, cte = [], []
        for d in delays:
            sub = [r for r in rows if r["safety"] == safety and float(r["delay"]) == d]
            n_ok.append(sum(r["completed"] == "1" for r in sub))
            cte.append(float(np.median([float(r["cte_rms"]) for r in sub])))
        off = -0.01 if safety == "0" else 0.01
        a1.bar(np.array(delays) + off * 2, n_ok, width=0.035, color=color, label=label)
        a2.plot(delays, cte, marker="o", color=color, label=label)
    a1.set_xlabel("trễ actuator τ (s)")
    a1.set_ylabel("số lượt hoàn thành (trên 4 seed eval)")
    a1.set_xticks(delays)
    a1.set_ylim(0, 4.5)
    a2.axhline(0.30, color="#888", ls="--", lw=1)
    a2.text(0.0, 0.31, "ngưỡng 0,30 m", fontsize=8, color="#555")
    a2.set_xlabel("trễ actuator τ (s)")
    a2.set_ylabel("CTE rms trung vị (m)")
    a2.set_xticks(delays)
    a2.legend(fontsize=8)
    for ax in (a1, a2):
        ax.grid(alpha=0.3)
    fig.suptitle("TN B · controller (k_lat 2,5, k_soft 1,0) trên 4 seed eval, có xe khác", fontsize=11)
    fig.tight_layout()
    fig.savefig(HERE / "eval_delay.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    fig_delay_sweep()
    fig_eval()
    print("đã ghi", HERE / "cte_vs_delay.png", "và", HERE / "eval_delay.png")

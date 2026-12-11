"""Summaries and plots of an experiment folder (results/<name>/runs.csv).

  ./py.sh -m fp.analyze results/preprocessing

summary.csv per condition: episodes, successes, success rate with a 95% Wilson interval, perception calls and
failures per episode, mean first-call score, mean segmentation time, mean PSNR of the processed image.
by_task.csv: success rate per condition x task. Plots: success_rate.png, by_task.png, score_vs_psnr.png.
"""

from __future__ import annotations

import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _mean(xs):
    xs = [x for x in xs if x is not None and math.isfinite(x)]
    return sum(xs) / len(xs) if xs else None


def analyze(folder: Path) -> list[dict]:
    folder = Path(folder)
    rows = list(csv.DictReader(open(folder / "runs.csv")))
    if not rows:
        return []
    by = defaultdict(list)
    for r in rows:
        by[r["condition"]].append(r)
    order = list(dict.fromkeys(r["condition"] for r in rows))
    cfg = folder / "config.json"
    if cfg.exists():                                   # the order the conditions were declared in
        import json

        declared = [c for c in json.loads(cfg.read_text()).get("conditions", []) if c in by]
        order = declared + [c for c in order if c not in declared]
    summ = []
    for c in order:
        rs = by[c]
        n = len(rs)
        k = sum(r["task_success"] == "True" for r in rs)
        lo, hi = wilson(k, n)
        fmt = lambda v, d=2: "" if v is None else f"{v:.{d}f}"  # noqa: E731
        summ.append({
            "condition": c, "episodes": n, "successes": k, "success_rate": f"{k / n:.2f}",
            "ci95": f"{lo:.2f}-{hi:.2f}",
            "perception_calls/ep": fmt(_mean([_f(r["perception_calls"]) for r in rs]), 1),
            "perception_failed/ep": fmt(_mean([_f(r["perception_failed"]) for r in rs]), 2),
            "first_score": fmt(_mean([_f(r["first_score"]) for r in rs])),
            "seg_s/ep": fmt(_mean([_f(r["perception_s"]) for r in rs])),
            "psnr_db": fmt(_mean([_f(r["psnr_db"]) for r in rs]), 1),
            "crashed": sum(bool(r["error"]) for r in rs)})
    with open(folder / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0]))
        w.writeheader()
        w.writerows(summ)

    tasks = list(dict.fromkeys(r["task"] for r in rows))
    grid = [[_rate([r for r in by[c] if r["task"] == t]) for t in tasks] for c in order]
    with open(folder / "by_task.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", *tasks])
        for c, g in zip(order, grid):
            w.writerow([c, *("" if v is None else f"{v:.2f}" for v in g)])

    # success rate with 95% intervals
    fig, ax = plt.subplots(figsize=(max(6, 0.75 * len(order) + 2), 4.2))
    rates = [float(s["success_rate"]) for s in summ]
    errs = [[r - float(s["ci95"].split("-")[0]) for r, s in zip(rates, summ)],
            [float(s["ci95"].split("-")[1]) - r for r, s in zip(rates, summ)]]
    ax.bar(range(len(order)), rates, color="#3b82f6", yerr=errs, capsize=4, ecolor="#374151")
    for i, s in enumerate(summ):
        ax.text(i, 0.02, f"{s['successes']}/{s['episodes']}", ha="center", va="bottom", fontsize=8, color="white")
    ax.set_xticks(range(len(order)), [_short(c) for c in order], rotation=35, ha="right", fontsize=8.5)
    ax.set_ylim(0, 1.05)
    ax.set_ylabel("task success rate")
    ax.set_title(f"{folder.name}: success rate per condition (95% Wilson interval)", fontsize=10)
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(folder / "success_rate.png", dpi=130)
    plt.close(fig)

    # per task heat map
    fig, ax = plt.subplots(figsize=(1.2 * len(tasks) + 3, 0.42 * len(order) + 1.6))
    data = [[(-0.1 if v is None else v) for v in g] for g in grid]
    im = ax.imshow(data, cmap="Blues", vmin=0, vmax=1, aspect="auto")
    for i, g in enumerate(grid):
        for j, v in enumerate(g):
            ax.text(j, i, "–" if v is None else f"{v:.2f}", ha="center", va="center", fontsize=8,
                    color="white" if (v or 0) > 0.6 else "black")
    ax.set_xticks(range(len(tasks)), tasks, rotation=25, ha="right", fontsize=8.5)
    ax.set_yticks(range(len(order)), [_short(c) for c in order], fontsize=8.5)
    ax.set_title("success rate per task", fontsize=10)
    fig.colorbar(im, ax=ax, fraction=0.03)
    fig.tight_layout()
    fig.savefig(folder / "by_task.png", dpi=130)
    plt.close(fig)

    # perception confidence against image quality
    pts = [(_f(r["psnr_db"]), _f(r["first_score"]), r["task_success"] == "True") for r in rows]
    pts = [p for p in pts if p[0] is not None and p[1] is not None]
    if pts:
        fig, ax = plt.subplots(figsize=(5.5, 4))
        for ok, col, lab in ((True, "#16a34a", "success"), (False, "#dc2626", "failure")):
            q = [p for p in pts if p[2] == ok]
            ax.scatter([p[0] for p in q], [p[1] for p in q], c=col, s=18, alpha=0.7, label=lab)
        ax.set_xlabel("PSNR of the processed image vs raw (dB)")
        ax.set_ylabel("first perception call: top mask score")
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        ax.set_title("perception confidence vs image quality", fontsize=10)
        fig.tight_layout()
        fig.savefig(folder / "score_vs_psnr.png", dpi=130)
        plt.close(fig)
    return summ


def _rate(rs):
    return None if not rs else sum(r["task_success"] == "True" for r in rs) / len(rs)


def _short(c: str) -> str:
    p = c.split("/")
    if p[0] == "llm":
        return f"model sees {p[3] if len(p) > 3 else 'raw'} | {p[1]} | {p[2]}"
    return f"{p[1]} | {p[2]}"


if __name__ == "__main__":
    import os

    for d in sys.argv[1:]:            # relative to where the command was typed (py.sh changes directory)
        for s in analyze(Path(os.environ.get("FP_CALLER_CWD", ".")) / d):
            print(s)

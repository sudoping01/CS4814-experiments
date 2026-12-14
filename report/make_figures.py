"""Figures and numbers for the report, from episodes/ and results/.

  ./py.sh ~/final-project/report/make_figures.py [--real]     (--real: also grab one live torso-camera frame, read-only)

Writes report/images/*.png and report/numbers.json.
"""
import glob, json, math, sys
from collections import defaultdict
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "report" / "images"
OUT.mkdir(parents=True, exist_ok=True)
SAM_C, NOSAM_C = "#2E86AB", "#7FB069"
TASK_NAMES = {"soup_basket": "Soup in basket", "open_drawer": "Open drawer", "wine_cabinet": "Wine on cabinet",
              "wine_rack": "Wine on rack", "bowl_drawer": "Bowl in drawer", "microwave": "Close microwave"}
ORDER = list(TASK_NAMES)
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})


def wilson(k, n, z=1.96):
    if n == 0:
        return (0, 0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0, c - h), min(1, c + h))


def fisher_two_sided(a, b, c, d):
    """2x2 Fisher exact test p-value, [[a, b], [c, d]]."""
    from math import comb
    n1, n2, k = a + b, c + d, a + c
    tot = comb(n1 + n2, k)
    pr = lambda x: comb(n1, x) * comb(n2, k - x) / tot
    p0 = pr(a)
    return min(1.0, sum(pr(x) for x in range(max(0, k - n2), min(k, n1) + 1) if pr(x) <= p0 + 1e-12))


def bars(by, title, path, labels=("SAM 3", "No SAM"), keys=("sam3", "nosam")):
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    x = np.arange(len(ORDER))
    for i, (k, lab, col) in enumerate(zip(keys, labels, (SAM_C, NOSAM_C))):
        rate = [by[(t, k)][1] / by[(t, k)][0] if by[(t, k)][0] else 0 for t in ORDER]
        ax.bar(x + (i - 0.5) * 0.38, rate, 0.38, label=lab, color=col)
        for xi, t in zip(x, ORDER):
            n, s = by[(t, k)]
            ax.text(xi + (i - 0.5) * 0.38, (s / n if n else 0) + 0.02, f"{s}/{n}", ha="center", fontsize=8)
    ax.set_xticks(x, [TASK_NAMES[t] for t in ORDER], rotation=15)
    ax.set_ylabel("Task success rate")
    ax.set_ylim(0, 1.1)
    ax.set_title(title, fontsize=10)
    ax.legend(frameon=False, ncol=2, loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def sim_llm(numbers):
    rows = [json.load(open(f)) for f in glob.glob(str(ROOT / "episodes/sim-*/result.json"))]
    by = defaultdict(lambda: [0, 0])
    for r in rows:
        by[(r["task"], r["perception"])][0] += 1
        by[(r["task"], r["perception"])][1] += bool(r["success"])
    bars(by, "Simulation, Gemini writes the program", OUT / "sim_llm_by_task.png")
    tot = {}
    for p in ("sam3", "nosam"):
        R = [r for r in rows if r["perception"] == p]
        calls = [c for r in R for c in (r.get("perception_calls") or [])]
        k, n = sum(bool(r["success"]) for r in R), len(R)
        tot[p] = {"success": k, "n": n, "rate": k / n if n else None, "ci95": wilson(k, n),
                  "mean_episode_s": float(np.mean([r["duration_s"] for r in R])),
                  "mean_seg_s": float(np.mean([c["t_seg_s"] for c in calls])), "calls": len(calls),
                  "failed_calls": sum(not c["ok"] for c in calls),
                  "motion_failures": sum(1 for r in R if not r["success"] and (r.get("failure") or "").startswith("motion"))}
    s, ns = tot["sam3"], tot["nosam"]
    tot["fisher_p"] = fisher_two_sided(s["success"], s["n"] - s["success"], ns["success"], ns["n"] - ns["success"])
    tot["by_task"] = {f"{t}/{p}": by[(t, p)] for t in ORDER for p in ("sam3", "nosam")}
    numbers["sim_llm"] = tot


def sim_fixed(numbers):
    f = ROOT / "results/fixed_sam_vs_nosam/runs.csv"
    if not f.exists():
        return
    import csv
    rows = list(csv.DictReader(open(f)))
    by = defaultdict(lambda: [0, 0])
    tot = defaultdict(lambda: [0, 0])
    for r in rows:
        p = "sam3" if r["backend"] == "sam3" else "nosam"
        ok = r["task_success"] in ("True", "true", "1")
        by[(r["task"], p)][0] += 1
        by[(r["task"], p)][1] += ok
        tot[p][0] += 1
        tot[p][1] += ok
    bars(by, "Simulation, ASPIRE's hand-written programs (only perception changes)", OUT / "sim_fixed_by_task.png")
    out = {p: {"success": tot[p][1], "n": tot[p][0], "rate": tot[p][1] / tot[p][0] if tot[p][0] else None,
               "ci95": wilson(tot[p][1], tot[p][0])} for p in tot}
    if "sam3" in out and "nosam" in out:
        a, n1, c, n2 = tot["sam3"][1], tot["sam3"][0], tot["nosam"][1], tot["nosam"][0]
        out["fisher_p"] = fisher_two_sided(a, n1 - a, c, n2 - c)
    out["by_task"] = {f"{t}/{p}": by[(t, p)] for t in ORDER for p in ("sam3", "nosam")}
    numbers["sim_fixed"] = out


def sim_perception_figure():
    """First perception call of the soup task, SAM 3 next to no SAM (seed 1)."""
    pick = lambda p: sorted(glob.glob(str(ROOT / f"episodes/sim-soup_basket-{p}-s1-*/perception/000.jpg")))
    a, b = pick("sam3"), pick("nosam")
    if a and b:
        ia, ib = cv2.imread(a[-1]), cv2.imread(b[-1])
        ib = cv2.resize(ib, (ia.shape[1], ia.shape[0]))
        cv2.imwrite(str(OUT / "sim_perception_soup.png"), np.hstack([ia, np.full((ia.shape[0], 12, 3), 255, np.uint8), ib]))


def real_perception_figure(numbers):
    sys.path.insert(0, str(ROOT))
    from real import perceive as P
    fr = P.grab()
    queries = [("orange coffee capsule", dict(colour="orange", max_cm=6)), ("white mug", dict(colour="white", min_cm=5, max_cm=14))]
    sam = [P.find_sam3(fr, q) for q, _ in queries] + [P.find_sam3(fr, "square of masking tape on the table", flat=True)]
    cla = [P.find_blob(fr, kw["colour"], q, **{k: v for k, v in kw.items() if k != "colour"}) for q, kw in queries] + [P.find_tape_square(fr, "taped square")]
    va = P.draw(fr.rgb, sam, "SAM 3 (text prompts)")
    vb = P.draw(fr.rgb, cla, "Classical: HSV + height + components; tape: top-hat + contour holes")
    img = np.hstack([va, np.full((va.shape[0], 16, 3), 255, np.uint8), vb])
    cv2.imwrite(str(OUT / "real_perception.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    numbers["real_perception"] = {"sam3": [repr(t) for t in sam], "classic": [repr(t) for t in cla]}


def main():
    nf = ROOT / "report" / "numbers.json"
    numbers = json.loads(nf.read_text()) if nf.exists() else {}
    sim_llm(numbers)
    sim_fixed(numbers)
    sim_perception_figure()
    if "--real" in sys.argv:
        real_perception_figure(numbers)
    nf.write_text(json.dumps(numbers, indent=1, default=float))
    print(json.dumps({k: v for k, v in numbers.items() if k != "real_perception"}, indent=1, default=float)[:2500])
    print(json.dumps(numbers.get("real_perception"), indent=1))


if __name__ == "__main__":
    main()

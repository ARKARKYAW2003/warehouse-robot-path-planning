"""plan_compare.py - compare Dijkstra, A* and RRT* on the order run
Start -> P1 -> P2 -> P3 -> Pack, with and without the surprise pallet.

Usage:  python3 plan_compare.py            (RRT* repeated 10x with different seeds)
        python3 plan_compare.py --runs 20
        python3 plan_compare.py --maps deadend gap      (only some scenarios)
Scenarios: static, pallet (warehouse map), deadend (U-trap), gap (narrow gap)
Outputs (folder results/):
  results_legs.csv     every leg, every planner, every RRT* run
  results_summary.csv  totals per scenario and planner (RRT*: mean and std)
  paths_<scenario>.png   planned paths + explored area
  comparison.png       bar charts: path length, planning time, nodes explored
"""
import argparse
import csv
import os
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from warehouse_map import GridMap, MAP_W, MAP_H
from planners import PLANNERS, smooth, path_length

ap = argparse.ArgumentParser()
ap.add_argument("--runs", type=int, default=10, help="RRT* repeats (random seeds)")
ap.add_argument("--maps", nargs="+", default=["static", "pallet", "medium", "dense", "deadend", "gap"])
args = ap.parse_args()
os.makedirs("results", exist_ok=True)

ALL = {"static": dict(pallet=False), "pallet": dict(pallet=True),
       "deadend": dict(map_name="deadend"), "gap": dict(map_name="gap"),
       "gap30": dict(map_name="gap30"), "medium": dict(map_name="medium"), "dense": dict(map_name="dense"),
       "custom": dict(map_name="custom")}
SCENARIOS = {k: GridMap(**ALL[k]) for k in args.maps}
TITLES = {"static": "static map", "pallet": "with surprise pallet",
          "deadend": "dead end (U-trap)", "gap": "narrow gap 34 cm",
          "gap30": "narrow gap 30 cm", "medium": "medium warehouse", "dense": "dense warehouse",
          "custom": "Team A custom map"}
COLORS = {"Dijkstra": "#1f77b4", "A*": "#2a9d2a", "RRT*": "#d62828"}

leg_rows, summary, plots = [], [], {}

for scen, gmap in SCENARIOS.items():
    for name, plan in PLANNERS.items():
        runs = args.runs if name == "RRT*" else 1
        totals = []
        for r in range(runs):
            tot = dict(raw=0.0, smooth=0.0, time=0.0, exp=0, ok=True)
            legs_out = []
            P = gmap.points
            for a, b in zip(gmap.order[:-1], gmap.order[1:]):
                kw = {"seed": r} if name == "RRT*" else {}
                res = plan(gmap, P[a], P[b], **kw)
                sp = smooth(res["path"], gmap)
                sl = path_length(sp)
                ok = res["path"] is not None
                tot["ok"] &= ok
                tot["raw"] += res["length"]; tot["smooth"] += sl
                tot["time"] += res["time_ms"]; tot["exp"] += res["expanded"]
                leg_rows.append([scen, name, r, f"{a}->{b}", ok, round(res["length"], 3),
                                 round(sl, 3), round(res["time_ms"], 1), res["expanded"]])
                legs_out.append((res, sp))
            totals.append(tot)
            if r == 0:
                plots[(scen, name)] = legs_out

        ok_runs = [t for t in totals if t["ok"]]
        def agg(key):
            vals = [t[key] for t in ok_runs]
            if not vals:
                return float("nan"), 0.0
            return st.mean(vals), (st.stdev(vals) if len(vals) > 1 else 0.0)
        row = [scen, name, f"{len(ok_runs)}/{runs}"]
        for key in ("raw", "smooth", "time", "exp"):
            m, s = agg(key)
            row += [round(m, 3), round(s, 3)]
        summary.append(row)

with open("results/results_legs.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["scenario", "planner", "run", "leg", "success", "length_raw_m",
                "length_smoothed_m", "time_ms", "expanded"])
    w.writerows(leg_rows)

with open("results/results_summary.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["scenario", "planner", "success", "length_raw_m", "length_raw_std",
                "length_smoothed_m", "length_smoothed_std", "time_ms", "time_std",
                "expanded", "expanded_std"])
    w.writerows(summary)

# ------------------------------------------------------------------ console table
print(f"\nRRT*: mean of {args.runs} runs\n")
print(f"{'scenario':8} {'planner':9} {'ok':>6} {'raw m':>7} {'smooth m':>9} {'time ms':>9} {'expanded':>9}")
for r in summary:
    print(f"{r[0]:8} {r[1]:9} {r[2]:>6} {r[3]:7.2f} {r[5]:9.2f} {r[7]:9.1f} {r[9]:9.0f}")


# ------------------------------------------------------------------ figures
def draw_map(ax, gmap):
    ax.imshow(gmap.occ.T, origin="lower", extent=(0, MAP_W, 0, MAP_H),
              cmap="Greys", alpha=0.18, vmin=0, vmax=1)
    for nm, x, y, w, h in gmap.obstacles:
        col = "#d62828" if nm == "pallet" else "#8b5a2b"
        ax.add_patch(Rectangle((x, y), w, h, color=col, alpha=0.9))
        ax.text(x + w / 2, y + h / 2, nm if nm != "pallet" else "", ha="center",
                va="center", color="w", fontsize=7, weight="bold")
    ax.add_patch(Rectangle((0, 0), MAP_W, MAP_H, fill=False, lw=1.2))
    for k, (x, y) in gmap.points.items():
        ax.plot(x, y, "o", ms=7, mfc="#f4a261", mec="k", zorder=5)
        ax.annotate(k, (x, y), xytext=(4, 5), textcoords="offset points", fontsize=8, weight="bold")
    ax.set_xlim(-0.05, MAP_W + 0.05); ax.set_ylim(-0.05, MAP_H + 0.05)
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")


for scen, gmap in SCENARIOS.items():
    fig, axes = plt.subplots(1, 3, figsize=(18, 5.2))
    for ax, name in zip(axes, PLANNERS):
        draw_map(ax, gmap)
        legs = plots[(scen, name)]
        for res, sp in legs:
            if name == "RRT*":
                for a, b in res["explored"]:
                    ax.plot([a[0], b[0]], [a[1], b[1]], color="#bbb", lw=0.3, zorder=1)
            else:
                pts = [gmap.to_xy(*c) for c in res["explored"]]
                if pts:
                    xs, ys = zip(*pts)
                    ax.scatter(xs, ys, s=1.5, color=COLORS[name], alpha=0.08, zorder=1, lw=0)
            if res["path"]:
                xs, ys = zip(*res["path"])
                ax.plot(xs, ys, color=COLORS[name], lw=1, alpha=0.6, zorder=3)
            if sp:
                xs, ys = zip(*sp)
                ax.plot(xs, ys, color=COLORS[name], lw=2.4, zorder=4)
        r = next(s for s in summary if s[0] == scen and s[1] == name)
        ax.set_title(f"{name}  |  length {r[3]:.2f} m (smoothed {r[5]:.2f} m)  |  "
                     f"{r[7]:.0f} ms  |  {r[9]:.0f} explored", fontsize=10)
    fig.suptitle(f"Order run {' → '.join(gmap.order)}  —  {TITLES[scen]}", fontsize=13)
    fig.tight_layout()
    fig.savefig(f"results/paths_{scen}.png", dpi=150)
    plt.close(fig)

# bar charts
fig, axes = plt.subplots(1, 3, figsize=(16, 4.4))
metrics = [("Path length (smoothed, m)", 5, 6), ("Planning time (ms)", 7, 8), ("Nodes / cells explored", 9, 10)]
names = list(PLANNERS)
scens = list(SCENARIOS)
width = 0.8 / len(scens)
for ax, (title, mi, si) in zip(axes, metrics):
    for k, scen in enumerate(scens):
        rows = [next(s for s in summary if s[0] == scen and s[1] == n) for n in names]
        xs = [i + (k - (len(scens) - 1) / 2) * width for i in range(len(names))]
        ax.bar(xs, [r[mi] for r in rows], width, yerr=[r[si] for r in rows], capsize=2,
               color=[COLORS[n] for n in names], alpha=1.0 - 0.2 * k, edgecolor="k", lw=0.5,
               hatch=["", "//", "..", "xx"][k % 4])
    ax.set_xticks(range(len(names))); ax.set_xticklabels(names); ax.set_title(title)
    ax.grid(axis="y", alpha=0.3)
axes[0].legend(handles=[Rectangle((0, 0), 1, 1, facecolor="#888", alpha=1.0 - 0.2 * k,
                                  hatch=["", "//", "..", "xx"][k % 4], edgecolor="k") for k in range(len(scens))],
               labels=[TITLES[s] for s in scens], fontsize=8)
fig.suptitle("Planner comparison (RRT*: mean ± std)", fontsize=12)
fig.tight_layout()
fig.savefig("results/comparison.png", dpi=150)
plt.close(fig)
print("\nSaved results/ (CSV files + paths_<scenario>.png, comparison.png)")

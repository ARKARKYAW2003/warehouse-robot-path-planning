"""sim_follow.py - test the path follower without ROS or the robot.

A simulated 2-wheel robot (with wheel-speed limits, lag and a bit of noise) drives the
order run with each planner. Results go to runs/ (CSV + PNG per planner).

Usage:  python3 sim_follow.py                 all three planners, static map
        python3 sim_follow.py --pallet        with the surprise pallet
        python3 sim_follow.py --planner astar
        python3 sim_follow.py --map deadend   (or --map gap)
"""
import argparse
import math
import random

from follower import Mission, wrap

ap = argparse.ArgumentParser()
ap.add_argument("--planner", default="all", help="astar, dijkstra, rrt or all")
ap.add_argument("--pallet", action="store_true")
ap.add_argument("--map", default="warehouse", help="warehouse, deadend or gap")
ap.add_argument("--fps", type=float, default=8.0, help="camera pose rate (real tracker ~8)")
ap.add_argument("--delay", type=float, default=0.15, help="camera + Bluetooth delay (s)")
args = ap.parse_args()

WHEEL_BASE, V_WHEEL_MAX, DT = 0.13, 0.4, 0.05
planners = ["dijkstra", "astar", "rrt"] if args.planner == "all" else [args.planner]

print(f"{'planner':9} {'leg':12} {'planned m':>9} {'driven m':>9} {'time s':>7} "
      f"{'mean err cm':>11} {'max err cm':>10}")
for p in planners:
    random.seed(1)
    m = Mission(p, pallet=args.pallet, map_name=args.map)
    x, y = m.points["Start"]
    th, vl, vr, t = math.pi / 2, 0.0, 0.0, 0.0
    history, cam, next_frame = [], None, 0.0
    while not m.done and t < 300:
        history.append((t, x, y, th))
        if t >= next_frame:                       # new camera frame (old, noisy pose)
            next_frame += 1.0 / args.fps
            past = [h for h in history if h[0] <= t - args.delay] or history[:1]
            _, px, py, pth = past[-1]
            cam = (px + random.gauss(0, 0.005), py + random.gauss(0, 0.005),
                   pth + random.gauss(0, 0.03))
        v, w = m.step(cam, t)
        # wheel targets, limited like the real robot
        tl, tr = v - w * WHEEL_BASE / 2, v + w * WHEEL_BASE / 2
        big = max(abs(tl), abs(tr))
        if big > V_WHEEL_MAX:
            tl, tr = tl * V_WHEEL_MAX / big, tr * V_WHEEL_MAX / big
        vl += (tl - vl) * 0.5          # wheel PID lag
        vr += (tr - vr) * 0.5
        m.log_wheels(t, [tl, tr, vl, vr])
        x += (vl + vr) / 2 * math.cos(th) * DT
        y += (vl + vr) / 2 * math.sin(th) * DT
        th = wrap(th + (vr - vl) / WHEEL_BASE * DT)
        t += DT
    name, rows = m.save(tag="sim")
    for r in rows:
        print(f"{r[0]:9} {r[2]:12} {r[5]:9.2f} {r[6]:9.2f} {r[7]:7.1f} "
              f"{100 * r[8]:11.1f} {100 * r[9]:10.1f}")
    print(f"  -> {name}.png")

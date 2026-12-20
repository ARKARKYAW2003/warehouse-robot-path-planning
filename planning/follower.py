"""follower.py - order-run mission + pure-pursuit path follower with heading PID.
No ROS here, so it can be tested in simulation (sim_follow.py) and used by
path_follower_node.py on the real robot.
"""
import csv
import math
import os
import time

from warehouse_map import GridMap
from planners import PLANNERS, smooth, path_length

PLANNER_ALIASES = {"astar": "A*", "a*": "A*", "dijkstra": "Dijkstra", "rrt": "RRT*", "rrt*": "RRT*"}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def densify(path, step=0.02):
    out = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(math.dist(a, b) / step))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


class Config:
    lookahead = 0.12      # m, pure pursuit look-ahead
    v_max = 0.10          # m/s forward speed
    v_min = 0.03          # m/s, slowest forward speed while following
    w_max = 1.0           # rad/s
    kp, ki, kd = 1.4, 0.0, 0.0    # heading PID (rad/s per rad) - gentle, camera is slow
    turn_in_place = math.radians(70)   # bigger heading error -> rotate on the spot
    pose_alpha = 0.5      # 0..1, smoothing of the camera pose (lower = smoother, slower)
    dv_max = 0.15         # m/s^2, how fast the speed may change
    dw_max = 2.0          # rad/s^2, how fast the turn rate may change
    goal_tol = 0.05       # m
    slow_radius = 0.25    # m, start slowing down near the goal
    pause = 2.0           # s stop at each pick point


class Mission:
    def __init__(self, planner="astar", pallet=False, cfg=None, seed=0, map_name="warehouse"):
        self.cfg = cfg or Config()
        self.pname = PLANNER_ALIASES.get(planner.lower(), planner)
        self.plan_fn = PLANNERS[self.pname]
        self.gmap = GridMap(pallet=pallet, map_name=map_name)
        self.pallet = pallet
        self.map_name = map_name
        self.points, self.order = self.gmap.points, self.gmap.order
        self.wheels = []                  # t, leg, targetL, targetR, speedL, speedR, pwmL, pwmR, vbat, vcc
        self.seed = seed
        self.leg = 0                      # index into ORDER: driving to ORDER[leg + 1]
        self.state = "PLAN"
        self.path = None
        self.dense = None
        self.idx = 0
        self.pause_until = 0.0
        self.err_i = 0.0
        self.err_prev = None
        self.t_prev = None
        self.leg_info = []                # one dict per leg
        self.samples = []                 # t, leg, x, y, th, v, w, cross-track
        self.cur = None
        self.filt = None                  # smoothed pose
        self.v_out = self.w_out = 0.0     # last command (for rate limiting)

    @property
    def done(self):
        return self.state == "DONE"

    def goal_name(self):
        return self.order[min(self.leg + 1, len(self.order) - 1)]

    def _plan(self, pose, t):
        start = (pose[0], pose[1])
        goal = self.points[self.goal_name()]
        kw = {"seed": self.seed + self.leg} if self.pname == "RRT*" else {}
        res = self.plan_fn(self.gmap, start, goal, **kw)
        if res["path"] is None:
            return False
        self.path = smooth(res["path"], self.gmap)
        self.dense = densify(self.path)
        self.idx = 0
        self.err_i, self.err_prev = 0.0, None
        self.cur = dict(planner=self.pname, pallet=self.pallet,
                        leg=f"{self.order[self.leg]}->{self.goal_name()}",
                        plan_ms=round(res["time_ms"], 1), expanded=res["expanded"],
                        planned_m=round(path_length(self.path), 3),
                        t_start=t, driven_m=0.0, errs=[], last_xy=start, path=self.path)
        return True

    def _smooth_pose(self, pose):
        a = self.cfg.pose_alpha
        if self.filt is None:
            self.filt = pose
        else:
            fx, fy, fth = self.filt
            self.filt = (fx + a * (pose[0] - fx), fy + a * (pose[1] - fy),
                         wrap(fth + a * wrap(pose[2] - fth)))
        return self.filt

    def _limit(self, v, w, t):
        dt = max(1e-3, t - (self.t_prev if self.t_prev is not None else t - 0.05))
        c = self.cfg
        v = max(self.v_out - c.dv_max * dt, min(self.v_out + c.dv_max * dt, v))
        w = max(self.w_out - c.dw_max * dt, min(self.w_out + c.dw_max * dt, w))
        self.v_out, self.w_out = v, w
        return v, w

    def step(self, pose, t):
        """pose = (x, y, theta). Returns (v, w) to send to the robot."""
        x, y, th = self._smooth_pose(pose)
        if self.state == "DONE":
            return 0.0, 0.0
        if self.state == "PAUSE":
            if t >= self.pause_until:
                self.state = "PLAN"
            self.v_out = self.w_out = 0.0
            return 0.0, 0.0
        if self.state == "PLAN":
            if not self._plan(pose, t):
                print(f"[mission] no path to {self.goal_name()}!")
                self.state = "DONE"
                return 0.0, 0.0
            self.state = "FOLLOW"
            self.t_prev = t
            self.v_out = self.w_out = 0.0
            return 0.0, 0.0

        # ---------------- FOLLOW ----------------
        c, goal = self.cfg, self.path[-1]
        dist_goal = math.dist((x, y), goal)
        cur = self.cur
        step = math.dist(cur["last_xy"], (x, y))
        if step > 0.01:                    # ignore camera jitter
            cur["driven_m"] += step
            cur["last_xy"] = (x, y)

        # closest point on the path (only move forward along it)
        best, best_d = self.idx, float("inf")
        for k in range(self.idx, min(self.idx + 60, len(self.dense))):
            d = math.dist((x, y), self.dense[k])
            if d < best_d:
                best, best_d = k, d
        self.idx = best
        cur["errs"].append(best_d)

        if dist_goal < c.goal_tol:
            cur["time_s"] = round(t - cur["t_start"], 2)
            cur["final_err_m"] = round(dist_goal, 3)
            self.leg_info.append(cur)
            self.leg += 1
            if self.leg >= len(self.order) - 1:
                self.state = "DONE"
            else:
                self.state = "PAUSE"
                self.pause_until = t + c.pause
            return 0.0, 0.0

        # look-ahead point
        tgt = self.dense[-1]
        for k in range(self.idx, len(self.dense)):
            if math.dist((x, y), self.dense[k]) >= c.lookahead:
                tgt = self.dense[k]
                break
        err = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - th)

        dt = max(1e-3, t - self.t_prev)
        self.err_i = max(-1.0, min(1.0, self.err_i + err * dt))
        d_err = 0.0 if self.err_prev is None else wrap(err - self.err_prev) / dt
        self.err_prev = err
        w = c.kp * err + c.ki * self.err_i + c.kd * d_err
        w = max(-c.w_max, min(c.w_max, w))

        if abs(err) > c.turn_in_place:
            v = 0.0
        else:
            v = c.v_max * max(math.cos(err), 0.0) ** 2
            v = min(v, c.v_max * max(dist_goal / c.slow_radius, 0.3))
            v = max(v, c.v_min)
        v, w = self._limit(v, w, t)
        self.t_prev = t

        self.samples.append([round(t, 3), cur["leg"], round(x, 4), round(y, 4), round(th, 4),
                             round(v, 3), round(w, 3), round(best_d, 4)])
        return v, w

    def log_wheels(self, t, w):
        """w = /wheel_state data [tl, tr, sl, sr, pwmL, pwmR, vbat, vcc] from robot_bridge_node."""
        if self.state == "DONE" or len(w) < 4:
            return
        leg = self.cur["leg"] if self.cur and self.state == "FOLLOW" else (
            "pause" if self.state == "PAUSE" else "plan")
        w = list(w) + [0.0] * (8 - len(w))
        self.wheels.append([round(t, 3), leg] + [round(float(v), 3) for v in w[:8]])

    def tag(self):
        return ("_pallet" if self.pallet else "") + ("" if self.map_name == "warehouse" else f"_{self.map_name}")

    # ---------------- results ----------------
    def save(self, folder="runs", tag=None):
        os.makedirs(folder, exist_ok=True)
        tag = tag or time.strftime("%Y%m%d_%H%M%S")
        name = f"{folder}/{tag}_{self.pname.replace('*', 'star')}{self.tag()}"
        with open(name + "_track.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "leg", "x", "y", "theta", "v", "w", "cross_track_m"])
            w.writerows(self.samples)
        if self.wheels:
            with open(name + "_wheels.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "leg", "target_l", "target_r", "speed_l", "speed_r",
                            "pwm_l", "pwm_r", "battery_v", "arduino5v_v"])
                w.writerows(self.wheels)
            self._plot_wheels(name + "_wheels.png")
        rows = []
        for L in self.leg_info:
            e = L["errs"] or [0]
            rows.append([L["planner"], L["pallet"], L["leg"], L["plan_ms"], L["expanded"],
                         L["planned_m"], round(L["driven_m"], 3), L.get("time_s", ""),
                         round(sum(e) / len(e), 4), round(max(e), 4), L.get("final_err_m", "")])
        with open(name + "_legs.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["planner", "pallet", "leg", "plan_ms", "expanded", "planned_m",
                        "driven_m", "time_s", "mean_track_err_m", "max_track_err_m", "final_err_m"])
            w.writerows(rows)
        self._plot(name + ".png")
        return name, rows

    def _plot(self, fname):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
        from warehouse_map import MAP_W, MAP_H
        fig, ax = plt.subplots(figsize=(9, 6.2))
        ax.imshow(self.gmap.occ.T, origin="lower", extent=(0, MAP_W, 0, MAP_H),
                  cmap="Greys", alpha=0.18, vmin=0, vmax=1)
        for nm, x, y, w, h in self.gmap.obstacles:
            ax.add_patch(Rectangle((x, y), w, h, color="#d62828" if nm == "pallet" else "#8b5a2b"))
        ax.add_patch(Rectangle((0, 0), MAP_W, MAP_H, fill=False, lw=1.2))
        for L in self.leg_info:
            xs, ys = zip(*L["path"])
            ax.plot(xs, ys, "--", color="#555", lw=1.2)
        if self.samples:
            ax.plot([s[2] for s in self.samples], [s[3] for s in self.samples],
                    color="#d62828", lw=2, label="driven")
        ax.plot([], [], "--", color="#555", label="planned")
        for k, (x, y) in self.points.items():
            ax.plot(x, y, "o", ms=7, mfc="#f4a261", mec="k")
            ax.annotate(k, (x, y), xytext=(4, 5), textcoords="offset points", fontsize=8, weight="bold")
        ax.set_aspect("equal"); ax.set_xlim(-0.05, MAP_W + 0.05); ax.set_ylim(-0.05, MAP_H + 0.05)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.legend(loc="lower right")
        tot_t = sum(L.get("time_s", 0) or 0 for L in self.leg_info)
        errs = [e for L in self.leg_info for e in L["errs"]] or [0]
        ax.set_title(f"{self.pname}{' + pallet' if self.pallet else ''}"
                     f"{'' if self.map_name == 'warehouse' else '  |  ' + self.gmap.map_name}  |  time {tot_t:.1f} s  |  "
                     f"mean tracking error {100 * sum(errs) / len(errs):.1f} cm")
        fig.tight_layout(); fig.savefig(fname, dpi=140); plt.close(fig)

    def _plot_wheels(self, fname):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        d = self.wheels
        t = [r[0] for r in d]
        fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        for k, (side, col) in enumerate([("left", "#1f77b4"), ("right", "#d62828")]):
            ax[0].plot(t, [r[2 + k] for r in d], "--", color=col, lw=1, label=f"{side} target")
            ax[0].plot(t, [r[4 + k] for r in d], color=col, lw=1.4, label=f"{side} measured")
            ax[1].plot(t, [r[6 + k] for r in d], color=col, lw=1.2, label=f"{side} PWM")
        ax[0].set_ylabel("wheel speed (m/s)"); ax[0].legend(ncol=4, fontsize=8); ax[0].grid(alpha=0.3)
        ax[1].set_ylabel("PWM (-255..255)"); ax[1].legend(ncol=2, fontsize=8); ax[1].grid(alpha=0.3)
        if any(r[8] for r in d):
            ax[2].plot(t, [r[8] for r in d], color="#2a9d2a", lw=1.4, label="battery (6xAA)")
            ax[2].plot(t, [r[9] for r in d], color="#f4a261", lw=1.4, label="Arduino 5V rail")
            ax[2].legend(fontsize=8)
        else:
            ax[2].text(0.5, 0.5, "no voltage data (old firmware)", ha="center", transform=ax[2].transAxes)
        ax[2].set_ylabel("voltage (V)"); ax[2].set_xlabel("time (s)"); ax[2].grid(alpha=0.3)
        fig.suptitle(f"Wheels and power - {self.pname}{self.tag().replace('_', ' ')}")
        fig.tight_layout(); fig.savefig(fname, dpi=130); plt.close(fig)

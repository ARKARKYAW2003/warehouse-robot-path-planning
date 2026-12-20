#!/usr/bin/env python3
"""step_test.py - wheel speed PID step response + battery voltage (no ROS needed).

Talks straight to bt_bridge.py (TCP 5005), so STOP robot_bridge_node.py first (only one client).
Needs firmware wheel_pid.ino v3 (E lines with targets, PWM, battery and 5V rail).

The robot gets speed steps (both wheels the same) and we log every E line (20 Hz):
    0 -> 0.10 -> 0.20 -> 0.10 -> 0 m/s, 4 s each      (change with --steps / --hold)

Usage (WSL, from the planning folder):
  python3 step_test.py --label lifted_6AA              # robot on a box, wheels in the air
  python3 step_test.py --label floor_6AA --hold 2.5    # on the floor (drives ~1 m forward!)
  python3 step_test.py --file runs/<..>_steptest_lifted_6AA.csv     # re-analyse a saved log
Results in runs/:  <time>_steptest_<label>.csv  (raw log)
                   <time>_steptest_<label>_metrics.csv  (rise time, overshoot, ... per step & wheel)
                   <time>_steptest_<label>.png  (speed, PWM, voltage plots)
"""
import argparse
import csv
import math
import os
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="192.168.64.1", help="Windows IP (bt_bridge.py)")
ap.add_argument("--port", type=int, default=5005)
ap.add_argument("--label", default="lifted", help="name for the files, e.g. lifted_6AA")
ap.add_argument("--steps", type=float, nargs="+", default=[0.10, 0.20, 0.10, 0.0],
                help="speed levels in m/s after a 2 s rest at 0")
ap.add_argument("--hold", type=float, default=4.0, help="seconds per level")
ap.add_argument("--file", help="analyse an existing log instead of running the test")
args = ap.parse_args()

COLS = ["t", "target_cmd", "count_l", "count_r", "speed_l", "speed_r", "target_l", "target_r",
        "pwm_l", "pwm_r", "battery_v", "arduino5v_v"]
L298N_DROP = 1.4      # V, rough voltage lost in the L298N (2 transistors per side)


# ------------------------------------------------------------------ run the test
def run_test():
    plan = [(2.0, 0.0)] + [(args.hold, v) for v in args.steps]
    total = sum(d for d, _ in plan)
    print(f"Connecting to {args.host}:{args.port} ...")
    s = socket.create_connection((args.host, args.port), timeout=3)
    s.settimeout(0.05)
    # throw away old lines the bridge saved up before we connected
    t_end = time.time() + 0.5
    while time.time() < t_end:
        try:
            if not s.recv(4096):
                break
        except socket.timeout:
            pass
    rows, buf = [], b""
    t0 = time.time()
    last_rx = t0
    last_send, cur = 0.0, None
    print(f"Running {total:.0f} s: " + " -> ".join(f"{v:.2f}" for _, v in plan) + " m/s")
    try:
        while True:
            t = time.time() - t0
            if t > total + 0.5:
                break
            acc, target = 0.0, 0.0
            for d, v in plan:
                acc += d
                if t < acc:
                    target = v
                    break
            if target != cur or t - last_send > 0.25:      # M holds until S, resend anyway
                s.sendall(f"M {target:.3f} {target:.3f}\n".encode())
                cur, last_send = target, t
            try:
                data = s.recv(1024)
                if data:
                    buf += data
                    last_rx = time.time()
            except socket.timeout:
                pass
            if time.time() - last_rx > 2.0:
                raise SystemExit("No data from the robot for 2 s - Bluetooth link is stuck. "
                                 "Restart bt_bridge.py (and check no nc/ROS node is connected), then try again.")
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                p = line.decode(errors="ignore").split()
                if not p:
                    continue
                if p[0] != "E":
                    print("robot:", " ".join(p))
                    continue
                if len(p) < 11:
                    print("Old firmware (E line has", len(p) - 1, "values) - upload wheel_pid.ino v3")
                    continue
                try:
                    rows.append([round(time.time() - t0, 3), target] + [float(x) for x in p[1:11]])
                except ValueError:
                    pass
    finally:
        s.sendall(b"S\n")
        s.close()
    if not rows:
        raise SystemExit("No E lines received - is the robot on and bt_bridge.py connected?")
    os.makedirs("runs", exist_ok=True)
    name = f"runs/{time.strftime('%Y%m%d_%H%M%S')}_steptest_{args.label}"
    with open(name + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    print(f"Saved {name}.csv ({len(rows)} samples)")
    return name, rows


def load(path):
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        rows = [[float(x) for x in row] for row in r]
    return path[:-4], rows


# ------------------------------------------------------------------ analysis
SMOOTH_S = 0.25       # moving-average window for the measured speed (20-slot encoder is coarse)


def smooth(t, y, win=SMOOTH_S):
    """Centred moving average over +-win/2 seconds."""
    out, j0, j1, acc = [], 0, 0, 0.0
    n = len(t)
    for i in range(n):
        while j1 < n and t[j1] <= t[i] + win / 2:
            acc += y[j1]; j1 += 1
        while t[j0] < t[i] - win / 2:
            acc -= y[j0]; j0 += 1
        out.append(acc / (j1 - j0))
    return out


def step_metrics(rows):
    """Split the log at every change of the commanded speed and measure each wheel's response
    on the smoothed speed: dead time, rise time, peak / overshoot, undershoot or stall,
    settling time, steady-state error, PWM and battery."""
    out = []
    T = [r[0] for r in rows]
    S = {"left": smooth(T, [r[4] for r in rows]), "right": smooth(T, [r[5] for r in rows])}
    changes = [i for i in range(1, len(rows)) if rows[i][1] != rows[i - 1][1]]
    bounds = changes + [len(rows)]
    for k, i0 in enumerate(changes):
        i1 = bounds[k + 1]
        v0, v1 = rows[i0 - 1][1], rows[i0][1]
        dv = v1 - v0
        t_start = T[i0]
        t = [T[i] - t_start for i in range(i0, i1)]
        for side, pcol in [("left", 8), ("right", 9)]:
            y = S[side][i0:i1]
            res = dict(step=f"{v0:.2f}->{v1:.2f}", wheel=side, from_ms=v0, to_ms=v1)
            last = [yy for tt, yy in zip(t, y) if tt >= t[-1] - 1.0] or y[-1:]
            ss = sum(last) / len(last)
            res["steady_speed_ms"] = round(ss, 4)
            res["steady_err_pct"] = round(100 * (v1 - ss) / v1, 1) if abs(v1) > 1e-6 else ""

            def first(frac):
                lvl = v0 + frac * dv
                for tt, yy in zip(t, y):
                    if (dv > 0 and yy >= lvl) or (dv < 0 and yy <= lvl):
                        return tt
                return None
            t10, t90 = first(0.1), first(0.9)
            res["dead_time_s"] = round(t10, 2) if t10 is not None else ""
            res["rise_time_s"] = round(t90 - t10, 2) if t10 is not None and t90 is not None else ""
            if dv > 0:
                peak = max(y)
                res["peak_ms"] = round(peak, 3)
                res["overshoot_pct"] = round(max(0.0, 100 * (peak - v1) / dv), 0)
                res["undershoot_pct"] = ""
            else:
                low = min(y)
                res["peak_ms"] = round(low, 3)
                res["overshoot_pct"] = ""
                res["undershoot_pct"] = round(max(0.0, 100 * (v1 - low) / -dv), 0) if v1 > 0 else ""
            # stall: wheel (almost) stopped although the target is not zero
            dt = [t[i + 1] - t[i] for i in range(len(t) - 1)] + [0]
            res["stall_s"] = round(sum(d for d, yy in zip(dt, y) if v1 > 0 and yy < 0.02), 2) if v1 > 0 else ""
            band = max(0.2 * abs(dv), 0.02)       # +-20 % of the step (min 2 cm/s): encoder noise is about +-1.5 cm/s
            outside = [tt for tt, yy in zip(t, y) if abs(yy - v1) > band]
            res["settle_time_s"] = round(outside[-1], 2) if outside else 0.0
            pw = [abs(rows[i][pcol]) for i in range(i0, i1) if T[i] - t_start >= t[-1] - 1.0]
            res["steady_pwm"] = round(sum(pw) / len(pw), 0) if pw else ""
            vb = [rows[i][10] for i in range(i0, i1) if T[i] - t_start >= t[-1] - 1.0]
            res["battery_steady_v"] = round(sum(vb) / len(vb), 2) if vb else ""
            res["battery_min_v"] = round(min(rows[i][10] for i in range(i0, i1)), 2)
            res["arduino5v_min_v"] = round(min(rows[i][11] for i in range(i0, i1)), 2)
            out.append(res)
    return out


def plot(name, rows, metrics):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [r[0] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    ax[0].step(t, [r[1] for r in rows], where="post", color="k", lw=1.3, label="target")
    for col, c, nm in [(4, "#1f77b4", "left"), (5, "#d62828", "right")]:
        ax[0].plot(t, [r[col] for r in rows], color=c, lw=0.8, alpha=0.35)
        ax[0].plot(t, smooth(t, [r[col] for r in rows]), color=c, lw=1.8, label=f"{nm} wheel ({SMOOTH_S} s avg)")
    ax[0].set_ylabel("speed (m/s)"); ax[0].legend(fontsize=8); ax[0].grid(alpha=0.3)
    ax[1].plot(t, [r[8] for r in rows], color="#1f77b4", lw=1.3, label="left PWM")
    ax[1].plot(t, [r[9] for r in rows], color="#d62828", lw=1.3, label="right PWM")
    ax[1].set_ylabel("PWM (0-255)"); ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)
    ax[2].plot(t, [r[10] for r in rows], color="#2a9d2a", lw=1.5, label="battery")
    ax[2].plot(t, [r[11] for r in rows], color="#f4a261", lw=1.5, label="Arduino 5V rail")
    ax[2].set_ylabel("voltage (V)"); ax[2].set_xlabel("time (s)"); ax[2].legend(fontsize=8); ax[2].grid(alpha=0.3)
    up = [m for m in metrics if m["from_ms"] == 0 and m["to_ms"] > 0]
    if up:
        txt = "  |  ".join(f"{m['wheel']}: dead {m['dead_time_s']} s, rise {m['rise_time_s']} s, "
                           f"overshoot {m['overshoot_pct']:.0f} %, settle {m['settle_time_s']} s" for m in up)
        ax[0].set_title(f"0 -> {up[0]['to_ms']:.2f} m/s   {txt}", fontsize=8.5)
    fig.suptitle(f"Wheel speed PID step test - {os.path.basename(name)}", fontsize=12)
    fig.tight_layout()
    fig.savefig(name + ".png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    name, rows = load(args.file) if args.file else run_test()
    metrics = step_metrics(rows)
    keys = ["step", "wheel", "from_ms", "to_ms", "dead_time_s", "rise_time_s", "peak_ms", "overshoot_pct",
            "undershoot_pct", "stall_s", "settle_time_s", "steady_speed_ms", "steady_err_pct", "steady_pwm",
            "battery_steady_v", "battery_min_v", "arduino5v_min_v"]
    with open(name + "_metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for m in metrics:
            w.writerow({k: m.get(k, "") for k in keys})
    plot(name, rows, metrics)
    print(f"\nSpeed smoothed over {SMOOTH_S} s. dead = time until 10 % of the step, rise = 10->90 %, settle = stays within +-20 % of the step.")
    print(f"{'step':11} {'wheel':6} {'dead s':>6} {'rise s':>6} {'peak':>6} {'over%':>6} {'under%':>6} "
          f"{'stall s':>7} {'settle':>6} {'ss err%':>7} {'pwm':>4} {'bat V':>6}")
    for m in metrics:
        print(f"{m['step']:11} {m['wheel']:6} {str(m['dead_time_s']):>6} {str(m['rise_time_s']):>6} "
              f"{m['peak_ms']:>6} {str(m['overshoot_pct']):>6} {str(m['undershoot_pct']):>6} "
              f"{str(m['stall_s']):>7} {m['settle_time_s']:>6} {str(m['steady_err_pct']):>7} "
              f"{str(m['steady_pwm']):>4} {str(m['battery_steady_v']):>6}")
    rest = [r[10] for r in rows if r[1] == 0 and r[8] == 0 and r[9] == 0]
    if rest:
        print(f"\nBattery: {sum(rest) / len(rest):.2f} V at rest (motors off), lowest {min(r[10] for r in rows):.2f} V. "
              f"Arduino 5V lowest {min(r[11] for r in rows):.2f} V.")
    print(f"Saved {name}_metrics.csv and {name}.png")

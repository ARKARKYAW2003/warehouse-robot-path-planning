"""make_results.py - build Team A's experimental data workbook from the runs/ folder.

Usage:  python3 make_results.py runs/ Team_A_Experimental_Data.xlsx [planning_results_summary.csv]
Re-run it after new runs to refresh the workbook.
"""
import csv
import glob
import math
import os
import re
import sys

from openpyxl import Workbook
from openpyxl.chart import BarChart, Reference
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter

from warehouse_map import layout

RUNS = sys.argv[1] if len(sys.argv) > 1 else "runs"
OUT = sys.argv[2] if len(sys.argv) > 2 else "Team_A_Experimental_Data.xlsx"
PLAN_SUMMARY = sys.argv[3] if len(sys.argv) > 3 else None

SCENARIOS = ["static", "pallet", "custom", "medium", "dense", "deadend", "gap", "gap30"]
SCEN_MAP = {"static": "warehouse", "pallet": "warehouse", "custom": "custom", "medium": "medium", "dense": "dense",
            "deadend": "deadend", "gap": "gap", "gap30": "gap30"}
LEG_ORDER = ["Start->P1", "Pack->P1", "P1->P2", "P2->P3", "P3->Pack", "P1->Pack", "P2->Goal", "P1->Goal", "P3->Goal"]
FONT = "Arial"
HEAD_FILL = PatternFill("solid", start_color="1F3A5F")
SUB_FILL = PatternFill("solid", start_color="DCE6F1")
NOTE_FILL = PatternFill("solid", start_color="FFF2CC")
thin = Side(style="thin", color="BFBFBF")
BOX = Border(left=thin, right=thin, top=thin, bottom=thin)


def f(x, default=None):
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


# ------------------------------------------------------------------ read runs
runs, legs, samples = [], [], []
wheel_runs, wheel_samples = [], []
for legs_file in sorted(glob.glob(os.path.join(RUNS, "2026*_legs.csv"))):
    base = os.path.basename(legs_file)[:-len("_legs.csv")]
    m = re.match(r"(\d{8})_(\d{6})_(Astar|Dijkstra|RRTstar)(_pallet)?(_custom|_medium|_dense|_deadend|_gap30|_gap)?$", base)
    if not m:
        continue
    date, time_, pl, pal, mp = m.groups()
    planner = {"Astar": "A*", "Dijkstra": "Dijkstra", "RRTstar": "RRT*"}[pl]
    scenario = mp[1:] if mp else ("pallet" if pal else "static")
    START = layout(SCEN_MAP[scenario])["points"]["Start"]
    track_file = os.path.join(RUNS, base + "_track.csv")
    trows = list(csv.DictReader(open(track_file))) if os.path.exists(track_file) else []
    lrows = list(csv.DictReader(open(legs_file)))

    x0 = f(trows[0]["x"]) if trows else None
    y0 = f(trows[0]["y"]) if trows else None
    wmax = max((abs(f(r["w"], 0)) for r in trows), default=0)
    vmax = max((f(r["v"], 0) for r in trows), default=0)
    flips = sum(1 for a, b in zip(trows, trows[1:])
                if f(a["w"], 0) * f(b["w"], 0) < 0 and abs(f(a["w"], 0) - f(b["w"], 0)) > 0.5)

    if date == "20261128":
        kind = "dry run (old 3x2 m map, no robot)"
    elif x0 is not None and math.dist((x0, y0), START) > 0.4:
        kind = "started at Pack"
    else:
        kind = "full run from Start"
    controller = ("v2 smoothed (w_max 1.0)" if wmax <= 1.05 else
                  "v1 (w_max 1.5, 0.15 m/s)" if vmax > 0.12 else
                  "v1 (w_max 1.5, 0.10 m/s, 12 cm radius)")

    run_id = f"{date[4:6]}-{date[6:]} {time_[:2]}:{time_[2:4]}:{time_[4:]}"
    errs = [f(r["cross_track_m"], 0) for r in trows]
    runs.append(dict(
        run_id=run_id, planner=planner, scenario=scenario, kind=kind, controller=controller,
        start_x=x0, start_y=y0, legs=len(lrows),
        time_s=sum(f(r["time_s"], 0) for r in lrows),
        planned_m=sum(f(r["planned_m"], 0) for r in lrows),
        driven_m=sum(f(r["driven_m"], 0) for r in lrows),
        plan_ms=sum(f(r["plan_ms"], 0) for r in lrows),
        expanded=sum(int(f(r["expanded"], 0)) for r in lrows),
        mean_err_cm=100 * (sum(errs) / len(errs)) if errs else None,
        max_err_cm=100 * max(errs) if errs else None,
        final_err_cm=100 * sum(f(r["final_err_m"], 0) for r in lrows) / max(1, len(lrows)),
        steer_flips=flips, samples=len(trows), source=base))
    wfile = os.path.join(RUNS, base + "_wheels.csv")
    if os.path.exists(wfile):
        wrows = list(csv.DictReader(open(wfile)))
        drive = [r for r in wrows if r["leg"] not in ("pause", "plan")]
        def mean(xs):
            xs = [x for x in xs if x is not None]
            return sum(xs) / len(xs) if xs else None
        bat = [f(r["battery_v"]) for r in wrows if f(r["battery_v"], 0) > 0]
        v5 = [f(r["arduino5v_v"]) for r in wrows if f(r["arduino5v_v"], 0) > 0]
        wheel_runs.append(dict(
            run_id=run_id, planner=planner, scenario=scenario, kind=kind, samples=len(wrows),
            err_l=100 * mean([abs(f(r["target_l"], 0) - f(r["speed_l"], 0)) for r in drive]) if drive else None,
            err_r=100 * mean([abs(f(r["target_r"], 0) - f(r["speed_r"], 0)) for r in drive]) if drive else None,
            pwm_l=mean([abs(f(r["pwm_l"], 0)) for r in drive]), pwm_r=mean([abs(f(r["pwm_r"], 0)) for r in drive]),
            bat_start=mean(bat[:20]) if bat else None, bat_min=min(bat) if bat else None,
            bat_end=mean(bat[-20:]) if bat else None, v5_min=min(v5) if v5 else None, source=base))
        for r in wrows:
            wheel_samples.append([run_id, planner, scenario, f(r["t"]), r["leg"]] +
                                 [f(r[k]) for k in ["target_l", "target_r", "speed_l", "speed_r",
                                                    "pwm_l", "pwm_r", "battery_v", "arduino5v_v"]])
    for r in lrows:
        legs.append(dict(run_id=run_id, planner=planner, scenario=scenario, kind=kind,
                         leg=r["leg"].replace("Start->P1", "Start->P1" if kind != "started at Pack" else "Pack->P1"),
                         plan_ms=f(r["plan_ms"]), expanded=int(f(r["expanded"], 0)),
                         planned_m=f(r["planned_m"]), driven_m=f(r["driven_m"]),
                         time_s=f(r["time_s"]), mean_err_cm=100 * f(r["mean_track_err_m"], 0),
                         max_err_cm=100 * f(r["max_track_err_m"], 0),
                         final_err_cm=100 * f(r["final_err_m"], 0)))
    for r in trows:
        samples.append([run_id, planner, scenario, f(r["t"]), r["leg"], f(r["x"]), f(r["y"]),
                        f(r["theta"]), f(r["v"]), f(r["w"]), f(r["cross_track_m"])])

runs.sort(key=lambda r: r["run_id"])
legs.sort(key=lambda r: (r["run_id"], LEG_ORDER.index(r["leg"]) if r["leg"] in LEG_ORDER else 99))
print(f"{len(runs)} runs, {len(legs)} legs, {len(samples)} track samples")

# ------------------------------------------------------------------ workbook helpers
wb = Workbook()


def style_header(ws, row, ncols, fill=HEAD_FILL, color="FFFFFF"):
    for c in range(1, ncols + 1):
        cell = ws.cell(row=row, column=c)
        cell.font = Font(name=FONT, bold=True, color=color)
        cell.fill = fill
        cell.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        cell.border = BOX


def set_widths(ws, widths):
    for i, w in enumerate(widths, 1):
        ws.column_dimensions[get_column_letter(i)].width = w


def font_all(ws):
    for row in ws.iter_rows():
        for c in row:
            if c.font is None or c.font.name != FONT:
                c.font = Font(name=FONT, bold=c.font.bold if c.font else False,
                              color=c.font.color if c.font else None,
                              italic=c.font.italic if c.font else False,
                              size=c.font.size if c.font else 11)


def write_table(ws, start_row, headers, rows, formats=None):
    for j, h in enumerate(headers, 1):
        ws.cell(row=start_row, column=j, value=h)
    style_header(ws, start_row, len(headers))
    for i, r in enumerate(rows, start_row + 1):
        for j, v in enumerate(r, 1):
            c = ws.cell(row=i, column=j, value=v)
            c.border = BOX
            if formats and formats[j - 1]:
                c.number_format = formats[j - 1]
    return start_row + len(rows)


# ------------------------------------------------------------------ README
ws = wb.active
ws.title = "README"
lines = [
    ("Team A - Warehouse Robot Path Planning: Experimental Data", "title"),
    ("Motor Control final project. Real robot runs of the order Start -> P1 -> P2 -> P3 -> Pack "
     "with three planners (A*, Dijkstra, RRT*), with and without the surprise pallet.", ""),
    ("", ""),
    ("Setup", "h"),
    ("Floor: taped 2.23 x 1.69 m map, 8 shelf boxes 15 x 25 cm, pallet box 15 x 25 cm in the middle aisle.", ""),
    ("Robot: 2WD kit, Arduino Uno, L298N, LM393 speed sensors (20-slot discs, 65 mm wheels), HC-05 Bluetooth. "
     "Power: 4xAA motors + 9 V Arduino for the 29-30 Nov runs; 6xAA for everything from 2 Dec "
     "(firmware v3 also logs battery voltage on A0 and the Arduino 5V rail).", ""),
    ("Control: wheel speed PID on the Arduino (20 Hz); ROS 2 Jazzy path follower (pure pursuit + heading PID).", ""),
    ("Localisation: overhead AVerMedia webcam + ArUco markers (corner IDs 1-4, robot ID 0), about 8 fps.", ""),
    ("Planner map: 1 cm grid, robot radius 12 cm, 6 cm keep-away zone with cost penalty; speed 0.10 m/s.", ""),
    ("", ""),
    ("Sheets", "h"),
    ("Summary - averages per planner and scenario, full runs from Start only (formulas over the Runs sheet).", ""),
    ("Leg_summary - averages per leg over ALL real runs (P1->P2, P2->P3, P3->Pack are the same from either start).", ""),
    ("Runs - one row per run, with labels for run type and controller version.", ""),
    ("Legs - one row per leg of every run.", ""),
    ("Simulation - planner comparison in simulation on the same map (RRT*: mean of 10 seeds).", ""),
    ("Charts - bar charts of the Summary sheet.", ""),
    ("Track_samples - every 20 Hz sample the path follower logged (pose, commands, cross-track error).", ""),
    ("Wheels_power - per run: wheel speed tracking error, PWM, battery and Arduino 5V voltage (firmware v3).", ""),
    ("Step_tests - wheel speed PID step response: rise time, overshoot, settling, steady-state error.", ""),
    ("Wheel_samples - every 20 Hz wheel/power sample (firmware v3 runs).", ""),
    ("Harder maps: medium = 3 rows x 2 long shelves + 1 blocked crossing (13 boxes); dense = same shelves "
     "with 6 more boxes so each row has one opening and the robot zig-zags (18 boxes). Order Start -> P1 -> P2 -> P3 -> Pack.", ""),
    ("Optional maps: deadend = U-trap of 9 boxes; gap = wall with a 34 cm gap (gap30: 30 cm). Order Start -> P1 -> Pack.", ""),
    ("", ""),
    ("Definitions", "h"),
    ("time_s - driving time from leg start until within 5 cm of the goal (2 s pauses at pick points not included).", ""),
    ("planned_m / driven_m - planned path length / distance measured by the camera (moves under 1 cm ignored).", ""),
    ("mean / max tracking error - distance from the robot to the planned path (cross-track error).", ""),
    ("final error - distance to the goal point when the robot stopped (goal tolerance 5 cm).", ""),
    ("plan_ms - planning time on the laptop for all 4 legs. expanded - grid cells (A*, Dijkstra) or tree nodes (RRT*).", ""),
    ("steer_flips - times the turn command switched direction by more than 0.5 rad/s (a measure of wiggling).", ""),
    ("", ""),
    ("Notes on the data (honest labels)", "h"),
    ("'started at Pack': the robot was not put back on Start, so the first leg is Pack -> P1 (about 2.7 m). "
     "Kept in Runs/Legs/Leg_summary, left out of Summary.", "note"),
    ("'dry run': 28 Nov test of the follower in software only, on the old 3 x 2 m map. Not a real robot run.", "note"),
    ("Controller: all real runs on 29 Nov used v1 steering (heading gain 2.5, max turn 1.5 rad/s), which "
     "wiggles because the camera is slow. A smoothed v2 (gain 1.4, max 1.0 rad/s, pose filter, rate limits) "
     "was written afterwards and reduced wiggling from 108 to 0 direction flips in simulation; real v2 runs to follow.", "note"),
    ("Earlier failed attempt (not in this data): robot radius 8.5 cm and 0.15 m/s - the robot hit and pushed boxes. "
     "Fixed by radius 12 cm + keep-away zone + lower speed.", "note"),
]
for i, (text, kind) in enumerate(lines, 1):
    c = ws.cell(row=i, column=1, value=text)
    c.alignment = Alignment(wrap_text=True, vertical="top")
    if kind == "title":
        c.font = Font(name=FONT, bold=True, size=14)
    elif kind == "h":
        c.font = Font(name=FONT, bold=True, size=12)
    else:
        c.font = Font(name=FONT)
    if kind == "note":
        c.fill = NOTE_FILL
ws.column_dimensions["A"].width = 130

# ------------------------------------------------------------------ Runs
wr = wb.create_sheet("Runs")
run_cols = [("Run", "run_id", None, 16), ("Planner", "planner", None, 10), ("Scenario", "scenario", None, 10),
            ("Run type", "kind", None, 30), ("Controller", "controller", None, 34),
            ("Start x (m)", "start_x", "0.00", 10), ("Start y (m)", "start_y", "0.00", 10),
            ("Legs", "legs", "0", 6), ("Drive time (s)", "time_s", "0.0", 12),
            ("Planned (m)", "planned_m", "0.00", 11), ("Driven (m)", "driven_m", "0.00", 11),
            ("Plan time (ms)", "plan_ms", "#,##0", 12), ("Expanded", "expanded", "#,##0", 11),
            ("Mean track err (cm)", "mean_err_cm", "0.0", 13), ("Max track err (cm)", "max_err_cm", "0.0", 13),
            ("Mean final err (cm)", "final_err_cm", "0.0", 13), ("Steer flips", "steer_flips", "0", 10),
            ("Samples", "samples", "#,##0", 9), ("Source file", "source", None, 30)]
last_run_row = write_table(wr, 1, [c[0] for c in run_cols],
                           [[r[c[1]] for c in run_cols] for r in runs], [c[2] for c in run_cols])
set_widths(wr, [c[3] for c in run_cols])
wr.freeze_panes = "B2"
wr.auto_filter.ref = f"A1:{get_column_letter(len(run_cols))}{last_run_row}"
R = f"$2:${last_run_row}"
col = {c[1]: get_column_letter(i) for i, c in enumerate(run_cols, 1)}


def rng(key):
    return f"Runs!${col[key]}$2:${col[key]}${last_run_row}"


# ------------------------------------------------------------------ Legs
wl = wb.create_sheet("Legs")
leg_cols = [("Run", "run_id", None, 16), ("Planner", "planner", None, 10), ("Scenario", "scenario", None, 10),
            ("Run type", "kind", None, 30), ("Leg", "leg", None, 11), ("Plan time (ms)", "plan_ms", "#,##0.0", 12),
            ("Expanded", "expanded", "#,##0", 10), ("Planned (m)", "planned_m", "0.000", 11),
            ("Driven (m)", "driven_m", "0.000", 11), ("Time (s)", "time_s", "0.0", 9),
            ("Mean track err (cm)", "mean_err_cm", "0.0", 13), ("Max track err (cm)", "max_err_cm", "0.0", 13),
            ("Final err (cm)", "final_err_cm", "0.0", 11)]
last_leg_row = write_table(wl, 1, [c[0] for c in leg_cols],
                           [[r[c[1]] for c in leg_cols] for r in legs], [c[2] for c in leg_cols])
set_widths(wl, [c[3] for c in leg_cols])
wl.freeze_panes = "B2"
wl.auto_filter.ref = f"A1:{get_column_letter(len(leg_cols))}{last_leg_row}"
lcol = {c[1]: get_column_letter(i) for i, c in enumerate(leg_cols, 1)}


def lrng(key):
    return f"Legs!${lcol[key]}$2:${lcol[key]}${last_leg_row}"


# ------------------------------------------------------------------ Summary (formulas)
wsum = wb.create_sheet("Summary", 1)
wsum["A1"] = "Summary - real robot, full runs from Start (averages over the Runs sheet)"
wsum["A1"].font = Font(name=FONT, bold=True, size=13)
wsum["A2"] = "All values are formulas over the Runs sheet; filter: Run type = 'full run from Start'."
wsum["A2"].font = Font(name=FONT, italic=True, color="595959")
heads = ["Scenario", "Planner", "Runs", "Drive time (s)", "Planned (m)", "Driven (m)", "Plan time (ms)",
         "Expanded", "Mean track err (cm)", "Max track err (cm)", "Mean final err (cm)", "Steer flips"]
for j, h in enumerate(heads, 1):
    wsum.cell(row=4, column=j, value=h)
style_header(wsum, 4, len(heads))
keys = ["time_s", "planned_m", "driven_m", "plan_ms", "expanded", "mean_err_cm", None, "final_err_cm", "steer_flips"]
fmts = ["0.0", "0.00", "0.00", "#,##0", "#,##0", "0.0", "0.0", "0.0", "0"]
crit = f'{rng("kind")},"full run from Start"'
r0 = 5
for si, scen in enumerate(SCENARIOS):
    for pi, pl in enumerate(["A*", "Dijkstra", "RRT*"]):
        row = r0 + si * 3 + pi
        wsum.cell(row=row, column=1, value=scen)
        wsum.cell(row=row, column=2, value=pl)
        cond = f'{rng("scenario")},$A{row},{rng("planner")},$B{row},{crit}'
        wsum.cell(row=row, column=3, value=f"=COUNTIFS({cond})")
        for k, (key, fmt) in enumerate(zip(keys, fmts)):
            c = wsum.cell(row=row, column=4 + k)
            if key is None:   # max of max errors
                c.value = f'=IFERROR(_xlfn.MAXIFS({rng("max_err_cm")},{cond}),"-")'
            else:
                c.value = f'=IFERROR(AVERAGEIFS({rng(key)},{cond}),"-")'
            c.number_format = fmt
        for cc in range(1, len(heads) + 1):
            wsum.cell(row=row, column=cc).border = BOX
            if si % 2 == 1:
                wsum.cell(row=row, column=cc).fill = PatternFill("solid", start_color="F2F2F2")
set_widths(wsum, [10, 10, 7, 13, 11, 11, 13, 11, 14, 14, 14, 11])

# overall comparison lines
NB = r0 + 3 * len(SCENARIOS) + 1      # first row under the table
wsum[f"A{NB + 0}"] = "Pallet detour (extra planned length, A*):"
wsum[f"A{NB + 0}"].font = Font(name=FONT, bold=True)
wsum[f"E{NB + 0}"] = "=IFERROR(E8-E5,\"-\")"
wsum[f"E{NB + 0}"].number_format = "0.00"
wsum[f"F{NB + 0}"] = "m"
wsum[f"A{NB + 1}"] = "Steering v1 wiggle - average steer flips per full run:"
wsum[f"A{NB + 1}"].font = Font(name=FONT, bold=True)
wsum[f"E{NB + 1}"] = f'=IFERROR(AVERAGEIFS({rng("steer_flips")},{crit}),"-")'
wsum[f"E{NB + 1}"].number_format = "0"
wsum[f"A{NB + 2}"] = ("Scenarios: static/pallet = original warehouse; medium/dense = 3-row warehouses (4 legs each); "
                      "deadend = U-trap, gap/gap30 = 34/30 cm gap (2 legs).")
wsum[f"A{NB + 2}"].font = Font(name=FONT, italic=True, color="595959")

# ------------------------------------------------------------------ Leg summary
wls = wb.create_sheet("Leg_summary", 2)
wls["A1"] = "Per-leg averages over ALL real runs (formulas over the Legs sheet)"
wls["A1"].font = Font(name=FONT, bold=True, size=13)
lh = ["Scenario", "Planner", "Leg", "Legs", "Planned (m)", "Time (s)", "Plan time (ms)",
      "Mean track err (cm)", "Max track err (cm)", "Final err (cm)"]
for j, h in enumerate(lh, 1):
    wls.cell(row=3, column=j, value=h)
style_header(wls, 3, len(lh))
row = 4
for scen in SCENARIOS:
    for pl in ["A*", "Dijkstra", "RRT*"]:
        order = layout(SCEN_MAP[scen])["order"]
        for leg in ([f"{a}->{b}" for a, b in zip(order[:-1], order[1:])] +
                    (["Pack->P1"] if scen in ("static", "pallet") else [])):
            wls.cell(row=row, column=1, value=scen)
            wls.cell(row=row, column=2, value=pl)
            wls.cell(row=row, column=3, value=leg)
            cond = (f'{lrng("scenario")},$A{row},{lrng("planner")},$B{row},{lrng("leg")},$C{row},'
                    f'{lrng("kind")},"<>dry run (old 3x2 m map, no robot)"')
            wls.cell(row=row, column=4, value=f"=COUNTIFS({cond})")
            for k, (key, fmt) in enumerate([("planned_m", "0.00"), ("time_s", "0.0"), ("plan_ms", "#,##0"),
                                            ("mean_err_cm", "0.0"), (None, "0.0"), ("final_err_cm", "0.0")]):
                c = wls.cell(row=row, column=5 + k)
                c.value = (f'=IFERROR(_xlfn.MAXIFS({lrng("max_err_cm")},{cond}),"-")' if key is None
                           else f'=IFERROR(AVERAGEIFS({lrng(key)},{cond}),"-")')
                c.number_format = fmt
            for cc in range(1, len(lh) + 1):
                wls.cell(row=row, column=cc).border = BOX
            row += 1
set_widths(wls, [10, 10, 11, 7, 11, 10, 13, 14, 14, 12])
wls.freeze_panes = "D4"

# ------------------------------------------------------------------ Simulation
wsim = wb.create_sheet("Simulation", 3)
wsim["A1"] = "Simulation - planner comparison on the same 2.23 x 1.69 m map (plan_compare.py)"
wsim["A1"].font = Font(name=FONT, bold=True, size=13)
wsim["A2"] = "Whole order run Start -> P1 -> P2 -> P3 -> Pack. RRT*: mean and std over 10 random seeds. Computed in Python (values, not formulas)."
wsim["A2"].font = Font(name=FONT, italic=True, color="595959")
if PLAN_SUMMARY and os.path.exists(PLAN_SUMMARY):
    srows = list(csv.DictReader(open(PLAN_SUMMARY)))
    sh = ["Scenario", "Planner", "Success", "Length raw (m)", "Length smoothed (m)", "Smoothed std (m)",
          "Plan time (ms)", "Plan time std (ms)", "Expanded", "Expanded std"]
    data = [[r["scenario"], r["planner"], r["success"], f(r["length_raw_m"]), f(r["length_smoothed_m"]),
             f(r["length_smoothed_std"]), f(r["time_ms"]), f(r["time_std"]), f(r["expanded"]), f(r["expanded_std"])]
            for r in srows]
    write_table(wsim, 4, sh, data, [None, None, None, "0.00", "0.00", "0.000", "#,##0", "#,##0", "#,##0", "#,##0"])
    set_widths(wsim, [10, 10, 9, 13, 16, 14, 13, 15, 11, 12])

# ------------------------------------------------------------------ Track samples
wt = wb.create_sheet("Track_samples")
write_table(wt, 1, ["Run", "Planner", "Scenario", "t (s)", "Leg", "x (m)", "y (m)", "theta (rad)",
                    "v cmd (m/s)", "w cmd (rad/s)", "Cross-track err (m)"], samples,
            [None, None, None, "0.000", None, "0.0000", "0.0000", "0.0000", "0.000", "0.000", "0.0000"])
set_widths(wt, [16, 10, 10, 9, 11, 9, 9, 11, 11, 12, 16])
wt.freeze_panes = "A2"

# ------------------------------------------------------------------ Charts
wc = wb.create_sheet("Charts", 4)
wc["A1"] = "Charts - real robot, full runs from Start (data from the Summary sheet)"
wc["A1"].font = Font(name=FONT, bold=True, size=13)
charts = [("Drive time (s)", "D", 4, 1), ("Mean tracking error (cm)", "I", 22, 1), ("Plan time for 4 legs (s)", "G", 40, 1000)]
for title, scol, top, div in charts:
    wc.cell(row=top, column=1, value=title).font = Font(name=FONT, bold=True)
    for k, pl in enumerate(["A*", "Dijkstra", "RRT*"]):
        r = top + 1 + k
        wc.cell(row=r, column=1, value=pl)
        d = "" if div == 1 else f"/{div}"
        for si in range(4):
            c = wc.cell(row=r, column=2 + si, value=f'=IFERROR(Summary!{scol}{5 + 3 * si + k}{d},0)')
            c.number_format = "0.0"
    hdr = top
    for si, nm in enumerate(["Static", "Pallet", "Custom", "Medium"]):
        wc.cell(row=hdr, column=2 + si, value=nm)
    ch = BarChart()
    ch.type = "col"
    ch.title = title
    ch.y_axis.title = title
    ch.add_data(Reference(wc, min_col=2, max_col=5, min_row=hdr, max_row=hdr + 3), titles_from_data=True)
    ch.set_categories(Reference(wc, min_col=1, min_row=hdr + 1, max_row=hdr + 3))
    ch.roundedCorners = False
    ch.legend.overlay = False
    ch.title.overlay = False
    ch.x_axis.delete = False
    ch.y_axis.delete = False
    ch.height, ch.width = 8, 15
    wc.add_chart(ch, f"G{top}")
set_widths(wc, [26, 10, 10, 10, 10])

# ------------------------------------------------------------------ Wheels & power (firmware v3 runs)
ww = wb.create_sheet("Wheels_power", 5)
ww["A1"] = "Wheel speed tracking and battery voltage per run (runs logged with firmware v3)"
ww["A1"].font = Font(name=FONT, bold=True, size=13)
ww["A2"] = ("Speed error = |target - measured| wheel speed while following a path, averaged. "
            "Battery = 6xAA through the A0 divider; 5V = Arduino supply rail (internal 1.1 V reference).")
ww["A2"].font = Font(name=FONT, italic=True, color="595959")
wcols = [("Run", "run_id", None, 16), ("Planner", "planner", None, 10), ("Scenario", "scenario", None, 10),
         ("Run type", "kind", None, 22), ("Left speed err (cm/s)", "err_l", "0.00", 13),
         ("Right speed err (cm/s)", "err_r", "0.00", 13), ("Left PWM avg", "pwm_l", "0", 11),
         ("Right PWM avg", "pwm_r", "0", 11), ("Battery start (V)", "bat_start", "0.00", 12),
         ("Battery min (V)", "bat_min", "0.00", 12), ("Battery end (V)", "bat_end", "0.00", 12),
         ("Arduino 5V min (V)", "v5_min", "0.00", 12), ("Samples", "samples", "#,##0", 9),
         ("Source file", "source", None, 30)]
last_w = write_table(ww, 4, [c[0] for c in wcols], [[r[c[1]] for c in wcols] for r in wheel_runs],
                     [c[2] for c in wcols])
set_widths(ww, [c[3] for c in wcols])
if wheel_runs:
    ww.cell(row=last_w + 2, column=1, value="Average battery drop during a run (V):").font = Font(name=FONT, bold=True)
    c = ww.cell(row=last_w + 2, column=9, value=f"=IFERROR(AVERAGE(I5:I{last_w})-AVERAGE(K5:K{last_w}),\"-\")")
    c.number_format = "0.00"
else:
    ww["A5"] = "No _wheels.csv files yet - they appear after runs with firmware v3 + the new nodes."

# ------------------------------------------------------------------ Step tests
wst = wb.create_sheet("Step_tests", 6)
wst["A1"] = "Wheel speed PID step tests (step_test.py)"
wst["A1"].font = Font(name=FONT, bold=True, size=13)
wst["A2"] = ("Speeds smoothed with a 0.25 s moving average. Dead time = until 10 % of the step, rise time 10-90 %, "
             "overshoot in % of the step, stall = time the wheel stops when slowing down, settling = last time "
             "outside +-20 % of the step (min 2 cm/s).")
wst["A2"].font = Font(name=FONT, italic=True, color="595959")
st_rows = []
for mf in sorted(glob.glob(os.path.join(RUNS, "*_steptest_*_metrics.csv"))):
    test = os.path.basename(mf)[:-len("_metrics.csv")]
    for r in csv.DictReader(open(mf)):
        g = lambda k: f(r.get(k))
        st_rows.append([test, r["step"], r["wheel"], g("dead_time_s"), g("rise_time_s"), g("overshoot_pct"),
                        g("stall_s"), g("settle_time_s"), g("steady_speed_ms"), g("steady_err_pct"),
                        g("steady_pwm"), g("battery_steady_v"), g("battery_min_v"), g("arduino5v_min_v")])
write_table(wst, 4, ["Test", "Step (m/s)", "Wheel", "Dead time (s)", "Rise time (s)", "Overshoot (%)",
                     "Stall (s)", "Settling (s)", "Steady speed (m/s)", "Steady err (%)", "Steady PWM",
                     "Battery steady (V)", "Battery min (V)", "Arduino 5V min (V)"], st_rows,
            [None, None, None, "0.00", "0.00", "0.0", "0.00", "0.00", "0.000", "0.0", "0", "0.00", "0.00", "0.00"])
set_widths(wst, [34, 12, 8, 11, 11, 12, 9, 11, 13, 12, 11, 13, 12, 13])
if not st_rows:
    wst["A5"] = "No step tests yet - run step_test.py."

# ------------------------------------------------------------------ Wheel samples
if wheel_samples:
    wws = wb.create_sheet("Wheel_samples")
    write_table(wws, 1, ["Run", "Planner", "Scenario", "t (s)", "Leg", "Target L (m/s)", "Target R (m/s)",
                         "Speed L (m/s)", "Speed R (m/s)", "PWM L", "PWM R", "Battery (V)", "Arduino 5V (V)"],
                wheel_samples, [None, None, None, "0.000", None, "0.000", "0.000", "0.000", "0.000",
                                "0", "0", "0.00", "0.00"])
    set_widths(wws, [16, 10, 10, 9, 11, 12, 12, 12, 12, 8, 8, 11, 12])
    wws.freeze_panes = "A2"

for sheet in wb.worksheets:
    if sheet.title not in ("Track_samples", "Wheel_samples"):
        font_all(sheet)
wb.save(OUT)
print("saved", OUT)

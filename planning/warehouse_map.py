"""warehouse_map.py - Team A floor map (2.23 x 1.69 m, real taped floor) as an occupancy grid.

Coordinates in metres, origin = Start corner (same as the printed floor map and the
camera tracker). Obstacles are inflated by ROBOT_RADIUS so the robot centre can be
treated as a point.
"""
import numpy as np

MAP_W, MAP_H = 2.23, 1.69
RES = 0.01                      # m per grid cell -> 223 x 169 cells
ROBOT_RADIUS = 0.12             # m, robot centre -> widest edge (wheels + marker roof). Measure yours!
SAFE_MARGIN = 0.06              # m, extra zone around obstacles the planners try to avoid
PENALTY = 4.0                   # how strongly paths are pushed away from boxes

# Shelves: (name, x, y, w, h) - bottom-left corner, 15 cm along x, 25 cm along y
SHELF_W, SHELF_D = 0.15, 0.25
SHELVES = []
for x in [0.42, 0.89, 1.36, 1.83]:          # 32 cm gaps between boxes
    for y in [0.40, 1.05]:                  # 40 cm middle aisle
        SHELVES.append((f"S{len(SHELVES) + 1}", x, y, SHELF_W, SHELF_D))

# Surprise pallet (pallet runs only): same 15 x 25 box, blocks the middle aisle
PALLET = ("pallet", 1.125, 0.725, SHELF_W, SHELF_D)

POINTS = {
    "Start": (0.18, 0.18),
    "P1": (0.29, 0.525),     # left of S1
    "P2": (1.20, 1.175),     # between S4 and S6
    "P3": (1.67, 0.525),     # between S5 and S7
    "Pack": (2.10, 1.55),    # top-right corner
}
ORDER = ["Start", "P1", "P2", "P3", "Pack"]

# ---------------------------------------------------------------- harder test maps
# Same taped floor and camera. Boxes are the same 15 x 25 cm boxes:
#   "V" = standing the long way along y (15 wide in x, 25 in y), "H" = turned (25 in x, 15 in y)
BOX_V = (0.15, 0.25)
BOX_H = (0.25, 0.15)


def _box(name, x, y, kind="V"):
    w, h = BOX_V if kind == "V" else BOX_H
    return (name, round(x, 3), round(y, 3), w, h)


# Dead end (U-trap): a U of boxes opens toward Start, P1 is hidden behind it.
# A* is pulled straight into the U by its distance guess and has to search its way out.
_MID = 0.845                      # middle of the floor in y
_U_X0 = 0.70                      # open end of the U (arms start here)
_U_BACK_X = _U_X0 + 3 * 0.25      # back wall x = 1.45
_U_HALF = 0.375                   # back wall = 3 boxes = 75 cm tall
DEADEND_BOXES = (
    [_box(f"B{k + 1}", _U_BACK_X, _MID - _U_HALF + 0.25 * k, "V") for k in range(3)] +    # back wall
    [_box(f"T{k + 1}", _U_X0 + 0.25 * k, _MID + _U_HALF, "H") for k in range(3)] +       # top arm
    [_box(f"U{k + 1}", _U_X0 + 0.25 * k, _MID - _U_HALF - 0.15, "H") for k in range(3)]  # bottom arm
)
DEADEND_POINTS = {"Start": (0.25, _MID), "P1": (1.95, _MID), "Pack": (0.25, 1.45)}


# Narrow gap: a wall of boxes across the floor with one narrow gap (straight line, short)
# and one wide opening at the top (safe, longer). gap_w = clear width between the boxes.
# In simulation the planners use a 34 cm gap but go around a 30 cm one (too close to the boxes).
def gap_layout(gap_w):
    wall_x, y0 = 1.04, 0.50                   # y0 = bottom edge of the gap
    boxes = [_box("W1", wall_x, 0.00), _box("W2", wall_x, 0.25),       # below the gap
             _box("W3", wall_x, y0 + gap_w)]                            # above the gap
    mid = round(y0 + gap_w / 2, 3)
    return dict(title=f"narrow gap ({100 * gap_w:.0f} cm)", boxes=boxes,
                points={"Start": (0.25, mid), "P1": (1.95, mid), "Pack": (0.25, 1.45)},
                order=["Start", "P1", "Pack"])


GAP_W = 0.34


# ---------------------------------------------------------------- "medium" and "dense" warehouses
# Small-floor versions of the sparse/medium/dense maps from our ROS 2 simulation:
# 3 rows x 2 long shelves (each = 2 boxes turned, 50 x 15 cm), 32 cm aisles, 34 cm cross aisle.
# medium = shelves + 1 blocked crossing (13 boxes); dense = shelves + 7 blockers that close
# most openings, so the robot has to zig-zag like in the dense simulation map (18 boxes).
_ROW_Y = [0.30, 0.77, 1.24]               # bottom edge of each shelf row (15 cm deep)
_SHELF_X = [0.445, 1.285]                 # left end of each long shelf (50 cm long)
_X_GAP = (0.945, 1.285)                   # 34 cm cross aisle between the two shelves
RACKS = []
for r, y in enumerate(_ROW_Y):
    for c, x in enumerate(_SHELF_X):
        for k in range(2):
            RACKS.append(_box(f"R{r + 1}{'LR'[c]}{k + 1}", x + 0.25 * k, y, "H"))

_XC = (_X_GAP[0] + _X_GAP[1]) / 2 - 0.075  # a standing box centred in the cross aisle
MEDIUM_BLOCK = [_box("M1", _XC, 0.955, "V")]                 # blocks the crossing between rows 2 and 3
DENSE_BLOCKS = [                                             # rows become walls with ONE opening each
    _box("L1", 0.195, _ROW_Y[0], "H"),                       # row 1: left end closed
    _box("X1", _X_GAP[0] + 0.045, _ROW_Y[0], "H"),           # row 1: cross aisle closed -> open only right
    _box("X2", _X_GAP[0] + 0.045, _ROW_Y[1], "H"),           # row 2: cross aisle closed
    _box("E2", 1.785, _ROW_Y[1], "H"),                       # row 2: right end closed -> open only left
    _box("L3", 0.195, _ROW_Y[2], "H"),                       # row 3: left end closed
    _box("X3", _X_GAP[0] + 0.045, _ROW_Y[2], "H"),           # row 3: cross aisle closed -> open only right
]
SHELF_POINTS = {
    "Start": (0.20, 0.15),
    "P1": (1.53, 0.61),      # aisle 1, right shelf
    "P2": (0.70, 1.08),      # aisle 2, left shelf
    "P3": (0.70, 1.54),      # top aisle, left shelf
    "Pack": (2.05, 1.55),    # top-right corner
}

# ---------------------------------------------------------------- Team A custom map
# 4-row warehouse: rows of small boxes (15 x 15 cm) with 37 cm aisles and 45 cm gaps between boxes,
# rows 1/3 and 2/4 shifted so the robot weaves between them. 3 big boxes (X1-X3) block one spot in
# each aisle, so the route has to cross between the rows. Order Start -> P1 -> P2 -> Goal.
SMALL_W, SMALL_D = 0.15, 0.15                     # small box size (x, y) in m
_ROWS = [(0.00, [0.45, 1.05, 1.65]), (0.52, [0.15, 0.75, 1.35, 1.95]),
         (1.04, [0.45, 1.05, 1.65]), (1.54, [0.15, 0.75, 1.35, 1.95])]
CUSTOM_BOXES = [(f"R{r + 1}{'abcd'[k]}", x, y, SMALL_W, SMALL_D)
                for r, (y, xs) in enumerate(_ROWS) for k, x in enumerate(xs)]


def _aisle(i):
    return round((_ROWS[i][0] + SMALL_D + _ROWS[i + 1][0]) / 2, 3)


CUSTOM_BOXES += [("X1", 1.25, round(_aisle(0) - 0.125, 3), 0.15, 0.25),   # big boxes standing
                 ("X2", 0.55, round(_aisle(1) - 0.125, 3), 0.15, 0.25),   # across the aisles
                 ("X3", 1.55, round(_aisle(2) - 0.125, 3), 0.15, 0.25)]
CUSTOM_POINTS = {"Start": (0.20, _aisle(0)), "P1": (2.05, _aisle(1)),
                 "P2": (0.25, _aisle(2)),
                 "P3": (1.425, 1.115),          # between R3b and R3c: forces the way back through that gap
                 "Goal": (2.05, _aisle(2))}

LAYOUTS = {
    "warehouse": dict(title="warehouse", boxes=SHELVES, points=POINTS, order=ORDER),
    "deadend": dict(title="dead end (U-trap)", boxes=DEADEND_BOXES, points=DEADEND_POINTS,
                    order=["Start", "P1", "Pack"]),
    "gap": gap_layout(GAP_W),
    "gap30": gap_layout(0.30),        # same map, top box W3 moved 4 cm down
    "medium": dict(title="medium warehouse", boxes=RACKS + MEDIUM_BLOCK, points=SHELF_POINTS,
                   order=["Start", "P1", "P2", "P3", "Pack"]),
    "custom": dict(title="Team A 4-row warehouse", boxes=CUSTOM_BOXES, points=CUSTOM_POINTS,
                   order=["Start", "P1", "P2", "P3", "Goal"]),
    "dense": dict(title="dense warehouse", boxes=RACKS + DENSE_BLOCKS, points=SHELF_POINTS,
                  order=["Start", "P1", "P2", "P3", "Pack"]),
}


def layout(name="warehouse"):
    if name not in LAYOUTS:
        raise ValueError(f"unknown map '{name}', use one of {list(LAYOUTS)}")
    return LAYOUTS[name]


class GridMap:
    def __init__(self, pallet=False, robot_radius=ROBOT_RADIUS, res=RES, map_name="warehouse"):
        self.res = res
        self.nx = int(round(MAP_W / res))
        self.ny = int(round(MAP_H / res))
        L = layout(map_name)
        self.map_name = map_name
        self.points, self.order = L["points"], L["order"]
        self.obstacles = list(L["boxes"]) + ([PALLET] if pallet else [])
        self.robot_radius = robot_radius

        # cell centres
        xs = (np.arange(self.nx) + 0.5) * res
        ys = (np.arange(self.ny) + 0.5) * res
        X, Y = np.meshgrid(xs, ys, indexing="ij")          # shape (nx, ny)

        # distance from each cell centre to the nearest box or map edge
        dist = np.minimum(np.minimum(X, MAP_W - X), np.minimum(Y, MAP_H - Y))
        for _, ox, oy, w, h in self.obstacles:
            dx = np.maximum(np.maximum(ox - X, 0), X - (ox + w))
            dy = np.maximum(np.maximum(oy - Y, 0), Y - (oy + h))
            dist = np.minimum(dist, np.hypot(dx, dy))
        self.dist = dist
        self.occ = dist <= robot_radius
        # cost multiplier: 1 in open space, up to 1 + PENALTY right at the safety edge
        clear = dist - robot_radius
        self.cost = 1.0 + PENALTY * np.clip(1.0 - clear / SAFE_MARGIN, 0.0, 1.0)
        self.cost[self.occ] = np.inf

    # --- conversions ---
    def to_cell(self, x, y):
        return (min(max(int(x / self.res), 0), self.nx - 1),
                min(max(int(y / self.res), 0), self.ny - 1))

    def to_xy(self, i, j):
        return ((i + 0.5) * self.res, (j + 0.5) * self.res)

    # --- collision checks ---
    def free_cell(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.occ[i, j]

    def free_xy(self, x, y):
        if not (0 <= x < MAP_W and 0 <= y < MAP_H):
            return False
        return not self.occ[self.to_cell(x, y)]

    def nearest_free(self, x, y):
        """Closest free point (for a start/goal that sits inside the safety margin)."""
        if self.free_xy(x, y):
            return (x, y)
        free = np.argwhere(~self.occ)
        ci, cj = self.to_cell(x, y)
        k = np.argmin((free[:, 0] - ci) ** 2 + (free[:, 1] - cj) ** 2)
        return self.to_xy(*free[k])

    def cost_xy(self, x, y):
        return self.cost[self.to_cell(x, y)]

    def edge_cost(self, a, b):
        """Length of a straight segment, weighted by how close it runs to obstacles."""
        L = float(np.hypot(b[0] - a[0], b[1] - a[1]))
        n = max(2, int(L / 0.03) + 1)
        c = [self.cost_xy(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
             for t in np.linspace(0, 1, n)]
        return L * float(np.mean(c))

    def free_segment(self, a, b, step=None):
        step = step or self.res / 2
        n = max(1, int(np.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for t in np.linspace(0, 1, n + 1):
            if not self.free_xy(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])):
                return False
        return True

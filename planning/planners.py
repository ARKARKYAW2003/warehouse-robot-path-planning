"""planners.py - Dijkstra, A* and RRT* on the warehouse GridMap.

Every planner returns a dict:
  path      list of (x, y) in metres, start -> goal (None if no path)
  length    path length (m)
  time_ms   planning time
  expanded  grid cells expanded (Dijkstra/A*) or tree nodes (RRT*)
  explored  for plotting: expanded cells, or tree edges for RRT*
"""
import heapq
import math
import time

import numpy as np

SQ2 = math.sqrt(2)
MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


def path_length(path):
    if not path:
        return float("nan")
    return sum(math.dist(path[k], path[k + 1]) for k in range(len(path) - 1))


def smooth(path, gmap):
    """Shortcut smoothing: skip waypoints when the straight line is collision-free AND
    no closer to the boxes than the original path (so paths stay in the middle of aisles)."""
    if not path or len(path) < 3:
        return path
    seg = [gmap.edge_cost(path[k], path[k + 1]) for k in range(len(path) - 1)]
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if gmap.free_segment(path[i], path[j]) and \
               gmap.edge_cost(path[i], path[j]) <= sum(seg[i:j]) + 1e-9:
                break
            j -= 1
        out.append(path[j])
        i = j
    return out


# ---------------------------------------------------------------- grid search
def _grid_search(gmap, start, goal, use_heuristic):
    t0 = time.perf_counter()
    start, goal = gmap.nearest_free(*start), gmap.nearest_free(*goal)
    s, g = gmap.to_cell(*start), gmap.to_cell(*goal)
    if not gmap.free_cell(*s) or not gmap.free_cell(*g):
        return dict(path=None, length=float("nan"), time_ms=0.0, expanded=0, explored=[])

    def h(c):                                  # octile distance (cells)
        if not use_heuristic:
            return 0.0
        dx, dy = abs(c[0] - g[0]), abs(c[1] - g[1])
        return (dx + dy) + (SQ2 - 2) * min(dx, dy)

    cost = {s: 0.0}
    parent = {s: None}
    closed = set()
    heap = [(h(s), 0.0, s)]
    order = []
    while heap:
        _, gc, c = heapq.heappop(heap)
        if c in closed:
            continue
        closed.add(c)
        order.append(c)
        if c == g:
            break
        for di, dj, step in MOVES:
            n = (c[0] + di, c[1] + dj)
            if not gmap.free_cell(*n):
                continue
            if di and dj and not (gmap.free_cell(c[0] + di, c[1]) and gmap.free_cell(c[0], c[1] + dj)):
                continue                       # no corner cutting
            ng = gc + step * 0.5 * (gmap.cost[c] + gmap.cost[n])
            if ng < cost.get(n, float("inf")):
                cost[n] = ng
                parent[n] = c
                heapq.heappush(heap, (ng + h(n), ng, n))

    t_ms = (time.perf_counter() - t0) * 1000
    if g not in parent:
        return dict(path=None, length=float("nan"), time_ms=t_ms, expanded=len(order), explored=order)
    cells, c = [], g
    while c is not None:
        cells.append(c)
        c = parent[c]
    path = [start] + [gmap.to_xy(*c) for c in reversed(cells[1:-1])] + [goal]
    return dict(path=path, length=path_length(path), time_ms=t_ms,
                expanded=len(order), explored=order)


def dijkstra(gmap, start, goal):
    return _grid_search(gmap, start, goal, use_heuristic=False)


def astar(gmap, start, goal):
    return _grid_search(gmap, start, goal, use_heuristic=True)


# ---------------------------------------------------------------- RRT*
def rrt_star(gmap, start, goal, max_iter=2500, step=0.12, goal_bias=0.10,
             radius=0.30, goal_tol=0.06, seed=None):
    rng = np.random.default_rng(seed)
    t0 = time.perf_counter()
    start, goal = gmap.nearest_free(*start), gmap.nearest_free(*goal)
    W, H = gmap.nx * gmap.res, gmap.ny * gmap.res

    nodes = np.zeros((max_iter + 2, 2))
    parent = np.full(max_iter + 2, -1, int)
    cost = np.zeros(max_iter + 2)
    nodes[0] = start
    n = 1
    best_goal, best_cost = -1, float("inf")

    for _ in range(max_iter):
        q = np.array(goal) if rng.random() < goal_bias else rng.random(2) * [W, H]
        d = np.hypot(*(nodes[:n] - q).T)
        near_i = int(np.argmin(d))
        p = nodes[near_i]
        dist = d[near_i]
        new = q if dist <= step else p + (q - p) * step / dist
        if not gmap.free_xy(*new) or not gmap.free_segment(p, new):
            continue

        # choose the best parent among neighbours
        dn = np.hypot(*(nodes[:n] - new).T)
        nbrs = np.nonzero(dn <= radius)[0]
        best_p, best_c = near_i, cost[near_i] + gmap.edge_cost(p, new)
        for k in nbrs:
            c = cost[k] + gmap.edge_cost(nodes[k], new)
            if c < best_c and gmap.free_segment(nodes[k], new):
                best_p, best_c = k, c
        nodes[n], parent[n], cost[n] = new, best_p, best_c

        # rewire neighbours through the new node
        for k in nbrs:
            c = best_c + gmap.edge_cost(new, nodes[k])
            if c < cost[k] and gmap.free_segment(new, nodes[k]):
                old = cost[k]
                parent[k], cost[k] = n, c
                # push the improvement down the subtree
                diff = old - c
                stack = [k]
                while stack:
                    a = stack.pop()
                    kids = np.nonzero(parent[:n + 1] == a)[0]
                    for kid in kids:
                        cost[kid] -= diff
                        stack.append(kid)

        if math.dist(new, goal) <= goal_tol and best_c + gmap.edge_cost(new, goal) < best_cost:
            best_goal, best_cost = n, best_c + gmap.edge_cost(new, goal)
        n += 1

    t_ms = (time.perf_counter() - t0) * 1000
    edges = [(tuple(nodes[parent[k]]), tuple(nodes[k])) for k in range(1, n)]
    if best_goal < 0:
        return dict(path=None, length=float("nan"), time_ms=t_ms, expanded=n, explored=edges)
    path, k = [tuple(goal)], best_goal
    while k >= 0:
        path.append(tuple(nodes[k]))
        k = parent[k]
    path.reverse()
    path[0] = tuple(start)
    return dict(path=path, length=path_length(path), time_ms=t_ms, expanded=n, explored=edges)


PLANNERS = {"Dijkstra": dijkstra, "A*": astar, "RRT*": rrt_star}

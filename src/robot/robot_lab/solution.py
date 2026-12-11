"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    c = (x*x + y*y - l1*l1 - l2*l2) / (2*l1*l2)
    if c < -1 - 1e-10 or c > 1 + 1e-10:
        return None
    q2 = (-1 if elbow_up else 1) * math.acos(float(np.clip(c, -1, 1)))
    q1 = math.atan2(y, x) - math.atan2(l2*math.sin(q2), l1 + l2*math.cos(q2))
    return np.asarray(wrap([q1, q2]), float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    src = np.asarray(occ, bool)
    out = src.copy()
    if radius <= 0:
        return out
    n = int(math.floor(radius / res + 1e-10))
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if (di*res)**2 + (dj*res)**2 > radius**2 + 1e-12:
                continue
            ia = slice(max(0, di), min(src.shape[0], src.shape[0] + di))
            ja = slice(max(0, dj), min(src.shape[1], src.shape[1] + dj))
            ib = slice(max(0, -di), min(src.shape[0], src.shape[0] - di))
            jb = slice(max(0, -dj), min(src.shape[1], src.shape[1] - dj))
            out[ia, ja] |= src[ib, jb]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    for r, a in zip(ranges, angles):
        if not (0 <= r < max_range):
            continue
        theta = pose[2] + a
        x = pose[0] + r*math.cos(theta)
        y = pose[1] + r*math.sin(theta)
        cell = (math.floor((x-spec.x0)/spec.res + 1e-10),
                math.floor((y-spec.y0)/spec.res + 1e-10))
        if spec.inside(cell):
            hits[cell] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = occ.shape
    if any(not (0 <= c[0] < nx and 0 <= c[1] < ny) or occ[c] for c in (start, goal)):
        return None, 0
    def h(c):
        dx, dy = abs(c[0]-goal[0]), abs(c[1]-goal[1])
        return max(dx, dy) + (math.sqrt(2)-1)*min(dx, dy)
    queue = [(h(start), 0.0, start)]
    best, parent, closed = {start: 0.0}, {}, set()
    expanded = 0
    while queue:
        _, g, u = heapq.heappop(queue)
        if u in closed or g > best[u] + 1e-12:
            continue
        closed.add(u)
        expanded += 1
        if u == goal:
            path = [u]
            while u != start:
                u = parent[u]
                path.append(u)
            return path[::-1], expanded
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == dj == 0:
                    continue
                v = (u[0]+di, u[1]+dj)
                if not (0 <= v[0] < nx and 0 <= v[1] < ny) or occ[v] or v in closed:
                    continue
                if di and dj and (occ[u[0]+di, u[1]] or occ[u[0], u[1]+dj]):
                    continue
                ng = g + math.hypot(di, dj)
                if ng < best.get(v, math.inf) - 1e-12:
                    best[v], parent[v] = ng, u
                    heapq.heappush(queue, (ng+h(v), ng, v))
    return None, expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    nodes = [start]
    parents, costs = [-1], [0.0]
    first = None
    for it in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform(bounds[:2], bounds[2:])
        d = np.linalg.norm(np.asarray(nodes)-sample, axis=1)
        nearest = int(np.argmin(d))
        if d[nearest] < 1e-12:
            continue
        new = nodes[nearest] + (sample-nodes[nearest])*min(1.0, step/d[nearest])
        if not is_free(nodes[nearest], new):
            continue
        near = np.flatnonzero(np.linalg.norm(np.asarray(nodes)-new, axis=1) <= radius)
        parent, cost = nearest, costs[nearest] + float(np.linalg.norm(new-nodes[nearest]))
        for k in near:
            c = costs[k] + float(np.linalg.norm(new-nodes[k]))
            if c < cost and is_free(nodes[k], new):
                parent, cost = int(k), c
        ni = len(nodes)
        nodes.append(new)
        parents.append(parent)
        costs.append(cost)
        for k in near:
            c = cost + float(np.linalg.norm(new-nodes[k]))
            if c + 1e-12 < costs[k] and is_free(new, nodes[k]):
                parents[k] = ni
                delta = c - costs[k]
                costs[k] = c
                # Rewiring changes the cost of every descendant.
                stack = [int(k)]
                while stack:
                    p = stack.pop()
                    for child in range(1, len(nodes)):
                        if parents[child] == p:
                            costs[child] += delta
                            stack.append(child)
        if first is None and np.linalg.norm(new-goal) <= goal_tol and is_free(new, goal):
            first = it
    candidates = [(costs[k] + float(np.linalg.norm(p-goal)), k) for k, p in enumerate(nodes)
                  if np.linalg.norm(p-goal) <= goal_tol and is_free(p, goal)]
    if not candidates:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": first}
    _, k = min(candidates)
    path = [goal]
    while k >= 0:
        path.append(nodes[k])
        k = parents[k]
    path = np.asarray(path[::-1])
    return path, {"n_nodes": len(nodes), "cost": float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                  "first_iter": first}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, float).copy()
    for _ in range(n_iter):
        if len(p) <= 2:
            break
        i, j = sorted(rng.choice(len(p), 2, replace=False))
        if j > i+1 and is_free(p[i], p[j]):
            p = np.concatenate((p[:i+1], p[j:]))
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ac = b-a, c-b, c-a
    cross = ab[:, 0]*bc[:, 1] - ab[:, 1]*bc[:, 0]
    den = np.linalg.norm(ab, axis=1)*np.linalg.norm(bc, axis=1)*np.linalg.norm(ac, axis=1)
    return np.divide(2*cross, den, out=np.zeros_like(cross), where=den > 1e-12)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    p = np.asarray(path, float)
    xy = np.asarray(pose[:2], float)
    idx = int(np.clip(idx, 0, len(p)-1))
    end, walked = idx, 0.0
    while end+1 < len(p) and walked < 2*lookahead:
        walked += float(np.linalg.norm(p[end+1]-p[end]))
        end += 1
    idx = idx + int(np.argmin(np.linalg.norm(p[idx:end+1]-xy, axis=1)))
    target = p[-1]
    for q in p[idx:]:
        if np.linalg.norm(q-xy) >= lookahead:
            target = q
            break
    delta = target-xy
    L = float(np.linalg.norm(delta))
    alpha = float(wrap(math.atan2(delta[1], delta[0])-pose[2]))
    if abs(alpha) > math.pi/2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    w = 2*v_ref*math.sin(alpha)/max(L, 1e-12)
    if abs(w) > w_max:
        v_ref *= w_max/abs(w)
        w = math.copysign(w_max, w)
    return float(v_ref), float(w), idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(path, 0.05)
    pose = world.start if start_pose is None else start_pose
    state = np.array([*pose[:3], 0.0, 0.0], float)
    traj = [state]
    idx, status = 0, "timeout"
    for _ in range(int(math.ceil(max_time/DT))):
        d = float(np.linalg.norm(state[:2]-p[-1]))
        if d <= goal_tol:
            status = "goal"
            break
        speed = v_ref if d >= lookahead else min(v_ref, max(0.1, v_ref*d/lookahead))
        v, w, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state)
        if world.collides(state[:2]):
            status = "collision"
            break
    return {"status": status, "time": (len(traj)-1)*DT, "traj": np.asarray(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS

"""
Grid-based costmap + A* path planning for the mapped room/obstacle polygons
produced by map_builder.py - RViz/costmap_2d-style: every free cell gets a
continuous "closeness to a wall or obstacle" cost, not just a binary
blocked/free flag, so the map can be rendered with a red danger zone that
gets more intense right next to walls/obstacles (what map_navigator.py draws)
and so the A* planner can be biased away from hugging that zone rather than
just avoiding a hard line.

Two-tier safety model (same idea as ROS's costmap_2d inscribed/inflation
radii): within ROBOT_RADIUS_M of any wall/obstacle edge the robot physically
cannot fit there, so those cells are LETHAL (cost 1.0, hard-blocked for A*).
Beyond that, out to INFLATION_RADIUS_M, cost fades from ~1.0 down to 0.0 -
still drivable, but the planner is biased to avoid it and the map shows it
as red fading to white. ROBOT_RADIUS_M defaults from the robot's actual
wheel-center geometry (mecanum_kinematics.py: LX=0.095m, LY=0.07875m ->
hypot=0.1234m, rounded up).

Standalone, no serial/hardware dependency - importable by map_navigator.py
and runnable on its own with synthetic test polygons (see __main__ below).

Usage (self-test):
    python path_planning.py
"""
import os
import math
import heapq

ROBOT_RADIUS_M = 0.13
INFLATION_RADIUS_M = 0.30
DEFAULT_CELL_SIZE_M = 0.025
# Strongly discourages routing through the graded danger zone at all, so the
# planner prefers a route that stays in open (cost=0) space even if that's
# modestly longer - a single long leg through open space is both faster
# (fewer stops) AND safer (more margin to absorb ordinary drift) than a
# shorter leg that skirts close to an obstacle. See DEFAULT_MAX_LEG_LENGTH_M.
DEFAULT_PENALTY_WEIGHT = 20.0
# Off (None) by default: do NOT chop legs into many stop-and-recheck
# waypoints, even near obstacles - each stop costs ~10s of fixed settle time,
# and a swarm-style system needs to move fast. Rely on DEFAULT_PENALTY_WEIGHT
# above to keep the PLANNED route itself far enough from danger that a single
# uncorrected leg is safe. Pass an explicit meters value to plan_path's
# max_leg_length_m to opt back into mid-leg checkpoints for a specific run
# (e.g. a genuinely tight passage with no clear alternative route).
DEFAULT_MAX_LEG_LENGTH_M = None


def point_in_polygon(x, y, polygon):
    """Ray-casting point-in-polygon test. polygon: list of (x,y), not closed (no repeated first point)."""
    n = len(polygon)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if (yi > y) != (yj > y):
            x_intersect = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < x_intersect:
                inside = not inside
        j = i
    return inside


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(px - cx, py - cy)


def point_polygon_edge_distance(x, y, polygon):
    n = len(polygon)
    best = float("inf")
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        d = point_segment_distance(x, y, ax, ay, bx, by)
        if d < best:
            best = d
    return best


class CostMap:
    def __init__(self, grid, origin_x, origin_y, cell_size, nx, ny):
        self.grid = grid  # grid[j][i], j=row along y (0=min_y), i=col along x (0=min_x)
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.cell_size = cell_size
        self.nx = nx
        self.ny = ny

    def world_to_cell(self, x, y):
        i = int((x - self.origin_x) / self.cell_size)
        j = int((y - self.origin_y) / self.cell_size)
        if 0 <= i < self.nx and 0 <= j < self.ny:
            return i, j
        return None

    def cell_to_world(self, i, j):
        return (self.origin_x + (i + 0.5) * self.cell_size,
                self.origin_y + (j + 0.5) * self.cell_size)

    def cost_at(self, i, j):
        return self.grid[j][i]

    def is_lethal(self, i, j):
        return self.grid[j][i] >= 1.0

    def extent(self):
        """(left, right, bottom, top) for matplotlib imshow(..., origin='lower')."""
        return (self.origin_x, self.origin_x + self.nx * self.cell_size,
                self.origin_y, self.origin_y + self.ny * self.cell_size)


def build_costmap(boundary, obstacles, cell_size_m=DEFAULT_CELL_SIZE_M,
                   robot_radius_m=ROBOT_RADIUS_M, inflation_radius_m=INFLATION_RADIUS_M,
                   padding_m=None):
    if padding_m is None:
        padding_m = inflation_radius_m
    xs = [p[0] for p in boundary]
    ys = [p[1] for p in boundary]
    min_x, max_x = min(xs) - padding_m, max(xs) + padding_m
    min_y, max_y = min(ys) - padding_m, max(ys) + padding_m
    nx = max(1, int(math.ceil((max_x - min_x) / cell_size_m)))
    ny = max(1, int(math.ceil((max_y - min_y) / cell_size_m)))
    grid = [[0.0] * nx for _ in range(ny)]

    for j in range(ny):
        cy = min_y + (j + 0.5) * cell_size_m
        for i in range(nx):
            cx = min_x + (i + 0.5) * cell_size_m
            if not point_in_polygon(cx, cy, boundary):
                grid[j][i] = 1.0
                continue
            if any(point_in_polygon(cx, cy, obs) for obs in obstacles):
                grid[j][i] = 1.0
                continue
            d = point_polygon_edge_distance(cx, cy, boundary)
            for obs in obstacles:
                d = min(d, point_polygon_edge_distance(cx, cy, obs))
            if d < robot_radius_m:
                grid[j][i] = 1.0
            elif d < inflation_radius_m:
                grid[j][i] = (inflation_radius_m - d) / (inflation_radius_m - robot_radius_m)
            else:
                grid[j][i] = 0.0
    return CostMap(grid, min_x, min_y, cell_size_m, nx, ny)


def _bfs_nearest_free(costmap, start):
    """8-connected BFS from `start` cell out to the nearest non-lethal cell.
    Returns (nearest_free_cell, predecessor_dict). nearest_free_cell is
    `start` itself (trivially) if it's already non-lethal; None if nothing
    reachable was found (shouldn't normally happen on a real map)."""
    if not costmap.is_lethal(*start):
        return start, {start: None}
    from collections import deque
    visited = {start: None}
    queue = deque([start])
    while queue:
        cur = queue.popleft()
        if not costmap.is_lethal(*cur):
            return cur, visited
        ci, cj = cur
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < costmap.nx and 0 <= nj < costmap.ny):
                    continue
                neighbor = (ni, nj)
                if neighbor in visited:
                    continue
                visited[neighbor] = cur
                queue.append(neighbor)
    return None, visited


def _escape_region(costmap, start):
    """The shortest chain of lethal cells from `start` out to the nearest
    non-lethal cell. If the robot is currently sitting in a tight corner/
    near-wall pocket (e.g. zeroed right where it began tracing the boundary -
    routinely ON the traced wall line), this short, direct chain is treated
    as a one-time escape corridor: the robot can leave through it, but no
    OTHER lethal cell elsewhere gets this exemption.

    Deliberately NOT a full flood-fill of the connected lethal blob: the
    inflation zone around a traced boundary is typically one continuous ring
    all the way around the room, so flood-filling it would exempt the ENTIRE
    perimeter as a "shortcut", not just the robot's own corner - unsafe."""
    if not costmap.is_lethal(*start):
        return set()
    nearest_free, visited = _bfs_nearest_free(costmap, start)
    if nearest_free is None:
        return {start}  # fully enclosed in lethal cells (shouldn't normally happen) - fallback
    region = set()
    node = visited[nearest_free]  # exclude nearest_free itself - it's already non-lethal
    while node is not None:
        region.add(node)
        node = visited[node]
    return region


def nearest_free_point(costmap, point_xy):
    """Returns the (x,y) of the nearest non-lethal cell to point_xy
    (point_xy itself, unchanged, if its own cell is already non-lethal), or
    None if point_xy is outside the mapped area. Use this to define a "home"
    target: the map's true origin (0,0) is often itself too close to a wall/
    corner to be a valid goal (it's usually where the boundary trace began),
    so snap it once to the nearest reachable point instead of rejecting
    every attempt to go home."""
    cell = costmap.world_to_cell(*point_xy)
    if cell is None:
        return None
    nearest_free, _ = _bfs_nearest_free(costmap, cell)
    if nearest_free is None:
        return None
    if nearest_free == cell:
        return point_xy
    return costmap.cell_to_world(*nearest_free)


def _astar(costmap, start, goal, penalty_weight, escape_region):
    # The GOAL is always checked normally. Cells in escape_region (the lethal
    # pocket the robot currently occupies, if any - see _escape_region) are
    # exempted from blocking so the robot can leave wherever it actually is;
    # every other lethal cell in the map still blocks normally.
    if costmap.is_lethal(*goal):
        return None

    def h(node):
        return math.hypot(node[0] - goal[0], node[1] - goal[1]) * costmap.cell_size

    open_heap = [(h(start), start)]
    g_score = {start: 0.0}
    came_from = {}
    visited = set()

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path
        visited.add(current)
        ci, cj = current
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < costmap.nx and 0 <= nj < costmap.ny):
                    continue
                if costmap.is_lethal(ni, nj) and (ni, nj) not in escape_region:
                    continue
                neighbor = (ni, nj)
                step = costmap.cell_size * (math.sqrt(2) if di and dj else 1.0)
                step += costmap.cost_at(ni, nj) * penalty_weight * costmap.cell_size
                tentative = g_score[current] + step
                if tentative < g_score.get(neighbor, float("inf")):
                    g_score[neighbor] = tentative
                    came_from[neighbor] = current
                    heapq.heappush(open_heap, (tentative + h(neighbor), neighbor))
    return None


def _line_of_sight(costmap, a, b, escape_region):
    ax, ay = a
    bx, by = b
    dist = math.hypot(bx - ax, by - ay)
    if dist == 0.0:
        return True
    steps = max(1, int(dist / (costmap.cell_size * 0.5)))
    for s in range(steps + 1):
        t = s / steps
        x, y = ax + t * (bx - ax), ay + t * (by - ay)
        cell = costmap.world_to_cell(x, y)
        if cell is None:
            return False
        if costmap.is_lethal(*cell) and cell not in escape_region:
            return False
    return True


def _simplify_path(costmap, world_path, escape_region):
    """Greedy string-pulling: keep only the waypoints needed to avoid lethal cells."""
    if len(world_path) <= 2:
        return world_path
    simplified = [world_path[0]]
    i = 0
    n = len(world_path)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not _line_of_sight(costmap, world_path[i], world_path[j], escape_region):
            j -= 1
        simplified.append(world_path[j])
        i = j
    return simplified


def _segment_max_cost(costmap, a, b):
    """Highest costmap value touched anywhere along the straight segment a->b
    (0.0 = fully open space, >0 = inside the wall/obstacle inflation zone)."""
    ax, ay = a
    bx, by = b
    dist = math.hypot(bx - ax, by - ay)
    cell = costmap.world_to_cell(ax, ay)
    max_cost = costmap.cost_at(*cell) if cell is not None else 0.0
    if dist == 0.0:
        return max_cost
    steps = max(1, int(dist / (costmap.cell_size * 0.5)))
    for s in range(steps + 1):
        t = s / steps
        x, y = ax + t * (bx - ax), ay + t * (by - ay)
        cell = costmap.world_to_cell(x, y)
        if cell is not None:
            max_cost = max(max_cost, costmap.cost_at(*cell))
    return max_cost


def _densify_path(path, max_leg_length_m, costmap):
    """Re-expands a leg into evenly-spaced sub-waypoints along the SAME
    straight line, but ONLY for legs that pass within the wall/obstacle
    inflation zone (max cost along the leg > 0) AND are longer than
    max_leg_length_m. Legs that stay entirely in open space are left as one
    single fast leg, no matter how long - there's nothing nearby for drift to
    hit, so there's no reason to pay the ~10s settle-time cost of extra stops.
    Safe to subdivide without re-checking lethality: _simplify_path already
    proved that exact straight segment is collision-free end to end.

    Why this matters: each leg is executed as a single uncorrected turn+drive
    (goto_waypoint_single_shot) - it only re-samples the robot's real position
    at the START of the leg, not during it. A long leg gives turn/drift error
    nothing to be caught by until the robot has already arrived (or hit
    something) - exactly where this bites is a long straight line that grazes
    close to an obstacle's inflation zone. Capping leg length THERE means the
    robot re-aims from its real position every max_leg_length_m instead of
    once over the whole risky stretch, without slowing down the open-space
    majority of a typical trip."""
    if max_leg_length_m is None or len(path) < 2:
        return path
    densified = [path[0]]
    for i in range(1, len(path)):
        a = densified[-1]
        b = path[i]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        near_danger = _segment_max_cost(costmap, a, b) > 0.0
        if near_danger and seg_len > max_leg_length_m:
            n_subdivisions = math.ceil(seg_len / max_leg_length_m)
            for k in range(1, n_subdivisions):
                t = k / n_subdivisions
                densified.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        densified.append(b)
    return densified


def plan_path(current_xy, target_xy, costmap, penalty_weight=DEFAULT_PENALTY_WEIGHT,
               max_leg_length_m=DEFAULT_MAX_LEG_LENGTH_M, verbose=True):
    """Returns a list of (x,y) waypoints from current_xy to target_xy that
    avoids lethal (robot-cannot-fit) cells, biased away from the costly inflation zone
    near walls/obstacles, with no single leg longer than max_leg_length_m (pass None
    to disable - returns the minimal corner-only path instead). Returns None
    (printing a reason if verbose) if the target is outside the mapped area,
    inside a lethal zone, or unreachable."""
    start_cell = costmap.world_to_cell(*current_xy)
    goal_cell = costmap.world_to_cell(*target_xy)
    if start_cell is None:
        if verbose:
            print(f"plan_path: current position {current_xy} is outside the mapped area")
        return None
    if goal_cell is None:
        if verbose:
            print(f"plan_path: target {target_xy} is outside the mapped area")
        return None
    if costmap.is_lethal(*goal_cell):
        if verbose:
            print(f"plan_path: target {target_xy} is inside a wall/obstacle (or too close to one) - rejected")
        return None
    escape_region = _escape_region(costmap, start_cell)
    if escape_region and verbose:
        print(f"plan_path: current position {current_xy} reads as a lethal cell (likely just close to a "
              f"wall/obstacle, or a corner where two walls meet) - proceeding anyway, since the robot is "
              f"already safely there ({len(escape_region)}-cell pocket treated as a one-time escape corridor)")

    cell_path = _astar(costmap, start_cell, goal_cell, penalty_weight, escape_region)
    if cell_path is None:
        if verbose:
            print(f"plan_path: no path found from {current_xy} to {target_xy} - target may be unreachable")
        return None

    world_path = [costmap.cell_to_world(i, j) for (i, j) in cell_path]
    world_path[0] = current_xy
    world_path[-1] = target_xy
    simplified = _simplify_path(costmap, world_path, escape_region)
    return _densify_path(simplified, max_leg_length_m, costmap)


if __name__ == "__main__":
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    HERE = os.path.dirname(os.path.abspath(__file__))

    # Synthetic 1.5m x 1.5m room with one square obstacle in the middle.
    boundary = [(0.0, 0.0), (1.5, 0.0), (1.5, 1.5), (0.0, 1.5)]
    obstacle = [(0.6, 0.6), (0.9, 0.6), (0.9, 0.9), (0.6, 0.9)]

    # Two obstacles spanning the full room height with a gap narrower than
    # 2*ROBOT_RADIUS_M (0.26m) between them - genuinely impassable (the robot
    # can't fit through, and there's no way around since they span floor to
    # ceiling of the room), not just costly.
    narrow_left = [(0.6, 0.0), (0.8, 0.0), (0.8, 1.5), (0.6, 1.5)]
    narrow_right = [(1.0, 0.0), (1.2, 0.0), (1.2, 1.5), (1.0, 1.5)]

    cm_main = build_costmap(boundary, [obstacle], cell_size_m=0.025)
    cm_gap = build_costmap(boundary, [narrow_left, narrow_right], cell_size_m=0.025)
    print(f"Main costmap: {cm_main.nx}x{cm_main.ny} cells, cell_size={cm_main.cell_size}m")

    # All start/target points kept >=0.2m from any wall (clear of the 0.13m
    # hard robot-radius exclusion zone) so these exercise routing, not the
    # wall-clearance rejection itself.
    tests = [
        (cm_main, "clear line", (0.2, 0.2), (0.2, 1.3)),
        (cm_main, "route around obstacle", (0.2, 0.75), (1.3, 0.75)),
        (cm_main, "target inside obstacle (rejected)", (0.2, 0.2), (0.75, 0.75)),
        (cm_main, "target outside boundary (rejected)", (0.2, 0.2), (2.0, 2.0)),
        (cm_gap, "narrow full-height gap (impassable, rejected)", (0.3, 0.75), (1.35, 0.75)),
        # Regression test: the robot's own starting position is often ON the
        # traced boundary line itself (it was zeroed right where perimeter
        # tracing began, typically against a wall) - this must NOT be rejected
        # just because that cell reads as lethal.
        (cm_main, "start pinned exactly on boundary vertex (must succeed)", boundary[0], (0.75, 0.2)),
    ]

    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    for ax, (cm, label, start, target) in zip(axes.flat, tests):
        path = plan_path(start, target, cm)
        ax.imshow(cm.grid, extent=cm.extent(), origin="lower", cmap="YlOrRd", vmin=0, vmax=1)
        if path:
            xs = [p[0] for p in path]
            ys = [p[1] for p in path]
            ax.plot(xs, ys, "b-o", markersize=4, linewidth=2)
            print(f"{label}: {len(path)} waypoints -> {[(round(x, 3), round(y, 3)) for x, y in path]}")
        else:
            print(f"{label}: REJECTED/UNREACHABLE")
        ax.plot(*start, "g^", markersize=12, label="start")
        ax.plot(*target, "k*", markersize=14, label="target")
        ax.set_title(label, fontsize=9)
        ax.set_aspect("equal")
    fig.tight_layout()
    out_path = os.path.join(HERE, "path_planning_selftest.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved {out_path}")

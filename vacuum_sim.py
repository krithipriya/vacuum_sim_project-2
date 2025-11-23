#!/usr/bin/env python3
"""Vacuum robot simulator and planner.

Features:
- Grid with obstacles and docking station
- BFS shortest-path computations on grid
- Held-Karp DP TSP solver for exact optimal route when number of targets is small
- Heuristic lawnmower coverage for full-room coverage when exact DP is infeasible

Usage:
  python vacuum_sim.py

The script runs a sample 10x10 room with obstacles and prints the planned path and cost.
"""
from collections import deque
import sys
import argparse


class Grid:
    def __init__(self, width, height, obstacles=None, dock=(0, 0)):
        self.width = width
        self.height = height
        self.obstacles = set(obstacles or [])
        self.dock = dock

    def in_bounds(self, p):
        x, y = p
        return 0 <= x < self.width and 0 <= y < self.height

    def passable(self, p):
        return p not in self.obstacles

    def neighbors(self, p):
        x, y = p
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nq = (x + dx, y + dy)
            if self.in_bounds(nq) and self.passable(nq):
                yield nq

    def all_cleanable_cells(self):
        cells = [(x, y) for x in range(self.width) for y in range(self.height) if (x, y) not in self.obstacles]
        return cells

    def bfs(self, start):
        """Return dist dict and parent dict from start to all reachable cells."""
        q = deque([start])
        dist = {start: 0}
        parent = {start: None}
        while q:
            u = q.popleft()
            for v in self.neighbors(u):
                if v not in dist:
                    dist[v] = dist[u] + 1
                    parent[v] = u
                    q.append(v)
        return dist, parent

    def shortest_path(self, a, b):
        """Return list of positions from a to b (inclusive) or None if unreachable."""
        if a == b:
            return [a]
        dist, parent = self.bfs(a)
        if b not in dist:
            return None
        path = []
        cur = b
        while cur is not None:
            path.append(cur)
            cur = parent[cur]
        path.reverse()
        return path


def held_karp_tsp(grid, nodes):
    """Exact TSP tour using Held-Karp DP.

    nodes: list of positions. nodes[0] is the start (dock). Returns (cost, path_positions)
    Only feasible when len(nodes) is small (<= ~16).
    """
    n = len(nodes)
    # Precompute pairwise shortest path distances
    dist = [[None] * n for _ in range(n)]
    paths = [[None] * n for _ in range(n)]
    for i in range(n):
        di, _ = grid.bfs(nodes[i])
        for j in range(n):
            if nodes[j] in di:
                dist[i][j] = di[nodes[j]]
                paths[i][j] = grid.shortest_path(nodes[i], nodes[j])
            else:
                dist[i][j] = float('inf')

    # If any node unreachable from another, no feasible tour
    for i in range(n):
        for j in range(n):
            if dist[i][j] == float('inf'):
                # It's still possible if unreachable pairs aren't needed, but for full tour require full connectivity
                pass

    # DP: dp[mask][i] = min cost to reach subset mask and end at i
    # masks exclude the start (node 0) in typical implementation; we'll include all and force start as index 0
    Nmask = 1 << n
    dp = [dict() for _ in range(Nmask)]
    parent = [dict() for _ in range(Nmask)]

    start_mask = 1 << 0
    dp[start_mask][0] = 0

    for mask in range(Nmask):
        if not dp[mask]:
            continue
        for last in list(dp[mask].keys()):
            cur_cost = dp[mask][last]
            for nxt in range(n):
                if mask & (1 << nxt):
                    continue
                new_mask = mask | (1 << nxt)
                cost_to_nxt = dist[last][nxt]
                new_cost = cur_cost + cost_to_nxt
                if new_cost < dp[new_mask].get(nxt, float('inf')):
                    dp[new_mask][nxt] = new_cost
                    parent[new_mask][nxt] = last

    full_mask = (1 << n) - 1
    best_cost = float('inf')
    best_last = None
    # close the tour by returning to start (0)
    for last, c in dp[full_mask].items():
        total = c + dist[last][0]
        if total < best_cost:
            best_cost = total
            best_last = last

    if best_last is None:
        return None, None

    # Reconstruct node order (indices)
    order = []
    mask = full_mask
    cur = best_last
    while cur != 0 or mask != start_mask:
        order.append(cur)
        prev = parent[mask][cur]
        mask = mask ^ (1 << cur)
        cur = prev
    order.append(0)
    order.reverse()

    # Expand order to full grid path
    full_path = []
    for i in range(len(order) - 1):
        a = nodes[order[i]]
        b = nodes[order[i + 1]]
        seg = grid.shortest_path(a, b)
        if seg is None:
            return None, None
        if i > 0:
            seg = seg[1:]
        full_path.extend(seg)
    # close to start
    last_seg = grid.shortest_path(nodes[order[-1]], nodes[0])
    if last_seg is None:
        return None, None
    full_path.extend(last_seg[1:])

    return best_cost, full_path


def lawnmower_coverage(grid):
    """Generate a simple lawnmower order of all cleanable cells (zig-zag by rows), then produce a full path using BFS shortcuts.

    This is a fast heuristic that covers entire grid (excluding obstacles). It guarantees coverage but not optimality.
    """
    all_cells = grid.all_cleanable_cells()
    reachable, _ = grid.bfs(grid.dock)
    targets = [c for c in all_cells if c in reachable]
    # Sort by rows in zig-zag
    rows = {}
    for x, y in targets:
        rows.setdefault(y, []).append((x, y))
    order = []
    for y in range(grid.height):
        row = sorted(rows.get(y, []))
        if y % 2 == 1:
            row.reverse()
        order.extend(row)

    # Build full path by moving from dock to first, then between consecutive targets using BFS shortest paths
    cur = grid.dock
    full_path = [cur]
    visited = set()
    for t in order:
        if t in visited:
            continue
        seg = grid.shortest_path(cur, t)
        if seg is None:
            # if unreachable, skip
            continue
        full_path.extend(seg[1:])
        cur = t
        visited.add(t)

    # Return to dock
    seg = grid.shortest_path(cur, grid.dock)
    if seg is not None:
        full_path.extend(seg[1:])

    # compute cost as number of moves
    cost = len(full_path) - 1
    return cost, full_path


def backtracking_coverage(grid):
    """Coverage by DFS spanning-tree traversal with explicit backtracking.

    This visits every cell reachable from the dock by walking neighbor-to-neighbor
    and backtracking along the same edges, guaranteeing all reachable cells are visited
    and the path ends back at the dock.
    """
    # compute reachable set
    dist, _ = grid.bfs(grid.dock)
    reachable = set(dist.keys())

    visited = set()
    path = [grid.dock]

    def neigh_sorted(u):
        # deterministic neighbor order
        return sorted([v for v in grid.neighbors(u)])

    def dfs(u):
        for v in neigh_sorted(u):
            if v in reachable and v not in visited:
                path.append(v)
                visited.add(v)
                dfs(v)
                # backtrack to u
                path.append(u)

    visited.add(grid.dock)
    dfs(grid.dock)

    cost = len(path) - 1
    return cost, path


def plan_route(grid, use_exact_threshold=16, strategy='backtrack'):
    """Plan route to clean all reachable cells and return to dock.

    If the number of targets (including dock) <= use_exact_threshold, run Held-Karp DP exact solver.
    Otherwise use lawnmower heuristic.
    """
    # Determine all reachable cleanable cells from dock
    dist, _ = grid.bfs(grid.dock)
    reachable_cells = [p for p in dist.keys() if p != grid.dock]
    n_targets = len(reachable_cells)

    # If small enough and strategy is exact, run Held-Karp DP on nodes = [dock] + reachable_cells
    nodes = [grid.dock] + sorted(reachable_cells)
    if strategy == 'exact':
        if len(nodes) <= use_exact_threshold:
            print(f"Running Held-Karp exact TSP on {len(nodes)} nodes (dock + {n_targets} cells)")
            cost, path = held_karp_tsp(grid, nodes)
            if path is not None:
                return cost, path, 'exact'
            # fallback to backtracking
            print("Held-Karp failed or infeasible; falling back to backtracking coverage")
            cost, path = backtracking_coverage(grid)
            return cost, path, 'backtrack'

    if strategy == 'heuristic':
        print(f"Running lawnmower heuristic on grid {grid.width}x{grid.height} (targets: {n_targets})")
        cost, path = lawnmower_coverage(grid)
        return cost, path, 'heuristic'

    # default: backtracking coverage (guarantees visiting all reachable cells and returning to dock)
    print(f"Running backtracking coverage (DFS) on grid {grid.width}x{grid.height} (targets: {n_targets})")
    cost, path = backtracking_coverage(grid)
    return cost, path, 'backtrack'


def visualize_ascii(grid, path, number_steps=False, color=False):
    """Print an ASCII representation of the grid.

    Symbols:
      D : dock (also the robot's base)
      S : start step (first path cell)
      E : end step (final path cell before returning to dock)
      * : path cells (intermediate)
      # : obstacle
      . : empty

    The function prints a short legend and the exact start/end coordinates so all keys are visible.
    """
    w, h = grid.width, grid.height
    # build a map of path positions to step index
    # Use first-visit index (earliest time the robot visits the cell)
    path_set = {}
    if path:
        for i, p in enumerate(path):
            if p not in path_set:
                path_set[p] = i

    # print legend and coordinates
    print('\nLegend: D=dock, S=start, E=end, *=path, #=obstacle, .=empty')
    if path:
        start_pos = path[0]
        end_pos = path[-1]
        print(f"Start: {start_pos}  End: {end_pos}  Steps: {len(path)-1}")
        # also show dock info and step indices for clarity
        dock_idx = path_set.get(grid.dock, None)
        print(f"Dock: {grid.dock}  Dock step index: {dock_idx}")
        dock_label = f"D({dock_idx})" if dock_idx is not None else 'D'
    else:
        print("No path available")
        dock_label = 'D'

    def _c(s, code):
        return f"\x1b[{code}m{s}\x1b[0m" if color else s

    # color codes: when color=True these will be used for visibility
    dock_code = '1;30;47'   # bold black on white background for dock
    start_code = '1;30;43'  # bold black on yellow background for start
    end_code = '1;30;43'    # bold black on yellow background for end
    obstacle_code = '1;37;41'  # white on red for obstacles
    path_code = '1;30;46'   # dark on cyan for path numbers/symbols

    if number_steps and path:
        max_step = max(0, len(path) - 1)
        # ensure the dock label and a possible S/E marker fit in the cell width
        # we allow one extra char for an S/E marker when the dock is also start/end
        step_width = max(2, len(str(max_step)), len(dock_label) + 1)
        # build rows with fixed-width cells
        for y in range(h):
            row_cells = []
            for x in range(w):
                p = (x, y)
                if p == grid.dock:
                    # show dock clearly even in numeric map, include index
                    # but if the dock is also the start or end, show that marker too
                    if p in path_set:
                        idx = path_set[p]
                        last_idx = len(path) - 1
                        if idx == 0 and idx == last_idx:
                            marker = 'S/E'
                            marker_code = start_code
                        elif idx == 0:
                            marker = 'S'
                            marker_code = start_code
                        elif idx == last_idx:
                            marker = 'E'
                            marker_code = end_code
                        else:
                            marker = str(idx)
                            marker_code = path_code

                        raw = f"{dock_label}{marker}"
                        # compute left/right padding for visible characters
                        left = (step_width - len(raw)) // 2
                        right = step_width - len(raw) - left
                        # build colored components and combine so dock stays white and S/E keeps its highlight
                        dock_col = _c(dock_label, dock_code)
                        mark_col = _c(marker, marker_code)
                        cell = ' ' * left + dock_col + mark_col + ' ' * right
                    else:
                        cell = dock_label.center(step_width)
                        cell = _c(cell, dock_code)
                elif p in grid.obstacles:
                    cell = '#'.center(step_width)
                    cell = _c(cell, obstacle_code)
                elif p in path_set:
                    idx = path_set[p]
                    if idx == 0:
                        cell = 'S'.center(step_width)
                        cell = _c(cell, start_code)
                    elif idx == len(path) - 1:
                        cell = 'E'.center(step_width)
                        cell = _c(cell, end_code)
                    else:
                        cell = str(idx).rjust(step_width)
                        cell = _c(cell, path_code)
                else:
                    cell = '.'.center(step_width)
                row_cells.append(cell)
            # separate cells with a single space for consistent column spacing
            print(' '.join(row_cells))
    else:
        # symbol map: ensure consistent cell width so combined D(n)+marker fits
        cell_width = max(len(dock_label) + 1, 1)
        lines = []
        last_idx = len(path) - 1 if path else 0
        for y in range(h):
            row = []
            for x in range(w):
                p = (x, y)
                # base char for this cell
                if p in grid.obstacles:
                    base = '#'
                elif p in path_set:
                    idx = path_set[p]
                    if idx == 0:
                        base = 'S'
                    elif idx == last_idx:
                        base = 'E'
                    else:
                        base = '*'
                else:
                    base = '.'

                if p == grid.dock:
                    # if dock is also on the path, show both the dock label and the S/E marker
                    if p in path_set:
                        idx = path_set[p]
                        if idx == 0 and idx == last_idx:
                            marker = 'S/E'
                            marker_code = start_code
                        elif idx == 0:
                            marker = 'S'
                            marker_code = start_code
                        elif idx == last_idx:
                            marker = 'E'
                            marker_code = end_code
                        else:
                            marker = str(idx)
                            marker_code = path_code

                        raw = f"{dock_label}{marker}"
                        left = (cell_width - len(raw)) // 2
                        right = cell_width - len(raw) - left
                        dock_col = _c(dock_label, dock_code) if color else dock_label
                        mark_col = _c(marker, marker_code) if color else marker
                        cell = ' ' * left + dock_col + mark_col + ' ' * right
                    else:
                        cell = dock_label.center(cell_width)
                        cell = _c(cell, dock_code) if color else cell
                else:
                    # normal cell: center the single-character base within cell_width
                    cell = base.center(cell_width)
                    if color:
                        if base == '#':
                            cell = _c(cell, obstacle_code)
                        elif base == 'S':
                            cell = _c(cell, start_code)
                        elif base == 'E':
                            cell = _c(cell, end_code)
                        elif base == '*':
                            cell = _c(cell, path_code)
                row.append(cell)
            # separate cells with a single space for consistent column spacing
            lines.append(' '.join(row))
        # print rows top-to-bottom (y=0 at top)
        print('\n'.join(lines))


def export_png(grid, path, filename, number_steps=False, dpi=150, arrow_step=1, label_fontsize=8, arrow_color='gold', arrow_width=0.8):
    """Export a colored PNG visualization using matplotlib.

    - grid: Grid
    - path: list of (x,y)
    - filename: output file path
    - number_steps: annotate first-visit indices
    """
    try:
        import matplotlib.pyplot as plt
        import matplotlib.patches as patches
    except Exception as e:
        raise RuntimeError("matplotlib required for PNG export. Install with 'pip install matplotlib'.") from e

    w, h = grid.width, grid.height
    fig_w = max(4, w / 2)
    fig_h = max(4, h / 2)
    fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=dpi)
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.set_aspect('equal')
    ax.invert_yaxis()
    ax.axis('off')

    # draw cells
    for x in range(w):
        for y in range(h):
            if (x, y) in grid.obstacles:
                rect = patches.Rectangle((x, y), 1, 1, facecolor='black')
                ax.add_patch(rect)
            else:
                rect = patches.Rectangle((x, y), 1, 1, facecolor='white', edgecolor='#cccccc', linewidth=0.5)
                ax.add_patch(rect)

    # draw path line
    if path:
        xs = [p[0] + 0.5 for p in path]
        ys = [p[1] + 0.5 for p in path]
        ax.plot(xs, ys, color='gold', linewidth=2, zorder=3)

        # compute first-visit index map
        path_set = {}
        for i, p in enumerate(path):
            if p not in path_set:
                path_set[p] = i

        # first-visit indices and direction arrows
        seen = set()
        last_idx = len(path) - 1
        for i in range(len(path)-1):
            x, y = path[i]
            nx, ny = path[i+1]
            if (x, y) in seen:
                pass
            else:
                seen.add((x, y))
            # label first visit
            if number_steps and (x, y) in path_set:
                idx = path_set[(x, y)]
                if idx == 0:
                    txt_color = 'cyan'
                elif idx == last_idx:
                    txt_color = 'magenta'
                else:
                    txt_color = 'darkorange'
                ax.text(x + 0.5, y + 0.5, str(idx), color=txt_color, fontsize=label_fontsize, ha='center', va='center', zorder=4)
            elif not number_steps:
                ax.plot(x + 0.5, y + 0.5, 'o', color='orange', markersize=4, zorder=4)

            # draw arrow from (x,y) to (nx,ny) only every arrow_step
            try:
                k = int(arrow_step)
            except Exception:
                k = 1
            if k <= 0:
                k = 1
            if (i % k) == 0:
                ax.annotate('', xy=(nx + 0.5, ny + 0.5), xytext=(x + 0.5, y + 0.5),
                            arrowprops=dict(arrowstyle='->', color=arrow_color, lw=arrow_width), zorder=3)

        # handle last point labeling
        lx, ly = path[-1]
        if number_steps and (lx, ly) in path_set:
            idx = path_set[(lx, ly)]
            if idx == 0:
                txt_color = 'cyan'
            elif idx == last_idx:
                txt_color = 'magenta'
            else:
                txt_color = 'darkorange'
            ax.text(lx + 0.5, ly + 0.5, str(idx), color=txt_color, fontsize=label_fontsize, ha='center', va='center', zorder=4)
        elif not number_steps:
            ax.plot(lx + 0.5, ly + 0.5, 'o', color='orange', markersize=4, zorder=4)

        # highlight start and end clearly
        start = path[0]
        end = path[-1]
        sx, sy = start
        ex, ey = end
        # start marker
        ax.plot(sx + 0.5, sy + 0.5, marker='*', color='cyan', markersize=12, zorder=6)
        ax.text(sx + 0.5, sy + 0.5, 'S', color='black', fontsize=10, ha='center', va='center', zorder=7)
        # end marker
        ax.plot(ex + 0.5, ey + 0.5, marker='*', color='magenta', markersize=12, zorder=6)
        ax.text(ex + 0.5, ey + 0.5, 'E', color='black', fontsize=10, ha='center', va='center', zorder=7)

    # draw dock
    dx, dy = grid.dock
    ax.add_patch(patches.Circle((dx + 0.5, dy + 0.5), 0.35, facecolor='green', edgecolor='darkgreen', zorder=5))
    # label dock with its first-visit index if available
    dock_idx = None
    try:
        dock_idx = path_set.get((dx, dy), None)
    except Exception:
        dock_idx = None
    dock_label = f"D({dock_idx})" if dock_idx is not None else 'D'
    ax.text(dx + 0.5, dy + 0.5, dock_label, color='white', fontsize=8, fontweight='bold', ha='center', va='center', zorder=6)

    fig.tight_layout()
    fig.savefig(filename, bbox_inches='tight')
    plt.close(fig)


def example_run(width=10, height=10, obstacles=None, dock=None, use_exact_threshold=16):
    # build room
    if obstacles is None:
        obstacles = set()
        # create a few sample blocks
        blocks = [(3, 0), (3, 1), (3, 2), (6, 4), (6, 5), (6, 6), (2, 7), (2, 8)]
        obstacles.update(blocks)
        # a wall along y=9 except at x=5
        # choose a centered opening in the bottom wall (useful docking spot)
        opening_x = width // 2
        for x in range(0, width):
            if x != opening_x:
                obstacles.add((x, height - 1))

    # if dock wasn't specified, place it at the opening in the bottom wall (center)
    if dock is None:
        dock = (width // 2, height - 1)
    # ensure dock is not marked as obstacle
    if dock in obstacles:
        obstacles.discard(dock)

    g = Grid(width, height, obstacles=obstacles, dock=dock)

    cost, path, method = plan_route(g, use_exact_threshold=use_exact_threshold)
    print(f"Method: {method}")
    if path is None:
        print("No feasible route found")
        return None
    print(f"Planned path length (moves): {cost}")
    print("Path (first 50 steps):", path[:50])
    return cost, path, method, g


def parse_obstacles(s):
    """Parse obstacle string of form 'x,y;x,y;...' into set of (x,y)."""
    if not s:
        return None
    out = set()
    for part in s.split(';'):
        part = part.strip()
        if not part:
            continue
        try:
            x_str, y_str = part.split(',')
            out.add((int(x_str), int(y_str)))
        except Exception:
            raise ValueError(f"Invalid obstacle entry: '{part}' (expected 'x,y')")
    return out


def _cli():
    p = argparse.ArgumentParser(description='Vacuum simulator: plan coverage and return to dock')
    p.add_argument('--width', type=int, default=10, help='Grid width')
    p.add_argument('--height', type=int, default=10, help='Grid height')
    p.add_argument('--dock', type=int, nargs=2, metavar=('X', 'Y'), default=None, help='Dock coordinates X Y (default: center opening at bottom wall)')
    p.add_argument('--obstacles', type=str, default='', help="Obstacles list 'x,y;x,y;...' (semicolon separated)")
    p.add_argument('--threshold', type=int, default=16, help='Exact DP threshold (number of nodes including dock)')
    p.add_argument('--strategy', type=str, choices=['exact', 'heuristic', 'backtrack'], default='backtrack', help='Coverage strategy to use: exact, heuristic, or backtrack (default: backtrack)')
    p.add_argument('--show', action='store_true', help='Print ASCII map of planned path')
    p.add_argument('--number-steps', action='store_true', help='When showing map, print numeric step indices on path cells')
    p.add_argument('--color', action='store_true', help='Use ANSI colors in ASCII map')
    p.add_argument('--export-png', type=str, default='', help='Export visualization to PNG file path')
    p.add_argument('--arrow-step', type=int, default=1, help='Draw arrows every K steps (default 1 = every step)')
    p.add_argument('--label-fontsize', type=int, default=8, help='Font size for numeric labels in PNG')
    p.add_argument('--arrow-color', type=str, default='gold', help='Color for arrows in PNG')
    p.add_argument('--arrow-width', type=float, default=0.8, help='Line width for arrows in PNG')
    args = p.parse_args()

    obs = parse_obstacles(args.obstacles) if args.obstacles else None
    dock = (args.dock[0], args.dock[1]) if args.dock is not None else None
    result = example_run(width=args.width, height=args.height, obstacles=obs, dock=dock, use_exact_threshold=args.threshold)
    if result is None:
        return
    cost, path, method, g = result

    # If user requested, re-plan using chosen strategy (example_run used default/backwards compatible signature)
    if args.strategy != 'backtrack':
        # re-run planner with requested strategy
        cost, path, method = plan_route(g, use_exact_threshold=args.threshold, strategy=args.strategy)

    if args.show:
        print('\nASCII visualization (D=dock, S=start, E=end, *=path, #=obstacle):')
        visualize_ascii(g, path, number_steps=args.number_steps, color=args.color)

    if args.export_png:
        try:
            export_png(g, path, args.export_png, number_steps=args.number_steps, dpi=150,
                       arrow_step=args.arrow_step, label_fontsize=args.label_fontsize,
                       arrow_color=args.arrow_color, arrow_width=args.arrow_width)
            print(f"Saved PNG to {args.export_png}")
        except Exception as e:
            print(f"Failed to save PNG: {e}")


if __name__ == '__main__':
    _cli()

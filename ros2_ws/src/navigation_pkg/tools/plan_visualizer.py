import argparse
import math
import sys
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np


HERE = Path(__file__).resolve()
sys.path.append(str(HERE.parent.parent))

# Apply the source-tree fallback before importing workspace packages.
from slam_utils.config import default_config_path, load_config, resolve_relative_path  # noqa: E402
from navigation_pkg.map_loader import load_pickle_map  # noqa: E402

GridCell = Tuple[int, int]


def is_free(grid: np.ndarray, cell: GridCell, occ_thresh: int) -> bool:
    x, y = cell
    val = grid[y, x]
    return val >= 0 and val < occ_thresh


def neighbors(cell: GridCell, w: int, h: int, grid: np.ndarray, occ_thresh: int) -> List[GridCell]:
    x, y = cell
    out = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = x + dx, y + dy
            if nx < 0 or ny < 0 or nx >= w or ny >= h:
                continue
            if dx != 0 and dy != 0:
                if (
                    not is_free(grid, (x + dx, y), occ_thresh)
                    or not is_free(grid, (x, y + dy), occ_thresh)
                ):
                    continue
            out.append((nx, ny))
    return out


def edge_cost(parent: GridCell, child: GridCell, grid: np.ndarray, occ_thresh: int) -> float:
    val = grid[child[1], child[0]]
    if val < 0 or val >= occ_thresh:
        return math.inf
    dx = child[0] - parent[0]
    dy = child[1] - parent[1]
    return math.hypot(dx, dy)


def heuristic(cell: GridCell, goal: GridCell) -> float:
    dx = abs(goal[0] - cell[0])
    dy = abs(goal[1] - cell[1])
    return dx + dy + (math.sqrt(2) - 2.0) * min(dx, dy)


def astar(grid: np.ndarray, start: GridCell, goal: GridCell, occ_thresh: int) -> List[GridCell]:
    w, h = grid.shape[1], grid.shape[0]
    frontier: List[Tuple[float, float, GridCell]] = []
    import heapq

    heapq.heappush(frontier, (heuristic(start, goal), 0.0, start))
    came_from: Dict[GridCell, GridCell] = {}
    cost_so_far: Dict[GridCell, float] = {start: 0.0}
    visited = set()
    goal_reached: Optional[GridCell] = None

    while frontier:
        _, curr_cost, current = heapq.heappop(frontier)
        if current in visited:
            continue
        visited.add(current)
        if current == goal:
            goal_reached = current
            break
        for n in neighbors(current, w, h, grid, occ_thresh):
            step = edge_cost(current, n, grid, occ_thresh)
            if math.isinf(step):
                continue
            new_cost = curr_cost + step
            if new_cost < cost_so_far.get(n, math.inf):
                cost_so_far[n] = new_cost
                came_from[n] = current
                priority = new_cost + heuristic(n, goal)
                heapq.heappush(frontier, (priority, new_cost, n))

    if goal_reached is None:
        return []

    path = [goal_reached]
    current = goal_reached
    while current != start:
        current = came_from.get(current)
        if current is None:
            return []
        path.append(current)
    path.reverse()
    return path


def visualize(grid: np.ndarray, path: List[GridCell], start: GridCell, goal: GridCell, title: str):
    plt.figure()
    plt.imshow(grid, cmap='gray', origin='lower', interpolation='none')
    if path:
        xs, ys = zip(*path)
        plt.plot(xs, ys, 'b.-')
    plt.plot(start[0], start[1], 'go')
    plt.plot(goal[0], goal[1], 'ro')
    plt.title(title)
    plt.xlabel('x')
    plt.ylabel('y')
    plt.axis('equal')
    plt.tight_layout()
    plt.show()


def load_pkl_map(
    path: Path, upsample_factor: int,
) -> Tuple[np.ndarray, Tuple[float, float], float]:
    msg = load_pickle_map(path, frame_id='map', upsample_factor=upsample_factor)
    data = np.array(msg.data, dtype=int)
    arr = data.reshape((msg.info.height, msg.info.width))
    origin = (float(msg.info.origin.position.x), float(msg.info.origin.position.y))
    resolution = float(msg.info.resolution)
    return arr, origin, resolution


def to_grid(
    world_xy: Tuple[float, float], origin: Tuple[float, float], res: float, shape: Tuple[int, int],
) -> GridCell:
    gx = int(math.floor((world_xy[0] - origin[0]) / res))
    gy = int(math.floor((world_xy[1] - origin[1]) / res))
    h, w = shape
    if gx < 0 or gy < 0 or gx >= w or gy >= h:
        raise SystemExit(
            f'World coord {world_xy} maps to out-of-bounds grid cell ({gx},{gy}) '
            f'for map size {w}x{h}'
        )
    return gx, gy


def choose_start_goal(
    grid: np.ndarray,
    origin: Tuple[float, float],
    res: float,
    start_arg,
    goal_arg,
    world_coords: bool,
    randomize: bool,
    occ_thresh: int,
) -> Tuple[GridCell, GridCell]:
    if randomize:
        free_cells = np.argwhere((grid >= 0) & (grid < occ_thresh))
        if len(free_cells) < 2:
            raise SystemExit('Not enough free cells to sample start/goal')
        idx = np.random.choice(len(free_cells), size=2, replace=False)
        s = free_cells[idx[0]]
        g = free_cells[idx[1]]
        start = (int(s[1]), int(s[0]))
        goal = (int(g[1]), int(g[0]))
        print(f'Random start: {start}, goal: {goal}')
        return start, goal

    if start_arg is None or goal_arg is None:
        raise SystemExit('Provide --start and --goal, click to select, or use --random-start-goal')

    if world_coords:
        start = to_grid(tuple(start_arg), origin, res, grid.shape)
        goal = to_grid(tuple(goal_arg), origin, res, grid.shape)
    else:
        start = (int(start_arg[0]), int(start_arg[1]))
        goal = (int(goal_arg[0]), int(goal_arg[1]))

    start = snap_to_free(start, grid, occ_thresh)
    goal = snap_to_free(goal, grid, occ_thresh)
    return start, goal


def resolve_map_path(preferred_path: Optional[Path]) -> Path:
    if preferred_path is None:
        raise SystemExit('Pass --map or set map_file_name in the navigation config.')
    candidate = preferred_path.expanduser().resolve()
    if candidate.exists():
        return candidate
    raise SystemExit(f'Map file not found at {candidate}')


def snap_to_free(cell: GridCell, grid: np.ndarray, occ_thresh: int) -> GridCell:
    """Search outward for the nearest free cell if the target is blocked."""
    x, y = cell
    h, w = grid.shape
    if x < 0 or y < 0 or x >= w or y >= h:
        raise SystemExit(f'Cell {cell} is out of bounds for map size {w}x{h}')

    if is_free(grid, cell, occ_thresh):
        return cell

    visited = np.zeros_like(grid, dtype=bool)
    queue = deque()
    queue.append((x, y, 0))
    visited[y, x] = True
    while queue:
        cx, cy, _ = queue.popleft()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if nx < 0 or ny < 0 or nx >= w or ny >= h:
                    continue
                if visited[ny, nx]:
                    continue
                visited[ny, nx] = True
                if is_free(grid, (nx, ny), occ_thresh):
                    return (nx, ny)
                queue.append((nx, ny, 0))

    raise SystemExit(f'Could not find free cell near {cell}')


def select_points_by_click(grid: np.ndarray, occ_thresh: int) -> Tuple[GridCell, GridCell]:
    """Read two map clicks and snap blocked cells to the nearest free cell."""
    clicks: List[GridCell] = []

    def onclick(event):
        if event.inaxes is None or event.xdata is None or event.ydata is None:
            return
        gx = int(round(event.xdata))
        gy = int(round(event.ydata))
        try:
            snapped = snap_to_free((gx, gy), grid, occ_thresh)
        except SystemExit as exc:
            print(exc)
            return
        clicks.append(snapped)
        color = 'g' if len(clicks) == 1 else 'r'
        plt.plot(snapped[0], snapped[1], f'{color}o')
        plt.draw()
        if len(clicks) >= 2:
            plt.close()

    plt.figure()
    plt.imshow(grid, cmap='gray', origin='lower', interpolation='none')
    plt.title('Click start (green) then goal (red)')
    cid = plt.gcf().canvas.mpl_connect('button_press_event', onclick)
    plt.show()
    plt.gcf().canvas.mpl_disconnect(cid)

    if len(clicks) < 2:
        raise SystemExit('Did not select both start and goal')
    return clicks[0], clicks[1]


def load_planning_and_map(config_path: Path, override_map: Optional[Path]):
    default_cfg = default_config_path("navigation_pkg", "navigation_config.py")
    cfg, resolved_cfg = load_config(str(config_path), default_cfg)

    map_path_cfg = resolve_relative_path(cfg["map"].get("map_file_name") or None, resolved_cfg)
    map_path = resolve_map_path(override_map if override_map else map_path_cfg)

    planning_params = {
        "occupancy_threshold": cfg["planning"]["occupancy_threshold"],
        "upsample_factor": cfg["planning"]["upsample_factor"],
    }
    return planning_params, map_path


def main():
    parser = argparse.ArgumentParser(description="A* demo using navigation_config.py settings.")
    parser.add_argument(
        '--config',
        type=Path,
        default=Path(default_config_path("navigation_pkg", "navigation_config.py")),
        help='Path to navigation_config.py (defaults to package config)',
    )
    parser.add_argument('--map', type=Path, help='Override map path (pickled map.pkl)')
    parser.add_argument(
        '--start', type=float, nargs=2, metavar=('X', 'Y'), help='Start (grid or world)',
    )
    parser.add_argument(
        '--goal', type=float, nargs=2, metavar=('X', 'Y'), help='Goal (grid or world)',
    )
    parser.add_argument(
        '--random-start-goal', action='store_true',
        help='Pick two random free cells for start/goal',
    )
    parser.add_argument(
        '--world-coords', action='store_true',
        help='Interpret start/goal as world meters; convert to grid',
    )
    parser.add_argument(
        '--click-select', action='store_true', help='Pick start/goal by clicking on the map plot',
    )
    args = parser.parse_args()

    planning_cfg, map_path = load_planning_and_map(args.config, args.map)
    grid, origin, resolution = load_pkl_map(
        map_path, upsample_factor=planning_cfg['upsample_factor'],
    )

    if args.click_select and args.random_start_goal:
        raise SystemExit('Use either --click-select or --random-start-goal, not both')

    click_pairs = None
    if args.click_select:
        click_pairs = select_points_by_click(grid, planning_cfg['occupancy_threshold'])

    start_cell, goal_cell = choose_start_goal(
        grid,
        origin,
        resolution,
        click_pairs[0] if click_pairs else args.start,
        click_pairs[1] if click_pairs else args.goal,
        args.world_coords,
        args.random_start_goal,
        planning_cfg['occupancy_threshold'],
    )

    path = astar(grid, start_cell, goal_cell, planning_cfg['occupancy_threshold'])
    visualize(grid, path, start_cell, goal_cell, 'Map with path')


if __name__ == '__main__':
    main()

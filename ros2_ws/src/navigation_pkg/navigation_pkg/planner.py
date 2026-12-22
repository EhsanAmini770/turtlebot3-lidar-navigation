import heapq
import math
from typing import Dict, List, Optional, Set, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav_msgs.msg import OccupancyGrid, Path as NavPath
from slam_utils.map_io import MAX_MAP_CELLS, map_fingerprint
from slam_utils.types import Pose2D
from .utils import poses_to_path

GridCell = Tuple[int, int]


class PathPlanner:
    """
    Plan A* paths over an occupancy grid.

    Inputs: Map data plus start and goal poses
    Outputs: List of Pose2D waypoints and path messages.
    """

    def __init__(
        self,
        frame_id: str,
        occupancy_threshold: int,
        upsample_factor: int,
        likelihood_sigma_scale: float = 6.0,
        *,
        robot_radius_m: float = 0.0,
        safety_margin_m: float = 0.0,
    ):
        self.frame_id = frame_id
        self.occupancy_threshold = occupancy_threshold
        if not isinstance(upsample_factor, int) or not 1 <= upsample_factor <= 8:
            raise ValueError("Upsample factor must be an integer in [1, 8]")
        if not 1 <= occupancy_threshold <= 100:
            raise ValueError("Occupancy threshold must be in [1, 100]")
        self.upsample_factor = upsample_factor
        self.likelihood_sigma_scale = float(likelihood_sigma_scale)
        if not all(
            math.isfinite(value) and value >= 0 for value in (robot_radius_m, safety_margin_m)
        ):
            raise ValueError("Robot radius and safety margin must be finite and nonnegative")
        self.clearance_m = robot_radius_m + safety_margin_m

        self.map: Optional[OccupancyGrid] = None
        self.width = 0
        self.height = 0
        self.resolution = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.grid: List[int] = []
        self.likelihood_grid: List[float] = []

    def set_map(self, msg: OccupancyGrid):
        if msg.info.width * msg.info.height * self.upsample_factor**2 > MAX_MAP_CELLS:
            raise ValueError("Planning grid exceeds the cell limit")
        map_fingerprint(msg)
        self.map = msg
        self.frame_id = msg.header.frame_id or self.frame_id
        self.width = int(msg.info.width) * self.upsample_factor
        self.height = int(msg.info.height) * self.upsample_factor
        self.resolution = float(msg.info.resolution) / self.upsample_factor
        self.origin_x = float(msg.info.origin.position.x)
        self.origin_y = float(msg.info.origin.position.y)

        base_width = int(msg.info.width)
        base_height = int(msg.info.height)
        base_grid = list(msg.data)
        factor = self.upsample_factor
        upsampled: List[int] = []
        for y in range(base_height):
            row = base_grid[y * base_width:(y + 1) * base_width]
            expanded_row: List[int] = []
            for val in row:
                expanded_row.extend([val] * factor)
            for _ in range(factor):
                upsampled.extend(expanded_row)
        self._build_costmaps(upsampled)

    def plan(self, start: Pose2D, goal: Pose2D) -> List[Pose2D]:
        if self.map is None or self.width == 0 or self.height == 0 or self.resolution <= 0.0:
            return []

        start_cell = self._world_to_grid(start)
        goal_cell = self._world_to_grid(goal)
        if start_cell is None or goal_cell is None:
            return []
        if not self._is_free(start_cell) or not self._is_free(goal_cell):
            return []

        frontier: List[Tuple[float, float, GridCell]] = []
        heapq.heappush(frontier, (self._heuristic(start_cell, goal_cell), 0.0, start_cell))

        came_from: Dict[GridCell, GridCell] = {}
        cost_so_far: Dict[GridCell, float] = {start_cell: 0.0}
        visited: Set[GridCell] = set()
        goal_reached: Optional[GridCell] = None

        while frontier:
            _, current_cost, current = heapq.heappop(frontier)
            if current in visited:
                continue
            visited.add(current)

            if current == goal_cell:
                goal_reached = current
                break

            for neighbor in self._neighbors(current):
                step_cost = self._edge_cost(current, neighbor)
                if math.isinf(step_cost):
                    continue

                new_cost = current_cost + step_cost
                if new_cost < cost_so_far.get(neighbor, math.inf):
                    cost_so_far[neighbor] = new_cost
                    came_from[neighbor] = current
                    priority = new_cost + self._heuristic(neighbor, goal_cell)
                    heapq.heappush(frontier, (priority, new_cost, neighbor))

        if goal_reached is None:
            return []

        cells_path = self._reconstruct_path(came_from, goal_reached, start_cell)
        if not cells_path:
            return []

        path = self._cells_to_poses(cells_path, goal)
        if not self.is_segment_clear(start, path[0]) or not self.is_segment_clear(path[-1], goal):
            return []
        if math.hypot(goal.x - path[-1].x, goal.y - path[-1].y) > 1e-9:
            path.append(goal)
        return path

    def is_segment_clear(self, start: Pose2D, end: Pose2D) -> bool:
        """Check a straight segment through the inflated planning grid."""
        if not self.grid or self.resolution <= 0.0:
            return False
        if self._world_to_grid(start) is None or self._world_to_grid(end) is None:
            return False

        dx, dy = end.x - start.x, end.y - start.y
        steps = max(1, math.ceil(math.hypot(dx, dy) / (self.resolution / 2.0)))
        for step in range(steps + 1):
            fraction = step / steps
            point = Pose2D(start.x + fraction * dx, start.y + fraction * dy)
            cell = self._world_to_grid(point)
            if cell is None or not self._is_free(cell):
                return False
        return True

    def _world_to_grid(self, pose: Pose2D) -> Optional[GridCell]:
        if not math.isfinite(pose.x) or not math.isfinite(pose.y):
            return None
        gx = int(math.floor((pose.x - self.origin_x) / self.resolution))
        gy = int(math.floor((pose.y - self.origin_y) / self.resolution))
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return gx, gy
        return None

    def _grid_to_world(self, cell: GridCell) -> Tuple[float, float]:
        x = self.origin_x + (cell[0] + 0.5) * self.resolution
        y = self.origin_y + (cell[1] + 0.5) * self.resolution
        return x, y

    def _index(self, cell: GridCell) -> Optional[int]:
        x, y = cell
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return None
        return y * self.width + x

    def _is_free(self, cell: GridCell) -> bool:
        idx = self._index(cell)
        if idx is None or idx >= len(self.grid):
            return False

        occ_value = self.grid[idx]
        if occ_value < 0:
            return False
        return occ_value < self.occupancy_threshold

    def _neighbors(self, cell: GridCell) -> List[GridCell]:
        x, y = cell
        neighbors: List[GridCell] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue

                nx, ny = x + dx, y + dy
                candidate = (nx, ny)
                if nx < 0 or ny < 0 or nx >= self.width or ny >= self.height:
                    continue

                if dx != 0 and dy != 0:
                    if not self._is_free((x + dx, y)) or not self._is_free((x, y + dy)):
                        continue

                neighbors.append(candidate)
        return neighbors

    def _edge_cost(self, parent: GridCell, child: GridCell) -> float:
        if not self._is_free(child):
            return math.inf
        dx = child[0] - parent[0]
        dy = child[1] - parent[1]
        base_cost = math.hypot(dx, dy) * self.resolution
        proximity = self._cell_likelihood(child)
        penalty = 1.0 + 5.0 * max(proximity, 0.0)
        return base_cost * penalty

    def _heuristic(self, cell: GridCell, goal: GridCell) -> float:
        dx = abs(goal[0] - cell[0])
        dy = abs(goal[1] - cell[1])
        return (dx + dy + (math.sqrt(2) - 2.0) * min(dx, dy)) * self.resolution

    def _reconstruct_path(
        self, came_from: Dict[GridCell, GridCell], goal: GridCell, start: GridCell,
    ) -> List[GridCell]:
        path = [goal]
        current = goal
        while current != start:
            current = came_from.get(current)
            if current is None:
                return []
            path.append(current)
        path.reverse()
        return path

    def _cells_to_poses(self, cells: List[GridCell], goal: Pose2D) -> List[Pose2D]:
        poses: List[Pose2D] = []
        for idx, cell in enumerate(cells):
            x, y = self._grid_to_world(cell)
            if idx < len(cells) - 1:
                nx, ny = self._grid_to_world(cells[idx + 1])
                theta = math.atan2(ny - y, nx - x)
            else:
                theta = goal.theta
            poses.append(Pose2D(x, y, theta))
        return poses

    def as_path_msg(self, poses: List[Pose2D]) -> NavPath:
        msg = NavPath()
        msg.header.frame_id = self.frame_id
        msg.poses = poses_to_path(self.frame_id, poses)
        return msg

    def _build_costmaps(self, upsampled: List[int]):
        if not upsampled:
            self.grid = []
            self.likelihood_grid = []
            return

        grid_array = np.asarray(upsampled, dtype=np.int16).reshape(
            (self.height, self.width)
        )
        occupied_mask = grid_array >= self.occupancy_threshold
        unknown_mask = grid_array < 0
        free_mask = ~(occupied_mask | unknown_mask)
        padded = np.pad(free_mask, 1, constant_values=False)
        distances = distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution

        sigma = max(self.likelihood_sigma_scale * self.resolution, 1e-6)
        likelihood = np.exp(-(distances**2) / (2.0 * sigma**2))
        likelihood[unknown_mask] = 0.5
        self.likelihood_grid = likelihood.reshape(-1).tolist()

        if self.clearance_m > 0.0:
            # Account for both cells' half-diagonals and the gap between segment samples.
            grid_buffer = (math.sqrt(2.0) + 0.25) * self.resolution
            grid_array[free_mask & (distances <= self.clearance_m + grid_buffer)] = 100
        self.grid = grid_array.reshape(-1).tolist()

    def _cell_likelihood(self, cell: GridCell) -> float:
        idx = self._index(cell)
        if idx is None or idx >= len(self.likelihood_grid):
            return 1.0
        return float(self.likelihood_grid[idx])

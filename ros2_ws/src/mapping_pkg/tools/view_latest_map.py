#!/usr/bin/env python3
"""Display the latest map saved by mapping_pkg."""

import argparse
import sys
from pathlib import Path
from typing import Optional

import matplotlib.pyplot as plt
import numpy as np
from numpy.typing import NDArray

Coord = tuple[int, int]

# Allow running outside a sourced ROS2 environment by adding workspace paths to sys.path
HERE = Path(__file__).resolve()
WORKSPACE_ROOT = HERE.parents[3]
WORKSPACE_SRC = WORKSPACE_ROOT / "src"
WORKSPACE_SHARE = WORKSPACE_ROOT / "install" / "mapping_pkg" / "share" / "mapping_pkg"
if WORKSPACE_SRC.exists():
    sys.path.append(str(WORKSPACE_SRC))
    slam_utils_src = WORKSPACE_SRC / "slam_utils"
    mapping_pkg_src = WORKSPACE_SRC / "mapping_pkg"
    # Add ROS-style Python package src dirs (each package has its own src)
    for pkg_src in (slam_utils_src, mapping_pkg_src):
        if pkg_src.exists():
            sys.path.append(str(pkg_src))

# Apply the source-tree fallback before importing workspace packages.
from slam_utils.config import default_config_path, load_config, resolve_relative_path  # noqa: E402
from slam_utils.map_io import load_pickle_map  # noqa: E402


def _neighbors_8(mask: NDArray[np.bool_], y: int, x: int) -> list[bool]:
    """Return 8-neighborhood (P2..P9) for Zhang-Suen thinning."""
    return [
        mask[y - 1, x],     # P2
        mask[y - 1, x + 1],  # P3
        mask[y, x + 1],     # P4
        mask[y + 1, x + 1],  # P5
        mask[y + 1, x],     # P6
        mask[y + 1, x - 1],  # P7
        mask[y, x - 1],     # P8
        mask[y - 1, x - 1],  # P9
    ]


def zhang_suen_thinning(mask: NDArray[np.bool_]) -> NDArray[np.bool_]:
    """
    Thin a binary mask with the Zhang-Suen algorithm.

    Expects a boolean mask where True denotes free space to skeletonize.
    """
    padded = np.pad(mask, 1, mode="constant", constant_values=False)
    changed = True
    while changed:
        changed = False
        to_remove: list[tuple[int, int]] = []
        ys, xs = np.nonzero(padded)
        # Sub-iteration 1
        for y, x in zip(ys, xs):
            if y == 0 or x == 0 or y == padded.shape[0] - 1 or x == padded.shape[1] - 1:
                continue
            if not padded[y, x]:
                continue
            n = _neighbors_8(padded, y, x)
            transitions = sum((not n[i] and n[(i + 1) % 8]) for i in range(8))
            neighbor_count = sum(n)
            if (
                2 <= neighbor_count <= 6
                and transitions == 1
                and not (n[0] and n[2] and n[4])
                and not (n[2] and n[4] and n[6])
            ):
                to_remove.append((y, x))
        if to_remove:
            changed = True
            for y, x in to_remove:
                padded[y, x] = False

        to_remove = []
        ys, xs = np.nonzero(padded)
        # Sub-iteration 2
        for y, x in zip(ys, xs):
            if y == 0 or x == 0 or y == padded.shape[0] - 1 or x == padded.shape[1] - 1:
                continue
            if not padded[y, x]:
                continue
            n = _neighbors_8(padded, y, x)
            transitions = sum((not n[i] and n[(i + 1) % 8]) for i in range(8))
            neighbor_count = sum(n)
            if (
                2 <= neighbor_count <= 6
                and transitions == 1
                and not (n[0] and n[2] and n[6])
                and not (n[0] and n[4] and n[6])
            ):
                to_remove.append((y, x))
        if to_remove:
            changed = True
            for y, x in to_remove:
                padded[y, x] = False

    return padded[1:-1, 1:-1]


def _neighbor_coords(mask: NDArray[np.bool_], y: int, x: int) -> list[Coord]:
    coords: list[Coord] = []
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            ny, nx = y + dy, x + dx
            if 0 <= ny < mask.shape[0] and 0 <= nx < mask.shape[1] and mask[ny, nx]:
                coords.append((ny, nx))
    return coords


def _bresenham(y0: int, x0: int, y1: int, x1: int) -> list[Coord]:
    coords: list[Coord] = []
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        coords.append((y, x))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy
    return coords


def straighten_segments(skeleton: NDArray[np.bool_]) -> NDArray[np.bool_]:
    """Straighten skeleton segments between articulation points and endpoints."""
    h, w = skeleton.shape
    degrees = np.zeros_like(skeleton, dtype=np.uint8)
    ys, xs = np.nonzero(skeleton)
    for y, x in zip(ys, xs):
        degrees[y, x] = len(_neighbor_coords(skeleton, y, x))

    nodes = {(y, x) for y, x in zip(ys, xs) if degrees[y, x] != 2}
    visited_edges: set[frozenset[Coord]] = set()
    segments: list[list[Coord]] = []

    for node in nodes:
        y, x = node
        for nbr in _neighbor_coords(skeleton, y, x):
            edge = frozenset((node, nbr))
            if edge in visited_edges:
                continue
            path = [node]
            prev = node
            curr = nbr
            while True:
                visited_edges.add(frozenset((prev, curr)))
                path.append(curr)
                if curr in nodes:
                    break
                # follow through degree-2 pixels
                nbors = _neighbor_coords(skeleton, curr[0], curr[1])
                nxt = next(p for p in nbors if p != prev)
                prev, curr = curr, nxt
            segments.append(path)

    # Add isolated pixels (no nodes found, e.g., single-point skeleton)
    if not segments and len(ys) > 0:
        segments.append([(ys[0], xs[0])])

    new_skel = np.zeros_like(skeleton, dtype=bool)
    for seg in segments:
        pts = np.array([(y, x) for y, x in seg], dtype=float)
        if pts.shape[0] == 1:
            y, x = int(round(pts[0, 0])), int(round(pts[0, 1]))
            new_skel[y, x] = True
            continue
        centroid = pts.mean(axis=0)
        centered = pts - centroid
        cov = centered.T @ centered
        # principal direction (largest eigenvalue)
        eigvals, eigvecs = np.linalg.eigh(cov)
        direction = eigvecs[:, np.argmax(eigvals)]
        direction = direction / (np.linalg.norm(direction) + 1e-8)

        start = pts[0]
        end = pts[-1]
        for pt in (start, end):
            proj_len = np.dot(pt - centroid, direction)
            pt[:] = centroid + proj_len * direction

        y0, x0 = int(round(start[0])), int(round(start[1]))
        y1, x1 = int(round(end[0])), int(round(end[1]))
        for py, px in _bresenham(y0, x0, y1, x1):
            if 0 <= py < h and 0 <= px < w:
                new_skel[py, px] = True

    return new_skel


def resolve_map_path(config_path: Optional[str]) -> Path:
    """Resolve the map path using the mapping configuration or an override."""
    default_cfg: Optional[Path] = None
    # 1) Try installed package via ament index
    try:
        default_cfg = default_config_path("mapping_pkg", "config.py")
    except Exception:
        default_cfg = None

    # 2) Try installed share directory in the current workspace
    share_cfg = WORKSPACE_SHARE / "config" / "config.py"
    if default_cfg is None and share_cfg.exists():
        default_cfg = share_cfg

    # 3) Try the local source tree config
    local_cfg = (HERE.parents[1] / "config" / "config.py").resolve()
    if default_cfg is None and local_cfg.exists():
        default_cfg = local_cfg

    if default_cfg is None:
        raise FileNotFoundError(
            "Could not locate mapping_pkg config.py; pass --config to specify a path."
        )

    cfg, resolved_cfg = load_config(config_path, default_cfg)
    map_cfg = cfg.get("map_saving", {})
    raw_path = map_cfg.get("path", "maps/latest_map.pkl")
    candidate = Path(resolve_relative_path(raw_path, resolved_cfg))

    # Fall back to the installed package maps directory.
    if not candidate.exists() and WORKSPACE_SHARE.exists():
        share_candidate = WORKSPACE_SHARE / "maps" / Path(raw_path).name
        if share_candidate.exists():
            return share_candidate

    return candidate


def occupancy_grid_to_numpy(msg) -> np.ndarray:
    data = np.array(msg.data, dtype=np.int16)
    expected = msg.info.width * msg.info.height
    if expected <= 0:
        raise ValueError("Map message has invalid dimensions")
    if data.size != expected:
        data = data[:expected]
    return data.reshape((msg.info.height, msg.info.width))


def negate_occupancy(grid: np.ndarray) -> np.ndarray:
    """
    Negate occupancy values while keeping unknown cells as -1.

    Useful if the stored map encodes obstacles with negative values.
    """
    inverted = -grid
    inverted[grid < 0] = -1
    return inverted


def crop_to_occupied(
    grid: np.ndarray, occ_thresh: int,
) -> tuple[np.ndarray, Optional[tuple[int, int, int, int]]]:
    """
    Crop to the smallest axis-aligned rectangle containing occupied cells (>= occ_thresh).

    Returns (cropped_grid, (xmin, xmax, ymin, ymax)) or (grid, None) if no occupied cells found.
    """
    occ_mask = grid >= occ_thresh
    ys, xs = np.nonzero(occ_mask)
    if len(xs) == 0:
        return grid, None
    xmin, xmax = xs.min(), xs.max()
    ymin, ymax = ys.min(), ys.max()
    cropped = grid[ymin:ymax + 1, xmin:xmax + 1]
    return cropped, (xmin, xmax, ymin, ymax)


def infer_free_negative(grid: np.ndarray) -> bool:
    """Infer negative free space when the median known cell is negative."""
    known_vals = grid[grid != -1]
    if known_vals.size == 0:
        return False
    return np.median(known_vals) < 0.0


def build_free_mask(grid: np.ndarray, occ_thresh: int, free_negative: bool) -> np.ndarray:
    """
    Return a mask of known free cells.

    With free_negative set, use large negative values for free space.
    Otherwise, uses the conventional 0 free, 100 occupied.
    """
    known = grid != -1
    if free_negative:
        return known & (grid <= -occ_thresh)
    return known & (grid >= 0) & (grid < occ_thresh)


def plot_map(
    grid: np.ndarray, map_path: Path, resolution: float, skeleton: Optional[np.ndarray] = None,
):
    vmin = float(grid.min()) if grid.size else -1.0
    vmax = float(grid.max()) if grid.size else 100.0
    if vmin == vmax:
        vmin, vmax = vmin - 1.0, vmax + 1.0

    plt.figure()
    plt.imshow(grid, origin="lower", cmap="gray", interpolation="nearest", vmin=vmin, vmax=vmax)
    if skeleton is not None:
        overlay = np.ma.masked_where(~skeleton, skeleton)
        plt.imshow(overlay, origin="lower", cmap="autumn", interpolation="nearest", alpha=0.8)
    plt.title(f"{map_path.name}  ({grid.shape[1]}x{grid.shape[0]} cells @ {resolution:.3f} m)")
    plt.xlabel("x (cells)")
    plt.ylabel("y (cells)")
    cbar = plt.colorbar(label="Occupancy value (negated if --negate)")
    cbar.ax.tick_params(labelsize=8)
    plt.tight_layout()
    plt.show()


def main():
    parser = argparse.ArgumentParser(description="Display the latest saved map from mapping_pkg.")
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="Path to mapping config (.py). Defaults to mapping_pkg/config/config.py",
    )
    parser.add_argument(
        "--map-path",
        type=str,
        default=None,
        help="Override map pickle path. Defaults to map_saving.path from the config.",
    )
    parser.add_argument(
        "--upsample",
        type=int,
        default=1,
        help="Upsample factor for the loaded map (e.g., 2 doubles resolution).",
    )
    parser.add_argument(
        "--frame-id",
        type=str,
        default="map",
        help="Frame id to set on the loaded OccupancyGrid message.",
    )
    parser.add_argument(
        "--occ-thresh",
        type=int,
        default=50,
        help=(
            "Occupancy threshold; cells below this (and >=0) "
            "are treated as free for skeletonization."
        ),
    )
    parser.add_argument(
        "--skeleton",
        action="store_true",
        help="Compute and overlay a skeleton of the free space.",
    )
    parser.add_argument(
        "--negate",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Negate occupancy values (keeps unknown as -1). Use --no-negate to disable.",
    )
    parser.add_argument(
        "--crop",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Crop to the bounding box of occupied cells before visualization.",
    )
    parser.add_argument(
        "--free-negative",
        action=argparse.BooleanOptionalAction,
        default=None,
        help=(
            "Treat free cells as negative values (auto-detected by default). "
            "Use --free-positive to force conventional 0 free / 100 occupied."
        ),
    )
    parser.add_argument(
        "--straighten",
        action="store_true",
        help="Straighten skeleton segments between articulation points/endpoints.",
    )
    args = parser.parse_args()

    map_path = (
        Path(args.map_path).expanduser().resolve()
        if args.map_path else resolve_map_path(args.config)
    )
    if not map_path.exists():
        raise SystemExit(f"Map file not found: {map_path}")

    msg = load_pickle_map(map_path, frame_id=args.frame_id, upsample_factor=args.upsample)
    grid = occupancy_grid_to_numpy(msg)
    if args.negate:
        grid = negate_occupancy(grid)

    bbox = None
    if args.crop:
        grid, bbox = crop_to_occupied(grid, args.occ_thresh)
        if bbox is not None:
            xmin, xmax, ymin, ymax = bbox
            print(
                f"Cropped to occupied bbox x:[{xmin},{xmax}] y:[{ymin},{ymax}] "
                f"-> {grid.shape[1]}x{grid.shape[0]}"
            )

    free_negative = args.free_negative
    if free_negative is None:
        free_negative = infer_free_negative(grid)
    print(f"Free-as-negative: {free_negative}")

    skeleton_mask = None
    if args.skeleton:
        free_mask = build_free_mask(grid, args.occ_thresh, free_negative=free_negative)
        skeleton_mask = zhang_suen_thinning(free_mask)
        if args.straighten:
            skeleton_mask = straighten_segments(skeleton_mask)
    print(f"Loaded map from {map_path}")
    print(
        f"Map size: {grid.shape[1]}x{grid.shape[0]} cells, resolution {msg.info.resolution:.3f} m"
    )
    plot_map(grid, map_path, msg.info.resolution, skeleton=skeleton_mask)


if __name__ == "__main__":
    main()

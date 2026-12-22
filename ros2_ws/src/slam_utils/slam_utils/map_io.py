"""Read and atomically write data-only, axis-aligned occupancy maps."""

from hashlib import sha256
import math
import operator
import os
from pathlib import Path
import pickle
import pickletools
from tempfile import NamedTemporaryFile

import numpy as np
from nav_msgs.msg import OccupancyGrid

from .types import MapMeta


MAX_MAP_CELLS = 4_000_000
# Valid cells need at most five bytes each, plus collection and metadata overhead.
MAX_MAP_BYTES = 6 * MAX_MAP_CELLS + 64 * 1024
_MAP_DATA_OPS = {
    "PROTO", "FRAME", "MARK", "STOP",
    "EMPTY_DICT", "DICT", "SETITEM", "SETITEMS",
    "EMPTY_LIST", "LIST", "APPEND", "APPENDS",
    "EMPTY_TUPLE", "TUPLE", "TUPLE1", "TUPLE2", "TUPLE3",
    "UNICODE", "BINUNICODE", "SHORT_BINUNICODE", "BINUNICODE8",
    "INT", "BININT", "BININT1", "BININT2", "LONG", "LONG1", "LONG4",
    "FLOAT", "BINFLOAT", "NONE", "NEWTRUE", "NEWFALSE",
    "MEMOIZE", "PUT", "BINPUT", "LONG_BINPUT", "GET", "BINGET", "LONG_BINGET",
}
_MAP_MEMO_WRITES = {"PUT", "BINPUT", "LONG_BINPUT"}


def _validated_cells(width, height, resolution, origin, data):
    if width <= 0 or height <= 0 or width * height > MAX_MAP_CELLS:
        raise ValueError("Map dimensions are invalid or exceed the cell limit")
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Map resolution must be finite and positive")
    if len(origin) != 7 or not all(math.isfinite(value) for value in origin):
        raise ValueError("Map origin must be a finite position and quaternion")
    qw, qx, qy, qz = origin[3:]
    if not math.isclose(math.hypot(qw, qx, qy, qz), 1.0, abs_tol=1e-6):
        raise ValueError("Map origin quaternion must be normalized")
    if math.hypot(qx, qy, qz) > 1e-6:
        raise ValueError("Rotated map origins are unsupported")
    cells = np.asarray(data)
    if cells.shape != (width * height,) or not np.issubdtype(cells.dtype, np.integer):
        raise ValueError("Map must contain exactly width × height integer cells")
    if np.any((cells < -1) | (cells > 100)):
        raise ValueError("Occupancy values must be in [-1, 100]")
    return cells.astype(np.int8, copy=False)


def load_pickle_map(map_path: Path, frame_id: str, upsample_factor: int = 1) -> OccupancyGrid:
    """Load a data-only mapping_pkg pickle and optionally upsample its validated cells."""
    map_path = Path(map_path).expanduser().resolve()
    with map_path.open("rb") as stream:
        encoded = stream.read(MAX_MAP_BYTES + 1)
    if len(encoded) > MAX_MAP_BYTES:
        raise ValueError("Map file exceeds the size limit")
    # Saved maps use only primitive values and containers. Check the bytes
    # before deserializing to prevent imports, constructors, or function calls.
    for opcode, argument, _ in pickletools.genops(encoded):
        if opcode.name not in _MAP_DATA_OPS:
            raise ValueError(f"Unsupported map pickle instruction: {opcode.name}")
        if opcode.name in _MAP_MEMO_WRITES and not 0 <= argument < len(encoded):
            raise ValueError("Map pickle memo index exceeds the file size")
    payload = pickle.loads(encoded)

    info = payload["info"]
    width, height = operator.index(info["width"]), operator.index(info["height"])
    resolution = float(info["resolution"])
    origin = tuple(float(value) for value in info["origin"])
    cells = _validated_cells(width, height, resolution, origin, payload["data"])
    factor = operator.index(upsample_factor)
    if factor < 1 or width * height * factor**2 > MAX_MAP_CELLS:
        raise ValueError("Invalid map upsample factor or cell limit exceeded")
    if factor > 1:
        cells = cells.reshape(height, width).repeat(factor, axis=0).repeat(factor, axis=1)

    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    msg.info.resolution = resolution / factor
    msg.info.width = width * factor
    msg.info.height = height * factor
    p, q = msg.info.origin.position, msg.info.origin.orientation
    p.x, p.y, p.z, q.w, q.x, q.y, q.z = origin
    msg.data = cells.ravel().tolist()
    return msg


def save_pickle_map(msg: OccupancyGrid, output_path: Path):
    """Validate and replace a saved map only after the new file is complete."""
    meta = map_meta_from_msg(msg)
    cells = _validated_cells(meta.width, meta.height, meta.resolution, meta.origin, msg.data)
    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "info": {
            "resolution": meta.resolution,
            "width": meta.width,
            "height": meta.height,
            "origin": meta.origin,
        },
        "data": cells.tolist(),
    }

    with NamedTemporaryFile(dir=output_path.parent, prefix=f".{output_path.name}.", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            pickle.dump(payload, stream, protocol=pickle.HIGHEST_PROTOCOL)
            stream.flush()
            os.fsync(stream.fileno())
            stream.close()
            os.replace(temporary, output_path)
        finally:
            temporary.unlink(missing_ok=True)


def map_fingerprint(msg: OccupancyGrid) -> str:
    """Identify a map by geometry, frame and cells, independent of publication time."""
    if not msg.header.frame_id:
        raise ValueError("Map frame is required")
    meta = map_meta_from_msg(msg)
    cells = _validated_cells(meta.width, meta.height, meta.resolution, meta.origin, msg.data)
    return sha256(repr((msg.header.frame_id, meta)).encode() + b"\0" + cells.tobytes()).hexdigest()


def map_meta_from_msg(msg: OccupancyGrid) -> MapMeta:
    """Build a compact MapMeta from an OccupancyGrid message."""
    p, q = msg.info.origin.position, msg.info.origin.orientation
    return MapMeta(
        resolution=float(msg.info.resolution),
        width=int(msg.info.width),
        height=int(msg.info.height),
        origin=(p.x, p.y, p.z, q.w, q.x, q.y, q.z),
    )


__all__ = ["load_pickle_map", "save_pickle_map", "map_fingerprint", "map_meta_from_msg"]

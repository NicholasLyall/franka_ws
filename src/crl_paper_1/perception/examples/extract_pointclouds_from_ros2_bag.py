#!/usr/bin/env python3
"""
Extract PointCloud2 frames from a ROS 2 bag2 (.db3) using the **rosbags** library (pure Python),
and save each cloud as a binary little-endian .ply with color if available.

Why this version:
- Your working scripts use `rosbags.rosbag2.Reader` + `typestore.deserialize_cdr(...)`.
- In your venv, `rosbag2_py` is not available (ModuleNotFoundError), so this matches your environment.

NO catch-all exception handling:
- If anything is wrong (missing deps, wrong bag, weird field layout), it will crash with a traceback.

Requirements:
  pip install rosbags numpy

Examples:
  python extract_pointclouds_from_ros2_bag.py bag.db3 --list-topics
  python extract_pointclouds_from_ros2_bag.py bag.db3 --topic /k4a/points2 --out out_ply --max 10
  python extract_pointclouds_from_ros2_bag.py bag.db3 --topic /k4a/points2 --out out_ply --every 5
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


# ROS PointField datatype constants (sensor_msgs/msg/PointField)
_DATATYPE_TO_NP = {
    1: np.int8,    # INT8
    2: np.uint8,   # UINT8
    3: np.int16,   # INT16
    4: np.uint16,  # UINT16
    5: np.int32,   # INT32
    6: np.uint32,  # UINT32
    7: np.float32, # FLOAT32
    8: np.float64, # FLOAT64
}


def _pick_store(ros2_distro: str) -> Stores:
    d = ros2_distro.lower()
    if d == "foxy":
        return Stores.ROS2_FOXY
    if d == "galactic":
        return Stores.ROS2_GALACTIC
    if d == "humble":
        return Stores.ROS2_HUMBLE
    if d == "iron":
        return Stores.ROS2_IRON
    if d == "jazzy":
        return Stores.ROS2_JAZZY
    return Stores.ROS2_HUMBLE


def list_topics(bag_path: Path) -> None:
    with Reader(str(bag_path)) as reader:
        for conn in reader.connections:
            print(f"{conn.topic}\t{conn.msgtype}")


def _make_point_dtype(msg) -> np.dtype:
    """
    Build a numpy dtype that matches PointCloud2 point_step with correct field offsets.
    This lets us do np.frombuffer(msg.data, dtype=dtype) and get a structured array.
    """
    names: List[str] = []
    formats: List[np.dtype] = []
    offsets: List[int] = []

    for f in msg.fields:
        name = f.name
        offset = int(f.offset)
        datatype = int(f.datatype)
        count = int(f.count)

        if datatype not in _DATATYPE_TO_NP:
            raise RuntimeError(f"Unknown PointField datatype={datatype} for field '{name}'")

        base = np.dtype(_DATATYPE_TO_NP[datatype]).newbyteorder("<")
        dt = base if count == 1 else np.dtype((base, (count,)))
        names.append(name)
        formats.append(dt)
        offsets.append(offset)

    return np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": int(msg.point_step)})


def _structured_points(msg) -> np.ndarray:
    """
    Return structured array of points, length = width*height, handling padded rows if needed.
    """
    npts = int(msg.width) * int(msg.height)
    dtype = _make_point_dtype(msg)

    data = msg.data
    point_step = int(msg.point_step)
    row_step = int(msg.row_step)
    width = int(msg.width)
    height = int(msg.height)

    if row_step == width * point_step:
        return np.frombuffer(data, dtype=dtype, count=npts)

    # Row padding exists: slice each row
    rows = []
    buf = memoryview(data)
    for r in range(height):
        start = r * row_step
        stop = start + width * point_step
        rows.append(np.frombuffer(buf[start:stop], dtype=dtype, count=width))
    return np.concatenate(rows, axis=0)


def _extract_xyz_rgb(msg) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """
    Extract xyz (Nx3 float32) and optional rgb (Nx3 uint8) from a PointCloud2 message.

    Supports:
      - x,y,z (float32/float64)
      - packed rgb/rgba (float32 or uint32)
      - separate r,g,b fields
    Filters NaNs in xyz.
    """
    pts = _structured_points(msg)
    field_names = set(pts.dtype.names or [])

    for req in ("x", "y", "z"):
        if req not in field_names:
            raise RuntimeError(f"PointCloud2 missing required field '{req}'. Fields: {sorted(field_names)}")

    x = pts["x"].astype(np.float32, copy=False)
    y = pts["y"].astype(np.float32, copy=False)
    z = pts["z"].astype(np.float32, copy=False)

    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    xyz = np.column_stack([x[valid], y[valid], z[valid]]).astype(np.float32, copy=False)

    # Separate channels
    if {"r", "g", "b"}.issubset(field_names):
        r = pts["r"][valid].astype(np.int32, copy=False)
        g = pts["g"][valid].astype(np.int32, copy=False)
        b = pts["b"][valid].astype(np.int32, copy=False)
        rgb = np.column_stack([
            np.clip(r, 0, 255).astype(np.uint8),
            np.clip(g, 0, 255).astype(np.uint8),
            np.clip(b, 0, 255).astype(np.uint8),
        ])
        return xyz, rgb

    # Packed rgb/rgba
    packed_name = "rgb" if "rgb" in field_names else ("rgba" if "rgba" in field_names else None)
    if packed_name is not None:
        v = pts[packed_name][valid]
        if np.issubdtype(v.dtype, np.floating):
            u = v.astype(np.float32, copy=False).view(np.uint32)
        else:
            u = v.astype(np.uint32, copy=False)

        r = ((u >> 16) & 0xFF).astype(np.uint8)
        g = ((u >> 8) & 0xFF).astype(np.uint8)
        b = (u & 0xFF).astype(np.uint8)
        rgb = np.column_stack([r, g, b])
        return xyz, rgb

    return xyz, None


def _write_ply_binary(path: Path, xyz: np.ndarray, rgb: Optional[np.ndarray]) -> None:
    """
    Write binary little-endian PLY without external deps.
    """
    n = int(xyz.shape[0])
    if rgb is None:
        verts = np.empty(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        verts["x"] = xyz[:, 0]
        verts["y"] = xyz[:, 1]
        verts["z"] = xyz[:, 2]
        header = "\n".join([
            "ply",
            "format binary_little_endian 1.0",
            f"element vertex {n}",
            "property float x",
            "property float y",
            "property float z",
            "end_header\n",
        ]).encode("ascii")
    else:
        if rgb.shape[0] != n:
            raise RuntimeError(f"xyz/rgb length mismatch: {n} vs {rgb.shape[0]}")
        verts = np.empty(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                   ("red", "u1"), ("green", "u1"), ("blue", "u1")])
        verts["x"] = xyz[:, 0]
        verts["y"] = xyz[:, 1]
        verts["z"] = xyz[:, 2]
        verts["red"] = rgb[:, 0]
        verts["green"] = rgb[:, 1]
        verts["blue"] = rgb[:, 2]
        header = "\n".join([
            "ply",
            "format binary_little_endian 1.0",
            f"element vertex {n}",
            "property float x",
            "property float y",
            "property float z",
            "property uchar red",
            "property uchar green",
            "property uchar blue",
            "end_header\n",
        ]).encode("ascii")

    with open(path, "wb") as f:
        f.write(header)
        f.write(verts.tobytes(order="C"))


def main() -> None:
    ap = argparse.ArgumentParser(description="Extract PointCloud2 frames from ROS2 bag (.db3) to binary PLY.")
    ap.add_argument("bag", type=str, help="Path to bag directory or sqlite .db3 file.")
    ap.add_argument("--topic", type=str, default=None, help="PointCloud2 topic to extract.")
    ap.add_argument("--out", type=str, default="out_ply", help="Output directory.")
    ap.add_argument("--list-topics", action="store_true", help="List topics and exit.")
    ap.add_argument("--max", type=int, default=0, help="Max number of clouds to write (0 = no limit).")
    ap.add_argument("--every", type=int, default=1, help="Write every Nth cloud (default 1 = all).")
    ap.add_argument("--start", type=float, default=None, help="Start time (s) rel. first message on this topic.")
    ap.add_argument("--end", type=float, default=None, help="End time (s) rel. first message on this topic.")
    ap.add_argument("--ros2-distro", type=str, default="humble",
                    help="TypeStore selection (foxy/galactic/humble/iron/jazzy).")
    args = ap.parse_args()

    bag_path = Path(args.bag).expanduser().resolve()
    if not bag_path.exists():
        raise FileNotFoundError(str(bag_path))

    if args.list_topics:
        list_topics(bag_path)
        return

    if args.topic is None:
        raise ValueError("Missing --topic. Use --list-topics to inspect the bag.")

    store = _pick_store(args.ros2_distro)
    typestore = get_typestore(store)

    out_dir = Path(args.out).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    with Reader(str(bag_path)) as reader:
        available: Dict[str, str] = {c.topic: c.msgtype for c in reader.connections}
        if args.topic not in available:
            avail_str = "\n".join([f"  {t} [{mt}]" for t, mt in available.items()])
            raise RuntimeError(f"Topic '{args.topic}' not found in bag.\nAvailable topics:\n{avail_str}")

        msgtype = available[args.topic]
        if msgtype not in ("sensor_msgs/msg/PointCloud2", "sensor_msgs/PointCloud2"):
            raise RuntimeError(f"Topic {args.topic} is {msgtype}, not PointCloud2.")

        seen = 0
        written = 0
        t0_ns: Optional[int] = None

        for conn, t_ns, raw in reader.messages():
            if conn.topic != args.topic:
                continue

            if t0_ns is None:
                t0_ns = int(t_ns)

            rel_s = (int(t_ns) - int(t0_ns)) / 1e9
            if args.start is not None and rel_s < args.start:
                continue
            if args.end is not None and rel_s > args.end:
                break

            seen += 1
            if args.every > 1 and ((seen - 1) % args.every) != 0:
                continue

            msg = typestore.deserialize_cdr(raw, conn.msgtype)

            xyz, rgb = _extract_xyz_rgb(msg)

            out_path = out_dir / f"cloud_{seen:06d}_t{rel_s:.3f}.ply"
            _write_ply_binary(out_path, xyz, rgb)

            written += 1
            print(f"Wrote {out_path}  points={xyz.shape[0]}  color={'yes' if rgb is not None else 'no'}")

            if args.max and written >= args.max:
                break


if __name__ == "__main__":
    main()

"""
Extract images from ROS2 bag2 (.db3) using rosbags (compatible with rosbags>=0.11).

Key change vs older scripts:
- rosbags 0.11 removed rosbags.serde.deserialize_cdr import.
- Use a TypeStore and call typestore.deserialize_cdr(...) instead.

Depth saving:
- 16UC1 -> uint16 PNG
- 32FC1 -> by default converts meters->millimeters and saves uint16 PNG (configurable)
- optional: save raw float32 as .npy

Examples:
  python extract_images_from_bag.py bag.db3 --list-topics

  python extract_images_from_bag.py bag.db3 --topic /k4a/rgb/image_raw --output out/rgb --max 1

  python extract_images_from_bag.py bag.db3 --topic /k4a/depth_to_rgb/image_raw --output out/depth_to_rgb --max 1

  python extract_images_from_bag.py bag.db3 --topic /k4a/depth_to_rgb/image_raw --output out/depth_to_rgb --max 1 --depth-format npy

Requirements:
  pip install rosbags opencv-python numpy
"""

import argparse
from pathlib import Path
import cv2
import numpy as np
from typing import Optional, Literal

DepthFormat = Literal["png_mm16", "png_raw", "npy"]


def ros_image_to_numpy(msg) -> tuple[np.ndarray, str]:
    height = msg.height
    width = msg.width
    encoding = msg.encoding

    dtype_map = {
        "mono8": np.uint8,
        "bgr8": np.uint8,
        "rgb8": np.uint8,
        "bgra8": np.uint8,
        "16UC1": np.uint16,
        "32FC1": np.float32,
    }
    if encoding not in dtype_map:
        raise ValueError(f"Unsupported encoding: {encoding}")

    dtype = dtype_map[encoding]

    if encoding == "mono8":
        image = np.frombuffer(msg.data, dtype=dtype).reshape(height, width)
        return image, encoding
    elif encoding in ["bgr8", "rgb8"]:
        image = np.frombuffer(msg.data, dtype=dtype).reshape(height, width, 3)
        if encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image, "bgr8"
    elif encoding == "bgra8":
        image = np.frombuffer(msg.data, dtype=dtype).reshape(height, width, 4)
        image = image[:, :, :3]  # drop alpha, assuming BGRA order
        return image, "bgr8"
    elif encoding in ["16UC1", "32FC1"]:
        image = np.frombuffer(msg.data, dtype=dtype).reshape(height, width)
        return image, encoding
    else:
        raise ValueError(f"Encoding {encoding} not implemented")


def save_image_auto(
    image: np.ndarray,
    encoding: str,
    out_path_stem: Path,
    depth_format: DepthFormat,
    depth_m_to_mm: float,
) -> Path:
    """Return the actual saved path."""
    if encoding in ["bgr8", "rgb8", "mono8"]:
        out = out_path_stem.with_suffix(".jpg")
        cv2.imwrite(str(out), image)
        return out

    if encoding not in ["16UC1", "32FC1"]:
        raise ValueError(f"Unsupported encoding for save: {encoding}")

    if depth_format == "npy":
        out = out_path_stem.with_suffix(".npy")
        np.save(str(out), image.astype(np.float32))
        return out

    if depth_format == "png_raw":
        if encoding == "32FC1":
            raise ValueError("png_raw not supported for 32FC1. Use png_mm16 or npy.")
        out = out_path_stem.with_suffix(".png")
        cv2.imwrite(str(out), image)
        return out

    # png_mm16
    out = out_path_stem.with_suffix(".png")
    if encoding == "16UC1":
        cv2.imwrite(str(out), image)
        return out

    # 32FC1: convert meters->mm for uint16 PNG
    depth_mm = np.clip(image * float(depth_m_to_mm), 0, 65535).astype(np.uint16)
    cv2.imwrite(str(out), depth_mm)
    return out


def extract_images_from_bag(
    bag_path: str,
    topic: str,
    output_dir: str,
    max_images: Optional[int] = None,
    skip_frames: int = 0,
    start_time: Optional[float] = None,
    end_time: Optional[float] = None,
    depth_format: DepthFormat = "png_mm16",
    depth_m_to_mm: float = 1000.0,
    ros2_distro: str = "humble",
):
    try:
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import Stores, get_typestore
    except ImportError as e:
        print("Error: rosbags library not found or failed to import")
        print(f"Detailed error: {e}")
        print("Install with: pip install rosbags")
        return

    stores_by_name = {
        "foxy": Stores.ROS2_FOXY,
        "galactic": Stores.ROS2_GALACTIC,
        "humble": Stores.ROS2_HUMBLE,
        "iron": Stores.ROS2_IRON,
        "jazzy": Stores.ROS2_JAZZY,
    }
    store = stores_by_name.get(ros2_distro.lower(), Stores.ROS2_HUMBLE)
    typestore = get_typestore(store)

    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)

    print(f"Opening bag: {bag_path}")
    print(f"Extracting topic: {topic}")
    print(f"Output directory: {output_dir}")
    print(f"Depth format: {depth_format} (32FC1 meters->mm factor: {depth_m_to_mm})")
    print(f"TypeStore: {store}")

    with Reader(bag_path) as reader:
        available_topics = {conn.topic: conn.msgtype for conn in reader.connections}
        if topic not in available_topics:
            print(f"\nError: Topic '{topic}' not found in bag!")
            print("\nAvailable topics:")
            for t, msgtype in available_topics.items():
                print(f"  {t} [{msgtype}]")
            return

        print(f"Message type: {available_topics[topic]}")

        image_count = 0
        frame_count = 0
        bag_start_time = None

        for connection, timestamp, rawdata in reader.messages():
            if connection.topic != topic:
                continue

            if bag_start_time is None:
                bag_start_time = timestamp

            rel_time = (timestamp - bag_start_time) / 1e9

            if start_time is not None and rel_time < start_time:
                continue
            if end_time is not None and rel_time > end_time:
                break

            frame_count += 1
            if skip_frames > 0 and (frame_count - 1) % (skip_frames + 1) != 0:
                continue

            try:
                # ROS2 bag2 uses CDR
                msg = typestore.deserialize_cdr(rawdata, connection.msgtype)

                image, encoding = ros_image_to_numpy(msg)

                stem = f"frame_{image_count:06d}_t{rel_time:.3f}"
                out_stem = output_path / stem

                saved_path = save_image_auto(
                    image=image,
                    encoding=encoding,
                    out_path_stem=out_stem,
                    depth_format=depth_format,
                    depth_m_to_mm=depth_m_to_mm,
                )

                if encoding in ["16UC1", "32FC1"] and image_count < 3:
                    mn = float(np.nanmin(image))
                    mx = float(np.nanmax(image))
                    print(f"\nSample depth stats ({saved_path.name}): dtype={image.dtype}, min={mn:.6g}, max={mx:.6g}")

                image_count += 1
                print(f"Saved: {saved_path.name} (enc={encoding}, t={rel_time:.3f}s)", end="\r")

                if max_images is not None and image_count >= max_images:
                    break

            except Exception as e:
                print(f"\nWarning: Failed to process frame {frame_count}: {e}")
                continue

    print("\n\nExtraction complete!")
    print(f"Total frames in topic: {frame_count}")
    print(f"Images saved: {image_count}")
    print(f"Output directory: {output_path.absolute()}")


def list_topics(bag_path: str):
    from rosbags.rosbag2 import Reader
    print(f"\nTopics in {bag_path}:\n")
    with Reader(bag_path) as reader:
        for conn in reader.connections:
            print(f"  {conn.topic} [{conn.msgtype}]")


def main():
    parser = argparse.ArgumentParser(description="Extract images from ROS2 bag2 (.db3) safely for RGB+depth.")
    parser.add_argument("bag", type=str, help="Path to ROS2 bag directory or sqlite db3 file")
    parser.add_argument("--topic", type=str, help="Image topic to extract")
    parser.add_argument("--output", type=str, default="extracted_images", help="Output directory")
    parser.add_argument("--max", type=int, default=None, help="Maximum number of images")
    parser.add_argument("--skip", type=int, default=0, help="Extract every Nth frame")
    parser.add_argument("--start", type=float, default=None, help="Start time (s) rel. bag start")
    parser.add_argument("--end", type=float, default=None, help="End time (s) rel. bag start")
    parser.add_argument("--list-topics", action="store_true", help="List topics and exit")

    parser.add_argument(
        "--depth-format",
        type=str,
        default="png_mm16",
        choices=["png_mm16", "png_raw", "npy"],
        help="How to save depth (default: png_mm16).",
    )
    parser.add_argument(
        "--depth-m-to-mm",
        type=float,
        default=1000.0,
        help="Meters->millimeters scale used when encoding is 32FC1 and depth-format=png_mm16.",
    )
    parser.add_argument(
        "--ros2-distro",
        type=str,
        default="humble",
        help="TypeStore selection for rosbags typesys (foxy/galactic/humble/iron/jazzy).",
    )

    args = parser.parse_args()

    if args.list_topics:
        list_topics(args.bag)
        return

    if not args.topic:
        raise SystemExit("Error: --topic is required unless --list-topics is used.")

    extract_images_from_bag(
        bag_path=args.bag,
        topic=args.topic,
        output_dir=args.output,
        max_images=args.max,
        skip_frames=args.skip,
        start_time=args.start,
        end_time=args.end,
        depth_format=args.depth_format,
        depth_m_to_mm=args.depth_m_to_mm,
        ros2_distro=args.ros2_distro,
    )


if __name__ == "__main__":
    main()

"""ROS 2 bag (.db3 / .mcap) to standardized 8-column trajectory CSV adapter.

Aligned with the Group G14 integrated ROS 2 Foxy architecture:
  - Member 1 (Sudem):  /ground_truth/odom (world->base_footprint), /odom (raw wheel_measurement)
  - Member 2 (Azra):   /odometry/filtered (EKF/UKF) + odom->base_footprint TF
  - Member 3 (Zeynep): slam_toolbox (async_slam_toolbox_node) publishing map->odom TF

Because `slam_toolbox` publishes `map -> odom` on `/tf` rather than a dedicated
`/slam/odom` topic, this adapter reconstructs the global SLAM trajectory by
composing `T_map_base(t) = T_map_odom(t) @ T_odom_base(t)` directly from `/tf`
(using the latest available `map -> odom` transform at each `odom -> base_footprint` stamp).
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from .preprocess import TrajectoryData, pose_to_se2, save_trajectory_csv, se2_to_pose, wrap_angle

DEFAULT_TOPIC_MAP = {
    "gt": "/ground_truth/odom",
    "odom": "/odom",
    "ekf": "/odometry/filtered",
    "ukf": "/odometry/filtered_ukf",
    "slam": "/slam/odom",
}


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion (x, y, z, w) to planar yaw angle in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return float(math.atan2(siny_cosp, cosy_cosp))


def compose_tf_chain_se2(
    map_to_odom_samples: List[Tuple[float, float, float, float]],
    odom_to_base_samples: List[Tuple[float, float, float, float]],
) -> TrajectoryData:
    """Compose `map -> odom` and `odom -> base_footprint` TF streams into `map -> base_footprint`.

    Each input list contains tuples of `(timestamp_sec, x, y, yaw)`.
    For every `odom -> base_footprint` sample at time `t`, uses the most recent
    `map -> odom` transform with timestamp <= t (or the earliest if t precedes it),
    matching ROS 2 TF2's step-hold semantics for low-rate SLAM correction transforms.
    """
    if not odom_to_base_samples:
        raise ValueError("No odom -> base_footprint TF samples available.")

    odom_arr = np.asarray(odom_to_base_samples, dtype=np.float64)
    odom_arr = odom_arr[np.argsort(odom_arr[:, 0])]

    if not map_to_odom_samples:
        # Fallback: identity map -> odom if SLAM TF was not recorded
        m2o_arr = np.array([[odom_arr[0, 0], 0.0, 0.0, 0.0]], dtype=np.float64)
    else:
        m2o_arr = np.asarray(map_to_odom_samples, dtype=np.float64)
        m2o_arr = m2o_arr[np.argsort(m2o_arr[:, 0])]

    m2o_times = m2o_arr[:, 0]
    n = len(odom_arr)
    poses = np.zeros((n, 3), dtype=np.float64)

    for k in range(n):
        t = odom_arr[k, 0]
        idx = int(np.searchsorted(m2o_times, t, side="right")) - 1
        idx = max(0, min(idx, len(m2o_arr) - 1))

        t_m2o = pose_to_se2(m2o_arr[idx, 1], m2o_arr[idx, 2], m2o_arr[idx, 3])
        t_o2b = pose_to_se2(odom_arr[k, 1], odom_arr[k, 2], odom_arr[k, 3])
        x, y, yaw = se2_to_pose(t_m2o @ t_o2b)
        poses[k] = [x, y, wrap_angle(yaw)]

    return TrajectoryData(
        timestamps=odom_arr[:, 0].copy(),
        poses=poses,
        covs=np.zeros((n, 4), dtype=np.float64),
    )


def _extract_pose_and_cov(msg, msgtype: str) -> Tuple[float, float, float, float, float, float, float]:
    """Extract (x, y, yaw, cov_xx, cov_xy, cov_yy, cov_yawyaw) from supported ROS 2 pose messages."""
    if msgtype in ("nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseWithCovarianceStamped"):
        pose = msg.pose.pose
        cov = msg.pose.covariance  # 6x6 row-major flattened (36 elements)
        cxx = float(cov[0])
        cxy = float(cov[1])
        cyy = float(cov[7])
        ctt = float(cov[35])
    elif msgtype == "geometry_msgs/msg/PoseStamped":
        pose = msg.pose
        cxx = cxy = cyy = ctt = 0.0
    else:
        raise ValueError(f"Unsupported ROS 2 message type: {msgtype}")

    x = float(pose.position.x)
    y = float(pose.position.y)
    q = pose.orientation
    yaw = quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
    return x, y, yaw, cxx, cxy, cyy, ctt


def _norm_frame(frame_id: str) -> str:
    return frame_id.lstrip("/").strip()


def convert_rosbag_to_csv(
    bag_path: str | Path,
    output_dir: str | Path,
    scenario: str,
    topic_map: Optional[Dict[str, str]] = None,
    extract_slam_from_tf: bool = True,
    slam_method_key: str = "slam",
    map_frame: str = "map",
    odom_frame: str = "odom",
    base_frame: str = "base_footprint",
) -> Dict[str, Path]:
    """Export pose/odometry topics and `map -> odom -> base_footprint` TF from a ROS 2 bag.

    Parameters
    ----------
    bag_path : Path
        Path to the ROS 2 bag directory (containing metadata.yaml and .db3/.mcap files).
    output_dir : Path
        Directory where `<scenario>_<method>.csv` files will be written.
    scenario : str
        Scenario prefix (e.g. 's1', 's2', 's3', 's4').
    topic_map : dict[str, str], optional
        Mapping from method key ('gt', 'odom', 'ekf', 'ukf', 'slam') to ROS 2 topic name.
    extract_slam_from_tf : bool
        If True and `/tf` contains `map -> odom` and `odom -> base_footprint`, compose
        the global `slam_toolbox` trajectory and save as `<scenario>_<slam_method_key>.csv`.
    slam_method_key : str
        Output key for the TF-composed SLAM trajectory (e.g. 'slam' or 'slam_no_lc').
    """
    try:
        from rosbags.highlevel import AnyReader
        try:
            from rosbags.typesys import Stores, get_typestore
            _reader_kwargs = {"default_typestore": get_typestore(Stores.ROS2_FOXY)}
        except ImportError:
            _reader_kwargs = {}
    except ImportError as exc:
        raise ImportError(
            "The 'rosbags' package is required to read ROS 2 bags. "
            "Install it with: pip install rosbags"
        ) from exc

    bag_path = Path(bag_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    topics = topic_map or DEFAULT_TOPIC_MAP
    topic_to_method = {topic: method for method, topic in topics.items()}

    buffers: Dict[str, List[List[float]]] = {method: [] for method in topics}
    map_to_odom_tf: List[Tuple[float, float, float, float]] = []
    odom_to_base_tf: List[Tuple[float, float, float, float]] = []

    wanted_topics = set(topic_to_method.keys())
    if extract_slam_from_tf:
        wanted_topics.add("/tf")

    with AnyReader([bag_path], **_reader_kwargs) as reader:
        connections = [c for c in reader.connections if c.topic in wanted_topics]
        if not connections:
            available = sorted({c.topic for c in reader.connections})
            raise ValueError(
                f"None of the requested topics {sorted(wanted_topics)} were found in {bag_path}. "
                f"Available topics: {available}"
            )

        for connection, timestamp_ns, rawdata in reader.messages(connections=connections):
            msg = reader.deserialize(rawdata, connection.msgtype)

            if connection.topic == "/tf" and extract_slam_from_tf:
                for tr in msg.transforms:
                    parent = _norm_frame(tr.header.frame_id)
                    child = _norm_frame(tr.child_frame_id)
                    t_sec = float(tr.header.stamp.sec) + float(tr.header.stamp.nanosec) * 1e-9
                    tx = float(tr.transform.translation.x)
                    ty = float(tr.transform.translation.y)
                    q = tr.transform.rotation
                    yaw = quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                    if parent == map_frame and child == odom_frame:
                        map_to_odom_tf.append((t_sec, tx, ty, yaw))
                    elif parent == odom_frame and child == base_frame:
                        odom_to_base_tf.append((t_sec, tx, ty, yaw))
                continue

            method = topic_to_method[connection.topic]
            if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
                t_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            else:
                t_sec = float(timestamp_ns) * 1e-9

            x, y, yaw, cxx, cxy, cyy, ctt = _extract_pose_and_cov(msg, connection.msgtype)
            buffers[method].append([t_sec, x, y, yaw, cxx, cxy, cyy, ctt])

    written: Dict[str, Path] = {}
    for method, rows in buffers.items():
        if not rows:
            continue
        arr = np.asarray(rows, dtype=np.float64)
        traj = TrajectoryData(
            timestamps=arr[:, 0],
            poses=np.column_stack([arr[:, 1], arr[:, 2], wrap_angle(arr[:, 3])]),
            covs=arr[:, 4:8],
        )
        out_path = output_dir / f"{scenario}_{method}.csv"
        save_trajectory_csv(out_path, traj)
        written[method] = out_path

    # Reconstruct slam_toolbox trajectory from /tf if no direct /slam/odom topic was recorded
    if extract_slam_from_tf and map_to_odom_tf and odom_to_base_tf and slam_method_key not in written:
        slam_traj = compose_tf_chain_se2(map_to_odom_tf, odom_to_base_tf)
        out_path = output_dir / f"{scenario}_{slam_method_key}.csv"
        save_trajectory_csv(out_path, slam_traj)
        written[slam_method_key] = out_path

    return written


def _parse_topic_overrides(pairs: List[str] | None) -> Dict[str, str]:
    mapping = dict(DEFAULT_TOPIC_MAP)
    for item in pairs or []:
        if "=" not in item:
            raise ValueError(f"Topic override must be key=topic, got: {item!r}")
        key, topic = item.split("=", 1)
        mapping[key.strip()] = topic.strip()
    return mapping


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert ROS 2 bag (.db3/.mcap) pose topics and /tf (slam_toolbox) to 8-column CSVs."
    )
    parser.add_argument("bag_path", type=Path, help="Path to ROS 2 bag directory")
    parser.add_argument("--scenario", required=True, help="Scenario ID prefix (e.g. s1, s2, s3, s4)")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("experiments/data"),
        help="Destination directory for CSV files",
    )
    parser.add_argument(
        "--slam-key",
        default="slam",
        help="Method key for TF-reconstructed slam_toolbox trajectory (e.g. 'slam' or 'slam_no_lc')",
    )
    parser.add_argument(
        "--no-tf-slam",
        action="store_true",
        help="Disable automatic map->odom->base_footprint TF reconstruction",
    )
    parser.add_argument(
        "--topic",
        action="append",
        help="Override method=topic mapping (repeatable), e.g. --topic ekf=/odometry/filtered",
    )
    args = parser.parse_args()

    topic_map = _parse_topic_overrides(args.topic)
    written = convert_rosbag_to_csv(
        args.bag_path,
        args.output_dir,
        args.scenario,
        topic_map=topic_map,
        extract_slam_from_tf=not args.no_tf_slam,
        slam_method_key=args.slam_key,
    )
    for method, path in written.items():
        print(f"Exported {method:10s} -> {path}")


if __name__ == "__main__":
    main()

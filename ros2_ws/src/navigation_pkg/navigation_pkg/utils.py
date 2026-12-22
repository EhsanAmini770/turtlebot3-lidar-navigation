import math
from typing import Iterable, List, Optional
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.time import Time
from slam_utils.geometry import quaternion_to_yaw
from slam_utils.types import Pose2D
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def lidar_pose_in_base(
    tf_buffer, base_frame: str, scan_frame: str, stamp=None,
) -> tuple[float, float, float]:
    time = Time.from_msg(stamp) if stamp is not None else Time()
    transform = tf_buffer.lookup_transform(base_frame, scan_frame, time).transform
    q = transform.rotation
    return transform.translation.x, transform.translation.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)


def pose_from_geometry(pose: Pose) -> Pose2D:
    """Build a Pose2D from a geometry_msgs/Pose."""
    q = pose.orientation
    yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
    return Pose2D(pose.position.x, pose.position.y, yaw)


def validated_pose(pose: Pose) -> Pose2D:
    p, q = pose.position, pose.orientation
    if not all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        raise ValueError("Pose contains nonfinite coordinates")
    if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-3):
        raise ValueError("Pose quaternion must be normalized")
    return pose_from_geometry(pose)


def poses_to_path(frame_id: str, poses: Iterable[Pose2D]) -> List[PoseStamped]:
    """Convert Pose2D objects into PoseStamped messages."""
    stamped = []
    for p in poses:
        msg = PoseStamped()
        msg.header.frame_id = frame_id
        msg.pose.position.x = float(p.x)
        msg.pose.position.y = float(p.y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(p.theta / 2.0)
        msg.pose.orientation.w = math.cos(p.theta / 2.0)
        stamped.append(msg)
    return stamped


def create_pointcloud2(
    samples: np.ndarray, weights: Optional[np.ndarray], frame_id: str, stamp=None
):
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    if stamp is not None:
        msg.header.stamp = stamp

    if len(samples.shape) == 2 and samples.shape[1] == 3:
        points = np.hstack([samples[:, :2], np.zeros((samples.shape[0], 1))])
    else:
        reshaped = samples.reshape(-1, 3)
        points = np.hstack([reshaped[:, :2], np.zeros((reshaped.shape[0], 1))])

    if weights is None or len(weights) != points.shape[0]:
        intensities = np.ones((points.shape[0], 1), dtype=np.float32)
    else:
        intensities = np.array(weights, dtype=np.float32).reshape(-1, 1)
        if np.max(intensities) > 0:
            intensities = intensities / np.max(intensities)

    points_with_intensity = np.hstack(
        [points.astype(np.float32), intensities.astype(np.float32)]
    )

    msg.height = 1
    msg.width = points_with_intensity.shape[0]

    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]

    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.data = points_with_intensity.tobytes()

    return msg


def is_at_goal(pose: Pose2D, goal: Pose2D, goal_tolerance: float) -> bool:
    dx = goal.x - pose.x
    dy = goal.y - pose.y
    return (dx * dx + dy * dy) ** 0.5 < goal_tolerance

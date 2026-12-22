import math
from geometry_msgs.msg import Quaternion


def wrap_angle(angle: float) -> float:
    """
    Normalize an angle to the range [-pi, pi].
    """
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def normalize_angle(angle: float) -> float:
    """
    Alias for wrap_angle for backward compatibility.
    """
    return wrap_angle(angle)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """
    Convert a yaw angle (in radians) into a Quaternion message.
    """
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    return q


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """
    Convert quaternion components into yaw.
    """
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


__all__ = ['wrap_angle', 'normalize_angle', 'yaw_to_quaternion', 'quaternion_to_yaw']

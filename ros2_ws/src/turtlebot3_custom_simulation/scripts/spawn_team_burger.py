#!/usr/bin/env python3
"""Spawn the packaged Burger with the team's expiring Gazebo drive plugin."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from gazebo_msgs.srv import SpawnEntity
import rclpy
from rclpy.utilities import remove_ros_args


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    args = parser.parse_args(remove_ros_args()[1:])
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error("Spawn coordinates and yaw must be finite")

    source = Path(get_package_share_directory("turtlebot3_gazebo"))
    model = ET.parse(source / "models" / "turtlebot3_burger" / "model.sdf")
    drives = model.findall(".//plugin[@filename='libgazebo_ros_diff_drive.so']")
    if len(drives) != 1:
        raise RuntimeError("Expected exactly one Burger differential-drive plugin")
    library = Path(get_package_prefix("turtlebot3_custom_simulation")) / "lib/libteam_diff_drive.so"
    if not library.is_file():
        raise RuntimeError(f"Build the team drive plugin first: {library}")
    drives[0].set("filename", str(library))
    ET.SubElement(drives[0], "command_timeout").text = "0.30"

    request = SpawnEntity.Request(name="burger", xml=ET.tostring(model.getroot(), encoding="unicode"))
    request.initial_pose.position.x = args.x
    request.initial_pose.position.y = args.y
    request.initial_pose.position.z = 0.01
    request.initial_pose.orientation.z = math.sin(args.yaw / 2)
    request.initial_pose.orientation.w = math.cos(args.yaw / 2)

    rclpy.init()
    node = rclpy.create_node("spawn_team_burger")
    try:
        client = node.create_client(SpawnEntity, "/spawn_entity")
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError("Gazebo spawn service did not become ready")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        if not future.done() or not future.result().success:
            detail = future.result().status_message if future.done() else "timed out"
            raise RuntimeError(f"Burger spawn failed: {detail}")
        node.get_logger().info(f"Spawned Burger at ({args.x}, {args.y}, {args.yaw}) with team drive")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

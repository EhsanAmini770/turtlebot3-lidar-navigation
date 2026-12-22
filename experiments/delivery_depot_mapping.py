"""FastSLAM settings for a survey starting at the depot loading bay."""

from slam_utils.config import default_config_path, load_config

CONFIG, _ = load_config(None, default_config_path("mapping_pkg", "config.py"))
CONFIG["slam"].update(
    initial_pose=[-4.25, -2.78, 0.0],
    odom_noise=[0.006, 0.008, 0.005, 0.0005],
    num_particles=90,
)
CONFIG["map_saving"].update(
    path="~/ros2_fastslam_maps/delivery_depot.pkl",
    interval_sec=1.5,
)

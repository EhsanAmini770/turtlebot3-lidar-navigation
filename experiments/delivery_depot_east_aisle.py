"""Navigation settings used in the east aisle demonstration."""

from pathlib import Path

from slam_utils.config import load_config

CONFIG, _ = load_config(None, Path(__file__).with_name("delivery_depot_config.py"))
CONFIG["planning"]["upsample_factor"] = 1
CONFIG["obstacle"].update(
    static_match_distance_m=0.14,
    max_detection_range_m=0.85,
    replan_period_sec=0.50,
    decay_per_sec=0.08,
)

"""Navigation tuning for the delivery depot."""

from pathlib import Path

from slam_utils.config import load_config

CONFIG, _ = load_config(None, Path(__file__).with_name("world_a_config.py"))

CONFIG["control"]["max_linear"] = 0.15

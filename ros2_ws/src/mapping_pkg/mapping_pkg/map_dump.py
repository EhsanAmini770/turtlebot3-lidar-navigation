from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from slam_utils.config import default_config_path, load_config, resolve_relative_path
from slam_utils.logging_utils import Log
from slam_utils.map_io import save_pickle_map


class MapDump(Node):
    def __init__(self):
        super().__init__('map_dump')
        self.log = Log(self.get_logger(), 'map_dump')

        default_path = default_config_path('mapping_pkg', 'config.py')
        config_path = self.declare_parameter('config_path', str(default_path)).value
        cfg, resolved_cfg_path = load_config(config_path, default_path)
        map_cfg = cfg.get('map_saving', {})
        default_path = resolve_relative_path(
            map_cfg.get('path', 'maps/latest_map.pkl'), resolved_cfg_path,
        )
        default_period = float(map_cfg.get('interval_sec'))

        output_path_param = self.declare_parameter('output_path', str(default_path)).value
        period_param = self.declare_parameter('save_period_sec', default_period).value

        self.output_path = Path(output_path_param).expanduser().resolve()
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        self.save_period = float(period_param)

        self.latest_map = None
        self.create_subscription(OccupancyGrid, '/map', self.callback, 10)

        period_str = (
            f'every {self.save_period:.2f}s' if self.save_period > 0 else 'on every map message'
        )
        self.log.info(f'Waiting for /map; saving to {self.output_path} {period_str}')

        if self.save_period > 0:
            self.create_timer(self.save_period, self._save_if_available)

    def callback(self, msg: OccupancyGrid):
        self.latest_map = msg
        if self.save_period <= 0:
            self._save_map(msg)

    def _save_if_available(self):
        if self.latest_map is None:
            return
        self._save_map(self.latest_map)

    def _save_map(self, msg: OccupancyGrid):
        publishers = self.get_publishers_info_by_topic('/map')
        if len(publishers) != 1 or publishers[0].node_name != 'GridFastSLAMNode':
            self.log.warning('Map save requires GridFastSLAMNode as the sole /map publisher')
            return
        try:
            save_pickle_map(msg, self.output_path)
            self.log.info(f'Saved map to {self.output_path}')
        except Exception as exc:
            self.log.warning(f'Failed to save map to {self.output_path}: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = MapDump()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Start the upstream one-shot initial waypoint after P9 and localPlanner are online."""
import json
import time
import rclpy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_p9_explore_inputs')
    healthy = False
    terrain_time = float('-inf')

    def mapping(message):
        nonlocal healthy
        healthy = json.loads(message.data).get('status') == 'OK'

    def terrain(_):
        nonlocal terrain_time
        terrain_time = time.monotonic()

    node.create_subscription(String, '/p9/mapping_status', mapping, 1)
    node.create_subscription(PointCloud2, '/terrain_map_ext', terrain, 1)
    deadline = time.monotonic() + 90
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            subscribers = node.get_subscriptions_info_by_topic('/way_point')
            if healthy and time.monotonic() - terrain_time < 2 and any(s.node_name == 'localPlanner' for s in subscribers):
                return 0
        node.get_logger().error('P9 mapping, terrain or localPlanner did not become ready')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

"""Loopback-only ROS end-to-end test with synthetic P9 outputs and a mock Sport sink."""
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent


def fixture():
    import rclpy
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py.point_cloud2 import create_cloud
    from std_msgs.msg import Bool, Header, String
    from unitree_api.msg import Request

    rclpy.init()
    n = rclpy.create_node('p9_synthetic_room')
    odom = n.create_publisher(Odometry, '/state_estimation', 5)
    scan = n.create_publisher(PointCloud2, '/registered_scan', 5)
    tracking = n.create_publisher(Bool, '/pointlio/tracking_valid', 5)
    mapping = n.create_publisher(String, '/p9/mapping_status', 1)
    # Level ground with obstacles at the two sides, room open ahead.
    points = [(i*.1, j*.1, -.30, 1.) for i in range(-25, 61) for j in range(-26, 27)]
    points.extend((i*.1, side*2.6, z*.1, 1.) for side in (-1, 1) for z in range(12) for i in range(-25, 61))
    fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
    cloud = create_cloud(Header(frame_id='camera_init'), fields, points)
    seen = {'bootstrap_12m': False, 'local_path': False, 'tare_planning_cycle': False, 'move': False, 'stop_on_invalid_tracking': False}
    lost = None
    last_move = 0.
    x = y = yaw = 0.
    speed = (0., 0., 0.)
    last_step = time.monotonic()

    def goal(msg):
        if math.hypot(msg.point.x - 12., msg.point.y) < .05:
            seen['bootstrap_12m'] = True

    def route(msg):
        if len(msg.poses) > 1:
            seen['local_path'] = True

    def coverage(msg):
        if len(msg.poses) > 1:
            seen['tare_planning_cycle'] = True

    def sport(msg):
        nonlocal lost, last_move, speed
        now = time.monotonic()
        if msg.header.identity.api_id == 1008:
            seen['move'] = True
            last_move = now
            body = json.loads(msg.parameter)
            speed = (body['x'], body['y'], body['z'])
            if lost is None and all(seen[k] for k in ('bootstrap_12m', 'local_path', 'tare_planning_cycle')):
                lost = now
        elif msg.header.identity.api_id == 1003:
            speed = (0., 0., 0.)
            if lost and now - max(lost, last_move) > 1.:
                seen['stop_on_invalid_tracking'] = True

    n.create_subscription(PointStamped, '/way_point', goal, 5)
    n.create_subscription(RosPath, '/path', route, 5)
    n.create_subscription(RosPath, '/local_path', coverage, 5)
    n.create_subscription(Request, '/test/sport', sport, 10)

    def publish():
        nonlocal x, y, yaw, last_step
        now = time.monotonic()
        dt = min(now - last_step, .2)
        last_step = now
        vx, vy, omega = speed
        x += dt * (math.cos(yaw)*vx - math.sin(yaw)*vy)
        y += dt * (math.sin(yaw)*vx + math.cos(yaw)*vy)
        yaw += dt * omega
        pose = Odometry()
        pose.header.frame_id = 'camera_init'
        pose.child_frame_id = 'base_link'
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.w = math.cos(yaw/2)
        pose.pose.pose.orientation.z = math.sin(yaw/2)
        pose.header.stamp = cloud.header.stamp = n.get_clock().now().to_msg()
        odom.publish(pose)
        scan.publish(cloud)
        tracking.publish(Bool(data=lost is None))
        mapping.publish(String(data=json.dumps({'status': 'OK' if lost is None else 'TRACKING_INVALID'})))

    n.create_timer(.09, publish)
    end = time.monotonic() + 75
    while time.monotonic() < end and not all(seen.values()):
        rclpy.spin_once(n, timeout_sec=.1)
    Path(os.environ['P9_SMOKE_RESULT']).write_text(json.dumps(seen))
    n.destroy_node()
    rclpy.shutdown()


def run():
    from tempfile import TemporaryDirectory
    from launch import LaunchService
    from launch.actions import ExecuteProcess
    spec = importlib.util.spec_from_file_location('p9_graph', HERE / 'stack.launch.py')
    graph = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(graph)
    with TemporaryDirectory() as tmp:
        result = Path(tmp) / 'result.json'
        os.environ['P9_SMOKE_RESULT'] = str(result)
        source = ExecuteProcess(cmd=[sys.executable, __file__, 'fixture'], output='screen')
        service = LaunchService()
        service.include_launch_description(graph.assemble(source, False, test_transport=True))
        rc = service.run()
        data = json.loads(result.read_text()) if result.exists() else {}
        print('ROS end-to-end smoke', data, flush=True)
        return 0 if rc == 0 and data and all(data.values()) else 1


if __name__ == '__main__':
    if sys.argv[1:] == ['fixture']:
        fixture()
    else:
        os.environ.update(ROS_DOMAIN_ID='78', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                          CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
        raise SystemExit(run())

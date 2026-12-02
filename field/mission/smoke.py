"""Loopback ROS integration: real FAR, terrain and local planner, synthetic P9 and Sport."""
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time


def fixture():
    import rclpy
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py.point_cloud2 import create_cloud
    from std_msgs.msg import Bool, Header
    from unitree_api.msg import Request
    from visualization_msgs.msg import Marker

    rclpy.init()
    node = rclpy.create_node('csv_test_plant')
    odom = node.create_publisher(Odometry, '/state_estimation', 5)
    scan = node.create_publisher(PointCloud2, '/registered_scan', 5)
    tracking = node.create_publisher(Bool, '/pointlio/tracking_valid', 5)
    fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i,k in enumerate(('x','y','z','intensity'))]
    points = [(i*.1, j*.1, -.30, 1.) for i in range(-28,65) for j in range(-30,31)]
    points.extend((i*.1, side*3., z*.1, 1.) for side in (-1,1) for i in range(-28,65) for z in range(10))
    cloud = create_cloud(Header(frame_id='camera_init'), fields, points)
    x = y = yaw = 0.
    speed = (0.,0.,0.)
    drop_tracking = os.environ.get('P9_TEST_SCENARIO') == 'tracking_loss'
    last = start = time.monotonic()
    trace = dict(goals=[], far=False, local=False, move=False, stopped_after_move=False)
    evidence = Path(os.environ['P9_MISSION_OUTPUT'])/'plant.json'

    def sport(msg):
        nonlocal speed
        if msg.header.identity.api_id == 1008:
            body = json.loads(msg.parameter)
            speed = (body['x'], body['y'], body['z'])
            trace['move'] = True
            trace['stopped_after_move'] = False
        elif msg.header.identity.api_id == 1003:
            speed = (0.,0.,0.)
            trace['stopped_after_move'] = trace['move']
        evidence.write_text(json.dumps(trace))

    def path(msg):
        trace['local'] |= len(msg.poses) > 1

    def route(msg):
        trace['far'] |= msg.ns == 'global_path' and len(msg.points) > 1

    node.create_subscription(RosPath, '/path', path, 5)
    node.create_subscription(Marker, '/viz_path_topic', route, 5)
    node.create_subscription(PointStamped, '/goal_point',
                             lambda m: trace['goals'].append([m.point.x,m.point.y]), 5)
    node.create_subscription(Request, '/api/sport/request', sport, 10)

    def publish():
        nonlocal x,y,yaw,last
        now = time.monotonic()
        dt, last = min(now-last,.2), now
        vx,vy,w = speed
        x += dt*(math.cos(yaw)*vx-math.sin(yaw)*vy)
        y += dt*(math.sin(yaw)*vx+math.cos(yaw)*vy)
        yaw += dt*w
        pose = Odometry()
        pose.header.frame_id, pose.child_frame_id = 'camera_init','base_link'
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.w = math.cos(yaw/2)
        pose.pose.pose.orientation.z = math.sin(yaw/2)
        pose.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
        scan.publish(cloud)
        odom.publish(pose)
        tracking.publish(Bool(data=not (drop_tracking and trace['move'])))

    node.create_timer(.08, publish)
    while time.monotonic()-start < 120:
        rclpy.spin_once(node,timeout_sec=.1)


def run(scenario):
    from launch import LaunchService
    from launch.actions import ExecuteProcess
    from route import MARKER_START, read_points

    spec = importlib.util.spec_from_file_location('mission_graph','/opt/p9-mission/far.launch.py')
    graph = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(graph)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        csv = out/'targets.csv'
        csv.write_bytes(b'1.75,0.775\r\n2.95,-0.325\r\n')
        route = out/'route.json'
        route.write_text(json.dumps(dict(marker_start=MARKER_START, points=read_points(csv))))
        os.environ.update(P9_TEST_SCENARIO=scenario, P9_MISSION_OUTPUT=tmp, P9_ROUTE=str(route), P9_LIVE_CONFIG='/test/live.yaml')
        ls = LaunchService()
        ls.include_launch_description(graph.assemble(ExecuteProcess(cmd=[sys.executable,__file__,'fixture'],output='screen')))
        rc = ls.run()
        def read(name):
            f = out/name
            return json.loads(f.read_text()) if f.is_file() else {}
        mission, plant = read('mission.json'), read('plant.json')
        status = read('navigation-status.json')
        print(scenario, 'Mission result',mission,'Plant evidence',plant, 'Final status', status,flush=True)
        assert status.get('hardware_control') and status.get('control_contract') == 'p9-csv-far-v1'
        assert not status['route_command_ready'] and status['goal'] is None
        assert all(plant.values())
        if scenario == 'tracking_loss':
            assert mission['state'] == 'failed' and mission['active_row'] == 1
            assert 'localization' in mission['reason'].lower() or 'tracking' in mission['reason'].lower()
            assert not mission['reached'] and len(plant['goals']) == 1
        else:
            assert rc == 0 and mission['state'] == 'completed'
            assert [p['row'] for p in mission['reached']] == [1,2]
            assert all(p['distance_m'] <= .4 for p in mission['reached'])
            assert len(plant['goals']) == 2
            for sent, expected in zip(plant['goals'], [(1.5,.4), (2.7,-.7)]):
                assert math.dist(sent,expected) < 1e-6


if __name__ == '__main__':
    if sys.argv[1:] == ['fixture']:
        fixture()
    else:
        os.environ.update(ROS_DOMAIN_ID='79', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                          CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
        run('two_goals')
        # Use a fresh DDS domain so processes from the first graph cannot affect the second.
        os.environ['ROS_DOMAIN_ID'] = '80'
        run('tracking_loss')

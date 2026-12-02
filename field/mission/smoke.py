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
    from unitree_api.msg import Request, Response
    from unitree_go.msg import SportModeState
    from visualization_msgs.msg import Marker

    rclpy.init()
    node = rclpy.create_node('csv_test_plant')
    odom = node.create_publisher(Odometry, '/state_estimation', 5)
    scan = node.create_publisher(PointCloud2, '/registered_scan', 5)
    tracking = node.create_publisher(Bool, '/pointlio/tracking_valid', 5)
    robot_state = node.create_publisher(SportModeState, '/lf/sportmodestate', 5)
    replies = node.create_publisher(Response, '/api/sport/response', 5)
    scenario = os.environ['P9_TEST_SCENARIO']
    action = None
    action_started = 0.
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
    trace.update(posture_commands=[], seat_holds=[], early_gait=False)
    seated_at = None
    evidence = Path(os.environ['P9_MISSION_OUTPUT'])/'plant.json'

    def sport(msg):
        nonlocal speed, action, action_started, seated_at
        api = msg.header.identity.api_id
        now = time.monotonic()
        if api in (1009, 1010):
            trace['posture_commands'].append(api)
            if api == 1010:
                trace['seat_holds'].append(now-seated_at if seated_at is not None else 0.)
            action, action_started, seated_at = api, now, None
            reply = Response()
            reply.header.identity = msg.header.identity
            reply.header.status.code = 0
            reply.data = '{}'
            replies.publish(reply)
        if api == 1008:
            if action is not None:
                trace['early_gait'] = True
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
        nonlocal x,y,yaw,last,action,seated_at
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
        msg = SportModeState()
        msg.stamp.sec = pose.header.stamp.sec
        msg.stamp.nanosec = pose.header.stamp.nanosec
        msg.velocity = [vx, vy, 0.]
        msg.yaw_speed = w
        msg.mode, msg.body_height = 1, .32
        if action == 1009:
            msg.mode = 10
            if scenario != 'sit_no_motion':
                msg.body_height, msg.imu_state.rpy[1] = .23, .30
                # Settling occurs after the Sit command and its successful response.
                if now-action_started < .8:
                    msg.imu_state.gyroscope[1] = .4
                elif seated_at is None:
                    seated_at = now
        elif action == 1010:
            if now-action_started < .7 or scenario == 'rise_no_motion':
                msg.mode, msg.body_height, msg.imu_state.rpy[1] = 10, .23, .30
            else:
                action = None
        robot_state.publish(msg)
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
        assert all(plant[k] for k in ('goals','far','local','move','stopped_after_move'))
        assert not plant['early_gait']
        if scenario == 'tracking_loss':
            assert mission['state'] == 'failed' and mission['active_row'] == 1
            assert 'localization' in mission['reason'].lower() or 'tracking' in mission['reason'].lower()
            assert not mission['reached'] and len(plant['goals']) == 1 and not plant['posture_commands']
        elif scenario in ('sit_no_motion', 'rise_no_motion'):
            assert mission['state'] == 'failed' and mission['active_row'] == 1 and not mission['reached']
            assert len(plant['goals']) == 1 and 'timed out confirming Sport API' in mission['reason']
            assert plant['posture_commands'] == ([1009] if scenario == 'sit_no_motion' else [1009,1010])
        else:
            assert rc == 0 and mission['state'] == 'completed'
            assert [p['row'] for p in mission['reached']] == [1,2]
            assert all(p['distance_m'] <= .4 for p in mission['reached'])
            assert plant['posture_commands'] == [1009,1010,1009,1010]
            assert all(p['standing_confirmed'] and p['seated_hold_sec'] >= 2.0 for p in mission['reached'])
            assert len(plant['seat_holds']) == 2 and min(plant['seat_holds']) >= 2.0
            assert len(plant['goals']) == 2
            for sent, expected in zip(plant['goals'], [(1.5,.4), (2.7,-.7)]):
                assert math.dist(sent,expected) < 1e-6


if __name__ == '__main__':
    if sys.argv[1:] == ['fixture']:
        fixture()
    else:
        os.environ.update(ROS_DOMAIN_ID='79', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                          CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
        # Separate domains keep retired fixture processes out of subsequent cases.
        for domain, scenario in enumerate(('two_goals', 'tracking_loss', 'sit_no_motion', 'rise_no_motion'), 79):
            os.environ['ROS_DOMAIN_ID'] = str(domain)
            run(scenario)

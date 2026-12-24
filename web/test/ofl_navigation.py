"""Exercise the Web binary, real PRISM-Loc, OFL and Nav2 with synthetic scans and no drivers."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.request import build_opener, ProxyHandler, Request

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import ListNodes
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rcl_interfaces.srv import GetParameters
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from auto_pose import fixture, raycast


def run(tmp, composed, hybrid_only=False):
    profile = Path(__file__).resolve().parents[1] / 'fastdds-loopback.xml'
    assert profile.is_file()
    os.environ.update(ROS_DOMAIN_ID='144', ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))
    rclpy.init()
    node = rclpy.create_node('ofl_navigation_test')
    grid, scan = fixture(tmp)
    occupied = np.asarray(grid.data).reshape(grid.info.height, grid.info.width) > 0
    lidar = node.create_publisher(LaserScan, '/scan', 1)
    wheels = node.create_publisher(Odometry, '/odom_base', 1)
    odom = node.create_publisher(Odometry, '/odom', 1)
    sample = Odometry(child_frame_id='base_footprint')
    sample.header.frame_id = 'odom'
    sample.pose.pose.orientation.w = 1.
    tf = TransformBroadcaster(node)
    transform = TransformStamped(child_frame_id='base_footprint')
    transform.header.frame_id = 'odom'
    transform.transform.rotation.w = 1.
    commands = []
    node.create_subscription(Twist, '/test_vel', commands.append, 5)

    send_tf = True

    def sensors():
        stamp = node.get_clock().now().to_msg()
        sample.header.stamp = scan.header.stamp = transform.header.stamp = stamp
        if send_tf:
            tf.sendTransform(transform)
        wheels.publish(sample)
        odom.publish(sample)
        lidar.publish(scan)

    node.create_timer(.08, sensors)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = str(sock.getsockname()[1])
    host = 'http://127.0.0.1:' + port
    http = build_opener(ProxyHandler({}))

    def request(path='/state', data=None, expected=200):
        req = Request(host+path, None if data is None else json.dumps(data).encode(),
                      {'Content-Type': 'application/json', 'Origin': host})
        try:
            with http.open(req, timeout=2) as resp:
                assert expected == resp.status, path
                return json.load(resp)
        except HTTPError as exc:
            assert exc.code == expected, (path, exc.code, exc.read())

    def wait(condition, timeout=30):
        deadline = time.monotonic() + timeout
        s = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            try:
                s = request()
                if condition(s):
                    return s
            except URLError:
                pass
        if s is None:
            raise AssertionError('Web did not start')
        raise AssertionError((s['nav'], s['issue'], node.get_node_names()))

    def wait_active():
        # Wait for the final navigation lifecycle transition before sending goals or stopping.
        state = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        wait(lambda s: state.service_is_ready())
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            query = state.call_async(Trigger.Request())
            wait(lambda s: query.done(), 5)
            if query.result().success:
                break
            retry = time.monotonic() + .25
            wait(lambda s: time.monotonic() > retry)
        else:
            raise AssertionError('Nav2 did not activate')
        node.destroy_client(state)

    def call(service, name, req=None):
        client = node.create_client(service, name)
        try:
            wait(lambda s: client.service_is_ready(), 6)
            result = client.call_async(req if req is not None else service.Request())
            wait(lambda s: result.done(), 10)
            return result.result()
        finally:
            node.destroy_client(client)

    def check_mode(s, method):
        assert s['nav']['use_composition'] == composed
        assert ('nav2_container' in node.get_node_names()) == composed
        if composed:
            nodes = call(ListNodes, '/nav2_container/_container/list_nodes').full_node_names
            assert {'/map_server', '/controller_server', '/planner_server',
                    '/lifecycle_manager_localization', '/bt_navigator'} <= set(nodes), nodes
            assert '/' + method in nodes, nodes
        # No controller may bypass the Web goal ownership and stop checks.
        assert not node.get_publishers_info_by_topic('/cmd_vel')
        guarded = node.get_publishers_info_by_topic('/jdbot_web/nav_cmd_vel')
        assert {'behavior_server', 'velocity_smoother'} <= {p.node_name for p in guarded}
        print('Execution mode PASS', method, 'composition', composed, flush=True)

    def check_lifecycle():
        def transition(command, expected):
            req = ManageLifecycleNodes.Request(command=command)
            assert call(ManageLifecycleNodes, '/lifecycle_manager_localization/manage_nodes', req).success
            assert call(GetState, '/ofl/get_state').current_state.id == expected

        assert call(GetState, '/ofl/get_state').current_state.id == State.PRIMARY_STATE_ACTIVE
        request = GetParameters.Request(names=['enable_odom_fallback', 'correction_gain', 'min_valid_points'])
        values = call(GetParameters, '/ofl/get_parameters', request).values
        assert values[0].bool_value and 0. < values[1].double_value <= 1.
        assert values[2].integer_value == 40
        transition(ManageLifecycleNodes.Request.PAUSE, State.PRIMARY_STATE_INACTIVE)
        wait(lambda s: not s['nav']['localized'] and not s['nav']['canLocate'], 4)
        transition(ManageLifecycleNodes.Request.RESUME, State.PRIMARY_STATE_ACTIVE)
        wait(locked, 10)
        transition(ManageLifecycleNodes.Request.RESET, State.PRIMARY_STATE_UNCONFIGURED)
        wait(lambda s: not s['nav']['localized'] and not s['nav']['canLocate'], 4)
        transition(ManageLifecycleNodes.Request.STARTUP, State.PRIMARY_STATE_ACTIVE)
        wait(locked, 10)
        print('OFL lifecycle pause, resume, reset and startup PASS', flush=True)

    def locked(s):
        return (s['nav']['ready'] and s['nav']['localized'] and s['pose'] and
                not s['nav']['localization']['active'])

    # Pass only the navigation launch through to ROS. Even if the Web launch
    # commands change, no chassis, laser or serial driver is ever executed.
    real_ros = shutil.which('ros2')
    shim = tmp/'ros2'
    shim.write_text('#!/bin/sh\nif [ "$1 $2 $3" = "launch jdbot_web web_nav.launch.xml" ]; then\n'
                    f'  exec "{real_ros}" "$@"\nfi\nexec sleep 240\n')
    shim.chmod(0o700)
    env = dict(os.environ, HOME=str(tmp), JDBOT_NETWORK_DIR=str(tmp), JDBOT_BIND='127.0.0.1',
               JDBOT_MAPS=str(tmp), JDBOT_PORT=port, PATH=str(tmp)+':'+os.environ['PATH'])
    binary = Path(get_package_prefix('jdbot_web'))/'lib/jdbot_web/jdbot_web'
    proc = subprocess.Popen([binary, '--ros-args', '-r', '/cmd_vel:=/test_vel'], env=env)
    try:
        wait(lambda s: s['online'])
        selection = dict(map='saved/room', use_composition=composed)
        request('/nav/start', dict(selection, localization='unknown'), 409)
        # Match the K3 mounting transform and the ignored rear sector of the YDLIDAR.
        static = StaticTransformBroadcaster(node)
        laser = TransformStamped(child_frame_id='laser_link')
        laser.header.frame_id = 'base_footprint'
        laser.header.stamp = node.get_clock().now().to_msg()
        laser.transform.translation.x = .082
        laser.transform.rotation.z = 1.
        laser.transform.rotation.w = 0.
        static.sendTransform(laser)

        def k3_scan(x):
            frame = raycast(occupied, x-.082, -.1, 359.8)
            frame.header.frame_id = 'laser_link'
            for i in range(105, 256):
                frame.ranges[i] = math.inf
            return frame

        original = scan
        scan = k3_scan(.4)
        request('/nav/start', dict(selection, localization='prism_loc'), 409)
        seeds = []
        node.create_subscription(PoseWithCovarianceStamped, '/ofl/initialpose', seeds.append, 5)
        request('/nav/start', dict(selection, localization='ofl_prism'))
        # The HTTP state and the test node's DDS subscription arrive independently.
        s = wait(lambda s: locked(s) and len(seeds) >= 1, 55)
        assert s['nav']['method'] == 'ofl_prism' and len(seeds) == 1
        assert math.hypot(s['pose'][0]-.4, s['pose'][1]+.1) < .15 and abs(s['pose'][2]) > 3., s['pose']
        wait_active()
        check_mode(s, 'ofl')
        names = node.get_node_names()
        assert names.count('map_server') == names.count('ofl') == names.count('prism_loc') == 1
        assert 'amcl' not in names
        assert 'ofl' not in {p.node_name for p in node.get_publishers_info_by_topic('/tf')}
        assert 'prism_loc' in {p.node_name for p in node.get_publishers_info_by_topic('/tf')}
        assert '/prism_loc/global_localization' not in dict(node.get_service_names_and_types_by_node('prism_loc', '/'))
        req = GetParameters.Request(names=['ofl_initialization', 'try_global_localization'])
        values = call(GetParameters, '/prism_loc/get_parameters', req).values
        assert values[0].bool_value and not values[1].bool_value
        print('Hybrid initial pose PASS', s['pose'], flush=True)
        for distance in (.1, .2, .3):
            transform.transform.translation.x = sample.pose.pose.position.x = distance
            scan = k3_scan(.4-distance)
            wait(lambda s: locked(s) and abs(s['pose'][0]-(.4-distance)) < .09, 5)
        assert len(seeds) == 1
        # The old PRISM estimate must stay blocked until OFL gets usable scans again.
        scan.ranges = [math.inf]*360
        s = request()
        request('/nav/relocalize', dict(stamp=s['stamp'], rev=s['grid']['rev']))
        assert not request()['nav']['localized']
        s = wait(lambda s: s['nav']['localization']['phase'] == 'failed', 8)
        assert not s['nav']['localized'] and len(seeds) == 1
        request('/nav/goal', dict(rev=s['grid']['rev'], x=0., y=0., yaw=0.,
                                  id='test', stamp=s['stamp']), 409)
        scan = k3_scan(.1)
        s = wait(lambda s: locked(s) and len(seeds) >= 2, 15)
        assert len(seeds) == 2 and abs(s['pose'][0]-.1) < .15, s['pose']
        print('Hybrid motion and global reset PASS', s['pose'], flush=True)
        request('/nav/initial', dict(rev=s['grid']['rev'], x=.1, y=-.1, yaw=3.14))
        s = wait(lambda s: locked(s) and len(seeds) >= 3)
        assert len(seeds) == 3 and abs(seeds[-1].pose.pose.position.x-.1) < .001
        send_tf = False
        wait(lambda s: not s['nav']['localized'], 3)
        send_tf = True
        wait(locked, 6)
        assert len(seeds) == 3
        print('Hybrid manual pose and TF timeout PASS', flush=True)
        request('/nav/stop', {})
        wait(lambda s: not s['stopping'] and not {'prism_loc', 'ofl'}.intersection(node.get_node_names()))
        assert all(not (v.linear.x or v.angular.z) for v in commands)
        if hybrid_only:
            return
        transform.transform.translation.x = sample.pose.pose.position.x = 0.
        scan = original
        request('/nav/start', selection)
        request('/nav/start', dict(selection, localization='amcl'), 409)
        s = wait(locked, 55)
        assert s['nav']['method'] == 'ofl' and 'amcl' not in node.get_node_names()
        assert s['nav']['localization']['phase'] == 'tracking'
        assert math.hypot(s['pose'][0]-.4, s['pose'][1]+.1) < .12, s['pose']
        assert abs(s['pose'][2]) > 3.
        wait_active()
        check_mode(s, 'ofl')
        check_lifecycle()
        s = wait(locked)
        print('OFL ready', s['pose'], flush=True)
        request('/nav/relocalize', dict(stamp=s['stamp'], rev=s['grid']['rev']))
        assert not request()['nav']['localized']
        s = wait(locked)
        request('/nav/initial', dict(rev=s['grid']['rev'], x=.4, y=-.1, yaw=3.14))
        assert not request()['nav']['localized']
        wait(locked)

        def phase(s):
            return s['nav']['localization']['phase']

        def set_odom(x, heading=0.):
            transform.transform.translation.x = sample.pose.pose.position.x = x
            transform.transform.rotation.z = math.sin(heading/2)
            transform.transform.rotation.w = math.cos(heading/2)
            sample.pose.pose.orientation = transform.transform.rotation

        def tracked(s):
            return locked(s) and phase(s) == 'tracking'

        # Move across the heading wrap. Give odometry a 12 cm translation bias
        # to verify that scan matching really corrects the prior while tracking.
        def move(fraction):
            angle = math.radians(20*fraction)
            frame = raycast(occupied, .4-.45*fraction, -.1, 179.8+20*fraction)
            scan.ranges = frame.ranges
            set_odom(.57*fraction, angle)
            end = time.monotonic()+.18
            wait(lambda s: time.monotonic() > end and locked(s))

        for i in range(1, 11):
            move(i/10)
        s = wait(lambda s: locked(s) and abs(s['pose'][0]+.05) < .07 and
                 abs(s['pose'][2]-math.radians(-160.2)) < .09)
        print('OFL motion and drift correction PASS', s['pose'], flush=True)
        for i in reversed(range(10)):
            move(i/10)
        wait_active()
        s = wait(lambda s: locked(s) and abs(s['pose'][0]-.4) < .08)
        saved = list(scan.ranges)

        def sparse(count):
            valid = [i for i, r in enumerate(saved) if scan.range_min <= r < 10.]
            assert len(valid) >= count
            chosen = {valid[i*len(valid)//count] for i in range(count)}
            return [r if i in chosen else math.inf for i, r in enumerate(saved)]

        # A sparse scan is only a prediction input after a trusted fix.
        scan.ranges = sparse(39)
        before = wait(lambda s: locked(s) and phase(s) == 'predicting', 2)
        set_odom(.06)
        end = time.monotonic() + 1.2
        s = wait(lambda s: locked(s) and phase(s) == 'predicting' and time.monotonic() > end, 2)
        assert abs(s['pose'][0] - before['pose'][0] + .06) < .02, s['pose']
        set_odom(0.)
        scan.ranges = sparse(40)
        wait(tracked, 4)
        print('OFL prediction at 39 beams, matching at 40 PASS', flush=True)

        # Use a viable but mismatched scan to exercise the normal fallback.
        mismatched = [8.] * 360
        scan.ranges = mismatched
        before = wait(lambda s: locked(s) and phase(s) == 'predicting', 2)

        def predicting(s):
            assert locked(s) and phase(s) == 'predicting', s['nav']
            return True

        # Cross all former limits, then return to the start. A moving
        # prediction must follow odometry, not freeze the last map pose.
        for i in range(1, 61):
            step = min(i, 60-i)
            set_odom(.04*step, math.radians(5*step))
            end = time.monotonic() + .12
            s = wait(lambda s: predicting(s) and time.monotonic() >= end, 1)
            if i == 30:
                assert abs(s['pose'][0] - before['pose'][0] + 1.2) < .08, s['pose']
                assert abs(s['pose'][2] - math.radians(-30.2)) < .15, s['pose']
        assert abs(s['pose'][0] - before['pose'][0]) < .08
        print('OFL continuous prediction over 2.4 m and 300 degrees PASS', flush=True)

        # Only the isolated Web instance on /test_vel can receive this goal.
        assert commands and all(not (v.linear.x or v.angular.z) for v in commands)
        assert node.context.get_domain_id() == 144
        # A new goal must be accepted even after a prolonged gap at rest.
        end = time.monotonic() + 3.5
        s = wait(lambda s: predicting(s) and time.monotonic() >= end, 5)
        request('/nav/goal', dict(rev=s['grid']['rev'], x=-1., y=-.1, yaw=3.14,
                                  id='test', stamp=s['stamp']))
        wait(lambda s: s['nav']['busy'] and s['nav']['status'] == '导航中', 2)
        commands.clear()

        def still_navigating(s):
            assert s['nav']['busy'] and locked(s), s['nav']
            request('/nav/pulse', dict(id='test', stamp=s['stamp']))
            return True

        # A short heartbeat interruption must preserve the existing Nav2 goal.
        s = wait(lambda s: predicting(s) and s['nav']['heartbeat_age_ms'] >= 3500, 5)
        assert s['nav']['busy'] and not s['nav']['stop_reason']
        assert request('/nav/pulse', dict(id='test', stamp=s['stamp']))['accepted']
        wait(lambda s: still_navigating(s) and s['nav']['heartbeat_age_ms'] < 500, 2)
        scan.ranges = saved
        wait(lambda s: still_navigating(s) and tracked(s), 2)
        print('OFL new goal, continuous navigation and automatic return PASS', flush=True)
        # Sparse but valid scans must not interrupt a goal. No valid returns must stop it.
        scan.ranges = sparse(30)
        end = time.monotonic() + 1.2
        wait(lambda s: still_navigating(s) and phase(s) == 'predicting'
             and time.monotonic() > end, 2)
        print('Active goal retained during sparse input PASS', flush=True)
        scan.ranges = [float('inf')] * 360

        def lost(s):
            if not s['nav']['localized']:
                return True
            still_navigating(s)
            return False

        s = wait(lost, 2)
        assert phase(s) in ('recovering', 'lost'), s['nav']
        request('/nav/goal', dict(rev=s['grid']['rev'], x=0., y=0., yaw=0.,
                                  id='test', stamp=s['stamp']), 409)
        s = wait(lambda s: not s['nav']['busy'], 2)
        assert s['nav']['status'] == '导航已取消', s['nav']
        assert '雷达异常' in s['nav']['stop_reason'], s['nav']
        # The HTTP response can arrive before the stop command's DDS callback.
        settled = time.monotonic() + .35
        wait(lambda s: time.monotonic() >= settled and commands, 2)
        assert commands[-1].linear.x == commands[-1].angular.z == 0, commands[-1]
        commands.clear()
        print('Active synthetic goal canceled on loss PASS')
        scan.ranges = saved
        assert not wait(tracked, 3)['nav']['busy']
        print('OFL invalid scan cancellation and local recovery PASS', flush=True)
        # Fresh scans and /odom messages alone must not authorize prediction
        # when the time-aligned transform is unavailable.
        send_tf = False
        wait(lambda s: not s['nav']['localized'], 1.8)
        send_tf = True
        wait(tracked, 3)
        print('OFL TF timeout PASS', flush=True)
        scan.ranges = sparse(39)
        wait(lambda s: locked(s) and phase(s) == 'predicting', 2)
        set_odom(2.)
        s = wait(lambda s: not s['nav']['localized'], 1.)
        assert phase(s) != 'predicting'
        scan.ranges = saved
        wait(tracked, 5)
        print('OFL invalid beams and odometry jump PASS', flush=True)
        set_odom(0.)
        wait(lambda s: not s['nav']['localized'], 1.)
        wait(tracked, 5)
        # Only after a sensor fault can local recovery fall back to a full search.
        send_tf = False
        wait(lambda s: phase(s) == 'recovering', 2)
        # Local recovery must expire even if every scan is below the matching threshold.
        scan.ranges = sparse(39)
        send_tf = True
        start = time.monotonic()
        s = wait(lambda s: phase(s) in ('searching', 'failed'), 8)
        assert time.monotonic()-start >= 5.5 and not s['nav']['localized'], s['nav']
        wait(lambda s: phase(s) == 'failed' and not s['nav']['localized'], 3)
        scan.ranges = saved
        wait(tracked, 5)
        print('OFL global fallback PASS', flush=True)
        request('/nav/stop', {})
        wait(lambda s: not s['stopping'] and 'ofl' not in node.get_node_names())
        request('/nav/start', dict(selection, localization='amcl'))
        s = wait(locked, 55)
        assert s['nav']['method'] == 'amcl' and 'ofl' not in node.get_node_names()
        assert 'amcl' in node.get_node_names()
        wait_active()
        check_mode(s, 'amcl')
        print('AMCL ready', s['pose'], flush=True)
        request('/nav/stop', {})
        wait(lambda s: not s['stopping'])
        assert not request()['nav']['busy']
        assert all(not (v.linear.x or v.angular.z) for v in commands)
    finally:
        proc.terminate()
        proc.wait(timeout=20)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--standalone', action='store_true')
    parser.add_argument('--hybrid-only', action='store_true')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        run(Path(folder), not args.standalone, args.hybrid_only)
    print('Navigation test PASS')

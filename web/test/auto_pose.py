"""Run the real Web binary and OFL against synthetic scans, never a chassis."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.request import build_opener, ProxyHandler, Request

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from tf2_ros import TransformBroadcaster
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan


def fixture(directory):
    # Unequal walls and alcoves to disambiguate a 180 degree orientation.
    image = np.full((176, 232), 254, dtype=np.uint8)
    image[:4] = image[-4:] = image[:, :4] = image[:, -4:] = 0
    image[115:, :60] = image[:49, 132:161] = image[80:120, 188:] = 0
    image[28:50, 49:66] = image[136:, 120:147] = 0
    (directory / 'room.pgm').write_bytes(b'P5\n232 176\n255\n' + image[::-1].tobytes())
    (directory / 'room.yaml').write_text(
        'image: room.pgm\nresolution: 0.05\norigin: [-5.0,-4.0,0]\n'
        'mode: trinary\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.19\n')
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = .05
    grid.info.height, grid.info.width = image.shape
    grid.info.origin.position.x, grid.info.origin.position.y = -5., -4.
    grid.info.origin.orientation.w = 1.
    grid.data = (100 * (image == 0)).flatten().tolist()
    return grid, raycast(image == 0)


def raycast(occupied, x_m=.4, y_m=-.1, yaw_deg=179.8):
    scan = LaserScan(angle_min=-math.pi, angle_increment=2*math.pi/360,
                     angle_max=math.pi, range_min=.1, range_max=12.)
    scan.header.frame_id = 'base_footprint'
    # Default pose lies near the circular wraparound.
    a = np.arange(360)*scan.angle_increment + scan.angle_min + math.radians(yaw_deg)
    d = np.arange(.11, 10, .012)
    x = np.clip(((x_m + 5.)/.05 + np.outer(np.cos(a), d)/.05).astype(int), 0, 231)
    y = np.clip(((y_m + 4.)/.05 + np.outer(np.sin(a), d)/.05).astype(int), 0, 175)
    scan.ranges = d[np.argmax(occupied[y, x], axis=1)].tolist()
    return scan


def run(tmp, connection=False):
    os.environ.update(ROS_DOMAIN_ID='143', ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    node = rclpy.create_node('ofl_web_test')
    grid, scan = fixture(tmp)
    lidar = node.create_publisher(LaserScan, '/scan', 1)
    maps = node.create_publisher(OccupancyGrid, '/map',
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wheels = node.create_publisher(Odometry, '/odom_base', 1)
    laser_odom = node.create_publisher(Odometry, '/odom', 1)
    amcl = node.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 1)
    velocity = node.create_publisher(Twist, '/jdbot_web/nav_cmd_vel', 1)
    seeds, commands = [], []
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', seeds.append, 10)
    node.create_subscription(Twist, '/ofl_test_velocity', commands.append, 10)
    # Hold synthetic goals until the Web service cancels them or the test injects a failure.
    goals = []
    abort = False
    send_scan = True
    send_tf = True

    def complete(handle):
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()

    server = ActionServer(node, NavigateToPose, '/navigate_to_pose', complete,
                          handle_accepted_callback=goals.append,
                          cancel_callback=lambda _: CancelResponse.ACCEPT)
    odom = Odometry(child_frame_id='base_footprint')
    odom.header.frame_id = 'odom'
    wheel = Odometry()
    broadcaster = TransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_footprint'
    transform.transform.rotation.w = 1.

    def sensors():
        scan.header.stamp = node.get_clock().now().to_msg()
        transform.header.stamp = scan.header.stamp
        if send_tf:
            broadcaster.sendTransform(transform)
        if send_scan:
            lidar.publish(scan)
        if goals and (goals[0].is_cancel_requested or abort):
            goals.pop().execute()
        elif goals:
            cmd = Twist()
            cmd.linear.x = .12
            velocity.publish(cmd)
        laser_odom.publish(odom)
        wheels.publish(wheel)

    node.create_timer(.045, sensors)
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

    def wait(fn, timeout=12):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.015)
            try:
                if fn():
                    return
            except URLError:
                pass
        raise AssertionError((request()['nav'], len(seeds)))

    def again():
        s = request()
        request('/nav/relocalize', dict(stamp=s['stamp'], rev=s['grid']['rev']))

    def acknowledge(pose):
        pose.header.stamp = node.get_clock().now().to_msg()
        amcl.publish(pose)

    shim = tmp/'ros2'
    shim.write_text('#!/bin/sh\necho "$@" >> launch.log\nexec sleep 100\n')
    shim.chmod(0o700)
    env = dict(os.environ, HOME=str(tmp), JDBOT_NETWORK_DIR=str(tmp), JDBOT_BIND='127.0.0.1',
               JDBOT_MAPS=str(tmp), JDBOT_PORT=port, PATH=str(tmp)+':'+os.environ['PATH'])
    binary = Path(get_package_prefix('jdbot_web'))/'lib/jdbot_web/jdbot_web'
    proc = subprocess.Popen([binary, '--ros-args', '-r', '/cmd_vel:=/ofl_test_velocity'], env=env)
    try:
        wait(lambda: request()['online'])
        request('/nav/start', dict(map='saved/room', localization='amcl'))
        wait(lambda: (tmp/'launch.log').exists() and 'web_nav' in (tmp/'launch.log').read_text())
        maps.publish(grid)
        wait(lambda: request()['nav']['ready'])
        wait(lambda: bool(seeds), 20)
        assert len(seeds) == 1
        seed = seeds[0]
        p = seed.pose.pose
        assert math.hypot(p.position.x-.4, p.position.y+.1) < .12, p
        assert abs(p.orientation.z) > .99, p
        assert not request()['nav']['localized']
        request('/drive', dict(x=1, z=0), 409)
        stale = PoseWithCovarianceStamped()
        stale.header.frame_id = 'map'
        stale.pose.pose.position.x = 4.
        stale.pose.pose.orientation.w = 1.
        acknowledge(stale)
        wait(lambda: request()['nav']['localization']['phase'] == 'confirming')
        assert not request()['nav']['localized']
        acknowledge(seed)
        wait(lambda: request()['nav']['localized'])
        # AMCL has accepted the seed but the old map transform is still visible.
        assert request()['nav']['localization']['active']
        request('/nav/goal', dict(rev=request()['grid']['rev'], x=0., y=0.,
                                  yaw=0., id='test', stamp=request()['stamp']), 409)
        transform.transform.translation.x = p.position.x
        transform.transform.translation.y = p.position.y
        transform.transform.rotation = p.orientation
        wait(lambda: request()['nav']['localization']['phase'] == 'success')
        if connection:
            def goal(token):
                # Let the previous smoother output expire.
                start = time.monotonic()
                wait(lambda: time.monotonic()-start > .65)
                state = request()
                assert state['nav']['localized'] and not state['nav']['busy']
                commands.clear()
                request('/nav/goal', dict(rev=state['grid']['rev'], x=-1., y=-.1, yaw=3.14,
                                          id=token, stamp=state['stamp']))
                wait(lambda: commands and commands[-1].linear.x > 0, 3)
                assert request()['nav']['status'] == '导航中'

            def stopped(reason, timeout=3):
                wait(lambda: not request()['nav']['busy'] and not goals and commands
                     and commands[-1].linear.x == 0, timeout)
                nav = request()['nav']
                assert reason in nav['stop_reason'], nav

            def renew(token, stamp=None):
                return request('/nav/pulse', dict(id=token, stamp=stamp or request()['stamp']))['accepted']

            goal('owner')
            stamp = request()['stamp']
            request('/drive', dict(x=0, z=0, manual=True, id='old-remote'))
            wait(lambda: request()['nav']['heartbeat_age_ms'] > 3200, 5)
            assert not renew('observer')
            assert not renew('owner', stamp-5000)
            assert not renew('owner', stamp+20000)
            assert renew('owner', stamp)
            assert request()['nav']['heartbeat_age_ms'] > 3000
            commands.clear()
            wait(lambda: commands and commands[-1].linear.x > 0, 1)
            assert renew('owner')
            assert request()['nav']['heartbeat_age_ms'] < 500 and len(goals) == 1
            request('/drive', dict(x=0, z=0, id='observer'))
            stopped('用户主动停车')
            print('Reconnect, velocity forwarding and cross-page stop PASS')

            goal('new')
            assert not renew('owner')
            start = time.monotonic()
            timeout = request()['nav']['heartbeat_timeout_s']
            stopped('网页心跳超时', timeout+3)
            assert timeout-1 < time.monotonic()-start < timeout+2
            assert not renew('new')
            print('Timeout and late heartbeat rejection PASS')

            goal('abort')
            abort = True
            stopped('Nav2 执行失败')
            abort = False
            goal('lidar')
            send_scan = False
            stopped('雷达异常')
            send_scan = True
            goal('tf')
            send_tf = False
            stopped('定位丢失')
            print('Nav2, lidar and TF stop reasons PASS')
            return
        again()
        assert not request()['nav']['localized']
        wait(lambda: len(seeds) == 2)
        acknowledge(seeds[-1])
        wait(lambda: request()['nav']['localization']['phase'] == 'success')
        scan.ranges = [1.0] * 360
        again()
        wait(lambda: request()['nav']['localization']['phase'] == 'failed', 20)
        assert len(seeds) == 2
        scan.ranges = [1.]
        again()
        wait(lambda: '点不足' in request()['nav']['localization']['message'])
        rev = request()['grid']['rev']
        # Override an in-flight search. Its worker may finish after the manual seed.
        _, normal = fixture(tmp)
        scan.ranges = normal.ranges
        wait(lambda: request()['nav']['localization']['phase'] == 'matching')
        request('/nav/initial', dict(rev=rev, x=0., y=0., yaw=0.))
        wait(lambda: len(seeds) == 3)
        acknowledge(seeds[-1])
        wait(lambda: request()['nav']['localized'])
        assert request()['nav']['localization']['phase'] == 'manual'
        before = time.monotonic()
        wait(lambda: time.monotonic()-before > 1.)
        assert len(seeds) == 3 and request()['nav']['localized']
        again()
        wait(lambda: request()['nav']['localization']['phase'] == 'matching')
        wheel.twist.twist.angular.z = .35
        wait(lambda: request()['nav']['localization']['phase'] == 'failed')
        assert not request()['nav']['localized']
        wheel.twist.twist.angular.z = 0.
        again()
        wait(lambda: request()['nav']['localization']['phase'] == 'matching')
        request('/nav/stop', {})
        wait(lambda: not request()['stopping'])
        assert request()['nav']['localization']['phase'] == 'idle'
        assert len(seeds) == 3 and commands and all(
            not (msg.linear.x or msg.angular.z) for msg in commands)
    finally:
        proc.terminate()
        proc.wait(timeout=15)
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--connection', action='store_true')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        run(Path(folder), args.connection)
    print('Navigation connection PASS' if args.connection else 'Automatic localization PASS')

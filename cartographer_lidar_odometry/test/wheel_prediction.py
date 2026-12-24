"""Compare native and LiDAR-only prediction in a synthetic, featureless corridor."""

import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


def run(directory, fused):
    node = rclpy.create_node('wheel_prediction_test')
    laser = node.create_publisher(LaserScan, '/test_scan', 5)
    wheels = node.create_publisher(Odometry, '/test_wheels', 32)
    poses = []
    node.create_subscription(Odometry, '/test_odom', poses.append, 10)
    args = [
        'ros2',
        'launch',
        'cartographer_lidar_odometry',
        'lidar_odometry.launch.py',
        'publish_tf:=false',
        'scan_topic:=/test_scan',
        'wheel_odom_topic:=/test_wheels',
        'odom_topic:=/test_odom',
    ]
    if not fused:
        args.append('use_odometry:=false')
    log = directory / ('fusion.log' if fused else 'laser.log')
    with log.open('w') as out:
        proc = subprocess.Popen(
            args, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
        )

    def wait(condition, timeout=5):
        end = time.monotonic() + timeout
        while not condition():
            assert proc.poll() is None and time.monotonic() < end, log.read_text()[-1600:]
            rclpy.spin_once(node, timeout_sec=0.01)

    try:
        wait(
            lambda: (
                laser.get_subscription_count()
                and node.count_publishers('/test_odom')
                and (not fused or wheels.get_subscription_count())
            ),
            20,
        )
        assert bool(wheels.get_subscription_count()) == fused
        # Infinite walls at y=+/-0.8 m. Every scan is identical for forward travel.
        scan = LaserScan(
            angle_min=-math.pi,
            angle_max=math.pi,
            angle_increment=math.pi / 180,
            time_increment=0.0002,
            range_min=0.1,
            range_max=10.0,
        )
        scan.header.frame_id = 'base_footprint'
        scan.ranges = [
            0.8 / max(abs(math.sin(math.radians(i))), 0.001) if abs(i) <= 105 else math.inf
            for i in range(-180, 181)
        ]
        # The output timestamp is the end of the valid sweep, not its first beam.
        last_beam = max(
            i for i, r in enumerate(scan.ranges) if scan.range_min <= r <= scan.range_max
        )
        duration_ns = round(last_beam * scan.time_increment * 1e9)
        wheel = Odometry(child_frame_id='base_footprint')
        wheel.header.frame_id = 'odom'
        wheel.pose.pose.orientation.w = 1.0
        # DDS discovery can precede data delivery. Warm up until a full round trip.
        base = node.get_clock().now().nanoseconds - 8000000000
        for j in range(100, 0, -1):
            scan.header.stamp = Time(nanoseconds=base - j * 80000000).to_msg()
            laser.publish(scan)
            end = time.monotonic() + 0.05
            wait(lambda: poses or time.monotonic() >= end)
            if poses:
                break
        assert poses, log.read_text()[-1600:]
        # Three seconds without scans. New wheel speed must not apply to the gap.
        base = Time.from_msg(poses[-1].header.stamp).nanoseconds + 3000000000
        poses.clear()
        for i in range(51):
            stamp = base + i * 80000000
            if not 26 <= i < 36:
                for j in range(4):
                    t = stamp + (j - 2) * 20000000
                    wheel.header.stamp = Time(nanoseconds=t).to_msg()
                    # Non-zero origin; after the gap the wheel odometry process has reset.
                    origin = 12.0 if i < 36 else -5.0
                    wheel.pose.pose.position.x = origin + 0.25 * (t - base) * 1e-9
                    wheels.publish(wheel)
                if i == 15:
                    wheels.publish(wheel)  # duplicate
                    wheel.header.stamp = Time(nanoseconds=t - 100000000).to_msg()
                    wheels.publish(wheel)  # late
            end = time.monotonic() + 0.018
            wait(lambda: time.monotonic() >= end)
            scan.header.stamp = Time(nanoseconds=stamp - duration_ns).to_msg()
            laser.publish(scan)
            wait(
                lambda: (
                    poses and abs(Time.from_msg(poses[-1].header.stamp).nanoseconds - stamp) < 200
                )
            )
        assert all(
            p.header.frame_id == 'odom' and p.child_frame_id == 'base_footprint' for p in poses
        )
        xs = [p.pose.pose.position.x for p in poses]
        assert abs(xs[0]) < 0.1, xs
        assert all(math.isfinite(x) and abs(x) < 2 for x in xs)
        assert max(abs(b - a) for a, b in zip(xs, xs[1:])) < 0.12, xs
        print(
            'wheel' if fused else 'laser',
            'x at start, before/after gap, end:',
            [round(x, 3) for x in (xs[0], xs[-26], xs[-16], xs[-1])],
        )
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        node.destroy_node()
    lines = log.read_text()
    activations = lines.count('Cartographer wheel prediction active')
    assert activations == (2 if fused else 0), lines[-1500:]
    assert lines.count('Wheel odometry timed out') == (1 if fused else 0), lines[-1500:]
    return xs


if __name__ == '__main__':
    os.environ.update(ROS_DOMAIN_ID='173', ROS_LOCALHOST_ONLY='1')
    with tempfile.TemporaryDirectory() as tmp:
        rclpy.init()
        try:
            laser = run(Path(tmp), False)
            fused = run(Path(tmp), True)
            assert fused[-26] - fused[0] > laser[-26] - laser[0] + 0.12
            assert fused[-1] - fused[-16] > laser[-1] - laser[-16] + 0.08
        finally:
            rclpy.shutdown()
    print('Native wheel prediction, fallback and resumption PASS')

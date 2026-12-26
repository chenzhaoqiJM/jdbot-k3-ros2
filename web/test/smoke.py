"""Run with the built workspace sourced. Fake ros2 launch, no serial hardware."""
from http.client import HTTPConnection
import io
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time
import zipfile
from urllib.error import HTTPError, URLError
from urllib.request import build_opener, ProxyHandler, Request

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan


def test_web():
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="142")
    rclpy.init()
    node = rclpy.create_node("jdbot_web_test")
    odom = node.create_publisher(Odometry, "/web_test/odom", 1)
    commands = []
    node.create_subscription(Twist, "/web_test/cmd",
                             lambda m: commands.append((m.linear.x, m.angular.z)), 10)
    feedback = Odometry()
    timer = node.create_timer(0.04, lambda: odom.publish(feedback))
    binary = Path(get_package_prefix("jdbot_web")) / "lib/jdbot_web/jdbot_web"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = str(sock.getsockname()[1])
    host = "http://127.0.0.1:" + port
    http = build_opener(ProxyHandler({}))

    def request(path, data=None, expected=200, origin=host):
        body = None if data is None else json.dumps(data).encode()
        req = Request(host + path, body, {"Content-Type": "application/json", "Origin": origin})
        try:
            with http.open(req, timeout=1) as resp:
                assert resp.status == expected
                return json.load(resp)
        except HTTPError as exc:
            assert exc.code == expected, (path, exc.code, exc.read())

    def wait_for(check, timeout=6):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            try:
                if check():
                    return
            except URLError:
                pass
        raise AssertionError(f"timeout, received {commands}")

    with tempfile.TemporaryDirectory() as tmp:
        shim = Path(tmp) / "ros2"
        log = Path(tmp) / "launch.log"
        shim.write_text('#!/bin/sh\necho "$@" >> launch.log\nexec sleep 45\n')
        (Path(tmp) / "room.pgm").write_bytes(b"P5\n3 1\n255\n\xfe\xcd\x00")
        (Path(tmp) / "room.yaml").write_text(
            "image: room.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nfree_thresh: 0.25\n")
        (Path(tmp) / "broken.yaml").write_text("image: missing.pgm\n")
        shim.chmod(0o700)
        env = dict(os.environ, HOME=tmp, JDBOT_NETWORK_DIR=tmp, JDBOT_BIND="127.0.0.1", JDBOT_CLIENT="lan",
                   JDBOT_MAPS=tmp, JDBOT_PORT=port, PATH=tmp + ":" + os.environ["PATH"])
        proc = subprocess.Popen([binary, "--ros-args", "-r", "/cmd_vel:=/web_test/cmd",
                                 "-r", "/odom_base:=/web_test/odom"], env=env)
        try:
            wait_for(lambda: request("/state")["online"])
            # Keep the Web chassis launch in sync with the K3 mapping and navigation guide.
            guide = Path(__file__).resolve().parents[2] / "car-ydlidar-simple.md"
            commands_in_guide = [line.split()[1:] for line in guide.read_text().splitlines()
                                 if line.startswith("ros2 launch jdbot_base_bringup start_control_esp32_c6.")]
            assert len(commands_in_guide) == 2
            wait_for(lambda: log.exists() and log.read_text().strip())
            assert all(log.read_text().split() == cmd for cmd in commands_in_guide)
            # A second source on the same subnet can use the numeric or mDNS address.
            for name, status in [("127.0.0.1", 200), (socket.gethostname() + ".local", 200),
                                 ("foreign.example", 403), ("127.0.0.2", 403)]:
                conn = HTTPConnection("127.0.0.1", int(port), timeout=2,
                                      source_address=("127.0.0.2", 0))
                try:
                    conn.request("GET", "/state", headers={"Host": name + ":" + port})
                    assert conn.getresponse().status == status, name
                finally:
                    conn.close()
            request("/start", {}, 403, "http://foreign.example")
            request("/save", {"name": "no_map"}, 409)
            limits = request("/state")["limits"]
            assert limits["linear"]["initial"] == .25 and limits["angular"]["initial"] == .50
            for bad in [dict(linear=.51), dict(linear=-.1), dict(angular=1.51), dict(angular=0)]:
                request("/drive", dict(id="test", seq=1, stamp=request("/state")["stamp"],
                                       x=1, z=1, **bad), 409)
            custom = dict(linear=.16, angular=.85)
            cases = [
                (1, 0, {}, (.25, 0)), (0, 1, {}, (0, .5)),
                (0, -1, {}, (0, -.5)), (-1, 0, {}, (-.25, 0)),
                (0, 1, custom, (0, .85)), (0, -1, custom, (0, -.85)),
                (1, -1, custom, (.16, -.85)), (-1, 0, custom, (-.16, 0)),
            ]
            for i, (x, z, speeds, expected) in enumerate(cases):
                cmd = dict(id="test", seq=i, stamp=request("/state")["stamp"], x=x, z=z, **speeds)
                sent = time.monotonic()
                request("/drive", cmd)
                wait_for(lambda: commands and commands[-1] == expected)
                request("/drive", cmd, 409)
                if i != len(cases) - 1:  # Last direction tests the server's deadman timeout.
                    request("/drive", dict(x=0, z=0))
                wait_for(lambda: commands[-1] == (0, 0), timeout=1)
                if i == len(cases) - 1:
                    assert .35 <= time.monotonic() - sent < .55
                request("/drive", dict(cmd, seq=i + 1), 409)
            # A delayed state can still be used briefly, but never overrides a stop.
            stamp = request("/state")["stamp"]
            wait_for(lambda: request("/state")["stamp"] - stamp >= 490)
            delayed = dict(id="test", seq=20, stamp=stamp, x=1, z=0)
            request("/drive", delayed)
            wait_for(lambda: commands[-1] == (.25, 0))
            wait_for(lambda: commands[-1] == (0, 0), timeout=.35)
            request("/drive", dict(delayed, seq=21), 409)
            stamp = request("/state")["stamp"]
            wait_for(lambda: request("/state")["stamp"] - stamp >= 620)
            request("/drive", dict(delayed, stamp=stamp, seq=22), 409)
            # Isolate system networking and emulate the privileged handshake.
            switch = dict(packet='test')
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
                server.bind(str(Path(tmp) / 'control.sock'))
                server.listen(1)
                server.settimeout(2)
                feedback.twist.twist.linear.x = .12
                wait_for(lambda: request('/state')['v'] > .1)
                request('/network', dict(switch, stamp=request('/state')['stamp']))
                with server.accept()[0] as conn:
                    conn.settimeout(2)
                    assert conn.recv(64) == b'test'
                    conn.sendall(b'ready')
                    wait_for(lambda: request('/network')['result'] == 'braking')
                    commands.clear()
                    wait_for(lambda: len(commands) >= 10)
                    assert all(v == (0, 0) for v in commands)
                    assert request('/network')['result'] == 'braking'
                    request('/drive', dict(delayed, seq=23, stamp=request('/state')['stamp']), 409)
                    request('/start', {}, 409)
                    feedback.twist.twist.linear.x = 0.
                    start = time.monotonic()
                    wait_for(lambda: request('/network')['result'] == 'changing')
                    assert time.monotonic() - start >= .59 and conn.recv(64) == b'go'
                    old = request('/state')['stamp']
                    conn.sendall(b'ok')
                    wait_for(lambda: not request('/state')['switching'])
                    request('/drive', dict(delayed, seq=24, stamp=old), 409)
                request('/network', dict(switch, stamp=request('/state')['stamp']))
                with server.accept()[0] as conn:
                    conn.settimeout(2)
                    assert conn.recv(64) == b'test'
                    timer.cancel()
                    conn.sendall(b'ready')
                    wait_for(lambda: request('/network')['result'] == 'unsafe')
                    assert not conn.recv(64)
                    timer.reset()
                    wait_for(lambda: request('/state')['online'])
            keys = [item["key"] for item in request("/maps")]
            assert "saved/room" in keys and "saved/broken" not in keys
            entry = next(m for m in request("/maps") if m["key"] == "saved/room")
            assert entry["editable"] and entry["resolution"] == .05
            original = (Path(tmp) / "room.pgm").read_bytes()
            with http.open(host + "/maps/image/saved/room", timeout=2) as resp:
                assert resp.read() == original
            request("/maps/image/saved/invalid", expected=409)
            request("/maps/rename", {"key": "saved/room", "name": "../test"}, 409)
            request("/maps/trash", {"key": "package/my_map"}, 409)
            conflict = Path(tmp) / "occupied.pgm"
            conflict.symlink_to("missing")
            request("/maps/rename", {"key": "saved/room", "name": "occupied"}, 409)
            assert conflict.is_symlink()
            duplicate = Path(tmp) / "duplicate.yaml"
            duplicate.write_text((Path(tmp) / "room.yaml").read_text())
            request("/maps/trash", {"key": "saved/room"}, 409)
            duplicate.unlink()
            renamed = request("/maps/rename", {"key": "saved/room", "name": "hall"})
            assert renamed == {"key": "saved/hall"}
            assert not (Path(tmp) / "room.yaml").exists()
            assert "image: hall.pgm" in (Path(tmp) / "hall.yaml").read_text()
            with http.open(host + "/maps/zip/saved/hall", timeout=2) as resp:
                with zipfile.ZipFile(io.BytesIO(resp.read())) as archive:
                    assert set(archive.namelist()) == {"hall.yaml", "hall.pgm"}
                    assert archive.read("hall.pgm") == original
                    assert b"image: hall.pgm" in archive.read("hall.yaml")
            trashed = request("/maps/trash", renamed)
            assert trashed == {"key": "trash/hall"}
            assert request("/maps/trash")[0]["key"] == "trash/hall"
            assert all(m["key"] != "saved/hall" for m in request("/maps"))
            request("/nav/start", {"map": "trash/hall"}, 409)
            request("/maps/restore", dict(trashed, name="occupied"), 409)
            assert request("/maps/restore", dict(trashed, name="room")) == {"key": "saved/room"}
            assert not request("/maps/trash")
            assert (Path(tmp) / "room.pgm").read_bytes() == original
            selection = {"map": "saved/room"}
            config = Path(get_package_share_directory("jdbot_navigation")) / "config"
            theta, smac = "jdbot_diff_mppi_theta.yaml", "jdbot_diff_mppi_smac.yaml"
            dev, rpp = "jdbot_diff_dev.yaml", "jdbot_diff_rpp.yaml"
            for invalid in ("", "jdbot_k3_diff.yaml", "rpp_track.yaml", "../" + rpp, str(config / theta)):
                request("/nav/start", dict(selection, params=invalid), 409)
            assert not request("/state")["nav"]["map"]
            assert "start_ydlidar" not in log.read_text()
            request("/nav/start", {"map": "../room.yaml"}, 409)
            request("/start", {"mapping_mode": "unknown"}, 409)
            assert "start_ydlidar" not in log.read_text()
            request("/start", {})
            assert request("/state")["mapping_mode"] == "lidar"
            request("/network", dict(switch, stamp=request("/state")["stamp"]), 409)
            request("/nav/start", selection, 409)
            request("/start", {}, 409)
            laser = node.create_publisher(LaserScan, "/scan", 1)
            node.create_timer(.05, lambda: laser.publish(LaserScan(ranges=[1.0])))
            grids = node.create_publisher(
                OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            wait_for(lambda: request("/state")["slam"] and grids.get_subscription_count())
            wait_for(lambda: "launch jdbot_slam cartographer.launch.py" in log.read_text().splitlines())
            frame = OccupancyGrid()
            frame.header.frame_id = "map"
            frame.info.resolution = .05
            frame.info.height = 240
            for width in (320, 321, 322):
                frame.info.width = width
                frame.info.origin.position.x = -float(width)
                frame.data = [0] * (width * frame.info.height)
                grids.publish(frame)
            wait_for(lambda: (request("/state")["grid"] or {}).get("width") == 322)
            grid = request("/state")["grid"]
            assert grid["x"] == -322
            with http.open(host + "/map.png", timeout=2) as resp:
                assert struct.unpack(">II", resp.read()[16:24]) == (322, 240)
            request("/stop", {})
            wait_for(lambda: not request("/state")["stopping"])
            assert request("/state")["grid"] == grid
            wheel_launch = "launch jdbot_slam cartographer_wheel_odom.launch.py"
            for mode, command in (
                ("fused_loop", wheel_launch + " loop_closure:=true"),
                ("fused_toolbox", "launch jdbot_slam cartographer_slam_toolbox.launch.py"),
                ("fused", wheel_launch),
            ):
                before = len(log.read_text().splitlines())
                request("/start", {"mapping_mode": mode})
                request("/start", {"mapping_mode": "lidar"}, 409)
                assert request("/state")["mapping_mode"] == mode
                wait_for(lambda: command in log.read_text().splitlines()[before:])
                grids.publish(frame)
                wait_for(lambda: request("/state")["ready"])
                request("/stop", {})
                wait_for(lambda: not request("/state")["stopping"])
            request("/nav/start", selection)  # Old clients omit params and localization.
            request("/network", dict(switch, stamp=request("/state")["stamp"]), 409)
            assert request("/state")["grid"] is None
            assert request("/state")["nav"]["params"] == theta
            assert request("/state")["nav"]["method"] == "ofl"
            request("/nav/start", dict(selection, params=dev), 409)
            request("/maps/trash", {"key": "saved/room"}, 409)
            request("/maps/rename", {"key": "saved/room", "name": "active"}, 409)
            request("/start", {}, 409)
            request("/nav/start", selection, 409)
            request("/nav/goal", {}, 409)
            request("/save", {"name": "nav_map"}, 409)
            odom_command = "launch cartographer_lidar_odometry lidar_odometry.launch.py use_odometry:="
            assert request("/state")["nav"]["odom_mode"] == "fused"
            assert request("/state")["nav"]["use_wheel_odom"]
            wait_for(lambda: odom_command + "true" in log.read_text().splitlines())
            assert "web_nav.launch.xml" not in log.read_text()
            sample = Odometry(child_frame_id="base_footprint")
            sample.header.frame_id = "odom"
            lidar_odom = node.create_publisher(Odometry, "/odom", 1)
            node.create_timer(.05, lambda: lidar_odom.publish(sample))
            adjusted = Path(tmp) / ".cache/jdbot_web/navigation.yaml"
            command = f"launch jdbot_web web_nav.launch.xml map:={adjusted} params:={config}/"
            wait_for(lambda: command + theta + " localization:=ofl use_composition:=True"
                     in log.read_text().splitlines())
            assert "free_thresh: 0.19" in adjusted.read_text()
            assert str(Path(tmp) / "room.pgm") in adjusted.read_text()
            assert "free_thresh: 0.25" in (Path(tmp) / "room.yaml").read_text()
            assert request("/state")["nav"]["odom"]
            request("/nav/stop", {})
            wait_for(lambda: not request("/state")["stopping"])
            assert not request("/state")["nav"]["map"]
            assert not request("/state")["nav"]["params"]
            request("/nav/start", dict(selection, localization="prism_loc"), 409)
            request("/nav/start", dict(selection, odom_mode="unknown"), 409)
            assert not request("/state")["nav"]["map"]
            before = len(log.read_text().splitlines())
            request("/nav/start", dict(selection, odom_mode="cartographer"))
            nav = request("/state")["nav"]
            assert nav["odom_mode"] == "cartographer" and not nav["use_wheel_odom"]
            wait_for(lambda: command + theta + " localization:=ofl use_composition:=True"
                     in log.read_text().splitlines()[before:])
            launched = log.read_text().splitlines()[before:]
            assert launched.count("launch jdbot_slam cartographer_odom.launch.py") == 1
            assert not any("lidar_odometry.launch.py" in line for line in launched)
            request("/nav/stop", {})
            wait_for(lambda: not request("/state")["stopping"])
            for params, method in ((smac, "ofl"), (dev, "ofl_prism"), (rpp, "amcl")):
                request("/nav/start", dict(selection, params=params, localization=method,
                                           use_composition=False,
                                           **({"use_wheel_odom": False} if method == "ofl"
                                              else {"odom_mode": "lidar"})))
                assert request("/state")["nav"]["odom_mode"] == "lidar"
                assert not request("/state")["nav"]["use_wheel_odom"]
                wait_for(lambda: odom_command + "false" in log.read_text().splitlines())
                assert request("/state")["nav"]["params"] == params
                assert request("/state")["nav"]["method"] == method
                wait_for(lambda: command + params + f" localization:={method} use_composition:=False"
                         in log.read_text().splitlines())
                request("/nav/stop", {})
                wait_for(lambda: not request("/state")["stopping"])
                assert not request("/state")["nav"]["params"]
        finally:
            proc.terminate()
            proc.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    test_web()
    print("PASS")

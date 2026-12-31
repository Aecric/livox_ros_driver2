"""After sourcing the ROS 2 overlay, run unshare -Urn python3 test/fixed_ip_ros2.py."""

import argparse
import binascii
from collections import Counter
import json
import math
from pathlib import Path
import tempfile
import argparse
import os
import select
import signal
import socket
import struct
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu, PointCloud2


def ip(*args):
    subprocess.run(['ip', *args], check=True)


def udp(address, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((address, port))
    return sock


def send_data(sender, destination, data_type, payload):
    # One point or IMU sample, with an unsynchronized clock.
    header = struct.pack('<BHHHHBBB24x', 0, 36 + len(payload), 100, 1, 0, 0, data_type, 0)
    sender.sendto(header + payload, destination)


def ack_config(sock, request, sender):
    header = bytearray(request[:18])
    data = bytes(3)  # success, no failed key
    struct.pack_into('<H', header, 2, 24 + len(data))
    header[10:12] = bytes([1, 1])  # ACK from lidar
    checksums = struct.pack('<HI', binascii.crc_hqx(header, 65535), binascii.crc32(data))
    sock.sendto(header + checksums + data, sender)


def exercise(node, targets, senders, mode):
    seen = Counter()

    merge = mode != 'off'
    clouds = {}
    matched = set()
    pitch = math.radians(22.06)
    expected = {
        1: (1, 2, 3),
        2: (2, -math.cos(pitch) - 3 * math.sin(pitch) - 0.6395,
            -math.sin(pitch) + 3 * math.cos(pitch) - 0.2591),
    }
    if mode == 'custom':
        expected[2] = (1.25, -3.5, 2.125)  # +90 degrees roll, then translate

    def record(msg, topic):
        if merge and not isinstance(msg, Imu):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            assert msg.header.frame_id == 'livox_frame'
            if isinstance(msg, CustomMsg):
                assert msg.timebase == stamp and msg.point_num == len(msg.points)
                pts = [(p.x, p.y, p.z, p.reflectivity, p.offset_time) for p in msg.points]
            else:
                assert msg.point_step == 26
                pts = [(x, y, z, int(r), round(t * 1e9))
                       for x, y, z, r, _, _, t in struct.iter_unpack('<ffffBBd', msg.data)]
            assert pts and pts[0][-1] == 0
            assert all(a[-1] <= b[-1] for a, b in zip(pts, pts[1:]))
            for x, y, z, marker, _ in pts:
                assert math.dist((x, y, z), expected[marker]) < 1e-5, (marker, x, y, z)
            pair = clouds.setdefault(stamp, {})
            pair[topic] = pts
            if len(pair) == 2:
                assert pair['lidar'] == pair['pointcloud']
                matched.add(frozenset(p[3] for p in pts))
        seen[topic] += 1

    topics = {
        Imu: ['imu', 'imu_192_168_1_12'],
        CustomMsg: ['lidar'] if merge else ['lidar_192_168_2_100', 'lidar_192_168_1_12'],
        PointCloud2: (['pointcloud'] if merge else
                      ['pointcloud_192_168_2_100', 'pointcloud_192_168_1_12']),
    }
    for kind, names in topics.items():
        for topic in names:
            node.create_subscription(kind, '/livox/' + topic, lambda m, t=topic: record(m, t),
                                     qos_profile_sensor_data)

    keys = {1: [], 2: []}
    dropped = False
    start = time.monotonic()
    while time.monotonic() - start < 10:
        for sock in select.select(list(targets), [], [], 0.006)[0]:
            request, peer = sock.recvfrom(1500)
            host, i = targets[sock]
            assert peer == (host, 56100 + i), peer
            assert struct.unpack_from('<H', request, 8)[0] == 0x100  # configuration
            key = struct.unpack_from('<H', request, 28)[0]
            if key == 5:  # state, point and IMU destinations
                for offset, port in [(32, 56200), (44, 56300), (56, 56400)]:
                    assert struct.unpack_from('<4sHH', request, offset) == (
                        socket.inet_aton(host), port + i, port)
                if i == 2 and not dropped:
                    dropped = True  # require a unicast retry for just this device
                    continue
            keys[i].append(key)
            ack_config(sock, request, peer)

        for point, imu, host, i, marker in senders:
            if merge and marker == 1 and 2 < time.monotonic() - start < 3.3:
                continue  # secondary-only fallback must still use the primary coordinate frame
            send_data(point, (host, 56300 + i), 1, struct.pack('<iiiBB', 1000, 2000, 3000, marker, 0))
            send_data(imu, (host, 56400 + i), 0, bytes(24))
        for _ in range(12):
            rclpy.spin_once(node, timeout_sec=0)
        if time.monotonic() - start > 4 and len(keys[2]) >= 6:
            break

    assert ':56000 ' not in subprocess.check_output(['ss', '-uln'], text=True)
    assert dropped and all(sorted(v) == [0, 1, 5, 18, 26, 28] for v in keys.values()), keys
    assert 'livox_dual_merger' not in node.get_node_names()
    published = {t for t, _ in node.get_publisher_names_and_types_by_node('livox_dual_publisher', '/')
                 if t.startswith('/livox/')}
    wanted = {'/livox/' + t for names in topics.values() for t in names}
    assert published == wanted, published
    assert {'/livox/' + name for name in seen} == wanted, seen
    if merge:
        assert {1, 2} in matched and {2} in matched, matched
    print('Received', dict(seen))


def simulated_network():
    interfaces = json.loads(subprocess.check_output(['ip', '-j', 'link', 'show']))
    if len(interfaces) != 1 or interfaces[0]['ifname'] != 'lo' or 'UP' in interfaces[0]['flags']:
        raise SystemExit('Run with unshare -Urn in an empty network namespace.')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    ip('link', 'set', 'lo', 'up', 'multicast', 'on')
    targets = {}
    senders = []
    for i, (lidar, host) in enumerate([('192.168.2.100', '192.168.2.10'),
                                      ('192.168.1.12', '192.168.1.10')], 1):
        ip('link', 'add', f'sim{i}', 'type', 'dummy')
        ip('link', 'set', f'sim{i}', 'up')
        ip('addr', 'add', host + '/24', 'dev', f'sim{i}')
        ip('addr', 'add', lidar + '/32', 'dev', 'lo')
        targets[udp(lidar, 56100)] = (host, i)
        senders.append((udp(lidar, 56300), udp(lidar, 56400), host, i, i))
    return targets, senders


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['default', 'custom', 'off'], default='default')
    mode = parser.parse_args().mode
    targets, senders = simulated_network()
    extra = '192.168.1.99'
    ip('addr', 'add', extra + '/32', 'dev', 'lo')
    senders.append((udp(extra, 56300), udp(extra, 56400), '192.168.1.10', 2, 99))

    rclpy.init()
    node = rclpy.create_node('check_dual')
    with tempfile.TemporaryDirectory() as directory:
        command = ['ros2', 'launch', 'livox_ros_driver2', 'msg_MID360_MID360l_VIR_launch.py']
        if mode != 'default':
            path = Path(__file__).resolve().parents[1] / 'config/mixed_MID360_MID360l_VIR_config.json'
            config = json.loads(path.read_text())
            config['lidar_configs'].reverse()
            merge = config['pointcloud_merge']
            merge['enabled'] = mode != 'off'
            merge['secondary_to_primary'] = dict(x_m=0.25, y_m=-0.5, z_m=0.125,
                                                 roll_deg=90, pitch_deg=0, yaw_deg=0)
            override = Path(directory) / 'dual.json'
            override.write_text(json.dumps(config))
            command.append('user_config_path:=' + str(override))
        proc = subprocess.Popen(command, start_new_session=True)
        try:
            exercise(node, targets, senders, mode)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()

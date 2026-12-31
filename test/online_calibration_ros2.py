"""After sourcing the overlay, run unshare -Urn python3 test/online_calibration_ros2.py."""

from contextlib import contextmanager
import json
from pathlib import Path
import select
import signal
import struct
import subprocess
import tempfile
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger

from fixed_ip_ros2 import ack_config, send_data, simulated_network


TRANSLATION = np.array([0.07, -0.58, -0.32])
ROTATION = Rotation.from_euler('xyz', [1.4, 19.76, -87.3], degrees=True).as_matrix()
PREFIX = '/livox_calibration/'


def room(rng, secondary, flat, count=96*4):
    """Independent ray casts with different vertical FOVs, noise and outliers."""
    rotation = ROTATION if secondary else np.eye(3)
    origin = TRANSLATION if secondary else np.zeros(3)
    if flat:
        points = rng.uniform(-4, 4, (count, 3))
        points[:, 2] = -1.25 + rng.normal(0, 0.008, count)
        return (points - origin) @ rotation
    yaw = rng.uniform(-np.pi, np.pi, count)
    low, high = (-10, 34) if secondary else (-7, 52)
    pitch = np.radians(rng.uniform(low, high, count))
    rays = np.column_stack((np.cos(yaw)*np.cos(pitch), np.sin(yaw)*np.cos(pitch), np.sin(pitch)))
    directions = rays @ rotation.T
    walls = np.where(directions > 0, [6, 5, 2.6], [-6, -5, -1.25])
    distances = np.min((walls - origin)/directions, axis=1)
    distances += rng.normal(0, 0.012, count)
    distances[::19] = rng.uniform(1., 8., len(distances[::19]))
    return rays * distances[:, None]


def packets(points):
    raw = np.zeros(len(points), dtype=[('xyz', '<i4', 3), ('tag', '<u2')])
    raw['xyz'] = np.rint(points * 1000)
    for batch in raw.reshape(-1, 96):
        data = batch.tobytes()
        header = struct.pack('<BHHHHBBB24x', 0, 36 + len(data), 4800, len(batch), 0, 0, 1, 0)
        yield header + data


@contextmanager
def launch(name, *args, cwd=None):
    process = subprocess.Popen(['ros2', 'launch', 'livox_ros_driver2', name, *args],
                               cwd=cwd, start_new_session=True)
    try:
        yield
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=10)


def exercise(node, targets, senders, directory):
    rng = np.random.default_rng(50)
    status = {}
    previews = {}
    merged = []
    node.create_subscription(String, PREFIX+'status', lambda m: status.update(json.loads(m.data)), 10)
    for name in ('primary', 'secondary', 'initial'):
        node.create_subscription(PointCloud2, PREFIX+name,
                                 lambda m, k=name: previews.update({k: m}), 1)
    node.create_subscription(PointCloud2, '/livox/pointcloud', merged.append, qos_profile_sensor_data)
    save = node.create_client(Trigger, PREFIX+'save')
    reset = node.create_client(Trigger, PREFIX+'reset')

    def call(client):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done()
        return future.result()

    def stream_until(condition, flat=False, check_merge=False):
        start = time.monotonic()
        while not condition():
            assert time.monotonic() - start < 15, status
            for sock in select.select(list(targets), [], [], 0.004)[0]:
                request, peer = sock.recvfrom(1500)
                ack_config(sock, request, peer)
            for sock, _, host, index, marker in senders:
                dest = (host, 56300 + index)
                if check_merge:
                    send_data(sock, dest, 1, struct.pack('<iiiBB', 1000, 2000, 3000, marker, 0))
                else:
                    for packet in packets(room(rng, index == 2, flat)):
                        sock.sendto(packet, dest)
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0)

    # Use a disposable checkout so a simulated pose cannot reach the real config.
    root = Path(__file__).resolve().parents[1]
    (directory / 'package_ROS2.xml').write_bytes((root / 'package_ROS2.xml').read_bytes())
    source = directory / 'config/dual_calibration.json'
    source.parent.mkdir()
    original = (root / 'config/dual_calibration.json').read_bytes()
    source.write_bytes(original)
    output = directory / 'config/livox_dual_calibrated.json'
    with launch('calibrate_dual_lidar.launch.py', cwd=source.parent):
        assert not call(save).success
        stream_until(lambda: status.get('state') == 'REJECTED', flat=True)
        assert not call(save).success and not output.exists()
        assert call(reset).success
        stream_until(lambda: status.get('state') == 'READY' and len(previews) == 3)
        assert not merged and status['windows'] == 3
        assert status['overlap'] > 0.5 and status['plane_rmse_mm'] < 25
        assert status['initial_overlap'] < status['overlap']
        assert all(m.header.frame_id == 'livox_frame' and m.point_step == 12
                   and m.width > 500 for m in previews.values())
        assert call(save).success
        saved = output.read_bytes()
        assert not call(save).success and output.read_bytes() == saved
        assert source.read_bytes() == original
        config = json.loads(saved)
        actual = config['pointcloud_merge'].pop('secondary_to_primary')
        expected = json.loads(original)
        expected['pointcloud_merge']['enabled'] = True
        expected['pointcloud_merge'].pop('secondary_to_primary')
        assert config == expected
        translation = np.array([actual[k+'_m'] for k in ('x', 'y', 'z')])
        angles = [actual[k+'_deg'] for k in ('roll', 'pitch', 'yaw')]
        rotation = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
        error = np.linalg.norm(translation - TRANSLATION)
        angle = np.degrees(Rotation.from_matrix(rotation @ ROTATION.T).magnitude())
        print(f'Simulated error {error*1000:.2f} mm, {angle:.3f} deg')
        assert error < 0.01 and angle < 0.1
        time.sleep(2.5)
        assert 'READY' in call(save).message

    # Feed the generated JSON back into the real driver and check pose direction.
    with launch('msg_MID360_MID360l_VIR_launch.py', 'user_config_path:='+str(output)):
        stream_until(lambda: len(merged) >= 2, check_merge=True)
        xyz = np.array([1, 2, 3])
        observed = {marker: [x, y, z] for x, y, z, marker, *_ in
                    struct.iter_unpack('<ffffBBd', merged[-1].data)}
        assert np.allclose(observed[1], xyz)
        assert np.allclose(observed[2], rotation @ xyz + translation, atol=1e-5)


if __name__ == '__main__':
    targets, senders = simulated_network()
    rclpy.init()
    node = rclpy.create_node('check_online_calibration')
    try:
        with tempfile.TemporaryDirectory() as tmp:
            exercise(node, targets, senders, Path(tmp))
    finally:
        node.destroy_node()
        rclpy.shutdown()

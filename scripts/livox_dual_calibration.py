#!/usr/bin/env python3
"""Online extrinsic calibration for a stationary pair of fixed-IP Livox lidars."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from ipaddress import IPv4Address
import json
import os
from pathlib import Path
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

import dual_lidar_icp as icp


WINDOW = 10
REQUIRED = 3
STALE_SECONDS = 2.0


def read_config(path):
    config = json.loads(path.read_text(encoding='utf-8'))
    merge = config['pointcloud_merge']
    ips = [str(IPv4Address(merge[key])) for key in ('primary_ip', 'secondary_ip')]
    devices = config['lidar_configs']
    if (config['lidar_summary_info'].get('explicit_ip_only') is not True or
            ips[0] == ips[1] or sorted(ips) != sorted(d['ip'] for d in devices)):
        raise ValueError('Calibration needs two distinct fixed IPs matching lidar_configs')
    for device in devices:
        pose = device.get('extrinsic_parameter', {})
        if any(pose.get(key, 0) != 0 for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')):
            raise ValueError('Set both device extrinsic_parameter entries to zero')
    sync_ms = merge.get('max_sync_diff_ms', 80)
    if type(sync_ms) is not int or not 0 <= sync_ms <= 4294:
        raise ValueError('Invalid max_sync_diff_ms')
    timeout = merge.get('fallback_timeout_ms', 500)
    if type(timeout) is not int or not 0 <= timeout <= 4294967295:
        raise ValueError('Invalid fallback_timeout_ms')
    return config, ips, sync_ms * 1000000, icp.from_config(merge['secondary_to_primary'])


def save_config(config, transform, path):
    updated = deepcopy(config)
    updated['pointcloud_merge'].update(enabled=True, secondary_to_primary=icp.to_config(transform))
    # Publish a complete file atomically without replacing any existing path.
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8') as tmp:
        json.dump(updated, tmp, indent=2, allow_nan=False)
        tmp.write('\n')
        tmp.flush()
        os.link(tmp.name, path)


def read_xyz(msg, near, far):
    # The driver's XYZ fields are floats in a packed 26-byte point. Honor
    # offsets and row padding so independently published PointCloud2 works too.
    fields = {f.name: f for f in msg.fields}
    if (not msg.width or not msg.height or msg.row_step < msg.width * msg.point_step or
            len(msg.data) < msg.row_step * msg.height or
            any(k not in fields or fields[k].datatype != PointField.FLOAT32 or
                fields[k].count != 1 or fields[k].offset + 4 > msg.point_step for k in 'xyz')):
        raise ValueError('Expected a nonempty PointCloud2 with float32 x, y, z')
    dtype = '>f4' if msg.is_bigendian else '<f4'
    size = msg.width * msg.height
    sample = np.linspace(0, size-1, 12000, dtype=int) if size > 12000 else slice(None)
    xyz = np.column_stack([
        np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                   offset=fields[k].offset, strides=(msg.row_step, msg.point_step)
                   ).ravel()[sample] for k in 'xyz'])
    radius2 = np.einsum('ij,ij->i', xyz, xyz)
    return xyz[(radius2 >= near ** 2) & (radius2 <= far ** 2)]


def preview(header, xyz):
    msg = PointCloud2(header=header, height=1, width=len(xyz), is_dense=True,
                      point_step=12, row_step=len(xyz) * 12)
    msg.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate('xyz')]
    msg.data.frombytes(xyz.astype('<f4', copy=False).tobytes())
    return msg


class Calibration(Node):
    def __init__(self, worker):
        super().__init__('livox_calibration')
        self.worker = worker
        path = Path(self.declare_parameter('user_config_path', '').value).expanduser()
        self.config, ips, self.sync_ns, self.initial = read_config(path)
        default_output = path.parent / 'livox_dual_calibrated.json'
        output = self.declare_parameter('output_path', str(default_output)).value
        self.output = Path(output).expanduser().absolute()
        if self.output.resolve() == path.resolve():
            raise ValueError('Use a separate output_path for the calibrated configuration')
        if self.output.exists():
            self.get_logger().warning(f'{self.output} already exists, save will refuse to overwrite')
        self.near = self.declare_parameter('min_range_m', 1.0).value
        self.far = self.declare_parameter('max_range_m', 15.0).value
        if not 0 <= self.near < self.far <= 500:
            raise ValueError('Expected 0 <= min_range_m < max_range_m <= 500')
        self.job = None
        self.clear()
        self.status = self.create_publisher(String, '~/status', 1)
        # Only the calibration RViz instance subscribes to these temporary poses.
        self.transforms = self.create_publisher(TFMessage, '~/tf', 1)
        self.clouds = [self.create_publisher(PointCloud2, '~/' + topic, 1)
                       for topic in ('primary', 'secondary', 'initial')]
        for index, ip in enumerate(ips):
            topic = '/livox/pointcloud_' + ip.replace('.', '_')
            self.create_subscription(PointCloud2, topic, lambda msg, i=index: self.receive(msg, i),
                                     qos_profile_sensor_data)
        self.create_service(Trigger, '~/save', self.save)
        self.create_service(Trigger, '~/reset', self.reset)
        self.create_timer(0.1, self.poll)
        self.get_logger().info(f'Keep still. Estimating {ips[1]} -> {ips[0]}. Output {self.output}')

    def clear(self):
        if self.job is not None:
            self.job.cancel()
            self.job = None
        self.pending = [None, None]
        self.stamps = [None, None]
        self.pairs = deque(maxlen=WINDOW)
        self.history = deque(maxlen=REQUIRED)
        self.ready = None
        self.estimate = self.initial
        self.last_pair = self.last_solution = 0.
        self.last_warning = 0.

    def report(self, state, **details):
        data = dict(state=state, windows=len(self.history), **details)
        message = json.dumps(data, allow_nan=False)
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def receive(self, msg, index):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        previous = self.stamps[index]
        if previous is not None and stamp <= previous:
            if previous - stamp < 1000000000:
                return
            self.clear()  # sensor restart or a bag looping back
        self.stamps[index] = stamp
        self.pending[index] = msg
        if any(scan is None for scan in self.pending):
            return
        diff = self.stamps[0] - self.stamps[1]
        if abs(diff) > self.sync_ns:
            self.pending[0 if diff < 0 else 1] = None
            return
        a, b = self.pending
        self.pending = [None, None]
        try:
            pair = (read_xyz(a, self.near, self.far), read_xyz(b, self.near, self.far))
        except ValueError as exc:
            self.clear()
            self.report('REJECTED', reason=str(exc))
            return
        self.last_pair = time.monotonic()
        self.pairs.append(pair)
        self.publish_preview(a.header, *pair)

    def publish_preview(self, header, primary, secondary):
        for publisher, pose in zip(self.clouds, (None, self.estimate, self.initial)):
            if publisher.get_subscription_count():
                xyz = primary if pose is None else icp.apply(pose, secondary)
                publisher.publish(preview(header, xyz))
        if self.transforms.get_subscription_count():
            pose = TransformStamped(header=header, child_frame_id='livox_calibration_secondary')
            t, q = pose.transform.translation, pose.transform.rotation
            t.x, t.y, t.z = self.estimate[:3, 3].tolist()
            q.x, q.y, q.z, q.w = Rotation.from_matrix(self.estimate[:3, :3]).as_quat().tolist()
            self.transforms.publish(TFMessage(transforms=[pose]))

    def poll(self):
        now = time.monotonic()
        if now - self.last_pair > STALE_SECONDS:
            if self.last_pair:
                self.clear()
            if now - self.last_warning > 5:
                self.report('WAITING', reason='Check both raw per-IP topics and stamp difference')
                self.last_warning = now
            return
        if self.job is not None and self.job.done():
            self.finish()
            self.job = None
        if self.job is None and len(self.pairs) == WINDOW:
            # Never queue a backlog of registrations on slow hosts.
            self.window_end = self.last_pair
            self.job = self.worker.submit(icp.calibrate, list(self.pairs), self.initial)
            self.pairs.clear()

    def finish(self):
        self.ready = None
        try:
            candidate, metrics = self.job.result()
            if time.monotonic() - self.window_end > STALE_SECONDS:
                raise ValueError('Solution too old for live calibration')
            self.history.append(candidate)
            mean = icp.stable_mean(list(self.history))
            if mean is None:
                self.history.clear()
                self.history.append(candidate)
            elif len(self.history) == REQUIRED:
                self.ready = mean
                self.last_solution = self.window_end
            self.estimate = self.ready if self.ready is not None else candidate
            state = 'READY' if self.ready is not None else 'COLLECTING'
            self.report(state, secondary_to_primary=icp.to_config(self.estimate), **metrics)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.history.clear()
            self.estimate = self.initial
            self.report('REJECTED', reason=str(exc))

    def reset(self, request, response):
        self.clear()
        self.report('RESET')
        response.success = True
        response.message = 'Collecting new windows from the original initial pose'
        return response

    def save(self, request, response):
        if self.ready is None or time.monotonic() - self.last_solution > STALE_SECONDS:
            response.message = 'Wait for READY with fresh paired scans'
            return response
        try:
            save_config(self.config, self.ready, self.output)
        except (ValueError, OSError) as exc:
            response.message = f'Cannot save {self.output}: {exc}'
            return response
        response.success = True
        response.message = str(self.output)
        self.get_logger().info(f'Saved {self.output}')
        return response


def main():
    rclpy.init()
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            node = Calibration(worker)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

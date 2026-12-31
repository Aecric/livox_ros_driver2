"""Run with python3 -s test/test_dual_calibration.py after sourcing ROS 2."""

import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import dual_lidar_icp as icp
from livox_dual_calibration import read_config, read_xyz, save_config


CONFIG = ROOT / 'config/dual_calibration.json'


class DualCalibrationTest(unittest.TestCase):
    def test_pose_direction_and_wrap(self):
        pose = dict(x_m=1, y_m=2, z_m=3, roll_deg=0, pitch_deg=0, yaw_deg=90)
        transform = icp.from_config(pose)
        np.testing.assert_allclose(icp.apply(transform, np.array([1, 0, 0])), [1, 3, 3])
        self.assertEqual(icp.to_config(transform), pose)
        samples = [icp.from_config(dict(pose, yaw_deg=a)) for a in (179.95, -179.95, 180)]
        self.assertAlmostEqual(abs(icp.to_config(icp.stable_mean(samples))['yaw_deg']), 180)
        samples[1][0, 3] += 0.03
        self.assertIsNone(icp.stable_mean(samples))

    def test_config(self):
        config, ips, sync_ns, initial = read_config(CONFIG)
        self.assertEqual(ips, ['192.168.2.100', '192.168.1.12'])
        self.assertEqual(sync_ns, 80000000)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'config/livox_dual_calibrated.json'
            self.assertFalse(config['pointcloud_merge']['enabled'])
            save_config(config, initial, output)
            self.assertTrue(read_config(output)[0]['pointcloud_merge']['enabled'])
            self.assertFalse(config['pointcloud_merge']['enabled'])
            with self.assertRaises(FileExistsError):
                save_config(config, np.eye(4), output)
            config['lidar_configs'][1]['extrinsic_parameter']['x'] = 50
            output.write_text(json.dumps(config))
            with self.assertRaisesRegex(ValueError, 'extrinsic_parameter'):
                read_config(output)

    def test_padded_cloud_and_range(self):
        msg = PointCloud2(height=2, width=2, point_step=16, row_step=36, is_bigendian=True)
        msg.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('zyx')]
        for point in [(3, 2, 1), (0, 0, 0), (8, 0, 0), (0, np.nan, 0)]:
            msg.data.frombytes(struct.pack('>fff4x', *point))
            if len(msg.data) % msg.row_step == 32:
                msg.data.frombytes(bytes(4))
        np.testing.assert_array_equal(read_xyz(msg, 1, 5), [[1, 2, 3]])
        msg.data.pop()
        with self.assertRaises(ValueError):
            read_xyz(msg, 1, 5)

    def test_two_noisy_planes_leave_one_translation_unobservable(self):
        rng = np.random.default_rng(23)
        initial = read_config(CONFIG)[-1]
        truth = icp.from_config(dict(x_m=0.07, y_m=-0.58, z_m=-0.32,
                                     roll_deg=1.4, pitch_deg=19.76, yaw_deg=-87.3))

        def points():
            xyz = rng.uniform([-4, -4, -1], [5, 5, 4], (10000, 3))
            xyz[:5000, 0] = 5
            xyz[5000:, 2] = -1
            return xyz + rng.normal(0, 0.02, xyz.shape)

        pairs = [(points(), icp.apply(np.linalg.inv(truth), points())) for _ in range(10)]
        with self.assertRaisesRegex(ValueError, 'Degenerate geometry'):
            icp.calibrate(pairs, initial)


if __name__ == '__main__':
    unittest.main()

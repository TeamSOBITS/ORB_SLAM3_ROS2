#!/usr/bin/env python3
"""Compare ORB-SLAM3 odometry against the Int-Ball2 simulator ground truth.

Subscribes:
  /orbslam3/path        (nav_msgs/Path)  left camera (optical) poses in "map"
                                         = origin camera frame of the active map
  /nav/true/navigation  (ib2_msgs/Navigation) ground-truth body pose in iss_body

ORB-SLAM3 estimates the *camera* motion relative to an arbitrary origin, so each
map segment is aligned to the ground truth at its first pose, and the camera
motion is converted to body motion with Tbc (camera -> body, same as
config/stereo_imu.yaml). A shrinking path means the active map was reset or
replaced; a new segment (and alignment) starts there.

Writes one CSV row per SLAM pose and logs a summary every `report_period` s.
"""

import csv
import math
import os
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from ib2_msgs.msg import Navigation
from nav_msgs.msg import Path


def quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_to_T(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q.x, q.y, q.z, q.w)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def rot_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class OdomEval(Node):

    def __init__(self):
        super().__init__('orbslam3_odom_eval')
        # Left camera (cameraR_link, optical) -> body, from config/stereo_imu.yaml
        tbc = self.declare_parameter(
            'tbc', [1.0, 0.0, 0.0, -0.025,
                    0.0, 0.0, 1.0, 0.14,
                    0.0, -1.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 1.0]).value
        self.max_dt = self.declare_parameter('max_time_diff', 0.02).value
        self.report_period = self.declare_parameter('report_period', 5.0).value
        csv_path = os.path.expanduser(self.declare_parameter(
            'csv_path', '~/orbslam3_odom_eval.csv').value)

        self.Tbc = np.array(tbc, dtype=float).reshape(4, 4)
        self.Tcb = inv(self.Tbc)

        self.gt = deque(maxlen=2000)  # (t, T_world_body)
        self.last_path_len = 0
        self.last_t = None
        self.segment = 0
        self.align = None  # T_world_body0 * inv(T_body0_estimated)
        self.errors = []  # translation errors of the current segment

        self.csv_file = open(csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow([
            'stamp', 'segment',
            'est_x', 'est_y', 'est_z', 'gt_x', 'gt_y', 'gt_z',
            'err_trans_m', 'err_rot_deg', 'gt_dist_from_start_m'])
        self.get_logger().info(f'Writing {csv_path}')

        self.create_subscription(Navigation, '/nav/true/navigation', self.on_gt, 100)
        self.create_subscription(Path, '/orbslam3/path', self.on_path, 10)
        self.create_timer(self.report_period, self.report)

    def on_gt(self, msg):
        self.gt.append((stamp_sec(msg.pose.header.stamp),
                        pose_to_T(msg.pose.pose.position, msg.pose.pose.orientation)))

    def nearest_gt(self, t):
        if not self.gt:
            return None
        ts, T = min(self.gt, key=lambda g: abs(g[0] - t))
        return T if abs(ts - t) <= self.max_dt else None

    def on_path(self, msg):
        n = len(msg.poses)
        if n == 0:
            return
        if n < self.last_path_len:
            self.get_logger().warn(
                f'Map reset/new map detected (path {self.last_path_len} -> {n}); '
                f'segment {self.segment} RMSE {self.rmse():.3f} m over {len(self.errors)} poses')
            self.segment += 1
            self.align = None
            self.errors = []
        self.last_path_len = n

        pose = msg.poses[-1]
        t = stamp_sec(pose.header.stamp)
        if t == self.last_t:
            return
        self.last_t = t

        T_gt = self.nearest_gt(t)
        if T_gt is None:
            return

        # Camera pose in the map (origin camera c0) -> body motion:
        # T_b0'_b = Tbc * T_c0_c * Tcb, with b0' the body at the map origin.
        T_est_body = self.Tbc @ pose_to_T(pose.pose.position, pose.pose.orientation) @ self.Tcb

        if self.align is None:
            self.align = T_gt @ inv(T_est_body)
            self.start_gt = T_gt[:3, 3].copy()

        T_est = self.align @ T_est_body
        err_t = float(np.linalg.norm(T_est[:3, 3] - T_gt[:3, 3]))
        err_r = rot_angle_deg(T_est[:3, :3].T @ T_gt[:3, :3])
        dist = float(np.linalg.norm(T_gt[:3, 3] - self.start_gt))
        self.errors.append(err_t)

        self.csv.writerow([f'{t:.3f}', self.segment,
                           *[f'{v:.4f}' for v in T_est[:3, 3]],
                           *[f'{v:.4f}' for v in T_gt[:3, 3]],
                           f'{err_t:.4f}', f'{err_r:.3f}', f'{dist:.4f}'])
        self.last_err = (err_t, err_r, dist)

    def rmse(self):
        return math.sqrt(sum(e * e for e in self.errors) / len(self.errors)) if self.errors else float('nan')

    def report(self):
        self.csv_file.flush()
        if not self.errors:
            self.get_logger().info('Waiting for /orbslam3/path and ground truth...')
            return
        err_t, err_r, dist = self.last_err
        self.get_logger().info(
            f'seg {self.segment}: poses {len(self.errors)}, '
            f'err {err_t:.3f} m / {err_r:.2f} deg, RMSE {self.rmse():.3f} m, '
            f'GT moved {dist:.3f} m from segment start')

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OdomEval()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # SIGINT while taking a message raises this once the context is shut down.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

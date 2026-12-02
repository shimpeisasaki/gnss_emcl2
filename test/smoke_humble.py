"""Exercise the installed launch using synthetic ROS messages on a private domain."""

import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener


class Fixture(Node):
    def __init__(self):
        super().__init__('gnss_emcl2_fixture')
        self.map_pub = self.create_publisher(
            OccupancyGrid, '/localization/map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.gnss_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/gnss/map_pose', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/mcl_pose', self.receive_pose, 10)
        self.create_subscription(PoseArray, '/particlecloud', self.receive_cloud, 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self.odom_tf = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_count = 0
        self.cloud_count = 0

        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 100
        grid.info.resolution = 0.2
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [
            100 if x in (0, 60, 99) or y in (0, 65, 99) else 0
            for y in range(100) for x in range(100)
        ]
        self.map_pub.publish(grid)
        self.static_tf.sendTransform([
            self.transform('base_link', 'lidar', 0.0),
            self.transform('base_link', 'gnss_antenna_link', 0.3),
        ])

    def receive_pose(self, msg):
        assert msg.header.frame_id == 'map'
        assert math.isfinite(msg.pose.pose.position.x)
        self.pose_count += 1

    def receive_cloud(self, msg):
        assert msg.header.frame_id == 'map' and msg.poses
        self.cloud_count += 1

    def transform(self, parent, child, offset, stamp=None):
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.header.stamp = stamp or self.get_clock().now().to_msg()
        msg.transform.translation.x = offset
        msg.transform.rotation.w = 1.0
        return msg

    def fix(self, x, covariance=0.04, stamp=None):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp or self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.orientation.w = 1.0
        for index in (0, 7, 35):
            msg.pose.covariance[index] = covariance
        return msg

    def step(self, fix=None, initialize=False):
        stamp = self.get_clock().now().to_msg()
        self.odom_tf.sendTransform(self.transform('odom', 'base_link', 0.0, stamp))
        if initialize:
            self.initial_pub.publish(self.fix(0.0, stamp=stamp))
        if fix is not None:
            self.gnss_pub.publish(fix)
        scan = LaserScan()
        scan.header.frame_id = 'lidar'
        scan.header.stamp = stamp
        scan.angle_min = -math.pi
        scan.angle_increment = math.pi / 90.0
        scan.angle_max = math.pi
        scan.range_min = 0.1
        scan.range_max = 10.0
        scan.ranges = [
            min(
                2.0 / math.cos(angle) if math.cos(angle) > 0.01 else 10.0,
                3.0 / math.sin(angle) if math.sin(angle) > 0.01 else 10.0,
                10.0,
            )
            for angle in (scan.angle_min + scan.angle_increment * i for i in range(181))
        ]
        self.scan_pub.publish(scan)
        deadline = time.monotonic() + 0.1
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('Set ROS_LOCALHOST_ONLY=1 and use a dedicated ROS_DOMAIN_ID')
    log_path = Path(sys.argv[1])
    with log_path.open('w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'gnss_emcl2', 'gnss_emcl2.launch.py', 'log_level:=debug'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = Fixture()

        def updates():
            if launch.poll() is not None:
                raise RuntimeError(f'Launch exited with {launch.returncode}')
            return [
                tuple(map(float, row))
                for row in re.findall(
                    r'Applied GNSS fix, reliability ([0-9.e+-]+), density scale ([0-9.e+-]+), '
                    r'injection ([0-9.e+-]+)', log_path.read_text())
            ]

        try:
            for _ in range(60):
                node.step(initialize=True)
                if node.pose_count and node.cloud_count:
                    break
            assert node.pose_count > 0 and node.cloud_count > 0, 'Missing pose or cloud'
            assert not updates(), 'Used GNSS with no fixes'
            assert node.tf_buffer.can_transform('map', 'odom', Time()), 'Missing map to odom TF'

            for _ in range(12):
                node.step(node.fix(0.3))
            for _ in range(6):
                node.step()
            baseline = updates()
            assert baseline, 'Stable GNSS was ignored'

            duplicate = node.fix(4.3)
            node.step(duplicate)
            for _ in range(8):
                node.step(duplicate)
            after_jump = updates()
            assert len(after_jump) == len(baseline) + 1, 'Jump or duplicate was hard-gated/reused'
            assert 0.0 < after_jump[-1][0] < baseline[-1][0], 'Jump did not soften reliability'
            assert after_jump[-1][1] < baseline[-1][1], 'Jump did not reduce GNSS density'

            for _ in range(9):
                node.step(node.fix(0.3, covariance=25.0))
            after_uncertain = updates()
            assert len(after_uncertain) > len(after_jump), 'High-uncertainty GNSS was hard-gated'
            assert after_uncertain[-1][1] < baseline[-1][1], 'High covariance did not soften GNSS'

            for _ in range(18):
                node.step(node.fix(0.3))
            for _ in range(3):
                node.step()
            after_recovery = updates()
            assert len(after_recovery) > len(after_uncertain), 'GNSS updates stopped'
            assert after_recovery[-1][0] > after_jump[-1][0], 'Reliability did not recover'
            assert after_recovery[-1][1] > after_uncertain[-1][1], 'Density did not recover'

            for _ in range(12):
                node.step()
            assert updates() == after_recovery, 'Cached fix was fused again'
            print(f'PASS: poses={node.pose_count}, clouds={node.cloud_count}, '
                  f'GNSS updates={len(after_recovery)}')
            print(f'Baseline, jump, high covariance, recovery: '
                  f'{baseline[-1]}, {after_jump[-1]}, {after_uncertain[-1]}, {after_recovery[-1]}')
        finally:
            node.destroy_node()
            rclpy.shutdown()
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
            if launch.wait(timeout=15) != 0 and sys.exc_info()[0] is None:
                raise RuntimeError(f'Launch shutdown exited with {launch.returncode}')


if __name__ == '__main__':
    main()

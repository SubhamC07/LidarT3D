#!/usr/bin/env python3
"""Project nodding lidar scans into a fixed frame and accumulate full crank turns."""
from collections import deque
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


ACCUMULATION_REVOLUTIONS = 7


def transform_point(point, transform):
    """Transform a 3D point using a geometry_msgs Transform."""
    translation = transform.translation
    rotation = transform.rotation
    x, y, z = point
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    return (
        (1 - 2 * (qy * qy + qz * qz)) * x
        + 2 * (qx * qy - qz * qw) * y
        + 2 * (qx * qz + qy * qw) * z
        + translation.x,
        2 * (qx * qy + qz * qw) * x
        + (1 - 2 * (qx * qx + qz * qz)) * y
        + 2 * (qy * qz - qx * qw) * z
        + translation.y,
        2 * (qx * qz - qy * qw) * x
        + 2 * (qy * qz + qx * qw) * y
        + (1 - 2 * (qx * qx + qy * qy)) * z
        + translation.z,
    )


class CrankCycleAccumulator:
    """Detect complete crank turns from an unwrapped joint position."""

    def __init__(self):
        self.previous_position = None
        self.direction = 0.0
        self.progress = 0.0

    def update(self, position):
        if self.previous_position is None:
            self.previous_position = position
            return False

        delta = position - self.previous_position
        self.previous_position = position
        if self.direction == 0.0 and abs(delta) > 1e-12:
            self.direction = math.copysign(1.0, delta)
        if self.direction == 0.0:
            return False

        self.progress += max(0.0, self.direction * delta)
        if self.progress < 2 * math.pi:
            return False

        self.progress %= 2 * math.pi
        return True


class RevolutionPointAccumulator:
    """Accumulate scan points until a bounded number of crank turns complete."""

    def __init__(self, revolutions):
        if not isinstance(revolutions, int) or revolutions <= 0:
            raise ValueError('revolutions must be a positive integer')
        self.revolutions = revolutions
        self.completed_revolutions = 0
        self.points = []
        self.finished = False

    def add_scan(self, points):
        if self.finished:
            return False
        self.points.extend(points)
        return True

    def complete_revolution(self):
        if self.finished:
            return False
        self.completed_revolutions += 1
        self.finished = self.completed_revolutions >= self.revolutions
        return self.finished


class ScanToCloud(Node):
    """Publish per-scan points and a cloud accumulated over each crank turn."""

    def __init__(self):
        super().__init__('scan_to_cloud')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('crank_joint', 'crank_joint')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('points_topic', '/points')
        self.declare_parameter('accumulated_points_topic', '/points_accumulated')
        self.declare_parameter('transform_timeout_sec', 0.05)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.joint_state_topic = self.get_parameter('joint_state_topic').value
        self.crank_joint = self.get_parameter('crank_joint').value
        self.base_frame = self.get_parameter('base_frame').value
        self.accumulation_revolutions = ACCUMULATION_REVOLUTIONS
        self.transform_timeout = float(
            self.get_parameter('transform_timeout_sec').value
        )
        if self.accumulation_revolutions <= 0:
            raise ValueError('accumulation_revolutions must be a positive integer')
        if not math.isfinite(self.transform_timeout) or self.transform_timeout < 0:
            raise ValueError('transform_timeout_sec must be finite and non-negative')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.points_pub = self.create_publisher(
            PointCloud2, self.get_parameter('points_topic').value, 10
        )
        self.accumulated_pub = self.create_publisher(
            PointCloud2,
            self.get_parameter('accumulated_points_topic').value,
            10,
        )
        self.cycle = CrankCycleAccumulator()
        self.accumulator = RevolutionPointAccumulator(
            self.accumulation_revolutions
        )
        self.last_scan_stamp = None
        self.pending_scans = deque()
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.joint_sub = self.create_subscription(
            JointState, self.joint_state_topic, self.joint_callback, 10
        )
        self.scan_timer = self.create_timer(0.01, self.process_pending_scans)
        self.get_logger().info(
            f'Converting {self.scan_topic} into {self.base_frame}; '
            f'accumulating {self.accumulation_revolutions} turns from '
            f'{self.crank_joint}'
        )

    def joint_callback(self, msg):
        try:
            index = msg.name.index(self.crank_joint)
        except ValueError:
            return
        if index >= len(msg.position):
            self.get_logger().warning(
                f'{self.crank_joint} is named but has no position value'
            )
            return
        position = msg.position[index]
        if not math.isfinite(position):
            return
        if self.cycle.update(position):
            if self.accumulator.complete_revolution():
                self.publish_accumulated()
                self.get_logger().info(
                    f'Capture complete: accumulated '
                    f'{self.accumulator.completed_revolutions} crank turn(s) '
                    f'and {len(self.accumulator.points)} points'
                )

    def scan_callback(self, scan):
        if not scan.header.frame_id:
            self.get_logger().warning('Dropping scan with an empty frame_id')
            return
        if len(self.pending_scans) == 10:
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping oldest scan: TF processing is behind')
        self.pending_scans.append(scan)

    def process_pending_scans(self):
        if not self.pending_scans:
            return
        scan = self.pending_scans[0]
        if not scan.ranges:
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping scan with no ranges')
            return
        scan_values = (
            scan.time_increment,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        )
        if (
            not all(math.isfinite(value) for value in scan_values)
            or scan.time_increment < 0
            or scan.range_min > scan.range_max
        ):
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping scan with invalid angle/range/timing fields')
            return
        scan_start_ns = (
            scan.header.stamp.sec * 1_000_000_000
            + scan.header.stamp.nanosec
        )
        last_ray_time = Time(
            nanoseconds=scan_start_ns
            + round((len(scan.ranges) - 1) * scan.time_increment * 1_000_000_000),
            clock_type=self.get_clock().clock_type,
        )
        if not self.tf_buffer.can_transform(
            self.base_frame,
            scan.header.frame_id,
            last_ray_time,
            timeout=Duration(seconds=0.0),
        ):
            return
        self.pending_scans.popleft()
        self.convert_scan(scan)

    def convert_scan(self, scan):
        points = []
        transforms = {}
        angle = scan.angle_min
        scan_start_ns = (
            scan.header.stamp.sec * 1_000_000_000
            + scan.header.stamp.nanosec
        )
        for index, distance in enumerate(scan.ranges):
            if (
                not math.isfinite(distance)
                or distance < scan.range_min
                or distance > scan.range_max
            ):
                angle += scan.angle_increment
                continue

            point = (distance * math.cos(angle), distance * math.sin(angle), 0.0)
            angle += scan.angle_increment
            ray_time = Time(
                nanoseconds=scan_start_ns
                + round(index * scan.time_increment * 1_000_000_000),
                clock_type=self.get_clock().clock_type,
            )
            if ray_time.nanoseconds not in transforms:
                try:
                    transforms[ray_time.nanoseconds] = (
                        self.tf_buffer.lookup_transform(
                            self.base_frame,
                            scan.header.frame_id,
                            ray_time,
                            timeout=Duration(seconds=self.transform_timeout),
                        ).transform
                    )
                except TransformException as error:
                    self.get_logger().warning(
                        f'Dropping scan: TF {self.base_frame} <- '
                        f'{scan.header.frame_id} unavailable: {error}'
                    )
                    return
            transform = transforms[ray_time.nanoseconds]
            points.append(transform_point(point, transform))

        if not points:
            self.get_logger().warning('Dropping scan with no valid ranges')
            return

        header = Header()
        header.stamp = scan.header.stamp
        header.frame_id = self.base_frame
        cloud = point_cloud2.create_cloud_xyz32(header, points)
        self.points_pub.publish(cloud)
        self.last_scan_stamp = scan.header.stamp
        if self.accumulator.add_scan(points):
            self.publish_accumulated()

    def publish_accumulated(self):
        if not self.accumulator.points or self.last_scan_stamp is None:
            return
        header = Header()
        header.stamp = self.last_scan_stamp
        header.frame_id = self.base_frame
        self.accumulated_pub.publish(
            point_cloud2.create_cloud_xyz32(header, self.accumulator.points)
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScanToCloud()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

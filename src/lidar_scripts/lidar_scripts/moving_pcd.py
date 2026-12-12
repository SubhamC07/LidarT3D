#!/usr/bin/env python3
"""Nodding lidar -> deskewed 3D sweep clouds for a MOVING robot (no mapping).

Every lidar ray is transformed with the full chain, evaluated at that ray's
own timestamp:

    p_fixed = T_fixed<-base(t_ray) * T_base<-lidar(t_ray) * p_lidar

  * T_base<-lidar(t)  : TF (encodes the nodding / crank angle)
  * T_fixed<-base(t)  : /odom, interpolated (lerp + slerp) to the ray time

Because all points live in the fixed (odom) frame, robot motion during a
sweep no longer smears the cloud, and sweeps taken at different robot poses
can be concatenated safely.

How many crank revolutions go into one output cloud is decided by odom:
  * robot (almost) still  -> accumulate up to `max_revolutions` (dense cloud)
  * robot moved/turned more than the limits since the window started
    -> close the window at the next revolution boundary
       (but never before `min_revolutions`).
Windows always start and end on crank-revolution boundaries, so each cloud
has complete nodding coverage.
"""
from bisect import bisect_right
from collections import deque
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------
def stamp_to_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def quat_to_matrix(q):
    """q = (x, y, z, w) -> 3x3 rotation matrix (q is normalised here)."""
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def slerp(q0, q1, alpha):
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        q = q0 + alpha * (q1 - q0)
        return q / np.linalg.norm(q)
    theta0 = math.acos(dot)
    theta = theta0 * alpha
    return (
        math.sin(theta0 - theta) * q0 + math.sin(theta) * q1
    ) / math.sin(theta0)


def make_cloud(header, points):
    """Build an xyz float32 PointCloud2 from an (N, 3) array."""
    points = np.ascontiguousarray(points, dtype=np.float32)
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.fields = [
        PointField(name=name, offset=offset,
                   datatype=PointField.FLOAT32, count=1)
        for name, offset in (('x', 0), ('y', 4), ('z', 8))
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = points.tobytes()
    return msg


def write_pcd(path, points):
    """Write an (N, 3) array as a binary float32 PCD v0.7 file."""
    points = np.ascontiguousarray(points, dtype=np.float32)
    n = points.shape[0]
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z\n'
        'SIZE 4 4 4\n'
        'TYPE F F F\n'
        'COUNT 1 1 1\n'
        f'WIDTH {n}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {n}\n'
        'DATA binary\n'
    )
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(points.tobytes())


def voxel_filter(points, voxel):
    """Keep the first point in every voxel (removes duplicates, evens density)."""
    keys = np.floor(points / voxel).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


class OdomBuffer:
    """Short history of odom poses with interpolation to arbitrary times."""

    def __init__(self, horizon_sec):
        self.horizon_ns = int(horizon_sec * 1e9)
        self.clear()

    def clear(self):
        self.times = []
        self.positions = []
        self.quats = []

    @property
    def empty(self):
        return not self.times

    @property
    def oldest(self):
        return self.times[0]

    @property
    def newest(self):
        return self.times[-1]

    def add(self, t_ns, position, quat):
        if self.times:
            if t_ns < self.times[-1]:
                self.clear()  # clock jumped back (e.g. simulation reset)
            elif t_ns == self.times[-1]:
                return
        self.times.append(t_ns)
        self.positions.append(position)
        self.quats.append(quat)
        while len(self.times) > 2 and t_ns - self.times[0] > self.horizon_ns:
            self.times.pop(0)
            self.positions.pop(0)
            self.quats.pop(0)

    def pose_at(self, t_ns):
        """Return (position, quaternion xyzw) at t_ns, or None if not covered."""
        if not self.times or t_ns < self.times[0] or t_ns > self.times[-1]:
            return None
        i = bisect_right(self.times, t_ns)
        if i >= len(self.times):
            i = len(self.times) - 1
        if i == 0:
            return self.positions[0], self.quats[0]
        t0, t1 = self.times[i - 1], self.times[i]
        alpha = (t_ns - t0) / (t1 - t0)
        position = self.positions[i - 1] + alpha * (
            self.positions[i] - self.positions[i - 1]
        )
        quat = slerp(self.quats[i - 1], self.quats[i], alpha)
        return position, quat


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


# --------------------------------------------------------------------------
# node
# --------------------------------------------------------------------------
class ScanToCloudOdom(Node):
    """Publish deskewed per-scan clouds and odom-adaptive sweep clouds."""

    def __init__(self):
        super().__init__('scan_to_cloud_odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('crank_joint', 'crank_joint')
        self.declare_parameter('base_frame', 'base_link')
        # '' -> use header.frame_id of /odom
        self.declare_parameter('fixed_frame', '')
        self.declare_parameter('points_topic', '/points')
        self.declare_parameter('accumulated_points_topic', '/points_accumulated')
        # 'fixed' -> sweep cloud in the odom frame
        # 'base'  -> sweep cloud re-expressed in base_link at the sweep end
        self.declare_parameter('output_frame', 'fixed')
        self.declare_parameter('min_revolutions', 1)
        self.declare_parameter('max_revolutions', 7)
        # window closes early when the robot moved/turned more than this
        # (0 disables the respective limit)
        self.declare_parameter('max_window_translation', 0.10)
        self.declare_parameter('max_window_rotation_deg', 5.0)
        self.declare_parameter('odom_buffer_sec', 5.0)
        # ray times are snapped to this grid for TF/odom lookups (speed)
        self.declare_parameter('pose_time_quantum_ms', 2.0)
        self.declare_parameter('voxel_size', 0.0)  # 0 disables
        self.declare_parameter('save_dir', '')  # '' disables PCD saving

        self.scan_topic = self.get_parameter('scan_topic').value
        self.joint_state_topic = self.get_parameter('joint_state_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.crank_joint = self.get_parameter('crank_joint').value
        self.base_frame = self.get_parameter('base_frame').value
        self.fixed_frame = self.get_parameter('fixed_frame').value
        self.output_frame = self.get_parameter('output_frame').value
        self.min_revolutions = int(self.get_parameter('min_revolutions').value)
        self.max_revolutions = int(self.get_parameter('max_revolutions').value)
        self.max_translation = float(
            self.get_parameter('max_window_translation').value
        )
        self.max_rotation = math.radians(
            float(self.get_parameter('max_window_rotation_deg').value)
        )
        self.quantum_ns = int(
            float(self.get_parameter('pose_time_quantum_ms').value) * 1e6
        )
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.save_dir = self.get_parameter('save_dir').value

        if self.output_frame not in ('fixed', 'base'):
            raise ValueError("output_frame must be 'fixed' or 'base'")
        if self.min_revolutions < 1 or self.max_revolutions < self.min_revolutions:
            raise ValueError('need 1 <= min_revolutions <= max_revolutions')
        if self.max_translation < 0 or self.max_rotation < 0:
            raise ValueError('window motion limits must be non-negative')
        if self.quantum_ns < 0 or self.voxel_size < 0:
            raise ValueError('pose_time_quantum_ms and voxel_size must be >= 0')
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)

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

        self.odom = OdomBuffer(float(self.get_parameter('odom_buffer_sec').value))
        self.checked_child_frame = False
        self.cycle = CrankCycleAccumulator()
        self.boundaries = deque(maxlen=100)  # revolution boundary times [ns]
        self.pending_scans = deque()

        # current accumulation window
        self.synced = False
        self.window_chunks = []
        self.window_revs = 0
        self.window_start_pose = None
        self.sweep_seq = 0

        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback,
            qos_profile_sensor_data,
        )
        self.joint_sub = self.create_subscription(
            JointState, self.joint_state_topic, self.joint_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 50
        )
        self.scan_timer = self.create_timer(0.01, self.process_pending_scans)
        self.get_logger().info(
            f'{self.scan_topic} -> fixed frame using {self.odom_topic} + TF; '
            f'sweeps of {self.min_revolutions}..{self.max_revolutions} turns of '
            f'{self.crank_joint}, closing early after '
            f'{self.max_translation} m / '
            f'{math.degrees(self.max_rotation):.1f} deg of motion'
        )

    # ------------------------------------------------------------ inputs
    def odom_callback(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        position = np.array([p.x, p.y, p.z], dtype=np.float64)
        quat = np.array([o.x, o.y, o.z, o.w], dtype=np.float64)
        norm = np.linalg.norm(quat)
        if not (np.all(np.isfinite(position)) and np.isfinite(norm)) or norm < 1e-9:
            return
        if not self.fixed_frame:
            self.fixed_frame = msg.header.frame_id
        if not self.checked_child_frame:
            self.checked_child_frame = True
            if msg.child_frame_id and msg.child_frame_id != self.base_frame:
                self.get_logger().warning(
                    f'/odom child_frame_id is {msg.child_frame_id!r} but '
                    f'base_frame is {self.base_frame!r}; the odom pose is '
                    f'applied as {self.base_frame} in {self.fixed_frame}'
                )
        self.odom.add(stamp_to_ns(msg.header.stamp), position, quat / norm)

    def joint_callback(self, msg):
        try:
            index = msg.name.index(self.crank_joint)
        except ValueError:
            return
        if index >= len(msg.position):
            return
        position = msg.position[index]
        if not math.isfinite(position):
            return
        stamp_ns = stamp_to_ns(msg.header.stamp)
        if stamp_ns == 0:
            stamp_ns = self.get_clock().now().nanoseconds
        first_sample = self.cycle.previous_position is None
        if self.cycle.update(position) or first_sample:
            # first sample = start of the very first window
            self.boundaries.append(stamp_ns)

    def scan_callback(self, scan):
        if not scan.header.frame_id:
            self.get_logger().warning('Dropping scan with an empty frame_id')
            return
        if len(self.pending_scans) == 10:
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping oldest scan: processing is behind')
        self.pending_scans.append(scan)

    # -------------------------------------------------------- scan pipeline
    def process_pending_scans(self):
        for _ in range(5):
            if not self.pending_scans or not self.process_head():
                return

    def process_head(self):
        """Handle the oldest queued scan. Returns False if it must wait."""
        scan = self.pending_scans[0]
        if not scan.ranges:
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping scan with no ranges')
            return True
        values = (
            scan.time_increment, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max,
        )
        if (
            not all(math.isfinite(v) for v in values)
            or scan.time_increment < 0
            or scan.range_min > scan.range_max
        ):
            self.pending_scans.popleft()
            self.get_logger().warning('Dropping scan with invalid angle/range/timing fields')
            return True

        if self.odom.empty:
            return False
        start_ns = stamp_to_ns(scan.header.stamp)
        last_ns = start_ns + round(
            (len(scan.ranges) - 1) * scan.time_increment * 1e9
        )
        if start_ns < self.odom.oldest:
            self.pending_scans.popleft()
            self.get_logger().warning(
                'Dropping scan older than the odom buffer',
                throttle_duration_sec=2.0,
            )
            return True
        if last_ns > self.odom.newest:
            return False  # wait for odom to cover the whole scan
        if not self.tf_buffer.can_transform(
            self.base_frame,
            scan.header.frame_id,
            Time(nanoseconds=last_ns, clock_type=self.get_clock().clock_type),
            timeout=Duration(seconds=0.0),
        ):
            return False

        self.pending_scans.popleft()
        points = self.convert_scan(scan, start_ns)
        if points is None:
            return True

        # close/advance windows for every revolution boundary before this scan
        while self.boundaries and self.boundaries[0] <= start_ns:
            self.on_boundary(self.boundaries.popleft())

        header = Header()
        header.stamp = scan.header.stamp
        header.frame_id = self.fixed_frame
        self.points_pub.publish(make_cloud(header, points))
        if self.synced:
            self.window_chunks.append(points)
        return True

    def convert_scan(self, scan, start_ns):
        """Return the scan as an (N, 3) array in the fixed frame, or None."""
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        valid = (
            np.isfinite(ranges)
            & (ranges >= scan.range_min)
            & (ranges <= scan.range_max)
        )
        idx = np.flatnonzero(valid)
        if idx.size == 0:
            self.get_logger().warning('Dropping scan with no valid ranges')
            return None
        angles = scan.angle_min + scan.angle_increment * idx
        r = ranges[idx]
        local = np.column_stack((r * np.cos(angles), r * np.sin(angles),
                                 np.zeros(idx.size)))

        offsets = np.round(idx * scan.time_increment * 1e9).astype(np.int64)
        if self.quantum_ns > 0:
            offsets = (offsets // self.quantum_ns) * self.quantum_ns
        ray_ns = start_ns + offsets
        unique_ns, inverse = np.unique(ray_ns, return_inverse=True)
        inverse = inverse.reshape(-1)

        rotations = np.empty((unique_ns.size, 3, 3))
        translations = np.empty((unique_ns.size, 3))
        clock_type = self.get_clock().clock_type
        for k, t_ns in enumerate(unique_ns):
            t_ns = int(t_ns)
            odom_pose = self.odom.pose_at(t_ns)
            if odom_pose is None:
                self.get_logger().warning(
                    'Dropping scan: odom does not cover its ray times',
                    throttle_duration_sec=2.0,
                )
                return None
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    scan.header.frame_id,
                    Time(nanoseconds=t_ns, clock_type=clock_type),
                ).transform
            except TransformException as error:
                self.get_logger().warning(
                    f'Dropping scan: TF {self.base_frame} <- '
                    f'{scan.header.frame_id} unavailable: {error}',
                    throttle_duration_sec=2.0,
                )
                return None
            q = tf.rotation
            r_base_lidar = quat_to_matrix(np.array([q.x, q.y, q.z, q.w]))
            t_base_lidar = np.array(
                [tf.translation.x, tf.translation.y, tf.translation.z]
            )
            position, quat = odom_pose
            r_fixed_base = quat_to_matrix(quat)
            rotations[k] = r_fixed_base @ r_base_lidar
            translations[k] = r_fixed_base @ t_base_lidar + position

        return np.einsum('nij,nj->ni', rotations[inverse], local) + translations[inverse]

    # ------------------------------------------------------- sweep window
    def begin_window(self, boundary_ns):
        self.window_chunks = []
        self.window_revs = 0
        self.window_start_pose = self.odom.pose_at(boundary_ns)

    def window_motion(self, boundary_ns):
        """(translation [m], rotation [rad]) since the window started."""
        now = self.odom.pose_at(boundary_ns)
        start = self.window_start_pose
        if now is None or start is None:
            return None, None
        translation = float(np.linalg.norm(now[0] - start[0]))
        dot = min(1.0, abs(float(np.dot(now[1], start[1]))))
        return translation, 2.0 * math.acos(dot)

    def on_boundary(self, boundary_ns):
        if not self.synced:
            self.synced = True
            self.begin_window(boundary_ns)
            return
        if not self.window_chunks:
            self.begin_window(boundary_ns)
            return

        self.window_revs += 1
        moved, turned = self.window_motion(boundary_ns)
        limit_hit = moved is not None and (
            (self.max_translation > 0 and moved > self.max_translation)
            or (self.max_rotation > 0 and turned > self.max_rotation)
        )
        if self.window_revs >= self.max_revolutions or (
            self.window_revs >= self.min_revolutions and limit_hit
        ):
            self.publish_window(boundary_ns, moved, turned)
            self.begin_window(boundary_ns)

    def publish_window(self, end_ns, moved, turned):
        points = np.concatenate(self.window_chunks, axis=0)
        if self.voxel_size > 0:
            points = voxel_filter(points, self.voxel_size)

        frame_id = self.fixed_frame
        if self.output_frame == 'base':
            pose = self.odom.pose_at(end_ns)
            if pose is None:
                self.get_logger().warning(
                    'No odom pose at sweep end; publishing in the fixed frame'
                )
            else:
                # p_base = R^T (p_fixed - t)
                points = (points - pose[0]) @ quat_to_matrix(pose[1])
                frame_id = self.base_frame

        header = Header()
        header.stamp = Time(nanoseconds=end_ns).to_msg()
        header.frame_id = frame_id
        self.accumulated_pub.publish(make_cloud(header, points))

        if self.save_dir:
            path = os.path.join(
                self.save_dir, f'sweep_{self.sweep_seq:05d}_{end_ns}.pcd'
            )
            write_pcd(path, points)
        self.sweep_seq += 1

        motion = (
            'n/a' if moved is None
            else f'{moved:.3f} m / {math.degrees(turned):.1f} deg'
        )
        self.get_logger().info(
            f'Sweep {self.sweep_seq}: {self.window_revs} turn(s), '
            f'{points.shape[0]} points in {frame_id}, motion {motion}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScanToCloudOdom()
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
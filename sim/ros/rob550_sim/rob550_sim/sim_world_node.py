#!/usr/bin/env python3
"""
sim_world_node.py (v1) - a fake MBot for ROB550 Event 3, so the real ROS nodes run unchanged.

It plays the parts of the real robot:
  firmware : subscribes /cmd_vel, publishes /odom and TF odom -> base_footprint
             (same frames as mbot_firmware_ros/src/mbot_ros_comms.c), plus /joint_states for the wheels
  lidar    : publishes /scan in frame lidar_link (URDF: 0.184 m above the floor, yaw 3.14)
             crates are lower than the scan plane, so the lidar does not see them unless stacked;
             the forklift rails and rack block some beams (mbot_forklift_dimensions.yaml lidar_occluders)
  sim only : /sim/ground_truth (true pose, frame sim_world), /sim/markers (arena, crates, robot outline),
             static TF map -> sim_world so RViz shows the true arena on top of the SLAM map

v1 (step B): drive, odometry, lidar, RViz. Not yet: camera tags, forklift, crate physics (step D).

Model parameters that need system identification on the real robot are ROS parameters
(motor_tau, odom_*_scale, odom_noise_*, scan_noise, ...). Defaults are guesses, marked below.
"""
import math
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist, Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from rob550_sim.world_core import Arena, RobotGeom, overlap, raycast, wrap

LIDAR_YAW = 3.14          # URDF lidar_joint rpy z (exactly 3.14, not pi)


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class SimWorld(Node):
    def __init__(self):
        super().__init__("sim_world_node")
        share = get_package_share_directory("rob550_sim")
        P = self.declare_parameter
        arena_yaml = P("arena_yaml", os.path.join(share, "config", "arena_v1.yaml")).value
        robot_yaml = P("robot_yaml", os.path.join(share, "config", "mbot_forklift_dimensions.yaml")).value
        self.rate = P("physics_rate", 50.0).value
        self.scan_rate = P("scan_rate", 10.0).value            # ASSUMPTION: RPLidar A1 is about 5.5 to 10 Hz
        self.scan_n = P("scan_samples", 360).value
        self.scan_min = P("scan_range_min", 0.15).value
        self.scan_max = P("scan_range_max", 12.0).value
        self.scan_h = P("scan_height", 0.184).value             # URDF: 0.042 + 0.14179
        self.scan_noise = P("scan_noise", 0.01).value           # ASSUMPTION: sigma = 1% of range
        self.motor_tau = P("motor_tau", 0.10).value             # ASSUMPTION: first order lag of the wheel speed (s)
        self.odom_l = P("odom_left_scale", 1.0).value           # measured / true wheel speed (sysID)
        self.odom_r = P("odom_right_scale", 1.0).value
        self.odom_track_scale = P("odom_track_scale", 1.0).value   # odom track / true track (sysID)
        self.noise_v = P("odom_noise_v", 0.0).value             # m/s per wheel, white noise
        self.seed = P("seed", 0).value
        self.arena = Arena(arena_yaml)
        self.geom = RobotGeom(robot_yaml)
        sx = P("start_x", self.arena.start[0]).value
        sy = P("start_y", self.arena.start[1]).value
        syaw = P("start_yaw", self.arena.start[2]).value
        self.rng = np.random.default_rng(self.seed)

        self.truth = [sx, sy, syaw]        # ground truth pose in sim_world
        self.start = (sx, sy, syaw)
        self.odom = [0.0, 0.0, 0.0]        # odometry pose in odom (starts at 0, like the firmware)
        self.cmd = (0.0, 0.0)
        self.vel = (0.0, 0.0)              # actual (v, w) after the motor lag
        self.wheel_angle = [0.0, 0.0]
        self.fork_z = self.geom.fork_h_min  # fork bottom height (m); step D adds /fork/cmd
        self.stalled = False

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.gt_pub = self.create_publisher(Odometry, "/sim/ground_truth", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "/sim/markers", latched)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_map_to_world()
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0 / self.scan_rate, self.publish_scan)
        self.create_timer(0.2, self.publish_markers)
        self.get_logger().info(f"sim world ready: start ({sx:.3f}, {sy:.3f}, {math.degrees(syaw):.1f} deg), "
                               f"arena {arena_yaml}")

    # ---------------------------------------------------------------- firmware part
    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def step(self):
        dt = 1.0 / self.rate
        a = 1.0 - math.exp(-dt / self.motor_tau) if self.motor_tau > 0 else 1.0
        v = self.vel[0] + a * (self.cmd[0] - self.vel[0])
        w = self.vel[1] + a * (self.cmd[1] - self.vel[1])
        # ground truth motion, blocked by walls and posts
        x, y, th = self.truth
        nx, ny, nth = x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, wrap(th + w * dt)
        shapes = [self.world(self.geom.body_hit, (nx, ny, nth))] + \
                 [self.world(f, (nx, ny, nth)) for f in self.geom.forks]
        hit = any(overlap(s, o) for s in shapes for o in self.arena.obstacles())
        if hit:
            if not self.stalled:
                self.get_logger().warn(f"COLLISION at ({nx:.2f}, {ny:.2f}): robot stopped by a wall/post")
            self.stalled = True
            v = w = 0.0
        else:
            self.stalled = False
            self.truth = [nx, ny, nth]
        self.vel = (v, w)
        # wheel speeds -> odometry with scale errors and noise (what the encoders would report)
        T = self.geom.track
        vl, vr = v - w * T / 2, v + w * T / 2
        ml = vl * self.odom_l + self.rng.normal(0, self.noise_v) if self.noise_v else vl * self.odom_l
        mr = vr * self.odom_r + self.rng.normal(0, self.noise_v) if self.noise_v else vr * self.odom_r
        ov, ow = (ml + mr) / 2, (mr - ml) / (T * self.odom_track_scale)
        ox, oy, oth = self.odom
        self.odom = [ox + ov * math.cos(oth) * dt, oy + ov * math.sin(oth) * dt, wrap(oth + ow * dt)]
        self.wheel_angle[0] += vl / self.geom.wheel_r * dt
        self.wheel_angle[1] += vr / self.geom.wheel_r * dt
        self.publish_odom(ov, ow)

    def world(self, local, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        return local @ np.array([[c, s], [-s, c]]) + np.array([x, y])

    def publish_odom(self, v, w):
        now = self.get_clock().now().to_msg()
        x, y, th = self.odom
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = quat(th)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = x, y
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = quat(th)
        self.tf.sendTransform(t)
        js = JointState()
        js.header.stamp = now
        js.name = ["left_wheel_joint", "right_wheel_joint"]
        js.position = list(self.wheel_angle)
        self.js_pub.publish(js)
        g = Odometry()
        g.header.stamp, g.header.frame_id, g.child_frame_id = now, "sim_world", "base_footprint_truth"
        gx, gy, gth = self.truth
        g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
        (g.pose.pose.orientation.x, g.pose.pose.orientation.y,
         g.pose.pose.orientation.z, g.pose.pose.orientation.w) = quat(gth)
        self.gt_pub.publish(g)

    # ---------------------------------------------------------------- lidar part
    def publish_scan(self):
        x, y, th = self.truth
        n = self.scan_n
        inc = 2 * math.pi / n
        a_lidar = -math.pi + inc * np.arange(n)                     # beam angles in lidar_link
        a_robot = np.arctan2(np.sin(a_lidar + LIDAR_YAW), np.cos(a_lidar + LIDAR_YAW))
        r = raycast(x, y, a_robot + th, self.arena.lidar_segments(self.scan_h), self.scan_max)
        if self.scan_noise:
            fin = np.isfinite(r)
            r[fin] += self.rng.normal(0, 1, fin.sum()) * self.scan_noise * r[fin]
        lift = self.fork_z - self.geom.fork_h_min
        for o in self.geom.occluders:                               # forklift parts block beams
            h0, h1 = (o["h"][0] / 1000 + (lift if o["moves"] else 0), o["h"][1] / 1000 + (lift if o["moves"] else 0))
            if h0 <= self.scan_h <= h1:
                lo, hi = math.radians(o["ang"][0]), math.radians(o["ang"][1])
                r[(a_robot >= lo) & (a_robot <= hi)] = np.inf
        r[r < self.scan_min] = np.inf
        s = LaserScan()
        s.header.stamp, s.header.frame_id = self.get_clock().now().to_msg(), "lidar_link"
        s.angle_min, s.angle_max, s.angle_increment = -math.pi, -math.pi + inc * (n - 1), inc
        s.scan_time = 1.0 / self.scan_rate
        s.time_increment = s.scan_time / n
        s.range_min, s.range_max = self.scan_min, self.scan_max
        s.ranges = r.astype(float).tolist()
        self.scan_pub.publish(s)

    # ---------------------------------------------------------------- RViz part
    def publish_map_to_world(self):
        """map (= odom at start, as slam_toolbox starts) -> sim_world, so the true arena overlays the map."""
        sx, sy, sth = self.start
        c, s = math.cos(-sth), math.sin(-sth)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.get_clock().now().to_msg(), "map", "sim_world"
        t.transform.translation.x = c * (-sx) - s * (-sy)
        t.transform.translation.y = s * (-sx) + c * (-sy)
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = quat(-sth)
        self.static_tf.sendTransform(t)

    def _box_marker(self, mid, ns, poly, z0, h, rgba):
        m = Marker()
        m.header.frame_id, m.ns, m.id, m.type = "sim_world", ns, mid, Marker.CUBE
        cx, cy = poly.mean(axis=0)
        e = poly[1] - poly[0]
        f = poly[2] - poly[1]
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(cx), float(cy), z0 + h / 2
        yaw = math.atan2(e[1], e[0])
        _, _, m.pose.orientation.z, m.pose.orientation.w = quat(yaw)
        m.scale.x, m.scale.y, m.scale.z = float(np.hypot(*e)), float(np.hypot(*f)), h
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        return m

    def publish_markers(self):
        ma = MarkerArray()
        k = 0
        for p in self.arena.walls:
            ma.markers.append(self._box_marker(k, "walls", p, 0.0, self.arena.wall_height, (0.3, 0.3, 0.3, 0.6)))
            k += 1
        for p in self.arena.posts:
            ma.markers.append(self._box_marker(k, "posts", p, 0.0, self.arena.post_height, (0.1, 0.1, 0.1, 0.9)))
            k += 1
        for c in self.arena.crates:
            col = (0.1, 0.7, 0.2, 0.8) if c["color"] == "green" else (0.85, 0.15, 0.15, 0.8)
            ma.markers.append(self._box_marker(k, "crates", c["poly"], c["z"], self.arena.crate_height, col))
            k += 1
            t = Marker()
            t.header.frame_id, t.ns, t.id, t.type = "sim_world", "crate_names", k, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = c["x"], c["y"], c["z"] + 0.18
            t.scale.z, t.text = 0.05, c["name"]
            t.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0)
            ma.markers.append(t)
            k += 1
        # true robot outline (compare with the RobotModel, which is drawn where SLAM thinks it is)
        for local, ns, col in [(self.geom.body_draw, "truth_body", (0.0, 0.4, 1.0, 1.0))] + \
                [(f, "truth_fork", (1.0, 0.5, 0.0, 1.0)) for f in self.geom.forks]:
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type = "sim_world", ns, k, Marker.LINE_STRIP
            m.scale.x = 0.004
            m.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=col[3])
            w = self.world(local, self.truth)
            m.points = [Point(x=float(px), y=float(py), z=0.01) for px, py in np.vstack([w, w[:1]])]
            ma.markers.append(m)
            k += 1
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    node = SimWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
map_sim_v1.py - fake robot on the REAL Event 3 map (laptop, ROS 2), to test event3_run / goto_test.

What it plays (so the robot scripts run unchanged):
  /cmd_vel in -> /odom (50 Hz) and TF odom -> base_footprint, first order wheel lag (tau 0.1 s, ASSUMPTION)
  static TF map -> odom = the start pose (perfect localization: MCL is NOT simulated)
  /map (SLAM map) and /map_plan (SLAM + crates, for navigation_node), transient_local like map_server
What it checks: robot body + forks (+ the carried crate) against the SLAM map walls and the other crates,
every 0.1 s. A contact is logged as CONTACT; a summary is printed on Ctrl+C.
Crate events from event3_run --sim on /sim/event (std_msgs/String):
  "dock T"     ignore crate T (the forks go into its slots)
  "attach T"   crate T rides on the forks (added to the robot shape)
  "release T"  the carried crate is stacked on T (gone from the floor)
  "undock"     stop ignoring

    python3 map_sim_v1.py ../maps/event3_layout_v1.yaml --start X Y YAW_DEG

Run it with ROS_DOMAIN_ID set to a free number and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST,
so a real robot on the network never hears it.
Known gaps: no MCL, no lidar, no camera (event3_run --sim docks with the map pose), no wheel slip.
SLAM walls are 4 to 8 cm thick (fast mapping), so contacts are conservative.
"""
import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

import hand_map_v1 as hm
from layout_v1 import Layout
from sim2d_v3 import Robot, ROBOT_YAML, rect, transform

TAU = 0.10            # wheel lag (s), ASSUMPTION (Atman measured 0.07 s on his robot)
BOX_X = 0.138         # carried crate center in the robot frame (mbot_forklift_dimensions.yaml pickup_position)
EDGE = 0.01           # m between checked points on the robot outline


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def outline_points(polys, step=EDGE):
    out = []
    for p in polys:
        for a, b in zip(p, np.roll(p, -1, axis=0)):
            n = max(int(np.linalg.norm(b - a) / step), 1)
            out.append(a + np.linspace(0, 1, n, endpoint=False)[:, None] * (b - a))
    return np.vstack(out)


class MapSim(Node):
    def __init__(self, lay, start):
        super().__init__("map_sim_v1")
        self.lay = lay
        self.robot = Robot(ROBOT_YAML)
        self.pose = list(start)                       # truth in map
        self.start = start
        self.odom = [0.0, 0.0, 0.0]                   # perfect odometry
        self.cmd, self.vel = (0.0, 0.0), [0.0, 0.0]
        self.ignore, self.carry, self.gone = set(), None, set()
        self.contacts, self.min_clear, self.last_warn = 0, 9.0, 0.0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", qos)
        self.plan_pub = self.create_publisher(OccupancyGrid, "/map_plan", qos)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tfb = TransformBroadcaster(self)
        self.stf = StaticTransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd", (m.linear.x, m.angular.z)), 10)
        self.create_subscription(String, "/sim/event", self._on_event, 10)
        self._publish_maps()
        self._rebuild()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.get_clock().now().to_msg(), "map", "odom"
        t.transform.translation.x, t.transform.translation.y = start[0], start[1]
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = quat(start[2])
        self.stf.sendTransform(t)
        self.dt = 0.02
        self.create_timer(self.dt, self._step)
        self.create_timer(0.1, self._check)
        self.get_logger().info(f"map sim ready, start ({start[0]:.3f}, {start[1]:.3f}, {math.degrees(start[2]):.0f} deg)")

    def _grid_msg(self, occ, known, res, ox, oy):
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = float(res)
        g.info.height, g.info.width = occ.shape
        g.info.origin.position.x, g.info.origin.position.y = float(ox), float(oy)
        g.info.origin.orientation.w = 1.0
        g.data = np.where(occ, 100, np.where(known, 0, -1)).astype(np.int8).ravel().tolist()
        return g

    def _publish_maps(self):
        self.map_pub.publish(self._grid_msg(*hm.load_map(self.lay.map_yaml)))
        self.plan_pub.publish(self._grid_msg(*self.lay.plan_grid()))

    def _rebuild(self):
        """Obstacles for the contact check: SLAM walls + crates on the floor that are not ignored."""
        skip = self.ignore | self.gone | ({self.carry} if self.carry else set())
        self.occ, _, self.res, self.ox, self.oy = self.lay.plan_grid(skip=skip)
        from scipy import ndimage
        self.dist = ndimage.distance_transform_edt(~self.occ) * self.res

    def _on_event(self, m):
        w = m.data.split()
        if w[0] == "dock":
            self.ignore.add(int(w[1]))
        elif w[0] == "undock":
            self.ignore.clear()
        elif w[0] == "attach":
            self.carry = int(w[1])
        elif w[0] == "release":
            self.gone.add(self.carry)
            self.carry = None
        self.get_logger().info(f"event: {m.data}")
        self._rebuild()

    def _step(self):
        a = 1 - math.exp(-self.dt / TAU)
        self.vel[0] += a * (self.cmd[0] - self.vel[0])
        self.vel[1] += a * (self.cmd[1] - self.vel[1])
        v, w = self.vel
        for p in (self.pose, self.odom):
            p[0] += v * math.cos(p[2]) * self.dt
            p[1] += v * math.sin(p[2]) * self.dt
            p[2] = math.atan2(math.sin(p[2] + w * self.dt), math.cos(p[2] + w * self.dt))
        now = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.odom[0], self.odom[1]
        q = quat(self.odom[2])
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = q
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = self.odom[0], self.odom[1]
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = q
        self.tfb.sendTransform(t)

    def _check(self):
        x, y, th = self.pose
        polys = self.robot.hit_shapes((x, y, th))
        if self.carry is not None:
            polys.append(transform(rect(BOX_X, 0.0, self.lay.size, self.lay.size, 0.0), x, y, th))
        pts = outline_points(polys)
        i = ((pts[:, 0] - self.ox) / self.res).astype(int)
        j = ((pts[:, 1] - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < self.occ.shape[1]) & (j >= 0) & (j < self.occ.shape[0])
        d = np.full(len(pts), 0.0)
        d[ok] = self.dist[j[ok], i[ok]]
        self.min_clear = min(self.min_clear, float(d.min()))
        if d.min() <= 0.0:
            self.contacts += 1
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.last_warn > 1.0:
                k = int(np.argmin(d))
                self.get_logger().warn(f"CONTACT robot at ({x:.3f}, {y:.3f}, {math.degrees(th):.0f} deg), "
                                       f"point ({pts[k, 0]:.3f}, {pts[k, 1]:.3f})"
                                       + (f", carrying {self.carry}" if self.carry else ""))
                self.last_warn = now

    def summary(self):
        return (f"contacts: {self.contacts} checks (0.1 s each), min clearance of the robot outline "
                f"{self.min_clear * 100:.1f} cm, end pose ({self.pose[0]:.3f}, {self.pose[1]:.3f}, "
                f"{math.degrees(self.pose[2]):.0f} deg)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--start", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"), required=True)
    a = ap.parse_args()
    rclpy.init()
    n = MapSim(Layout(a.layout), (a.start[0], a.start[1], math.radians(a.start[2])))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    print(n.summary(), flush=True)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

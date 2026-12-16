#!/usr/bin/env python3
"""
mj_sim_v1.py - the MuJoCo "real robot" for ROB550 Event 3. The robot scripts run against it unchanged.

It plays:
  firmware  /cmd_vel -> /odom + TF odom -> base_footprint (wheel lag, small odometry error)
  lidar     /scan in lidar_link, ray cast in the 3D model (boxes are below the scan plane)
  camera    TF base_footprint -> tagCustom48h12:K for tags it can really see (field of view, distance,
            angle, nothing in the way), with noise;  /camera/image_raw (320 x 240)
  maps      /map (SLAM map) and /map_plan (SLAM + boxes), like the two map_servers on the robot
  forklift  UDP port 47800, used by shim/forklift_v5.py (the fake fork driver)

Run it through run_v1.sh. Direct use (ROS sourced, venv python):
  python mj_sim_v1.py ../../maps/event3_layout_v5.yaml [--headless] [--video out.mp4] [--noise 1.0]

NOT modeled: wheel slip, motor load, servo errors, lidar motion distortion, image based tag detection
(tag poses come from the model, not from the pixels).
"""
import argparse
import math
import os
import signal
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import world_v1 as world                                        # noqa: E402

import mujoco                                                   # noqa: E402
import rclpy                                                    # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist           # noqa: E402
from mbot_interfaces.msg import Pose2DArray                     # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry                # noqa: E402
from rclpy.node import Node                                     # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy              # noqa: E402
from sensor_msgs.msg import Image, LaserScan                    # noqa: E402
from std_msgs.msg import Float32                                # noqa: E402
from tf2_ros import Buffer, TransformBroadcaster, TransformListener   # noqa: E402

FORK_PORT = int(os.environ.get("FORK_PORT", 47800))
LIDAR_YAW = 3.14            # URDF lidar_joint; mbot_slam's sensor model expects this mounting
SCAN_N, SCAN_MIN, SCAN_MAX = 360, 0.15, 12.0
TAU = 0.10                  # wheel speed lag (s), ASSUMPTION
CMD_TIMEOUT = 0.5           # s without /cmd_vel -> stop
CAM_HALF_FOV = math.radians(30)
CAM_MAX_D = 1.2
CAM_MAX_FACE = math.radians(float(os.environ.get("CAM_MAX_FACE_DEG", "65")))   # tag seen more obliquely than this is not detected (the robot saw 75 deg on 12/15: use 80 to reproduce)
ODOM_SCALE_V, ODOM_SCALE_W = 1.01, 0.985   # odometry error, ASSUMPTION
WHEEL_BASE = 0.169          # m, wheel centers in the model
GYRO_SWITCH = 0.1           # rad/s: firmware gyrodometry uses the gyro only above this wheel / gyro difference
# Stress test (environment variables, all 0 = off = the normal sim):
#   GAIN_DIFF   right wheel faster than left by this fraction (0.05 = 5 %), the encoders do not see it
#   CMD_DELAY   /cmd_vel is applied this many s late; CMD_JITTER adds 0..this s more, at random
#   GYRO_BIAS   odometry heading drifts this many deg/s
#   LIDAR_JUNK  this fraction of the beams returns a random short range
STRESS = ("GAIN_DIFF", "CMD_DELAY", "CMD_JITTER", "GYRO_BIAS", "LIDAR_JUNK")
# Error of the measured tag normal vs distance camera -> tag (m). From the real run of 2026-12-14
# (docs/event3_run_dev_log_v1.md section 4): 0 to 0.6 deg at about 0.23 m, 7 to 9 deg at about 0.39 m.
# The sign is fixed per box face (random per seed), so averaging frames does not remove it.
TAG_BIAS_D, TAG_BIAS_DEG = (0.25, 0.38), (0.5, 8.0)


def quat_z(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MjSim(Node):
    def __init__(self, layout_path, noise, seed, plan_path=None, speed=1.0):
        super().__init__("mj_sim_v1")
        self.speed = speed                        # sim seconds per wall second
        xml, self.lay = world.build_xml(layout_path)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        if os.environ.get("LOWQ") == "1":              # light picture for the viewer: no shadows, no reflections, no antialiasing
            self.m.vis.quality.shadowsize = 0
            self.m.vis.quality.offsamples = 0
            self.m.mat_reflectance[:] = 0.0
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.base = self.m.body("base").id
        if os.environ.get("NO_WALL_HIT") == "1":       # walls do not stop anything (they are only seen)
            for i in range(self.m.ngeom):
                if self.m.geom(i).name.startswith("wall"):
                    self.m.geom_contype[i] = self.m.geom_conaffinity[i] = 0
        self.push_walls = os.environ.get("PUSH_WALLS") == "1"
        if self.push_walls:                             # light walls: no force (pushed away), contact depth still logged
            for i in range(self.m.ngeom):
                if self.m.geom(i).name.startswith("wall"):
                    self.m.geom_gap[i] = 1.0             # contact found, but active only past 1 m deep
        self.max_push = 0.0                             # deepest a wall was pushed (m)
        self.wbodies = [self.m.body(i).id for i in range(self.m.nbody) if self.m.body(i).name.startswith(("wp", "wl"))]
        self.qx, self.qy, self.qyaw = (self.m.joint(n).qposadr[0] for n in ("base_x", "base_y", "base_yaw"))
        self.vadr = [self.m.joint(n).dofadr[0] for n in ("base_x", "base_y", "base_yaw")]
        self.qfork = self.m.joint("fork").qposadr[0]
        self.boxes = {n: self.m.body(n).id for n in self.lay.boxes}
        self.fork_goal = self.fork_cmd = 0.0
        self.fork_speed = 0.05
        self.cmd, self.cmd_t, self.vel = (0.0, 0.0), 0.0, [0.0, 0.0]
        self.stress = {k: float(os.environ.get(k, 0) or 0) for k in STRESS}
        self.stress_rng = np.random.default_rng(seed + 2000)
        self.late, self.active = [], (0.0, 0.0)        # commands on their way (CMD_DELAY)
        self.odom = [0.0, 0.0, 0.0]
        self.wall_hits, self.hit_log_t = 0, 0.0
        self.tag_cache = {}
        mujoco.mj_forward(self.m, self.d)
        self.wall0 = np.array([self.d.xpos[i][:2] for i in self.wbodies]) if self.wbodies else None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.img_pub = self.create_publisher(Image, "/camera/image_raw", 2)
        self.fork_pub = self.create_publisher(Float32, "/fork/height_mm", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.plan_pub = self.create_publisher(OccupancyGrid, "/map_plan", latched)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        # what the robot believes (A* map) may differ from where the boxes really are (layout_path)
        self.plan_lay = world.plan.Layout(plan_path) if plan_path else self.lay
        self.face_sign = {}
        self.bias_rng = np.random.default_rng(seed + 1000)
        self._publish_maps(layout_path)
        self.path, self.scan_world = [], None      # only for drawing
        self.create_subscription(Pose2DArray, "/waypoints",
                                 lambda m: setattr(self, "path", [(p.x, p.y) for p in m.poses]), latched)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.truth = None                          # csv: true pose next to the MCL pose
        self.mcl_err = []

        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", FORK_PORT))
        self.udp.setblocking(False)

        # beam directions in the robot frame
        self.scan_angles = -math.pi + np.arange(SCAN_N) * (2 * math.pi / SCAN_N)
        self.lidar_groups = np.array([1, 1, 0, 1, 0, 0], np.uint8)     # arena, boxes, lidar blockers
        self.cam_groups = np.array([1, 1, 0, 0, 0, 0], np.uint8)

    # ------------------------------------------------------------- inputs
    def _on_cmd(self, msg):
        self.cmd, self.cmd_t = (msg.linear.x, msg.angular.z), time.time()
        delay, jitter = self.stress["CMD_DELAY"], self.stress["CMD_JITTER"]
        if delay or jitter:
            self.late.append((self.d.time + delay + self.stress_rng.uniform(0, jitter), self.cmd))

    def poll_fork(self):
        while True:
            try:
                data, addr = self.udp.recvfrom(128)
            except BlockingIOError:
                return
            words = data.decode().split()
            if words[0] == "go":
                self.fork_goal = min(max(float(words[1]) / 1000, 0.0), 0.147)
                self.fork_speed = min(max(float(words[2]) / 1000, 0.005), 0.110)
            self.udp.sendto(f"{self.d.qpos[self.qfork] * 1000:.2f}".encode(), addr)

    # ------------------------------------------------------------- physics
    def pose(self):
        return self.d.qpos[self.qx], self.d.qpos[self.qy], wrap(self.d.qpos[self.qyaw])

    def step(self):
        dt = self.m.opt.timestep
        if self.stress["CMD_DELAY"] or self.stress["CMD_JITTER"]:
            while self.late and self.late[0][0] <= self.d.time:
                self.active = self.late.pop(0)[1]
        else:
            self.active = self.cmd
        cmd = self.active if time.time() - self.cmd_t < CMD_TIMEOUT / self.speed else (0.0, 0.0)
        a = 1 - math.exp(-dt / TAU)
        self.vel[0] += a * (cmd[0] - self.vel[0])
        self.vel[1] += a * (cmd[1] - self.vel[1])
        v, w = self.vel
        yaw = self.d.qpos[self.qyaw]
        self.fork_cmd += max(min(self.fork_goal - self.fork_cmd, self.fork_speed * dt), -self.fork_speed * dt)
        g, b = self.stress["GAIN_DIFF"], WHEEL_BASE
        vl, vr = (v - w * b / 2) * (1 - g / 2), (v + w * b / 2) * (1 + g / 2)
        v2, w2 = ((vl + vr) / 2, (vr - vl) / b) if g else (v, w)
        self.d.ctrl[:] = (v2 * math.cos(yaw), v2 * math.sin(yaw), w2, self.fork_cmd)
        mujoco.mj_step(self.m, self.d)
        # odometry: the measured motion (so a blocked robot does not count) with a scale error
        vx, vy, wz = (self.d.qvel[i] for i in self.vadr)
        vf = vx * math.cos(yaw) + vy * math.sin(yaw)
        sv, sw = 1 + (ODOM_SCALE_V - 1) * self.noise, 1 + (ODOM_SCALE_W - 1) * self.noise
        if abs(w2 - w) < GYRO_SWITCH:              # the encoders report what they were told to do
            vf, wz = vf - (v2 - v), wz - (w2 - w)
        self.odom[0] += vf * sv * math.cos(self.odom[2]) * dt
        self.odom[1] += vf * sv * math.sin(self.odom[2]) * dt
        self.odom[2] = wrap(self.odom[2] + (wz * sw + math.radians(self.stress["GYRO_BIAS"])) * dt)

    def check_walls(self):
        """Robot (or a box it carries) touching a wall; with PUSH_WALLS also how deep it pushes in."""
        hit, who = None, ""
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            names = [self.m.geom(g).name for g in (c.geom1, c.geom2)]
            if not any(n.startswith("wall") for n in names):
                continue
            other = [n for n in names if not n.startswith("wall")][0]
            body = self.m.body(self.m.geom_bodyid[self.m.geom(other).id]).name
            if body in ("base", "fork") or (body in self.boxes and self.d.xpos[self.boxes[body]][2] > 0.004):
                hit = max(hit, -float(c.dist)) if hit is not None else -float(c.dist)
                who = other
        if hit is None:
            return
        self.wall_hits += 1
        self.max_push = max(self.max_push, hit)
        if time.time() - self.hit_log_t > 1.0:
            x, y, th = self.pose()
            self.get_logger().warn(f"WALL CONTACT ({who}) at ({x:.3f}, {y:.3f}, {math.degrees(th):.0f} deg), "
                                   f"{hit * 100:.1f} cm in")
            self.hit_log_t = time.time()

    # ------------------------------------------------------------- outputs
    def stamp(self):
        return self.get_clock().now().to_msg()

    def publish_odom(self):
        now = self.stamp()
        q = quat_z(self.odom[2])
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        p = o.pose.pose
        p.position.x, p.position.y = float(self.odom[0]), float(self.odom[1])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.angular.z = float(self.vel[0]), float(self.vel[1])
        self.odom_pub.publish(o)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = p.position.x, p.position.y
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = q
        self.tfb.sendTransform(t)

    def publish_scan(self):
        x, y, yaw = self.pose()
        origin = np.array([x, y, world.LIDAR_Z])
        hit = np.zeros(1, np.int32)
        ranges = np.empty(SCAN_N)
        for i, a in enumerate(self.scan_angles):
            th = yaw + LIDAR_YAW + a
            r = mujoco.mj_ray(self.m, self.d, origin, np.array([math.cos(th), math.sin(th), 0.0]),
                              self.lidar_groups, 1, -1, hit)
            ranges[i] = r if r >= 0 else math.inf
        ranges += self.rng.normal(0.0, 1.0, SCAN_N) * self.noise * (0.004 + 0.003 * np.where(np.isfinite(ranges), ranges, 0))
        if self.stress["LIDAR_JUNK"]:
            junk = self.stress_rng.random(SCAN_N) < self.stress["LIDAR_JUNK"]
            ranges[junk] = self.stress_rng.uniform(SCAN_MIN, 1.5, junk.sum())
        ranges[(ranges < SCAN_MIN) | (ranges > SCAN_MAX)] = math.inf
        ok = np.isfinite(ranges)
        th = yaw + LIDAR_YAW + self.scan_angles[ok]
        self.scan_world = origin + np.stack([np.cos(th), np.sin(th), np.zeros_like(th)], 1) * ranges[ok][:, None]
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.stamp(), "lidar_link"
        m.angle_min = -math.pi
        m.angle_increment = 2 * math.pi / SCAN_N
        m.angle_max = m.angle_min + m.angle_increment * (SCAN_N - 1)
        m.range_min, m.range_max = SCAN_MIN, SCAN_MAX
        m.ranges = ranges.astype(np.float32).tolist()
        self.scan_pub.publish(m)

    def visible_tags(self):
        """{tag: (distance, x, y, nx, ny)} in the robot frame, nearest face per tag number."""
        x, y, yaw = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        cam = np.array([x + c * world.CAM_POS[0], y + s * world.CAM_POS[0], world.CAM_POS[2]])
        best, hit = {}, np.zeros(1, np.int32)
        for name, b in self.lay.boxes.items():
            body = self.boxes[name]
            if np.linalg.norm(self.d.xpos[body][:2] - cam[:2]) > CAM_MAX_D + 0.1:
                continue
            if self.d.xpos[body][2] > 0.02 and np.linalg.norm(self.d.xpos[body][:2] - np.array([x, y])) < 0.35:
                continue                                # the box on our own fork is not a target
            for side, tag, _ in b.faces():
                g = self.m.geom(f"{name}_tag{side}").id
                p, n = self.d.geom_xpos[g].copy(), self.d.geom_xmat[g].reshape(3, 3)[:, 2].copy()
                ray = p - cam
                dist = np.linalg.norm(ray)
                bearing = wrap(math.atan2(ray[1], ray[0]) - yaw)
                facing = -np.dot(ray, n) / dist
                if dist > CAM_MAX_D or abs(bearing) > CAM_HALF_FOV or facing < math.cos(CAM_MAX_FACE):
                    continue
                # the whole tag must be in the picture and nothing may block the line to its center
                half_w = dist * math.tan(CAM_HALF_FOV)
                if abs(math.sin(bearing)) * dist + 0.027 * facing > half_w:
                    continue
                r = mujoco.mj_ray(self.m, self.d, cam, ray / dist, self.cam_groups, 1, -1, hit)
                if r < 0 or r < dist - 0.004:
                    continue
                if tag not in best or dist < best[tag][0]:
                    dx, dy = p[0] - x, p[1] - y
                    sign = self.face_sign.setdefault(g, float(self.bias_rng.choice((-1.0, 1.0))))
                    bias = sign * self.noise * math.radians(float(np.interp(dist, TAG_BIAS_D, TAG_BIAS_DEG)))
                    nr = (c * n[0] + s * n[1], -s * n[0] + c * n[1])
                    cb, sb = math.cos(bias), math.sin(bias)
                    best[tag] = (dist, c * dx + s * dy, -s * dx + c * dy,
                                 cb * nr[0] - sb * nr[1], sb * nr[0] + cb * nr[1])
        return best

    def publish_tags(self):
        for tag, (dist, x, y, nx, ny) in self.visible_tags().items():
            # on top of the bias: position noise 0.6 % of the distance, normal direction 4 deg per frame
            x += self.rng.normal(0, 0.006 * dist * self.noise)
            y += self.rng.normal(0, 0.006 * dist * self.noise)
            a = math.atan2(ny, nx) + self.rng.normal(0, math.radians(4.0) * self.noise)
            nx, ny = math.cos(a), math.sin(a)
            t = TransformStamped()
            t.header.stamp = self.stamp()
            t.header.frame_id, t.child_frame_id = "base_footprint", f"tagCustom48h12:{tag}"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, world.TAG_Z
            h = math.sqrt(0.5)              # tag z axis = outward face normal
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = float(-ny * h), float(nx * h), 0.0, float(h)
            self.tfb.sendTransform(t)

    def publish_image(self, rgb):
        m = Image()
        m.header.stamp, m.header.frame_id = self.stamp(), "camera"
        m.height, m.width = rgb.shape[:2]
        m.encoding, m.step = "rgb8", m.width * 3
        m.data = rgb.tobytes()
        self.img_pub.publish(m)

    def _publish_maps(self, layout_path):
        import yaml
        d = yaml.safe_load(open(layout_path))
        occ, free, res, ox, oy = world.plan.load_map(
            os.path.join(os.path.dirname(os.path.abspath(layout_path)), d["map"]))
        for pub, o, k in ((self.map_pub, occ, occ | free), (self.plan_pub, self.plan_lay.occ, self.plan_lay.occ | self.plan_lay.free)):
            g = OccupancyGrid()
            g.header.frame_id, g.header.stamp = "map", self.stamp()
            g.info.resolution = float(res)
            g.info.height, g.info.width = o.shape
            g.info.origin.position.x, g.info.origin.position.y = float(ox), float(oy)
            g.info.origin.orientation.w = 1.0
            g.data = np.where(o, 100, np.where(k, 0, -1)).astype(np.int8).ravel().tolist()
            pub.publish(g)

    def log_truth(self, t):
        x, y, th = self.pose()
        row = [f"{t:.2f}", f"{x:.4f}", f"{y:.4f}", f"{math.degrees(th):.2f}"]
        try:
            tf = self.buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            p, q = tf.transform.translation, tf.transform.rotation
            myaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
            err = math.hypot(p.x - x, p.y - y) * 100
            self.mcl_err.append(err)
            row += [f"{p.x:.4f}", f"{p.y:.4f}", f"{math.degrees(myaw):.2f}", f"{err:.2f}"]
        except Exception:
            row += ["", "", "", ""]
        self.truth.write(",".join(row) + "\n")

    # ------------------------------------------------------------- drawing
    def draw(self, scn):
        """Add the lidar beams (red) and the A* path (green) to a MuJoCo scene."""
        def add(kind, a, b, width, rgba):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
            mujoco.mjv_connector(g, kind, width, np.asarray(a, float), np.asarray(b, float))
            scn.ngeom += 1

        x, y, _ = self.pose()
        if self.scan_world is not None:
            origin = (x, y, world.LIDAR_Z)
            for i, p in enumerate(self.scan_world):
                if i % 3 == 0:
                    add(mujoco.mjtGeom.mjGEOM_LINE, origin, p, 1.0, (1.0, 0.15, 0.1, 0.35))
                add(mujoco.mjtGeom.mjGEOM_CAPSULE, p, p + (0, 0, 0.004), 0.006, (1.0, 0.1, 0.05, 1.0))
        for a, b in zip(self.path, self.path[1:]):
            add(mujoco.mjtGeom.mjGEOM_CAPSULE, (*a, 0.012), (*b, 0.012), 0.008, (0.1, 0.95, 0.3, 1.0))
        for p in self.path:
            add(mujoco.mjtGeom.mjGEOM_CAPSULE, (*p, 0.012), (*p, 0.03), 0.016, (0.1, 0.95, 0.3, 1.0))

    # ------------------------------------------------------------- result
    def box_report(self):
        """One line per box that moved: where it is, and whether it sits on another box."""
        out = []
        for name, b in self.lay.boxes.items():
            p = self.d.xpos[self.boxes[name]]
            mat = self.d.xmat[self.boxes[name]].reshape(3, 3)
            moved = math.hypot(p[0] - b.x, p[1] - b.y)
            turned = math.degrees(wrap(math.atan2(mat[1, 0], mat[0, 0]) - b.yaw))
            if moved < 0.005 and abs(turned) < 2 and p[2] < 0.01:
                continue
            on = [o for o, i in self.boxes.items() if o != name and p[2] > 0.08
                  and math.hypot(*(p[:2] - self.d.xpos[i][:2])) < 0.07]
            tilt = math.degrees(math.acos(max(min(mat[2, 2], 1.0), -1.0)))
            if on:
                off = math.hypot(*(p[:2] - self.d.xpos[self.boxes[on[0]]][:2])) * 100
                out.append(f"{name}: STACKED on {on[0]}, center offset {off:.1f} cm, tilt {tilt:.1f} deg")
            else:
                out.append(f"{name}: moved {moved * 100:.1f} cm, turned {turned:.0f} deg, height {p[2] * 100:.1f} cm, "
                           f"tilt {tilt:.1f} deg")
        return out


class Recorder:
    """Offscreen video: overview of the arena, the robot camera in the lower right corner."""

    def __init__(self, sim, path, fps=10):
        import cv2
        self.cv2, self.sim, self.fps = cv2, sim, fps
        self.big = mujoco.Renderer(sim.m, 720, 1280)
        self.cam = mujoco.MjvCamera()
        self.cam.lookat[:] = sim.m.stat.center
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 4.0, 93, -68
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[3] = 1
        self.out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (1280, 720))
        self.next = 0.0                           # sim time of the next frame

    def frame(self, inset):
        if self.sim.d.time < self.next:
            return
        self.big.update_scene(self.sim.d, self.cam, self.opt)
        self.sim.draw(self.big.scene)
        img = self.big.render().copy()
        if inset is not None:
            small = self.cv2.resize(inset, (384, 288), interpolation=self.cv2.INTER_LINEAR)
            img[720 - 298:720 - 10, 1280 - 394:1280 - 10] = small
        bgr = self.cv2.cvtColor(img, self.cv2.COLOR_RGB2BGR)
        n = 0
        while self.sim.d.time >= self.next and n < 5:  # the video plays at robot speed (1x)
            self.out.write(bgr)
            self.next += 1.0 / self.fps
            n += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--headless", action="store_true", help="no viewer window")
    ap.add_argument("--video", help="write an mp4 (real time)")
    ap.add_argument("--no-image", action="store_true", help="no onboard camera rendering (less CPU / GPU)")
    ap.add_argument("--noise", type=float, default=1.0, help="0 = perfect sensors and odometry")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--plan-layout", help="layout the robot believes, if different from the real one")
    ap.add_argument("--speed", type=float, default=1.0, help="run faster than real time (run_v1.sh SPEED=)")
    ap.add_argument("--truth-csv", help="log the true pose next to the MCL pose")
    ap.add_argument("--start", nargs=3, type=float, metavar=("X", "Y", "DEG"), help="where the car is put down")
    a = ap.parse_args()
    rclpy.init()
    sim = MjSim(a.layout, a.noise, a.seed, a.plan_layout, a.speed)
    if a.start:
        sim.d.qpos[sim.qx], sim.d.qpos[sim.qy], sim.d.qpos[sim.qyaw] = a.start[0], a.start[1], math.radians(a.start[2])
        mujoco.mj_forward(sim.m, sim.d)
    if any(sim.stress.values()):
        print("STRESS: " + "  ".join(f"{k}={v:g}" for k, v in sim.stress.items() if v), flush=True)
    cam_r = None if a.no_image else mujoco.Renderer(sim.m, 240, 320)
    rec = Recorder(sim, a.video) if a.video else None
    viewer = None
    if not a.headless:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(sim.m, sim.d, show_left_ui=False, show_right_ui=False)
        if os.environ.get("SIM_LABEL"):                   # text in the window: which version this is
            viewer.set_texts((mujoco.mjtFont.mjFONT_BIG, mujoco.mjtGridPos.mjGRID_TOPLEFT, os.environ["SIM_LABEL"], ""))
        with viewer.lock():
            viewer.opt.geomgroup[3] = 1
            viewer.cam.lookat[:] = sim.m.stat.center
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 4.0, 93, -68
    stop = [False]
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.__setitem__(0, True))
    if a.truth_csv:
        sim.truth = open(a.truth_csv, "w", buffering=1)
        sim.truth.write("t,x,y,yaw_deg,mcl_x,mcl_y,mcl_yaw_deg,mcl_err_cm\n")
    sim.get_logger().info(f"MuJoCo sim ready: {len(sim.boxes)} boxes")

    sim_t0, lost = time.time(), 0.0
    due = dict(odom=0.0, scan=0.0, tags=0.0, image=0.0, view=0.0, check=0.0)
    period = dict(odom=0.02, scan=0.1, tags=0.1, image=0.2, view=0.033, check=0.1)
    inset = None
    try:
        while not stop[0] and (viewer is None or viewer.is_running()):
            rclpy.spin_once(sim, timeout_sec=0.0)
            sim.poll_fork()
            behind = (time.time() - sim_t0) * a.speed - sim.d.time
            if behind > 0.2 * a.speed:             # do not try to catch up after a stall
                lost += behind - 0.02
                sim_t0 += (behind - 0.02) / a.speed
                behind = 0.02
            for _ in range(int(behind / sim.m.opt.timestep)):
                sim.step()
            now = time.time()
            todo = [k for k in due if now >= due[k]]
            for k in todo:
                due[k] = now + period[k] / (1.0 if k == "view" else a.speed)
            if "odom" in todo:
                sim.publish_odom()
                sim.fork_pub.publish(Float32(data=float(sim.d.qpos[sim.qfork] * 1000)))
            if "scan" in todo:
                sim.publish_scan()
            if "tags" in todo:
                sim.publish_tags()
            if "check" in todo:
                sim.check_walls()
                if sim.truth is not None:
                    sim.log_truth(sim.d.time)
            if "image" in todo and cam_r is not None:
                cam_r.update_scene(sim.d, "robot_cam")
                inset = cam_r.render().copy()
                sim.publish_image(inset)
                if viewer is not None and hasattr(viewer, "set_images") and viewer.viewport is not None:
                    vp = viewer.viewport
                    viewer.set_images((mujoco.MjrRect(vp.left + vp.width - 320, vp.bottom, 320, 240), inset))
            if rec is not None:
                rec.frame(inset)
            if viewer is not None and "view" in todo:
                with viewer.lock():
                    viewer.user_scn.ngeom = 0
                    sim.draw(viewer.user_scn)
                viewer.sync()
            time.sleep(0.001)
    finally:
        print(f"wall contacts: {sim.wall_hits} checks (0.1 s each)", flush=True)
        print(f"wall pushed in at most {sim.max_push * 100:.1f} cm", flush=True)
        if sim.wbodies:
            mv = np.linalg.norm(np.array([sim.d.xpos[i][:2] for i in sim.wbodies]) - sim.wall0, axis=1)
            print(f"MOVABLE walls: {(mv > 0.02).sum()} of {len(mv)} pieces moved more than 2 cm, farthest {mv.max() * 100:.1f} cm", flush=True)
        if lost > 1.0:
            print(f"WARNING: the sim could not keep {a.speed:g}x, fell behind {lost:.0f} s (use a lower SPEED)", flush=True)
        if sim.mcl_err:
            e = np.array(sim.mcl_err)
            print(f"MCL error: mean {e.mean():.1f} cm, 95% {np.percentile(e, 95):.1f} cm, max {e.max():.1f} cm", flush=True)
        for line in sim.box_report():
            print(line, flush=True)
        if rec is not None:
            rec.out.release()
            print(f"video: {a.video}", flush=True)
        if viewer is not None:
            viewer.close()
        sim.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

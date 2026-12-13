"""
world_core.py (v1) - ROS-free core of the ROB550 Event 3 simulator.

Ground truth world: arena (posts, walls), crates, robot shape, differential drive,
collision check, and a 2D lidar raycast. sim_world_node.py wraps this with ROS topics.
Same geometry and arena files as sim/sim2d_v3.py (mbot_forklift_dimensions.yaml, arena_v1.yaml).

Frames: world = arena frame (origin at the bottom-left post center, x right, y up).
Robot frame = base_footprint: origin at the wheel axle center, x forward, y left.
"""
import math

import numpy as np
import yaml


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def transform(pts, x, y, th):
    c, s = math.cos(th), math.sin(th)
    return pts @ np.array([[c, s], [-s, c]]) + np.array([x, y])


def rect(cx, cy, length, width, th):
    h = np.array([[length / 2, width / 2], [-length / 2, width / 2],
                  [-length / 2, -width / 2], [length / 2, -width / 2]])
    return transform(h, cx, cy, th)


def overlap(p, q):
    """Separating axis test for two CONVEX polygons (N x 2 arrays)."""
    for poly in (p, q):
        e = np.roll(poly, -1, axis=0) - poly
        for nx, ny in np.stack([-e[:, 1], e[:, 0]], axis=1):
            a, b = p @ (nx, ny), q @ (nx, ny)
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def edges(poly):
    """Polygon (N x 2) -> segments (N x 4: x0, y0, x1, y1)."""
    return np.hstack([poly, np.roll(poly, -1, axis=0)])


def raycast(ox, oy, angles, segs, max_range):
    """Distance from (ox, oy) along each world angle to the nearest segment (inf if none).
    Vectorized ray / segment intersection: angles (n,), segs (m, 4)."""
    if len(segs) == 0:
        return np.full(len(angles), np.inf)
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]          # (n, 1)
    x0, y0, x1, y1 = (segs[:, k][None, :] for k in range(4))           # (1, m)
    ex, ey = x1 - x0, y1 - y0
    den = dx * ey - dy * ex                                            # (n, m)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x0 - ox) * ey - (y0 - oy) * ex) / den                    # distance along the ray
        u = ((x0 - ox) * dy - (y0 - oy) * dx) / den                    # position on the segment
    hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(hit, t, np.inf)
    r = t.min(axis=1)
    r[r > max_range] = np.inf
    return r


class RobotGeom:
    """Robot shapes in the robot frame (m), from mbot_forklift_dimensions.yaml."""

    def __init__(self, path):
        d = yaml.safe_load(open(path))
        mm = lambda pts: np.array(pts, dtype=float) / 1000.0
        self.body_draw = mm(d["body_outline_no_forks"]["points"])
        self.body_hit = mm(d["body_outline_convex_hull"]["points"])
        self.forks = [mm(d["forks"]["left"]["polygon"]), mm(d["forks"]["right"]["polygon"])]
        self.track = d["drive"]["track_width"] / 1000.0
        self.wheel_r = d["drive"]["wheel_radius"] / 1000.0
        f = d["forks"]
        self.fork_h_min = f["height_min"] / 1000.0           # fork bottom at the lowest point
        self.fork_stroke = f["stroke"] / 1000.0
        self.box_in_robot_x = (d["box"]["pickup_position"]["x"][0] + d["box"]["pickup_position"]["x"][1]) / 2000.0
        # lidar self-occlusion: [angle_min, angle_max] in deg (robot frame) and the height range
        o = d["lidar_occluders"]
        self.occluders = [dict(ang=r["angle_deg"], h=r["h"], moves=False) for r in o["rails"]]
        self.occluders.append(dict(ang=o["rack"]["angle_deg"], h=o["rack"]["h_lowest"], moves=True))


class Arena:
    def __init__(self, path, crate_height=0.12, wall_height=0.25):
        d = yaml.safe_load(open(path))
        g = d["grid"]
        p, ps, wt = g["pitch"], g["post_size"], g["wall_thickness"]
        self.pitch = p
        self.post_height = g["post_height"]
        self.wall_height = g.get("wall_height", wall_height)       # ASSUMPTION unless set in the yaml
        self.posts = [rect(i * p, j * p, ps, ps, 0.0) for i, j in d["posts"]]
        self.walls = []
        for (i0, j0), (i1, j1) in d["walls"]:
            x0, y0, x1, y1 = i0 * p, j0 * p, i1 * p, j1 * p
            self.walls.append(rect((x0 + x1) / 2, (y0 + y1) / 2, math.hypot(x1 - x0, y1 - y0),
                                   wt, math.atan2(y1 - y0, x1 - x0)))
        self.size = 4 * p
        sx, sy, syaw = d["start"]["robot_pose"]
        self.start = (sx, sy, math.radians(syaw))
        c = d["crates"]
        self.crate_size = c["size"]
        self.crate_height = crate_height
        self.crates = []
        for k in c["list"]:
            th = math.radians(k["yaw_deg"])
            self.crates.append(dict(name=k["name"], color=k["color"], pair=k.get("pair"),
                                    x=k["x"], y=k["y"], th=th, z=0.0, carried=False, on=None,
                                    poly=rect(k["x"], k["y"], c["size"], c["size"], th)))

    def obstacles(self):
        return self.posts + self.walls

    def move_crate(self, c, x, y, th, z=None):
        c["x"], c["y"], c["th"] = x, y, th
        if z is not None:
            c["z"] = z
        c["poly"] = rect(x, y, self.crate_size, self.crate_size, th)

    def lidar_segments(self, scan_h):
        """Segments the lidar plane at height scan_h can hit (posts, walls, crates that reach scan_h)."""
        polys = list(self.posts)
        if self.wall_height > scan_h:
            polys += self.walls
        polys += [c["poly"] for c in self.crates if c["z"] < scan_h < c["z"] + self.crate_height]
        return np.vstack([edges(p) for p in polys]) if polys else np.zeros((0, 4))

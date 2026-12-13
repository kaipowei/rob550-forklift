#!/usr/bin/env python3
"""
sim2d_v3.py - 2D simulator for ROB550 Event 3.

v1: arena (posts, walls, crates), robot outline with forks, differential drive,
    RTR controller ported 1:1 from mbot_nav/src/controllers/rtr_controller.cpp (6e921ec),
    collision check (wall/post = red, crate = orange), click-to-goal, arrow-key teleop.
v2: approach check for every crate side (pre-pose 40 cm from the tag face, straight
    insert, turn in place at the pre-pose), drawn on the map and printed as a table.
    "Run" button: pick the selected green crate / stack onto the selected red crate
    (goto pre-pose -> straight in -> attach or release -> reverse out).
v3: A* planner ported from mbot_nav (astar_planner.cpp + obstacle_distance_grid.cpp at 6e921ec,
    plus the robot-only e9b535b heading fix): 0.05 m grid, 8-connected, inflation 0.20 m,
    isLineFree 0.15 m smoothing. RTR now follows a waypoint queue (setPlan / loadNextGoal).
    Clicks and the pre-pose leg use A*; the straight insert still skips A* (as on the robot).
    Crates are NOT in the planner map by default: the lidar cannot see them (crate 12 cm,
    lidar higher). Toggle "crates in map" to compare.
Not yet: tag noise, Monte Carlo.

Run (laptop):   python3 sim2d_v3.py
Self test:      python3 sim2d_v3.py --test          (no window, prints results)
Snapshot:       python3 sim2d_v3.py --png out.png   (no window, saves a picture)

Mouse: left click = goal position, click and drag = goal position + heading.
Keys:  arrows = teleop (cancels the goal), space = play/pause, r = reset.
"""
import argparse
import math
import os

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_YAML = os.path.join(HERE, "mbot_forklift_dimensions.yaml")
ARENA_YAML = os.path.join(HERE, "arena_v1.yaml")
DT = 0.05                 # controller period, same as rtr_controller.hpp dt_
SUBSTEPS = 5              # kinematics integration steps per controller tick
TELEOP_V, TELEOP_W = 0.15, 1.0
# v2: approach geometry (m). Robot frame: box center sits at x = 0.138 when the fork is fully in
# (mbot_forklift_dimensions.yaml box.pickup_position x 88..188).
BOX_IN_ROBOT_X = 0.138
GO_DIST = 0.40            # pre-pose: robot center 0.40 m from the tag face (same as insert_test GO_DIST)
SWEEP_STEP = 0.01         # straight-in collision check every 1 cm
TURN_STEP_DEG = 5         # turn-in-place check every 5 deg
REVERSE_V = 0.10          # back-out speed (the real RTR cannot reverse: needs its own /cmd_vel code)
# v3: planner constants, same as mbot_nav
MAP_RES = 0.05            # slam_toolbox resolution
INFLATION = 0.20          # astar_planner.hpp inflation_radius_
LINE_FREE = 0.15          # astar_planner.cpp isLineFree threshold


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- geometry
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


def _pts_to_edges(P, Q):
    """Min distance from points P (n x 2) to the edges of polygon Q (m x 2), numpy broadcast."""
    A, B = Q, np.roll(Q, -1, axis=0)
    AB = B - A                                            # (m, 2)
    AP = P[:, None, :] - A[None, :, :]                    # (n, m, 2)
    t = np.clip((AP * AB).sum(-1) / np.maximum((AB * AB).sum(-1), 1e-12), 0.0, 1.0)
    return float(np.sqrt(((AP - t[..., None] * AB) ** 2).sum(-1)).min())


CLEAR_CAP = 0.30          # clearance farther than this is not computed (reported as >= 30 cm)


def poly_dist(p, q):
    """v2: distance between two convex polygons, 0 if they overlap, CLEAR_CAP if clearly far."""
    gap = np.maximum(p.min(0) - q.max(0), q.min(0) - p.max(0)).max()   # bounding box gap
    if gap > CLEAR_CAP:
        return CLEAR_CAP
    if overlap(p, q):
        return 0.0
    return min(_pts_to_edges(p, q), _pts_to_edges(q, p))


# ---------------------------------------------------------------- models
class Robot:
    """Shapes in the robot frame (m): origin = wheel axle center, x forward, y left."""

    def __init__(self, path):
        d = yaml.safe_load(open(path))
        mm = lambda pts: np.array(pts, dtype=float) / 1000.0
        self.body_draw = mm(d["body_outline_no_forks"]["points"])
        self.body_hit = mm(d["body_outline_convex_hull"]["points"])   # convex, for collision
        self.forks = [mm(d["forks"]["left"]["polygon"]), mm(d["forks"]["right"]["polygon"])]
        self.x = self.y = self.th = 0.0

    def world(self, local, pose=None):
        x, y, th = pose if pose else (self.x, self.y, self.th)
        return transform(local, x, y, th)

    def hit_shapes(self, pose=None):
        return [self.world(self.body_hit, pose)] + [self.world(f, pose) for f in self.forks]

    def step(self, v, w, dt):
        h = dt / SUBSTEPS
        for _ in range(SUBSTEPS):
            self.x += v * math.cos(self.th) * h
            self.y += v * math.sin(self.th) * h
            self.th = wrap(self.th + w * h)


class Arena:
    def __init__(self, path):
        d = yaml.safe_load(open(path))
        g = d["grid"]
        p, ps, wt = g["pitch"], g["post_size"], g["wall_thickness"]
        self.posts = [rect(i * p, j * p, ps, ps, 0.0) for i, j in d["posts"]]
        self.walls = []
        for (i0, j0), (i1, j1) in d["walls"]:
            x0, y0, x1, y1 = i0 * p, j0 * p, i1 * p, j1 * p
            self.walls.append(rect((x0 + x1) / 2, (y0 + y1) / 2, math.hypot(x1 - x0, y1 - y0),
                                   wt, math.atan2(y1 - y0, x1 - x0)))
        self.size = 4 * p
        self.start_box = d["start"]["box"]
        sx, sy, syaw = d["start"]["robot_pose"]
        self.start = (sx, sy, math.radians(syaw))
        c = d["crates"]
        self.crate_size = c["size"]
        self.crates = []
        for k in c["list"]:
            th = math.radians(k["yaw_deg"])
            self.crates.append(dict(k, th=th, poly=rect(k["x"], k["y"], c["size"], c["size"], th),
                                    on=None))          # v2: on = name of the crate it is stacked on

    def obstacles(self):
        return self.posts + self.walls

    def crate(self, name):
        return next(c for c in self.crates if c["name"] == name)

    def move_crate(self, c, x, y, th):
        c["x"], c["y"], c["th"] = x, y, th
        c["poly"] = rect(x, y, self.crate_size, self.crate_size, th)


# ---------------------------------------------------------------- v2: approach check
def approach_options(arena, robot, crate, carrying=False):
    """Every side the robot can drive straight into `crate` from.
    Green (pick): 2 sides along the slots. Red (stack, carrying a square crate): all 4 sides.
    For each side: pre-pose 0.40 m from the tag face, straight sweep to the final pose,
    clearance to walls/posts/other crates, and whether a full turn in place at the pre-pose is free."""
    sides = (0, 90, 180, 270) if carrying else (0, 180)
    half = arena.crate_size / 2
    carry_local = rect(BOX_IN_ROBOT_X, 0.0, arena.crate_size, arena.crate_size, 0.0)
    others = [c["poly"] for c in arena.crates if c is not crate and not c.get("carried")]
    fixed = arena.obstacles() + others
    out = []
    for side in sides:
        a = crate["th"] + math.radians(side)
        nx, ny = math.cos(a), math.sin(a)                 # from crate center toward the robot
        heading = wrap(a + math.pi)                       # robot faces the crate
        def pose(dist_center):
            return (crate["x"] + dist_center * nx, crate["y"] + dist_center * ny, heading)
        pre, final = pose(half + GO_DIST), pose(BOX_IN_ROBOT_X)
        hit, clear = False, math.inf
        n = int(round((half + GO_DIST - BOX_IN_ROBOT_X) / SWEEP_STEP))
        for k in range(n + 1):
            p = pose(half + GO_DIST - k * SWEEP_STEP)
            shapes = robot.hit_shapes(p)
            if carrying:
                shapes.append(robot.world(carry_local, p))
            for s in shapes:
                for o in fixed:
                    dd = poly_dist(s, o)
                    clear = min(clear, dd)
                    hit |= dd == 0.0
            if overlap(shapes[0], crate["poly"]):           # body (not forks) must not touch the target
                hit = True
        turn_ok = True
        for deg in range(0, 360, TURN_STEP_DEG):
            p = (pre[0], pre[1], math.radians(deg))
            shapes = robot.hit_shapes(p) + ([robot.world(carry_local, p)] if carrying else [])
            if any(overlap(s, o) for s in shapes for o in fixed + [crate["poly"]]):
                turn_ok = False
                break
        out.append(dict(side=side, pre=pre, final=final, ok=not hit, clear=clear, turn_ok=turn_ok))
    return out


def best_option(opts):
    good = [o for o in opts if o["ok"]]
    if not good:
        return None
    return max(good, key=lambda o: (o["turn_ok"], o["clear"]))


class RTR:
    """Port of RTRController (rtr_controller.cpp / .hpp at 6e921ec). Same constants and states."""
    dist_thresh, angle_thresh = 0.02, 0.02
    realign_thresh, heading_lock_dist = 0.35, 0.10
    min_lin, min_ang = 0.04, 0.15
    Kp_lin, Kd_lin, Kp_ang, Kd_ang = 1.0, 0.01, 2.0, 0.05      # Ki = 0 on the robot

    def __init__(self, max_lin=0.3, max_ang=1.0, acc_lin=0.6, acc_ang=3.0):
        self.max_lin, self.max_ang = max_lin, max_ang
        self.acc_lin = self.dec_lin = acc_lin
        self.acc_ang = self.dec_ang = acc_ang
        self.goal = None
        self.queue = []
        self.state = "IDLE"
        self.last_v = self.last_w = 0.0
        self._reset_pid()

    def _reset_pid(self):
        self.lin_last = self.ang_last = None

    def set_goal(self, gx, gy, gth):
        self.set_plan([(gx, gy, gth)], None, None)

    def set_plan(self, waypoints, x, y):
        """v3: port of RTRController::setPlan (skip waypoints already within dist_thresh)."""
        self.queue = list(waypoints)
        while x is not None and self.queue and \
                math.hypot(self.queue[0][0] - x, self.queue[0][1] - y) < self.dist_thresh:
            self.queue.pop(0)
        self._load_next()

    def _load_next(self):
        self.state = "ROTATE_TO_TARGET"
        self._reset_pid()
        if self.queue:
            self.goal = self.queue.pop(0)
        else:
            self.goal, self.state = None, "DONE"

    def cancel(self):
        self.goal, self.state, self.queue = None, "IDLE", []

    def _pid(self, err, which):
        last = self.lin_last if which == "lin" else self.ang_last
        if last is None:
            last = err
        d = (err - last) / DT
        if which == "lin":
            self.lin_last = err
            return self.Kp_lin * err + self.Kd_lin * d
        self.ang_last = err
        return self.Kp_ang * err + self.Kd_ang * d

    def compute(self, x, y, th):
        if self.goal is None:
            self.last_v = self.last_w = 0.0
            return 0.0, 0.0
        gx, gy, gth = self.goal
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        ang_err = wrap(math.atan2(dy, dx) - th)
        v = w = 0.0
        if self.state != "ROTATE_TO_FINAL" and dist < self.dist_thresh:
            self.state = "ROTATE_TO_FINAL"
            self._reset_pid()
        if self.state == "ROTATE_TO_TARGET":
            if abs(ang_err) < self.angle_thresh:
                self.state = "TRANSLATE"
                self._reset_pid()
            else:
                w = self._pid(ang_err, "ang")
                w = math.copysign(min(abs(w), math.sqrt(2 * self.dec_ang * abs(ang_err))), w)
                if abs(w) < self.min_ang:
                    w = math.copysign(self.min_ang, ang_err)
        elif self.state == "TRANSLATE":
            along = dist * math.cos(ang_err)
            if along < self.dist_thresh:
                self.state = "ROTATE_TO_FINAL"
                self._reset_pid()
            elif abs(ang_err) > self.realign_thresh and dist > self.heading_lock_dist:
                self.state = "ROTATE_TO_TARGET"
                self._reset_pid()
            else:
                v = self._pid(along, "lin")
                v = min(v, math.sqrt(2 * self.dec_lin * along))
                v = max(v, self.min_lin)
                if dist > self.heading_lock_dist:
                    w = self._pid(ang_err, "ang")
        elif self.state == "ROTATE_TO_FINAL":
            fe = wrap(gth - th)
            if abs(fe) < self.angle_thresh:
                self._load_next()                          # robot: loadNextGoal()
            else:
                w = self._pid(fe, "ang")
                w = math.copysign(min(abs(w), math.sqrt(2 * self.dec_ang * abs(fe))), w)
                if abs(w) < self.min_ang:
                    w = math.copysign(self.min_ang, fe)
        v = max(-self.max_lin, min(self.max_lin, v))
        w = max(-self.max_ang, min(self.max_ang, w))

        def slew(t, last, up, down):
            step = up if (abs(t) > abs(last) and t * last >= 0) else down
            return max(last - step, min(last + step, t))
        v = slew(v, self.last_v, self.acc_lin * DT, self.dec_lin * DT)
        w = slew(w, self.last_w, self.acc_ang * DT, self.dec_ang * DT)
        self.last_v, self.last_w = v, w
        return v, w


# ---------------------------------------------------------------- v3: map + A*
class GridMap:
    """Occupancy grid (100 = occupied, 0 = free) + obstacle distance grid (BFS, 8-connected)."""

    def __init__(self, polys, size, res=MAP_RES, margin=0.15):
        from collections import deque
        self.res = res
        self.ox = self.oy = -margin
        self.w = self.h = int(math.ceil((size + 2 * margin) / res))
        self.occ = np.zeros((self.h, self.w), dtype=np.int8)
        boxes = [(p.min(0), p.max(0), p) for p in polys]
        for j in range(self.h):
            for i in range(self.w):
                x0, y0 = self.ox + i * res, self.oy + j * res
                cell = np.array([[x0, y0], [x0 + res, y0], [x0 + res, y0 + res], [x0, y0 + res]])
                for lo, hi, p in boxes:
                    if hi[0] < x0 or lo[0] > x0 + res or hi[1] < y0 or lo[1] > y0 + res:
                        continue
                    if overlap(cell, p):
                        self.occ[j, i] = 100
                        break
        # port of ObstacleDistanceGrid::computeDistances
        self.dist = np.full((self.h, self.w), np.inf)
        q = deque()
        for j, i in zip(*np.nonzero(self.occ >= 50)):
            self.dist[j, i] = 0.0
            q.append((i, j))
        diag = res * math.sqrt(2)
        while q:
            i, j = q.popleft()
            d0 = self.dist[j, i]
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                ni, nj = i + di, j + dj
                if 0 <= ni < self.w and 0 <= nj < self.h:
                    nd = d0 + (diag if di and dj else res)
                    if nd < self.dist[nj, ni]:
                        self.dist[nj, ni] = nd
                        q.append((ni, nj))

    def cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)   # static_cast<int>, like the robot

    def inside(self, i, j):
        return 0 <= i < self.w and 0 <= j < self.h

    def line_free(self, x0, y0, x1, y1):
        """port of AStarPlanner::isLineFree"""
        step, dist, ang = self.res * 0.5, math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
        d = 0.0
        while d <= dist:
            i, j = self.cell(x0 + math.cos(ang) * d, y0 + math.sin(ang) * d)
            if not self.inside(i, j) or self.dist[j, i] < LINE_FREE:
                return False
            d += step
        return True

    def plan(self, start, goal):
        """port of AStarPlanner::planPath + smoothPath, plus the e9b535b heading fix.
        Returns a list of (x, y, theta) waypoints, or None (= "Failed to plan path")."""
        import heapq
        si, sj = self.cell(start[0], start[1])
        gi, gj = self.cell(goal[0], goal[1])
        h = lambda i, j: math.hypot(gi - i, gj - j)
        openq = [(h(si, sj), 0.0, si, sj)]
        cost, came = {(si, sj): 0.0}, {(si, sj): (si, sj)}
        while openq:
            _, g, i, j = heapq.heappop(openq)
            if (i, j) == (gi, gj):
                cells = [(i, j)]
                while came[cells[-1]] != cells[-1]:
                    cells.append(came[cells[-1]])
                cells.reverse()
                raw = [(ci * self.res + self.ox, cj * self.res + self.oy) for ci, cj in cells]
                return self._smooth(raw, goal[2])
            if g > cost.get((i, j), math.inf):
                continue
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                ni, nj = i + di, j + dj
                if not self.inside(ni, nj):
                    continue
                if self.occ[nj, ni] >= 50 or self.occ[nj, ni] < 0 or self.dist[nj, ni] < INFLATION:
                    continue
                ng = g + (math.sqrt(2) if di and dj else 1.0)
                if ng < cost.get((ni, nj), math.inf):
                    cost[(ni, nj)] = ng
                    came[(ni, nj)] = (i, j)
                    heapq.heappush(openq, (ng + h(ni, nj), ng, ni, nj))
        return None

    def _smooth(self, raw, goal_th):
        keep, i, last = [raw[0]], 0, len(raw) - 1
        while i < last:
            j = last
            while j > i + 1 and not self.line_free(*raw[i], *raw[j]):
                j -= 1
            keep.append(raw[j])
            i = j
        out = []
        for k, (x, y) in enumerate(keep):                 # e9b535b: heading toward the NEXT kept point
            th = math.atan2(keep[k + 1][1] - y, keep[k + 1][0] - x) if k + 1 < len(keep) else goal_th
            out.append((x, y, th))
        return out


class Sim:
    def __init__(self):
        self.arena = Arena(ARENA_YAML)
        self.robot = Robot(ROBOT_YAML)
        self.rtr = RTR()
        self.reset()

    def reset(self):
        self.arena = Arena(ARENA_YAML)                   # v2: crates may have moved
        self.robot.x, self.robot.y, self.robot.th = self.arena.start
        self.rtr.cancel()
        self.rtr.last_v = self.rtr.last_w = 0.0
        self.t = 0.0
        self.trail = [(self.robot.x, self.robot.y)]
        self.teleop = (0.0, 0.0)
        self.cmd = (0.0, 0.0)
        self.wall_hits = 0
        self.carried = None          # v2: crate dict on the forks
        self.carry_rel = None        # crate pose in the robot frame (x, y, th), kept from the pick
        self.plan = []               # v2: list of action steps (dicts)
        self.fork = "insert"         # v2: fork height name (display only, no 3D yet)
        self.msg = ""
        self.path = []               # v3: last A* path (for drawing)
        self.build_map()
        self.contact = self.collisions()

    def build_map(self):
        """v3: the planner map. Crates stay out unless crates_in_map (the lidar cannot see them)."""
        polys = self.arena.obstacles()
        if getattr(self, "crates_in_map", False):
            polys = polys + [c["poly"] for c in self.arena.crates if not c.get("carried")]
        self.grid = GridMap(polys, self.arena.size)

    def navigate(self, gx, gy, gth):
        """v3: A* from the robot to (gx, gy, gth), then RTR follows the waypoints."""
        r = self.robot
        path = self.grid.plan((r.x, r.y, r.th), (gx, gy, gth))
        if path is None:
            self.msg = f"A* failed: goal ({gx:.2f}, {gy:.2f}) blocked (inflation {INFLATION} m) or unreachable"
            return False
        self.path = path
        self.rtr.set_plan(path, r.x, r.y)
        return True

    def collisions(self):
        shapes = self.robot.hit_shapes()
        if self.carried:
            shapes.append(self.carried["poly"])
        wall = any(overlap(s, o) for s in shapes for o in self.arena.obstacles())
        # crates touched by the robot; stacked crates and the carried one are ignored
        crates = [c["name"] for c in self.arena.crates
                  if c is not self.carried and not c["on"] and any(overlap(s, c["poly"]) for s in shapes[:3])]
        return wall, crates

    # ---- v2: actions
    def start_action(self, name):
        """Pick a green crate (not carrying) or stack onto a red crate (carrying)."""
        if self.plan:
            self.msg = "busy"
            return False
        c = self.arena.crate(name)
        if c["color"] == "green" and not self.carried and not c["on"]:
            o = best_option(approach_options(self.arena, self.robot, c))
            kind = "pick"
        elif c["color"] == "red" and self.carried:
            o = best_option(approach_options(self.arena, self.robot, c, carrying=True))
            kind = "stack"
        else:
            self.msg = f"cannot {'stack on' if c['color'] == 'red' else 'pick'} {name} now"
            return False
        if o is None:
            self.msg = f"{name}: no collision-free straight approach"
            return False
        back = GO_DIST + self.arena.crate_size / 2 - BOX_IN_ROBOT_X
        if kind == "pick":
            self.plan = [dict(k="fork", h="insert"), dict(k="nav", pose=o["pre"]),
                         dict(k="goto", pose=o["final"]), dict(k="attach", crate=c),
                         dict(k="fork", h="carry"), dict(k="reverse", dist=back)]
        else:
            self.plan = [dict(k="fork", h="stack"), dict(k="nav", pose=o["pre"]),
                         dict(k="goto", pose=o["final"]), dict(k="release", base=c),
                         dict(k="reverse", dist=back), dict(k="fork", h="insert")]
        self.teleop = (0.0, 0.0)
        self.msg = f"{kind} {name} from side {o['side']} deg" + ("" if o["turn_ok"] else " (tight turn)")
        return True

    def _run_plan(self):
        """Advance the current step. Returns the (v, w) command for this tick."""
        while self.plan:
            s = self.plan[0]
            if s["k"] == "fork":
                self.fork = s["h"]
            elif s["k"] in ("goto", "nav"):
                if not s.get("started"):
                    s["started"] = True
                    if s["k"] == "nav":                      # v3: A* leg
                        if not self.navigate(*s["pose"]):
                            self.plan = []
                            return 0.0, 0.0
                    else:                                    # straight leg, skips A* (as on the robot)
                        self.rtr.set_goal(*s["pose"])
                if self.rtr.state != "DONE":
                    return self.rtr.compute(self.robot.x, self.robot.y, self.robot.th)
            elif s["k"] == "attach":
                c, r = s["crate"], self.robot
                dx, dy = c["x"] - r.x, c["y"] - r.y
                cs, sn = math.cos(r.th), math.sin(r.th)
                self.carry_rel = (cs * dx + sn * dy, -sn * dx + cs * dy, wrap(c["th"] - r.th))
                c["carried"] = True
                self.carried = c
                lat = self.carry_rel[1] * 1000
                ang = math.degrees(wrap(self.carry_rel[2] - round(self.carry_rel[2] / math.pi) * math.pi))
                self.msg = f"picked {c['name']}: fork lateral {lat:+.1f} mm, angle {ang:+.1f} deg, " \
                           f"depth short {(self.carry_rel[0] - BOX_IN_ROBOT_X) * 1000:+.1f} mm"
            elif s["k"] == "release":
                c, base = self.carried, s["base"]
                c["carried"], c["on"] = False, base["name"]
                self.carried = None
                off = math.hypot(c["x"] - base["x"], c["y"] - base["y"]) * 1000
                self.msg = f"stacked {c['name']} on {base['name']}: center offset {off:.1f} mm"
            elif s["k"] == "reverse":
                if "x0" not in s:
                    s["x0"] = (self.robot.x, self.robot.y)
                if math.hypot(self.robot.x - s["x0"][0], self.robot.y - s["x0"][1]) < s["dist"]:
                    return -REVERSE_V, 0.0
            self.plan.pop(0)
        return 0.0, 0.0

    def tick(self):
        if self.teleop != (0.0, 0.0):
            self.plan = []
            v, w = self.teleop
        elif self.plan:
            v, w = self._run_plan()
        else:
            v, w = self.rtr.compute(self.robot.x, self.robot.y, self.robot.th)
        self.cmd = (v, w)
        self.robot.step(v, w, DT)
        self.t += DT
        if self.carried:                                   # crate rides on the forks
            r, (bx, by, bth) = self.robot, self.carry_rel
            cs, sn = math.cos(r.th), math.sin(r.th)
            self.arena.move_crate(self.carried, r.x + cs * bx - sn * by, r.y + sn * bx + cs * by, wrap(r.th + bth))
        if v or w:
            self.trail.append((self.robot.x, self.robot.y))
        was_wall = self.contact[0]
        self.contact = self.collisions()
        if self.contact[0] and not was_wall:
            self.wall_hits += 1


# ---------------------------------------------------------------- drawing
def draw_static(ax, arena):
    from matplotlib.patches import Polygon, Rectangle
    for w in arena.walls:
        ax.add_patch(Polygon(w, closed=True, fc="0.25", ec="none"))
    for p in arena.posts:
        ax.add_patch(Polygon(p, closed=True, fc="0.1", ec="none"))
    (x0, y0), (x1, y1) = arena.start_box
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="0.92", ec="0.5"))
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, "START", ha="center", va="center", fontsize=8)
    m = 0.08
    ax.set_xlim(-m, arena.size + m)
    ax.set_ylim(-m, arena.size + m)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.2)


class CrateArt:
    """v2: crate patches that follow the crate (it can be carried)."""

    def __init__(self, ax, c, size):
        from matplotlib.patches import Polygon
        self.name, self.size = c["name"], size
        self.col = "tab:green" if c["color"] == "green" else "tab:red"
        self.box = ax.add_patch(Polygon(c["poly"], closed=True, fc=self.col, alpha=0.25, ec=self.col,
                                        lw=1.5, zorder=4))
        self.slots = [ax.add_patch(Polygon(c["poly"], closed=True, fc="white", ec=self.col, lw=0.5,
                                           alpha=0.8, zorder=5)) for _ in range(2)]
        self.label = ax.text(c["x"], c["y"] + 0.085, c["name"], ha="center", fontsize=7, color=self.col,
                             zorder=6)

    def update(self, c):
        s = self.size
        self.box.set_xy(c["poly"])
        self.box.set_alpha(0.6 if c["on"] else 0.25)
        for patch, sy in zip(self.slots, (0.0225, -0.0225)):       # two fork slots along box local x
            patch.set_xy(transform(np.array([[-s / 2, sy + 0.0175], [s / 2, sy + 0.0175],
                                             [s / 2, sy - 0.0175], [-s / 2, sy - 0.0175]]),
                                   c["x"], c["y"], c["th"]))
        self.label.set_position((c["x"], c["y"] + 0.085))
        self.label.set_text(f"{c['name']} on {c['on']}" if c["on"] else c["name"])


def draw_approaches(ax, arena, robot):
    """v2: green = clear, gold = clear but tight turn at the pre-pose, red dotted = collision."""
    table = []
    for c in arena.crates:
        for o in approach_options(arena, robot, c, carrying=(c["color"] == "red")):
            col = ("tab:green" if o["turn_ok"] else "gold") if o["ok"] else "tab:red"
            (x0, y0, _), (x1, y1, _) = o["pre"], o["final"]
            ax.plot([x0, x1], [y0, y1], ":" if not o["ok"] else "-", color=col, lw=1.2, alpha=0.8, zorder=2)
            ax.plot([x0], [y0], "o", ms=3, color=col, zorder=2)
            table.append((c["name"], o))
    return table


class View:
    def __init__(self, sim, interactive=True):
        import matplotlib.pyplot as plt
        from matplotlib.patches import Polygon
        self.plt, self.sim = plt, sim
        for k in ("keymap.back", "keymap.forward", "keymap.home", "keymap.save", "keymap.pan",
                  "keymap.zoom", "keymap.fullscreen", "keymap.grid", "keymap.xscale", "keymap.yscale"):
            plt.rcParams[k] = []
        self.fig = plt.figure(figsize=(11, 8.5))
        self.ax = self.fig.add_axes([0.06, 0.12, 0.62, 0.84])
        draw_static(self.ax, sim.arena)
        self.infl = None
        self._draw_inflation()
        draw_approaches(self.ax, sim.arena, sim.robot)
        self.crate_art = [CrateArt(self.ax, c, sim.arena.crate_size) for c in sim.arena.crates]
        r = sim.robot
        self.body = self.ax.add_patch(Polygon(r.world(r.body_draw), closed=True, fc="0.75", ec="k", lw=0.8))
        self.forks = [self.ax.add_patch(Polygon(r.world(f), closed=True, fc="tab:orange", ec="k", lw=0.5))
                      for f in r.forks]
        self.trail, = self.ax.plot([], [], "-", color="tab:blue", lw=0.8, alpha=0.6)
        self.goal_mark, = self.ax.plot([], [], "-", color="tab:purple", lw=2)
        self.goal_dot, = self.ax.plot([], [], "o", color="tab:purple", ms=5)
        self.path_line, = self.ax.plot([], [], ".--", color="tab:purple", lw=1, ms=6, alpha=0.7, zorder=3)
        self.info = self.fig.text(0.71, 0.95, "", va="top", family="monospace", fontsize=9)
        self.msg = self.fig.text(0.06, 0.04, "", fontsize=9, color="tab:blue")
        self.fig.text(0.86, 0.66, "left click: goal\nclick + drag:\n  goal + heading\n"
                      "arrows: teleop\nspace: play/pause\nr: reset\n\nblue = inflation\nlines: green = clear\n"
                      "gold = tight turn\nred dotted = hits", va="top", fontsize=8, color="0.3")
        self.running = True
        self.speed = 1.0
        self.acc = 0.0
        self.press = None
        self.keys = set()
        if interactive:
            self._widgets()
        self.redraw()

    def _draw_inflation(self):
        """v3: shade cells A* will not enter (closer than INFLATION to an obstacle in the map)."""
        g = self.sim.grid
        if self.infl is not None:
            self.infl.remove()
        mask = np.ma.masked_where(g.dist >= INFLATION, np.ones_like(g.dist))
        self.infl = self.ax.imshow(mask, origin="lower", cmap="Blues", vmin=0, vmax=3, alpha=0.35,
                                   extent=(g.ox, g.ox + g.w * g.res, g.oy, g.oy + g.h * g.res), zorder=0)

    def toggle_crates(self):
        self.sim.crates_in_map = not getattr(self.sim, "crates_in_map", False)
        self.sim.build_map()
        self._draw_inflation()
        self.sim.msg = f"crates in planner map: {self.sim.crates_in_map}"

    def _widgets(self):
        from matplotlib.widgets import Button, Slider
        self.b_play = Button(self.fig.add_axes([0.71, 0.05, 0.08, 0.05]), "Pause")
        self.b_step = Button(self.fig.add_axes([0.80, 0.05, 0.08, 0.05]), "Step")
        self.b_reset = Button(self.fig.add_axes([0.89, 0.05, 0.08, 0.05]), "Reset")
        self.s_speed = Slider(self.fig.add_axes([0.75, 0.13, 0.20, 0.03]), "speed", 0.25, 5.0, valinit=1.0)
        self.b_play.on_clicked(lambda _e: self.toggle())
        self.b_step.on_clicked(lambda _e: self.step_once())
        self.b_reset.on_clicked(lambda _e: self.do_reset())
        self.s_speed.on_changed(lambda v: setattr(self, "speed", v))
        from matplotlib.widgets import RadioButtons
        names = [c["name"] for c in self.sim.arena.crates]
        self.fig.text(0.71, 0.67, "crate:", fontsize=9)
        self.r_crate = RadioButtons(self.fig.add_axes([0.71, 0.36, 0.12, 0.30]), names)
        self.b_run = Button(self.fig.add_axes([0.71, 0.27, 0.12, 0.05]), "Run pick/stack")
        self.b_run.on_clicked(lambda _e: self.sim.start_action(self.r_crate.value_selected))
        from matplotlib.widgets import CheckButtons
        self.c_map = CheckButtons(self.fig.add_axes([0.71, 0.20, 0.14, 0.05]), ["crates in map"], [False])
        self.c_map.on_clicked(lambda _l: self.toggle_crates())
        c = self.fig.canvas
        c.mpl_connect("button_press_event", self.on_press)
        c.mpl_connect("button_release_event", self.on_release)
        c.mpl_connect("key_press_event", self.on_key)
        c.mpl_connect("key_release_event", self.on_key_up)

    # ---- events
    def toggle(self):
        self.running = not self.running
        self.b_play.label.set_text("Pause" if self.running else "Play")

    def step_once(self):
        self.sim.tick()
        self.redraw()

    def do_reset(self):
        self.sim.reset()
        self.redraw()

    def _in_map(self, e):
        tb = getattr(self.fig.canvas, "toolbar", None)
        return e.inaxes is self.ax and e.button == 1 and not (tb and tb.mode)

    def on_press(self, e):
        if self._in_map(e):
            self.press = (e.xdata, e.ydata)

    def on_release(self, e):
        if self.press is None:
            return
        x0, y0 = self.press
        self.press = None
        x1, y1 = (e.xdata, e.ydata) if e.inaxes is self.ax else (x0, y0)
        r = self.sim.robot
        if math.hypot(x1 - x0, y1 - y0) > 0.03:
            th = math.atan2(y1 - y0, x1 - x0)                  # dragged: heading = drag direction
        else:
            th = math.atan2(y0 - r.y, x0 - r.x)                # clicked: face along the path
        self.sim.teleop = (0.0, 0.0)
        self.sim.plan = []
        self.sim.navigate(x0, y0, th)                         # v3: A*, no more driving through walls
        self.redraw()

    def _teleop_from_keys(self):
        v = TELEOP_V * (("up" in self.keys) - ("down" in self.keys))
        w = TELEOP_W * (("left" in self.keys) - ("right" in self.keys))
        self.sim.teleop = (v, w)
        if v or w:
            self.sim.rtr.cancel()

    def on_key(self, e):
        if e.key in ("up", "down", "left", "right"):
            self.keys.add(e.key)
            self._teleop_from_keys()
        elif e.key == " ":
            self.toggle()
        elif e.key == "r":
            self.do_reset()

    def on_key_up(self, e):
        self.keys.discard(e.key)
        self._teleop_from_keys()

    # ---- loop
    def frame(self, _i):
        if self.running:
            self.acc += self.speed
            while self.acc >= 1.0:
                self.sim.tick()
                self.acc -= 1.0
        self.redraw()

    def redraw(self):
        s, r = self.sim, self.sim.robot
        wall, crates = s.contact
        self.body.set_xy(r.world(r.body_draw))
        self.body.set_facecolor("tomato" if wall else ("orange" if crates else "0.75"))
        for p, f in zip(self.forks, r.forks):
            p.set_xy(r.world(f))
        for art in self.crate_art:
            art.update(s.arena.crate(art.name))
        self.msg.set_text(s.msg)
        t = np.array(s.trail)
        self.trail.set_data(t[:, 0], t[:, 1])
        if s.rtr.goal or s.rtr.queue:
            p = np.array([(x, y) for x, y, _ in s.path]) if s.path else np.zeros((0, 2))
            self.path_line.set_data(p[:, 0], p[:, 1])
        else:
            self.path_line.set_data([], [])
        if s.rtr.goal:
            gx, gy, gth = (s.rtr.queue[-1] if s.rtr.queue else s.rtr.goal)
            self.goal_dot.set_data([gx], [gy])
            self.goal_mark.set_data([gx, gx + 0.12 * math.cos(gth)], [gy, gy + 0.12 * math.sin(gth)])
        else:
            self.goal_dot.set_data([], [])
            self.goal_mark.set_data([], [])
        v, w = s.cmd
        self.info.set_text(
            f"t        {s.t:7.2f} s\n"
            f"x        {r.x:7.3f} m\n"
            f"y        {r.y:7.3f} m\n"
            f"yaw      {math.degrees(r.th):7.1f} deg\n"
            f"cmd v    {v:7.3f} m/s\n"
            f"cmd w    {w:7.3f} rad/s\n"
            f"RTR      {s.rtr.state}\n"
            f"wall     {'HIT' if wall else 'clear'}  (hits {s.wall_hits})\n"
            f"crate    {', '.join(crates) if crates else '-'}\n"
            f"fork     {s.fork}\n"
            f"carrying {s.carried['name'] if s.carried else '-'}\n"
            f"steps    {len(s.plan)}\n"
            f"waypts   {len(s.rtr.queue) + (1 if s.rtr.goal else 0)}")

    def run(self):
        from matplotlib.animation import FuncAnimation
        self.anim = FuncAnimation(self.fig, self.frame, interval=int(DT * 1000), cache_frame_data=False)
        self.plt.show()


# ---------------------------------------------------------------- headless checks
def self_test():
    sim = Sim()
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        ok &= bool(cond)
        print(f"[{'PASS' if cond else 'FAIL'}] {name} {detail}")

    check("start pose is collision free", not sim.contact[0] and not sim.contact[1])
    # 1. RTR: 0.30 m straight, then 90 deg turn in place
    sim.reset()
    x0, y0, th0 = sim.robot.x, sim.robot.y, sim.robot.th
    sim.rtr.set_goal(x0 + 0.30 * math.cos(th0), y0 + 0.30 * math.sin(th0), th0)
    while sim.rtr.goal and sim.t < 20:
        sim.tick()
    d = math.hypot(sim.robot.x - x0, sim.robot.y - y0)
    check("RTR 0.30 m straight finishes", sim.rtr.state == "DONE", f"moved {d * 100:.1f} cm in {sim.t:.1f} s")
    check("RTR stops within dist_thresh (2 cm)", abs(d - 0.30) <= 0.021, f"short by {(0.30 - d) * 100:.1f} cm")
    t1 = sim.t
    sim.rtr.set_goal(sim.robot.x, sim.robot.y, wrap(th0 + math.pi / 2))
    while sim.rtr.goal and sim.t < 40:
        sim.tick()
    turn = math.degrees(wrap(sim.robot.th - th0))
    check("RTR 90 deg turn finishes", sim.rtr.state == "DONE", f"turned {turn:.1f} deg in {sim.t - t1:.1f} s")
    # 2. collision: robot center on the left wall must hit, open floor must not
    r = sim.robot
    r.x, r.y, r.th = 0.0, 0.9, 0.0
    check("robot on the left wall -> HIT", sim.collisions()[0])
    r.x, r.y, r.th = 1.8, 0.9, 0.0
    check("robot in the open room -> clear", not sim.collisions()[0])
    # 3. forks under a crate: fork tips inside G3 must report crate contact
    c = next(k for k in sim.arena.crates if k["name"] == "G3")
    r.x, r.y, r.th = c["x"] + 0.14, c["y"], math.pi              # facing the crate from +x
    check("forks reaching into G3 -> crate contact", "G3" in sim.collisions()[1])

    # 4. v2 approach table
    sim.reset()
    print("\ncrate side  ok   turn  clearance   pre-pose (x, y, yaw)")
    for c in sim.arena.crates:
        for o in approach_options(sim.arena, sim.robot, c, carrying=(c["color"] == "red")):
            x, y, th = o["pre"]
            print(f"{c['name']:<5} {o['side']:>4}  {'yes' if o['ok'] else 'NO ':<4} {'yes' if o['turn_ok'] else 'NO ':<4}"
                  f"  {o['clear'] * 100:6.1f} cm   ({x:.2f}, {y:.2f}, {math.degrees(th):6.1f})")
    print()

    # 5. v2 pick G3 then stack on R3 (robot teleported near each pre-pose: no planner yet)
    def run_to_end(limit):
        t0 = sim.t
        while sim.plan and sim.t - t0 < limit:
            sim.tick()
        return not sim.plan
    g3 = best_option(approach_options(sim.arena, sim.robot, sim.arena.crate("G3")))
    r.x, r.y, r.th = g3["pre"][0] + 0.05, g3["pre"][1], g3["pre"][2]
    check("pick G3 starts", sim.start_action("G3"), sim.msg)
    check("pick G3 finishes", run_to_end(60) and sim.carried is not None, sim.msg)
    check("no wall hit during pick", sim.wall_hits == 0, f"hits {sim.wall_hits}")
    r3 = best_option(approach_options(sim.arena, sim.robot, sim.arena.crate("R3"), carrying=True))
    r.x, r.y, r.th = r3["pre"][0] + 0.05, r3["pre"][1] + 0.05, r3["pre"][2]
    sim.tick()
    check("stack on R3 starts", sim.start_action("R3"), sim.msg)
    check("stack on R3 finishes", run_to_end(60) and sim.arena.crate("G3")["on"] == "R3", sim.msg)
    g, b = sim.arena.crate("G3"), sim.arena.crate("R3")
    off = math.hypot(g["x"] - b["x"], g["y"] - b["y"]) * 1000
    check("stack center offset < 25 mm", off < 25, f"{off:.1f} mm")
    check("no wall hit during stack", sim.wall_hits == 0, f"hits {sim.wall_hits}")

    # 6. v3: A* port
    sim.reset()
    g = sim.grid
    check("A* refuses a goal on the middle wall", g.plan(sim.arena.start, (1.21, 1.5, 0.0)) is None)
    p = g.plan(sim.arena.start, (1.8, 2.0, 0.0))
    check("A* plans START -> right room", p is not None, f"{len(p) if p else 0} waypoints")
    if p:
        dmin = min(g.dist[g.cell(x, y)[1], g.cell(x, y)[0]] for x, y, _ in p[1:])
        check("all waypoints (after start) outside inflation", dmin >= INFLATION, f"min {dmin:.2f} m")
    # 7. v3: full run from START, no teleport: pick G3 -> stack on R3
    sim.reset()
    check("full run: pick G3 starts", sim.start_action("G3"), sim.msg)
    done = run_to_end(120)
    check("full run: pick G3 finishes", done and sim.carried is not None, f"{sim.msg}  t {sim.t:.1f} s")
    check("full run: no wall hit (pick)", sim.wall_hits == 0, f"hits {sim.wall_hits}")
    t_pick = sim.t
    check("full run: stack R3 starts", sim.start_action("R3"), sim.msg)
    done = run_to_end(120)
    check("full run: stack R3 finishes", done and sim.arena.crate("G3")["on"] == "R3",
          f"{sim.msg}  t {sim.t - t_pick:.1f} s")
    check("full run: no wall hit (stack)", sim.wall_hits == 0, f"hits {sim.wall_hits}")
    print(f"\none crate pair took {sim.t:.1f} s in sim (4 pairs x this = {4 * sim.t / 60:.1f} min of 10)")
    return ok


def snapshot(path):
    import matplotlib
    matplotlib.use("Agg")
    sim = Sim()
    sim.start_action("G3")                 # v3: show an A* leg in progress
    for _ in range(150):
        sim.tick()
    v = View(sim, interactive=False)
    v.fig.savefig(path, dpi=110)
    print("saved", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", action="store_true", help="run headless checks and exit")
    ap.add_argument("--png", help="save a snapshot picture and exit")
    a = ap.parse_args()
    if a.test:
        raise SystemExit(0 if self_test() else 1)
    if a.png:
        snapshot(a.png)
    else:
        View(Sim()).run()

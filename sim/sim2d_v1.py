#!/usr/bin/env python3
"""
sim2d_v1.py - 2D simulator for ROB550 Event 3 (geometry + driving only).

v1: arena (posts, walls, crates), robot outline with forks, differential drive,
    RTR controller ported 1:1 from mbot_nav/src/controllers/rtr_controller.cpp (6e921ec),
    collision check (wall/post = red, crate = orange), click-to-goal, arrow-key teleop.
Not in v1: tag noise, insert/lift, task state machine, Monte Carlo.

Run (laptop):   python3 sim2d_v1.py
Self test:      python3 sim2d_v1.py --test          (no window, prints results)
Snapshot:       python3 sim2d_v1.py --png out.png   (no window, saves a picture)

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

    def world(self, local):
        return transform(local, self.x, self.y, self.th)

    def hit_shapes(self):
        return [self.world(self.body_hit)] + [self.world(f) for f in self.forks]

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
            self.crates.append(dict(k, th=th, poly=rect(k["x"], k["y"], c["size"], c["size"], th)))

    def obstacles(self):
        return self.posts + self.walls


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
        self.state = "IDLE"
        self.last_v = self.last_w = 0.0
        self._reset_pid()

    def _reset_pid(self):
        self.lin_last = self.ang_last = None

    def set_goal(self, gx, gy, gth):
        self.goal = (gx, gy, gth)
        self.state = "ROTATE_TO_TARGET"
        self._reset_pid()

    def cancel(self):
        self.goal, self.state = None, "IDLE"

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
                self.goal, self.state = None, "DONE"       # robot: loadNextGoal(), no more goals
                self._reset_pid()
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


class Sim:
    def __init__(self):
        self.arena = Arena(ARENA_YAML)
        self.robot = Robot(ROBOT_YAML)
        self.rtr = RTR()
        self.reset()

    def reset(self):
        self.robot.x, self.robot.y, self.robot.th = self.arena.start
        self.rtr.cancel()
        self.rtr.last_v = self.rtr.last_w = 0.0
        self.t = 0.0
        self.trail = [(self.robot.x, self.robot.y)]
        self.teleop = (0.0, 0.0)
        self.cmd = (0.0, 0.0)
        self.wall_hits = 0
        self.contact = self.collisions()

    def collisions(self):
        shapes = self.robot.hit_shapes()
        wall = any(overlap(s, o) for s in shapes for o in self.arena.obstacles())
        crates = [c["name"] for c in self.arena.crates if any(overlap(s, c["poly"]) for s in shapes)]
        return wall, crates

    def tick(self):
        if self.teleop != (0.0, 0.0):
            v, w = self.teleop
        else:
            v, w = self.rtr.compute(self.robot.x, self.robot.y, self.robot.th)
        self.cmd = (v, w)
        self.robot.step(v, w, DT)
        self.t += DT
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
    s = arena.crate_size
    for c in arena.crates:
        col = "tab:green" if c["color"] == "green" else "tab:red"
        ax.add_patch(Polygon(c["poly"], closed=True, fc=col, alpha=0.25, ec=col, lw=1.5))
        for sy in (0.0225, -0.0225):                    # two fork slots along box local x
            ax.add_patch(Polygon(transform(np.array([[-s / 2, sy + 0.0175], [s / 2, sy + 0.0175],
                                                     [s / 2, sy - 0.0175], [-s / 2, sy - 0.0175]]),
                                           c["x"], c["y"], c["th"]),
                                 closed=True, fc="white", ec=col, lw=0.5, alpha=0.8))
        ax.text(c["x"], c["y"] + 0.085, c["name"], ha="center", fontsize=7, color=col)
    m = 0.08
    ax.set_xlim(-m, arena.size + m)
    ax.set_ylim(-m, arena.size + m)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.2)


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
        r = sim.robot
        self.body = self.ax.add_patch(Polygon(r.world(r.body_draw), closed=True, fc="0.75", ec="k", lw=0.8))
        self.forks = [self.ax.add_patch(Polygon(r.world(f), closed=True, fc="tab:orange", ec="k", lw=0.5))
                      for f in r.forks]
        self.trail, = self.ax.plot([], [], "-", color="tab:blue", lw=0.8, alpha=0.6)
        self.goal_mark, = self.ax.plot([], [], "-", color="tab:purple", lw=2)
        self.goal_dot, = self.ax.plot([], [], "o", color="tab:purple", ms=5)
        self.info = self.fig.text(0.71, 0.95, "", va="top", family="monospace", fontsize=9)
        self.fig.text(0.71, 0.40, "left click: goal position\nclick + drag: goal + heading\n"
                      "arrows: teleop (cancels goal)\nspace: play/pause   r: reset",
                      va="top", fontsize=9, color="0.3")
        self.running = True
        self.speed = 1.0
        self.acc = 0.0
        self.press = None
        self.keys = set()
        if interactive:
            self._widgets()
        self.redraw()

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
        self.sim.rtr.set_goal(x0, y0, th)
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
        t = np.array(s.trail)
        self.trail.set_data(t[:, 0], t[:, 1])
        if s.rtr.goal:
            gx, gy, gth = s.rtr.goal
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
            f"crate    {', '.join(crates) if crates else '-'}")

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
    return ok


def snapshot(path):
    import matplotlib
    matplotlib.use("Agg")
    sim = Sim()
    sim.rtr.set_goal(1.6, 0.9, 0.0)
    for _ in range(200):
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

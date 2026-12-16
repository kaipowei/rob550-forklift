#!/usr/bin/env python3
"""
walls_move_v1.py - movable arena walls for the MuJoCo sim (12/15). Only used with MOVABLE_WALLS=1.

Input: the fitted wall rectangles of world_v1.walls_in_map (posts first, panels after: the posts are fitted to
the SLAM map cells, walls stay straight between posts). Output: one solid body per post and one per panel.
A panel end is hooked to the middle of the side of its post: a point constraint (hinge about the vertical axis),
so a hit swings the panel like a chain link and drags the next post. All bodies only slide on the floor and
turn about the vertical axis (no tilting), which is what the hooks do in real life (top and bottom hook).
No anchor to the floor: any push, from any angle, moves them.

  WALL_DENSITY  kg per m2 of corrugated plastic (default 0.5, ASSUMPTION): a panel = one sheet, a post = 4 sheets
  WALL_MU       sliding friction of a panel on the tile floor (default 0.3, ASSUMPTION)
  POST_MU_X     posts: friction multiplier (default 2.0: "posts are fairly stable", ASSUMPTION)
  WALL_HOOK_T   softness of the hook, s (default 0.012; larger = looser, more tug)
Hook swing limit +-50 deg (Kaipo 12/15) as a soft tendon limit. Not modelled: 1 to 2 cm slack in the hook.
"""
import math
import os

import numpy as np

G = 9.81


def f(*v):
    return " ".join(f"{x:.5f}" for x in v)


def _inertia(m, a, b, h):
    ixx, iyy, izz = m * (b * b + h * h) / 12, m * (a * a + h * h) / 12, m * (a * a + b * b) / 12
    return ixx, iyy, max(izz, 1e-7)


def _head(name, x, y, mass, a, b, h, mu):
    fl = mu * mass * G
    return [f'<body name="{name}" pos="{f(x, y, 0.0)}">',
            f'<inertial pos="0 0 {h / 2:.4f}" mass="{mass:.5f}" diaginertia="{f(*_inertia(mass, a, b, h))}"/>',
            f'<joint name="{name}_x" type="slide" axis="1 0 0" frictionloss="{fl:.5f}" damping="0.3"/>',
            f'<joint name="{name}_y" type="slide" axis="0 1 0" frictionloss="{fl:.5f}" damping="0.3"/>',
            f'<joint name="{name}_yaw" type="hinge" axis="0 0 1" frictionloss="{fl * 0.25 * max(a, b):.6f}" damping="0.01"/>']


def build(polys, H):
    """-> (<body> lines, <connect> lines, <tendon> lines). polys: list of 4x2 arrays."""
    sigma = float(os.environ.get("WALL_DENSITY", "0.5"))
    mu = float(os.environ.get("WALL_MU", "0.3"))
    pmu = mu * float(os.environ.get("POST_MU_X", "2.0"))
    hook = float(os.environ.get("WALL_HOOK_T", "0.012"))
    info = []
    for q in polys:
        e1, e2 = q[1] - q[0], q[2] - q[1]
        a, b = float(np.linalg.norm(e1)), float(np.linalg.norm(e2))
        info.append(dict(c=q.mean(axis=0), a=a, b=b, yaw=math.atan2(e1[1], e1[0])))
    posts = [i for i, d in enumerate(info) if min(d["a"], d["b"]) > 0.03]
    panels = [i for i, d in enumerate(info) if i not in posts]
    post = float(np.mean([info[i]["a"] for i in posts]))
    body, eq, tn, k = [], [], [], 0
    for i in posts:
        d = info[i]
        m = sigma * 4 * post * H
        body += _head(f"wp{i}", *d["c"], m, d["a"], d["b"], H, pmu)
        body.append(f'<geom name="wall{k}" type="box" pos="0 0 {H / 2:.4f}" euler="0 0 {d["yaw"]:.5f}" '
                    f'size="{f(d["a"] / 2, d["b"] / 2, H / 2)}" group="0" contype="1" conaffinity="0" material="wall"/>')
        body.append("</body>")
        k += 1
    pc = np.array([info[i]["c"] for i in posts])
    for i in panels:
        d = info[i]
        L, t = max(d["a"], d["b"]), min(d["a"], d["b"])
        u = np.array([math.cos(d["yaw"]), math.sin(d["yaw"])]) * (1.0 if d["a"] >= d["b"] else 0.0) \
            + np.array([-math.sin(d["yaw"]), math.cos(d["yaw"])]) * (0.0 if d["a"] >= d["b"] else 1.0)
        Lp = max(L - post + 0.02, 0.05)                    # the sheet between the two posts (1 cm into each post)
        body += _head(f"wl{i}", *d["c"], sigma * Lp * H, Lp, t, H, mu)
        yaw = math.atan2(u[1], u[0])
        body.append(f'<geom name="wall{k}" type="box" pos="0 0 {H / 2:.4f}" euler="0 0 {yaw:.5f}" '
                    f'size="{f(Lp / 2, t / 2, H / 2)}" group="0" contype="1" conaffinity="0" material="wall"/>')
        body.append("</body>")
        k += 1
        for s in (-1, 1):                                  # hook at the middle of the post side
            end = d["c"] + s * u * (L / 2 - post / 2)
            j = int(np.argmin(np.linalg.norm(pc - (d["c"] + s * u * L / 2), axis=1)))
            pi = posts[j]
            rel = end - info[pi]["c"]
            c, sn = math.cos(-info[pi]["yaw"]), math.sin(-info[pi]["yaw"])
            loc = (c * rel[0] - sn * rel[1], sn * rel[0] + c * rel[1])    # in the post's own frame
            eq.append(f'<connect name="hook{i}_{s}" body1="wp{pi}" body2="wl{i}" anchor="{f(loc[0], loc[1], H / 2)}" '
                      f'solref="{hook:.4f} 1" solimp="0.9 0.95 0.001"/>')
            tn.append(f'<fixed name="swing{i}_{s}" limited="true" range="-0.8727 0.8727">'      # +-50 deg hook swing
                      f'<joint joint="wl{i}_yaw" coef="1"/><joint joint="wp{pi}_yaw" coef="-1"/></fixed>')
    return body, eq, tn

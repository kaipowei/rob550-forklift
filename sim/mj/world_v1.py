#!/usr/bin/env python3
"""
world_v1.py - build the MuJoCo model of the Event 3 arena, the boxes and the forklift MBot.

Everything is in the MAP frame of the SLAM map that the layout names, so poses in MuJoCo,
in the layout file and on /map are the same numbers.

  walls, posts : sim/arena_v2.yaml moved by maps/<slam map>_align.yaml, then bent to fit the SLAM map
  boxes        : the layout file; real slot geometry, a tag texture on all four sides
  robot        : sim/mbot_forklift_dimensions.yaml (simplified shapes)

Geom groups: 0 = arena, 1 = boxes, 2 = robot (looks), 3 = robot parts that block lidar beams.
Collision bits: walls 1, boxes 2, floor 4. The robot collides with walls and boxes, not the floor.
"""
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
REPO = os.path.dirname(SIM)
for p in (SIM, REPO):
    sys.path.insert(0, p)

import event3_plan_v1 as plan                      # noqa: E402
from sim2d_v3 import transform              # noqa: E402

WALL_H = 0.255            # posts measured; walls assumed the same height
BOX_H = 0.12
BOX_MASS = 0.10           # kg, ASSUMPTION
SLOT_Z = (0.005, float(os.environ.get("SLOT_TOP", 0.015)))   # slot bottom / top (CAD, not measured); SLOT_TOP env = wider test
SLOT_Y, SLOT_W = 0.0225, float(os.environ.get("SLOT_W", 0.0325))   # SLOT_W env: wider slot = looser insert (12/15)
TAG_HALF = 0.045          # printed square: 0.054 m tag edge * 10 / 6 (Custom48h12 white + data rings)
TAG_Z = 0.066             # tag center height on the face, ASSUMPTION
CAM_POS = (0.058, 0.0, 0.067)
LIDAR_Z = 0.184

BOX_RGBA = {"green": "0.20 0.62 0.30 1", "red": "0.80 0.22 0.20 1"}


def fmt(*v):
    return " ".join(f"{x:.5f}" for x in v)


def box_geom(name, x0, x1, y0, y1, z0, z1, extra):
    """A box geom from its min / max corners."""
    return (f'<geom name="{name}" type="box" pos="{fmt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)}" '
            f'size="{fmt((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)}" {extra}/>')


NODES = {}                # grid node (i, j) -> fitted post position in the map frame (last call)


def walls_from_map(base):
    """A rectangle for every block of occupied cells of the SLAM map (any new map, nothing to align)."""
    occ, _, res, ox, oy = plan.load_map(base + ".yaml")
    left, polys = occ.copy(), []
    for j, i in zip(*np.nonzero(occ)):
        if not left[j, i]:
            continue
        w = 1
        while i + w < occ.shape[1] and left[j, i + w]:
            w += 1
        h = 1
        while j + h < occ.shape[0] and left[j + h, i:i + w].all():
            h += 1
        left[j:j + h, i:i + w] = False
        x0, y0, x1, y1 = ox + i * res, oy + j * res, ox + (i + w) * res, oy + (j + h) * res
        polys.append(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]))
    return polys


def walls_in_map(layout_path, fit=True):
    """Arena wall and post rectangles (4 x 2 arrays) in the map frame.

    The SLAM map is bent (up to about 10 cm from the ideal square grid), and MCL, A* and the box
    positions all live in that bent map. fit=True: move every post so the walls lie on the SLAM
    map's walls (walls stay straight between neighbouring posts)."""
    d = yaml.safe_load(open(layout_path))
    base = os.path.splitext(os.path.join(os.path.dirname(os.path.abspath(layout_path)), d["map"]))[0]
    if os.environ.get("RAW_WALLS") or not os.path.exists(base + "_align.yaml"):
        return walls_from_map(base)          # a new map (RAW_WALLS=1: force it)
    from scipy import ndimage
    a = yaml.safe_load(open(base + "_align.yaml"))
    g = yaml.safe_load(open(os.path.join(SIM, a["arena"])))
    pitch, post, thick = (g["grid"][k] for k in ("pitch", "post_size", "wall_thickness"))
    t = a["arena_to_map"]
    yaw = math.radians(t["yaw_deg"])

    segs = set()                                       # one segment per grid step
    for (i0, j0), (i1, j1) in g["walls"]:
        n = max(abs(i1 - i0), abs(j1 - j0))
        for k in range(n):
            segs.add(tuple((i0 + (i1 - i0) * m // n, j0 + (j1 - j0) * m // n) for m in (k, k + 1)))
    nodes = sorted({tuple(p) for p in g["posts"]} | {p for s in segs for p in s})
    ideal = {n: transform(np.array([[n[0] * pitch, n[1] * pitch]]), t["x"], t["y"], yaw)[0] for n in nodes}
    pos = dict(ideal)

    if fit:
        occ, _, res, ox, oy = plan.load_map(base + ".yaml")
        score = ndimage.gaussian_filter(occ.astype(float), 0.02 / res)

        def sample(pts):
            i, j = (pts[:, 0] - ox) / res - 0.5, (pts[:, 1] - oy) / res - 0.5
            return ndimage.map_coordinates(score, [j, i], order=1).sum()

        steps = np.arange(-0.04, 0.0401, 0.005)
        u = np.linspace(-post / 2, post / 2, 7)        # sample points over one post
        foot = transform(np.array([(a, b) for a in u for b in u]), 0.0, 0.0, yaw)
        for _ in range(6):                             # coordinate descent over the posts
            for n in nodes:
                others = [pos[q if p == n else p] for p, q in segs if n in (p, q)]
                def value(c):
                    line = np.vstack([c + (o - c) * np.linspace(0, 1, 40)[:, None] for o in others] or [foot + c])
                    v = sample(line) - 40.0 * np.sum((c - ideal[n]) ** 2) * max(len(others), 1)
                    if list(n) in g["posts"]:          # the post itself must sit on the map's wall blob
                        v += sample(foot + c) * 40.0 / len(foot)
                    return v
                pos[n] = max((pos[n] + (dx, dy) for dx in steps for dy in steps
                              if math.hypot(*(pos[n] + (dx, dy) - ideal[n])) <= 0.13), key=value)

    NODES.clear()
    NODES.update(pos)
    polys = [transform(np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * post / 2, *pos[tuple(p)], yaw)
             for p in g["posts"]]
    for p, q in sorted(segs):
        v = pos[q] - pos[p]
        L, th = np.linalg.norm(v), math.atan2(v[1], v[0])
        half = np.array([[-L, -thick], [L, -thick], [L, thick], [-L, thick]]) / 2
        polys.append(transform(half, *((pos[p] + pos[q]) / 2), th))
    return polys


def wall_geoms(polys):
    out = []
    for i, q in enumerate(polys):
        c = q.mean(axis=0)
        e1, e2 = q[1] - q[0], q[2] - q[1]
        yaw = math.atan2(e1[1], e1[0])
        out.append(f'<geom name="wall{i}" type="box" pos="{fmt(c[0], c[1], WALL_H / 2)}" euler="0 0 {yaw:.5f}" '
                   f'size="{fmt(np.linalg.norm(e1) / 2, np.linalg.norm(e2) / 2, WALL_H / 2)}" '
                   f'group="0" contype="1" conaffinity="0" material="wall"/>')
    return out


def overlap_mtv(a, b):
    """Smallest move that takes rectangle a (4 x 2) out of rectangle b, or None if they do not overlap."""
    best = None
    for poly in (a, b):
        for i in range(2):
            e = poly[i + 1] - poly[i]
            n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            pa, pb = a @ n, b @ n
            depth = min(pa.max(), pb.max()) - max(pa.min(), pb.min())
            if depth <= 0:
                return None
            sign = 1.0 if pa.mean() >= pb.mean() else -1.0
            if best is None or depth < best[0]:
                best = (depth, sign * n)
    return best[0] * best[1]


def push_out_of_walls(lay, polys, gap=0.002):
    """The layout comes from the SLAM map, the walls from the measured arena: they differ by a few cm.
    Move overlapping boxes out of the walls (changes lay.boxes) -> {name: moved distance in m}."""
    moved = {}
    for name, b in lay.boxes.items():
        x0, y0 = b.x, b.y
        for _ in range(20):
            sq = transform(np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * plan.FACE, b.x, b.y, b.yaw)
            hits = [v for v in (overlap_mtv(sq, q) for q in polys) if v is not None]
            if not hits:
                break
            v = max(hits, key=np.linalg.norm)
            b.x, b.y = b.x + v[0] * (1 + gap / np.linalg.norm(v)), b.y + v[1] * (1 + gap / np.linalg.norm(v))
        d = math.hypot(b.x - x0, b.y - y0)
        if d > 0:
            moved[name] = d
    return moved


def box_body(b):
    """One crate: floor slab, three pillars (leaving the two slots), top block, four tag plates."""
    h = plan.FACE
    k = f'group="1" contype="2" conaffinity="7" rgba="{BOX_RGBA[b.color]}" mass="{{m:.4f}}"'
    s0, s1 = SLOT_Y - SLOT_W / 2, SLOT_Y + SLOT_W / 2
    parts = [("bottom", -h, h, -h, h, 0.0, SLOT_Z[0], 0.08),
             ("col_r", -h, h, -h, -s1, *SLOT_Z, 0.04),
             ("col_m", -h, h, -s0, s0, *SLOT_Z, 0.04),
             ("col_l", -h, h, s1, h, *SLOT_Z, 0.04),
             ("top", -h, h, -h, h, SLOT_Z[1], BOX_H, 0.80)]
    xml = [f'<body name="{b.name}" pos="{fmt(b.x, b.y, 0.0)}" euler="0 0 {b.yaw:.5f}">',
           f'<freejoint name="{b.name}"/>']
    for name, x0, x1, y0, y1, z0, z1, share in parts:
        xml.append(box_geom(f"{b.name}_{name}", x0, x1, y0, y1, z0, z1, k.format(m=share * BOX_MASS)))
    for side, tag, _ in b.faces():
        a = side * math.pi / 2
        # plate frame: z = outward face normal, y = up
        x_axis = (-math.sin(a), math.cos(a), 0.0)
        xml.append(f'<geom name="{b.name}_tag{side}" type="box" size="{TAG_HALF} {TAG_HALF} 0.0004" '
                   f'pos="{fmt((h + 0.0004) * math.cos(a), (h + 0.0004) * math.sin(a), TAG_Z)}" '
                   f'xyaxes="{fmt(*x_axis)} 0 0 1" material="tag{tag}" group="1" contype="0" conaffinity="0" '
                   f'mass="0.00001"/>')
    xml.append("</body>")
    return xml


def robot_body(dim, start):
    mm = 0.001
    vis = 'group="2" contype="0" conaffinity="0"'
    hit = 'group="2" contype="0" conaffinity="3"'
    occ = 'group="3" contype="0" conaffinity="3"'
    dark, grey = 'rgba="0.12 0.12 0.13 1"', 'rgba="0.55 0.57 0.60 1"'
    xml = [f'<body name="base" pos="0 0 0">',
           '<inertial pos="-0.02 0 0.06" mass="1.2" diaginertia="0.004 0.005 0.006"/>',
           f'<joint name="base_x" type="slide" axis="1 0 0" ref="0"/>',
           f'<joint name="base_y" type="slide" axis="0 1 0" ref="0"/>',
           f'<joint name="base_yaw" type="hinge" axis="0 0 1" ref="0"/>']
    for name in ("bottom", "middle", "top"):
        z0, z1 = dim["heights"]["plates"][name]
        xml.append(f'<geom name="plate_{name}" type="mesh" mesh="plate" pos="0 0 {z0 * mm:.4f}" {dark} {hit}/>')
    xml.append(box_geom("core", -0.10, 0.028, -0.055, 0.055, 0.030, 0.137, 'rgba="0.20 0.35 0.55 1" ' + hit))
    for side, y in (("l", 0.0845), ("r", -0.0845)):
        xml.append(f'<geom name="wheel_{side}" type="cylinder" size="0.042 0.012" pos="0 {y} 0.042" '
                   f'euler="1.5708 0 0" rgba="0.05 0.05 0.05 1" {hit}/>')
    xml.append(f'<geom name="caster" type="sphere" size="0.0105" pos="-0.1138 0 0.0106" {grey} {vis}/>')
    for side, y0 in (("r", -0.0555), ("l", 0.0435)):
        xml.append(box_geom(f"rail_{side}", 0.049, 0.061, y0, y0 + 0.012, 0.005, 0.220, grey + " " + occ))
    xml.append(box_geom("top_frame", 0.030, 0.071, -0.0555, 0.0555, 0.1397, 0.150, grey + " " + vis))
    xml.append(box_geom("camera", 0.0323, CAM_POS[0] - 0.001, -0.0155, 0.016, 0.054, 0.0805, dark + " " + vis))
    xml.append(f'<geom name="lidar" type="cylinder" size="0.0351 0.0175" pos="0 0 0.1758" '
               f'rgba="0.02 0.02 0.02 1" {vis}/>')
    xml.append(box_geom("heading", -0.02, 0.025, -0.004, 0.004, 0.1935, 0.195, 'rgba="1 0.85 0 1" ' + vis))
    # onboard camera: looks along +x (MuJoCo cameras look along their -z)
    xml.append(f'<camera name="robot_cam" pos="{fmt(*CAM_POS)}" xyaxes="0 -1 0 0 0 1" fovy="47"/>')

    orange = 'rgba="0.95 0.55 0.10 1" friction="1.0 0.005 0.0001"'
    xml += ['<body name="fork" pos="0 0 0">',
            '<joint name="fork" type="slide" axis="0 0 1" range="0 0.147" damping="1"/>',
            '<inertial pos="0.08 0 0.05" mass="0.08" diaginertia="0.0001 0.0001 0.0001"/>']
    for side, s in (("l", 1), ("r", -1)):
        y0, y1 = sorted((s * 0.009, s * 0.036))
        xml.append(box_geom(f"tine_{side}", 0.085, 0.178, y0, y1, 0.0, 0.005, orange + " " + hit))
        xml.append(f'<geom name="tip_{side}" type="mesh" mesh="tip_{side}" {orange} {hit}/>')
        xml.append(box_geom(f"heel_{side}", 0.080, 0.085, y0, y1, 0.0, 0.025, orange + " " + hit))
        c0, c1 = sorted((s * 0.036, s * 0.0575))
        xml.append(box_geom(f"carriage_{side}", 0.0605, 0.080, c0, c1, 0.001, 0.158, grey + " " + occ))
    xml.append(box_geom("carriage_bar", 0.0615, 0.080, -0.036, 0.036, 0.001, 0.024, grey + " " + vis))
    xml.append(box_geom("rack", 0.0635, 0.072, -0.0369, -0.0265, 0.027, 0.1607, dark + " " + occ))
    xml += ['</body>', '</body>']
    return xml


def mesh_assets(dim):
    plate = np.array(dim["chassis_plate_outline"]["points"]) * 0.001
    verts = [v for x, y in plate for v in (x, y, 0.0, x, y, 0.0047)]
    out = [f'<mesh name="plate" vertex="{fmt(*verts)}"/>']
    for side, s in (("l", 1), ("r", -1)):
        v = []
        for x, y, z in ((0.178, 0.009, 0.005), (0.178, 0.036, 0.005), (0.198, 0.0165, 0.003), (0.198, 0.0285, 0.003)):
            v += [x, s * y, z, x, s * y, 0.0]
        out.append(f'<mesh name="tip_{side}" vertex="{fmt(*v)}"/>')
    return out


def build_xml(layout_path, tag_dir=os.path.join(HERE, "tags")):
    """-> (MJCF string, plan.Layout)."""
    lay = plan.Layout(layout_path)
    dim = yaml.safe_load(open(os.path.join(SIM, "mbot_forklift_dimensions.yaml")))
    tags = []
    for k in range(1, 9):
        tags.append(f'<texture name="tag{k}" type="2d" file="{tag_dir}/tag{k}.png"/>')
        tags.append(f'<material name="tag{k}" texture="tag{k}" rgba="1 1 1 1" specular="0" reflectance="0"/>')
    polys = walls_in_map(layout_path)
    corners = np.vstack(polys)
    cx, cy = (corners.min(axis=0) + corners.max(axis=0)) / 2
    for name, d in push_out_of_walls(lay, polys).items():
        b = lay.boxes[name]
        print(f"[world] box {name} overlapped a wall: moved {d * 100:.1f} cm to ({b.x:.3f}, {b.y:.3f})")
    boxes = [line for b in lay.boxes.values() for line in box_body(b)]
    wall_xml, equality = wall_geoms(polys), ""
    if os.environ.get("MOVABLE_WALLS") == "1":          # light walls that slide (walls_move_v1.py)
        import walls_move_v1
        wall_xml, eq, tn = walls_move_v1.build(polys, WALL_H)
        equality = "<equality>" + "".join(eq) + "</equality><tendon>" + "".join(tn) + "</tendon>"
    xml = f"""<mujoco model="rob550_event3">
  <compiler angle="radian" autolimits="true" balanceinertia="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="3"/>
  <statistic center="{cx:.3f} {cy:.3f} 0.1" extent="2.2"/>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="100" elevation="-55"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.35 0.35 0.35" specular="0.05 0.05 0.05"/>
    <map znear="0.005"/>
  </visual>
  <default>
    <geom solref="0.004 1" solimp="0.95 0.99 0.001" friction="0.8 0.005 0.0001" condim="4"/>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.75 0.82 0.92" rgb2="0.30 0.35 0.45" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.62 0.62 0.60" rgb2="0.57 0.57 0.55" width="256" height="256"/>
    <material name="floor" texture="grid" texrepeat="4 4" texuniform="true" reflectance="0"/>
    <material name="wall" rgba="0.86 0.80 0.66 1" specular="0.1"/>
    {chr(10).join(tags + mesh_assets(dim))}
  </asset>
  <worldbody>
    <light pos="{cx:.2f} {cy:.2f} 3" dir="0 0 -1" diffuse="0.5 0.5 0.5" castshadow="true"/>
    <geom name="floor" type="plane" pos="{cx:.3f} {cy:.3f} 0" size="2.5 2.5 0.1" material="floor" group="0" contype="4" conaffinity="0"/>
    {chr(10).join(wall_xml)}
    {chr(10).join(boxes)}
    {chr(10).join(robot_body(dim, None))}
  </worldbody>
  {equality}
  <actuator>
    <velocity name="vx" joint="base_x" kv="40" forcerange="-12 12"/>
    <velocity name="vy" joint="base_y" kv="40" forcerange="-12 12"/>
    <velocity name="wz" joint="base_yaw" kv="1.0" forcerange="-1.5 1.5"/>
    <position name="fork" joint="fork" kp="3000" kv="120" ctrlrange="0 0.147" forcerange="-25 25"/>
  </actuator>
</mujoco>"""
    return xml, lay


def make_tags(src_dir, out_dir):
    """Upscale the 10 x 10 px images from AprilRobotics/apriltag-imgs (tagCustom48h12) to sharp textures."""
    import cv2
    os.makedirs(out_dir, exist_ok=True)
    for k in range(1, 9):
        img = cv2.imread(os.path.join(src_dir, f"tag48_12_{k:05d}.png"), cv2.IMREAD_UNCHANGED)
        rgb = img[:, :, :3].copy()
        rgb[img[:, :, 3] == 0] = 255
        cv2.imwrite(os.path.join(out_dir, f"tag{k}.png"),
                    cv2.resize(rgb, (200, 200), interpolation=cv2.INTER_NEAREST))


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--make-tags":
        make_tags(sys.argv[2], os.path.join(HERE, "tags"))
    else:
        import mujoco
        xml, _ = build_xml(sys.argv[1])
        m = mujoco.MjModel.from_xml_string(xml)
        print(f"model ok: {m.ngeom} geoms, {m.nq} position variables")

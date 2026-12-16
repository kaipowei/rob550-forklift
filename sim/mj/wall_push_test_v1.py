"""Push test: the robot drives into the arena walls with MOVABLE_WALLS=1. Prints how far each wall moved."""
import math, os, sys
os.environ["MOVABLE_WALLS"] = "1"
import numpy as np, mujoco
import world_v1 as world
lay = sys.argv[1] if len(sys.argv) > 1 else "../../maps/layout_map_1215_1129.yaml"
xml, L = world.build_xml(lay)
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
bodies = [m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith(("wp", "wl"))]
print(len(bodies), "wall bodies, total mass %.2f kg" % sum(m.body(n).mass[0] for n in bodies))
def pos(): return np.array([d.xpos[m.body(n).id][:2] for n in bodies])
def run(vx, vy, secs, start):
    mujoco.mj_resetData(m, d)
    d.qpos[m.joint("base_x").qposadr[0]], d.qpos[m.joint("base_y").qposadr[0]] = start
    mujoco.mj_forward(m, d); p0 = pos()
    for _ in range(int(secs / m.opt.timestep)):
        d.ctrl[m.actuator("vx").id], d.ctrl[m.actuator("vy").id] = vx, vy
        mujoco.mj_step(m, d)
    mv = np.linalg.norm(pos() - p0, axis=1)
    rx = d.qpos[m.joint("base_x").qposadr[0]], d.qpos[m.joint("base_y").qposadr[0]]
    print(f"v=({vx},{vy}) {secs}s: robot ends ({rx[0]:.2f},{rx[1]:.2f}); walls moved >1 cm: {(mv>0.01).sum()}, max {mv.max()*100:.1f} cm, nan={np.isnan(d.qpos).any()}")
    return mv
# robot start pose from the layout, then push toward each side
sx, sy = L.start
for v in [(0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)]:
    run(*v, 6.0, (sx, sy))

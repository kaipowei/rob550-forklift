"""Window demo: robot pushes the movable walls (MOVABLE_WALLS=1). Close the window to stop."""
import os, sys, time
os.environ["MOVABLE_WALLS"] = "1"; os.environ.setdefault("LOWQ", "1")
import numpy as np, mujoco, mujoco.viewer
import world_v1 as world
xml, L = world.build_xml(sys.argv[1] if len(sys.argv) > 1 else "../../maps/layout_event3_slam_v1.yaml")
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
m.vis.quality.shadowsize = 0; m.mat_reflectance[:] = 0
J = lambda n: m.joint(n).qposadr[0]
legs = [((0.25, 0.0), 7.0), ((-0.25, 0.0), 7.0), ((0.0, 0.25), 6.0), ((0.25, 0.25), 5.0)]
d.qpos[J("base_x")], d.qpos[J("base_y")] = L.start
mujoco.mj_forward(m, d)
with mujoco.viewer.launch_passive(m, d) as v:
    v.cam.azimuth, v.cam.elevation, v.cam.distance = 90, -70, 5.0
    for (vx, vy), secs in legs * 2:
        t_end = d.time + secs
        while d.time < t_end and v.is_running():
            t0 = time.time()
            for _ in range(5):
                d.ctrl[m.actuator("vx").id], d.ctrl[m.actuator("vy").id] = vx, vy
                mujoco.mj_step(m, d)
            v.sync(); time.sleep(max(0, 0.01 - (time.time() - t0)))
        if not v.is_running(): break

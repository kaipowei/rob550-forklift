#!/usr/bin/env python3
"""
map_sim_v2.py - map_sim_v1 for the new layout format (event3_plan_v1: boxes G3, R7, ...), plus a fake
camera: TF base_footprint -> tagCustom48h12:K for box faces in front of the robot, so event3_run_v5
can run its real (non --sim) code path with a fake fork.

    python3 map_sim_v2.py ../maps/event3_layout_v5.yaml --start 0 0 0

Fake camera (ASSUMPTION, no noise): face within 1.2 m, inside +-35 deg, seen from its front side.
Two boxes share tag numbers: the nearest visible one is published.
"""
import argparse
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import event3_plan_v1 as plan
import map_sim_v1 as v1

SEE_D, SEE_ANGLE = 1.2, math.radians(35)


class MapSim(v1.MapSim):
    def __init__(self, layout_path, start):
        self.layout_path = layout_path
        super().__init__(plan.Layout(layout_path), start)
        self.create_timer(0.1, self._camera)

    def _publish_maps(self):
        d = yaml.safe_load(open(self.layout_path))
        src = os.path.join(os.path.dirname(os.path.abspath(self.layout_path)), d["map"])
        occ, free, res, ox, oy = plan.load_map(src)
        self.map_pub.publish(self._grid_msg(occ, occ | free, res, ox, oy))
        lay = self.lay
        self.plan_pub.publish(self._grid_msg(lay.occ, lay.occ | lay.free, lay.res, lay.ox, lay.oy))

    def _rebuild(self):
        from scipy import ndimage
        skip = self.ignore | self.gone | ({self.carry} if self.carry else set())
        lay = self.lay
        occ = lay.occ.copy()
        for name in skip:
            occ &= ~lay._box_cells(lay.boxes[name], occ.shape)
        self.occ, self.res, self.ox, self.oy = occ, lay.res, lay.ox, lay.oy
        self.dist = ndimage.distance_transform_edt(~occ) * lay.res

    def _on_event(self, m):
        w = m.data.split()
        if w[0] == "dock":
            self.ignore.add(w[1])
        elif w[0] == "undock":
            self.ignore.clear()
        elif w[0] == "attach":
            self.carry = w[1]
        elif w[0] == "release":
            self.gone.add(self.carry)
            self.carry = None
        self.get_logger().info(f"event: {m.data}")
        self._rebuild()

    def _camera(self):
        x, y, th = self.pose
        best = {}
        for name, b in self.lay.boxes.items():
            if name == self.carry or name in self.gone:
                continue
            for side, tag, _ in b.faces():
                fx, fy, nx, ny = b.face(side)
                dx, dy = fx - x, fy - y
                d = math.hypot(dx, dy)
                bearing = math.atan2(math.sin(math.atan2(dy, dx) - th), math.cos(math.atan2(dy, dx) - th))
                if d > SEE_D or abs(bearing) > SEE_ANGLE or -(dx * nx + dy * ny) < 0.05:
                    continue
                if tag not in best or d < best[tag][0]:
                    best[tag] = (d, dx, dy, nx, ny)
        for tag, (_, dx, dy, nx, ny) in best.items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = "base_footprint", f"tagCustom48h12:{tag}"
            t.transform.translation.x = dx * math.cos(th) + dy * math.sin(th)
            t.transform.translation.y = -dx * math.sin(th) + dy * math.cos(th)
            # tag z axis = outward face normal (stack_test.Runner.tag reads the third column)
            bx, by = nx * math.cos(th) + ny * math.sin(th), -nx * math.sin(th) + ny * math.cos(th)
            h = math.sqrt(0.5)
            t.transform.rotation.x, t.transform.rotation.y = -by * h, bx * h
            t.transform.rotation.z, t.transform.rotation.w = 0.0, h
            self.tfb.sendTransform(t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--start", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"), required=True)
    a = ap.parse_args()
    rclpy.init()
    n = MapSim(a.layout, (a.start[0], a.start[1], math.radians(a.start[2])))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    print(n.summary(), flush=True)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

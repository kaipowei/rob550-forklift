#!/usr/bin/env python3
"""
event3_plan_v4.py - event3_plan_v3 plus "force": drive in at any cost (Kaipo 12/15).

    risk: [R3, G1]        # v3: may scrape a wall by up to 3 cm
    force: [G5]           # v4: if even that finds no way in, try again with a deeper wall allowance and a smaller
                          # clearance to everything else (never into another box)

The field walls are light corrugated plastic and slide away (sim 12/15), so pushing into one is allowed for a
forced box. Levels (wall depth m, entry clearance m): (0.08, 0.17), (0.15, 0.12), (0.25, 0.08); the first that
finds a way in is used. A pair number (5) means both G5 and R5. UNTESTED on the robot.
"""
import os
import sys
import tempfile

import yaml

import event3_plan_v1 as v1
import event3_plan_v3 as v3
from event3_plan_v3 import *                       # noqa: F401,F403  (Entry, Paths, plan_order, VIA, ... same objects)

LEVELS = ((0.08, 0.17), (0.15, 0.12), (0.25, 0.08))


class Layout(v3.Layout):
    def __init__(self, path):
        super().__init__(path)
        self.force = set()
        for r in yaml.safe_load(open(path)).get("force") or []:
            self.force |= {str(r)} if str(r)[0] in "GR" else {f"G{r}", f"R{r}"}
        self.forced = {}                                  # name -> level that worked (for the report)
        m = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(path)), yaml.safe_load(open(path))["map"])))
        d0 = os.path.dirname(os.path.abspath(path))
        m["image"] = os.path.join(d0, m["image"])
        m["free_thresh"] = 0.1                            # unknown cells (205) are NOT free for a forced entry
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            yaml.safe_dump(m, f)
        self.strict_free = v1.load_map(f.name)[1]
        os.unlink(f.name)

    def entries(self, name, gone=()):
        good, bad = super().entries(name, gone)
        if good or name not in self.force:
            return good, bad
        scrape, clear, had, free0 = v3.WALL_SCRAPE, v3.ENTRY_CLEAR, set(self.risk), self.slam_free
        try:
            self.slam_free = self.strict_free
            self.risk |= {name}
            for wall, room in LEVELS:
                v3.WALL_SCRAPE, v3.ENTRY_CLEAR = wall, room
                good, _ = super().entries(name, gone)
                if good:
                    self.forced[name] = (wall, room)
                    print(f"[plan v4] {name}: forced, wall allowance {wall * 100:.0f} cm, clearance {room * 100:.0f} cm", flush=True)
                    return good, []
        finally:
            v3.WALL_SCRAPE, v3.ENTRY_CLEAR = scrape, clear
            self.risk, self.slam_free = had, free0
        return [], bad + [f"{name}: force found no way in either"]


def main():
    v1.Layout = Layout
    return v1.main()


if __name__ == "__main__":
    sys.exit(main())

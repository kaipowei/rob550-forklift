#!/usr/bin/env python3
"""
event3_run_v20.py - event3_run_v19 with a looser "wrong box" check (Kaipo 12/15: green and red boxes are in
different areas with a wall between, so a tag seen at a box entry is that box, however far it is off the layout).

  --max-diff   default 0.20 m -> 0.50 m. (Was: two boxes carry the same tag numbers, so the place told them apart;
               the stop "tag 1 is 21 cm from where R1 should be" happened on the robot 12/15 19:5x after a box was
               kicked 21 cm.) Used in check_face and in turned_box (v14).
  UPDATE_MAX   0.15 m -> 0.40 m (v14): the box is moved in the A* map to its measured place up to this far off the
               layout; farther: only a warning, the map is not changed.
If the box is so far off that its tag is out of the picture, v15 still turns 15 deg left and right to look.
Everything else is v19. UNTESTED on the robot.

    python3 event3_run_v20.py LAYOUT           # same arguments as v19
"""
import sys

import event3_run_v14 as v14
import event3_run_v19 as v19
import event3_run_v10 as v10
import event3_run_v6 as v6

MAX_DIFF = 0.50                                 # m (v5 default 0.20)
v14.UPDATE_MAX = 0.40                           # m (v14: 0.15); read by v14.Run.check_face when it runs


class Run(v19.Run):
    pass


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--max-diff" or a.startswith("--max-diff=") for a in sys.argv[1:]):
        sys.argv += ["--max-diff", str(MAX_DIFF)]
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())

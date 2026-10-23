"""Print geometry and loose (0.5 m) successors/predecessors of given lanelets.

usage: python3 lane_info.py <map.osm> <id> [id ...]
"""
import math
import os
import sys
import types

osm, ids = sys.argv[1], sys.argv[2:]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lane_pose.py")).read().split('if cmd == "list":')[0]  # map parser only, no API calls
sys.argv = [None, osm, "noop"]
ns = {"__name__": "lane_pose"}
exec(compile(src, "lane_pose.py", "exec"), ns)
lp = types.SimpleNamespace(**ns)

cent = {l: lp.centre(l)[0] for l in lp.lanelets}


def hd(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


for l in ids:
    c = cent[l]
    ln = sum(math.dist(a[:2], b[:2]) for a, b in zip(c, c[1:]))
    nxt = [o for o in cent if o != l and math.dist(cent[o][0][:2], c[-1][:2]) < 0.5]
    prv = [o for o in cent if o != l and math.dist(cent[o][-1][:2], c[0][:2]) < 0.5]
    print("%s turn=%s len=%.0f start=(%.1f,%.1f) hd %.0f  end=(%.1f,%.1f) hd %.0f" % (
        l, lp.lanelets[l][2], ln, c[0][0], c[0][1], hd(c[0], c[1]), c[-1][0], c[-1][1], hd(c[-2], c[-1])))
    print("   prev:", [(p, lp.lanelets[p][2]) for p in prv], " next:", [(n, lp.lanelets[n][2]) for n in nxt])

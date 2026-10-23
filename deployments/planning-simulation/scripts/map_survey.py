"""Summarize a lanelet2 map: extent, road lanelets, connectivity by centreline ends.

usage: python3 map_survey.py <map.osm>
"""
import math
import os
import sys
import types
import xml.etree.ElementTree as ET

osm = sys.argv[1]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lane_pose.py")).read().split('if cmd == "list":')[0]  # map parser only, no API calls
sys.argv = [None, osm, "noop"]
ns = {"__name__": "lane_pose"}
exec(compile(src, "lane_pose.py", "exec"), ns)
lp = types.SimpleNamespace(**ns)

root = ET.parse(osm).getroot()
total = sum(1 for r in root.findall("relation") if {t.get("k"): t.get("v") for t in r.findall("tag")}.get("type") == "lanelet")
cent = {l: lp.centre(l)[0] for l in lp.lanelets}
xs = [p[0] for c in cent.values() for p in c]
ys = [p[1] for c in cent.values() for p in c]
print("lanelet relations: %d, road lanelets parsed: %d" % (total, len(cent)))
print("extent x %.0f..%.0f (%.0f m)  y %.0f..%.0f (%.0f m)" % (min(xs), max(xs), max(xs) - min(xs), min(ys), max(ys), max(ys) - min(ys)))
succ = {l: [o for o in cent if o != l and math.dist(cent[o][0][:2], cent[l][-1][:2]) < 1.0] for l in cent}
print("lanelets with no successor (<1 m):", sum(1 for v in succ.values() if not v))
length = {l: sum(math.dist(a[:2], b[:2]) for a, b in zip(c, c[1:])) for l, c in cent.items()}
print("total road length %.0f m" % sum(length.values()))
for l in sorted(length, key=length.get, reverse=True)[:25]:
    c = cent[l]
    print("%6s len=%4.0f mid=(%.0f,%.0f) hd=%4.0f turn=%s next=%s" % (
        l, length[l], c[len(c) // 2][0], c[len(c) // 2][1], math.degrees(math.atan2(c[-1][1] - c[0][1], c[-1][0] - c[0][0])),
        lp.lanelets[l][2], succ[l]))

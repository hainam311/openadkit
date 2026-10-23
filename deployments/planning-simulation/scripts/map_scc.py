"""Strongly connected components of the lanelet graph (where a closed loop is possible).

usage: python3 map_scc.py <map.osm> [lanelet ...]
"""
import math
import os
import sys
import types

osm, ask = sys.argv[1], sys.argv[2:]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lane_pose.py")).read().split('if cmd == "list":')[0]  # map parser only, no API calls
sys.argv = [None, osm, "noop"]
ns = {"__name__": "lane_pose"}
exec(compile(src, "lane_pose.py", "exec"), ns)
lp = types.SimpleNamespace(**ns)
cent = {l: lp.centre(l)[0] for l in lp.lanelets}
length = {l: sum(math.dist(a[:2], b[:2]) for a, b in zip(c, c[1:])) for l, c in cent.items()}
succ = {l: [o for o in cent if o != l and math.dist(cent[o][0][:2], cent[l][-1][:2]) < 1.0] for l in cent}
pred = {l: [o for o in cent if l in succ[o]] for l in cent}


def reach(s, g):
    seen, st = {s}, [s]
    while st:
        u = st.pop()
        for v in g[u]:
            if v not in seen:
                seen.add(v)
                st.append(v)
    return seen


comps, done = [], set()
for l in sorted(cent, key=length.get, reverse=True):
    if l in done:
        continue
    c = reach(l, succ) & reach(l, pred)
    done |= c
    comps.append(c)
comps.sort(key=lambda c: -sum(length[x] for x in c))
for c in comps[:4]:
    print("component: %d lanelets, %.0f m; longest: %s" % (len(c), sum(length[x] for x in c), sorted(c, key=length.get, reverse=True)[:8]))
for l in ask:
    print(l, "pred", pred[l], "succ", succ[l], "in biggest:", l in comps[0])

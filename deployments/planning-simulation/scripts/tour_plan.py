"""Plan a closed tour over a lanelet2 map: greedy visit of long anchor lanelets, back to start.

Prints the lanelet sequence, its length and the waypoint list for loop_drive.py.
usage: python3 tour_plan.py <map.osm> <start_id> [min_anchor_len_m]
"""
import heapq
import math
import os
import sys
import types

osm, start, min_len = sys.argv[1], sys.argv[2], float((sys.argv[3:] or [35])[0])
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lane_pose.py")).read().split('if cmd == "list":')[0]  # map parser only, no API calls
sys.argv = [None, osm, "noop"]
ns = {"__name__": "lane_pose"}
exec(compile(src, "lane_pose.py", "exec"), ns)
lp = types.SimpleNamespace(**ns)

cent = {l: lp.centre(l)[0] for l in lp.lanelets}
length = {l: sum(math.dist(a[:2], b[:2]) for a, b in zip(c, c[1:])) for l, c in cent.items()}
succ = {l: [o for o in cent if o != l and math.dist(cent[o][0][:2], cent[l][-1][:2]) < 1.0] for l in cent}


def bend(l):
    c = cent[l]
    a = math.atan2(c[1][1] - c[0][1], c[1][0] - c[0][0])
    b = math.atan2(c[-1][1] - c[-2][1], c[-1][0] - c[-2][0])
    return abs(math.degrees(math.remainder(b - a, 2 * math.pi)))


def radius(l):
    b = math.radians(bend(l))
    return length[l] / b if b > 0.2 else 1e9


# drop untagged connectors tighter than MIN_RADIUS (lanelet 10125, r~7 m, gave "outside drivable area");
# tagged intersection turns (turn_direction left/right) of similar radius drive fine
MIN_RADIUS = 9.0
sharp = {l for l in cent if radius(l) < MIN_RADIUS and lp.lanelets[l][2] is None}
print("excluded sharp connectors:", " ".join("%s(r=%.1f)" % (l, radius(l)) for l in sorted(sharp)))
succ = {l: [o for o in v if o not in sharp] for l, v in succ.items()}


def cost(l):
    return length[l]


def path(a, b):
    """Cheapest lanelet path from end of a to b (inclusive of b)."""
    dist, prev, pq = {a: 0.0}, {}, [(0.0, a)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == b and u != a:
            break
        if d > dist.get(u, 1e18):
            continue
        for v in succ[u]:
            nd = d + cost(v)
            if nd < dist.get(v, 1e18):
                dist[v], prev[v] = nd, u
                heapq.heappush(pq, (nd, v))
    if b not in prev:
        return None
    out, u = [b], b
    while prev.get(u) is not None and u != a:
        u = prev[u]
        out.append(u)
    return out[::-1][1:]


anchors = [l for l in cent if length[l] >= min_len and l != start]
tour, cur, covered = [start], start, {start}
while True:
    best = None
    for a in anchors:
        if a in covered:
            continue
        p = path(cur, a)
        back = p and path(a, start)
        if not p or not back:
            continue
        new = sum(length[x] for x in p if x not in covered)
        score = new / (sum(length[x] for x in p) + 1.0)
        if best is None or score > best[0]:
            best = (score, a, p)
    if best is None or best[0] < 0.35:
        break
    _, a, p = best
    tour += p
    covered |= set(p)
    cur = a
back = path(cur, start)
tour += back[:-1]  # stop before re-entering start
waypoints = [l for l in tour[1:] if l in anchors]
total = sum(length[l] for l in tour)
print("tour lanelets (%d, %.0f m, %d distinct, %.0f m distinct of %.0f m):" % (
    len(tour), total, len(set(tour)), sum(length[l] for l in set(tour)), sum(length.values())))
print(" ".join(tour))
print("goal lanelet (end of lap):", tour[-1])
print("WAYPOINTS", " ".join(waypoints))

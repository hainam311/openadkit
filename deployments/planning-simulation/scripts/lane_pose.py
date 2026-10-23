"""Pick lane-centre poses from a lanelet2 .osm and send them to Autoware's AD API.

usage:
  python3 lane_pose.py <map.osm> list [N]              # longest N road lanelets
  python3 lane_pose.py <map.osm> init <id> [frac]      # initial pose at frac (0..1) along lanelet
  python3 lane_pose.py <map.osm> goal <id> [frac]      # route goal at frac along lanelet
"""
import math
import subprocess
import sys
import xml.etree.ElementTree as ET

osm, cmd = sys.argv[1], sys.argv[2]
root = ET.parse(osm).getroot()


def tags(el):
    return {t.get("k"): t.get("v") for t in el.findall("tag")}


def utm(lat, lon, zone):
    """WGS84 lat/lon -> UTM easting/northing (northern hemisphere)."""
    a, f, k0 = 6378137.0, 1 / 298.257223563, 0.9996
    e2 = f * (2 - f)
    ep2 = e2 / (1 - e2)
    phi, lam = math.radians(lat), math.radians(lon)
    lam0 = math.radians((zone - 1) * 6 - 180 + 3)
    n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    t = math.tan(phi) ** 2
    c = ep2 * math.cos(phi) ** 2
    A = math.cos(phi) * (lam - lam0)
    m = a * ((1 - e2 / 4 - 3 * e2 ** 2 / 64 - 5 * e2 ** 3 / 256) * phi
             - (3 * e2 / 8 + 3 * e2 ** 2 / 32 + 45 * e2 ** 3 / 1024) * math.sin(2 * phi)
             + (15 * e2 ** 2 / 256 + 45 * e2 ** 3 / 1024) * math.sin(4 * phi)
             - (35 * e2 ** 3 / 3072) * math.sin(6 * phi))
    x = k0 * n * (A + (1 - t + c) * A ** 3 / 6 + (5 - 18 * t + t * t + 72 * c - 58 * ep2) * A ** 5 / 120) + 500000.0
    y = k0 * (m + n * math.tan(phi) * (A * A / 2 + (5 - t + 9 * c + 4 * c * c) * A ** 4 / 24
                                      + (61 - 58 * t + t * t + 600 * c - 330 * ep2) * A ** 6 / 720))
    return x, y


nodes = {}
for n in root.findall("node"):
    t = tags(n)
    z = float(t.get("ele", 0.0))
    if "local_x" in t:
        nodes[n.get("id")] = (float(t["local_x"]), float(t["local_y"]), z)
    elif "mgrs_code" in t:
        # MGRS projector: map frame = UTM metres modulo the 100 km grid square.
        e, nn = utm(float(n.get("lat")), float(n.get("lon")), int(t["mgrs_code"][:2]))
        nodes[n.get("id")] = (e % 100000.0, nn % 100000.0, z)
ways = {w.get("id"): [nodes[nd.get("ref")] for nd in w.findall("nd") if nd.get("ref") in nodes]
        for w in root.findall("way")}
lanelets = {}
for r in root.findall("relation"):
    t = tags(r)
    if t.get("type") == "lanelet" and t.get("subtype", "road") == "road":
        mem = {m.get("role"): m.get("ref") for m in r.findall("member")}
        if len(ways.get(mem.get("left"), [])) >= 2 and len(ways.get(mem.get("right"), [])) >= 2:
            left, right = ways[mem["left"]], ways[mem["right"]]
            # lanelet2 allows an inverted bound; the left bound sets the driving direction
            if (math.dist(left[0][:2], right[-1][:2]) + math.dist(left[-1][:2], right[0][:2])
                    < math.dist(left[0][:2], right[0][:2]) + math.dist(left[-1][:2], right[-1][:2])):
                right = right[::-1]
            lanelets[r.get("id")] = (left, right, t.get("turn_direction"))


def resample(pts, k):
    seg = [math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:])]
    total = sum(seg)
    out = []
    for i in range(k):
        d, j = total * i / (k - 1), 0
        while j < len(seg) - 1 and d > seg[j]:
            d -= seg[j]
            j += 1
        u = d / seg[j] if seg[j] else 0
        a, b = pts[j], pts[j + 1]
        out.append(tuple(a[c] + u * (b[c] - a[c]) for c in range(3)))
    return out


def centre(lid, k=41):
    left, right, _ = lanelets[lid]
    L, R = resample(left, k), resample(right, k)
    c = [tuple((a[i] + b[i]) / 2 for i in range(3)) for a, b in zip(L, R)]
    w = [math.dist(a[:2], b[:2]) for a, b in zip(L, R)]
    return c, w


def straightness(c):
    yaws = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(c, c[1:])]
    return max(abs(math.remainder(y - yaws[0], 2 * math.pi)) for y in yaws)


def pose_at(lid, frac):
    c, w = centre(lid)
    i = min(int(frac * (len(c) - 1)), len(c) - 2)
    (x, y, z), (x2, y2, _) = c[i], c[i + 1]
    yaw = math.atan2(y2 - y, x2 - x)
    return x, y, z, yaw, w[i]


def call(srv, typ, req):
    r = subprocess.run(["ros2", "service", "call", srv, typ, req], capture_output=True, text=True, timeout=60)
    lines = [l for l in r.stdout.splitlines() if "Response" in l or "response" in l.lower()]
    print(lines[-1] if lines else (r.stdout[-300:] or r.stderr[-300:]))


if cmd == "list":
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 10
    rows = []
    for lid in lanelets:
        c, w = centre(lid)
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(c, c[1:]))
        rows.append((length, lid, min(w), math.degrees(straightness(c)), lanelets[lid][2]))
    for length, lid, wmin, bend, turn in sorted(rows, reverse=True)[:n]:
        print("lanelet %-8s len=%6.1f m  width_min=%.2f m  max_bend=%5.1f deg  turn=%s" % (lid, length, wmin, bend, turn))
    sys.exit(0)

lid = sys.argv[3]
frac = float(sys.argv[4]) if len(sys.argv) > 4 else 0.5
x, y, z, yaw, width = pose_at(lid, frac)
qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
print("lanelet %s @%.2f: x=%.2f y=%.2f z=%.2f yaw=%.1f deg width=%.2f m" % (lid, frac, x, y, z, math.degrees(yaw), width))
pose = "{position: {x: %f, y: %f, z: %f}, orientation: {x: 0.0, y: 0.0, z: %f, w: %f}}" % (x, y, z, qz, qw)
if cmd == "init":
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.25
    cov[35] = 0.068
    req = "{pose: [{header: {frame_id: map}, pose: {pose: %s, covariance: %s}}]}" % (pose, cov)
    call("/api/localization/initialize", "autoware_adapi_v1_msgs/srv/InitializeLocalization", req)
elif cmd == "goal":
    req = "{header: {frame_id: map}, option: {allow_goal_modification: true}, goal: %s, waypoints: []}" % pose
    call("/api/routing/set_route_points", "autoware_adapi_v1_msgs/srv/SetRoutePoints", req)

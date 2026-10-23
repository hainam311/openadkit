"""Drive the ego in laps: a manual maneuver phase, then route legs in AUTO.

Each lap: place at <start_id>@MANEUVER_FRAC and run maneuvers.py (park, forward,
reverse, left, right in AD API manual-local mode), then place at
<start_id>@<start_frac> and drive the legs without resetting between them.
Each leg is "wp,wp,...:goal" (lanelet ids; waypoints at mid-lane, goal at GOAL_FRAC).
When the ego stands still in AUTO for STUCK_S seconds the lap restarts.
usage: python3 loop_drive.py <map.osm> <start_id> <start_frac> <leg> [<leg> ...]
"""
import math
import os
import sys
import time
import types
from datetime import datetime, timedelta, timezone

osm, s_id, s_frac = sys.argv[1], sys.argv[2], float(sys.argv[3])
legs = [(leg.split(":")[0].split(",") if leg.split(":")[0] else [], leg.split(":")[1]) for leg in sys.argv[4:]]
GOAL_FRAC = {"137": 0.6}
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lane_pose.py")).read().split('if cmd == "list":')[0]  # map parser only, no API calls
argv, sys.argv = sys.argv, [None, osm, "noop"]
ns = {"__name__": "lane_pose"}
exec(compile(src, "lane_pose.py", "exec"), ns)
sys.argv = argv  # rclpy.init() parses sys.argv
lp = types.SimpleNamespace(**ns)

import rclpy
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, InitializeLocalization, SetRoutePoints
from autoware_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from maneuvers import Maneuvers

STUCK_S = 45.0
MANEUVER_FRAC = 0.2  # room on the start lanelet for forward/reverse/left/right


def now():
    t = datetime.now(timezone.utc)
    return t.strftime("%H:%M:%SZ / ") + t.astimezone(timezone(timedelta(hours=7))).strftime("%H:%M:%S+07")


def log(msg):
    print(f"{now()}  {msg}", flush=True)


def pose(lid, frac):
    x, y, z, yaw, _ = lp.pose_at(lid, frac)
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


rclpy.init()
node = rclpy.create_node("oak_loop_drive")
state = {"route": None, "mode": None, "v": 0.0}
latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(RouteState, "/api/routing/state", lambda m: state.update(route=m.state), latched)
node.create_subscription(OperationModeState, "/api/operation_mode/state", lambda m: state.update(mode=m.mode), latched)
node.create_subscription(VelocityReport, "/vehicle/status/velocity_status", lambda m: state.update(v=m.longitudinal_velocity), 10)
cli = {
    "stop": node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_stop"),
    "auto": node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_autonomous"),
    "clear": node.create_client(ClearRoute, "/api/routing/clear_route"),
    "init": node.create_client(InitializeLocalization, "/api/localization/initialize"),
    "route": node.create_client(SetRoutePoints, "/api/routing/set_route_points"),
}


def call(name, req):
    c = cli[name]
    c.wait_for_service(timeout_sec=10)
    f = c.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=30)
    r = f.result()
    return r is not None and r.status.success, (r.status.message if r else "timeout")


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


def place(frac):
    log(f"place ego at {s_id}@{frac}")
    call("stop", ChangeOperationMode.Request())
    call("clear", ClearRoute.Request())
    init = InitializeLocalization.Request()
    ps = PoseWithCovarianceStamped()
    ps.header.frame_id = "map"
    ps.pose.pose = pose(s_id, frac)
    ps.pose.covariance[0] = ps.pose.covariance[7] = 0.25
    ps.pose.covariance[35] = 0.068
    init.pose = [ps]
    ok, msg = call("init", init)
    log(f"  initial pose: {ok} {msg}")
    spin(3)


def start_leg(lap, i):
    wps, goal = legs[i]
    log(f"lap {lap} leg {i + 1}/{len(legs)}: via {' '.join(wps) or '-'} -> goal {goal}")
    call("stop", ChangeOperationMode.Request())
    call("clear", ClearRoute.Request())
    for _ in range(10):
        req = SetRoutePoints.Request()
        req.header.frame_id = "map"
        req.option.allow_goal_modification = True
        req.goal = pose(goal, GOAL_FRAC.get(goal, 0.5))
        req.waypoints = [pose(w, 0.5) for w in wps]
        ok, msg = call("route", req)
        if ok:
            break
        spin(2)
    log(f"  route: {ok} {msg}")
    for _ in range(20):
        spin(1)
        ok, msg = call("auto", ChangeOperationMode.Request())
        spin(1)
        if state["mode"] == OperationModeState.AUTONOMOUS:
            log("  engaged AUTO")
            return True
    log(f"  engage failed: {msg}")
    return False


maneuvers = Maneuvers(node, state, log)


def start_lap(lap):
    log(f"lap {lap}: manual phase")
    place(MANEUVER_FRAC)
    maneuvers.run(spin)
    place(s_frac)
    start_leg(lap, 0)


lap, leg = 1, 0
start_lap(lap)
still_since = None
while rclpy.ok():
    spin(0.5)
    if state["route"] == RouteState.ARRIVED and abs(state["v"]) < 0.05:
        log(f"lap {lap} leg {leg + 1}: ARRIVED")
        leg += 1
        if leg == len(legs):
            lap, leg = lap + 1, 0
            start_lap(lap)
        else:
            start_leg(lap, leg)
        still_since = None
        continue
    if abs(state["v"]) < 0.05:
        still_since = still_since or time.time()
        if time.time() - still_since > STUCK_S:
            log(f"lap {lap} leg {leg + 1}: stuck {STUCK_S:.0f}s (route={state['route']} mode={state['mode']}), restart lap")
            lap, leg = lap + 1, 0
            start_lap(lap)
            still_since = None
    else:
        still_since = None

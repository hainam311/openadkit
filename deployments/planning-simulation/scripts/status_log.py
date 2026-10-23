"""Log /vehicle/status/* changes with wall-clock time.

Prints a line when gear, turn indicator or hazard state changes, when the
speed crosses 0.1 / 2 / 4 m/s (up or down), plus routing/operation mode changes.
usage: python3 status_log.py [duration_s]
"""
import sys
import time
from datetime import datetime, timedelta, timezone

import rclpy
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_vehicle_msgs.msg import GearReport, HazardLightsReport, TurnIndicatorsReport, VelocityReport
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

GEAR = {v: k for k, v in vars(GearReport).items() if k.isupper() and isinstance(v, int)}
TURN = {v: k for k, v in vars(TurnIndicatorsReport).items() if k.isupper() and isinstance(v, int)}
HAZ = {v: k for k, v in vars(HazardLightsReport).items() if k.isupper() and isinstance(v, int)}
HAZ.setdefault(0, "0(unset)")  # simple_planning_simulator publishes 0, not DISABLE=1
ROUTE = {v: k for k, v in vars(RouteState).items() if k.isupper() and isinstance(v, int)}
MODE = {v: k for k, v in vars(OperationModeState).items() if k.isupper() and isinstance(v, int)}
BANDS = [0.1, 2.0, 4.0]


def now():
    t = datetime.now(timezone.utc)
    # UTC plus the +07 local time of the test site; the container clock is UTC.
    return t.strftime("%H:%M:%S.%f")[:-3] + "Z / " + t.astimezone(timezone(timedelta(hours=7))).strftime("%H:%M:%S") + "+07"


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
    rclpy.init()
    node = rclpy.create_node("oak_status_logger")
    last = {}
    peak = [0.0]

    def emit(key, value):
        if last.get(key) != value:
            last[key] = value
            print(f"{now()}  {key}={value}", flush=True)

    def on_vel(m):
        v = m.longitudinal_velocity
        peak[0] = max(peak[0], v)
        band = sum(v >= b for b in BANDS)
        if last.get("band") != band:
            last["band"] = band
            print(f"{now()}  speed={v:.2f} m/s ({v * 3.6:.1f} km/h)", flush=True)

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(VelocityReport, "/vehicle/status/velocity_status", on_vel, 10)
    node.create_subscription(GearReport, "/vehicle/status/gear_status", lambda m: emit("gear", GEAR.get(m.report, m.report)), 10)
    node.create_subscription(TurnIndicatorsReport, "/vehicle/status/turn_indicators_status",
                             lambda m: emit("turn", TURN.get(m.report, m.report)), 10)
    node.create_subscription(HazardLightsReport, "/vehicle/status/hazard_lights_status",
                             lambda m: emit("hazard", HAZ.get(m.report, m.report)), 10)
    node.create_subscription(RouteState, "/api/routing/state", lambda m: emit("route", ROUTE.get(m.state, m.state)), latched)
    node.create_subscription(OperationModeState, "/api/operation_mode/state",
                             lambda m: emit("mode", MODE.get(m.mode, m.mode)), latched)
    print(f"{now()}  logger started ({duration:.0f}s)", flush=True)
    end = time.time() + duration
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if last.get("route") == "ARRIVED" and last.get("band") == 0 and "arrived_at" not in last:
            last["arrived_at"] = time.time()
        if "arrived_at" in last and time.time() - last["arrived_at"] > 5:
            break
    print(f"{now()}  logger stopped, peak speed {peak[0]:.2f} m/s ({peak[0] * 3.6:.1f} km/h)", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()

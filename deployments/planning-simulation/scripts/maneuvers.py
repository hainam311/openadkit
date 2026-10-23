"""Manual (AD API local) maneuver phase: park, forward, reverse, left, right.

Drives the ego through the AD API manual-local interface (pedals, steering, gear,
indicators, hazard) with a simple speed controller, so the vehicle status shows
PARK / DRIVE / REVERSE and LEFT / RIGHT indicators while it actually moves.
usage (standalone test): python3 maneuvers.py
"""
import time

from autoware_adapi_v1_msgs.msg import (Gear, GearCommand, HazardLights, HazardLightsCommand, ManualControlMode,
                                        ManualOperatorHeartbeat, OperationModeState, PedalsCommand, SteeringCommand,
                                        TurnIndicators, TurnIndicatorsCommand)
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, SelectManualControlMode

P, D, R = Gear.PARK, Gear.DRIVE, Gear.REVERSE
OFF, LEFT, RIGHT = TurnIndicators.DISABLE, TurnIndicators.LEFT, TurnIndicators.RIGHT

# (label, seconds, gear, target speed m/s (signed, None = hold brake), steer rad, indicator, hazard)
STEPS = [
    ("park (hazard on)", 5.0, P, None, 0.0, OFF, True),
    ("forward", 6.0, D, 3.0, 0.0, OFF, False),
    ("stop", 4.0, D, 0.0, 0.0, OFF, False),
    ("park", 4.0, P, None, 0.0, OFF, False),
    ("reverse", 5.0, R, -1.5, 0.0, OFF, False),
    ("stop", 4.0, R, 0.0, 0.0, OFF, False),
    ("turn left", 5.0, D, 2.5, 0.10, LEFT, False),
    ("turn right", 5.0, D, 2.5, -0.10, RIGHT, False),
    ("stop", 4.0, D, 0.0, 0.0, OFF, False),
    ("park", 3.0, P, None, 0.0, OFF, False),
]
LOCAL = "/api/manual/local"


class Maneuvers:
    def __init__(self, node, state, log):
        self.node, self.state, self.log = node, state, log
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        pub = node.create_publisher
        # gear / indicators / hazard are latched (transient_local) in the AD API
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pedals = pub(PedalsCommand, LOCAL + "/command/pedals", 1)
        self.steer = pub(SteeringCommand, LOCAL + "/command/steering", 1)
        self.gear = pub(GearCommand, LOCAL + "/command/gear", latched)
        self.turn = pub(TurnIndicatorsCommand, LOCAL + "/command/turn_indicators", latched)
        self.hazard = pub(HazardLightsCommand, LOCAL + "/command/hazard_lights", latched)
        self.beat = pub(ManualOperatorHeartbeat, LOCAL + "/operator/heartbeat", 1)
        self.select = node.create_client(SelectManualControlMode, LOCAL + "/control_mode/select")
        self.to_local = node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_local")
        self.to_stop = node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_stop")

    def _call(self, cli, req):
        import rclpy
        cli.wait_for_service(timeout_sec=10)
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, f, timeout_sec=10)
        return f.result()

    def _send(self, gear, throttle, brake, steer, turn, hazard):
        now = self.node.get_clock().now().to_msg()
        self.beat.publish(ManualOperatorHeartbeat(stamp=now, ready=True))
        self.gear.publish(GearCommand(stamp=now, command=Gear(status=gear)))
        self.pedals.publish(PedalsCommand(stamp=now, throttle=throttle, brake=brake))
        self.steer.publish(SteeringCommand(stamp=now, steering_tire_angle=steer, steering_tire_velocity=0.5))
        self.turn.publish(TurnIndicatorsCommand(stamp=now, command=TurnIndicators(status=turn)))
        self.hazard.publish(HazardLightsCommand(stamp=now, command=HazardLights(
            status=HazardLights.ENABLE if hazard else HazardLights.DISABLE)))

    def _hold(self, sec, spin, *cmd):
        end = time.time() + sec
        while time.time() < end:
            self._send(*cmd)
            spin(0.1)

    def run(self, spin):
        """Run all steps; returns True if LOCAL mode was entered."""
        sel = SelectManualControlMode.Request()
        sel.mode = ManualControlMode(mode=ManualControlMode.PEDALS)
        self._call(self.select, sel)
        self._hold(1.0, spin, P, 0.0, 1.0, 0.0, OFF, False)  # commands flowing before the switch
        for _ in range(10):
            self._call(self.to_local, ChangeOperationMode.Request())
            self._hold(0.5, spin, P, 0.0, 1.0, 0.0, OFF, False)
            if self.state["mode"] == OperationModeState.LOCAL:
                break
        if self.state["mode"] != OperationModeState.LOCAL:
            self.log("  manual: could not enter LOCAL mode, skipping maneuvers")
            return False
        self.log("  manual: LOCAL mode")
        for label, sec, gear, target, steer, turn, hazard in STEPS:
            self.log(f"  manual: {label}")
            end = time.time() + sec
            while time.time() < end:
                v = self.state["v"]
                if target is None:
                    throttle, brake = 0.0, 1.0
                else:
                    # speed controller on |v|; gear sets the direction
                    err = abs(target) - abs(v)
                    throttle = min(max(0.15 * err, 0.0), 0.4) if abs(target) > 0 else 0.0
                    brake = min(max(-0.3 * err, 0.0), 0.8) if abs(target) > 0 else 0.6
                self._send(gear, throttle, brake, steer, turn, hazard)
                spin(0.1)
        self._call(self.to_stop, ChangeOperationMode.Request())
        sel.mode = ManualControlMode(mode=ManualControlMode.DISABLED)
        self._call(self.select, sel)
        self.log("  manual: done")
        return True


if __name__ == "__main__":
    import rclpy
    from autoware_vehicle_msgs.msg import GearReport, VelocityReport
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node("oak_maneuvers_test")
    state = {"mode": None, "v": 0.0, "gear": None}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OperationModeState, "/api/operation_mode/state", lambda m: state.update(mode=m.mode), latched)
    node.create_subscription(VelocityReport, "/vehicle/status/velocity_status", lambda m: state.update(v=m.longitudinal_velocity), 10)
    node.create_subscription(GearReport, "/vehicle/status/gear_status", lambda m: state.update(gear=m.report), 10)

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    last = [0.0]

    def log(msg):
        print(f"{time.strftime('%H:%M:%S')}  {msg}  (mode={state['mode']} gear={state['gear']} v={state['v']:.2f})", flush=True)

    m = Maneuvers(node, state, log)
    orig = m._send

    def traced(*a):
        orig(*a)
        if time.time() - last[0] > 1.0:
            last[0] = time.time()
            print(f"    gear={state['gear']} v={state['v']:+.2f} cmd={a}", flush=True)

    m._send = traced
    m.run(spin)

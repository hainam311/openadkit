"""Approve every virtual traffic light the planner requests, at 10 Hz.

Stands in for the V2I infrastructure in simulation: reads the planner's
InfrastructureCommandArray and answers each id with approval + finalized.
usage: python3 vtl_approve.py
"""
import rclpy
from tier4_v2x_msgs.msg import InfrastructureCommandArray, VirtualTrafficLightState, VirtualTrafficLightStateArray

rclpy.init()
node = rclpy.create_node("oak_vtl_approve")
pub = node.create_publisher(VirtualTrafficLightStateArray, "/awapi/tmp/virtual_traffic_light_states", 1)
requested = {}


def on_cmd(msg):
    for c in msg.commands:
        if c.id not in requested:
            print(f"approving {c.type} id={c.id}", flush=True)
        requested[c.id] = c.type


def tick():
    now = node.get_clock().now().to_msg()
    out = VirtualTrafficLightStateArray(stamp=now)
    for i, t in requested.items():
        out.states.append(VirtualTrafficLightState(stamp=now, type=t, id=i, approval=True, is_finalized=True))
    pub.publish(out)


node.create_subscription(InfrastructureCommandArray, "/planning/scenario_planning/status/infrastructure_commands", on_cmd, 10)
node.create_timer(0.1, tick)
rclpy.spin(node)

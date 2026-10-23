"""Publish every traffic light group in a lanelet2 map as solid green, at 10 Hz.

usage: python3 all_green.py <map.osm>
"""
import sys
import xml.etree.ElementTree as ET

import rclpy
from autoware_perception_msgs.msg import TrafficLightElement, TrafficLightGroup, TrafficLightGroupArray

root = ET.parse(sys.argv[1]).getroot()
ids = [int(r.get("id")) for r in root.findall("relation")
       if {t.get("k"): t.get("v") for t in r.findall("tag")}.get("subtype") == "traffic_light"]

rclpy.init()
node = rclpy.create_node("oak_all_green")
pub = node.create_publisher(TrafficLightGroupArray, "/perception/traffic_light_recognition/traffic_signals", 1)


def tick():
    msg = TrafficLightGroupArray()
    msg.stamp = node.get_clock().now().to_msg()
    for i in ids:
        e = TrafficLightElement(color=TrafficLightElement.GREEN, shape=TrafficLightElement.CIRCLE,
                                status=TrafficLightElement.SOLID_ON, confidence=1.0)
        msg.traffic_light_groups.append(TrafficLightGroup(traffic_light_group_id=i, elements=[e]))
    pub.publish(msg)


node.create_timer(0.1, tick)
print(f"publishing GREEN for {len(ids)} groups: {ids}", flush=True)
rclpy.spin(node)

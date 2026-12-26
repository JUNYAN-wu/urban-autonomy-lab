"""Publish a compact RViz scene and the odometry trail."""
from math import atan2, cos, sin, hypot
from pathlib import Path
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from visualization_msgs.msg import Marker, MarkerArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cube(name, index, position, size, color, yaw=0.0):
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns, marker.id = name, index
    marker.type, marker.action = Marker.CUBE, Marker.ADD
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
    marker.pose.orientation.z, marker.pose.orientation.w = sin(yaw/2), cos(yaw/2)
    marker.scale.x, marker.scale.y, marker.scale.z = size
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = *color, 1.0
    return marker


def scene_markers(world):
    markers = []
    colors = {"road_": (0.25,0.29,0.34), "b_": (0.53,0.62,0.70), "obs_": (0.94,0.30,0.14)}
    for model in ET.parse(world).findall(".//world/model"):
        name = model.get("name", "")
        prefix = next((p for p in colors if name.startswith(p)), None)
        if prefix is None:
            continue
        pose = list(map(float, model.findtext("pose").split()))
        size = list(map(float, model.findtext(".//visual/geometry/box/size").split()))
        markers.append(cube("city", len(markers), pose[:3], size, colors[prefix], pose[5]))
    return MarkerArray(markers=markers)


class Visualizer(Node):
    def __init__(self):
        super().__init__("city_visualizer")
        world = Path(get_package_share_directory("city_drive_lab")) / "worlds/city_block_3x3.world"
        self.scene = self.create_publisher(MarkerArray, "/city_scene", LATCHED)
        self.vehicle = self.create_publisher(Marker, "/vehicle_marker", 10)
        self.trail_pub = self.create_publisher(PathMsg, "/driven_path", LATCHED)
        self.scene.publish(scene_markers(world))
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.trail = []
        self.last = None
        self.timer = self.create_timer(0.5, self.publish_trail)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        marker = cube("vehicle", 0, (p.x+0.265*cos(yaw), p.y+0.265*sin(yaw), 0.27),
                      (1.46,0.67,0.32), (0.12,0.40,0.95), yaw)
        marker.header.frame_id = msg.header.frame_id
        self.vehicle.publish(marker)
        xy = (p.x,p.y)
        if self.last is not None:
            jump = hypot(xy[0]-self.last[0], xy[1]-self.last[1])
            if jump > 5:
                self.trail.clear()
            elif jump < 0.12:
                return
        self.last = xy
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.trail.append(pose)
        if len(self.trail) > 3000:
            self.trail.pop(0)

    def publish_trail(self):
        if not self.trail:
            return
        msg = PathMsg()
        msg.header = self.trail[-1].header
        msg.poses = self.trail
        self.trail_pub.publish(msg)


def main():
    rclpy.init()
    node = Visualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

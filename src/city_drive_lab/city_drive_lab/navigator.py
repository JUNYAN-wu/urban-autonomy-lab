"""Goal handling, path tracking and experiment recording."""
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from std_msgs.msg import String
from .routing import (RoadNetwork, obstacles_from_world, pedestrian_positions, stop_positions,
                      project, point_at, lengths, distance, pursuit, speed_profile)


class Navigator(Node):
    def __init__(self):
        super().__init__("city_navigator")
        self.declare_parameter("auto_goal", True)
        self.declare_parameter("goal_x", -30.0)
        self.declare_parameter("goal_y", 8.25)
        self.declare_parameter("speed", 5.0)
        self.declare_parameter("lookahead", 3.0)
        self.declare_parameter("timeout", 300.0)
        self.declare_parameter("output_dir", "~/city_drive_results")
        self.param = lambda k: self.get_parameter(k).value
        self.speed = float(self.param("speed"))
        self.lookahead = float(self.param("lookahead"))
        self.timeout = float(self.param("timeout"))
        if not 0 < self.speed <= 8 or self.lookahead <= 0 or self.timeout <= 0:
            raise ValueError("Invalid speed, lookahead or timeout")
        world = Path(get_package_share_directory("city_drive_lab")) / "worlds/city_block_3x3.world"
        self.network = RoadNetwork(obstacles_from_world(world))
        self.pedestrians = pedestrian_positions(world)
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.path_pub = self.create_publisher(PathMsg, "/global_path",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status = self.create_publisher(String, "/mission_status", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.timer = self.create_timer(0.05, self.tick)
        self.pose = None
        self.odom_time = None
        self.measured_speed = 0.0
        self.stops = []
        self.stop_since = None
        self.path = None
        self.index = 0
        self.start_time = None
        self.samples = []
        self.auto_pending = bool(self.param("auto_goal"))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_status(self, message):
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def stop(self):
        self.cmd.publish(Twist())

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (p.x, p.y, yaw)
        self.measured_speed = abs(msg.twist.twist.linear.x)
        self.odom_time = self.now_s()

    def on_goal(self, msg):
        if msg.header.frame_id not in ("", "map"):
            self.set_status("Goal rejected: frame must be map")
            return
        self.auto_pending = False
        self.plan(msg.pose.position.x, msg.pose.position.y)

    def plan(self, x, y):
        if self.pose is None:
            self.set_status("Goal rejected: waiting for odometry")
            return
        if self.path is not None:
            self.finish(False, "replaced")
        self.stop()
        empty = PathMsg()
        empty.header.frame_id = "map"
        empty.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(empty)
        if not all(math.isfinite(v) for v in (x, y)):
            self.set_status("Goal rejected: invalid coordinates")
            return
        try:
            path = self.network.route(self.pose, (x, y))
        except ValueError as exc:
            self.set_status("Planning failed: " + str(exc))
            return
        self.path, self.arc = path, lengths(path)
        self.limits = speed_profile(path, self.speed)
        self.stops = stop_positions(path)
        self.stop_since = None
        self.index = 0
        self.samples = []
        self.start_time = self.now_s()
        msg = PathMsg()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = px, py
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)
        self.set_status(f"Tracking route: {self.arc[-1]:.1f} m")

    def tick(self):
        if self.pose is None:
            return
        if self.auto_pending:
            self.auto_pending = False
            self.plan(float(self.param("goal_x")), float(self.param("goal_y")))
        if self.path is None:
            return
        now = self.now_s()
        if now-self.odom_time > 0.5:
            self.stop()
            return
        x, y, yaw = self.pose
        error, progress, index, _ = project(self.path, x, y,
            max(0,self.index-5), min(len(self.path)-2,self.index+35))
        self.index = max(self.index,index)
        elapsed = now-self.start_time
        self.samples.append((elapsed,x,y,yaw,error,progress))
        if distance((x,y),self.path[-1]) < 0.5 and progress > self.arc[-1]-0.6:
            self.finish(True, "reached")
            return
        if elapsed > self.timeout:
            self.finish(False, "timeout")
            return
        speed = min(self.limits[self.index], max(0.25, (self.arc[-1]-progress)*0.8))
        # All approaches are signed as stop-controlled. Wait at the bar before
        # entering the junction, with the front of the car behind the line.
        if self.stops:
            remaining = self.stops[0]-progress
            if remaining <= 0.22:
                self.stop()
                if self.measured_speed < 0.05:
                    if self.stop_since is None:
                        self.stop_since = now
                    elif now-self.stop_since >= 1.0:
                        self.stops.pop(0)
                        self.stop_since = None
                return
            speed = min(speed, math.sqrt(2*0.9*remaining))
        if any(distance((x, y), p) < 10.0 for p in self.pedestrians):
            speed = min(speed, 1.5)
        lookahead = min(self.lookahead, 1.6) if self.limits[self.index] < 2.8 else self.lookahead
        target = point_at(self.path, progress+lookahead)
        angular = pursuit(x,y,yaw,target,speed)
        # Reduce speed in turns while retaining the requested curvature.
        curvature = angular/speed
        speed = min(speed, math.sqrt(1.2/max(abs(curvature), 1e-6)))
        msg = Twist()
        msg.linear.x, msg.angular.z = speed, speed*curvature
        self.cmd.publish(msg)

    def finish(self, reached, reason):
        self.stop()
        route, self.path = self.path, None
        if not self.samples:
            return
        out = Path(self.param("output_dir")).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        stem = out / stamp
        with stem.with_suffix(".csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["time_s","x_m","y_m","yaw_rad","error_m","progress_m"])
            writer.writerows(self.samples)
        with stem.with_suffix(".route.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["x_m", "y_m"])
            writer.writerows(route)
        errors = [s[4] for s in self.samples]
        report = {"reached": reached, "reason": reason, "duration_s": self.samples[-1][0],
                  "rmse_m": math.sqrt(sum(e*e for e in errors)/len(errors)),
                  "max_error_m": max(errors), "samples": len(errors),
                  "route_length_m": lengths(route)[-1]}
        stem.with_suffix(".json").write_text(json.dumps(report, indent=2), encoding="utf8")
        self.set_status("Saved " + str(stem) + " " + json.dumps(report))


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

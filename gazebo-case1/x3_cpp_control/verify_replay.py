"""Replay sampled positions from the Python waypoint demo into the C++ node."""

import argparse
import csv
import math
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


CSV_PATH = (
    Path(__file__).resolve().parent.parent / "results" / "stages"
    / "x3_waypoint_2m_20261126.csv"
)


class Replay(Node):
    def __init__(self):
        super().__init__("x3_waypoint_replay")
        self.odom = self.create_publisher(Odometry, "/x3/odom", 10)
        self.subscribe = self.create_subscription(Twist, "/x3/cmd_vel", self.on_command, 10)
        self.command = None
        self.stamp_ns = 0

    def on_command(self, message):
        self.command = (message.linear.x, message.linear.y, message.linear.z)

    def check_pose(self, label, row, yaw, expected):
        message = Odometry()
        message.header.frame_id = "world"
        message.child_frame_id = "x3/base_link"
        position = message.pose.pose.position
        position.x, position.y, position.z = (float(row[key]) for key in ("x_m", "y_m", "z_m"))
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.command = None
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.stamp_ns += 100_000_000
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(
                self.stamp_ns, 1_000_000_000
            )
            self.odom.publish(message)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.command is not None and math.dist(self.command, expected) < 1e-6:
                print(f"PASS {label}: {tuple(round(value, 6) for value in self.command)}")
                return
            time.sleep(0.02)
        raise AssertionError(f"{label}: expected {expected}, received {self.command}")


def world_velocity(row):
    x, y, z = (float(row[key]) for key in ("x_m", "y_m", "z_m"))
    vx, vy = 0.8 * (2.0 - x), -0.8 * y
    scale = max(1.0, math.hypot(vx, vy) / 0.30)
    vz = max(-0.50, min(0.50, 0.8 * (1.50 - z)))
    return vx / scale, vy / scale, vz


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    args = parser.parse_args()
    with CSV_PATH.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    stable = [row for row in rows if row["phase"] == "takeoff"][-1]
    moving = next(row for row in rows if row["phase"] == "waypoint" and 0.7 < float(row["x_m"]) < 1.5)

    rclpy.init()
    node = Replay()
    with subprocess.Popen([str(args.executable.resolve())], stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True) as controller:
        try:
            node.check_pose("recorded takeoff altitude", rows[0], 0.0, (0.0, 0.0, 0.50))
            node.check_pose("recorded altitude hold to waypoint", stable, 0.0, world_velocity(stable))
            vx, vy, vz = world_velocity(moving)
            # The source CSV has positions only. Inject yaw to check the rotation.
            node.check_pose("recorded position with injected +90 degree yaw", moving, math.pi / 2,
                            (vy, -vx, vz))
            output, _ = controller.communicate(timeout=4.0)
            print(output, end="")
            if controller.returncode != 1 or "odometry stopped updating" not in output:
                raise AssertionError("the controller did not exit on stale odometry")
            print("PASS stale odometry")
        finally:
            node.destroy_node()
            rclpy.shutdown()
            if controller.poll() is None:
                controller.terminate()


if __name__ == "__main__":
    main()

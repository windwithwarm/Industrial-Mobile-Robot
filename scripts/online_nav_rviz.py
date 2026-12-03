
import math
import sys
import queue
import threading
import subprocess

from pathlib import Path

import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import DurabilityPolicy

from nav_msgs.msg import Path as NavPath
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parent.parent


class OnlineNavigationNode(Node):

    def __init__(self, scenario):

        super().__init__("online_navigation_node")

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_pub = self.create_publisher(
            OccupancyGrid,
            "/online_nav/map",
            qos
        )

        self.plan_pub = self.create_publisher(
            NavPath,
            "/online_nav/plan",
            qos
        )

        self.track_pub = self.create_publisher(
            NavPath,
            "/online_nav/trajectory",
            qos
        )

        self.vehicle_pub = self.create_publisher(
            MarkerArray,
            "/online_nav/vehicle",
            qos
        )

        self.status_pub = self.create_publisher(
            String,
            "/online_nav/status",
            qos
        )

        self.messages = queue.Queue()

        self.track = NavPath()

        self.track.header.frame_id = "map"

        self.counter = 0

        self.process = subprocess.Popen(
            [
                str(
                    ROOT / "build-hybrid/test_online_navigation"
                ),
                "--live",
                scenario
            ],
            cwd=ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1
        )

        self.reader = threading.Thread(
            target=self.read_process,
            daemon=True
        )

        self.reader.start()

        self.timer = self.create_timer(
            0.02,
            self.publish_messages
        )


    def read_process(self):

        # 子进程读取线程：
        # 不直接执行 ROS2 发布操作
        for line in self.process.stdout:

            self.messages.put(line.strip())

        code = self.process.wait()

        self.messages.put(
            f"PROCESS_EXIT {code}"
        )


    def pose(self, x, y, yaw):

        msg = PoseStamped()

        msg.header.frame_id = "map"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)

        msg.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.orientation.w = math.cos(yaw / 2)

        return msg


    def publish_grid(self, args):

        w = int(args[0])
        h = int(args[1])
        resolution = float(args[2])

        msg = OccupancyGrid()

        msg.header.frame_id = "map"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.info.width = w
        msg.info.height = h

        msg.info.resolution = resolution

        msg.info.origin.orientation.w = 1.0

        msg.data = [
            int(v) for v in args[3:]
        ]

        self.map_pub.publish(msg)


    def publish_plan(self, args):

        msg = NavPath()

        msg.header.frame_id = "map"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        values = list(map(float, args))

        for i in range(0, len(values), 3):

            msg.poses.append(

                self.pose(
                    values[i],
                    values[i + 1],
                    values[i + 2]
                )
            )

        self.plan_pub.publish(msg)


    def publish_vehicle(self, args):

        t, x, y, yaw, velocity, steer = map(
            float,
            args[:6]
        )

        mode = args[6]

        msg = self.pose(x, y, yaw)


        # 车辆矩形轮廓
        car = Marker()

        car.header = msg.header

        car.ns = "vehicle"
        car.id = 0

        car.type = Marker.CUBE
        car.action = Marker.ADD

        car.pose = msg.pose

        # 后轴中心转换为车身中心
        car.pose.position.x += (
            0.285 * math.cos(yaw)
        )

        car.pose.position.y += (
            0.285 * math.sin(yaw)
        )

        car.pose.position.z = 0.15

        car.scale.x = 0.93
        car.scale.y = 0.44
        car.scale.z = 0.25

        car.color.a = 0.9

        if mode in ("STOPPING", "WAITING"):

            car.color.r = 1.0
            car.color.g = 0.5

        else:

            car.color.g = 0.8
            car.color.b = 0.3


        # 车辆运行状态文字
        label = Marker()

        label.header = msg.header

        label.ns = "status"
        label.id = 1

        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = 0.8

        label.pose.orientation.w = 1.0

        label.scale.z = 0.22

        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0

        label.text = (

            f"{mode}\n"

            f"v={velocity:.2f} m/s"

        )

        markers = MarkerArray()

        markers.markers = [car, label]

        self.vehicle_pub.publish(markers)


        # 每5个控制周期更新一次历史轨迹
        self.counter += 1

        if self.counter % 5 == 0:

            self.track.header.stamp = (
                self.get_clock().now().to_msg()
            )

            self.track.poses.append(
                self.pose(x, y, yaw)
            )

            self.track_pub.publish(
                self.track
            )


    def publish_messages(self):

        # ROS2 Timer 在主线程中处理消息队列
        for _ in range(200):

            try:

                line = self.messages.get_nowait()

            except queue.Empty:

                break

            parts = line.split()

            if not parts:

                continue

            kind = parts[0]

            args = parts[1:]

            if kind == "GRID":

                self.publish_grid(args)

            elif kind == "PATH":

                self.publish_plan(args)

            elif kind == "STATE":

                self.publish_vehicle(args)

            elif kind == "EVENT":

                self.get_logger().info(line)

                status = String()

                status.data = " ".join(args)

                self.status_pub.publish(status)

            else:

                self.get_logger().info(line)


    def stop(self):

        if self.process.poll() is None:

            self.process.terminate()

            try:

                self.process.wait(timeout=3)

            except subprocess.TimeoutExpired:

                self.process.kill()

                self.process.wait()


def main():

    scenario = (

        sys.argv[1]

        if len(sys.argv) > 1

        else "dynamic_detour"
    )

    rclpy.init(args=[])

    node = OnlineNavigationNode(scenario)

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.stop()

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()

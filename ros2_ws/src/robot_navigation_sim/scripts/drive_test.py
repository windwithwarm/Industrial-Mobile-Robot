
import math
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class DriveTest(Node):

    def __init__(self):

        super().__init__("ackermann_drive_test")

        self.pub = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.sub = self.create_subscription(
            Odometry,
            "/odom",
            self.on_odom,
            qos_profile_sensor_data
        )

        self.odom = None
        self.stamp = None


    def on_odom(self, msg):

        self.odom = msg

        t = msg.header.stamp

        self.stamp = t.sec + t.nanosec * 1e-9


    def command(self, velocity, omega):

        msg = Twist()

        msg.linear.x = float(velocity)

        msg.angular.z = float(omega)

        self.pub.publish(msg)


    def pose(self):

        p = self.odom.pose.pose

        q = p.orientation

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        return p.position.x, p.position.y, yaw


    def phase(self, name, duration, v, w):

        start = self.stamp
        before = self.pose()

        deadline = time.monotonic() + 45

        while self.stamp - start < duration:

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Simulation time is not advancing"
                )

            self.command(v, w)

            rclpy.spin_once(
                self,
                timeout_sec=0.05
            )

            time.sleep(0.02)

        after = self.pose()

        dx = after[0] - before[0]
        dy = after[1] - before[1]

        dyaw = math.remainder(
            after[2] - before[2],
            2 * math.pi
        )

        speed = self.odom.twist.twist.linear.x

        print(
            f"{name:15s} "
            f"dx={dx:+.3f} m, "
            f"dy={dy:+.3f} m, "
            f"dyaw={math.degrees(dyaw):+.2f} deg, "
            f"v={speed:+.3f} m/s",
            flush=True
        )


def main():

    rclpy.init(
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = DriveTest()

    try:

        deadline = time.monotonic() + 15

        while (
            node.odom is None
            or node.pub.get_subscription_count() == 0
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Missing odometry or drive subscriber"
                )

        print("Initial odom:", node.pose())

        # 测试直行
        node.phase("FORWARD", 3.0, 0.30, 0.0)

        node.phase("STOP_1", 1.5, 0.0, 0.0)

        # 测试左转
        node.phase("LEFT_ARC", 4.0, 0.25, 0.14)

        node.phase("STOP_2", 1.5, 0.0, 0.0)

        # 测试倒车
        node.phase("REVERSE", 2.0, -0.20, 0.0)

        node.phase("STOP_3", 1.5, 0.0, 0.0)

        print("DRIVE TEST SEQUENCE FINISHED")

    except KeyboardInterrupt:

        print("Interrupted")

    finally:

        # 正常结束或 Ctrl+C 时发送停车指令
        for _ in range(15):

            node.command(0.0, 0.0)

            time.sleep(0.05)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":

    main()

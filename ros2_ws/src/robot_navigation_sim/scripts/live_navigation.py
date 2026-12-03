
import math
import time
import csv
import bisect
from pathlib import Path
from copy import deepcopy

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    qos_profile_sensor_data
)

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan
from nav2_msgs.msg import Costmap
from nav2_msgs.action import ComputePathToPose
from action_msgs.msg import GoalStatus
from std_msgs.msg import Empty, String

from tf2_ros import Buffer, TransformListener


L = 0.60
MAX_STEER = math.radians(30)

LOOKAHEAD = 0.35

# 首轮物理仿真降低速度
FORWARD_SPEED = 0.25
REVERSE_SPEED = 0.15

ACCELERATION = 0.4
DECELERATION = 0.6

POSITION_TOL = 0.12
YAW_TOL = 0.30

MAX_ATTEMPTS = 8


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def yaw_of(q):
    return math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )


def distance(a, b):
    return math.hypot(
        a[0] - b[0], a[1] - b[1]
    )


def pose_state(pose):
    return (
        pose.position.x,
        pose.position.y,
        yaw_of(pose.orientation)
    )


def propagate(p, ds, curvature):

    x, y, yaw = p

    if abs(curvature) < 1e-9:
        return (
            x + ds * math.cos(yaw),
            y + ds * math.sin(yaw),
            yaw
        )

    end = yaw + ds * curvature

    return (
        x + (
            math.sin(end) - math.sin(yaw)
        ) / curvature,

        y + (
            math.cos(yaw) - math.cos(end)
        ) / curvature,

        wrap(end)
    )


class LiveNavigation(Node):

    def __init__(self):

        super().__init__("live_navigation")

        cached_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.cmd_pub = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.path_pub = self.create_publisher(
            NavPath, "/amr/reference_path", cached_qos
        )

        self.track_pub = self.create_publisher(
            NavPath, "/amr/trajectory", cached_qos
        )

        self.status_pub = self.create_publisher(
            String, "/amr/status", cached_qos
        )

        self.create_subscription(
            PoseStamped, "/goal_pose",
            self.on_goal, 10
        )

        self.create_subscription(
            Empty, "/amr/cancel",
            self.on_cancel, 10
        )

        self.create_subscription(
            Odometry, "/odom",
            self.on_odom,
            qos_profile_sensor_data
        )

        self.create_subscription(
            LaserScan, "/scan",
            self.on_scan,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Costmap,
            "/global_costmap/costmap_raw",
            self.on_costmap,
            cached_qos
        )

        self.tf = Buffer(node=self)

        self.listener = TransformListener(
            self.tf, self
        )

        self.client = ActionClient(
            self,
            ComputePathToPose,
            "/compute_path_to_pose"
        )

        self.goal = None

        self.odom = None
        self.scan = None
        self.grid = None

        self.odom_rx = 0.0
        self.scan_rx = 0.0
        self.grid_rx = 0.0

        self.grid_stamp = None

        self.points = []
        self.arc = []
        self.segments = []

        self.segment_index = 0
        self.progress = 0.0

        self.end_brake = False

        self.send_future = None
        self.result_future = None
        self.goal_handle = None
        self.cancel_sent = False

        self.plan_deadline = 0.0
        self.next_try = 0.0

        self.attempts = 0
        self.planning_ms = 0.0

        self.command_speed = 0.0
        self.command_steer = 0.0

        self.stopped_since = None

        self.last_sim_time = None
        self.last_record = -1e9

        self.mode = None

        self.track = NavPath()
        self.track.header.frame_id = "map"

        self.errors = []

        self.output = Path(
            "results/live_navigation"
        )

        self.output.mkdir(
            parents=True, exist_ok=True
        )

        stamp = time.strftime("%Y%m%d_%H%M%S")

        self.log = (
            self.output / f"tracking_{stamp}.csv"
        ).open("w", newline="")

        self.writer = csv.writer(self.log)

        self.writer.writerow([
            "sim_time", "x", "y", "yaw",
            "actual_speed", "command_speed",
            "command_steer", "tracking_error",
            "state", "attempts"
        ])

        # 使用稳态时钟触发，仿真暂停时也能发布零速
        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            0.05,
            self.tick,
            clock=self.steady_clock
        )

        self.set_mode("IDLE")


    # =====================================
    # 1. 状态机与传感器输入
    # =====================================

    def set_mode(self, mode):

        if mode == self.mode:
            return

        self.mode = mode

        msg = String()
        msg.data = mode

        self.status_pub.publish(msg)

        self.get_logger().info(mode)


    def on_odom(self, msg):

        self.odom = msg
        self.odom_rx = time.monotonic()


    def on_scan(self, msg):

        self.scan = msg
        self.scan_rx = time.monotonic()


    def on_costmap(self, msg):

        m = msg.metadata

        if (
            msg.header.frame_id != "map"
            or m.resolution <= 0
            or m.size_x == 0
            or m.size_y == 0
            or len(msg.data) != m.size_x * m.size_y
            or abs(yaw_of(m.origin.orientation)) > 1e-6
        ):
            self.grid = None
            return

        self.grid = (
            np.asarray(
                msg.data,
                dtype=np.uint8
            ).reshape(m.size_y, m.size_x),

            m.resolution,

            m.origin.position.x,
            m.origin.position.y
        )

        self.grid_stamp = msg.header.stamp

        self.grid_rx = time.monotonic()


    def on_goal(self, msg):

        if msg.header.frame_id != "map":

            self.get_logger().warning(
                "Goal frame must be map"
            )
            return

        # 一次只执行一个导航任务
        if (
            self.goal is not None
            or self.send_future is not None
            or self.result_future is not None
        ):

            self.get_logger().warning(
                "Busy: cancel current goal first"
            )
            return

        self.goal = deepcopy(msg)

        self.points = []
        self.attempts = 0
        self.planning_ms = 0.0
        self.errors = []

        self.track = NavPath()
        self.track.header.frame_id = "map"

        self.next_try = 0.0
        self.last_record = -1e9

        self.cancel_sent = False

        self.stop()
        self.set_mode("GOAL_RECEIVED")


    def on_cancel(self, _msg):

        self.goal = None
        self.points = []

        self.stop()
        self.set_mode("CANCELLED")


    def send_velocity(self, v, steer):

        msg = Twist()

        msg.linear.x = float(v)

        msg.angular.z = float(
            v * math.tan(steer) / L
        )

        self.cmd_pub.publish(msg)

        self.command_speed = v
        self.command_steer = steer


    def stop(self):

        self.send_velocity(0.0, 0.0)


    def read_pose(self):

        transform = self.tf.lookup_transform(
            "map", "base_link", Time()
        )

        t = transform.transform.translation

        yaw = yaw_of(
            transform.transform.rotation
        )

        age = (
            self.get_clock().now().nanoseconds
            - Time.from_msg(
                transform.header.stamp
            ).nanoseconds
        ) / 1e9

        if age > 0.75:
            raise RuntimeError("Stale TF")

        return (t.x, t.y, yaw)


    def sensors_ready(self):

        now = time.monotonic()

        if (
            self.odom is None
            or self.scan is None
            or self.grid is None
            or self.grid_stamp is None
        ):
            return False

        if now - min(
            self.odom_rx,
            self.scan_rx,
            self.grid_rx
        ) > 2.0:

            return False

        sim = self.get_clock().now().nanoseconds

        if sim <= 0:
            return False

        for stamp in [
            self.odom.header.stamp,
            self.scan.header.stamp,
            self.grid_stamp
        ]:

            age = (
                sim - Time.from_msg(
                    stamp
                ).nanoseconds
            ) / 1e9

            if age > 0.8 or age < -0.5:
                return False

        return True


    # =====================================
    # 2. 异步 Hybrid A* 规划请求
    # =====================================

    def request_plan(self, pose):

        if not self.client.server_is_ready():

            self.set_mode("WAIT_PLANNER")
            return

        if self.attempts >= MAX_ATTEMPTS:

            self.goal = None
            self.set_mode("RETRY_LIMIT")
            return

        request = ComputePathToPose.Goal()

        request.goal = deepcopy(self.goal)

        request.goal.header.stamp = (
            self.get_clock().now().to_msg()
        )

        request.start = self.make_pose(pose)
        request.use_start = True
        request.planner_id = "Hybrid"

        self.attempts += 1

        self.cancel_sent = False

        self.plan_deadline = (
            time.monotonic() + 30.0
        )

        self.send_future = (
            self.client.send_goal_async(request)
        )

        self.set_mode(
            "PLANNING"
            if self.attempts == 1
            else "REPLANNING"
        )


    def poll_plan(self):

        pending = (
            self.send_future is not None
            or self.result_future is not None
        )

        if not pending:
            return

        if time.monotonic() > self.plan_deadline:

            self.goal = None
            self.points = []

            self.stop()
            self.set_mode("PLANNER_TIMEOUT")

        if (
            self.send_future is not None
            and self.send_future.done()
        ):

            future = self.send_future
            self.send_future = None

            try:

                handle = future.result()

                if not handle.accepted:

                    self.retry("GOAL_REJECTED")
                    return

                self.goal_handle = handle

                self.result_future = (
                    handle.get_result_async()
                )

            except Exception as e:

                self.get_logger().error(str(e))
                self.retry("ACTION_ERROR")
                return

        # 超时或用户取消时，取消仍在执行的规划请求
        if (
            self.goal is None
            and self.goal_handle is not None
            and not self.cancel_sent
        ):

            self.goal_handle.cancel_goal_async()
            self.cancel_sent = True

        if (
            self.result_future is not None
            and self.result_future.done()
        ):

            future = self.result_future

            self.result_future = None
            self.goal_handle = None

            if self.goal is None:
                return

            try:

                response = future.result()
                result = response.result

                duration = result.planning_time

                self.planning_ms += (
                    duration.sec * 1000
                    + duration.nanosec / 1e6
                )

                if (
                    response.status
                    != GoalStatus.STATUS_SUCCEEDED
                    or result.error_code != 0
                ):

                    self.get_logger().warning(
                        f"Planner error: "
                        f"{result.error_code} "
                        f"{result.error_msg}"
                    )

                    self.retry("WAITING")
                    return

                self.load_path(result.path)

            except Exception as e:

                self.get_logger().error(str(e))
                self.retry("PATH_ERROR")


    # =====================================
    # 3. 路径解析与前进倒车分段
    # =====================================

    def load_path(self, path):

        if path.header.frame_id != "map":
            raise RuntimeError("Invalid path frame")

        points = []

        for p in path.poses:

            state = pose_state(p.pose)

            if (
                not points
                or distance(points[-1], state) > 1e-6
            ):
                points.append(state)

        if len(points) < 2:
            raise RuntimeError("Path too short")

        arc = [0.0]
        segments = []

        for i in range(1, len(points)):

            a = points[i - 1]
            b = points[i]

            dx = b[0] - a[0]
            dy = b[1] - a[1]

            # 用位移在车辆朝向上的投影恢复挡位
            direction = (
                dx * math.cos(a[2])
                + dy * math.sin(a[2])
            )

            gear = 1 if direction >= 0 else -1

            arc.append(
                arc[-1] + math.hypot(dx, dy)
            )

            if not segments or segments[-1][2] != gear:

                segments.append(
                    [i - 1, i, gear]
                )

            else:

                segments[-1][1] = i

        self.points = points
        self.arc = arc
        self.segments = segments

        self.segment_index = 0
        self.progress = 0.0
        self.end_brake = False

        self.path_pub.publish(path)

        self.get_logger().info(
            f"Path ready: "
            f"{len(points)} poses, "
            f"{len(segments)} gear segments, "
            f"length={arc[-1]:.3f} m"
        )

        self.set_mode("TRACKING")


    def retry(self, reason):

        self.points = []
        self.end_brake = False

        self.next_try = (
            time.monotonic() + 1.0
        )

        self.stop()
        self.set_mode(reason)


    # =====================================
    # 4. Costmap 车辆轮廓碰撞检测
    # =====================================

    def footprint_free(self, pose):

        if self.grid is None:
            return False

        grid, r, ox, oy = self.grid

        x, y, yaw = pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        # 物理车身半长和半宽，附加1厘米裕量
        a = 0.465 + 0.01
        b = 0.220 + 0.01

        cx = x + 0.285 * c
        cy = y + 0.285 * s

        ex = a * abs(c) + b * abs(s)
        ey = a * abs(s) + b * abs(c)

        h, w = grid.shape

        if (
            cx-ex <= ox
            or cy-ey <= oy
            or cx+ex >= ox+w*r
            or cy+ey >= oy+h*r
        ):
            return False

        x0 = max(
            0, math.floor((cx-ex-ox)/r)-1
        )

        y0 = max(
            0, math.floor((cy-ey-oy)/r)-1
        )

        x1 = min(
            w-1, math.floor((cx+ex-ox)/r)+1
        )

        y1 = min(
            h-1, math.floor((cy+ey-oy)/r)+1
        )

        # 254是致命障碍，255是未知区域
        rows, cols = np.nonzero(
            grid[y0:y1+1, x0:x1+1] >= 254
        )

        if len(rows) == 0:
            return True

        dx = ox + (cols+x0+0.5)*r - cx
        dy = oy + (rows+y0+0.5)*r - cy

        # 用栅格外接圆半径进行保守碰撞判断
        margin = r / math.sqrt(2)

        collision = (
            (np.abs(c*dx + s*dy) <= a+margin)
            &
            (np.abs(-s*dx + c*dy) <= b+margin)
        )

        return not bool(np.any(collision))


    def path_ahead_free(self, first, last):

        limit = self.progress + 0.8

        for i in range(first, last + 1):

            if self.arc[i] > limit:
                break

            if not self.footprint_free(
                self.points[i]
            ):
                return False

        return True


    def braking_arc_free(self, pose, v, curvature):

        # 预留感知与执行延迟及额外距离
        d = (
            abs(v) * 0.25
            + v*v / (2 * DECELERATION)
            + 0.10
        )

        direction = 1 if v >= 0 else -1

        count = max(
            1, math.ceil(d / 0.025)
        )

        for i in range(count + 1):

            predicted = propagate(
                pose,
                direction * d * i / count,
                curvature
            )

            if not self.footprint_free(predicted):
                return False

        return True


    # =====================================
    # 5. 实时 Pure Pursuit
    # =====================================

    def follow(self, pose, v_actual, dt, stopped):

        first, last, gear = self.segments[
            self.segment_index
        ]

        arc = self.arc

        # 在当前路径段附近寻找投影点
        begin = max(

            first,

            bisect.bisect_right(
                arc,
                self.progress - 0.10,
                first,
                last + 1
            ) - 1
        )

        best_error = float("inf")
        projected = self.progress

        for i in range(begin, last):

            if arc[i] > self.progress + 0.8:
                break

            a = self.points[i]
            b = self.points[i + 1]

            dx = b[0] - a[0]
            dy = b[1] - a[1]

            u = clamp(

                ((pose[0]-a[0])*dx
                 + (pose[1]-a[1])*dy)

                / (dx*dx + dy*dy),

                0.0, 1.0
            )

            error = math.hypot(

                pose[0] - a[0] - u*dx,

                pose[1] - a[1] - u*dy
            )

            if error < best_error:

                best_error = error

                projected = (
                    arc[i]
                    + u*(arc[i+1]-arc[i])
                )

        if best_error > 0.25:

            self.retry("TRACKING_LOST")
            return

        self.progress = max(
            self.progress, projected
        )

        remaining = max(
            0.0, arc[last]-self.progress
        )

        endpoint = self.points[last]

        end_error = distance(pose, endpoint)

        end_yaw = abs(
            wrap(pose[2]-endpoint[2])
        )

        # 检查当前轮廓以及未来参考路径
        check_first = max(

            first,

            bisect.bisect_left(
                arc, self.progress,
                first, last+1
            ) - 1
        )

        if (
            not self.footprint_free(pose)
            or not self.path_ahead_free(
                check_first, last
            )
        ):

            self.retry("STOPPING_PATH_BLOCKED")
            return

        # 接近终点或换向点时开始停车
        if (
            remaining < 0.12
            and end_error < 0.09
        ):

            self.end_brake = True

        if self.end_brake:

            self.stop()

            if not stopped:
                return

            if (
                end_error > POSITION_TOL
                or end_yaw > YAW_TOL
            ):

                self.retry("ENDPOINT_MISSED")
                return

            if (
                self.segment_index + 1
                == len(self.segments)
            ):

                if self.goal_reached(pose):

                    self.finish(pose)
                else:
                    self.retry("GOAL_ERROR_REPLAN")

                return

            # 实际速度归零后才能换向
            self.segment_index += 1

            self.progress = arc[
                self.segments[
                    self.segment_index
                ][0]
            ]

            self.end_brake = False

            self.get_logger().info(
                "GEAR_CHANGED_AT_STOP"
            )

            return

        # 根据弧长计算前视点
        target_s = min(
            arc[last],
            self.progress + LOOKAHEAD
        )

        j = bisect.bisect_left(
            arc,
            target_s,
            first+1,
            last+1
        )

        j = min(j, last)

        u = clamp(

            (target_s-arc[j-1])

            / (arc[j]-arc[j-1]),

            0.0, 1.0
        )

        a = self.points[j-1]
        b = self.points[j]

        dx = a[0] + u*(b[0]-a[0])-pose[0]
        dy = a[1] + u*(b[1]-a[1])-pose[1]

        c = math.cos(pose[2])
        s = math.sin(pose[2])

        local_x = c*dx + s*dy
        local_y = -s*dx + c*dy

        if gear * local_x < -0.03:

            self.retry("TARGET_BEHIND")
            return

        d2 = dx*dx + dy*dy

        curvature = (
            2*local_y/d2
            if d2 > 1e-9
            else 0.0
        )

        desired_steer = clamp(
            math.atan(L*curvature),
            -MAX_STEER,
            MAX_STEER
        )

        steer = self.command_steer + clamp(

            desired_steer-self.command_steer,

            -1.5*dt,
             1.5*dt
        )

        cap = (
            FORWARD_SPEED
            if gear > 0
            else REVERSE_SPEED
        )

        desired_speed = min(

            cap,

            max(
                0.035,
                math.sqrt(
                    2*DECELERATION
                    * max(0.0, remaining-0.04)
                )
            )
        )

        # 转弯时适当降低车速
        desired_speed *= (
            1.0 - 0.35*abs(steer)/MAX_STEER
        )

        if v_actual * gear < -0.01:

            self.stop()
            return

        rate = (
            ACCELERATION
            if desired_speed >= abs(v_actual)
            else DECELERATION
        )

        v = gear * max(

            0.0,

            abs(v_actual) + clamp(

                desired_speed-abs(v_actual),

                -rate*dt,
                 rate*dt
            )
        )

        v = gear * min(abs(v), cap)

        # 预测当前运动方向的制动轨迹
        omega = (
            self.odom.twist.twist.angular.z
        )

        measured_curvature = (

            clamp(
                omega/v_actual,
                -math.tan(MAX_STEER)/L,
                 math.tan(MAX_STEER)/L
            )

            if abs(v_actual) > 0.02

            else 0.0
        )

        if (
            abs(v_actual) > 0.02
            and not self.braking_arc_free(
                pose, v_actual,
                measured_curvature
            )
        ):

            self.retry("STOPPING_BRAKE_RISK")
            return

        # 预测下一条期望运动指令
        predict_v = gear * max(
            abs(v_actual), abs(v)
        )

        if not self.braking_arc_free(

            pose,

            predict_v,

            math.tan(steer)/L
        ):

            self.retry("STOPPING_COMMAND_RISK")
            return

        self.set_mode("TRACKING")

        self.send_velocity(v, steer)

        self.errors.append(best_error)

        self.record(pose, v_actual, best_error)


    # =====================================
    # 6. 导航误差评价
    # =====================================

    def goal_reached(self, pose):

        target = pose_state(self.goal.pose)

        return (
            distance(pose, target) <= 0.32

            and

            abs(wrap(pose[2]-target[2])) <= 0.48
        )


    def finish(self, pose):

        target = pose_state(self.goal.pose)

        error = distance(pose, target)

        yaw_error = abs(
            wrap(pose[2]-target[2])
        )

        rmse = math.sqrt(

            sum(e*e for e in self.errors)

            / max(1, len(self.errors))
        )

        self.stop()

        self.set_mode("GOAL_REACHED")

        self.get_logger().info(

            f"RESULT "
            f"attempts={self.attempts}, "
            f"planning_ms={self.planning_ms:.2f}, "
            f"rmse={rmse:.4f} m, "
            f"goal_error={error:.4f} m, "
            f"yaw_error="
            f"{math.degrees(yaw_error):.2f} deg"
        )

        summary = (
            self.output / "benchmark.csv"
        )

        new_file = not summary.exists()

        with summary.open("a", newline="") as f:

            writer = csv.writer(f)

            if new_file:

                writer.writerow([
                    "status", "attempts",
                    "planning_ms", "rmse_m",
                    "goal_error_m", "yaw_error_rad"
                ])

            writer.writerow([
                "GOAL_REACHED",
                self.attempts,
                self.planning_ms,
                rmse,
                error,
                yaw_error
            ])

        self.goal = None
        self.points = []


    def make_pose(self, p):

        msg = PoseStamped()

        msg.header.frame_id = "map"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.pose.position.x = float(p[0])
        msg.pose.position.y = float(p[1])

        msg.pose.orientation.z = math.sin(p[2]/2)
        msg.pose.orientation.w = math.cos(p[2]/2)

        return msg


    def record(self, pose, actual_v, error):

        now = (
            self.get_clock().now().nanoseconds / 1e9
        )

        if now-self.last_record < 0.10:
            return

        self.last_record = now

        p = self.make_pose(pose)

        self.track.header.stamp = p.header.stamp

        self.track.poses.append(p)

        self.track.poses = (
            self.track.poses[-5000:]
        )

        self.track_pub.publish(self.track)

        self.writer.writerow([
            now, *pose,
            actual_v,
            self.command_speed,
            self.command_steer,
            error,
            self.mode,
            self.attempts
        ])

        self.log.flush()


    # =====================================
    # 7. 20 Hz 在线导航状态机
    # =====================================

    def tick(self):

        try:
            self.step()

        except Exception as e:

            self.stop()

            self.points = []

            self.next_try = (
                time.monotonic() + 1.0
            )

            self.set_mode("CONTROL_ERROR")

            self.get_logger().error(str(e))


    def step(self):

        self.poll_plan()

        if self.goal is None:

            self.stop()
            return

        if not self.sensors_ready():

            self.points = []
            self.stopped_since = None

            self.stop()
            self.set_mode("WAIT_SENSOR")
            return

        try:

            pose = self.read_pose()

        except Exception:

            self.points = []
            self.stopped_since = None

            self.stop()
            self.set_mode("WAIT_TF")
            return

        sim = (
            self.get_clock().now().nanoseconds / 1e9
        )

        previous = self.last_sim_time

        self.last_sim_time = sim

        dt = (
            sim-previous
            if previous is not None
            else 0.05
        )

        if dt <= 0 or dt > 0.5:

            self.stop()
            self.stopped_since = None
            return

        dt = min(dt, 0.10)

        v = self.odom.twist.twist.linear.x

        if (
            abs(v) < 0.015
            and abs(
                self.odom.twist.twist.angular.z
            ) < 0.03
        ):

            if self.stopped_since is None:
                self.stopped_since = sim

        else:

            self.stopped_since = None

        stopped = (

            self.stopped_since is not None

            and sim-self.stopped_since >= 0.25
        )

        # 规划期间保持停车
        if (
            self.send_future is not None
            or self.result_future is not None
        ):

            self.stop()
            return

        if not self.points:

            self.stop()

            if not stopped:
                return

            if not self.footprint_free(pose):

                self.set_mode(
                    "WAIT_CLEAR_START"
                )
                return

            if self.goal_reached(pose):

                self.finish(pose)
                return

            if time.monotonic() >= self.next_try:

                self.request_plan(pose)

            return

        self.follow(pose, v, dt, stopped)


def main():

    rclpy.init()

    node = LiveNavigation()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.stop()

            for _ in range(5):

                node.stop()
                time.sleep(0.05)

        node.log.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()

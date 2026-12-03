
import csv
import math
import time
import hashlib

from pathlib import Path
from statistics import median
from copy import deepcopy

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import Costmap
from nav2_msgs.action import ComputePathToPose
from action_msgs.msg import GoalStatus

from tf2_ros import Buffer, TransformListener


PLANNERS = ["Hybrid", "Smac"]
REPEAT = 5

PI = math.pi


def yaw(q):
    return math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )


def metrics(path, goal):

    length = 0.0
    reverse = 0.0
    switches = 0

    previous_gear = 0

    for a, b in zip(path.poses, path.poses[1:]):

        dx = b.pose.position.x - a.pose.position.x
        dy = b.pose.position.y - a.pose.position.y

        ds = math.hypot(dx, dy)

        if ds < 1e-8:
            continue

        heading = yaw(a.pose.orientation)

        projection = (
            dx * math.cos(heading)
            + dy * math.sin(heading)
        )

        gear = 1 if projection >= 0 else -1

        length += ds

        if gear < 0:
            reverse += ds

        if previous_gear and previous_gear != gear:
            switches += 1

        previous_gear = gear

    end = path.poses[-1].pose

    error = math.hypot(
        end.position.x - goal.pose.position.x,
        end.position.y - goal.pose.position.y
    )

    angle = abs(math.remainder(
        yaw(end.orientation)
        - yaw(goal.pose.orientation),
        2 * PI
    ))

    return length, reverse, switches, error, angle


class Benchmark(Node):

    def __init__(self):

        super().__init__("planner_benchmark")

        self.goal = None
        self.map_hash = None
        self.map_version = 0

        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)

        self.client = ActionClient(
            self,
            ComputePathToPose,
            "/compute_path_to_pose"
        )

        self.create_subscription(
            PoseStamped,
            "/goal_pose",
            self.on_goal,
            10
        )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            Costmap,
            "/global_costmap/costmap_raw",
            self.on_map,
            qos
        )


    def on_goal(self, msg):

        if self.goal is None and msg.header.frame_id == "map":
            self.goal = deepcopy(msg)


    def on_map(self, msg):

        m = msg.metadata

        geometry = (
            m.size_x,
            m.size_y,
            m.resolution,
            m.origin.position.x,
            m.origin.position.y,
            yaw(m.origin.orientation)
        )

        digest = hashlib.sha256(
            repr(geometry).encode()
            + bytes(msg.data)
        ).hexdigest()

        if digest != self.map_hash:
            self.map_version += 1

        self.map_hash = digest


    def spin_for(self, seconds):

        deadline = time.monotonic() + seconds

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


    def wait_future(self, future, timeout):

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=timeout
        )

        if not future.done():
            raise TimeoutError("Action request timeout")

        return future.result()


    def read_start(self):

        tf = self.tf.lookup_transform(
            "map", "base_link", Time()
        )

        start = PoseStamped()

        start.header.frame_id = "map"

        start.header.stamp = (
            self.get_clock().now().to_msg()
        )

        start.pose.position.x = (
            tf.transform.translation.x
        )

        start.pose.position.y = (
            tf.transform.translation.y
        )

        start.pose.orientation = (
            tf.transform.rotation
        )

        return start


    def run_once(self, planner, start, goal):

        request = ComputePathToPose.Goal()

        request.start = deepcopy(start)
        request.goal = deepcopy(goal)

        stamp = self.get_clock().now().to_msg()

        request.start.header.stamp = stamp
        request.goal.header.stamp = stamp

        request.use_start = True
        request.planner_id = planner

        row = {
            "planner": planner,
            "status": "FAILED",
            "error_code": "",
            "wall_ms": "",
            "server_ms": "",
            "length_m": "",
            "reverse_m": "",
            "gear_changes": "",
            "goal_error_m": "",
            "yaw_error_rad": "",
            "pose_count": "",
            "map_hash": self.map_hash
        }

        handle = None
        abort = False
        path = None

        begin = time.perf_counter()

        try:

            handle = self.wait_future(
                self.client.send_goal_async(request),
                10.0
            )

            if not handle.accepted:

                row["status"] = "REJECTED"

            else:

                response = self.wait_future(
                    handle.get_result_async(),
                    35.0
                )

                result = response.result

                row["error_code"] = result.error_code

                t = result.planning_time

                row["server_ms"] = (
                    t.sec * 1000
                    + t.nanosec / 1e6
                )

                if (
                    response.status
                    == GoalStatus.STATUS_SUCCEEDED

                    and result.error_code == 0

                    and len(result.path.poses) > 0
                ):

                    path = result.path

                    values = metrics(path, goal)

                    row.update(dict(zip(
                        [
                            "length_m",
                            "reverse_m",
                            "gear_changes",
                            "goal_error_m",
                            "yaw_error_rad"
                        ],
                        values
                    )))

                    row["pose_count"] = len(path.poses)

                    row["status"] = "SUCCESS"

                else:

                    row["status"] = "PLANNER_FAILED"

        except TimeoutError:

            row["status"] = "CLIENT_TIMEOUT"
            abort = True

            if handle is not None and handle.accepted:

                handle.cancel_goal_async()

        except Exception as exc:

            row["status"] = "CLIENT_ERROR"
            abort = True

            self.get_logger().error(str(exc))

        row["wall_ms"] = (
            time.perf_counter() - begin
        ) * 1000

        return row, path, abort


def main():

    rclpy.init()

    node = Benchmark()

    try:

        print("Waiting for Costmap, TF and Planner Server...")

        deadline = time.monotonic() + 20

        start = None

        while time.monotonic() < deadline:

            node.spin_for(0.2)

            try:
                start = node.read_start()
            except Exception:
                start = None

            if (
                start is not None
                and node.map_hash is not None
                and node.client.server_is_ready()
            ):
                break

        else:
            raise RuntimeError("Navigation system not ready")


        print("Click 2D Goal Pose in RViz2.", flush=True)

        while node.goal is None:
            rclpy.spin_once(node, timeout_sec=0.2)

        goal = node.goal

        # 固定起点，不让不同规划器使用不同的车辆位姿
        start = node.read_start()

        output = (
            Path("results/smac_comparison")
            / time.strftime("%Y%m%d_%H%M%S")
        )

        output.mkdir(parents=True, exist_ok=True)

        records = []

        with (output / "poses.csv").open("w") as f:

            f.write("type,x,y,yaw\n")

            for name, pose in [
                ("start", start),
                ("goal", goal)
            ]:

                p = pose.pose

                f.write(
                    f"{name},{p.position.x},"
                    f"{p.position.y},{yaw(p.orientation)}\n"
                )

        for i in range(REPEAT):

            order = (
                PLANNERS
                if i % 2 == 0
                else PLANNERS[::-1]
            )

            pair = []
            abort = False

            node.spin_for(0.3)

            version = node.map_version

            for planner in order:

                row, path, abort = node.run_once(
                    planner,
                    start,
                    goal
                )

                row["run"] = i + 1

                pair.append(row)

                print(
                    f"Run {i+1} {planner}: "
                    f"{row['status']}, "
                    f"{row['wall_ms']:.2f} ms",
                    flush=True
                )

                if path is not None:

                    file = output / f"{planner}_{i+1}.csv"

                    with file.open("w") as f:

                        f.write("x,y,yaw\n")

                        for p in path.poses:

                            f.write(
                                f"{p.pose.position.x},"
                                f"{p.pose.position.y},"
                                f"{yaw(p.pose.orientation)}\n"
                            )

                if abort:
                    break

            node.spin_for(0.3)

            stable = (
                version == node.map_version
                and len(pair) == 2
            )

            for row in pair:

                row["map_stable"] = int(stable)

                records.append(row)

            # 每轮保存，避免程序中断丢失全部数据
            with (output / "benchmark.csv").open(
                "w", newline=""
            ) as f:

                writer = csv.DictWriter(
                    f,
                    fieldnames=list(records[0].keys())
                )

                writer.writeheader()
                writer.writerows(records)

            if abort:
                break


        print("\n========== SUMMARY ==========")

        for planner in PLANNERS:

            rows = [
                r for r in records
                if r["planner"] == planner
                and r["map_stable"] == 1
            ]

            successes = [
                r for r in rows
                if r["status"] == "SUCCESS"
            ]

            print(
                f"{planner}: "
                f"{len(successes)}/{len(rows)} "
                f"successful stable trials"
            )

            if successes:

                print(
                    "Median wall time:",
                    median(r["wall_ms"] for r in successes),
                    "ms"
                )

                print(
                    "Median length:",
                    median(r["length_m"] for r in successes),
                    "m"
                )

        print("Results:", output.resolve())

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()


from pathlib import Path
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent

WHEEL_BASE = 0.60
TRACK = 0.24
RADIUS = 0.10
WHEEL_WIDTH = 0.06

BODY_LENGTH = 0.93
BODY_WIDTH = 0.44
BODY_HEIGHT = 0.16
BODY_CENTER = 0.285

MAX_STEER = math.radians(30)


# 1. 创建基础 SDF 结构
def add(parent, tag, value=None, **attrs):
    e = ET.SubElement(parent, tag, attrs)
    if value is not None:
        e.text = str(value)
    return e


sdf = ET.Element("sdf", version="1.10")
world = add(sdf, "world", name="warehouse")

add(world, "gravity", "0 0 -9.81")

physics = add(world, "physics", name="physics",
              type="ignored")

add(physics, "max_step_size", 0.002)
add(physics, "real_time_factor", 1.0)


# 2. Gazebo 系统插件
def plugin(parent, filename, name):
    return add(
        parent, "plugin",
        filename=filename,
        name="gz::sim::systems::" + name
    )


plugin(world, "gz-sim-physics-system", "Physics")

plugin(world, "gz-sim-user-commands-system",
       "UserCommands")

plugin(world, "gz-sim-scene-broadcaster-system",
       "SceneBroadcaster")

sensors = plugin(
    world, "gz-sim-sensors-system", "Sensors"
)

add(sensors, "render_engine", "ogre2")


# 3. 环境照明
sun = add(world, "light", name="sun",
          type="directional")

add(sun, "pose", "0 0 10 0 0 0")
add(sun, "diffuse", "0.8 0.8 0.8 1")
add(sun, "direction", "-0.5 0.1 -0.9")
add(sun, "cast_shadows", "false")


# 4. 几何形状辅助函数
def shape(link, kind, name, geometry_type,
          dimensions, pose, color=None):

    element = add(link, kind, name=name)
    add(element, "pose", pose)

    g = add(element, "geometry")
    primitive = add(g, geometry_type)

    for key, value in dimensions.items():
        add(primitive, key, value)

    if color:
        material = add(element, "material")
        add(material, "ambient", color)
        add(material, "diffuse", color)

    return element


def box(link, name, size, pose,
        color="0.5 0.5 0.5 1"):

    shape(
        link, "collision", name + "_collision",
        "box", {"size": size}, pose
    )

    shape(
        link, "visual", name + "_visual",
        "box", {"size": size}, pose, color
    )


# 5. 静态仓库障碍物
def obstacle(name, x, y, z, sx, sy, sz, color):

    model = add(world, "model", name=name)

    add(model, "static", "true")
    add(model, "pose", f"{x} {y} {z} 0 0 0")

    link = add(model, "link", name="link")

    box(
        link, name,
        f"{sx} {sy} {sz}",
        "0 0 0 0 0 0",
        color
    )


# 地面
obstacle(
    "floor", 7, 5, -0.05,
    16, 12, 0.1,
    "0.65 0.65 0.65 1"
)

# 四周墙体
for name, x, y, sx, sy in [
    ("wall_west", -0.1, 5, 0.2, 10.4),
    ("wall_east", 14.1, 5, 0.2, 10.4),
    ("wall_south", 7, -0.1, 14, 0.2),
    ("wall_north", 7, 10.1, 14, 0.2),
]:
    obstacle(
        name, x, y, 0.6,
        sx, sy, 1.2,
        "0.75 0.75 0.75 1"
    )

# 中间绕障区域
obstacle(
    "central_cargo",
    6.75, 4.5, 0.5,
    1.5, 1.8, 1.0,
    "0.65 0.35 0.12 1"
)

# 两侧仓储货架
for i, (x, y) in enumerate([
    (4.5, 1.5),
    (9.5, 1.5),
    (4.5, 8.5),
    (9.5, 8.5)
]):
    obstacle(
        f"shelf_{i}",
        x, y, 0.75,
        3.0, 0.8, 1.5,
        "0.25 0.30 0.38 1"
    )


# 6. 惯性参数
def inertia(link, mass, center, ixx, iyy, izz):

    inertial = add(link, "inertial")

    add(inertial, "mass", mass)
    add(inertial, "pose", center)

    tensor = add(inertial, "inertia")

    for key, value in [
        ("ixx", ixx),
        ("iyy", iyy),
        ("izz", izz),
        ("ixy", 0),
        ("ixz", 0),
        ("iyz", 0),
    ]:
        add(tensor, key, value)


# 7. 创建阿克曼机器人
robot = add(
    world, "model",
    name="amr",
    canonical_link="base_link"
)

# 后轴中心的地面投影为车辆参考原点
add(robot, "pose", "2 4.5 0.002 0 0 0")

body = add(robot, "link", name="base_link")

mass = 12.0

inertia(
    body, mass,
    f"{BODY_CENTER} 0 0.29 0 0 0",

    mass * (BODY_WIDTH**2 + BODY_HEIGHT**2) / 12,

    mass * (BODY_LENGTH**2 + BODY_HEIGHT**2) / 12,

    mass * (BODY_LENGTH**2 + BODY_WIDTH**2) / 12
)

box(
    body, "chassis",
    f"{BODY_LENGTH} {BODY_WIDTH} {BODY_HEIGHT}",
    f"{BODY_CENTER} 0 0.29 0 0 0",
    "0.08 0.35 0.80 1"
)

# 车头方向标记
shape(
    body, "visual", "front_marker",
    "box", {"size": "0.05 0.30 0.025"},
    "0.71 0 0.383 0 0 0",
    "1 0.6 0.05 1"
)


# 8. 创建车轮
def wheel(name, x, y):

    link = add(robot, "link", name=name)

    add(link, "pose", f"{x} {y} {RADIUS} 0 0 0")

    m = 0.5

    axial = 0.5 * m * RADIUS**2

    transverse = (
        m * (3 * RADIUS**2 + WHEEL_WIDTH**2) / 12
    )

    inertia(
        link, m, "0 0 0 0 0 0",
        transverse, axial, transverse
    )

    geometry = {
        "radius": RADIUS,
        "length": WHEEL_WIDTH
    }

    # 圆柱默认沿 Z 轴，旋转后车轮轴沿 Y
    pose = f"0 0 0 {math.pi / 2} 0 0"

    collision = shape(
        link, "collision", "collision",
        "cylinder", geometry, pose
    )

    surface = add(collision, "surface")
    friction = add(surface, "friction")
    ode = add(friction, "ode")

    add(ode, "mu", 1.0)
    add(ode, "mu2", 1.0)

    shape(
        link, "visual", "visual",
        "cylinder", geometry, pose,
        "0.08 0.08 0.08 1"
    )

    return name


# 9. 创建转动关节
def revolute(name, parent, child, axis,
             lower=None, upper=None):

    joint = add(
        robot, "joint",
        name=name, type="revolute"
    )

    add(joint, "parent", parent)
    add(joint, "child", child)

    ax = add(joint, "axis")

    add(ax, "xyz", axis)

    limit = add(ax, "limit")

    if lower is not None:
        add(limit, "lower", lower)
        add(limit, "upper", upper)
        add(limit, "velocity", 1.5)
    else:
        add(limit, "lower", -1e16)
        add(limit, "upper", 1e16)
        add(limit, "velocity", 20.0)

    add(limit, "effort", 20.0)


for side, sign in [("left", 1), ("right", -1)]:

    y = sign * TRACK / 2

    # 后轮：连接车身，承担驱动
    rear = wheel(f"rear_{side}_wheel", 0, y)

    revolute(
        f"rear_{side}_wheel_joint",
        "base_link", rear,
        "0 1 0"
    )

    # 前轮转向节
    knuckle_name = f"front_{side}_knuckle"

    knuckle = add(
        robot, "link", name=knuckle_name
    )

    add(
        knuckle, "pose",
        f"{WHEEL_BASE} {y} {RADIUS} 0 0 0"
    )

    inertia(
        knuckle, 0.1,
        "0 0 0 0 0 0",
        0.0001, 0.0001, 0.0001
    )

    # 转向关节绕 Z 轴旋转
    revolute(
        f"front_{side}_steering_joint",
        "base_link", knuckle_name,
        "0 0 1", -0.7, 0.7
    )

    # 前轮可自由滚动
    front = wheel(
        f"front_{side}_wheel",
        WHEEL_BASE, y
    )

    revolute(
        f"front_{side}_wheel_joint",
        knuckle_name, front,
        "0 1 0"
    )


# 10. Gazebo 阿克曼底盘驱动
drive = plugin(
    robot,
    "gz-sim-ackermann-steering-system",
    "AckermannSteering"
)

parameters = {

    "left_joint": "rear_left_wheel_joint",
    "right_joint": "rear_right_wheel_joint",

    "left_steering_joint":
        "front_left_steering_joint",

    "right_steering_joint":
        "front_right_steering_joint",

    "wheel_base": WHEEL_BASE,
    "wheel_separation": TRACK,
    "kingpin_width": TRACK,
    "wheel_radius": RADIUS,

    # 按 Gazebo 插件的最小半径定义转换
    "steering_limit": math.asin(math.tan(MAX_STEER)),

    "steer_p_gain": 5.0,

    "min_velocity": -0.25,
    "max_velocity": 0.45,

    "min_acceleration": -0.9,
    "max_acceleration": 0.9,

    "odom_publish_frequency": 50,

    "topic": "/model/amr/cmd_vel",
    "odom_topic": "/model/amr/odometry",
    "tf_topic": "/model/amr/tf",

    "frame_id": "odom",
    "child_frame_id": "base_link"
}

for key, value in parameters.items():
    add(drive, key, value)


# 11. 激光雷达外观
shape(
    body, "visual", "lidar_visual",
    "cylinder",
    {"radius": 0.055, "length": 0.06},
    "0.285 0 0.42 0 0 0",
    "0.12 0.12 0.12 1"
)


# 12. GPU LiDAR 传感器
laser = add(
    body, "sensor",
    name="lidar",
    type="gpu_lidar"
)

add(laser, "pose", "0.285 0 0.45 0 0 0")

add(laser, "topic", "/model/amr/scan")
add(laser, "gz_frame_id", "base_scan")

add(laser, "always_on", "true")
add(laser, "update_rate", 10)
add(laser, "visualize", "false")

lidar = add(laser, "lidar")
scan = add(lidar, "scan")

horizontal = add(scan, "horizontal")

add(horizontal, "samples", 720)
add(horizontal, "resolution", 1)
add(horizontal, "min_angle", -math.pi)
add(horizontal, "max_angle", math.pi)

ranges = add(lidar, "range")

add(ranges, "min", 0.12)
add(ranges, "max", 12.0)
add(ranges, "resolution", 0.01)

# 加入基础测距噪声
noise = add(lidar, "noise")

add(noise, "type", "gaussian")
add(noise, "mean", 0.0)
add(noise, "stddev", 0.005)


# 13. 导出 SDF 文件
output = ROOT / "worlds" / "warehouse.sdf"

output.parent.mkdir(
    parents=True, exist_ok=True
)

tree = ET.ElementTree(sdf)
ET.indent(tree, space="  ")

tree.write(
    output,
    encoding="utf-8",
    xml_declaration=True
)

print("Generated:", output)

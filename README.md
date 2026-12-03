# Industrial AMR Navigation System

## 工业移动机器人路径规划与自主导航系统

基于 C++、ROS2、Nav2 与 Gazebo 开发的工业移动机器人自主导航系统，面向仓储运输、狭窄通道通行、车辆运动学约束规划及动态障碍环境下的在线导航任务。

项目从零实现路径规划、车辆运动学、碰撞检测、搜索性能优化及路径跟踪控制，并完成自研规划器与 ROS2/Nav2、SLAM Toolbox 和 Gazebo 阿克曼车辆的系统集成。

## 1. 技术栈

- 编程语言：C++17/20、Python
- 开发环境：Linux、WSL2、CMake、Git
- 机器人框架：ROS2 Lyrical、Nav2
- 仿真平台：Gazebo Sim
- 建图与定位：LiDAR、SLAM Toolbox、TF2
- 可视化工具：RViz2、Matplotlib

## 2. 核心功能

### 路径规划

- 实现 Dijkstra、A* 和 Hybrid A* 搜索算法。
- 基于自行车运动学模型构建连续 SE(2) 状态空间。
- 支持车辆最小转弯半径约束、前进倒车及换向规划。
- 引入障碍物风险代价与转向、倒车、换向惩罚。

### 搜索性能优化

- 使用反向 Dijkstra 构建障碍物感知启发场。
- 基于二维前缀和实现障碍物区域快速查询。
- 结合 AABB 粗检测与 SAT 精检测，减少重复碰撞计算。
- 使用五轮重复 Benchmark 评价优化效果。

### 运动控制

- 实现 Pure Pursuit 路径跟踪控制。
- 支持前进、倒车及停车换向。
- 在运动学仿真中实现速度、加速度与转向速率约束。
- 基于实际反馈位姿实现 Gazebo 车辆实时路径跟踪。

### 动态导航

- 实现路径失效检测、减速停车、在线重规划及任务恢复。
- 在二维仿真中验证动态绕障和通道封闭恢复。
- 集成 Nav2 Obstacle Layer，实现基于激光雷达数据的 Costmap 更新接口。

### 系统集成

- 基于 Pluginlib 将自研 Hybrid A* 封装为 Nav2 全局规划器插件。
- 自建 Gazebo 阿克曼车辆及工业仓库环境。
- 接入 LiDAR、里程计、SLAM 和 TF 坐标变换。
- 实现 RViz2 目标下发与 Gazebo 车辆自主导航。
- 建立自研 Hybrid A* 与 Nav2 Smac Hybrid 的对照实验流程。

## 3. 性能实验

### Hybrid A* 优化实验

以下规划耗时为五轮重复实验的中位数。

| 实验场景 | V1 耗时 | V2 耗时 | 加速比 |
|---|---:|---:|---:|
| 普通绕障 | 2158.23 ms | 556.83 ms | 3.876× |
| 风险感知绕障 | 5812.69 ms | 649.11 ms | 8.955× |
| 狭窄通道倒车 | 19.30 ms | 13.74 ms | 1.404× |

风险感知场景扩展节点由 54,372 降至 14,865，减少 72.66%，规划路径长度保持 10.85 m。

### Pure Pursuit 跟踪实验

| 场景 | RMSE | 终点位置误差 |
|---|---:|---:|
| 普通绕障 | 5.05 mm | 2.13 cm |
| 风险感知绕障 | 5.98 mm | 2.09 cm |
| 前进倒车换向 | 0.51 mm | 2.65 cm |
| 初始位姿偏差 | 3.54 cm | 2.65 cm |

以上为理想车辆运动学仿真结果，终点误差相对于规划路径末端计算，不代表真实物理车辆的跟踪精度。

### 动态导航实验

| 实验场景 | 重新规划次数 | 制动时间 | 综合目标误差 | 结果 |
|---|---:|---:|---:|---|
| 动态绕障 | 1 | 0.5 s | 13.41 cm | SUCCESS |
| 通道封闭与恢复 | 2 | 0.5 s | 7.73 cm | SUCCESS |

两组二维动态导航实验均成功完成，车辆在无可行路径时保持停车，并在障碍物移除后恢复任务。

### Smac Hybrid 对照实验

对自研 Hybrid A* 和 Nav2 Smac Hybrid 使用统一起点、目标及相近运动学约束进行重复规划测试。

原始实验结果存放于 `results/smac_comparison/`。

## 4. 项目结构

- `include/robot_navigation/`：核心算法接口
- `src/`：规划、运动学、碰撞检测与控制实现
- `tests/`：单元测试和场景实验
- `scripts/`：性能评测、可视化与回归测试
- `ros2_ws/src/robot_navigation_ros/`：ROS2 导航基础节点
- `ros2_ws/src/robot_navigation_nav2/`：自研 Nav2 插件
- `ros2_ws/src/robot_navigation_sim/`：Gazebo 仿真与实时导航
- `maps/`：SLAM 地图
- `results/`：实验数据
- `docs/`：系统架构与项目文档

## 5. 快速运行

### 独立 C++ 算法验证

在项目根目录执行 `bash scripts/run_regression.sh`。

### ROS2 与 Gazebo 仿真

加载 ROS2 Lyrical 环境，在 `ros2_ws/` 下使用 colcon 构建项目，并加载工作区环境。

设置 `ROS_DOMAIN_ID=46`。

依次启动：

1. Gazebo 阿克曼仿真及 ROS2 Bridge。
2. SLAM Toolbox。
3. Nav2 Planner Server。
4. 实时 Pure Pursuit 导航控制节点。
5. RViz2。

在 RViz2 中通过 2D Goal Pose 设置导航目标，观察规划路径、实际车辆轨迹与实时地图。

## 6. 当前局限与未来工作

- 自研 Hybrid A* 尚未实现 Reeds-Shepp 解析扩展。
- 当前安全检测采用离散采样及保守轮廓检测，尚未经过真实设备安全验证。
- 二维仿真控制精度不能直接等同于物理仿真或实车精度。
- 当前动态决策采用停车后重规划策略，尚未实现运动障碍物轨迹预测。
- 后续将进一步开展真实底盘部署、传感器标定、定位误差评价与执行机构控制。
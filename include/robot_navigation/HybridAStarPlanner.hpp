
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace robot_navigation {

// ========================================
// 1. 车辆连续状态
// ========================================

struct VehicleState {
    double x{};
    double y{};
    double yaw{};
};


// ========================================
// 2. 车辆运动学模型
// ========================================

struct VehicleModel {

    double wheelbase = 0.60;

    double max_steer = 0.5235987755982988;

    double front = 0.75;
    double rear = 0.18;
    double width = 0.44;

    VehicleState propagate(
        VehicleState state,
        double signed_distance,
        double steer
    ) const;
};


// ========================================
// 3. 代价地图
// ========================================

struct HybridCostMap {

    int width;
    int height;

    double resolution;
    double origin_x;
    double origin_y;

    std::vector<std::uint8_t> costs;

    HybridCostMap(
        int w,
        int h,
        double res,
        double ox = 0.0,
        double oy = 0.0
    );

    bool worldToCell(
        double x,
        double y,
        int& col,
        int& row
    ) const;

    std::uint8_t at(
        int col,
        int row
    ) const;

    void set(
        int col,
        int row,
        std::uint8_t cost
    );
};


// ========================================
// 4. 运动基元
// ========================================

struct MotionPrimitive {

    double steer{};
    double signed_distance{};

    std::vector<VehicleState> samples;
};


// ========================================
// 5. 运动基元生成器
// ========================================

class MotionPrimitiveGenerator {

public:

    explicit MotionPrimitiveGenerator(
        VehicleModel model
    );

    MotionPrimitive makePrimitive(
        const VehicleState& start,
        double signed_distance,
        double steer,
        double sample_step = 0.05
    ) const;

    std::vector<MotionPrimitive> generate(
        const VehicleState& start,
        double length = 0.35,
        double sample_step = 0.05
    ) const;

private:

    VehicleModel model_;
};


// ========================================
// 6. 车辆轮廓碰撞检测
// ========================================

class CollisionChecker {

public:

    CollisionChecker(
        const HybridCostMap& map,
        VehicleModel model
    );

    bool inCollision(
        const VehicleState& state
    ) const;

    bool isMotionFree(
        const MotionPrimitive& primitive
    ) const;

private:

    const HybridCostMap& map_;

    VehicleModel model_;
};


// ========================================
// 7. Hybrid A* 规划参数
// ========================================

struct HybridOptions {

    int yaw_bins = 72;

    double primitive_length = 0.35;
    double sample_step = 0.05;

    double goal_position_tolerance = 0.20;

    double goal_yaw_tolerance =
        0.17453292519943295;

    double obstacle_weight = 2.0;

    double reverse_penalty = 0.35;
    double steering_penalty = 0.10;
    double switch_penalty = 0.35;

    std::size_t max_expansions = 300000;

    bool allow_reverse = true;
};


// ========================================
// 8. 路径点
// ========================================

struct HybridPathPoint {

    VehicleState state;

    int direction{};

    double steer{};
};


// ========================================
// 9. 规划状态
// ========================================

enum class HybridStatus {

    Success,

    InvalidStart,

    InvalidGoal,

    NoPath,

    ExpansionLimit,

    Cancelled
};


const char* hybridStatusName(
    HybridStatus status
);


// ========================================
// 10. 规划结果
// ========================================

struct HybridResult {

    HybridStatus status =
        HybridStatus::NoPath;

    std::vector<HybridPathPoint> path;

    std::size_t expanded = 0;

    double time_ms = 0;
    double length = 0;
    double objective = 0;

    double position_error = 0;
    double yaw_error = 0;
};


// ========================================
// 11. Hybrid A* 核心规划器
// ========================================

class HybridAStarPlanner {

public:

    HybridAStarPlanner(
        VehicleModel model = {},
        HybridOptions options = {}
    );

    HybridResult plan(
        const HybridCostMap& map,
        VehicleState start,
        VehicleState goal,
        std::function<bool()> cancelled = {}
    ) const;

private:

    VehicleModel model_;

    HybridOptions options_;
};

} // namespace robot_navigation

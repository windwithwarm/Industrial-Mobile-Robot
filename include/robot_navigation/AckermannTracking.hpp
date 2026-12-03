#include <functional>
#pragma once

#include "robot_navigation/HybridAStarPlanner.hpp"

#include <vector>

namespace robot_navigation {


// 控制器与仿真参数
struct TrackingOptions {

    double dt = 0.02;

    double lookahead = 0.35;

    double forward_speed = 0.45;
    double reverse_speed = 0.25;

    double acceleration = 0.6;
    double deceleration = 0.9;

    double initial_steer = 0.0;
    double steering_rate = 1.5;

    double position_tolerance = 0.10;
    double yaw_tolerance = 0.25;

    double timeout = 120.0;
};


// 单次仿真记录
struct TrackingSample {

    double time;

    VehicleState state;

    double velocity;
    double steer;
    double error;

    int gear;
};


// 控制实验结果
struct TrackingResult {

    const char* status = "TIMEOUT";

    std::vector<TrackingSample> samples;

    double rmse = 0;
    double max_error = 0;

    double position_error = 0;
    double yaw_error = 0;

    int gear_changes = 0;
};


// 阿克曼车辆闭环路径跟踪器
class AckermannTracker {

public:

    AckermannTracker(
        VehicleModel model = {},
        TrackingOptions options = {}
    );

    TrackingResult run(
    const HybridCostMap& map,
    const std::vector<HybridPathPoint>& path,
    VehicleState initial,
    std::function<bool(
        const TrackingSample&,
        std::size_t
    )> stop_request = {}
    ) const;

private:

    VehicleModel model_;

    TrackingOptions o_;
};

} // namespace robot_navigation

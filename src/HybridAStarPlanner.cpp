
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <cmath>
#include <stdexcept>

namespace robot_navigation {

namespace {

constexpr double PI = 3.14159265358979323846;

double normalizeAngle(double angle) {
    return std::remainder(angle, 2.0 * PI);
}

} // anonymous namespace


// ========================================
// 1. 车辆运动学模型
// ========================================

VehicleState VehicleModel::propagate(
    VehicleState state,
    double signed_distance,
    double steer
) const {

    const double curvature =
        std::tan(steer) / wheelbase;

    const double next_yaw =
        state.yaw + curvature * signed_distance;

    // 直线运动
    if (std::abs(curvature) < 1e-10) {

        state.x +=
            signed_distance * std::cos(state.yaw);

        state.y +=
            signed_distance * std::sin(state.yaw);

    } else {

        // 恒定曲率圆弧运动
        state.x +=
            (std::sin(next_yaw) -
             std::sin(state.yaw)) / curvature;

        state.y +=
            (std::cos(state.yaw) -
             std::cos(next_yaw)) / curvature;
    }

    state.yaw = normalizeAngle(next_yaw);

    return state;
}


// ========================================
// 2. 代价地图初始化
// ========================================

HybridCostMap::HybridCostMap(
    int w,
    int h,
    double res,
    double ox,
    double oy
)
    : width(w),
      height(h),
      resolution(res),
      origin_x(ox),
      origin_y(oy)
{
    if (w <= 0 ||
        h <= 0 ||
        !std::isfinite(res) ||
        res <= 0.0 ||
        !std::isfinite(ox) ||
        !std::isfinite(oy)) {

        throw std::invalid_argument(
            "Invalid costmap dimensions or origin"
        );
    }

    costs.assign(
        static_cast<std::size_t>(w) *
        static_cast<std::size_t>(h),
        0
    );
}


// ========================================
// 3. 世界坐标转换为栅格坐标
// ========================================

bool HybridCostMap::worldToCell(
    double x,
    double y,
    int& col,
    int& row
) const {

    const double cx =
        (x - origin_x) / resolution;

    const double cy =
        (y - origin_y) / resolution;

    if (!std::isfinite(cx) ||
        !std::isfinite(cy) ||
        cx < 0 ||
        cy < 0 ||
        cx >= width ||
        cy >= height) {

        return false;
    }

    col = static_cast<int>(cx);
    row = static_cast<int>(cy);

    return true;
}


// ========================================
// 4. 读取栅格代价
// ========================================

std::uint8_t HybridCostMap::at(
    int col,
    int row
) const {

    if (col < 0 ||
        row < 0 ||
        col >= width ||
        row >= height) {

        return 255;
    }

    return costs[
        static_cast<std::size_t>(row) * width + col
    ];
}


// ========================================
// 5. 设置栅格代价
// ========================================

void HybridCostMap::set(
    int col,
    int row,
    std::uint8_t cost
) {

    if (col < 0 ||
        row < 0 ||
        col >= width ||
        row >= height) {

        throw std::out_of_range(
            "Costmap cell out of range"
        );
    }

    costs[
        static_cast<std::size_t>(row) * width + col
    ] = cost;
}

} // namespace robot_navigation

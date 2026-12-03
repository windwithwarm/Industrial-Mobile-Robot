
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace robot_navigation {

namespace {

bool validState(const VehicleState& s) {
    return std::isfinite(s.x) &&
           std::isfinite(s.y) &&
           std::isfinite(s.yaw);
}


void validateModel(const VehicleModel& m) {

    if (!std::isfinite(m.wheelbase) ||
        m.wheelbase <= 0 ||

        !std::isfinite(m.max_steer) ||
        m.max_steer <= 0 ||
        m.max_steer >= 1.5707963267948966 ||

        !std::isfinite(m.front) ||
        m.front <= 0 ||

        !std::isfinite(m.rear) ||
        m.rear < 0 ||

        !std::isfinite(m.width) ||
        m.width <= 0) {

        throw std::invalid_argument(
            "Invalid vehicle model"
        );
    }
}

} // anonymous namespace


MotionPrimitiveGenerator::MotionPrimitiveGenerator(
    VehicleModel model
)
    : model_(model)
{
    validateModel(model_);
}


MotionPrimitive MotionPrimitiveGenerator::makePrimitive(
    const VehicleState& start,
    double signed_distance,
    double steer,
    double sample_step
) const {

    // 1. 检查输入参数
    if (!validState(start) ||

        !std::isfinite(signed_distance) ||
        signed_distance == 0.0 ||

        !std::isfinite(steer) ||
        std::abs(steer) > model_.max_steer ||

        !std::isfinite(sample_step) ||
        sample_step <= 0.0) {

        throw std::invalid_argument(
            "Invalid motion primitive"
        );
    }


    // 2. 计算采样步数
    const double required = std::ceil(
        std::abs(signed_distance) / sample_step
    );

    if (!std::isfinite(required) ||
        required > 100000) {

        throw std::invalid_argument(
            "Too many trajectory samples"
        );
    }

    const int steps = std::max(
        1,
        static_cast<int>(required)
    );


    // 3. 初始化运动基元
    MotionPrimitive primitive;

    primitive.steer = steer;
    primitive.signed_distance = signed_distance;

    primitive.samples.reserve(
        static_cast<std::size_t>(steps) + 1
    );

    // 保存初始位姿
    primitive.samples.push_back(start);


    // 4. 沿运动学轨迹进行采样
    for (int i = 1; i <= steps; ++i) {

        const double s =
            signed_distance *
            (static_cast<double>(i) / steps);

        primitive.samples.push_back(
            model_.propagate(start, s, steer)
        );
    }

    return primitive;
}


std::vector<MotionPrimitive>
MotionPrimitiveGenerator::generate(
    const VehicleState& start,
    double length,
    double sample_step
) const {

    if (!std::isfinite(length) ||
        length <= 0.0) {

        throw std::invalid_argument(
            "Primitive length must be positive"
        );
    }


    // 5种转向角
    const std::array<double, 5> steering{
        0.0,
        -model_.max_steer / 2,
         model_.max_steer / 2,
        -model_.max_steer,
         model_.max_steer
    };

    std::vector<MotionPrimitive> result;

    result.reserve(10);


    // 前进与倒车
    for (int direction : {1, -1}) {

        for (double steer : steering) {

            result.push_back(
                makePrimitive(
                    start,
                    direction * length,
                    steer,
                    sample_step
                )
            );
        }
    }

    return result;
}

CollisionChecker::CollisionChecker(
    const HybridCostMap& map,
    VehicleModel model
)
    : map_(map),
      model_(model)
{
    validateModel(model_);
}


bool CollisionChecker::inCollision(
    const VehicleState& state
) const {

    // 非法状态视为不安全
    if (!validState(state)) {
        return true;
    }


    // ==================================
    // 1. 计算车辆局部坐标轴
    // ==================================

    const double c = std::cos(state.yaw);
    const double s = std::sin(state.yaw);


    // 车辆长度和宽度的一半
    const double a =
        (model_.front + model_.rear) / 2.0;

    const double b =
        model_.width / 2.0;


    // 后轴中心到车身几何中心的偏移
    const double offset =
        (model_.front - model_.rear) / 2.0;

    const double cx = state.x + offset * c;
    const double cy = state.y + offset * s;


    // ==================================
    // 2. 计算 AABB 包围盒
    // ==================================

    const double ex =
        a * std::abs(c) +
        b * std::abs(s);

    const double ey =
        a * std::abs(s) +
        b * std::abs(c);

    const double min_x = cx - ex;
    const double max_x = cx + ex;

    const double min_y = cy - ey;
    const double max_y = cy + ey;


    // ==================================
    // 3. 检查地图边界
    // ==================================

    const double ox = map_.origin_x;
    const double oy = map_.origin_y;
    const double r = map_.resolution;

    if (min_x <= ox ||
        min_y <= oy ||
        max_x >= ox + map_.width * r ||
        max_y >= oy + map_.height * r) {

        return true;
    }


    // ==================================
    // 4. 获取车身附近的候选栅格
    // ==================================

    const int col0 = std::max(
        0,
        static_cast<int>(
            std::floor((min_x - ox) / r)
        ) - 1
    );

    const int row0 = std::max(
        0,
        static_cast<int>(
            std::floor((min_y - oy) / r)
        ) - 1
    );

    const int col1 = std::min(
        map_.width - 1,
        static_cast<int>(
            std::floor((max_x - ox) / r)
        )
    );

    const int row1 = std::min(
        map_.height - 1,
        static_cast<int>(
            std::floor((max_y - oy) / r)
        )
    );


    // ==================================
    // 5. SAT 精确检测
    // ==================================

    // 障碍物栅格的半边长
    const double h = r / 2.0;

    // 栅格在车辆局部轴上的投影半径
    const double cell_projection =
        h * (std::abs(c) + std::abs(s));

    constexpr double eps = 1e-10;


    for (int row = row0; row <= row1; ++row) {

        for (int col = col0; col <= col1; ++col) {

            // 254: 致命障碍
            // 255: 未知区域
            if (map_.at(col, row) < 254) {
                continue;
            }


            // 栅格中心相对于车身中心的位移
            const double dx =
                ox + (col + 0.5) * r - cx;

            const double dy =
                oy + (row + 0.5) * r - cy;


            // 四个候选分离轴
            if (
                // 地图 x 轴
                std::abs(dx) >
                    ex + h + eps ||

                // 地图 y 轴
                std::abs(dy) >
                    ey + h + eps ||

                // 车辆纵向轴 u
                std::abs(dx * c + dy * s) >
                    a + cell_projection + eps ||

                // 车辆横向轴 v
                std::abs(-dx * s + dy * c) >
                    b + cell_projection + eps
            ) {

                // 存在分离轴，不碰撞
                continue;
            }


            // 四个轴均未分离，发生碰撞
            return true;
        }
    }

    return false;
}


bool CollisionChecker::isMotionFree(
    const MotionPrimitive& primitive
) const {

    // 空轨迹或缺少有效采样点
    if (primitive.samples.size() < 2) {
        return false;
    }

    // 检查运动过程中的全部采样位姿
    for (const auto& state : primitive.samples) {

        if (inCollision(state)) {
            return false;
        }
    }

    return true;
}

} // namespace robot_navigation


#pragma once

#include "robot_navigation/HybridAStarPlanner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>
#include <functional>

namespace robot_navigation {

class ObstacleGuide {

public:

    ObstacleGuide(
        const HybridCostMap& map,
        VehicleState goal,
        double tolerance,
        double risk_weight,
        const std::function<bool()>& cancelled = {}
    )
        : map_(map),
          dist_(
              map.costs.size(),
              std::numeric_limits<double>::infinity()
          )
    {
        using Item =
            std::pair<double, std::size_t>;

        std::priority_queue<
            Item,
            std::vector<Item>,
            std::greater<Item>
        > open;

        const double r = map.resolution;


        // 1. 将目标容差区域作为多源搜索起点
        for (int y = 0; y < map.height; ++y) {

            if (cancelled && cancelled()) {
                return;
            }

            for (int x = 0; x < map.width; ++x) {

                if (map.at(x, y) >= 254) {
                    continue;
                }

                const double dx = std::max(
                    0.0,
                    std::abs(
                        map.origin_x
                        + (x + 0.5) * r
                        - goal.x
                    ) - r / 2
                );

                const double dy = std::max(
                    0.0,
                    std::abs(
                        map.origin_y
                        + (y + 0.5) * r
                        - goal.y
                    ) - r / 2
                );

                if (std::hypot(dx, dy) <= tolerance) {

                    const auto i = index(x, y);

                    dist_[i] = 0.0;

                    open.emplace(0.0, i);
                }
            }
        }


        // 2. 反向运行二维 Dijkstra
        while (!open.empty()) {

            if (cancelled && cancelled()) {
                return;
            }

            auto [d, i] = open.top();

            open.pop();

            // 跳过旧记录
            if (d > dist_[i]) {
                continue;
            }

            const int x =
                static_cast<int>(i % map.width);

            const int y =
                static_cast<int>(i / map.width);


            // 3. 八邻域扩展
            for (int dy = -1; dy <= 1; ++dy) {

                for (int dx = -1; dx <= 1; ++dx) {

                    if (dx == 0 && dy == 0) {
                        continue;
                    }

                    const int nx = x + dx;
                    const int ny = y + dy;

                    // 地图外部、物理障碍、未知区域
                    if (map.at(nx, ny) >= 254) {
                        continue;
                    }


                    // 水平、垂直与对角移动距离
                    const double step = r * (
                        (dx && dy)
                        ? 1.4142135623730951
                        : 1.0
                    );


                    // 4. 结合障碍物风险
                    const double risk = (

                        static_cast<double>(
                            map.at(x, y)
                        )

                        + map.at(nx, ny)

                    ) / (2.0 * 253.0);


                    const double nd = d + step * (
                        1.0 + risk_weight * risk
                    );

                    const auto j = index(nx, ny);


                    // 5. 松弛操作
                    if (nd < dist_[j]) {

                        dist_[j] = nd;

                        open.emplace(nd, j);
                    }
                }
            }
        }

        ready_ = true;
    }


    // 查询某个连续位姿的二维启发值
    double at(const VehicleState& s) const {

        int x;
        int y;

        if (
            !ready_ ||
            !map_.worldToCell(s.x, s.y, x, y)
        ) {

            return
                std::numeric_limits<double>::infinity();
        }

        return dist_[index(x, y)];
    }


    bool ready() const {
        return ready_;
    }


private:

    std::size_t index(int x, int y) const {

        return
            static_cast<std::size_t>(y)
            * map_.width + x;
    }

    const HybridCostMap& map_;

    std::vector<double> dist_;

    bool ready_ = false;
};


class FastCollisionChecker {

public:

    FastCollisionChecker(
        const HybridCostMap& map,
        VehicleModel model
    )
        : map_(map),
          model_(model),
          exact_(map, model),

          stride_(
              static_cast<std::size_t>(map.width) + 1
          ),

          prefix_(
              stride_ * (
                  static_cast<std::size_t>(map.height) + 1
              ),
              0
          )
    {

        // 1. 构建障碍物二维前缀和
        for (int y = 0; y < map.height; ++y) {

            std::size_t row_sum = 0;

            for (int x = 0; x < map.width; ++x) {

                row_sum +=
                    map.at(x, y) >= 254 ? 1 : 0;

                prefix_[idx(x + 1, y + 1)] =

                    prefix_[idx(x + 1, y)]

                    + row_sum;
            }
        }
    }


    bool inCollision(
        const VehicleState& s
    ) const {

        if (
            !std::isfinite(s.x) ||
            !std::isfinite(s.y) ||
            !std::isfinite(s.yaw)
        ) {

            return true;
        }


        // 2. 计算车辆 AABB
        const double c = std::cos(s.yaw);
        const double t = std::sin(s.yaw);

        const double a =
            (model_.front + model_.rear) / 2.0;

        const double b =
            model_.width / 2.0;

        const double offset =
            (model_.front - model_.rear) / 2.0;

        const double cx = s.x + offset * c;
        const double cy = s.y + offset * t;

        const double ex =
            a * std::abs(c) + b * std::abs(t);

        const double ey =
            a * std::abs(t) + b * std::abs(c);

        const double r = map_.resolution;

        const double ox = map_.origin_x;
        const double oy = map_.origin_y;


        // 3. 地图边界检查
        if (
            cx - ex <= ox ||
            cy - ey <= oy ||

            cx + ex >= ox + map_.width * r ||

            cy + ey >= oy + map_.height * r
        ) {

            return true;
        }


        // 4. 将 AABB 转换为栅格范围
        // 额外保留一个栅格作为保守查询边界

        const int x0 = std::max(
            0,
            static_cast<int>(
                std::floor((cx - ex - ox) / r)
            ) - 1
        );

        const int y0 = std::max(
            0,
            static_cast<int>(
                std::floor((cy - ey - oy) / r)
            ) - 1
        );

        const int x1 = std::min(
            map_.width - 1,
            static_cast<int>(
                std::floor((cx + ex - ox) / r)
            ) + 1
        );

        const int y1 = std::min(
            map_.height - 1,
            static_cast<int>(
                std::floor((cy + ey - oy) / r)
            ) + 1
        );


        // 5. O(1) 查询矩形障碍物数量
        const auto right =

            prefix_[idx(x1 + 1, y1 + 1)]

            - prefix_[idx(x1 + 1, y0)];


        const auto left =

            prefix_[idx(x0, y1 + 1)]

            - prefix_[idx(x0, y0)];


        if (right == left) {

            // AABB 中没有任何致命障碍或未知栅格
            return false;
        }


        // 6. 存在潜在碰撞，调用原有 SAT 精检测
        return exact_.inCollision(s);
    }


    bool isMotionFree(
        const MotionPrimitive& p
    ) const {

        if (p.samples.size() < 2) {
            return false;
        }

        for (const auto& s : p.samples) {

            if (inCollision(s)) {
                return false;
            }
        }

        return true;
    }


private:

    std::size_t idx(int x, int y) const {

        return
            static_cast<std::size_t>(y)
            * stride_ + x;
    }

    const HybridCostMap& map_;

    VehicleModel model_;

    CollisionChecker exact_;

    std::size_t stride_;

    std::vector<std::size_t> prefix_;
};

} // namespace robot_navigation

#include "robot_navigation/HybridAcceleration.hpp"
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace robot_navigation {

namespace {

constexpr double PI =
    3.14159265358979323846;

constexpr std::size_t NONE =
    std::numeric_limits<std::size_t>::max();


double wrap(double angle) {

    return std::remainder(
        angle, 2.0 * PI
    );
}


// 离散状态索引
struct Key {

    int col;
    int row;
    int yaw;
    int direction;

    bool operator==(const Key& b) const {

        return col == b.col &&
               row == b.row &&
               yaw == b.yaw &&
               direction == b.direction;
    }
};


// 自定义哈希函数
struct KeyHash {

    std::size_t operator()(
        const Key& k
    ) const {

        std::size_t h = 0;

        for (int v : {
            k.col,
            k.row,
            k.yaw,
            k.direction
        }) {

            h ^= std::hash<int>{}(v)
                + 0x9e3779b9U
                + (h << 6)
                + (h >> 2);
        }

        return h;
    }
};


// 搜索节点
struct Node {

    VehicleState state;

    Key key;

    double g;

    std::size_t parent;

    int direction;

    double steer;
};


// 优先队列元素
struct QueueItem {

    double f;
    double h;

    std::size_t index;
};


// 小顶堆
struct Compare {

    bool operator()(
        const QueueItem& a,
        const QueueItem& b
    ) const {

        if (a.f != b.f) {
            return a.f > b.f;
        }

        if (a.h != b.h) {
            return a.h > b.h;
        }

        return a.index > b.index;
    }
};

} // anonymous namespace


const char* hybridStatusName(
    HybridStatus s
) {

    switch (s) {

        case HybridStatus::Success:
            return "SUCCESS";

        case HybridStatus::InvalidStart:
            return "INVALID_START";

        case HybridStatus::InvalidGoal:
            return "INVALID_GOAL";

        case HybridStatus::NoPath:
            return "NO_PATH";

        case HybridStatus::ExpansionLimit:
            return "EXPANSION_LIMIT";

        case HybridStatus::Cancelled:
            return "CANCELLED";
    }

    return "UNKNOWN";
}


HybridAStarPlanner::HybridAStarPlanner(
    VehicleModel model,
    HybridOptions options
)
    : model_(model),
      options_(options)
{
    // 复用上一轮的车辆参数检查
    MotionPrimitiveGenerator validator(model_);

    auto positive = [](double v) {

        return std::isfinite(v) && v > 0;
    };

    auto nonnegative = [](double v) {

        return std::isfinite(v) && v >= 0;
    };

    const auto& o = options_;

    if (
        o.yaw_bins < 4 ||

        !positive(o.primitive_length) ||

        !positive(o.sample_step) ||

        !positive(o.goal_position_tolerance) ||

        !positive(o.goal_yaw_tolerance) ||

        o.goal_yaw_tolerance > PI ||

        !nonnegative(o.obstacle_weight) ||

        !nonnegative(o.reverse_penalty) ||

        !nonnegative(o.steering_penalty) ||

        !nonnegative(o.switch_penalty) ||

        o.max_expansions == 0
    ) {

        throw std::invalid_argument(
            "Invalid Hybrid A* options"
        );
    }
}


HybridResult HybridAStarPlanner::plan(
    const HybridCostMap& map,
    VehicleState start,
    VehicleState goal,
    std::function<bool()> cancelled
) const {

    const auto begin =
        std::chrono::steady_clock::now();

    HybridResult out;


    // 统一记录结果和规划耗时
    auto finish = [&](HybridStatus status) {

        out.status = status;

        out.time_ms =
            std::chrono::duration<
                double,
                std::milli
            >(
                std::chrono::steady_clock::now()
                - begin
            ).count();

        return out;
    };


    const auto& o = options_;

    const CollisionChecker checker(
        map, model_
    );

    const MotionPrimitiveGenerator generator(
        model_
    );


    // 1. 起终点合法性检查
    if (checker.inCollision(start)) {

        return finish(
            HybridStatus::InvalidStart
        );
    }

    if (checker.inCollision(goal)) {

        return finish(
            HybridStatus::InvalidGoal
        );
    }


    start.yaw = wrap(start.yaw);
    goal.yaw = wrap(goal.yaw);


    // 采样间距不超过半个栅格
    const double sample_step = std::min(
        o.sample_step,
        map.resolution / 2.0
    );


    // 2. 连续状态转换为离散索引
    auto makeKey = [&](
        const VehicleState& s,
        int direction
    ) {

        int col;
        int row;

        if (!map.worldToCell(
            s.x, s.y, col, row
        )) {

            throw std::logic_error(
                "State outside map"
            );
        }

        // 转换到 [0, 2PI)
        const double angle = std::fmod(
            wrap(s.yaw) + 2.0 * PI,
            2.0 * PI
        );

        const int bin =
            static_cast<int>(
                std::floor(
                    angle / (2.0 * PI)
                    * o.yaw_bins + 0.5
                )
            ) % o.yaw_bins;

        return Key{
            col,
            row,
            bin,
            direction
        };
    };


    // 3. 目标位置误差
    auto positionError = [&](
        const VehicleState& s
    ) {

        return std::hypot(
            s.x - goal.x,
            s.y - goal.y
        );
    };


    // 4. 目标角度误差
    auto yawError = [&](
        const VehicleState& s
    ) {

        return std::abs(
            wrap(s.yaw - goal.yaw)
        );
    };


    // 最小转弯半径
    const double min_radius =
        model_.wheelbase /
        std::tan(model_.max_steer);


    
    



    // 构建快速碰撞检测器
    const FastCollisionChecker fast_checker(
        map,
        model_
    );

    // 构建障碍物与风险感知启发场
    const ObstacleGuide guide(
        map,
        goal,
        o.goal_position_tolerance,
        o.obstacle_weight,
        cancelled
    );

    if (!guide.ready()) {

        return finish(
            HybridStatus::Cancelled
        );
    }    
    // 5. 启发函数
    
    auto heuristic = [&](
        const VehicleState& s
    ) {

        // 1. 几何位置距离下界
        const double hp = std::max(
            0.0,
            positionError(s)
                - o.goal_position_tolerance
        );


        // 2. 车辆朝向距离下界
        const double ha =

            min_radius * std::max(

                0.0,

                yawError(s)
                    - o.goal_yaw_tolerance
            );


        const double base = std::max(hp, ha);


        // 3. 二维障碍物感知启发值
        const double obstacle = guide.at(s);


        // 4. 融合启发值
        return std::isfinite(obstacle)

            ? std::max(base, obstacle)

            : base;
    };



    // 6. 目标到达条件
    auto reached = [&](
        const VehicleState& s
    ) {

        return
            positionError(s)
                <= o.goal_position_tolerance

            &&

            yawError(s)
                <= o.goal_yaw_tolerance;
    };


    // 7. 搜索容器
    std::vector<Node> nodes;

    std::unordered_map<
        Key,
        std::size_t,
        KeyHash
    > best;

    std::priority_queue<
        QueueItem,
        std::vector<QueueItem>,
        Compare
    > open;


    // 8. 初始化起点
    const Key start_key =
        makeKey(start, 0);

    nodes.push_back({
        start,
        start_key,
        0.0,
        NONE,
        0,
        0.0
    });

    best[start_key] = 0;

    open.push({
        heuristic(start),
        heuristic(start),
        0
    });


    // ==================================
    // Hybrid A* 搜索主循环
    // ==================================

    while (!open.empty()) {


        // 1. 检查规划取消请求
        if (cancelled && cancelled()) {

            return finish(
                HybridStatus::Cancelled
            );
        }


        // 2. 取出综合代价最小的节点
        const std::size_t index =
            open.top().index;

        open.pop();


        // 使用值拷贝，避免vector扩容
        // 导致节点引用失效
        const Node current = nodes[index];


        // 3. 跳过已经被更优节点替换的记录
        if (best.at(current.key) != index) {

            continue;
        }


        // 4. 判断是否到达目标
        if (reached(current.state)) {


            // 根据父节点索引恢复节点链
            std::vector<std::size_t> chain;

            for (
                std::size_t i = index;
                i != NONE;
                i = nodes[i].parent
            ) {

                chain.push_back(i);
            }


            // 从 Goal->Start 转为 Start->Goal
            std::reverse(
                chain.begin(),
                chain.end()
            );


            out.path.push_back({
                start,
                0,
                0.0
            });


            // 根据父节点和控制输入
            // 重新生成完整运动基元
            for (
                std::size_t j = 1;
                j < chain.size();
                ++j
            ) {

                const Node& child =
                    nodes[chain[j]];

                const Node& parent =
                    nodes[chain[j - 1]];


                const auto primitive =
                    generator.makePrimitive(

                        parent.state,

                        child.direction
                            * o.primitive_length,

                        child.steer,

                        sample_step
                    );


                // 跳过重复的起始点
                for (
                    std::size_t i = 1;
                    i < primitive.samples.size();
                    ++i
                ) {

                    out.path.push_back({

                        primitive.samples[i],

                        child.direction,

                        child.steer
                    });
                }
            }


            // 记录规划结果
            out.length =
                (chain.size() - 1)
                * o.primitive_length;

            out.objective = current.g;

            out.position_error =
                positionError(current.state);

            out.yaw_error =
                yawError(current.state);


            return finish(
                HybridStatus::Success
            );
        }


        // 5. 搜索资源限制
        if (
            out.expanded
                >= o.max_expansions
        ) {

            return finish(
                HybridStatus::ExpansionLimit
            );
        }

        ++out.expanded;


        // 6. 生成候选运动基元
        const auto candidates =
            generator.generate(

                current.state,

                o.primitive_length,

                sample_step
            );

        // 7. 遍历候选运动
        for (const auto& p : candidates) {


            const int direction =
                p.signed_distance > 0
                ? 1 : -1;


            // 禁止倒车模式
            if (
                direction < 0 &&
                !o.allow_reverse
            ) {

                continue;
            }


            // 8. 整段轨迹碰撞检测
            if (!fast_checker.isMotionFree(p)) {

                continue;
            }


            const auto& next =
                p.samples.back();

            const Key k =
                makeKey(next, direction);


            // ==================================
            // 9. 计算障碍物风险累计代价
            // ==================================

            const double ds =
                std::abs(p.signed_distance)
                / (p.samples.size() - 1);

            double risk = 0.0;


            for (
                std::size_t i = 1;
                i < p.samples.size();
                ++i
            ) {

                int col;
                int row;

                if (!map.worldToCell(

                    p.samples[i].x,

                    p.samples[i].y,

                    col,

                    row

                )) {

                    throw std::logic_error(
                        "Sample outside map"
                    );
                }


                const double cell_cost =
                    static_cast<double>(
                        map.at(col, row)
                    );


                risk +=
                    ds * cell_cost / 253.0;
            }


            // ==================================
            // 10. 五项代价函数
            // ==================================

            const double length =
                std::abs(p.signed_distance);


            // 行驶距离代价
            const double distance_cost =
                length;


            // 障碍物风险代价
            const double obstacle_cost =
                o.obstacle_weight * risk;


            // 倒车惩罚
            const double reverse_cost =
                direction < 0
                ? o.reverse_penalty * length
                : 0.0;


            // 转向惩罚
            const double steering_cost =

                o.steering_penalty

                * length

                * std::abs(p.steer)

                / model_.max_steer;


            // 前进与倒车切换惩罚
            const double switch_cost =

                current.direction != 0 &&
                current.direction != direction

                ? o.switch_penalty

                : 0.0;


            // 累计路径代价
            const double g =

                current.g

                + distance_cost

                + obstacle_cost

                + reverse_cost

                + steering_cost

                + switch_cost;


            // ==================================
            // 11. 状态去重
            // ==================================

            auto it = best.find(k);


            // 已经存在更优或等价的状态
            if (

                it != best.end()

                &&

                nodes[it->second].g
                    <= g + 1e-10

            ) {

                continue;
            }


            // ==================================
            // 12. 保存新节点
            // ==================================

            const std::size_t child =
                nodes.size();


            nodes.push_back({

                next,

                k,

                g,

                index,

                direction,

                p.steer
            });


            // 更新该离散状态的最佳节点
            best[k] = child;


            // 13. 计算综合代价
            const double h =
                heuristic(next);


            open.push({

                g + h,

                h,

                child
            });
        }
    }


    // Open Set为空，未找到可行路径
    return finish(
        HybridStatus::NoPath
    );
}

} // namespace robot_navigation


#include "robot_navigation/AckermannTracking.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_navigation {

namespace {

constexpr double PI =
    3.14159265358979323846;


double distance(VehicleState a, VehicleState b) {

    return std::hypot(a.x - b.x, a.y - b.y);
}


double angleError(double a, double b) {

    return std::abs(
        std::remainder(a - b, 2 * PI)
    );
}


// 将当前值逐渐逼近期望值
double approach(
    double value,
    double target,
    double step
) {

    return value + std::clamp(
        target - value,
        -step,
        step
    );
}


// 相同运动方向的连续路径段
struct Segment {

    std::size_t first;
    std::size_t last;

    int gear;
};

} // anonymous namespace


AckermannTracker::AckermannTracker(
    VehicleModel model,
    TrackingOptions options
)
    : model_(model),
      o_(options)
{
    for (double v : {
        o_.dt,
        o_.lookahead,
        o_.forward_speed,
        o_.reverse_speed,
        o_.acceleration,
        o_.deceleration,
        o_.steering_rate,
        o_.position_tolerance,
        o_.yaw_tolerance,
        o_.timeout
    }) {

        if (!std::isfinite(v) || v <= 0) {

            throw std::invalid_argument(
                "Invalid tracking options"
            );
        }
    }
}


TrackingResult AckermannTracker::run(
    const HybridCostMap& map,
    const std::vector<HybridPathPoint>& path,
    VehicleState state,
    std::function<bool(
        const TrackingSample&,
        std::size_t
    )> stop_request
) const {

    const CollisionChecker checker(map, model_);

    TrackingResult result;

    if (path.size() < 2) {

        throw std::invalid_argument(
            "Path requires at least two points"
        );
    }


    // =====================================
    // 1. 计算路径累计弧长，并按挡位分段
    // =====================================

    std::vector<double> arc(path.size(), 0);

    std::vector<Segment> segments;

    for (std::size_t i = 1; i < path.size(); ++i) {

        const int gear = path[i].direction;

        const double d = distance(
            path[i - 1].state,
            path[i].state
        );

        if ((gear != 1 && gear != -1) ||
            !std::isfinite(d) ||
            d <= 1e-10 ||
            !std::isfinite(path[i].state.yaw)) {

            throw std::invalid_argument(
                "Invalid path edge"
            );
        }

        arc[i] = arc[i - 1] + d;

        if (segments.empty() ||
            segments.back().gear != gear) {

            segments.push_back({
                i - 1, i, gear
            });

        } else {

            segments.back().last = i;
        }
    }


    // =====================================
    // 2. 初始化车辆和控制器状态
    // =====================================

    std::size_t si = 0;

    double progress = 0;
    double v = 0;
    double steer = o_.initial_steer;

    if (!std::isfinite(steer) ||
        std::abs(steer) > model_.max_steer) {

        throw std::invalid_argument(
            "Invalid initial steering angle"
        );
    }
    double t = 0;
    double sum2 = 0;

    bool braking = false;
    bool external_stop = false;


    auto finish = [&](const char* status) {

        result.status = status;

        result.position_error =
            distance(state, path.back().state);

        result.yaw_error =
            angleError(
                state.yaw,
                path.back().state.yaw
            );

        if (!result.samples.empty()) {

            result.rmse = std::sqrt(
                sum2 / result.samples.size()
            );
        }

        return result;
    };


    if (checker.inCollision(state)) {

        return finish("INVALID_START");
    }


    // =====================================
    // 3. 闭环控制主循环
    // =====================================

    while (t < o_.timeout) {

        const auto seg = segments[si];


        // ---------------------------------
        // 3.1 将车辆位置投影到当前路径段
        // ---------------------------------

        double best = 1e100;

        double projected = progress;

        auto it = std::upper_bound(

            arc.begin() + seg.first,

            arc.begin() + seg.last + 1,

            progress
        );

        std::size_t first = std::max(

            seg.first,

            static_cast<std::size_t>(
                it - arc.begin() - 1
            )
        );

        if (first >= seg.last) {

            first = seg.last - 1;
        }


        for (std::size_t j = first;

             j < seg.last &&
             arc[j] <= progress + 2 * o_.lookahead;

             ++j) {

            const auto a = path[j].state;
            const auto b = path[j + 1].state;

            const double dx = b.x - a.x;
            const double dy = b.y - a.y;

            const double d2 = dx * dx + dy * dy;

            const double u = std::clamp(

                ((state.x - a.x) * dx +
                 (state.y - a.y) * dy) / d2,

                0.0, 1.0
            );

            const double d = std::hypot(

                state.x - a.x - u * dx,

                state.y - a.y - u * dy
            );

            if (d < best) {

                best = d;

                projected = arc[j] +
                    u * (arc[j + 1] - arc[j]);
            }
        }


        // 路径进度只能向前推进
        progress = std::max(progress, projected);


        // ---------------------------------
        // 3.2 记录路径跟踪误差
        // ---------------------------------

        sum2 += best * best;

        result.max_error =
            std::max(result.max_error, best);

        result.samples.push_back({

            t,

            state,

            v,

            steer,

            best,

            seg.gear
        });

        // 外部停车请求一旦触发，必须完成停车
        if (stop_request) {

            const bool requested =
                stop_request(
                    result.samples.back(),
                    first
                );

            external_stop =
                external_stop || requested;
        }

        if (external_stop &&
            std::abs(v) < 1e-8) {

            return finish("STOPPED");
        }

        // ---------------------------------
        // 3.3 换向点与终点停车判断
        // ---------------------------------

        const double remaining = std::max(

            0.0,

            arc[seg.last] - progress
        );

        const auto end = path[seg.last].state;

        const double end_error =
            distance(state, end);


        if (remaining <= 0.12 &&

            end_error <=
                o_.position_tolerance * 0.65) {

            braking = true;
        }


        // 必须停车后才能切换挡位
        if (!external_stop && braking && std::abs(v) < 1e-8) {

            if (end_error > o_.position_tolerance ||

                angleError(state.yaw, end.yaw)
                    > o_.yaw_tolerance) {

                return finish("ENDPOINT_MISSED");
            }


            // 最后一段完成
            if (si + 1 == segments.size()) {

                return finish("SUCCESS");
            }


            // 切换到下一运动方向
            ++si;
            ++result.gear_changes;

            progress = arc[segments[si].first];

            braking = false;

            continue;
        }


        // 已越过路径进度终点，但位置仍不满足要求
        if (!external_stop && 
            !braking &&
            remaining < 1e-6 &&
            end_error > o_.position_tolerance) {

            return finish("ENDPOINT_MISSED");
        }


        // ---------------------------------
        // 3.4 计算前视目标点
        // ---------------------------------

        const double target_s = std::min(

            arc[seg.last],

            progress + o_.lookahead
        );


        auto jt = std::lower_bound(

            arc.begin() + seg.first + 1,

            arc.begin() + seg.last + 1,

            target_s
        );

        std::size_t j =
            static_cast<std::size_t>(
                jt - arc.begin()
            );

        if (j > seg.last) {

            j = seg.last;
        }


        // 在相邻路径点之间插值
        const double u = std::clamp(

            (target_s - arc[j - 1]) /

            (arc[j] - arc[j - 1]),

            0.0, 1.0
        );

        const auto a = path[j - 1].state;
        const auto b = path[j].state;

        const double dx =
            a.x + u * (b.x - a.x) - state.x;

        const double dy =
            a.y + u * (b.y - a.y) - state.y;


        // ---------------------------------
        // 3.5 Pure Pursuit 转向控制
        // ---------------------------------

        const double local_y =

            -std::sin(state.yaw) * dx

            + std::cos(state.yaw) * dy;


        const double d2 = dx * dx + dy * dy;


        double desired_steer =

            d2 > 1e-10

            ? std::atan(
                model_.wheelbase * 2 * local_y / d2
              )

            : steer;


        // 最大转向角约束
        desired_steer = std::clamp(

            desired_steer,

            -model_.max_steer,

             model_.max_steer
        );


        // 转向角变化速度约束
        const double next_steer = approach(
            steer,
            external_stop ? steer : desired_steer,
            o_.steering_rate * o_.dt
        );


        // ---------------------------------
        // 3.6 速度规划与加减速约束
        // ---------------------------------

        const double cap =

            seg.gear > 0

            ? o_.forward_speed

            : o_.reverse_speed;


        const double desired_speed =

            (braking || external_stop) ? 0.0 :

            std::min(

                cap,

                std::max(

                    0.04,

                    std::sqrt(

                        2 * o_.deceleration *

                        std::max(0.0, remaining - 0.03)
                    )
                )
            );


        const double rate =

            desired_speed < std::abs(v)

            ? o_.deceleration

            : o_.acceleration;


        const double next_v = seg.gear * approach(

            std::abs(v),

            desired_speed,

            rate * o_.dt
        );


        // ---------------------------------
        // 3.7 车辆运动预测
        // ---------------------------------

        const double ds =
            (v + next_v) * 0.5 * o_.dt;

        const double mid_steer =
            (steer + next_steer) * 0.5;


        // 检查下一控制周期的运动轨迹
        const int n = std::max(

            1,

            static_cast<int>(

                std::ceil(

                    std::abs(ds) /

                    std::min(0.02, map.resolution / 2)
                )
            )
        );


        for (int k = 1; k <= n; ++k) {

            const auto predicted =
                model_.propagate(

                    state,

                    ds * k / n,

                    mid_steer
                );

            if (checker.inCollision(predicted)) {

                return finish("COLLISION_PREDICTED");
            }
        }


        // ---------------------------------
        // 3.8 更新车辆状态，进入下一控制周期
        // ---------------------------------

        state = model_.propagate(

            state,

            ds,

            mid_steer
        );

        v = next_v;

        steer = next_steer;

        t += o_.dt;
    }


    return finish("TIMEOUT");
}

} // namespace robot_navigation

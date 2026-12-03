
#include "robot_navigation/HybridAcceleration.hpp"

#include <cassert>
#include <iostream>
#include <random>

using namespace robot_navigation;

int main() {

    HybridCostMap map(
        140, 100, 0.1
    );

    VehicleModel model;


    // 1. 构造物理障碍物
    for (int y = 30; y < 60; ++y) {

        for (int x = 50; x < 80; ++x) {

            map.set(x, y, 254);
        }
    }


    // 未知区域
    map.set(30, 80, 255);

    // 内切膨胀区，不作为实体障碍
    map.set(35, 80, 253);


    // 2. 构造两种碰撞检测器
    const CollisionChecker exact(
        map, model
    );

    const FastCollisionChecker fast(
        map, model
    );


    // 3. 固定随机种子，保证实验可复现
    std::mt19937 rng(42);

    std::uniform_real_distribution<double>
        x_dist(-0.2, 14.2);

    std::uniform_real_distribution<double>
        y_dist(-0.2, 10.2);

    std::uniform_real_distribution<double>
        yaw_dist(-3.14159265, 3.14159265);


    // 4. 比较两种方法的判定结果
    constexpr int samples = 20000;

    for (int i = 0; i < samples; ++i) {

        const VehicleState s{

            x_dist(rng),

            y_dist(rng),

            yaw_dist(rng)
        };

        assert(
            exact.inCollision(s)
                == fast.inCollision(s)
        );
    }

    std::cout
        << "[PASS] "
        << samples
        << " collision equivalence tests\n";


    // 5. 验证障碍物启发函数
    const VehicleState start{
        2.0, 4.5, 0.0
    };

    const VehicleState goal{
        11.0, 4.5, 0.0
    };

    const ObstacleGuide guide(
        map,
        goal,
        0.20,
        0.0
    );

    assert(guide.ready());

    assert(guide.at(goal) == 0.0);

    const double obstacle_distance =
        guide.at(start);

    assert(std::isfinite(obstacle_distance));

    assert(obstacle_distance > 9.0);

    std::cout

        << "[PASS] Obstacle heuristic: "

        << obstacle_distance

        << " m\n";


    std::cout
        << "\nALL ACCELERATION TESTS PASSED\n";

    return 0;
}

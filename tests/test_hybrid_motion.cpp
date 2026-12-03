
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace robot_navigation;


int main() {

    const VehicleModel model;

    const MotionPrimitiveGenerator generator(model);

    HybridCostMap map(100, 80, 0.1);

    const CollisionChecker checker(map, model);

    const VehicleState start{
        3.0, 3.0, 0.0
    };


    // ==================================
    // Test 1: 运动基元数量与采样间距
    // ==================================

    const auto candidates =
        generator.generate(start);

    assert(candidates.size() == 10);

    int forward = 0;
    int reverse = 0;

    for (const auto& p : candidates) {

        if (p.signed_distance > 0) {
            ++forward;
        } else {
            ++reverse;
        }

        assert(p.samples.size() >= 2);

        assert(
            std::abs(p.steer) <= model.max_steer
        );

        assert(
            std::hypot(
                p.samples.front().x - start.x,
                p.samples.front().y - start.y
            ) < 1e-9
        );


        // 检查相邻采样点间距
        for (std::size_t i = 1;
             i < p.samples.size(); ++i) {

            const double dx =
                p.samples[i].x -
                p.samples[i - 1].x;

            const double dy =
                p.samples[i].y -
                p.samples[i - 1].y;

            assert(
                std::hypot(dx, dy) <= 0.05 + 1e-9
            );
        }

        // 空地图中应当全部安全
        assert(checker.isMotionFree(p));
    }

    assert(forward == 5 && reverse == 5);

    std::cout
        << "[PASS] 10 primitives and sampling\n";


    // ==================================
    // Test 2: 参考点安全，但车身碰撞
    // ==================================

    map.set(36, 30, 254);

    assert(map.at(30, 30) == 0);

    assert(checker.inCollision(start));

    std::cout
        << "[PASS] Footprint collision with free reference point\n";


    // ==================================
    // Test 3: 朝向变化与 SAT 精检测
    // ==================================

    constexpr double PI =
        3.14159265358979323846;

    // 车辆旋转90度后避开障碍物
    assert(!checker.inCollision({
        3.0, 3.0, PI / 2
    }));


    // 障碍物位于AABB中，但没有接触OBB
    map.set(36, 30, 0);

    map.set(35, 28, 254);

    assert(!checker.inCollision({
        3.0, 3.0, PI / 4
    }));

    map.set(35, 28, 0);

    std::cout
        << "[PASS] Orientation and SAT rejection\n";


    // ==================================
    // Test 4: 车辆轮廓越过地图边界
    // ==================================

    assert(checker.inCollision({
        0.1, 3.0, 0.0
    }));

    std::cout
        << "[PASS] Map boundary\n";


    // ==================================
    // Test 5: 未知区域与膨胀代价
    // ==================================

    map.set(36, 30, 255);

    assert(checker.inCollision(start));

    map.set(36, 30, 253);

    assert(!checker.inCollision(start));

    map.set(36, 30, 0);

    std::cout
        << "[PASS] Unknown vs inflation\n";


    // ==================================
    // Test 6: 起终点安全，中间发生碰撞
    // ==================================

    map.set(35, 30, 254);

    const auto crossing =
        generator.makePrimitive(
            {2.0, 3.0, 0.0},
            3.0,
            0.0
        );

    // 起点安全
    assert(
        !checker.inCollision(
            crossing.samples.front()
        )
    );

    // 终点安全
    assert(
        !checker.inCollision(
            crossing.samples.back()
        )
    );

    // 但是整段运动发生碰撞
    assert(!checker.isMotionFree(crossing));

    std::cout
        << "[PASS] Intermediate collision\n";


    std::cout << "\nALL TESTS PASSED\n";

    return 0;
}

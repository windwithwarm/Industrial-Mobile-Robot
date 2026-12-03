
#!/usr/bin/env bash

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

BUILD="$ROOT/build-validation"

mkdir -p "$BUILD"
mkdir -p "$ROOT/results/release_validation"

RUN_DIR="$(mktemp -d \
    "$ROOT/results/release_validation/run_XXXXXX")"

cd "$ROOT"

FLAGS=(
    -std=c++17
    -O3
    -Wall
    -Wextra
    -Wpedantic
    -pthread
    -I"$ROOT/include"
)

SOURCES=(
    HybridAStarPlanner
    HybridMotion
    HybridSearch
    AckermannTracking
)

OBJECTS=()

echo "========== Building Core Library =========="

for source in "${SOURCES[@]}"; do

    g++ "${FLAGS[@]}" \
        -c "src/$source.cpp" \
        -o "$BUILD/$source.o"

    OBJECTS+=("$BUILD/$source.o")

done

TESTS=(
    test_hybrid_model
    test_hybrid_motion
    test_hybrid_acceleration
    test_hybrid_astar
    test_ackermann_tracking
    test_online_navigation
)

echo "========== Building Tests =========="

for test in "${TESTS[@]}"; do

    echo "Building $test"

    g++ "${FLAGS[@]}" \
        "${OBJECTS[@]}" \
        "tests/$test.cpp" \
        -o "$BUILD/$test"

done

echo "========== Running Regression =========="

# 使用独立运行目录，避免覆盖已有实验数据
cd "$RUN_DIR"

for test in "${TESTS[@]}"; do

    echo ""
    echo "Running $test"

    "$BUILD/$test" 2>&1 | tee "$test.log"

    echo "[PASS] $test"

done

echo ""
echo "======================================"
echo "ALL REGRESSION TESTS PASSED"
echo "Results: $RUN_DIR"
echo "======================================"

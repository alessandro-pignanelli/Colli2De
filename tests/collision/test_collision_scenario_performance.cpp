#include "utils/Performance.hpp"
#include "utils/Scenarios.hpp"

#include <colli2de/Transform.hpp>
#include <colli2de/internal/collision/Collision.hpp>

#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <vector>

using namespace c2d;
using namespace c2d::detail;
using namespace c2d::test::scenario;

namespace
{

constexpr size_t pairCount = 10'000;
constexpr float overlapDistance = 1.0f;

struct TransformPair
{
    Transform transformA;
    Transform transformB;
};

const std::vector<TransformPair>& overlappingTransforms()
{
    static const std::vector<TransformPair> transforms = []()
    {
        std::vector<TransformPair> result;
        for (const PosePair& pair : makeOverlappingPosePairs(pairCount, overlapDistance, c2d::test::benchmarkSeed))
            result.push_back(TransformPair{Transform{Vec2{pair.poseA.x, pair.poseA.y}, pair.poseA.angle},
                                           Transform{Vec2{pair.poseB.x, pair.poseB.y}, pair.poseB.angle}});
        return result;
    }();
    return transforms;
}

const Circle circle{Vec2{0.0f, 0.0f}, NarrowPhaseShapes::circleRadius};
const Capsule capsule{Vec2{-NarrowPhaseShapes::capsuleHalfLength, 0.0f},
                      Vec2{NarrowPhaseShapes::capsuleHalfLength, 0.0f},
                      NarrowPhaseShapes::capsuleRadius};
const Segment segment{Vec2{-NarrowPhaseShapes::segmentHalfLength, 0.0f},
                      Vec2{NarrowPhaseShapes::segmentHalfLength, 0.0f}};
const Polygon box = makeRectangle(Vec2{0.0f, 0.0f}, NarrowPhaseShapes::boxHalfExtent, NarrowPhaseShapes::boxHalfExtent);

template <typename ShapeA, typename ShapeB>
uint32_t collideAll(const ShapeA& shapeA, const ShapeB& shapeB)
{
    uint32_t pointCount = 0;
    for (const TransformPair& pair : overlappingTransforms())
        pointCount += collide(shapeA, pair.transformA, shapeB, pair.transformB).pointCount;
    return pointCount;
}

template <typename ShapeA, typename ShapeB>
uint32_t areCollidingAll(const ShapeA& shapeA, const ShapeB& shapeB)
{
    uint32_t collidingCount = 0;
    for (const TransformPair& pair : overlappingTransforms())
        collidingCount += areColliding(shapeA, pair.transformA, shapeB, pair.transformB) ? 1 : 0;
    return collidingCount;
}

} // namespace

TEST_CASE("Collision | Overlapping manifolds (Box2D b2Collide* parity)", "[collision][Benchmark][Scenario]")
{
    BENCHMARK_FUNCTION("Collide | Overlapping 10k circle-circle", 1ms, [&]() { return collideAll(circle, circle); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k capsule-circle", 1ms, [&]() { return collideAll(capsule, circle); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k segment-circle", 1ms, [&]() { return collideAll(segment, circle); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k polygon-circle", 2ms, [&]() { return collideAll(box, circle); });
    BENCHMARK_FUNCTION(
        "Collide | Overlapping 10k capsule-capsule", 1ms, [&]() { return collideAll(capsule, capsule); });
    BENCHMARK_FUNCTION(
        "Collide | Overlapping 10k segment-capsule", 1ms, [&]() { return collideAll(segment, capsule); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k polygon-capsule", 5ms, [&]() { return collideAll(box, capsule); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k segment-polygon", 5ms, [&]() { return collideAll(segment, box); });
    BENCHMARK_FUNCTION("Collide | Overlapping 10k polygon-polygon", 10ms, [&]() { return collideAll(box, box); });
}

TEST_CASE("Collision | Overlapping boolean tests", "[collision][Benchmark][Scenario]")
{
    BENCHMARK_FUNCTION(
        "AreColliding | Overlapping 10k circle-circle", 1ms, [&]() { return areCollidingAll(circle, circle); });
    BENCHMARK_FUNCTION(
        "AreColliding | Overlapping 10k capsule-capsule", 1ms, [&]() { return areCollidingAll(capsule, capsule); });
    BENCHMARK_FUNCTION(
        "AreColliding | Overlapping 10k polygon-circle", 2ms, [&]() { return areCollidingAll(box, circle); });
    BENCHMARK_FUNCTION(
        "AreColliding | Overlapping 10k polygon-polygon", 5ms, [&]() { return areCollidingAll(box, box); });
}

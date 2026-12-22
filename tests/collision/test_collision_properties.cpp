#include "utils/DeterministicRNG.hpp"

#include <colli2de/Collision.hpp>

#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <format>
#include <string>
#include <tuple>

using namespace c2d;

namespace
{

constexpr uint32_t casesPerShapePair = 300;
constexpr uint32_t directionsTried = 48;
constexpr uint32_t bisectionSteps = 24;
constexpr float distanceTolerance = 2e-3f;
constexpr float sceneSize = 2.5f;

Vec2 randomPoint(DeterministicRNG& rng, float extent)
{
    return Vec2{rng.nextFloat(-extent, extent), rng.nextFloat(-extent, extent)};
}

template <IsShape Shape>
Shape randomShape(DeterministicRNG& rng)
{
    if constexpr (std::is_same_v<Shape, Circle>)
        return Circle{randomPoint(rng, 0.5f), rng.nextFloat(0.1f, 1.2f)};
    else if constexpr (std::is_same_v<Shape, Capsule>)
        return Capsule{randomPoint(rng, 1.0f), randomPoint(rng, 1.0f), rng.nextFloat(0.05f, 0.6f)};
    else if constexpr (std::is_same_v<Shape, Segment>)
        return Segment{randomPoint(rng, 1.5f), randomPoint(rng, 1.5f)};
    else
    {
        const auto vertexCount = static_cast<uint8_t>(3 + static_cast<uint32_t>(rng.next() * 6.0f));
        return makeRegularPolygon(vertexCount, randomPoint(rng, 0.3f), rng.nextFloat(0.2f, 1.2f), rng.next() * 6.0f);
    }
}

Transform randomTransform(DeterministicRNG& rng, float extent)
{
    return Transform{randomPoint(rng, extent), rng.nextFloat(-PI, PI)};
}

Transform translated(const Transform& transform, Vec2 offset)
{
    return Transform{transform.translation + offset, transform.rotation};
}

template <typename ShapeA, typename ShapeB>
struct ShapePairCase
{
    ShapeA shapeA;
    Transform transformA;
    ShapeB shapeB;
    Transform transformB;

    bool collidesWithAMovedBy(Vec2 offset) const
    {
        return areColliding(shapeA, translated(transformA, offset), shapeB, transformB);
    }

    std::string describe() const
    {
        return std::format("A={} at {}, B={} at {}", shapeA, transformA, shapeB, transformB);
    }
};

float deepestSeparation(const Manifold& manifold)
{
    float deepest = std::numeric_limits<float>::max();
    for (uint8_t index = 0; index < manifold.pointCount; ++index)
        deepest = std::min(deepest, manifold.points[index].separation);
    return deepest;
}

// Shortest distance A must move along the direction for the shapes to stop overlapping
template <typename PairCase>
float separatingDistanceAlong(const PairCase& pairCase, Vec2 direction)
{
    float overlapping = 0.0f;
    float separated = 4.0f * sceneSize;
    for (uint32_t step = 0; step < bisectionSteps; ++step)
    {
        const float middle = 0.5f * (overlapping + separated);
        if (pairCase.collidesWithAMovedBy(direction * middle))
            overlapping = middle;
        else
            separated = middle;
    }
    return separated;
}

template <typename ShapeA, typename ShapeB, typename Check>
void forEachRandomPair(uint32_t seed, Check&& check)
{
    DeterministicRNG rng(seed);
    for (uint32_t caseIndex = 0; caseIndex < casesPerShapePair; ++caseIndex)
    {
        const ShapeA shapeA = randomShape<ShapeA>(rng);
        const Transform transformA = randomTransform(rng, 0.5f);
        const ShapeB shapeB = randomShape<ShapeB>(rng);
        const Transform transformB = randomTransform(rng, sceneSize * 0.5f);
        check(ShapePairCase<ShapeA, ShapeB>{shapeA, transformA, shapeB, transformB});
    }
}

template <typename Check>
void forEachShapePairType(Check&& check)
{
    const auto withShapeB = [&]<typename ShapeA>(uint32_t seed)
    {
        check.template operator()<ShapeA, Circle>(seed + 1);
        check.template operator()<ShapeA, Capsule>(seed + 2);
        check.template operator()<ShapeA, Segment>(seed + 3);
        check.template operator()<ShapeA, Polygon>(seed + 4);
    };
    withShapeB.template operator()<Circle>(100);
    withShapeB.template operator()<Capsule>(200);
    withShapeB.template operator()<Segment>(300);
    withShapeB.template operator()<Polygon>(400);
}

} // namespace

TEST_CASE("areColliding agrees with the manifold of collide for every pair of shapes", "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [](const auto& pairCase)
                {
                    const Manifold manifold =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    INFO(pairCase.describe());
                    CHECK(areColliding(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB) ==
                          manifold.isColliding());
                });
        });
}

TEST_CASE("Swapping the shapes reverses the manifold", "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [](const auto& pairCase)
                {
                    const Manifold forward =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    const Manifold backward =
                        collide(pairCase.shapeB, pairCase.transformB, pairCase.shapeA, pairCase.transformA);
                    INFO(pairCase.describe());
                    REQUIRE(forward.isColliding() == backward.isColliding());
                    if (!forward.isColliding())
                        return;
                    CHECK(forward.normal.dot(backward.normal) < -0.999f);
                    CHECK(std::abs(deepestSeparation(forward) - deepestSeparation(backward)) < distanceTolerance);
                });
        });
}

TEST_CASE("Manifolds have a unit normal and contact points anchored on both shapes", "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [](const auto& pairCase)
                {
                    const Manifold manifold =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    if (!manifold.isColliding())
                        return;
                    INFO(pairCase.describe() + " " + manifold.toString());
                    CHECK(std::abs(manifold.normal.length() - 1.0f) < 1e-4f);
                    CHECK(manifold.pointCount <= MaxManifoldPoints);
                    for (uint8_t index = 0; index < manifold.pointCount; ++index)
                    {
                        const ManifoldPoint& point = manifold.points[index];
                        CHECK((pairCase.transformA.apply(point.anchorA) - point.point).length() < 1e-4f);
                        CHECK((pairCase.transformB.apply(point.anchorB) - point.point).length() < 1e-4f);
                        CHECK(point.separation < distanceTolerance);
                    }
                });
        });
}

TEST_CASE("Moving shape A back along the normal by the penetration depth separates the shapes",
          "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [](const auto& pairCase)
                {
                    const Manifold manifold =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    if (!manifold.isColliding())
                        return;
                    const float depth = std::max(0.0f, -deepestSeparation(manifold));
                    INFO(pairCase.describe() + " " + manifold.toString());
                    CHECK_FALSE(pairCase.collidesWithAMovedBy(-manifold.normal * (depth + distanceTolerance)));
                    if (depth > 2.0f * distanceTolerance)
                        CHECK(pairCase.collidesWithAMovedBy(-manifold.normal * (depth - distanceTolerance)));
                });
        });
}

TEST_CASE("No direction separates the shapes with a shorter move than the penetration depth", "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [](const auto& pairCase)
                {
                    const Manifold manifold =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    if (!manifold.isColliding())
                        return;
                    const float depth = std::max(0.0f, -deepestSeparation(manifold));
                    float shortestMove = std::numeric_limits<float>::max();
                    for (uint32_t direction = 0; direction < directionsTried; ++direction)
                    {
                        const Rotation angle{2.0f * PI * static_cast<float>(direction) / directionsTried};
                        shortestMove = std::min(shortestMove, separatingDistanceAlong(pairCase, angle.apply({1, 0})));
                    }
                    INFO(pairCase.describe() + " " + manifold.toString());
                    CHECK(shortestMove > depth - distanceTolerance);
                });
        });
}

TEST_CASE("Moving and turning both shapes together keeps their manifold", "[collision][properties]")
{
    forEachShapePairType(
        []<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            DeterministicRNG rng(seed * 7);
            forEachRandomPair<ShapeA, ShapeB>(
                seed,
                [&](const auto& pairCase)
                {
                    const Transform scene = randomTransform(rng, 10.0f);
                    const auto moveToScene = [&](const Transform& transform)
                    { return Transform{scene.apply(transform.translation), scene.rotation + transform.rotation}; };
                    const Manifold original =
                        collide(pairCase.shapeA, pairCase.transformA, pairCase.shapeB, pairCase.transformB);
                    const Manifold moved = collide(pairCase.shapeA,
                                                   moveToScene(pairCase.transformA),
                                                   pairCase.shapeB,
                                                   moveToScene(pairCase.transformB));
                    INFO(pairCase.describe());
                    const bool isClearCase = !original.isColliding() || deepestSeparation(original) < -1e-3f;
                    if (!isClearCase)
                        return;
                    REQUIRE(original.isColliding() == moved.isColliding());
                    if (!original.isColliding())
                        return;
                    CHECK(scene.rotation.apply(original.normal).dot(moved.normal) > 0.999f);
                    CHECK(std::abs(deepestSeparation(original) - deepestSeparation(moved)) < distanceTolerance);
                });
        });
}

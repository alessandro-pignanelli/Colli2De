#pragma once

#include "utils/DeterministicRNG.hpp"

#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>

#include <type_traits>

namespace c2d::testing
{

inline Vec2 randomPoint(DeterministicRNG& rng, float extent)
{
    return Vec2{rng.nextFloat(-extent, extent), rng.nextFloat(-extent, extent)};
}

inline Transform randomTransform(DeterministicRNG& rng, float extent)
{
    return Transform{randomPoint(rng, extent), rng.nextFloat(-PI, PI)};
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

// Calls check.template operator()<Shape>(seed) once for every shape type, each with its own seed
template <typename Check>
void forEachShapeType(uint32_t seed, Check&& check)
{
    check.template operator()<Circle>(seed + 1);
    check.template operator()<Capsule>(seed + 2);
    check.template operator()<Segment>(seed + 3);
    check.template operator()<Polygon>(seed + 4);
}

// Calls check.template operator()<ShapeA, ShapeB>(seed) once for every pair of shape types
template <typename Check>
void forEachShapePairType(Check&& check)
{
    const auto withShapeB = [&]<typename ShapeA>(uint32_t seed)
    {
        forEachShapeType(
            seed, [&]<typename ShapeB>(uint32_t pairSeed) { check.template operator()<ShapeA, ShapeB>(pairSeed); });
    };
    forEachShapeType(0, [&]<typename ShapeA>(uint32_t seed) { withShapeB.template operator()<ShapeA>(seed * 100); });
}

} // namespace c2d::testing

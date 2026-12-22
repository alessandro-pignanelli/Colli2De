#pragma once

#include <colli2de/Manifold.hpp>
#include <colli2de/Ray.hpp>
#include <colli2de/Raycast.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>
#include <colli2de/internal/collision/SweepBounds.hpp>
#include <colli2de/internal/collision/SweepHelpers.hpp>

#include <optional>
#include <utility>

namespace c2d
{

// --- Core collision manifold solvers ---
// All functions assume local shape definitions and a world transform for each shape. The manifold normal points from
// shape A to shape B, and its points carry the contact anchors and the separation, negative when the shapes overlap.

// Circle vs Circle
Manifold collide(const Circle& circleA, Transform transformA, const Circle& circleB, Transform transformB);

// Capsule vs Capsule
Manifold collide(const Capsule& capsuleA, Transform transformA, const Capsule& capsuleB, Transform transformB);

// Polygon vs Polygon
Manifold collide(const Polygon& polygonA, Transform transformA, const Polygon& polygonB, Transform transformB);

// Segment vs Segment
Manifold collide(const Segment& segmentA, Transform transformA, const Segment& segmentB, Transform transformB);

// Circle vs Capsule
Manifold collide(const Capsule& capsule, Transform transformA, const Circle& circle, Transform transformB);
Manifold collide(const Circle& circle, Transform transformA, const Capsule& capsule, Transform transformB);

// Circle vs Polygon
Manifold collide(const Polygon& polygon, Transform transformA, const Circle& circle, Transform transformB);
Manifold collide(const Circle& circle, Transform transformA, const Polygon& polygon, Transform transformB);

// Circle vs Segment
Manifold collide(const Circle& circle, Transform transformA, const Segment& segment, Transform transformB);
Manifold collide(const Segment& segment, Transform transformA, const Circle& circle, Transform transformB);

// Capsule vs Polygon
Manifold collide(const Capsule& capsule, Transform transformA, const Polygon& polygon, Transform transformB);
Manifold collide(const Polygon& polygon, Transform transformA, const Capsule& capsule, Transform transformB);

// Capsule vs Segment
Manifold collide(const Capsule& capsule, Transform transformA, const Segment& segment, Transform transformB);
Manifold collide(const Segment& segment, Transform transformA, const Capsule& capsule, Transform transformB);

// Polygon vs Segment
Manifold collide(const Polygon& polygon, Transform transformA, const Segment& segment, Transform transformB);
Manifold collide(const Segment& segment, Transform transformA, const Polygon& polygon, Transform transformB);

// --- Core collision boolean checks ---
bool areColliding(const Circle& circleA, Transform transformA, const Circle& circleB, Transform transformB);
bool areColliding(const Capsule& capsule, Transform transformA, const Circle& circle, Transform transformB);
bool areColliding(const Circle& circle, Transform transformA, const Capsule& capsule, Transform transformB);
bool areColliding(const Capsule& capsuleA, Transform transformA, const Capsule& capsuleB, Transform transformB);
bool areColliding(const Segment& segmentA, Transform transformA, const Segment& segmentB, Transform transformB);
bool areColliding(const Circle& circle, Transform transformA, const Segment& segment, Transform transformB);
bool areColliding(const Segment& segment, Transform transformA, const Circle& circle, Transform transformB);
bool areColliding(const Capsule& capsule, Transform transformA, const Segment& segment, Transform transformB);
bool areColliding(const Segment& segment, Transform transformA, const Capsule& capsule, Transform transformB);
bool areColliding(const Polygon& polygonA, Transform transformA, const Polygon& polygonB, Transform transformB);
bool areColliding(const Polygon& polygon, Transform transformA, const Circle& circle, Transform transformB);
bool areColliding(const Circle& circle, Transform transformA, const Polygon& polygon, Transform transformB);
bool areColliding(const Capsule& capsule, Transform transformA, const Polygon& polygon, Transform transformB);
bool areColliding(const Polygon& polygon, Transform transformA, const Capsule& capsule, Transform transformB);
bool areColliding(const Polygon& polygon, Transform transformA, const Segment& segment, Transform transformB);
bool areColliding(const Segment& segment, Transform transformA, const Polygon& polygon, Transform transformB);

// --- Sweep collision detection ---
// A sweep moves shapes linearly from their start to their end transforms and finds the first fraction of the motion
// at which they touch, with the manifold at that fraction

template <IsShape ShapeA, IsShape ShapeB>
std::optional<SweepManifold> sweep(const ShapeA& movingShape,
                                   Transform startTransform,
                                   Transform endTransform,
                                   const ShapeB& targetShape,
                                   Transform targetTransform)
{
    if (!detail::canSweptDiscsTouch(detail::sweptBoundingDisc(movingShape, startTransform, endTransform),
                                    detail::staticBoundingDisc(targetShape, targetTransform)))
        return std::nullopt;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return areColliding(movingShape, sweepTransform, targetShape, targetTransform); };

    std::optional<float> collisionFraction = detail::sweepHelper(startTransform, endTransform, isCollidingFunc);
    if (!collisionFraction)
        return std::nullopt;

    const Transform currentTransform =
        detail::interpolate(startTransform, endTransform - startTransform, *collisionFraction);
    return SweepManifold{*collisionFraction, collide(movingShape, currentTransform, targetShape, targetTransform)};
}

template <IsShape ShapeA, IsShape ShapeB>
bool sweepAreColliding(const ShapeA& movingShape,
                       Transform startTransform,
                       Transform endTransform,
                       const ShapeB& targetShape,
                       Transform targetTransform)
{
    if (!detail::canSweptDiscsTouch(detail::sweptBoundingDisc(movingShape, startTransform, endTransform),
                                    detail::staticBoundingDisc(targetShape, targetTransform)))
        return false;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return areColliding(movingShape, sweepTransform, targetShape, targetTransform); };

    return detail::boolSweepHelper(startTransform, endTransform, isCollidingFunc);
}

template <IsShape ShapeA, IsShape ShapeB>
std::optional<SweepManifold> sweep(const ShapeA& movingShape1,
                                   Transform startTransform1,
                                   Transform endTransform1,
                                   const ShapeB& movingShape2,
                                   Transform startTransform2,
                                   Transform endTransform2)
{
    if (!detail::canSweptDiscsTouch(detail::sweptBoundingDisc(movingShape1, startTransform1, endTransform1),
                                    detail::sweptBoundingDisc(movingShape2, startTransform2, endTransform2)))
        return std::nullopt;

    const auto areCollidingFunc = [&](const Transform& transformShapeA, const Transform& transformShapeB) -> bool
    { return areColliding(movingShape1, transformShapeA, movingShape2, transformShapeB); };

    std::optional<float> collisionFraction =
        detail::sweepHelper({startTransform1, endTransform1}, {startTransform2, endTransform2}, areCollidingFunc);
    if (!collisionFraction)
        return std::nullopt;

    const Transform targetTransform1 =
        detail::interpolate(startTransform1, endTransform1 - startTransform1, *collisionFraction);
    const Transform targetTransform2 =
        detail::interpolate(startTransform2, endTransform2 - startTransform2, *collisionFraction);

    return SweepManifold{*collisionFraction, collide(movingShape1, targetTransform1, movingShape2, targetTransform2)};
}

template <IsShape ShapeA, IsShape ShapeB>
bool sweepAreColliding(const ShapeA& movingShape1,
                       Transform startTransform1,
                       Transform endTransform1,
                       const ShapeB& movingShape2,
                       Transform startTransform2,
                       Transform endTransform2)
{
    if (!detail::canSweptDiscsTouch(detail::sweptBoundingDisc(movingShape1, startTransform1, endTransform1),
                                    detail::sweptBoundingDisc(movingShape2, startTransform2, endTransform2)))
        return false;

    const auto areCollidingFunc = [&](const Transform& transformShapeA, const Transform& transformShapeB) -> bool
    { return areColliding(movingShape1, transformShapeA, movingShape2, transformShapeB); };

    return detail::boolSweepHelper(
        {startTransform1, endTransform1}, {startTransform2, endTransform2}, areCollidingFunc);
}

template <IsShape ShapeA, IsRay RayType>
std::optional<std::pair<float, float>> sweep(const ShapeA& movingShape,
                                             Transform startTransform,
                                             Transform endTransform,
                                             RayType ray)
{
    if (!detail::canRayTouchSweptDisc(detail::sweptBoundingDisc(movingShape, startTransform, endTransform), ray))
        return std::nullopt;

    std::optional<std::pair<float, float>> raycastResult = std::nullopt;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    {
        const auto currentRaycastResult = raycast(movingShape, sweepTransform, ray);
        if (currentRaycastResult)
        {
            raycastResult = currentRaycastResult;
            return true;
        }
        return false;
    };
    detail::sweepHelper(startTransform, endTransform, isCollidingFunc);

    return raycastResult;
}

template <IsShape ShapeA, IsRay RayType>
bool sweepAreColliding(const ShapeA& movingShape, Transform startTransform, Transform endTransform, RayType ray)
{
    if (!detail::canRayTouchSweptDisc(detail::sweptBoundingDisc(movingShape, startTransform, endTransform), ray))
        return false;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return raycast(movingShape, sweepTransform, ray).has_value(); };

    return detail::boolSweepHelper(startTransform, endTransform, isCollidingFunc);
}

} // namespace c2d

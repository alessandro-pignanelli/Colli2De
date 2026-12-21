#pragma once

#include <colli2de/Manifold.hpp>
#include <colli2de/Ray.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>
#include <colli2de/internal/collision/SweepBounds.hpp>
#include <colli2de/internal/geometry/RaycastShapes.hpp>

#include <bit>

namespace c2d::detail
{

// --- Core collision manifold solvers ---
// All functions assume local shape definitions and a world transform for each shape.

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
inline Transform interpolate(Transform startTransform, Transform deltaTransform, float fraction)
{
    return Transform(startTransform.translation + deltaTransform.translation * fraction,
                     startTransform.rotation.angleRadians + deltaTransform.rotation.angleRadians * fraction);
}

// Same result as interpolate, reusing the rotation of the previous call when the angle is bitwise unchanged
inline Transform interpolate(Transform startTransform, Transform deltaTransform, float fraction, Rotation& lastRotation)
{
    const float angle = startTransform.rotation.angleRadians + deltaTransform.rotation.angleRadians * fraction;
    if (std::bit_cast<uint32_t>(angle) != std::bit_cast<uint32_t>(lastRotation.angleRadians))
        lastRotation = Rotation{angle};
    return Transform(startTransform.translation + deltaTransform.translation * fraction, lastRotation);
}

// Callback signature: bool(float fraction), whether the shapes collide at that fraction of the motion
template <typename IsCollidingAt>
std::optional<float> sweepFractionHelper(IsCollidingAt&& isCollidingAt)
{
    if (isCollidingAt(0.0f))
        return 0.0f;

    constexpr uint8_t coarseSteps = 8;
    constexpr uint8_t refinementSteps = 10;
    float fractionLower = 0.0f;
    float fractionUpper = 1.0f;

    for (uint8_t stepIndex = 1; stepIndex <= coarseSteps; ++stepIndex)
    {
        const float testFraction = static_cast<float>(stepIndex) / static_cast<float>(coarseSteps);
        if (isCollidingAt(testFraction))
        {
            fractionLower = static_cast<float>(stepIndex - 1) / static_cast<float>(coarseSteps);
            fractionUpper = testFraction;
            break;
        }
    }

    // If no collision was found in the coarse steps, return no hit
    if (fractionLower == 0.0f && fractionUpper == 1.0f)
        return std::nullopt;

    for (uint8_t iteration = 0; iteration < refinementSteps; ++iteration)
    {
        const float midFraction = 0.5f * (fractionLower + fractionUpper);
        if (isCollidingAt(midFraction))
            fractionUpper = midFraction;
        else
            fractionLower = midFraction;

        // Stop if the precision is sufficient
        if (fractionUpper - fractionLower < 1e-6f)
            break;
    }

    return fractionUpper;
}

// Callback signature: bool(float fraction), whether the shapes collide at that fraction of the motion
template <typename IsCollidingAt>
bool boolSweepFractionHelper(IsCollidingAt&& isCollidingAt)
{
    if (isCollidingAt(0.0f))
        return true;

    constexpr uint8_t coarseSteps = 8;
    for (uint8_t stepIndex = 1; stepIndex <= coarseSteps; ++stepIndex)
    {
        if (isCollidingAt(static_cast<float>(stepIndex) / static_cast<float>(coarseSteps)))
            return true;
    }
    return false;
}

// Callback signature: bool(const Transform&)
template <typename IsColliding>
std::optional<float> sweepHelper(Transform startTransform, Transform endTransform, IsColliding&& isColliding)
{
    const Transform deltaTransform = endTransform - startTransform;
    Rotation lastRotation{};
    return sweepFractionHelper(
        [&](float fraction)
        {
            if (fraction == 0.0f)
                return isColliding(startTransform);
            return isColliding(interpolate(startTransform, deltaTransform, fraction, lastRotation));
        });
}

// Callback signature: bool(const Transform&)
template <typename IsColliding>
bool boolSweepHelper(Transform startTransform, Transform endTransform, IsColliding&& isColliding)
{
    const Transform deltaTransform = endTransform - startTransform;
    Rotation lastRotation{};
    return boolSweepFractionHelper(
        [&](float fraction)
        {
            if (fraction == 0.0f)
                return isColliding(startTransform);
            return isColliding(interpolate(startTransform, deltaTransform, fraction, lastRotation));
        });
}

// Callback signature: bool(const Transform&, const Transform&)
template <typename AreColliding>
std::optional<float> sweepHelper(std::pair<Transform, Transform> motion1,
                                 std::pair<Transform, Transform> motion2,
                                 AreColliding&& areColliding)
{
    const Transform deltaTransform1 = motion1.second - motion1.first;
    const Transform deltaTransform2 = motion2.second - motion2.first;
    Rotation lastRotation1{};
    Rotation lastRotation2{};
    return sweepFractionHelper(
        [&](float fraction)
        {
            if (fraction == 0.0f)
                return areColliding(motion1.first, motion2.first);
            return areColliding(interpolate(motion1.first, deltaTransform1, fraction, lastRotation1),
                                interpolate(motion2.first, deltaTransform2, fraction, lastRotation2));
        });
}

// Callback signature: bool(const Transform&, const Transform&)
template <typename AreColliding>
bool boolSweepHelper(std::pair<Transform, Transform> motion1,
                     std::pair<Transform, Transform> motion2,
                     AreColliding&& areColliding)
{
    const Transform deltaTransform1 = motion1.second - motion1.first;
    const Transform deltaTransform2 = motion2.second - motion2.first;
    Rotation lastRotation1{};
    Rotation lastRotation2{};
    return boolSweepFractionHelper(
        [&](float fraction)
        {
            if (fraction == 0.0f)
                return areColliding(motion1.first, motion2.first);
            return areColliding(interpolate(motion1.first, deltaTransform1, fraction, lastRotation1),
                                interpolate(motion2.first, deltaTransform2, fraction, lastRotation2));
        });
}

template <IsShape ShapeA, IsShape ShapeB>
std::optional<SweepManifold> sweep(const ShapeA& movingShape,
                                   Transform startTransform,
                                   Transform endTransform,
                                   const ShapeB& targetShape,
                                   Transform targetTransform)
{
    if (!canSweptDiscsTouch(sweptBoundingDisc(movingShape, startTransform, endTransform),
                            staticBoundingDisc(targetShape, targetTransform)))
        return std::nullopt;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return areColliding(movingShape, sweepTransform, targetShape, targetTransform); };

    std::optional<float> collisionFraction = sweepHelper(startTransform, endTransform, isCollidingFunc);
    if (!collisionFraction)
        return std::nullopt;

    const Transform currentTransform = interpolate(startTransform, endTransform - startTransform, *collisionFraction);
    return SweepManifold{*collisionFraction, collide(movingShape, currentTransform, targetShape, targetTransform)};
}

template <IsShape ShapeA, IsShape ShapeB>
bool sweepAreColliding(const ShapeA& movingShape,
                       Transform startTransform,
                       Transform endTransform,
                       const ShapeB& targetShape,
                       Transform targetTransform)
{
    if (!canSweptDiscsTouch(sweptBoundingDisc(movingShape, startTransform, endTransform),
                            staticBoundingDisc(targetShape, targetTransform)))
        return false;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return areColliding(movingShape, sweepTransform, targetShape, targetTransform); };

    return boolSweepHelper(startTransform, endTransform, isCollidingFunc);
}

template <IsShape ShapeA, IsShape ShapeB>
std::optional<SweepManifold> sweep(const ShapeA& movingShape1,
                                   Transform startTransform1,
                                   Transform endTransform1,
                                   const ShapeB& movingShape2,
                                   Transform startTransform2,
                                   Transform endTransform2)
{
    if (!canSweptDiscsTouch(sweptBoundingDisc(movingShape1, startTransform1, endTransform1),
                            sweptBoundingDisc(movingShape2, startTransform2, endTransform2)))
        return std::nullopt;

    const auto areCollidingFunc = [&](const Transform& transformShapeA, const Transform& transformShapeB) -> bool
    { return areColliding(movingShape1, transformShapeA, movingShape2, transformShapeB); };

    std::optional<float> collisionFraction =
        sweepHelper({startTransform1, endTransform1}, {startTransform2, endTransform2}, areCollidingFunc);
    if (!collisionFraction)
        return std::nullopt;

    const Transform targetTransform1 =
        interpolate(startTransform1, endTransform1 - startTransform1, *collisionFraction);
    const Transform targetTransform2 =
        interpolate(startTransform2, endTransform2 - startTransform2, *collisionFraction);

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
    if (!canSweptDiscsTouch(sweptBoundingDisc(movingShape1, startTransform1, endTransform1),
                            sweptBoundingDisc(movingShape2, startTransform2, endTransform2)))
        return false;

    const auto areCollidingFunc = [&](const Transform& transformShapeA, const Transform& transformShapeB) -> bool
    { return areColliding(movingShape1, transformShapeA, movingShape2, transformShapeB); };

    return boolSweepHelper({startTransform1, endTransform1}, {startTransform2, endTransform2}, areCollidingFunc);
}

template <IsShape ShapeA, IsRay RayType>
std::optional<std::pair<float, float>> sweep(const ShapeA& movingShape,
                                             Transform startTransform,
                                             Transform endTransform,
                                             RayType ray)
{
    if (!canRayTouchSweptDisc(sweptBoundingDisc(movingShape, startTransform, endTransform), ray))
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
    sweepHelper(startTransform, endTransform, isCollidingFunc);

    return raycastResult;
}

template <IsShape ShapeA, IsRay RayType>
bool sweepAreColliding(const ShapeA& movingShape, Transform startTransform, Transform endTransform, RayType ray)
{
    if (!canRayTouchSweptDisc(sweptBoundingDisc(movingShape, startTransform, endTransform), ray))
        return false;

    const auto isCollidingFunc = [&](const Transform& sweepTransform) -> bool
    { return raycast(movingShape, sweepTransform, ray).has_value(); };

    return boolSweepHelper(startTransform, endTransform, isCollidingFunc);
}

} // namespace c2d::detail

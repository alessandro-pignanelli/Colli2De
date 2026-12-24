#pragma once

#include <colli2de/Transform.hpp>

#include <bit>
#include <cstdint>
#include <optional>
#include <utility>

namespace c2d::detail
{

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

} // namespace c2d::detail

#pragma once

#include <colli2de/Ray.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

// Conservative bounds used to skip sweeps whose shapes cannot meet during the motion.
// Every bound grows with a tolerance far above the rounding errors of the exact tests, and any non finite input makes
// the bound infinite, so a sweep is only skipped when its exact tests could not report a hit.
namespace c2d
{

struct BoundingDisc
{
    Vec2 center;
    float radius;
};

// Every disc of `radius` centered on the segment from `start` to `start + displacement`.
// `magnitude` sums the absolute values the disc was built from, to scale the rounding tolerance.
struct SweptDisc
{
    Vec2 start;
    Vec2 displacement;
    float radius;
    float magnitude;
};

constexpr float sweepBoundsMaxNormDeviation = 1e-4f;
constexpr float sweepBoundsAngleSlack = 1e-5f;
constexpr float sweepBoundsMaxChord = 2.0f;
constexpr float sweepBoundsRelativeTolerance = 1e-4f;

inline float manhattanLength(Vec2 vector)
{
    return std::abs(vector.x) + std::abs(vector.y);
}

inline float sweepBoundsTolerance(float magnitude)
{
    return sweepBoundsRelativeTolerance * (1.0f + magnitude);
}

inline BoundingDisc boundingDisc(Vec2 point1, Vec2 point2, float radius)
{
    const Vec2 center = (point1 + point2) * 0.5f;
    const float extentSqr = std::max((point1 - center).lengthSqr(), (point2 - center).lengthSqr());
    return BoundingDisc{center, std::sqrt(extentSqr) + std::abs(radius)};
}

inline BoundingDisc boundingDisc(const Circle& circle)
{
    return BoundingDisc{circle.center, std::abs(circle.radius)};
}

inline BoundingDisc boundingDisc(const Capsule& capsule)
{
    return boundingDisc(capsule.center1, capsule.center2, capsule.radius);
}

inline BoundingDisc boundingDisc(const Segment& segment)
{
    return boundingDisc(segment.start, segment.end, 0.0f);
}

inline BoundingDisc boundingDisc(const Polygon& polygon)
{
    if (polygon.count < 3)
        return BoundingDisc{Vec2{}, std::numeric_limits<float>::infinity()};

    Vec2 minVertex = polygon.vertices[0];
    Vec2 maxVertex = minVertex;
    for (uint8_t i = 1; i < polygon.count; ++i)
    {
        minVertex = Vec2{std::min(minVertex.x, polygon.vertices[i].x), std::min(minVertex.y, polygon.vertices[i].y)};
        maxVertex = Vec2{std::max(maxVertex.x, polygon.vertices[i].x), std::max(maxVertex.y, polygon.vertices[i].y)};
    }

    const Vec2 center = (minVertex + maxVertex) * 0.5f;
    float extentSqr = 0.0f;
    for (uint8_t i = 0; i < polygon.count; ++i)
        extentSqr = std::max(extentSqr, (polygon.vertices[i] - center).lengthSqr());
    return BoundingDisc{center, std::sqrt(extentSqr)};
}

// Rotations built from arbitrary sine and cosine values may scale the shape: their bounds are left unlimited
inline float rotationScaledRadius(Rotation rotation, float radius)
{
    const float normSqr = rotation.sin * rotation.sin + rotation.cos * rotation.cos;
    if (std::abs(normSqr - 1.0f) <= sweepBoundsMaxNormDeviation)
        return radius;
    return std::numeric_limits<float>::infinity();
}

template <IsShape Shape>
[[gnu::always_inline]] inline SweptDisc staticBoundingDisc(const Shape& shape, Transform transform)
{
    const BoundingDisc disc = boundingDisc(shape);
    const Vec2 center = transform.apply(disc.center);
    const float radius = rotationScaledRadius(transform.rotation, disc.radius);
    return SweptDisc{center, Vec2{}, radius, manhattanLength(center) + manhattanLength(disc.center) + radius};
}

// The rotation of the motion moves the disc center by at most the chord of the turn, bounded by the turn angle
template <IsShape Shape>
[[gnu::always_inline]] inline SweptDisc sweptBoundingDisc(const Shape& shape,
                                                          Transform startTransform,
                                                          Transform endTransform)
{
    const BoundingDisc disc = boundingDisc(shape);
    const float startAngle = startTransform.rotation.angleRadians;
    const float turnAngle = endTransform.rotation.angleRadians - startAngle;
    const Rotation startRotation = startAngle == 0.0f ? Rotation{} : Rotation{startAngle};
    const Vec2 start = startRotation.apply(disc.center) + startTransform.translation;
    const float startDrift = manhattanLength(startTransform.apply(disc.center) - start);
    const float turnBound = std::abs(turnAngle) + sweepBoundsAngleSlack * (std::abs(startAngle) + std::abs(turnAngle));
    const float turnDrift =
        manhattanLength(disc.center) * (turnBound > sweepBoundsMaxChord ? sweepBoundsMaxChord : turnBound);
    const float radius = rotationScaledRadius(startTransform.rotation, disc.radius) + startDrift + turnDrift;
    const Vec2 displacement = endTransform.translation - startTransform.translation;
    const float magnitude = manhattanLength(start) + manhattanLength(displacement) + manhattanLength(disc.center) +
                            radius + std::abs(turnAngle);
    return SweptDisc{start, displacement, radius, magnitude};
}

inline bool canSweptDiscsTouch(const SweptDisc& discA, const SweptDisc& discB)
{
    const Vec2 startOffset = discA.start - discB.start;
    const Vec2 relativeDisplacement = discA.displacement - discB.displacement;
    const float displacementLengthSqr = relativeDisplacement.lengthSqr();

    float closestFraction = 0.0f;
    if (displacementLengthSqr > 0.0f)
        closestFraction = std::clamp(-startOffset.dot(relativeDisplacement) / displacementLengthSqr, 0.0f, 1.0f);

    const float distanceSqr = (startOffset + relativeDisplacement * closestFraction).lengthSqr();
    const float reach = discA.radius + discB.radius + sweepBoundsTolerance(discA.magnitude + discB.magnitude);
    return !(std::isfinite(distanceSqr) && distanceSqr > reach * reach);
}

// Separating axis test, along the ray normal and the ray direction, between the ray and the swept disc.
// `maxFraction` is the fraction of `rayDirection` where the ray ends.
inline bool canRayTouchSweptDisc(const SweptDisc& disc, InfiniteRay ray, float maxFraction)
{
    const float tolerance =
        sweepBoundsTolerance(disc.magnitude + manhattanLength(ray.start) + manhattanLength(ray.direction));
    const float reach = (disc.radius + tolerance) * ray.direction.length();
    const Vec2 startOffset = disc.start - ray.start;
    const Vec2 endOffset = startOffset + disc.displacement;

    const Vec2 normal{-ray.direction.y, ray.direction.x};
    const float startSide = normal.dot(startOffset);
    const float endSide = normal.dot(endOffset);
    if (std::min(startSide, endSide) > reach || std::max(startSide, endSide) < -reach)
        return false;

    const float startAlong = ray.direction.dot(startOffset);
    const float endAlong = ray.direction.dot(endOffset);
    const float rayEndAlong = maxFraction * ray.direction.lengthSqr();
    return !(std::max(startAlong, endAlong) < -reach || std::min(startAlong, endAlong) > rayEndAlong + reach);
}

inline bool canRayTouchSweptDisc(const SweptDisc& disc, Ray ray)
{
    return canRayTouchSweptDisc(disc, InfiniteRay{ray.start, ray.end - ray.start}, 1.0f);
}

inline bool canRayTouchSweptDisc(const SweptDisc& disc, InfiniteRay ray)
{
    return canRayTouchSweptDisc(disc, ray, std::numeric_limits<float>::infinity());
}

} // namespace c2d

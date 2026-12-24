#include <colli2de/Collision.hpp>
#include <colli2de/Constants.hpp>
#include <colli2de/Manifold.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>
#include <colli2de/Vec2.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

namespace c2d
{

namespace
{
constexpr float kEpsilon = 1e-6f;

static void setManifoldPoint(Manifold& manifold, size_t index, Vec2 point, std::pair<Transform, Transform> transforms)
{
    manifold.points[index].point = point;
    manifold.points[index].anchorA = transforms.first.toLocal(point);
    manifold.points[index].anchorB = transforms.second.toLocal(point);
}

// How close to the edge normal the contact direction must be for a rounded shape to rest on the edge
constexpr float kEdgeAlignmentTolerance = 1e-3f;
constexpr float kDepthTolerance = 1e-4f;
} // namespace

Manifold collide(const Circle& circleA, Transform transformA, const Circle& circleB, Transform transformB)
{
    Manifold manifold{};

    // Compute world-space centers
    const Vec2 centerA = transformA.apply(circleA.center);
    const Vec2 centerB = transformB.apply(circleB.center);

    // Vector from A to B
    const Vec2 delta = centerB - centerA;
    const float distSq = delta.lengthSqr();
    const float radiusA = circleA.radius;
    const float radiusB = circleB.radius;
    const float radius = radiusA + radiusB;

    // Only collide if circles are closer than their combined radii (with a bit of speculation allowed)
    if (distSq > (radius + kEpsilon) * (radius + kEpsilon))
        return manifold; // No contact

    const float distance = std::sqrt(distSq);

    const Vec2 normal = (distance > kEpsilon) ? (delta * (1.0f / distance)) : Vec2{1.0f, 0.0f};
    const Vec2 contactA = centerA + normal * radiusA;
    const Vec2 contactB = centerB - normal * radiusB;
    const Vec2 worldContact = (contactA + contactB) * 0.5f;

    manifold.normal = normal;
    manifold.points[0].point = worldContact;
    manifold.points[0].anchorA = transformA.toLocal(worldContact);
    manifold.points[0].anchorB = transformB.toLocal(worldContact);
    manifold.points[0].separation = distance - radius; // Negative = penetration
    manifold.pointCount = 1;

    return manifold;
}

Manifold collide(const Capsule& capsule, Transform transformA, const Circle& circle, Transform transformB)
{
    Manifold manifold{};

    // Transform capsule endpoints to world coordinates
    const Vec2 center1 = transformA.apply(capsule.center1);
    const Vec2 center2 = transformA.apply(capsule.center2);
    const Vec2 centerCircle = transformB.apply(circle.center);

    // Find closest point on capsule segment to circle center
    const Vec2 segment = center2 - center1;
    const float segmentLengthSqr = segment.lengthSqr();
    float projection = 0.0f;
    if (segmentLengthSqr > 0.0f)
    {
        projection = (centerCircle - center1).dot(segment) / segmentLengthSqr;
        projection = std::clamp(projection, 0.0f, 1.0f);
    }
    const Vec2 closest = center1 + segment * projection;

    // Compute vector from capsule to circle center
    const Vec2 delta = centerCircle - closest;
    const float distanceSqr = delta.lengthSqr();
    const float sumRadius = capsule.radius + circle.radius;

    if (distanceSqr > (sumRadius + kEpsilon) * (sumRadius + kEpsilon))
        return manifold; // No contact

    float distance = 0.0f;
    Vec2 normal{1.0f, 0.0f}; // Fallback axis
    if (distanceSqr > kEpsilon * kEpsilon)
    {
        distance = delta.length();
        normal = delta * (1.0f / distance);
    }

    // Find contact point (midpoint between surfaces)
    const Vec2 contactA = closest + normal * capsule.radius;
    const Vec2 contactB = centerCircle - normal * circle.radius;
    const Vec2 worldContact = (contactA + contactB) * 0.5f;

    manifold.normal = normal;
    manifold.points[0].point = worldContact;
    manifold.points[0].anchorA = transformA.toLocal(worldContact);
    manifold.points[0].anchorB = transformB.toLocal(worldContact);
    manifold.points[0].separation = distance - sumRadius; // Negative = penetration
    manifold.pointCount = 1;

    return manifold;
}

Manifold collide(const Circle& circle, Transform transformA, const Capsule& capsule, Transform transformB)
{
    auto manifold = collide(capsule, transformB, circle, transformA);
    manifold.reverse();
    return manifold;
}

// Parameters of the closest points of two non degenerate segments, computed with conditional moves because which
// end clamps is unpredictable
static std::pair<float, float> closestSegmentParams(const std::pair<float, float> lengthsSquared,
                                                    const std::pair<float, float> startDeltaDots,
                                                    const float segmentDotAB)
{
    const auto [lengthSquaredA, lengthSquaredB] = lengthsSquared;
    const auto [deltaDotA, deltaDotB] = startDeltaDots;
    const float denominator = lengthSquaredA * lengthSquaredB - segmentDotAB * segmentDotAB;
    const float unclampedA =
        std::clamp((segmentDotAB * deltaDotB - deltaDotA * lengthSquaredB) / denominator, 0.0f, 1.0f);
    const float paramA = denominator != 0.0f ? unclampedA : 0.0f;

    const float tNumerator = segmentDotAB * paramA + deltaDotB;
    const bool isBeforeStartB = tNumerator < 0.0f;
    const bool isAfterEndB = !isBeforeStartB && tNumerator > lengthSquaredB;
    const float closestAToStartB = std::clamp(-deltaDotA / lengthSquaredA, 0.0f, 1.0f);
    const float closestAToEndB = std::clamp((segmentDotAB - deltaDotA) / lengthSquaredA, 0.0f, 1.0f);
    const float insideB = tNumerator / lengthSquaredB;
    if (isBeforeStartB)
        return {closestAToStartB, 0.0f};
    return isAfterEndB ? std::pair{closestAToEndB, 1.0f} : std::pair{paramA, insideB};
}

struct CorePush
{
    Vec2 normal{1.0f, 0.0f};
    float depth = 0.0f;
};

// Shortest push of core B out of core A along an axis, as a separating axis test on two segments
static void pushAlongAxis(Vec2 axis, std::pair<Vec2, Vec2> coreA, std::pair<Vec2, Vec2> coreB, CorePush& shortest)
{
    const float startA = axis.dot(coreA.first);
    const float endA = axis.dot(coreA.second);
    const float startB = axis.dot(coreB.first);
    const float endB = axis.dot(coreB.second);
    const float forwardDepth = std::max(startA, endA) - std::min(startB, endB);
    const float backwardDepth = std::max(startB, endB) - std::min(startA, endA);
    const bool isForwardShorter = forwardDepth <= backwardDepth;
    const float depth = isForwardShorter ? forwardDepth : backwardDepth;
    if (depth >= shortest.depth)
        return;
    shortest.depth = depth;
    shortest.normal = isForwardShorter ? axis : -axis;
}

// When the cores cross, the closest points coincide and give no direction: the shortest push out of the crossing
// is along the perpendicular of one of the cores
static CorePush crossingCoresPush(std::pair<Vec2, Vec2> coreA, std::pair<Vec2, Vec2> coreB)
{
    CorePush shortest{.normal = {1.0f, 0.0f}, .depth = std::numeric_limits<float>::max()};
    for (const auto& core : {coreA, coreB})
    {
        const Vec2 direction = core.second - core.first;
        if (direction.lengthSqr() > kEpsilon * kEpsilon)
            pushAlongAxis(Vec2{-direction.y, direction.x}.normalize(), coreA, coreB, shortest);
    }
    if (shortest.depth == std::numeric_limits<float>::max())
        shortest.depth = 0.0f;
    return shortest;
}

// --- Capsule vs Capsule ---
struct CapsuleCore
{
    Vec2 start;
    Vec2 end;
};

static CapsuleCore toWorldCore(const Capsule& capsule, Transform transform)
{
    return {transform.apply(capsule.center1), transform.apply(capsule.center2)};
}

static std::pair<Vec2, Vec2> closestCorePoints(CapsuleCore coreA, CapsuleCore coreB)
{
    const Vec2 segmentVectorA = coreA.end - coreA.start;
    const Vec2 segmentVectorB = coreB.end - coreB.start;
    const Vec2 startDelta = coreA.start - coreB.start;
    const float lengthSquaredA = segmentVectorA.dot(segmentVectorA);
    const float lengthSquaredB = segmentVectorB.dot(segmentVectorB);
    const float deltaDotA = segmentVectorA.dot(startDelta);
    const float deltaDotB = segmentVectorB.dot(startDelta);

    std::pair<float, float> params{0.0f, 0.0f};
    if (lengthSquaredA <= kEpsilon && lengthSquaredB > kEpsilon)
        params.second = std::clamp(deltaDotB / lengthSquaredB, 0.0f, 1.0f);
    else if (lengthSquaredA > kEpsilon && lengthSquaredB <= kEpsilon)
        params.first = std::clamp(-deltaDotA / lengthSquaredA, 0.0f, 1.0f);
    else if (lengthSquaredA > kEpsilon && lengthSquaredB > kEpsilon)
        params = closestSegmentParams(
            {lengthSquaredA, lengthSquaredB}, {deltaDotA, deltaDotB}, segmentVectorA.dot(segmentVectorB));

    return {coreA.start + segmentVectorA * params.first, coreB.start + segmentVectorB * params.second};
}

// Exact sign test, because the closest points of crossing cores can be a rounding error apart
static bool doCoresCross(CapsuleCore coreA, CapsuleCore coreB)
{
    const Vec2 directionA = coreA.end - coreA.start;
    const Vec2 directionB = coreB.end - coreB.start;
    const float sideOfStartB = directionA.cross(coreB.start - coreA.start);
    const float sideOfEndB = directionA.cross(coreB.end - coreA.start);
    const float sideOfStartA = directionB.cross(coreA.start - coreB.start);
    const float sideOfEndA = directionB.cross(coreA.end - coreB.start);
    return sideOfStartB * sideOfEndB < 0.0f && sideOfStartA * sideOfEndA < 0.0f;
}

Manifold collide(const Capsule& capsuleA, Transform transformA, const Capsule& capsuleB, Transform transformB)
{
    Manifold manifold{};
    const CapsuleCore coreA = toWorldCore(capsuleA, transformA);
    const CapsuleCore coreB = toWorldCore(capsuleB, transformB);
    const bool isCrossing = doCoresCross(coreA, coreB);
    const auto [pointA, pointB] = closestCorePoints(coreA, coreB);

    const Vec2 delta = pointB - pointA;
    const float distSq = delta.lengthSqr();
    const float radius = capsuleA.radius + capsuleB.radius;
    if (!isCrossing && distSq > (radius + kEpsilon) * (radius + kEpsilon))
        return manifold;

    const bool hasDirection = !isCrossing && distSq > kEpsilon * kEpsilon;
    const float distance = hasDirection ? std::sqrt(distSq) : 0.0f;
    const CorePush push = hasDirection ? CorePush{delta * (1.0f / distance), -distance}
                                       : crossingCoresPush({coreA.start, coreA.end}, {coreB.start, coreB.end});

    const Vec2 contactA = pointA + push.normal * capsuleA.radius;
    const Vec2 contactB = pointB - push.normal * capsuleB.radius;
    manifold.normal = push.normal;
    setManifoldPoint(manifold, 0, (contactA + contactB) * 0.5f, {transformA, transformB});
    manifold.points[0].separation = -push.depth - radius;
    manifold.pointCount = 1;
    return manifold;
}

// --- Segment vs Segment ---
Manifold collide(const Segment& segmentA, Transform transformA, const Segment& segmentB, Transform transformB)
{
    Capsule capA{segmentA.start, segmentA.end, 0.0f};
    Capsule capB{segmentB.start, segmentB.end, 0.0f};
    return collide(capA, transformA, capB, transformB);
}

// --- Circle vs Segment ---
Manifold collide(const Circle& circle, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule cap{segment.start, segment.end, 0.0f};
    auto manifold = collide(cap, transformB, circle, transformA);
    manifold.reverse();
    return manifold;
}

Manifold collide(const Segment& segment, Transform transformA, const Circle& circle, Transform transformB)
{
    Capsule cap{segment.start, segment.end, 0.0f};
    return collide(cap, transformA, circle, transformB);
}

// --- Capsule vs Segment ---
Manifold collide(const Capsule& capsule, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return collide(capsule, transformA, segCap, transformB);
}

Manifold collide(const Segment& segment, Transform transformA, const Capsule& capsule, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    auto manifold = collide(capsule, transformB, segCap, transformA);
    manifold.reverse();
    return manifold;
}

// Polygon with its vertices and normals already transformed to world space, so the SAT tests and the clipping
// do not transform the same vertex over and over
struct WorldPolygon
{
    std::array<Vec2, MAX_POLYGON_VERTICES> vertices;
    std::array<Vec2, MAX_POLYGON_VERTICES> normals;
    uint8_t count;
};

static WorldPolygon toWorld(const Polygon& polygon, Transform transform)
{
    WorldPolygon world;
    world.count = polygon.count;
    for (uint8_t i = 0; i < polygon.count; ++i)
    {
        world.vertices[i] = transform.apply(polygon.vertices[i]);
        world.normals[i] = transform.rotation.apply(polygon.normals[i]);
    }
    return world;
}

// A capsule is treated as a two sided polygon made of its core segment
static Polygon capsuleCorePolygon(const Capsule& capsule)
{
    const Vec2 axis = (capsule.center2 - capsule.center1).normalize();
    const Vec2 normal = Vec2{-axis.y, axis.x};

    Polygon capsulePoly{};
    capsulePoly.vertices[0] = capsule.center1;
    capsulePoly.vertices[1] = capsule.center2;
    capsulePoly.normals[0] = normal;
    capsulePoly.normals[1] = -normal;
    capsulePoly.count = 2;
    return capsulePoly;
}

template <size_t AxisCount>
struct AxisProjections
{
    std::array<float, AxisCount> lows;
    std::array<float, AxisCount> highs;
};

// Projects the polygon on every normal of `reference` at once: the inner loop runs over the axes, so it vectorizes
// while each axis still scans the vertices in order
template <size_t AxisCount>
static AxisProjections<AxisCount> projectOnNormals(const WorldPolygon& polygon, const WorldPolygon& reference)
{
    AxisProjections<AxisCount> projections;
    for (size_t axis = 0; axis < AxisCount; ++axis)
        projections.lows[axis] = projections.highs[axis] = reference.normals[axis].dot(polygon.vertices[0]);
    for (uint8_t i = 1; i < polygon.count; ++i)
    {
        for (size_t axis = 0; axis < AxisCount; ++axis)
        {
            const float projection = reference.normals[axis].dot(polygon.vertices[i]);
            projections.lows[axis] = std::min(projections.lows[axis], projection);
            projections.highs[axis] = std::max(projections.highs[axis], projection);
        }
    }
    return projections;
}

static Vec2 vertexAverage(const WorldPolygon& polygon)
{
    Vec2 average = polygon.vertices[0];
    for (uint8_t i = 1; i < polygon.count; ++i)
        average += polygon.vertices[i];
    return average / static_cast<float>(polygon.count);
}

// Clipping a convex polygon by a plane adds at most one vertex, so the clipped polygon has at most twice the
// maximum vertex count: the extra room absorbs slightly non convex inputs caused by rounding
struct ClipPolygon
{
    static constexpr size_t capacity = 4 * MAX_POLYGON_VERTICES;

    // Left uninitialized: only the first `count` vertices are ever read
    union
    {
        std::array<Vec2, capacity> vertices;
    };

    size_t count = 0;

    ClipPolygon() {}
};

static void clipWithPlane(const ClipPolygon& input, Vec2 point, Vec2 normal, ClipPolygon& output)
{
    const size_t inputCount = input.count;
    size_t outputCount = 0;
    const auto push = [&output, &outputCount](Vec2 vertex)
    {
        if (outputCount < ClipPolygon::capacity)
            output.vertices[outputCount++] = vertex;
    };

    Vec2 prev = input.vertices[inputCount - 1];
    float previousDistance = normal.dot(prev - point);
    for (size_t i = 0; i < inputCount; ++i)
    {
        const Vec2 curr = input.vertices[i];
        const float currentDistance = normal.dot(curr - point);
        const bool isCurrentInside = currentDistance <= 0.0f;
        const bool isPreviousInside = previousDistance <= 0.0f;
        if (isCurrentInside != isPreviousInside)
        {
            const float interpolationFactor = previousDistance / (previousDistance - currentDistance);
            push(prev + (curr - prev) * interpolationFactor);
        }
        if (isCurrentInside)
            push(curr);
        prev = curr;
        previousDistance = currentDistance;
    }
    output.count = outputCount;
}

static ClipPolygon& polygonIntersection(const WorldPolygon& polygonA,
                                        const WorldPolygon& polygonB,
                                        std::array<ClipPolygon, 2>& buffers)
{
    buffers[0].count = polygonA.count;
    std::copy_n(polygonA.vertices.begin(), polygonA.count, buffers[0].vertices.begin());

    size_t current = 0;
    for (uint8_t i = 0; i < polygonB.count && buffers[current].count != 0; ++i)
    {
        clipWithPlane(buffers[current], polygonB.vertices[i], polygonB.normals[i], buffers[1 - current]);
        current = 1 - current;
    }
    return buffers[current];
}

// The manifold keeps the lowest contacts in lexicographic order, so only those are moved to the front
static void moveLowestVerticesToFront(ClipPolygon& polygon)
{
    for (size_t front = 0; front < std::min<size_t>(polygon.count, MaxManifoldPoints); ++front)
    {
        size_t lowest = front;
        for (size_t i = front + 1; i < polygon.count; ++i)
        {
            if (polygon.vertices[i] < polygon.vertices[lowest])
                lowest = i;
        }
        std::swap(polygon.vertices[front], polygon.vertices[lowest]);
    }
}

// How far the second polygon must move along and against each axis to stop overlapping the first one
template <size_t AxisCount>
struct AxisPushes
{
    std::array<float, AxisCount> alongAxis;
    std::array<float, AxisCount> againstAxis;
    std::array<float, AxisCount> shortest;
};

template <size_t AxisCount>
static AxisPushes<AxisCount> axisPushes(const WorldPolygon& reference,
                                        const std::pair<const WorldPolygon&, const WorldPolygon&> polygons)
{
    const AxisProjections<AxisCount> projectionsA = projectOnNormals<AxisCount>(polygons.first, reference);
    const AxisProjections<AxisCount> projectionsB = projectOnNormals<AxisCount>(polygons.second, reference);
    AxisPushes<AxisCount> pushes;
    for (size_t axis = 0; axis < AxisCount; ++axis)
    {
        pushes.alongAxis[axis] = projectionsA.highs[axis] - projectionsB.lows[axis];
        pushes.againstAxis[axis] = projectionsB.highs[axis] - projectionsA.lows[axis];
        pushes.shortest[axis] = std::min(pushes.alongAxis[axis], pushes.againstAxis[axis]);
    }
    return pushes;
}

// Separating axis test on the normals of `reference`, tracking the smallest penetration: the shortest distance that
// moves the second polygon out of the first along an axis, and the direction of that move
template <size_t AxisCount>
static bool areAxesOverlapping(const WorldPolygon& reference,
                               const std::pair<const WorldPolygon&, const WorldPolygon&> polygons,
                               float& penetration,
                               Vec2& penetrationNormal)
{
    const AxisPushes<AxisCount> pushes = axisPushes<AxisCount>(reference, polygons);
    float bestPenetration = penetration;
    size_t bestAxis = AxisCount;
    for (uint8_t i = 0; i < reference.count; ++i)
    {
        if (pushes.shortest[i] < 0.0f)
            return false;
        if (pushes.shortest[i] < bestPenetration)
        {
            bestPenetration = pushes.shortest[i];
            bestAxis = i;
        }
    }
    if (bestAxis == AxisCount)
        return true;
    penetration = bestPenetration;
    const Vec2 axisNormal = reference.normals[bestAxis];
    penetrationNormal = pushes.alongAxis[bestAxis] <= pushes.againstAxis[bestAxis] ? axisNormal : -axisNormal;
    return true;
}

static bool areAxesOverlapping(const WorldPolygon& reference,
                               const std::pair<const WorldPolygon&, const WorldPolygon&> polygons,
                               float& penetration,
                               Vec2& penetrationNormal)
{
    if (reference.count <= 2)
        return areAxesOverlapping<2>(reference, polygons, penetration, penetrationNormal);
    if (reference.count <= MAX_POLYGON_VERTICES / 2)
        return areAxesOverlapping<MAX_POLYGON_VERTICES / 2>(reference, polygons, penetration, penetrationNormal);
    return areAxesOverlapping<MAX_POLYGON_VERTICES>(reference, polygons, penetration, penetrationNormal);
}

template <size_t AxisCount>
static bool areAxesOverlapping(const WorldPolygon& reference,
                               const WorldPolygon& polygonA,
                               const WorldPolygon& polygonB)
{
    const AxisProjections<AxisCount> projectionsA = projectOnNormals<AxisCount>(polygonA, reference);
    const AxisProjections<AxisCount> projectionsB = projectOnNormals<AxisCount>(polygonB, reference);
    for (uint8_t i = 0; i < reference.count; ++i)
    {
        const float overlap = std::min(projectionsA.highs[i], projectionsB.highs[i]) -
                              std::max(projectionsA.lows[i], projectionsB.lows[i]);
        if (overlap < 0.0f)
            return false;
    }
    return true;
}

static bool areAxesOverlapping(const WorldPolygon& reference,
                               const WorldPolygon& polygonA,
                               const WorldPolygon& polygonB)
{
    if (reference.count <= 2)
        return areAxesOverlapping<2>(reference, polygonA, polygonB);
    if (reference.count <= MAX_POLYGON_VERTICES / 2)
        return areAxesOverlapping<MAX_POLYGON_VERTICES / 2>(reference, polygonA, polygonB);
    return areAxesOverlapping<MAX_POLYGON_VERTICES>(reference, polygonA, polygonB);
}

static Manifold collide(const WorldPolygon& polygonA,
                        const WorldPolygon& polygonB,
                        std::pair<Transform, Transform> transforms)
{
    Manifold manifold{};

    float penetration = std::numeric_limits<float>::max();
    Vec2 normal{1.0f, 0.0f};
    if (!areAxesOverlapping(polygonA, {polygonA, polygonB}, penetration, normal) ||
        !areAxesOverlapping(polygonB, {polygonA, polygonB}, penetration, normal))
        return manifold;
    manifold.normal = normal;

    std::array<ClipPolygon, 2> clipBuffers;
    ClipPolygon& contactVertices = polygonIntersection(polygonA, polygonB, clipBuffers);
    if (contactVertices.count == 0)
    {
        setManifoldPoint(manifold, 0, (vertexAverage(polygonA) + vertexAverage(polygonB)) * 0.5f, transforms);
        manifold.points[0].separation = -penetration;
        manifold.pointCount = 1;
        return manifold;
    }

    moveLowestVerticesToFront(contactVertices);

    const size_t count = std::min<size_t>(contactVertices.count, MaxManifoldPoints);
    for (size_t i = 0; i < count; ++i)
    {
        setManifoldPoint(manifold, i, contactVertices.vertices[i], transforms);
        manifold.points[i].separation = -penetration;
    }
    manifold.pointCount = static_cast<uint8_t>(count);
    return manifold;
}

// --- Polygon vs Polygon ---
Manifold collide(const Polygon& polygonA, Transform transformA, const Polygon& polygonB, Transform transformB)
{
    return collide(toWorld(polygonA, transformA), toWorld(polygonB, transformB), {transformA, transformB});
}

// --- Circle vs Polygon ---
static bool isPointInsidePolygon(Vec2 point, const WorldPolygon& polygon)
{
    for (uint8_t i = 0; i < polygon.count; ++i)
    {
        if (polygon.normals[i].dot(point - polygon.vertices[i]) > 0.0f)
            return false;
    }
    return true;
}

struct BoundaryPoint
{
    Vec2 point{0.0f, 0.0f};
    Vec2 offset{0.0f, 0.0f};
    float distanceSqr = std::numeric_limits<float>::max();
    uint8_t edge = 0;
    bool isInsideEdge = false;
    bool isFound = false;

    // Only needed when the query point is inside the polygon or on its boundary, so it is computed on demand
    Vec2 normal(const WorldPolygon& polygon) const
    {
        if (!isFound)
            return Vec2{1.0f, 0.0f};
        return !isInsideEdge && offset.lengthSqr() > kEpsilon * kEpsilon ? offset.normalize() : polygon.normals[edge];
    }
};

static Vec2 edgeClosestPoint(Vec2 v1, Vec2 v2, Vec2 point, float& edgeParam)
{
    const Vec2 edge = v2 - v1;
    const float edgeLenSq = edge.lengthSqr();

    edgeParam = 0.0f;
    if (edgeLenSq > 0.0f)
        edgeParam = std::clamp((point - v1).dot(edge) / edgeLenSq, 0.0f, 1.0f);
    return v1 + edge * edgeParam;
}

static BoundaryPoint closestBoundaryPoint(const WorldPolygon& polygon, Vec2 point)
{
    BoundaryPoint closest;
    for (uint8_t i = 0; i < polygon.count; ++i)
    {
        float edgeParam;
        const Vec2 v2 = polygon.vertices[i + 1 == polygon.count ? 0 : i + 1];
        const Vec2 pointOnEdge = edgeClosestPoint(polygon.vertices[i], v2, point, edgeParam);
        const Vec2 delta = point - pointOnEdge;
        const float distSq = delta.lengthSqr();
        const bool isCloser = distSq < closest.distanceSqr;
        closest.distanceSqr = isCloser ? distSq : closest.distanceSqr;
        closest.point = isCloser ? pointOnEdge : closest.point;
        closest.offset = isCloser ? delta : closest.offset;
        closest.edge = isCloser ? i : closest.edge;
        closest.isInsideEdge = isCloser ? edgeParam > 0.0f && edgeParam < 1.0f : closest.isInsideEdge;
        closest.isFound = closest.isFound || isCloser;
    }
    return closest;
}

Manifold collide(const Polygon& polygon, Transform transformA, const Circle& circle, Transform transformB)
{
    Manifold manifold{};

    const Vec2 center = transformB.apply(circle.center);
    const WorldPolygon worldPolygon = toWorld(polygon, transformA);
    const BoundaryPoint closest = closestBoundaryPoint(worldPolygon, center);

    const bool isInside = isPointInsidePolygon(center, worldPolygon);
    if (!isInside && closest.distanceSqr > circle.radius * circle.radius)
        return manifold;

    const float distance = std::sqrt(closest.distanceSqr);
    Vec2 normal = (center - closest.point) * (1.0f / distance);
    if (isInside)
        normal = worldPolygon.normals[closest.edge];
    else if (!(distance > kEpsilon))
        normal = closest.normal(worldPolygon);

    const Vec2 contactB = center - normal * circle.radius;
    manifold.normal = normal;
    setManifoldPoint(manifold, 0, (closest.point + contactB) * 0.5f, {transformA, transformB});
    manifold.points[0].separation = isInside ? -(circle.radius + distance) : (distance - circle.radius);
    manifold.pointCount = 1;

    return manifold;
}

Manifold collide(const Circle& circle, Transform transformA, const Polygon& polygon, Transform transformB)
{
    auto manifold = collide(polygon, transformB, circle, transformA);
    manifold.reverse();
    return manifold;
}

// --- Capsule vs Polygon ---
struct WorldCapsule
{
    Vec2 start;
    Vec2 end;
    float radius;
};

static WorldCapsule toWorld(const Capsule& capsule, Transform transform)
{
    return {transform.apply(capsule.center1), transform.apply(capsule.center2), capsule.radius};
}

struct SegmentPolygonClosestPoints
{
    Vec2 onSegment{};
    Vec2 onPolygon{};
    float distanceSqr = std::numeric_limits<float>::max();

    void keepIfCloser(Vec2 segmentPoint, Vec2 polygonPoint)
    {
        const float candidateSqr = (polygonPoint - segmentPoint).lengthSqr();
        const bool isCloser = candidateSqr < distanceSqr;
        distanceSqr = isCloser ? candidateSqr : distanceSqr;
        onSegment = isCloser ? segmentPoint : onSegment;
        onPolygon = isCloser ? polygonPoint : onPolygon;
    }
};

// Closest points of a segment and a polygon that do not overlap: in 2D one of them is always a vertex
static SegmentPolygonClosestPoints closestPoints(const WorldCapsule& capsule, const WorldPolygon& polygon)
{
    SegmentPolygonClosestPoints closest;
    float edgeParam;
    for (uint8_t i = 0; i < polygon.count; ++i)
    {
        const Vec2 v1 = polygon.vertices[i];
        const Vec2 v2 = polygon.vertices[i + 1 == polygon.count ? 0 : i + 1];
        closest.keepIfCloser(capsule.start, edgeClosestPoint(v1, v2, capsule.start, edgeParam));
        closest.keepIfCloser(capsule.end, edgeClosestPoint(v1, v2, capsule.end, edgeParam));
        closest.keepIfCloser(edgeClosestPoint(capsule.start, capsule.end, v1, edgeParam), v1);
    }
    return closest;
}

static uint8_t mostAlignedEdge(const WorldPolygon& polygon, Vec2 direction)
{
    uint8_t bestEdge = 0;
    for (uint8_t i = 1; i < polygon.count; ++i)
    {
        if (polygon.normals[i].dot(direction) > polygon.normals[bestEdge].dot(direction))
            bestEdge = i;
    }
    return bestEdge;
}

// Range of the segment parameter whose points project inside the edge
static std::pair<float, float> segmentRangeOverEdge(const WorldCapsule& capsule, Vec2 edgeStart, Vec2 edge)
{
    const float edgeLengthSqr = edge.lengthSqr();
    const float startParam = (capsule.start - edgeStart).dot(edge) / edgeLengthSqr;
    const float paramDelta = (capsule.end - edgeStart).dot(edge) / edgeLengthSqr - startParam;
    if (std::abs(paramDelta) <= kEpsilon)
        return startParam >= 0.0f && startParam <= 1.0f ? std::pair{0.0f, 1.0f} : std::pair{1.0f, 0.0f};

    const float atEdgeStart = -startParam / paramDelta;
    const float atEdgeEnd = (1.0f - startParam) / paramDelta;
    return {std::max(0.0f, std::min(atEdgeStart, atEdgeEnd)), std::min(1.0f, std::max(atEdgeStart, atEdgeEnd))};
}

// Contacts of a rounded segment over a polygon edge: the ends of the part of the segment above the edge that are
// within reach of the radius
static uint8_t addEdgeContacts(const WorldCapsule& capsule,
                               const std::pair<const WorldPolygon&, uint8_t> polygonEdge,
                               Manifold& manifold)
{
    const auto& [polygon, edge] = polygonEdge;
    const Vec2 edgeStart = polygon.vertices[edge];
    const Vec2 edgeNormal = polygon.normals[edge];
    const auto [low, high] =
        segmentRangeOverEdge(capsule, edgeStart, polygon.vertices[(edge + 1) % polygon.count] - edgeStart);

    uint8_t count = 0;
    for (const float param : {low, high})
    {
        const Vec2 point = capsule.start + (capsule.end - capsule.start) * param;
        const float distance = (point - edgeStart).dot(edgeNormal);
        if (low > high || distance > capsule.radius || (count == 1 && high - low <= kEpsilon))
            continue;
        manifold.points[count].point = point - edgeNormal * ((capsule.radius + distance) * 0.5f);
        manifold.points[count].separation = distance - capsule.radius;
        ++count;
    }
    return count;
}

// Contact of a rounded segment whose core is outside the polygon but within reach of its radius
static Manifold collideRoundedSegment(const WorldCapsule& capsule,
                                      const WorldPolygon& polygon,
                                      std::pair<Transform, Transform> transforms)
{
    Manifold manifold{};
    const SegmentPolygonClosestPoints closest = closestPoints(capsule, polygon);
    if (closest.distanceSqr > capsule.radius * capsule.radius)
        return manifold;

    const float distance = std::sqrt(closest.distanceSqr);
    const Vec2 delta = closest.onPolygon - closest.onSegment;
    manifold.normal =
        distance > kEpsilon ? delta * (1.0f / distance) : (vertexAverage(polygon) - closest.onSegment).normalize();

    // Resting on an edge gives up to two contacts, touching a vertex gives one. Near a vertex the edge contacts can
    // miss the closest point: they are only kept if one of them is as deep
    const uint8_t edge = mostAlignedEdge(polygon, -manifold.normal);
    if (polygon.normals[edge].dot(-manifold.normal) >= 1.0f - kEdgeAlignmentTolerance)
        manifold.pointCount = addEdgeContacts(capsule, {polygon, edge}, manifold);
    const auto isAsDeep = [&](const ManifoldPoint& point)
    { return point.separation <= distance - capsule.radius + kDepthTolerance; };
    if (std::none_of(manifold.points, manifold.points + manifold.pointCount, isAsDeep))
    {
        manifold.points[0].point = (closest.onSegment + manifold.normal * capsule.radius + closest.onPolygon) * 0.5f;
        manifold.points[0].separation = distance - capsule.radius;
        manifold.pointCount = 1;
    }

    for (uint8_t i = 0; i < manifold.pointCount; ++i)
        setManifoldPoint(manifold, i, manifold.points[i].point, transforms);
    return manifold;
}

Manifold collide(const Capsule& capsule, Transform transformA, const Polygon& polygon, Transform transformB)
{
    const WorldPolygon worldPolygon = toWorld(polygon, transformB);
    Manifold manifold =
        collide(toWorld(capsuleCorePolygon(capsule), transformA), worldPolygon, {transformA, transformB});
    if (manifold.isColliding())
    {
        // Every axis of the core moves by the radius
        for (uint8_t i = 0; i < manifold.pointCount; ++i)
            manifold.points[i].separation -= capsule.radius;
        return manifold;
    }

    if (capsule.radius <= 0.0f)
        return manifold;
    return collideRoundedSegment(toWorld(capsule, transformA), worldPolygon, {transformA, transformB});
}

Manifold collide(const Polygon& polygon, Transform transformA, const Capsule& capsule, Transform transformB)
{
    auto manifold = collide(capsule, transformB, polygon, transformA);
    manifold.reverse();
    return manifold;
}

// --- Polygon vs Segment ---
Manifold collide(const Polygon& polygon, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return collide(polygon, transformA, segCap, transformB);
}

Manifold collide(const Segment& segment, Transform transformA, const Polygon& polygon, Transform transformB)
{
    auto manifold = collide(polygon, transformB, segment, transformA);
    manifold.reverse();
    return manifold;
}

bool areColliding(const Circle& circleA, Transform transformA, const Circle& circleB, Transform transformB)
{
    const Vec2 centerA = transformA.apply(circleA.center);
    const Vec2 centerB = transformB.apply(circleB.center);
    const float distSq = (centerB - centerA).lengthSqr();
    const float radius = circleA.radius + circleB.radius;
    return distSq <= (radius + kEpsilon) * (radius + kEpsilon);
}

bool areColliding(const Capsule& capsule, Transform transformA, const Circle& circle, Transform transformB)
{
    const Vec2 center1 = transformA.apply(capsule.center1);
    const Vec2 center2 = transformA.apply(capsule.center2);
    const Vec2 centerCircle = transformB.apply(circle.center);

    const Vec2 segment = center2 - center1;
    const float segmentLengthSqr = segment.lengthSqr();
    float projection = 0.0f;
    if (segmentLengthSqr > 0.0f)
    {
        projection = (centerCircle - center1).dot(segment) / segmentLengthSqr;
        projection = std::clamp(projection, 0.0f, 1.0f);
    }
    const Vec2 closest = center1 + segment * projection;

    const Vec2 delta = centerCircle - closest;
    const float distanceSqr = delta.lengthSqr();
    const float sumRadius = capsule.radius + circle.radius;

    return distanceSqr <= (sumRadius + kEpsilon) * (sumRadius + kEpsilon);
}

bool areColliding(const Circle& circle, Transform transformA, const Capsule& capsule, Transform transformB)
{
    return areColliding(capsule, transformB, circle, transformA);
}

bool areColliding(const Capsule& capsuleA, Transform transformA, const Capsule& capsuleB, Transform transformB)
{
    const CapsuleCore coreA = toWorldCore(capsuleA, transformA);
    const CapsuleCore coreB = toWorldCore(capsuleB, transformB);
    const auto [pointA, pointB] = closestCorePoints(coreA, coreB);
    const float radius = capsuleA.radius + capsuleB.radius;
    return doCoresCross(coreA, coreB) || (pointB - pointA).lengthSqr() <= (radius + kEpsilon) * (radius + kEpsilon);
}

bool areColliding(const Segment& segmentA, Transform transformA, const Segment& segmentB, Transform transformB)
{
    Capsule capA{segmentA.start, segmentA.end, 0.0f};
    Capsule capB{segmentB.start, segmentB.end, 0.0f};
    return areColliding(capA, transformA, capB, transformB);
}

bool areColliding(const Circle& circle, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule cap{segment.start, segment.end, 0.0f};
    return areColliding(cap, transformB, circle, transformA);
}

bool areColliding(const Segment& segment, Transform transformA, const Circle& circle, Transform transformB)
{
    Capsule cap{segment.start, segment.end, 0.0f};
    return areColliding(cap, transformA, circle, transformB);
}

bool areColliding(const Capsule& capsule, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return areColliding(capsule, transformA, segCap, transformB);
}

bool areColliding(const Segment& segment, Transform transformA, const Capsule& capsule, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return areColliding(capsule, transformB, segCap, transformA);
}

static bool areColliding(const WorldPolygon& polygonA, const WorldPolygon& polygonB)
{
    return areAxesOverlapping(polygonA, polygonA, polygonB) && areAxesOverlapping(polygonB, polygonA, polygonB);
}

bool areColliding(const Polygon& polygonA, Transform transformA, const Polygon& polygonB, Transform transformB)
{
    return areColliding(toWorld(polygonA, transformA), toWorld(polygonB, transformB));
}

bool areColliding(const Polygon& polygon, Transform transformA, const Circle& circle, Transform transformB)
{
    const Vec2 center = transformB.apply(circle.center);
    const WorldPolygon worldPolygon = toWorld(polygon, transformA);

    if (isPointInsidePolygon(center, worldPolygon))
        return true;

    for (uint8_t i = 0; i < worldPolygon.count; ++i)
    {
        float edgeParam;
        const Vec2 v2 = worldPolygon.vertices[(i + 1) % worldPolygon.count];
        const Vec2 pointOnEdge = edgeClosestPoint(worldPolygon.vertices[i], v2, center, edgeParam);
        if ((center - pointOnEdge).lengthSqr() <= circle.radius * circle.radius)
            return true;
    }

    return false;
}

bool areColliding(const Circle& circle, Transform transformA, const Polygon& polygon, Transform transformB)
{
    return areColliding(polygon, transformB, circle, transformA);
}

bool areColliding(const Capsule& capsule, Transform transformA, const Polygon& polygon, Transform transformB)
{
    const WorldPolygon worldPolygon = toWorld(polygon, transformB);
    if (areColliding(toWorld(capsuleCorePolygon(capsule), transformA), worldPolygon))
        return true;

    const float radiusSqr = capsule.radius * capsule.radius;
    return capsule.radius > 0.0f && closestPoints(toWorld(capsule, transformA), worldPolygon).distanceSqr <= radiusSqr;
}

bool areColliding(const Polygon& polygon, Transform transformA, const Capsule& capsule, Transform transformB)
{
    return areColliding(capsule, transformB, polygon, transformA);
}

bool areColliding(const Polygon& polygon, Transform transformA, const Segment& segment, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return areColliding(polygon, transformA, segCap, transformB);
}

bool areColliding(const Segment& segment, Transform transformA, const Polygon& polygon, Transform transformB)
{
    Capsule segCap{segment.start, segment.end, 0.0f};
    return areColliding(polygon, transformB, segCap, transformA);
}

} // namespace c2d

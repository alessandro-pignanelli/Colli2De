#include <colli2de/Shapes.hpp>
#include <colli2de/Constants.hpp>
#include <colli2de/Vec2.hpp>
#include <colli2de/internal/utils/Debug.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace c2d
{

namespace
{

using HullPoints = std::array<Vec2, 2 * MAX_POLYGON_VERTICES>;

// Positive when origin, first and second turn counter-clockwise
float turn(Vec2 origin, Vec2 first, Vec2 second)
{
    return (first - origin).cross(second - origin);
}

void appendKeepingLeftTurns(HullPoints& hull, size_t& hullSize, size_t minimumSize, Vec2 point)
{
    while (hullSize >= minimumSize && turn(hull[hullSize - 2], hull[hullSize - 1], point) <= 0.0f)
        --hullSize;
    hull[hullSize++] = point;
}

// Andrew's monotone chain: the hull runs counter-clockwise without duplicate or collinear points
size_t computeHull(const std::initializer_list<Vec2>& points, HullPoints& hull)
{
    std::array<Vec2, MAX_POLYGON_VERTICES> sorted{};
    std::copy(points.begin(), points.end(), sorted.begin());
    const size_t pointCount = points.size();
    std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(pointCount));

    size_t hullSize = 0;
    for (size_t index = 0; index < pointCount; ++index)
        appendKeepingLeftTurns(hull, hullSize, 2, sorted[index]);
    const size_t lowerHullSize = hullSize + 1;
    for (size_t index = pointCount - 1; index-- > 0;)
        appendKeepingLeftTurns(hull, hullSize, lowerHullSize, sorted[index]);
    return hullSize - 1; // The last point closes the hull on the first one
}

// Index of the hull vertex given first among the points, so that valid polygons keep their vertex order
size_t firstGivenHullVertex(const std::initializer_list<Vec2>& points, const HullPoints& hull, size_t hullSize)
{
    for (const Vec2 point : points)
        for (size_t index = 0; index < hullSize; ++index)
            if (hull[index] == point)
                return index;
    return 0;
}

} // namespace

// --- Create a rectangle (box) centered at `center`, with given half extents and rotation ---
Polygon makeRectangle(Vec2 center, float halfWidth, float halfHeight, float angle)
{
    C2D_DEBUG_ASSERT(halfWidth > 0.0f && halfHeight > 0.0f);

    Polygon poly;
    poly.count = 4;

    const float cosA = std::cos(angle);
    const float sinA = std::sin(angle);

    // Local corners
    const std::array<Vec2, 4> corners = {Vec2{-halfWidth, -halfHeight},
                                         Vec2{halfWidth, -halfHeight},
                                         Vec2{halfWidth, halfHeight},
                                         Vec2{-halfWidth, halfHeight}};

    // Transform corners to world
    for (uint8_t i = 0; i < 4; ++i)
    {
        const float x = corners[i].x * cosA - corners[i].y * sinA + center.x;
        const float y = corners[i].x * sinA + corners[i].y * cosA + center.y;
        poly.vertices[i] = Vec2{x, y};
    }

    poly.computeNormals();

    return poly;
}

// --- Create a triangle from three points ---
Polygon makeTriangle(Vec2 v0, Vec2 v1, Vec2 v2)
{
    const float winding = turn(v0, v1, v2);
    C2D_DEBUG_ASSERT(winding != 0.0f, "A triangle needs three vertices that are not aligned");
    if (winding < 0.0f)
        std::swap(v1, v2);

    Polygon poly;
    poly.count = 3;
    poly.vertices[0] = v0;
    poly.vertices[1] = v1;
    poly.vertices[2] = v2;
    poly.computeNormals();
    return poly;
}

// --- Create a regular convex n-gon (centered at `center`, given radius, n >= 3) ---
Polygon makeRegularPolygon(uint8_t n, Vec2 center, float radius, float rotationAngle)
{
    C2D_DEBUG_ASSERT(n >= 3 && n <= MAX_POLYGON_VERTICES);

    Polygon poly;
    poly.count = n;

    const float step = 2.0f * PI / float(n);
    for (uint8_t i = 0; i < n; ++i)
    {
        const float theta = rotationAngle + step * i;
        poly.vertices[i] = center + radius * Vec2{std::cos(theta), std::sin(theta)};
    }

    poly.computeNormals();

    return poly;
}

// --- Convex hull of a list of points, counter-clockwise ---
Polygon makePolygon(const std::initializer_list<Vec2>& points)
{
    C2D_DEBUG_ASSERT(points.size() >= 3 && points.size() <= MAX_POLYGON_VERTICES);
    HullPoints hull{};
    const size_t hullSize = computeHull(points, hull);
    C2D_DEBUG_ASSERT(hullSize >= 3, "A polygon needs three points that are not aligned");

    const size_t firstVertex = firstGivenHullVertex(points, hull, hullSize);
    Polygon poly;
    poly.count = static_cast<uint8_t>(hullSize);
    for (size_t index = 0; index < hullSize; ++index)
        poly.vertices[index] = hull[(firstVertex + index) % hullSize];
    poly.computeNormals();
    return poly;
}

} // namespace c2d

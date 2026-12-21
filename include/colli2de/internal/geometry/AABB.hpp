#pragma once

#include <colli2de/Ray.hpp>
#include <colli2de/Vec2.hpp>

#include <algorithm>
#include <format>
#include <limits>
#include <optional>
#include <string>
#include <utility>

namespace c2d::detail
{

struct AABB
{
    Vec2 min;
    Vec2 max;

    AABB() = default;

    constexpr AABB(Vec2 min, Vec2 max) : min{min}, max{max} {}

    static constexpr AABB fromCenter(Vec2 center, Vec2 halfSize)
    {
        return AABB{center - halfSize, center + halfSize};
    }

    // Returns the smallest AABB that contains both a and b
    static constexpr AABB combine(AABB a, AABB b)
    {
        return AABB{Vec2{std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y)},
                    Vec2{std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y)}};
    }

    constexpr Vec2 center() const
    {
        return (min + max) * 0.5f;
    }

    constexpr Vec2 size() const
    {
        return max - min;
    }

    constexpr bool contains(Vec2 point) const
    {
        return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
    }

    constexpr bool contains(AABB other) const
    {
        return min.x <= other.min.x && min.y <= other.min.y && max.x >= other.max.x && max.y >= other.max.y;
    }

    constexpr bool intersects(AABB other) const
    {
        return min.x <= other.max.x && max.x >= other.min.x && min.y <= other.max.y && max.y >= other.min.y;
    }

    // Returns the intersection times of the ray with this AABB
    // Times are fractions of the total ray length (slab method: https://en.wikipedia.org/wiki/Slab_method)
    std::optional<std::pair<float, float>> intersects(Ray ray) const
    {
        return intersectSlabs(ray.start, ray.end - ray.start, 1.0f);
    }

    std::optional<std::pair<float, float>> intersects(InfiniteRay ray) const
    {
        return intersectSlabs(ray.start, ray.direction, std::numeric_limits<float>::max());
    }

    constexpr void fatten(float margin)
    {
        min.x -= margin;
        min.y -= margin;
        max.x += margin;
        max.y += margin;
    }

    constexpr void fatten(Vec2 displacement)
    {
        // Grow min by negative displacement
        if (displacement.x < 0.0f)
            min.x += displacement.x;
        else
            max.x += displacement.x;

        if (displacement.y < 0.0f)
            min.y += displacement.y;
        else
            max.y += displacement.y;
    }

    constexpr void fatten(float margin, Vec2 displacement)
    {
        fatten(margin);
        fatten(displacement);
    }

    constexpr AABB fattened(float margin) const
    {
        return AABB{Vec2{min.x - margin, min.y - margin}, Vec2{max.x + margin, max.y + margin}};
    }

    constexpr AABB fattened(Vec2 displacement) const
    {
        AABB result = *this;
        result.fatten(displacement);
        return result;
    }

    constexpr AABB fattened(float margin, Vec2 displacement) const
    {
        AABB result = fattened(margin);
        result.fatten(displacement);
        return result;
    }

    constexpr void translate(Vec2 direction)
    {
        min += direction;
        max += direction;
    }

    constexpr AABB translated(Vec2 direction) const
    {
        return AABB{Vec2{min.x + direction.x, min.y + direction.y}, Vec2{max.x + direction.x, max.y + direction.y}};
    }

    constexpr void expandToInclude(Vec2 point)
    {
        min.x = std::min(min.x, point.x);
        min.y = std::min(min.y, point.y);
        max.x = std::max(max.x, point.x);
        max.y = std::max(max.y, point.y);
    }

    constexpr AABB expandedToInclude(Vec2 point) const
    {
        return AABB{Vec2{std::min(min.x, point.x), std::min(min.y, point.y)},
                    Vec2{std::max(max.x, point.x), std::max(max.y, point.y)}};
    }

    constexpr float perimeter() const
    {
        const float wx = max.x - min.x;
        const float wy = max.y - min.y;
        return 2.0f * (wx + wy);
    }

    std::string toString() const
    {
        return std::format("AABB({}, {})", min, max);
    }

    constexpr AABB operator+(Vec2 offset) const
    {
        return translated(offset);
    }

    constexpr AABB operator-(Vec2 offset) const
    {
        return AABB{Vec2{min.x - offset.x, min.y - offset.y}, Vec2{max.x - offset.x, max.y - offset.y}};
    }

    constexpr AABB& operator+=(Vec2 offset)
    {
        min += offset;
        max += offset;
        return *this;
    }

    constexpr AABB& operator-=(Vec2 offset)
    {
        min -= offset;
        max -= offset;
        return *this;
    }

    constexpr Vec2 operator+(AABB other) const
    {
        return Vec2{min.x + other.min.x, min.y + other.min.y};
    }

    constexpr Vec2 operator-(AABB other) const
    {
        return Vec2{min.x - other.min.x, min.y - other.min.y};
    }

    constexpr bool operator==(const AABB& other) const
    {
        return min == other.min && max == other.max;
    }

    constexpr bool operator!=(const AABB& other) const
    {
        return !(*this == other);
    }

    // Bitwise-exact comparison (operator== is epsilon based)
    constexpr bool isIdentical(const AABB& other) const
    {
        return min.x == other.min.x && min.y == other.min.y && max.x == other.max.x && max.y == other.max.y;
    }

  private:
    static constexpr float parallelEpsilon = 1e-8f;

    // Clips [entryTime, exitTime] against the slab [slabMin, slabMax] along one axis.
    // Returns false when the ray misses the slab.
    static constexpr bool clipSlab(
        float origin, float direction, float slabMin, float slabMax, float& entryTime, float& exitTime)
    {
        if (std::abs(direction) < parallelEpsilon)
            return origin >= slabMin && origin <= slabMax;

        const float inverseDirection = 1.0f / direction;
        float entryPoint = (slabMin - origin) * inverseDirection;
        float exitPoint = (slabMax - origin) * inverseDirection;
        if (inverseDirection < 0.0f)
            std::swap(entryPoint, exitPoint);

        entryTime = std::max(entryTime, entryPoint);
        exitTime = std::min(exitTime, exitPoint);
        return !(exitTime < entryTime);
    }

    std::optional<std::pair<float, float>> intersectSlabs(Vec2 origin, Vec2 direction, float maxTime) const
    {
        float entryTime = 0.0f;
        float exitTime = maxTime;
        if (!clipSlab(origin.x, direction.x, min.x, max.x, entryTime, exitTime))
            return std::nullopt;
        if (!clipSlab(origin.y, direction.y, min.y, max.y, entryTime, exitTime))
            return std::nullopt;
        return std::make_pair(entryTime, exitTime);
    }
};

static_assert(std::is_trivially_copyable_v<AABB>, "AABB must be trivially copyable");

// A ray prepared for repeated AABB slab tests (e.g. while traversing a tree): the inverse direction
// is computed once instead of once per box. Results are identical to AABB::intersects.
class PrecomputedRay
{
  public:
    explicit PrecomputedRay(Ray ray) : PrecomputedRay(ray.start, ray.end - ray.start, 1.0f) {}

    explicit PrecomputedRay(InfiniteRay ray)
        : PrecomputedRay(ray.start, ray.direction, std::numeric_limits<float>::max())
    {
    }

    bool intersects(const AABB& box, float& entryTime, float& exitTime) const
    {
        entryTime = 0.0f;
        exitTime = mMaxTime;
        return clip(mAxisX, box.min.x, box.max.x, entryTime, exitTime) &&
               clip(mAxisY, box.min.y, box.max.y, entryTime, exitTime);
    }

  private:
    struct Axis
    {
        float origin;
        float inverseDirection;
        bool isParallel;
    };

    static constexpr float parallelEpsilon = 1e-8f;

    Axis mAxisX;
    Axis mAxisY;
    float mMaxTime;

    PrecomputedRay(Vec2 origin, Vec2 direction, float maxTime)
        : mAxisX(makeAxis(origin.x, direction.x)),
          mAxisY(makeAxis(origin.y, direction.y)),
          mMaxTime(maxTime)
    {
    }

    static Axis makeAxis(float origin, float direction)
    {
        const bool isParallel = std::abs(direction) < parallelEpsilon;
        return Axis{origin, isParallel ? 0.0f : 1.0f / direction, isParallel};
    }

    static bool clip(const Axis& axis, float slabMin, float slabMax, float& entryTime, float& exitTime)
    {
        if (axis.isParallel)
            return axis.origin >= slabMin && axis.origin <= slabMax;

        float entryPoint = (slabMin - axis.origin) * axis.inverseDirection;
        float exitPoint = (slabMax - axis.origin) * axis.inverseDirection;
        if (axis.inverseDirection < 0.0f)
            std::swap(entryPoint, exitPoint);

        entryTime = std::max(entryTime, entryPoint);
        exitTime = std::min(exitTime, exitPoint);
        return !(exitTime < entryTime);
    }
};

#ifdef C2D_USE_CEREAL
template <class Archive>
void serialize(Archive& archive, AABB& aabb)
{
    archive(aabb.min, aabb.max);
}
#endif

} // namespace c2d::detail

// Specialization for std::formatter to allow formatted output of AABB
template <>
struct std::formatter<c2d::detail::AABB> : std::formatter<std::string>
{
    template <typename FormatContext>
    auto format(c2d::detail::AABB aabb, FormatContext& ctx) const
    {
        return std::formatter<std::string>::format(aabb.toString(), ctx);
    }
};

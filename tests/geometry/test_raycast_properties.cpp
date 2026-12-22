#include "utils/RandomShapes.hpp"

#include <colli2de/Collision.hpp>
#include <colli2de/Raycast.hpp>

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <format>
#include <optional>
#include <string>

using namespace c2d;
using namespace c2d::testing;

namespace
{

constexpr uint32_t raysPerShape = 1500;
constexpr uint32_t samplesAlongRay = 64;
constexpr float boundaryTolerance = 1e-3f;
constexpr float infiniteRayLength = 1000.0f;

template <IsShape Shape>
struct RayCase
{
    Shape shape;
    Transform transform;
    Ray ray;

    Vec2 pointAt(float time) const
    {
        return ray.start + (ray.end - ray.start) * time;
    }

    bool isNearOrInside(Vec2 point) const
    {
        return areColliding(Circle{{0.0f, 0.0f}, boundaryTolerance}, Transform{point, 0.0f}, shape, transform);
    }

    bool isDeepInside(Vec2 point) const
    {
        const Manifold manifold = collide(Circle{{0.0f, 0.0f}, 0.0f}, Transform{point, 0.0f}, shape, transform);
        return manifold.isColliding() && manifold.points[0].separation < -boundaryTolerance;
    }

    bool isGrazing() const
    {
        const Segment raySegment{ray.start, ray.end};
        const Capsule rayCapsule{ray.start, ray.end, boundaryTolerance};
        const Transform identity{};
        return areColliding(raySegment, identity, shape, transform) !=
               areColliding(rayCapsule, identity, shape, transform);
    }

    std::string describe() const
    {
        return std::format("{} at {}, ray from {} to {}", shape, transform, ray.start, ray.end);
    }
};

template <IsShape Shape, typename Check>
void forEachRandomRay(uint32_t seed, Check&& check)
{
    DeterministicRNG rng(seed);
    for (uint32_t rayIndex = 0; rayIndex < raysPerShape; ++rayIndex)
    {
        const Shape shape = randomShape<Shape>(rng);
        const Transform transform = randomTransform(rng, 1.0f);
        const Ray ray{randomPoint(rng, 3.0f), randomPoint(rng, 3.0f)};
        check(RayCase<Shape>{shape, transform, ray});
    }
}

template <typename Check>
void forEachShapeTypeRay(Check&& check)
{
    forEachShapeType(1000,
                     [&]<typename Shape>(uint32_t seed)
                     {
                         forEachRandomRay<Shape>(seed,
                                                 [&](const RayCase<Shape>& rayCase)
                                                 {
                                                     INFO(rayCase.describe());
                                                     check(rayCase,
                                                           raycast(rayCase.shape, rayCase.transform, rayCase.ray));
                                                 });
                     });
}

} // namespace

TEST_CASE("Rays hit exactly the shapes their segment touches", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto& rayCase, const std::optional<std::pair<float, float>>& hit)
        {
            if (rayCase.isGrazing())
                return;
            const Segment raySegment{rayCase.ray.start, rayCase.ray.end};
            CHECK(hit.has_value() == areColliding(raySegment, Transform{}, rayCase.shape, rayCase.transform));
        });
}

TEST_CASE("Ray hit times are ordered fractions of the ray", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto&, const std::optional<std::pair<float, float>>& hit)
        {
            if (!hit)
                return;
            CHECK(hit->first >= 0.0f);
            CHECK(hit->first <= hit->second);
            CHECK(hit->second <= 1.0f);
        });
}

TEST_CASE("Rays enter and exit shapes on their boundary", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto& rayCase, const std::optional<std::pair<float, float>>& hit)
        {
            if (!hit)
                return;
            const auto [entryTime, exitTime] = *hit;
            CHECK(rayCase.isNearOrInside(rayCase.pointAt(entryTime)));
            CHECK(rayCase.isNearOrInside(rayCase.pointAt(exitTime)));
            if (entryTime > 0.0f)
                CHECK_FALSE(rayCase.isDeepInside(rayCase.pointAt(entryTime)));
            if (exitTime < 1.0f)
                CHECK_FALSE(rayCase.isDeepInside(rayCase.pointAt(exitTime)));
        });
}

TEST_CASE("Rays are inside shapes only between their entry and exit times", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto& rayCase, const std::optional<std::pair<float, float>>& hit)
        {
            for (uint32_t sample = 0; sample <= samplesAlongRay; ++sample)
            {
                const float time = static_cast<float>(sample) / samplesAlongRay;
                const bool isBetweenHits = hit && time >= hit->first && time <= hit->second;
                INFO(std::format("time {}", time));
                if (isBetweenHits)
                    CHECK(rayCase.isNearOrInside(rayCase.pointAt(time)));
                else
                    CHECK_FALSE(rayCase.isDeepInside(rayCase.pointAt(time)));
            }
        });
}

TEST_CASE("Reversed rays hit shapes over the same stretch", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto& rayCase, const std::optional<std::pair<float, float>>& hit)
        {
            const Ray reversed{rayCase.ray.end, rayCase.ray.start};
            const auto reversedHit = raycast(rayCase.shape, rayCase.transform, reversed);
            if (rayCase.isGrazing())
                return;
            REQUIRE(hit.has_value() == reversedHit.has_value());
            if (!hit)
                return;
            CHECK(std::abs(reversedHit->first - (1.0f - hit->second)) < boundaryTolerance);
            CHECK(std::abs(reversedHit->second - (1.0f - hit->first)) < boundaryTolerance);
        });
}

TEST_CASE("Infinite rays hit shapes like very long rays", "[raycast][properties]")
{
    forEachShapeTypeRay(
        [](const auto& rayCase, const std::optional<std::pair<float, float>>&)
        {
            const Vec2 direction = rayCase.ray.end - rayCase.ray.start;
            const InfiniteRay infiniteRay{rayCase.ray.start, direction};
            const Ray longRay{rayCase.ray.start, rayCase.ray.start + direction * infiniteRayLength};
            const auto infiniteHit = raycast(rayCase.shape, rayCase.transform, infiniteRay);
            const auto longHit = raycast(rayCase.shape, rayCase.transform, longRay);
            REQUIRE(infiniteHit.has_value() == longHit.has_value());
            if (!infiniteHit)
                return;
            CHECK(std::abs(infiniteHit->first - longHit->first * infiniteRayLength) < boundaryTolerance);
            CHECK(std::abs(infiniteHit->second - longHit->second * infiniteRayLength) < boundaryTolerance);
        });
}

TEST_CASE("Moving and turning a shape and its ray together keeps the hit times", "[raycast][properties]")
{
    DeterministicRNG sceneRng(77);
    forEachShapeTypeRay(
        [&](const auto& rayCase, const std::optional<std::pair<float, float>>& hit)
        {
            const Transform scene = randomTransform(sceneRng, 10.0f);
            const Transform movedTransform{scene.apply(rayCase.transform.translation),
                                           scene.rotation + rayCase.transform.rotation};
            const Ray movedRay{scene.apply(rayCase.ray.start), scene.apply(rayCase.ray.end)};
            const auto movedHit = raycast(rayCase.shape, movedTransform, movedRay);
            if (rayCase.isGrazing())
                return;
            REQUIRE(hit.has_value() == movedHit.has_value());
            if (!hit)
                return;
            CHECK(std::abs(movedHit->first - hit->first) < boundaryTolerance);
            CHECK(std::abs(movedHit->second - hit->second) < boundaryTolerance);
        });
}

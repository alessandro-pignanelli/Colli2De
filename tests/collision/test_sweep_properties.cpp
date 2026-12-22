#include "utils/RandomShapes.hpp"

#include <colli2de/Collision.hpp>
#include <colli2de/internal/collision/SweepHelpers.hpp>

#include <catch2/catch_test_macros.hpp>
#include <format>
#include <string>

using namespace c2d;
using namespace c2d::testing;

namespace
{

constexpr uint32_t sweepsPerShapePair = 150;
constexpr uint32_t coarseSweepSteps = 8;
constexpr float sweepPrecision = 1.0f / (coarseSweepSteps * 1024.0f);

struct Motion
{
    Transform start;
    Transform end;

    Transform at(float fraction) const
    {
        return detail::interpolate(start, end - start, fraction);
    }
};

Motion randomMotion(DeterministicRNG& rng, float extent)
{
    const Transform start = randomTransform(rng, extent);
    return Motion{start, Transform{randomPoint(rng, extent), start.rotation.angleRadians + rng.nextFloat(-2.0f, 2.0f)}};
}

template <typename ShapeA, typename ShapeB>
struct SweepCase
{
    ShapeA movingShape;
    Motion motion;
    ShapeB targetShape;
    Motion targetMotion;

    bool areCollidingAt(float fraction) const
    {
        return areColliding(movingShape, motion.at(fraction), targetShape, targetMotion.at(fraction));
    }

    bool collidesAtAnyCoarseStep() const
    {
        for (uint32_t step = 0; step <= coarseSweepSteps; ++step)
        {
            if (areCollidingAt(static_cast<float>(step) / coarseSweepSteps))
                return true;
        }
        return false;
    }

    std::string describe() const
    {
        return std::format("{} from {} to {}, {} from {} to {}",
                           movingShape,
                           motion.start,
                           motion.end,
                           targetShape,
                           targetMotion.start,
                           targetMotion.end);
    }
};

template <typename Check>
void forEachRandomSweep(Check&& check)
{
    forEachShapePairType(
        [&]<typename ShapeA, typename ShapeB>(uint32_t seed)
        {
            DeterministicRNG rng(seed + 5000);
            for (uint32_t sweepIndex = 0; sweepIndex < sweepsPerShapePair; ++sweepIndex)
            {
                const ShapeA movingShape = randomShape<ShapeA>(rng);
                const Motion motion = randomMotion(rng, 4.0f);
                const ShapeB targetShape = randomShape<ShapeB>(rng);
                const Motion targetMotion = randomMotion(rng, 2.0f);
                const SweepCase<ShapeA, ShapeB> sweepCase{movingShape, motion, targetShape, targetMotion};
                INFO(sweepCase.describe());
                check(sweepCase);
            }
        });
}

template <typename SweepCaseType>
void checkSweepResult(const SweepCaseType& sweepCase, const std::optional<SweepManifold>& result, bool hasCollided)
{
    REQUIRE(result.has_value() == hasCollided);
    CHECK(result.has_value() == sweepCase.collidesAtAnyCoarseStep());
    if (!result)
        return;
    CHECK(result->fraction >= 0.0f);
    CHECK(result->fraction <= 1.0f);
    CHECK(sweepCase.areCollidingAt(result->fraction));
    CHECK(result->manifold.isColliding());
    if (result->fraction > 0.0f)
        CHECK_FALSE(sweepCase.areCollidingAt(result->fraction - sweepPrecision));
}

} // namespace

TEST_CASE("Sweeping a shape against a resting shape finds the first touch", "[sweep][properties]")
{
    forEachRandomSweep(
        [](auto sweepCase)
        {
            sweepCase.targetMotion.end = sweepCase.targetMotion.start;
            const auto result = sweep(sweepCase.movingShape,
                                      sweepCase.motion.start,
                                      sweepCase.motion.end,
                                      sweepCase.targetShape,
                                      sweepCase.targetMotion.start);
            const bool hasCollided = sweepAreColliding(sweepCase.movingShape,
                                                       sweepCase.motion.start,
                                                       sweepCase.motion.end,
                                                       sweepCase.targetShape,
                                                       sweepCase.targetMotion.start);
            checkSweepResult(sweepCase, result, hasCollided);
        });
}

TEST_CASE("Sweeping two moving shapes finds their first touch", "[sweep][properties]")
{
    forEachRandomSweep(
        [](const auto& sweepCase)
        {
            const auto result = sweep(sweepCase.movingShape,
                                      sweepCase.motion.start,
                                      sweepCase.motion.end,
                                      sweepCase.targetShape,
                                      sweepCase.targetMotion.start,
                                      sweepCase.targetMotion.end);
            const bool hasCollided = sweepAreColliding(sweepCase.movingShape,
                                                       sweepCase.motion.start,
                                                       sweepCase.motion.end,
                                                       sweepCase.targetShape,
                                                       sweepCase.targetMotion.start,
                                                       sweepCase.targetMotion.end);
            checkSweepResult(sweepCase, result, hasCollided);
        });
}

template <typename SweepCaseType, IsRay RayType>
void checkRaySweep(const SweepCaseType& sweepCase, RayType ray)
{
    const auto result = sweep(sweepCase.movingShape, sweepCase.motion.start, sweepCase.motion.end, ray);
    const bool hasCollided =
        sweepAreColliding(sweepCase.movingShape, sweepCase.motion.start, sweepCase.motion.end, ray);
    REQUIRE(result.has_value() == hasCollided);

    bool isHitAtCoarseStep = false;
    for (uint32_t step = 0; step <= coarseSweepSteps; ++step)
    {
        const float fraction = static_cast<float>(step) / coarseSweepSteps;
        isHitAtCoarseStep =
            isHitAtCoarseStep || raycast(sweepCase.movingShape, sweepCase.motion.at(fraction), ray).has_value();
    }
    CHECK(result.has_value() == isHitAtCoarseStep);
    if (!result)
        return;
    CHECK(result->first >= 0.0f);
    CHECK(result->first <= result->second);
}

TEST_CASE("Sweeping a shape across a ray reports the ray hit at the first touch", "[sweep][properties]")
{
    forEachRandomSweep(
        [](const auto& sweepCase)
        {
            const Vec2 rayStart = sweepCase.targetMotion.start.translation;
            const Vec2 rayEnd = sweepCase.targetMotion.end.translation;
            checkRaySweep(sweepCase, Ray{rayStart, rayEnd});
            checkRaySweep(sweepCase, InfiniteRay{rayStart, rayEnd - rayStart});
        });
}

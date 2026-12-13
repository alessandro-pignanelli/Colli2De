#pragma once

// Library-agnostic benchmark scenarios, shared by the Colli2De benchmarks and the
// optional Box2D reference benchmarks so both libraries process identical data.

#include "utils/DeterministicRNG.hpp"

#include <cmath>
#include <cstdint>
#include <vector>

namespace c2d::test::scenario
{

struct Point
{
    float x;
    float y;
};

struct Box
{
    Point min;
    Point max;
};

struct Segment2
{
    Point start;
    Point end;
};

struct Pose
{
    float x;
    float y;
    float angle;
};

struct PosePair
{
    Pose poseA;
    Pose poseB;
};

struct TreeMove
{
    uint32_t proxyIndex;
    float deltaX;
    float deltaY;
};

// Mirrors Box2D v3 "DynamicTree" sample (samples/sample_collision.cpp): proxies laid out on a
// rows x columns grid with a fill probability, random aspect ratios, a fat margin of 0.1, and a
// fraction of proxies moving by a small delta every step.
struct DynamicTreeScenario
{
    static constexpr float aabbMargin = 0.1f;

    std::vector<Box> boxes;
    // Steps come in pairs: the odd step moves the same proxies back by the opposite delta, so the
    // proxy positions are periodic and repeated benchmark iterations stay on comparable data.
    std::vector<std::vector<TreeMove>> steps;
    std::vector<Box> queries;
    std::vector<Segment2> rays;
};

struct DynamicTreeScenarioOptions
{
    int rows = 1000;
    int columns = 1000;
    float fill = 0.25f;
    float ratio = 5.0f;
    float grid = 1.0f;
    float moveFraction = 0.05f;
    float moveDelta = 0.1f;
    int stepPairs = 16;
    int queryCount = 1000;
    float queryHalfExtent = 5.0f;
    int rayCount = 1000;
    float rayLength = 50.0f;
};

inline std::vector<Box> makeGridBoxes(const DynamicTreeScenarioOptions& options, DeterministicRNG& rng)
{
    std::vector<Box> boxes;
    boxes.reserve(static_cast<size_t>(options.rows * options.columns * options.fill * 1.1f));

    float y = -4.0f;
    for (int row = 0; row < options.rows; ++row)
    {
        float x = -40.0f;
        for (int column = 0; column < options.columns; ++column)
        {
            if (rng.next() <= options.fill)
            {
                const float ratio = rng.nextFloat(1.0f, options.ratio);
                const float width = rng.nextFloat(0.1f, 0.5f);
                const bool isWide = rng.next() > 0.5f;
                const float sizeX = isWide ? ratio * width : width;
                const float sizeY = isWide ? width : ratio * width;
                boxes.push_back(Box{{x, y}, {x + sizeX, y + sizeY}});
            }
            x += options.grid;
        }
        y += options.grid;
    }
    return boxes;
}

inline std::vector<std::vector<TreeMove>> makeMoveSteps(const DynamicTreeScenarioOptions& options,
                                                        size_t proxyCount,
                                                        DeterministicRNG& rng)
{
    std::vector<std::vector<TreeMove>> steps;
    steps.reserve(static_cast<size_t>(options.stepPairs) * 2);
    for (int pair = 0; pair < options.stepPairs; ++pair)
    {
        std::vector<TreeMove> forward;
        for (uint32_t proxyIndex = 0; proxyIndex < proxyCount; ++proxyIndex)
        {
            if (rng.next() >= options.moveFraction)
                continue;
            const float deltaX = options.moveDelta * rng.nextFloat(-1.0f, 1.0f);
            const float deltaY = options.moveDelta * rng.nextFloat(-1.0f, 1.0f);
            forward.push_back(TreeMove{proxyIndex, deltaX, deltaY});
        }

        std::vector<TreeMove> backward = forward;
        for (auto& move : backward)
        {
            move.deltaX = -move.deltaX;
            move.deltaY = -move.deltaY;
        }
        steps.push_back(std::move(forward));
        steps.push_back(std::move(backward));
    }
    return steps;
}

inline DynamicTreeScenario makeDynamicTreeScenario(const DynamicTreeScenarioOptions& options, uint32_t seed)
{
    DeterministicRNG rng(seed);
    DynamicTreeScenario scenario;
    scenario.boxes = makeGridBoxes(options, rng);
    scenario.steps = makeMoveSteps(options, scenario.boxes.size(), rng);

    const float worldMinX = -40.0f;
    const float worldMinY = -4.0f;
    const float worldMaxX = worldMinX + options.columns * options.grid;
    const float worldMaxY = worldMinY + options.rows * options.grid;

    scenario.queries.reserve(options.queryCount);
    for (int i = 0; i < options.queryCount; ++i)
    {
        const float centerX = rng.nextFloat(worldMinX, worldMaxX);
        const float centerY = rng.nextFloat(worldMinY, worldMaxY);
        scenario.queries.push_back(Box{{centerX - options.queryHalfExtent, centerY - options.queryHalfExtent},
                                       {centerX + options.queryHalfExtent, centerY + options.queryHalfExtent}});
    }

    scenario.rays.reserve(options.rayCount);
    for (int i = 0; i < options.rayCount; ++i)
    {
        const float startX = rng.nextFloat(worldMinX, worldMaxX);
        const float startY = rng.nextFloat(worldMinY, worldMaxY);
        const float angle = rng.nextFloat(0.0f, 6.28318530718f);
        scenario.rays.push_back(Segment2{{startX, startY},
                                         {startX + options.rayLength * std::cos(angle),
                                          startY + options.rayLength * std::sin(angle)}});
    }
    return scenario;
}

inline DynamicTreeScenario makeDefaultDynamicTreeScenario(uint32_t seed)
{
    return makeDynamicTreeScenario(DynamicTreeScenarioOptions{}, seed);
}

inline DynamicTreeScenario makeSmallDynamicTreeScenario(uint32_t seed)
{
    DynamicTreeScenarioOptions options;
    options.rows = 200;
    options.columns = 200;
    return makeDynamicTreeScenario(options, seed);
}

// Local-space shape dimensions used by the narrow-phase scenarios (all shapes fit a unit circle).
struct NarrowPhaseShapes
{
    static constexpr float circleRadius = 0.5f;
    static constexpr float capsuleHalfLength = 0.5f;
    static constexpr float capsuleRadius = 0.25f;
    static constexpr float boxHalfExtent = 0.5f;
    static constexpr float segmentHalfLength = 0.5f;
};

// Pairs of poses whose shapes overlap (or nearly touch), so the narrow phase has to build manifolds
// instead of early-outing, which is what a broad phase hands to the narrow phase in practice.
inline std::vector<PosePair> makeOverlappingPosePairs(size_t count, float maxDistance, uint32_t seed)
{
    DeterministicRNG rng(seed);
    std::vector<PosePair> pairs;
    pairs.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
        const Pose poseA{rng.nextFloat(-100.0f, 100.0f), rng.nextFloat(-100.0f, 100.0f), rng.nextFloat(-3.14f, 3.14f)};
        const float direction = rng.nextFloat(-3.14159f, 3.14159f);
        const float distance = rng.nextFloat(0.0f, maxDistance);
        const Pose poseB{poseA.x + distance * std::cos(direction),
                         poseA.y + distance * std::sin(direction),
                         rng.nextFloat(-3.14f, 3.14f)};
        pairs.push_back(PosePair{poseA, poseB});
    }
    return pairs;
}

} // namespace c2d::test::scenario

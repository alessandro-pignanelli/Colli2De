#include "utils/DeterministicRNG.hpp"
#include "utils/Performance.hpp"

#include <colli2de/Registry.hpp>

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace c2d;

namespace
{

constexpr float shapeAreaFraction = 0.3f;
constexpr float averageShapeArea = 0.8f;
constexpr uint32_t framesPerDirection = 16;
// Long enough for the trees to reach their steady-state quality under incremental updates
constexpr uint32_t warmUpPeriods = 16;
constexpr size_t raycastCount = 1000;

struct FrameWorld
{
    std::vector<Vec2> velocities; // zero for static entities
    std::vector<Ray> rays;
    float worldHalfSize;
};

BodyType bodyTypeFor(uint32_t entityId)
{
    if (entityId % 50 == 0)
        return BodyType::Bullet;
    if (entityId % 5 == 0)
        return BodyType::Static;
    return BodyType::Dynamic;
}

template <typename RegistryType>
void addShapeFor(RegistryType& registry, uint32_t entityId)
{
    switch (entityId % 3)
    {
    case 0:
        registry.addShape(entityId, Circle{Vec2{0.0f, 0.0f}, 0.5f});
        break;
    case 1:
        registry.addShape(entityId, makeRectangle(Vec2{0.0f, 0.0f}, 0.5f, 0.5f));
        break;
    default:
        registry.addShape(entityId, Capsule{Vec2{-0.5f, 0.0f}, Vec2{0.5f, 0.0f}, 0.25f});
        break;
    }
}

template <typename RegistryType>
FrameWorld populateWorld(RegistryType& registry, uint32_t entityCount)
{
    DeterministicRNG rng(c2d::test::benchmarkSeed);
    FrameWorld world;
    world.worldHalfSize = 0.5f * std::sqrt(entityCount * averageShapeArea / shapeAreaFraction);
    world.velocities.resize(entityCount);

    for (uint32_t entityId = 0; entityId < entityCount; ++entityId)
    {
        const Vec2 position{rng.nextFloat(-world.worldHalfSize, world.worldHalfSize),
                            rng.nextFloat(-world.worldHalfSize, world.worldHalfSize)};
        const float angle = rng.nextFloat(-PI, PI);
        const BodyType type = bodyTypeFor(entityId);
        registry.createEntity(entityId, type, Transform{position, angle});
        addShapeFor(registry, entityId);

        const float speed = (type == BodyType::Bullet) ? 1.5f : rng.nextFloat(0.02f, 0.2f);
        const float heading = rng.nextFloat(-PI, PI);
        if (type != BodyType::Static)
            world.velocities[entityId] = Vec2{speed * std::cos(heading), speed * std::sin(heading)};
    }

    for (size_t i = 0; i < raycastCount; ++i)
    {
        const Vec2 start{rng.nextFloat(-world.worldHalfSize, world.worldHalfSize),
                         rng.nextFloat(-world.worldHalfSize, world.worldHalfSize)};
        const float heading = rng.nextFloat(-PI, PI);
        world.rays.push_back(Ray{start, start + 30.0f * Vec2{std::cos(heading), std::sin(heading)}});
    }
    return world;
}

template <typename RegistryType>
void moveAll(RegistryType& registry, const FrameWorld& world, uint32_t frame)
{
    const float direction = ((frame / framesPerDirection) % 2 == 0) ? 1.0f : -1.0f;
    for (uint32_t entityId = 0; entityId < world.velocities.size(); ++entityId)
    {
        if (bodyTypeFor(entityId) == BodyType::Static)
            continue;
        registry.moveEntity(entityId, world.velocities[entityId] * direction);
    }
}

template <typename RegistryType>
size_t runClosestRaycasts(const RegistryType& registry, const FrameWorld& world)
{
    size_t hitCount = 0;
    for (const Ray& ray : world.rays)
        hitCount += registry.firstHitRayCast(ray).has_value() ? 1 : 0;
    return hitCount;
}

template <typename RegistryType>
size_t runPiercingRaycasts(const RegistryType& registry, const FrameWorld& world)
{
    size_t hitCount = 0;
    for (const Ray& ray : world.rays)
        hitCount += registry.rayCast(ray).size();
    return hitCount;
}

template <typename RegistryType, typename MakeRegistry>
void runFrameBenchmarks(const std::string& prefix,
                        const MakeRegistry& makeRegistry,
                        uint32_t entityCount,
                        std::chrono::nanoseconds frameThreshold)
{
    // Snapshot after several full movement periods, restored before every sample of the mutating benchmarks so
    // the measured state does not depend on how many iterations previous benchmarks happened to run.
    RegistryType pristine = makeRegistry();
    const FrameWorld world = populateWorld(pristine, entityCount);
    for (uint32_t frame = 0; frame < warmUpPeriods * 2 * framesPerDirection; ++frame)
        moveAll(pristine, world, frame);

    RegistryType registry = pristine;
    const auto restorePristine = [&]() { registry = pristine; };
    const std::string sizeLabel = std::format("{}k mixed entities", entityCount / 1000);

    BENCHMARK_FUNCTION(std::format("{} | Frame: move all + all colliding pairs, {}", prefix, sizeLabel),
                       frameThreshold,
                       [&]()
                       {
                           moveAll(registry, world, 0);
                           return registry.getCollidingPairs().size();
                       },
                       restorePristine);

    BENCHMARK_FUNCTION(std::format("{} | Move all, {}", prefix, sizeLabel),
                       frameThreshold,
                       [&]()
                       {
                           moveAll(registry, world, 0);
                           return registry.size();
                       },
                       restorePristine);

    restorePristine();

    BENCHMARK_FUNCTION(std::format("{} | All colliding pairs, {}", prefix, sizeLabel),
                       frameThreshold,
                       [&]() { return registry.getCollidingPairs().size(); });

    BENCHMARK_FUNCTION(std::format("{} | 1k closest-hit raycasts, {}", prefix, sizeLabel),
                       frameThreshold,
                       [&]() { return runClosestRaycasts(registry, world); });

    BENCHMARK_FUNCTION(std::format("{} | 1k piercing raycasts, {}", prefix, sizeLabel),
                       frameThreshold,
                       [&]() { return runPiercingRaycasts(registry, world); });
}

} // namespace

TEST_CASE("Registry | Simulated frame (no partitioning)", "[Registry][Benchmark][Scenario]")
{
    using RegistryType = Registry<uint32_t>;
    const auto makeRegistry = []() { return RegistryType(); };
    runFrameBenchmarks<RegistryType>("Registry | Scenario", makeRegistry, 10'000, 20ms);
    runFrameBenchmarks<RegistryType>("Registry | Scenario", makeRegistry, 50'000, 100ms);
}

TEST_CASE("Registry | Simulated frame (grid partitioning)", "[Registry][Benchmark][Scenario]")
{
    using RegistryType = Registry<uint32_t, PartitioningMethod::Grid>;
    const auto makeRegistry = []() { return RegistryType(64); };
    runFrameBenchmarks<RegistryType>("Registry Grid | Scenario", makeRegistry, 10'000, 20ms);
    runFrameBenchmarks<RegistryType>("Registry Grid | Scenario", makeRegistry, 50'000, 100ms);
}

// Runs the Colli2De benchmark scenarios against Box2D v3 so both libraries can be compared on
// identical data, on the same machine, with the same measurement methodology.
// Benchmark names match the Colli2De ones (with the library prefix swapped where needed).

#include "utils/BenchmarkRunner.hpp"
#include "utils/DeterministicRNG.hpp"
#include "utils/Scenarios.hpp"

#include <box2d/box2d.h>
#include <box2d/collision.h>
#include <box2d/math_functions.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <string>
#include <vector>

using namespace c2d::test;
using namespace c2d::test::scenario;

namespace
{

constexpr float pi = 3.14159265358979323846f;
constexpr size_t warmUpPeriods = 16;

template <typename Function, typename Reset = NoReset>
void benchmark(const std::string& name, Function function, Reset reset = Reset{})
{
    if (!name.contains(filterBenchmark))
        return;
    const auto statistics = runBenchmark(function, reset);
    reportBenchmark(name, std::chrono::hours(1), statistics);
}

b2AABB toB2(const Box& box)
{
    return b2AABB{b2Vec2{box.min.x, box.min.y}, b2Vec2{box.max.x, box.max.y}};
}

b2AABB fattened(b2AABB box)
{
    const b2Vec2 margin{DynamicTreeScenario::aabbMargin, DynamicTreeScenario::aabbMargin};
    return b2AABB{b2Sub(box.lowerBound, margin), b2Add(box.upperBound, margin)};
}

// Entry fraction of a ray against an AABB (slab test), or -1 when missed.
float rayEntryFraction(const b2RayCastInput& input, b2AABB box)
{
    float entry = 0.0f;
    float exit = input.maxFraction;
    const float origin[2] = {input.origin.x, input.origin.y};
    const float translation[2] = {input.translation.x, input.translation.y};
    const float lower[2] = {box.lowerBound.x, box.lowerBound.y};
    const float upper[2] = {box.upperBound.x, box.upperBound.y};
    for (int axis = 0; axis < 2; ++axis)
    {
        if (std::abs(translation[axis]) < 1e-8f)
        {
            if (origin[axis] < lower[axis] || origin[axis] > upper[axis])
                return -1.0f;
            continue;
        }
        const float inverse = 1.0f / translation[axis];
        float near = (lower[axis] - origin[axis]) * inverse;
        float far = (upper[axis] - origin[axis]) * inverse;
        if (near > far)
            std::swap(near, far);
        entry = std::max(entry, near);
        exit = std::min(exit, far);
        if (exit < entry)
            return -1.0f;
    }
    return entry;
}

struct TreeState
{
    b2DynamicTree tree{};
    std::vector<int> proxyIds;
    std::vector<b2AABB> boxes;
    std::vector<b2AABB> fatBoxes;
    size_t nextStep = 0;

    void destroy()
    {
        b2DynamicTree_Destroy(&tree);
        tree = b2DynamicTree{};
    }
};

void populate(TreeState& state, const DynamicTreeScenario& scenario)
{
    state.tree = b2DynamicTree_Create();
    state.proxyIds.clear();
    state.boxes.clear();
    state.fatBoxes.clear();
    state.nextStep = 0;
    for (uint32_t i = 0; i < scenario.boxes.size(); ++i)
    {
        const b2AABB box = toB2(scenario.boxes[i]);
        const b2AABB fatBox = fattened(box);
        state.boxes.push_back(box);
        state.fatBoxes.push_back(fatBox);
        state.proxyIds.push_back(b2DynamicTree_CreateProxy(&state.tree, fatBox, B2_DEFAULT_CATEGORY_BITS, i));
    }
}

size_t applyNextStep(TreeState& state, const DynamicTreeScenario& scenario)
{
    const auto& moves = scenario.steps[state.nextStep];
    state.nextStep = (state.nextStep + 1) % scenario.steps.size();
    for (const TreeMove& move : moves)
    {
        b2AABB& box = state.boxes[move.proxyIndex];
        const b2Vec2 delta{move.deltaX, move.deltaY};
        box = b2AABB{b2Add(box.lowerBound, delta), b2Add(box.upperBound, delta)};
        b2AABB& fatBox = state.fatBoxes[move.proxyIndex];
        if (b2AABB_Contains(fatBox, box))
            continue;
        fatBox = fattened(box);
        b2DynamicTree_MoveProxy(&state.tree, state.proxyIds[move.proxyIndex], fatBox);
    }
    return moves.size();
}

bool countQueryHit(int, uint64_t, void* context)
{
    ++*static_cast<size_t*>(context);
    return true;
}

struct PairContext
{
    int queryProxyId;
    size_t pairCount;
};

bool countPair(int proxyId, uint64_t, void* context)
{
    auto* pairContext = static_cast<PairContext*>(context);
    if (proxyId > pairContext->queryProxyId)
        ++pairContext->pairCount;
    return true;
}

struct RayContext
{
    const b2DynamicTree* tree;
    float closestFraction;
    size_t hitCount;
};

float clipToClosestHit(const b2RayCastInput* input, int proxyId, uint64_t, void* context)
{
    auto* rayContext = static_cast<RayContext*>(context);
    const float fraction = rayEntryFraction(*input, b2DynamicTree_GetAABB(rayContext->tree, proxyId));
    if (fraction < 0.0f)
        return input->maxFraction;
    rayContext->closestFraction = fraction;
    return fraction;
}

float collectEveryHit(const b2RayCastInput* input, int proxyId, uint64_t, void* context)
{
    auto* rayContext = static_cast<RayContext*>(context);
    const float fraction = rayEntryFraction(*input, b2DynamicTree_GetAABB(rayContext->tree, proxyId));
    if (fraction >= 0.0f)
        ++rayContext->hitCount;
    return input->maxFraction;
}

b2RayCastInput toRayInput(const Segment2& ray)
{
    return b2RayCastInput{b2Vec2{ray.start.x, ray.start.y},
                          b2Vec2{ray.end.x - ray.start.x, ray.end.y - ray.start.y},
                          1.0f};
}

void runTreeScenario(const DynamicTreeScenario& scenario)
{
    const std::string prefix = "b2DynamicTree | Scenario";
    const std::string sizeLabel = std::format("{}k proxies", scenario.boxes.size() / 1000);

    benchmark(std::format("{} | Build {}", prefix, sizeLabel),
              [&]()
              {
                  TreeState state;
                  populate(state, scenario);
                  const int proxyCount = b2DynamicTree_GetProxyCount(&state.tree);
                  state.destroy();
                  return proxyCount;
              });

    // Same state as the Colli2De snapshot: built, then several full movement periods. Box2D reinserts moved
    // proxies, so its tree quality is stable and the step benchmark can run continuously.
    const auto populateAndWarmUp = [&](TreeState& tree)
    {
        populate(tree, scenario);
        for (size_t step = 0; step < warmUpPeriods * scenario.steps.size(); ++step)
            applyNextStep(tree, scenario);
    };

    TreeState state;
    populateAndWarmUp(state);

    benchmark(std::format("{} | Step: move 5% of {}", prefix, sizeLabel),
              [&]() { return applyNextStep(state, scenario); });

    benchmark(std::format("{} | 1k box queries on {}", prefix, sizeLabel),
              [&]()
              {
                  size_t hitCount = 0;
                  for (const Box& query : scenario.queries)
                      b2DynamicTree_Query(&state.tree, toB2(query), B2_DEFAULT_MASK_BITS, countQueryHit, &hitCount);
                  return hitCount;
              });

    benchmark(std::format("{} | 1k closest-hit raycasts on {}", prefix, sizeLabel),
              [&]()
              {
                  size_t hitCount = 0;
                  for (const Segment2& ray : scenario.rays)
                  {
                      RayContext context{&state.tree, -1.0f, 0};
                      const b2RayCastInput input = toRayInput(ray);
                      b2DynamicTree_RayCast(&state.tree, &input, B2_DEFAULT_MASK_BITS, clipToClosestHit, &context);
                      hitCount += context.closestFraction >= 0.0f ? 1 : 0;
                  }
                  return hitCount;
              });

    benchmark(std::format("{} | 1k piercing raycasts on {}", prefix, sizeLabel),
              [&]()
              {
                  size_t hitCount = 0;
                  for (const Segment2& ray : scenario.rays)
                  {
                      RayContext context{&state.tree, -1.0f, 0};
                      const b2RayCastInput input = toRayInput(ray);
                      b2DynamicTree_RayCast(&state.tree, &input, B2_DEFAULT_MASK_BITS, collectEveryHit, &context);
                      hitCount += context.hitCount;
                  }
                  return hitCount;
              });

    benchmark(std::format("{} | All overlapping pairs among {}", prefix, sizeLabel),
              [&]()
              {
                  size_t pairCount = 0;
                  for (size_t i = 0; i < state.proxyIds.size(); ++i)
                  {
                      PairContext context{state.proxyIds[i], 0};
                      b2DynamicTree_Query(
                          &state.tree, state.fatBoxes[i], B2_DEFAULT_MASK_BITS, countPair, &context);
                      pairCount += context.pairCount;
                  }
                  return pairCount;
              });

    benchmark(
        std::format("{} | Destroy {}", prefix, sizeLabel),
        [&]()
        {
            for (const int proxyId : state.proxyIds)
                b2DynamicTree_DestroyProxy(&state.tree, proxyId);
            return b2DynamicTree_GetProxyCount(&state.tree);
        },
        [&]()
        {
            state.destroy();
            populateAndWarmUp(state);
        });

    state.destroy();
}

struct TransformPair
{
    b2Transform transformA;
    b2Transform transformB;
};

std::vector<TransformPair> overlappingTransforms()
{
    std::vector<TransformPair> transforms;
    for (const PosePair& pair : makeOverlappingPosePairs(10'000, 1.0f, benchmarkSeed))
        transforms.push_back(
            TransformPair{b2Transform{b2Vec2{pair.poseA.x, pair.poseA.y}, b2MakeRot(pair.poseA.angle)},
                          b2Transform{b2Vec2{pair.poseB.x, pair.poseB.y}, b2MakeRot(pair.poseB.angle)}});
    return transforms;
}

template <typename ShapeA, typename ShapeB>
using CollideFunction = b2Manifold (*)(const ShapeA*, b2Transform, const ShapeB*, b2Transform);

template <typename ShapeA, typename ShapeB>
void benchmarkCollide(const std::string& name,
                      const std::vector<TransformPair>& transforms,
                      CollideFunction<ShapeA, ShapeB> collideFunction,
                      const ShapeA& shapeA,
                      const ShapeB& shapeB)
{
    benchmark(name,
              [&]()
              {
                  uint32_t pointCount = 0;
                  for (const TransformPair& pair : transforms)
                      pointCount += collideFunction(&shapeA, pair.transformA, &shapeB, pair.transformB).pointCount;
                  return pointCount;
              });
}

void runOverlappingCollideScenario()
{
    const auto transforms = overlappingTransforms();
    const b2Circle circle{b2Vec2{0.0f, 0.0f}, NarrowPhaseShapes::circleRadius};
    const b2Capsule capsule{b2Vec2{-NarrowPhaseShapes::capsuleHalfLength, 0.0f},
                            b2Vec2{NarrowPhaseShapes::capsuleHalfLength, 0.0f},
                            NarrowPhaseShapes::capsuleRadius};
    const b2Segment segment{b2Vec2{-NarrowPhaseShapes::segmentHalfLength, 0.0f},
                            b2Vec2{NarrowPhaseShapes::segmentHalfLength, 0.0f}};
    const b2Polygon box = b2MakeBox(NarrowPhaseShapes::boxHalfExtent, NarrowPhaseShapes::boxHalfExtent);

    benchmarkCollide("Collide | Overlapping 10k circle-circle", transforms, b2CollideCircles, circle, circle);
    benchmarkCollide(
        "Collide | Overlapping 10k capsule-circle", transforms, b2CollideCapsuleAndCircle, capsule, circle);
    benchmarkCollide(
        "Collide | Overlapping 10k segment-circle", transforms, b2CollideSegmentAndCircle, segment, circle);
    benchmarkCollide("Collide | Overlapping 10k polygon-circle", transforms, b2CollidePolygonAndCircle, box, circle);
    benchmarkCollide("Collide | Overlapping 10k capsule-capsule", transforms, b2CollideCapsules, capsule, capsule);
    benchmarkCollide(
        "Collide | Overlapping 10k segment-capsule", transforms, b2CollideSegmentAndCapsule, segment, capsule);
    benchmarkCollide(
        "Collide | Overlapping 10k polygon-capsule", transforms, b2CollidePolygonAndCapsule, box, capsule);
    benchmarkCollide(
        "Collide | Overlapping 10k segment-polygon", transforms, b2CollideSegmentAndPolygon, segment, box);
    benchmarkCollide("Collide | Overlapping 10k polygon-polygon", transforms, b2CollidePolygons, box, box);
}

// The generators below replicate tests/utils/Random.hpp draw-by-draw so the data matches the
// Colli2De "Collide 10k ..." and "Raycast 10k ..." benchmarks exactly.
std::vector<b2Circle> randomCircles(size_t count, float regionMin, float regionMax, float radius, uint32_t seed)
{
    DeterministicRNG rng(seed);
    std::vector<b2Circle> circles;
    for (size_t i = 0; i < count; ++i)
    {
        const float x = rng.nextFloat(regionMin, regionMax);
        const float y = rng.nextFloat(regionMin, regionMax);
        circles.push_back(b2Circle{b2Vec2{x, y}, radius});
    }
    return circles;
}

std::vector<b2Capsule> randomCapsules(
    size_t count, float regionMin, float regionMax, float length, float radius, uint32_t seed)
{
    DeterministicRNG rng(seed);
    std::vector<b2Capsule> capsules;
    for (size_t i = 0; i < count; ++i)
    {
        const float x = rng.nextFloat(regionMin, regionMax);
        const float y = rng.nextFloat(regionMin, regionMax);
        const float angle = rng.nextFloat(0.0f, 2.0f * pi);
        capsules.push_back(
            b2Capsule{b2Vec2{x, y}, b2Vec2{x + length * std::cos(angle), y + length * std::sin(angle)}, radius});
    }
    return capsules;
}

std::vector<b2Segment> randomSegments(size_t count, float regionMin, float regionMax, float length, uint32_t seed)
{
    std::vector<b2Segment> segments;
    for (const b2Capsule& capsule : randomCapsules(count, regionMin, regionMax, length, 0.0f, seed))
        segments.push_back(b2Segment{capsule.center1, capsule.center2});
    return segments;
}

std::vector<b2Polygon> randomRectangles(size_t count, float regionMin, float regionMax, float halfSize, uint32_t seed)
{
    DeterministicRNG rng(seed);
    std::vector<b2Polygon> polygons;
    for (size_t i = 0; i < count; ++i)
    {
        const float x = rng.nextFloat(regionMin, regionMax);
        const float y = rng.nextFloat(regionMin, regionMax);
        const float angle = rng.nextFloat(0.0f, 2.0f * pi);
        polygons.push_back(b2MakeOffsetBox(halfSize, halfSize, b2Vec2{x, y}, b2MakeRot(angle)));
    }
    return polygons;
}

std::vector<b2RayCastInput> randomRays(size_t count, float regionMin, float regionMax, uint32_t seed)
{
    DeterministicRNG rng(seed);
    std::vector<b2RayCastInput> rays;
    for (size_t i = 0; i < count; ++i)
    {
        const float startX = rng.nextFloat(regionMin, regionMax);
        const float startY = rng.nextFloat(regionMin, regionMax);
        const float endX = rng.nextFloat(regionMin, regionMax);
        const float endY = rng.nextFloat(regionMin, regionMax);
        rays.push_back(b2RayCastInput{b2Vec2{startX, startY}, b2Vec2{endX - startX, endY - startY}, 1.0f});
    }
    return rays;
}

template <typename Shape>
void benchmarkRandomCollide(const std::string& shapeName,
                            const std::vector<Shape>& shapesA,
                            const std::vector<Shape>& shapesB,
                            CollideFunction<Shape, Shape> collideFunction)
{
    for (const size_t count : {size_t{10'000}, size_t{100'000}})
    {
        benchmark(std::format("Collide {}k {} pairs", count / 1000, shapeName),
                  [&, count]()
                  {
                      uint32_t pointCount = 0;
                      for (size_t i = 0; i < count; ++i)
                          pointCount +=
                              collideFunction(&shapesA[i], b2Transform_identity, &shapesB[i], b2Transform_identity)
                                  .pointCount;
                      return pointCount;
                  });
    }
}

void runRandomCollideBenchmarks()
{
    const uint32_t seed = benchmarkSeed;
    benchmarkRandomCollide<b2Circle>("circle",
                                     randomCircles(100'000, -50.0f, 50.0f, 1.0f, seed),
                                     randomCircles(100'000, -50.0f, 50.0f, 1.0f, seed + 1),
                                     b2CollideCircles);
    benchmarkRandomCollide<b2Capsule>("capsule",
                                      randomCapsules(100'000, -50.0f, 50.0f, 1.0f, 0.5f, seed),
                                      randomCapsules(100'000, -50.0f, 50.0f, 1.0f, 0.5f, seed + 1),
                                      b2CollideCapsules);
    benchmarkRandomCollide<b2Polygon>("polygon",
                                      randomRectangles(100'000, -50.0f, 50.0f, 0.5f, seed),
                                      randomRectangles(100'000, -50.0f, 50.0f, 0.5f, seed + 1),
                                      b2CollidePolygons);

    const auto segmentsA = randomSegments(100'000, -50.0f, 50.0f, 1.0f, seed);
    const auto segmentsB = randomSegments(100'000, -50.0f, 50.0f, 1.0f, seed + 1);
    for (const size_t count : {size_t{10'000}, size_t{100'000}})
    {
        benchmark(std::format("Collide {}k segment pairs", count / 1000),
                  [&, count]()
                  {
                      uint32_t pointCount = 0;
                      for (size_t i = 0; i < count; ++i)
                      {
                          const b2Capsule capsuleB{segmentsB[i].point1, segmentsB[i].point2, 0.0f};
                          pointCount += b2CollideSegmentAndCapsule(
                                            &segmentsA[i], b2Transform_identity, &capsuleB, b2Transform_identity)
                                            .pointCount;
                      }
                      return pointCount;
                  });
    }
}

template <typename Shape, typename RaycastFunction>
void benchmarkRaycast(const std::string& shapeName,
                      const std::vector<Shape>& shapes,
                      const std::vector<b2RayCastInput>& rays,
                      RaycastFunction raycastFunction)
{
    for (const size_t count : {size_t{10'000}, size_t{100'000}})
    {
        benchmark(std::format("Raycast {}k {}", count / 1000, shapeName),
                  [&, count]()
                  {
                      uint32_t hitCount = 0;
                      for (size_t i = 0; i < count; ++i)
                          hitCount += raycastFunction(&rays[i], &shapes[i]).hit ? 1 : 0;
                      return hitCount;
                  });
    }
}

void runRaycastBenchmarks()
{
    const uint32_t seed = benchmarkSeed;
    const auto rays = randomRays(100'000, -60.0f, 60.0f, seed + 1);
    benchmarkRaycast("circles", randomCircles(100'000, -50.0f, 50.0f, 1.0f, seed), rays, b2RayCastCircle);
    benchmarkRaycast("segments",
                     randomSegments(100'000, -50.0f, 50.0f, 4.0f, seed),
                     rays,
                     [](const b2RayCastInput* input, const b2Segment* segment)
                     { return b2RayCastSegment(input, segment, false); });
    benchmarkRaycast(
        "capsules", randomCapsules(100'000, -50.0f, 50.0f, 4.0f, 1.0f, seed), rays, b2RayCastCapsule);
    benchmarkRaycast("polygons", randomRectangles(100'000, -50.0f, 50.0f, 0.5f, seed), rays, b2RayCastPolygon);
}

} // namespace

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::println("Usage: {} <output folder> [benchmark name filter]", argv[0]);
        return 1;
    }
    if (argc >= 3)
        filterBenchmark = argv[2];

    runTreeScenario(makeSmallDynamicTreeScenario(benchmarkSeed));
    runTreeScenario(makeDefaultDynamicTreeScenario(benchmarkSeed));
    runOverlappingCollideScenario();
    runRandomCollideBenchmarks();
    runRaycastBenchmarks();

    const auto now = std::chrono::time_point_cast<std::chrono::seconds>(std::chrono::system_clock::now());
    exportBenchmarks(std::filesystem::path(argv[1]) / std::format("box2d--{:%Y-%m-%d--%H-%M-%S}.md", now));
    return 0;
}

#include "utils/Performance.hpp"
#include "utils/Scenarios.hpp"

#include <colli2de/internal/data_structures/BroadPhaseTree.hpp>
#include <colli2de/internal/data_structures/DynamicBVH.hpp>

#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <type_traits>
#include <vector>

using namespace c2d;
using namespace c2d::detail;
using namespace c2d::test::scenario;

namespace
{

// Long enough for the tree to reach its steady-state quality under incremental updates
constexpr size_t warmUpPeriods = 16;

AABB toAABB(const Box& box)
{
    return AABB{Vec2{box.min.x, box.min.y}, Vec2{box.max.x, box.max.y}};
}

Ray toRay(const Segment2& segment)
{
    return Ray{Vec2{segment.start.x, segment.start.y}, Vec2{segment.end.x, segment.end.y}};
}

const DynamicTreeScenario& largeScenario()
{
    static const DynamicTreeScenario scenario = makeDefaultDynamicTreeScenario(c2d::test::benchmarkSeed);
    return scenario;
}

const DynamicTreeScenario& smallScenario()
{
    static const DynamicTreeScenario scenario = makeSmallDynamicTreeScenario(c2d::test::benchmarkSeed);
    return scenario;
}

template <typename Tree, typename Handle>
struct PopulatedTree
{
    Tree tree;
    std::vector<Handle> handles;
    std::vector<AABB> boxes;
    size_t nextStep = 0;
};

template <typename Tree, typename Handle>
void populate(PopulatedTree<Tree, Handle>& populated, const DynamicTreeScenario& scenario)
{
    populated.handles.clear();
    populated.boxes.clear();
    populated.handles.reserve(scenario.boxes.size());
    populated.boxes.reserve(scenario.boxes.size());
    for (uint32_t i = 0; i < scenario.boxes.size(); ++i)
    {
        const AABB box = toAABB(scenario.boxes[i]);
        populated.boxes.push_back(box);
        populated.handles.push_back(populated.tree.addProxy(i, box));
    }
}

template <typename Tree, typename Handle>
size_t applyNextStep(PopulatedTree<Tree, Handle>& populated, const DynamicTreeScenario& scenario)
{
    const auto& moves = scenario.steps[populated.nextStep];
    populated.nextStep = (populated.nextStep + 1) % scenario.steps.size();
    for (const TreeMove& move : moves)
    {
        AABB& box = populated.boxes[move.proxyIndex];
        box.translate(Vec2{move.deltaX, move.deltaY});
        populated.tree.moveProxy(populated.handles[move.proxyIndex], box);
    }
    return moves.size();
}

template <typename Tree>
size_t runBoxQueries(const Tree& tree, const DynamicTreeScenario& scenario)
{
    size_t hitCount = 0;
    std::vector<uint32_t> hits;
    for (const Box& query : scenario.queries)
    {
        hits.clear();
        tree.query(toAABB(query), hits);
        hitCount += hits.size();
    }
    return hitCount;
}

template <typename Tree, typename... Options>
size_t runClosestRaycasts(const Tree& tree, const DynamicTreeScenario& scenario, Options... options)
{
    size_t hitCount = 0;
    for (const Segment2& ray : scenario.rays)
        hitCount += tree.firstHitRaycast(toRay(ray), options...).has_value() ? 1 : 0;
    return hitCount;
}

template <typename Tree>
size_t runPiercingRaycasts(const Tree& tree, const DynamicTreeScenario& scenario)
{
    size_t hitCount = 0;
    std::set<RaycastHit<uint32_t>> hits;
    for (const Segment2& ray : scenario.rays)
    {
        hits.clear();
        tree.piercingRaycast(toRay(ray), hits);
        hitCount += hits.size();
    }
    return hitCount;
}

template <typename Tree>
size_t countAllPairs(const Tree& tree)
{
    size_t pairCount = 0;
    tree.findAllCollisions([&pairCount](uint32_t, uint32_t) { ++pairCount; });
    return pairCount;
}

template <typename Tree, typename Handle, typename MakeTree>
void runTreeScenarioBenchmarks(const std::string& prefix,
                               const DynamicTreeScenario& scenario,
                               const MakeTree& makeTree,
                               std::chrono::nanoseconds buildThreshold)
{
    const std::string sizeLabel = std::format("{}k proxies", scenario.boxes.size() / 1000);

    BENCHMARK_FUNCTION(std::format("{} | Build {}", prefix, sizeLabel),
                       buildThreshold,
                       ([&]()
                        {
                            PopulatedTree<Tree, Handle> populated{makeTree(), {}, {}, 0};
                            populate(populated, scenario);
                            return populated.tree.size();
                        }));

    // Snapshot after several full movement periods: positions are back to the initial ones, but the tree has
    // absorbed a realistic amount of incremental updates. Mutating benchmarks restore it before every sample,
    // so every library and every run measures exactly the same state.
    PopulatedTree<Tree, Handle> pristine{makeTree(), {}, {}, 0};
    populate(pristine, scenario);
    for (size_t step = 0; step < warmUpPeriods * scenario.steps.size(); ++step)
        applyNextStep(pristine, scenario);

    PopulatedTree<Tree, Handle> populated = pristine;
    const auto restorePristine = [&]() { populated = pristine; };

    BENCHMARK_FUNCTION(std::format("{} | Step: move 5% of {}", prefix, sizeLabel),
                       buildThreshold / 10,
                       [&]() { return applyNextStep(populated, scenario); },
                       restorePristine);
    restorePristine();

    BENCHMARK_FUNCTION(std::format("{} | 1k box queries on {}", prefix, sizeLabel),
                       buildThreshold / 10,
                       [&]() { return runBoxQueries(populated.tree, scenario); });

    BENCHMARK_FUNCTION(std::format("{} | 1k closest-hit raycasts on {}", prefix, sizeLabel),
                       buildThreshold / 10,
                       [&]() { return runClosestRaycasts(populated.tree, scenario); });

    if constexpr (std::is_same_v<Tree, BroadPhaseTree<uint32_t>>)
    {
        BENCHMARK_FUNCTION(
            std::format("{} | 1k closest-hit raycasts stopping at the first cell hit on {}", prefix, sizeLabel),
            buildThreshold / 10,
            [&]() { return runClosestRaycasts(populated.tree, scenario, ~0ull, FirstHitPrecision::FirstCell); });
    }

    BENCHMARK_FUNCTION(std::format("{} | 1k piercing raycasts on {}", prefix, sizeLabel),
                       buildThreshold / 3,
                       [&]() { return runPiercingRaycasts(populated.tree, scenario); });

    BENCHMARK_FUNCTION(std::format("{} | All overlapping pairs among {}", prefix, sizeLabel),
                       buildThreshold,
                       [&]() { return countAllPairs(populated.tree); });

    BENCHMARK_FUNCTION(
        std::format("{} | Destroy {}", prefix, sizeLabel),
        buildThreshold,
        [&]()
        {
            for (const Handle handle : populated.handles)
                populated.tree.removeProxy(handle);
            return populated.tree.size();
        },
        restorePristine);
}

} // namespace

TEST_CASE("DynamicBVH | Box2D DynamicTree sample scenario", "[DynamicBVH][Benchmark][Scenario]")
{
    const auto makeTree = []() { return DynamicBVH<uint32_t>(DynamicTreeScenario::aabbMargin); };
    runTreeScenarioBenchmarks<DynamicBVH<uint32_t>, NodeIndex>(
        "DynamicBVH | Scenario", smallScenario(), makeTree, 20ms);
    runTreeScenarioBenchmarks<DynamicBVH<uint32_t>, NodeIndex>(
        "DynamicBVH | Scenario", largeScenario(), makeTree, 400ms);
}

TEST_CASE("BroadPhaseTree | Box2D DynamicTree sample scenario", "[BroadPhaseTree][Benchmark][Scenario]")
{
    const auto makeTree = []() { return BroadPhaseTree<uint32_t>(); };
    runTreeScenarioBenchmarks<BroadPhaseTree<uint32_t>, BroadPhaseTreeHandle>(
        "BroadPhaseTree | Scenario", smallScenario(), makeTree, 40ms);
    runTreeScenarioBenchmarks<BroadPhaseTree<uint32_t>, BroadPhaseTreeHandle>(
        "BroadPhaseTree | Scenario", largeScenario(), makeTree, 800ms);
}

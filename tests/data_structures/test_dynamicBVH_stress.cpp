#include "utils/Performance.hpp"
#include "utils/Random.hpp"

#include <colli2de/internal/data_structures/DynamicBVH.hpp>
#include <colli2de/internal/geometry/AABB.hpp>

#include <catch2/benchmark/catch_benchmark.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <functional>
#include <set>
#include <vector>

using namespace c2d;
using namespace c2d::detail;
using namespace Catch;

uint32_t insertRemoveAndCheckBalancing(const std::vector<AABB>& aabbs)
{
    DynamicBVH<uint32_t> bvh;
    std::vector<uint32_t> ids;
    std::vector<NodeIndex> nodeIndices;

    const auto checkBalancing = [&]()
    {
        NodeIndex rootIndex = bvh.getRootIndex();
        REQUIRE(rootIndex != -1);

        // Tree height should be O(log2(N))
        const int32_t height = bvh.getNode(rootIndex).mHeight;
        const int logN = static_cast<int>(std::ceil(std::log2(bvh.proxies())));

        // Insertion minimizes the surface area of the tree rather than its height, as Box2D does: allow a few extra
        // levels over a perfectly balanced tree
        CHECK(height <= logN + 4);
    };
    const auto checkTreeValidity = [&]()
    {
        std::vector<NodeIndex> stack = std::vector<NodeIndex>{bvh.getRootIndex()};
        std::set<uint32_t> foundIds;
        int leafCount = 0;

        while (!stack.empty())
        {
            NodeIndex idx = stack.back();
            stack.pop_back();
            if (idx == -1)
                continue;
            const auto& node = bvh.getNode(idx);

            if (node.isLeaf())
            {
                ++leafCount;
                CHECK(node.mId < aabbs.size());
                foundIds.insert(node.mId);
            }
            else
            {
                // Child points back to parent
                CHECK(bvh.getNode(node.mChild1Index).mParentIndex == idx);
                CHECK(bvh.getNode(node.mChild2Index).mParentIndex == idx);
                stack.push_back(node.mChild1Index);
                stack.push_back(node.mChild2Index);
            }
        }

        // All IDs are present and unique
        CHECK(leafCount == bvh.proxies());
        CHECK(foundIds.size() == bvh.proxies());
    };

    for (int i = 0; i < aabbs.size(); ++i)
    {
        const auto index = bvh.addProxy(i, aabbs[i]);
        nodeIndices.push_back(index);
        ids.push_back(i);
    }
    CHECK(bvh.proxies() == aabbs.size());

    checkBalancing();
    checkTreeValidity();

    // Remove half the proxies
    for (size_t i = 0; i < nodeIndices.size(); i += 2)
        bvh.removeProxy(nodeIndices[i]);
    CHECK(bvh.proxies() == aabbs.size() / 2);

    checkBalancing();
    checkTreeValidity();

    // Add back the removed proxies
    for (size_t i = 0; i < nodeIndices.size(); i += 2)
        bvh.addProxy(ids[i], aabbs[i]);
    CHECK(bvh.proxies() == aabbs.size());

    checkBalancing();
    checkTreeValidity();

    return bvh.proxies();
}

TEST_CASE("DynamicBVH | handle many proxies", "[DynamicBVH][Stress]")
{
    constexpr float margin = 0.01f;
    DynamicBVH<uint32_t> bvh(margin);

    const int N = 1000;
    for (int i = 0; i < N; ++i)
    {
        float x = static_cast<float>(i) * 0.1f;
        bvh.addProxy(i, {Vec2{x, 0}, Vec2{x + 0.05f, 1}});
    }

    // Query a range covering many
    AABB query{Vec2{10, 0}, Vec2{20, 1}};
    std::pmr::vector<uint32_t> hits;
    bvh.query(query, hits);

    // Should find about (20-10)/0.1 = 100 proxies
    CHECK(hits.size() >= 90);
    CHECK(hits.size() <= 110);
}

TEST_CASE("DynamicBVH | balance with 100k proxies", "[DynamicBVH][Stress][Balance]")
{
    const auto seed = c2d::test::benchmarkSeed;
    constexpr float regionMin = 0.0f, regionMax = 10'000.0f, size = 1.0f;

    // Deterministic random AABBs
    const std::vector<AABB> aabbs = generateRandomAABBs(100'000, 0.0f, 100.0f, 2.0f, seed);
    const auto result = insertRemoveAndCheckBalancing(aabbs);
}

TEST_CASE("DynamicBVH | balance with 10k proxies", "[DynamicBVH][Stress][Balance]")
{
    const auto seed = c2d::test::benchmarkSeed;
    constexpr float regionMin = 0.0f, regionMax = 10'000.0f, size = 1.0f;

    // Deterministic random AABBs
    const std::vector<AABB> aabbs = generateRandomAABBs(10'000, 0.0f, 100.0f, 2.0f, seed);

    BENCHMARK_FUNCTION(
        "DynamicBVH | 10k Proxy creation and destruction", 20ms, std::bind(insertRemoveAndCheckBalancing, aabbs));
}

#include <colli2de/internal/data_structures/BroadPhaseTree.hpp>
#include <colli2de/internal/geometry/AABB.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <set>
#include <sstream>
#include <vector>

using namespace c2d;
using namespace c2d::detail;
using namespace Catch;

TEST_CASE("BroadPhaseTree | query handles degenerate and thin AABBs", "[BroadPhaseTree][Advanced][Degenerate]")
{
    constexpr float margin = 0.0f;
    BroadPhaseTree<uint32_t> tree;

    // Zero-width box
    tree.addProxy(1, {Vec2{5, 5}, Vec2{5, 10}});
    // Zero-height box
    tree.addProxy(2, {Vec2{1, 3}, Vec2{4, 3}});
    // Normal box
    tree.addProxy(3, {Vec2{2, 2}, Vec2{4, 4}});

    // Query covering all
    AABB query{Vec2{0, 0}, Vec2{6, 11}};
    std::pmr::vector<uint32_t> hits;
    tree.query(query, hits);

    REQUIRE(hits.size() == 3);
    REQUIRE(std::find(hits.begin(), hits.end(), 1) != hits.end());
    REQUIRE(std::find(hits.begin(), hits.end(), 2) != hits.end());
    REQUIRE(std::find(hits.begin(), hits.end(), 3) != hits.end());
}

TEST_CASE("BroadPhaseTree | raycastFirstHit detects grazing rays", "[BroadPhaseTree][Advanced][RayGrazing]")
{
    BroadPhaseTree<uint32_t> tree;
    tree.addProxy(1, {Vec2{2, 2}, Vec2{4, 4}});

    // Ray just touches the lower-left corner
    Ray ray1{Vec2{0, 0}, Vec2{2, 2}};
    auto hit1 = tree.firstHitRaycast(ray1);
    REQUIRE(hit1.has_value());
    REQUIRE(hit1->id == 1);

    // Ray along the bottom edge
    Ray ray2{Vec2{2, 2}, Vec2{4, 2}};
    auto hit2 = tree.firstHitRaycast(ray2);
    REQUIRE(hit2.has_value());
    REQUIRE(hit2->id == 1);
}

namespace
{

std::set<uint32_t> hitIds(const std::set<RaycastInfo<uint32_t>>& hits)
{
    std::set<uint32_t> ids;
    for (const auto& hit : hits)
        ids.insert(hit.id);
    return ids;
}

} // namespace

TEST_CASE("BroadPhaseTree | piercing raycast finds the same proxies as a single BVH in every direction",
          "[BroadPhaseTree][Raycast]")
{
    constexpr int32_t cellSize = 4;
    BroadPhaseTree<uint32_t> grid(cellSize);
    DynamicBVH<uint32_t> bvh(0.0f);

    // Small boxes on a lattice around the origin, crossing many cells in both positive and negative coordinates
    uint32_t id = 0;
    for (int32_t x = -20; x <= 20; ++x)
        for (int32_t y = -20; y <= 20; ++y, ++id)
        {
            const AABB box{{x * 1.5f + 0.1f, y * 1.5f + 0.2f}, {x * 1.5f + 0.4f, y * 1.5f + 0.5f}};
            grid.addProxy(id, box);
            bvh.addProxy(id, box);
        }

    const std::vector<Vec2> ends{{27.0f, 9.0f}, {-27.0f, 9.0f}, {27.0f, -9.0f}, {-27.0f, -9.0f},
                                 {9.0f, 27.0f}, {-9.0f, 27.0f}, {9.0f, -27.0f}, {-9.0f, -27.0f}};
    for (const Vec2 end : ends)
    {
        const Ray ray{{0.33f, -0.21f}, end};
        std::set<RaycastInfo<uint32_t>> gridHits;
        std::set<RaycastInfo<uint32_t>> bvhHits;
        grid.piercingRaycast(ray, gridHits);
        bvh.piercingRaycast(ray, bvhHits);

        INFO("Ray end: " << end.x << ", " << end.y);
        CHECK_FALSE(bvhHits.empty());
        CHECK(hitIds(gridHits) == hitIds(bvhHits));
    }
}

TEST_CASE("BroadPhaseTree | moving diagonally across cells leaves nothing behind", "[BroadPhaseTree][Move]")
{
    BroadPhaseTree<uint32_t> tree(10);

    // Overlaps cells (0, 0) and (10, 0), then moves to cells (10, 0) and (10, 10): the corner cell (0, 10) is in
    // neither range
    const auto handle = tree.addProxy(7, {{8.0f, 1.0f}, {12.0f, 3.0f}});
    tree.moveProxy(handle, {{11.0f, 8.0f}, {13.0f, 12.0f}});

    tree.moveProxy(handle, {{100.0f, 100.0f}, {102.0f, 102.0f}});

    std::vector<uint32_t> hits;
    tree.query({{9.0f, 9.0f}, {12.0f, 11.0f}}, hits);
    CHECK(hits.empty());

    size_t pairCount = 0;
    tree.addProxy(8, {{5.0f, 5.0f}, {15.0f, 15.0f}});
    tree.findAllCollisions([&](uint32_t, uint32_t) { ++pairCount; });
    CHECK(pairCount == 0);
}

TEST_CASE("BroadPhaseTree | first hit raycast finds hits in later cells closer than a far hit of an earlier cell",
          "[BroadPhaseTree][FirstHitRaycast]")
{
    BroadPhaseTree<uint32_t> tree(10);

    // The ray rises slowly: it only reaches the wide box (which also overlaps the first cell) in the third cell,
    // while the narrow box of the second cell is hit earlier
    tree.addProxy(1, {Vec2{5.0f, 6.0f}, Vec2{28.0f, 20.0f}});
    tree.addProxy(2, {Vec2{14.0f, 0.0f}, Vec2{16.0f, 9.0f}});
    const Ray ray{Vec2{0.0f, 1.0f}, Vec2{40.0f, 9.0f}};

    const auto hit = tree.firstHitRaycast(ray);
    REQUIRE(hit.has_value());
    CHECK(hit->id == 2);
    CHECK(hit->entryTime == Approx(14.0f / 40.0f));

    // Times of infinite rays are measured along their direction, as in a single BVH
    const auto infiniteHit = tree.firstHitRaycast(InfiniteRay{Vec2{0.0f, 1.0f}, Vec2{1.0f, 0.2f}});
    REQUIRE(infiniteHit.has_value());
    CHECK(infiniteHit->id == 2);
    CHECK(infiniteHit->entryTime == Approx(14.0f));

    // Stopping at the first cell with a hit trades this case for speed
    const auto firstCellHit = tree.firstHitRaycast(ray, ~0ull, FirstHitPrecision::FirstCell);
    REQUIRE(firstCellHit.has_value());
    CHECK(firstCellHit->id == 1);
}

TEST_CASE("BroadPhaseTree | exact first hit raycast matches a single BVH", "[BroadPhaseTree][FirstHitRaycast]")
{
    BroadPhaseTree<uint32_t> grid(8);
    DynamicBVH<uint32_t> bvh;
    uint32_t state = 12345;
    const auto next = [&state](float low, float high)
    {
        state = state * 1664525u + 1013904223u;
        return low + (high - low) * static_cast<float>(state >> 8) / static_cast<float>(1u << 24);
    };
    for (uint32_t id = 0; id < 500; ++id)
    {
        const Vec2 min{next(-60.0f, 60.0f), next(-60.0f, 60.0f)};
        const AABB box{min, min + Vec2{next(0.5f, 20.0f), next(0.5f, 20.0f)}};
        grid.addProxy(id, box);
        bvh.addProxy(id, box);
    }

    for (int i = 0; i < 500; ++i)
    {
        const Ray ray{Vec2{next(-80.0f, 80.0f), next(-80.0f, 80.0f)}, Vec2{next(-80.0f, 80.0f), next(-80.0f, 80.0f)}};
        const auto gridHit = grid.firstHitRaycast(ray);
        const auto bvhHit = bvh.firstHitRaycast(ray);
        REQUIRE(gridHit.has_value() == bvhHit.has_value());
        if (gridHit)
            CHECK(gridHit->entryTime == bvhHit->entryTime);
    }
}

TEST_CASE("BroadPhaseTree | infinite rays reach proxies any number of cells away", "[BroadPhaseTree][Raycast]")
{
    BroadPhaseTree<uint32_t> tree(4);
    tree.addProxy(1, {Vec2{1000.0f, -1.0f}, Vec2{1002.0f, 1.0f}});
    tree.addProxy(2, {Vec2{-3000.0f, 2000.0f}, Vec2{-2998.0f, 2002.0f}});
    const InfiniteRay toFirst{Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}};
    const InfiniteRay toSecond{Vec2{0.0f, 0.0f}, Vec2{-1.5f, 1.0f}};

    const auto firstHit = tree.firstHitRaycast(toFirst);
    REQUIRE(firstHit.has_value());
    CHECK(firstHit->id == 1);
    CHECK(firstHit->entryTime == Approx(1000.0f));

    std::set<RaycastInfo<uint32_t>> hits;
    tree.piercingRaycast(toSecond, hits);
    REQUIRE(hits.size() == 1);
    CHECK(hits.begin()->id == 2);

    size_t callbackHits = 0;
    tree.raycast(toFirst,
                 [&](uint32_t, float)
                 {
                     ++callbackHits;
                     return std::numeric_limits<float>::max();
                 });
    CHECK(callbackHits == 1);

    // Rays that miss the occupied cells find nothing
    CHECK_FALSE(tree.firstHitRaycast(InfiniteRay{Vec2{0.0f, 0.0f}, Vec2{0.0f, -1.0f}}).has_value());

    std::stringstream stream;
    tree.serialize(stream);
    const auto restored = BroadPhaseTree<uint32_t>::deserialize(stream);
    const auto restoredHit = restored.firstHitRaycast(toFirst);
    REQUIRE(restoredHit.has_value());
    CHECK(restoredHit->id == 1);

    tree.clear();
    CHECK_FALSE(tree.firstHitRaycast(toFirst).has_value());
}

TEST_CASE("BroadPhaseTree | cell BVHs use the fat margin of the grid", "[BroadPhaseTree][Margin]")
{
    BroadPhaseTree<uint32_t> tree(10, 0.5f);
    CHECK(tree.getFatAABBMargin() == 0.5f);
    const auto handle = tree.addProxy(1, {Vec2{2.0f, 2.0f}, Vec2{3.0f, 3.0f}});

    // The fat box reaches half a unit around the proxy
    std::vector<uint32_t> hits;
    tree.query({Vec2{3.3f, 3.3f}, Vec2{3.4f, 3.4f}}, hits);
    CHECK(hits == std::vector<uint32_t>{1});

    // Moving within the fat box keeps it where it is
    tree.moveProxy(handle, {Vec2{2.2f, 2.2f}, Vec2{3.2f, 3.2f}});
    hits.clear();
    tree.query({Vec2{1.6f, 1.6f}, Vec2{1.7f, 1.7f}}, hits);
    CHECK(hits == std::vector<uint32_t>{1});

    std::stringstream stream;
    tree.serialize(stream);
    CHECK(BroadPhaseTree<uint32_t>::deserialize(stream).getFatAABBMargin() == 0.5f);

    CHECK(BroadPhaseTree<uint32_t>(10).getFatAABBMargin() == 0.0f);
}

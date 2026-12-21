#include <colli2de/internal/data_structures/DynamicBVH.hpp>
#include <colli2de/internal/geometry/AABB.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <memory_resource>
#include <set>
#include <thread>
#include <vector>

using namespace c2d;
using namespace c2d::detail;
using namespace Catch;

TEST_CASE("DynamicBVH | query handles degenerate and thin AABBs", "[DynamicBVH][Advanced][Degenerate]")
{
    constexpr float margin = 0.0f;
    DynamicBVH<uint32_t> bvh(margin);

    // Zero-width box
    bvh.addProxy(1, {Vec2{5, 5}, Vec2{5, 10}});
    // Zero-height box
    bvh.addProxy(2, {Vec2{1, 3}, Vec2{4, 3}});
    // Normal box
    bvh.addProxy(3, {Vec2{2, 2}, Vec2{4, 4}});

    // Query covering all
    AABB query{Vec2{0, 0}, Vec2{6, 11}};
    std::pmr::vector<uint32_t> hits;
    bvh.query(query, hits);

    REQUIRE(hits.size() == 3);
    REQUIRE(std::find(hits.begin(), hits.end(), 1) != hits.end());
    REQUIRE(std::find(hits.begin(), hits.end(), 2) != hits.end());
    REQUIRE(std::find(hits.begin(), hits.end(), 3) != hits.end());
}

TEST_CASE("DynamicBVH | raycastFirstHit detects grazing rays", "[DynamicBVH][Advanced][RayGrazing]")
{
    DynamicBVH<uint32_t> bvh;
    bvh.addProxy(1, {Vec2{2, 2}, Vec2{4, 4}});

    // Ray just touches the lower-left corner
    Ray ray1{Vec2{0, 0}, Vec2{2, 2}};
    auto hit1 = bvh.firstHitRaycast(ray1);
    REQUIRE(hit1.has_value());
    REQUIRE(hit1->id == 1);
    CHECK(hit1->entry.x == Approx(2.0f));
    CHECK(hit1->entry.y == Approx(2.0f));
    CHECK(hit1->exit.x == Approx(2.0f));
    CHECK(hit1->exit.y == Approx(2.0f));
    CHECK(hit1->entryTime == Approx(1.0f));
    CHECK(hit1->exitTime == Approx(1.0f));

    // Ray along the bottom edge
    Ray ray2{Vec2{2, 2}, Vec2{4, 2}};
    auto hit2 = bvh.firstHitRaycast(ray2);
    REQUIRE(hit2.has_value());
    REQUIRE(hit2->id == 1);
    CHECK(hit2->entry.x == Approx(2.0f));
    CHECK(hit2->entry.y == Approx(2.0f));
    CHECK(hit2->exit.x == Approx(4.0f));
    CHECK(hit2->exit.y == Approx(2.0f));
    CHECK(hit2->entryTime == Approx(0.0f).margin(0.001f));
    CHECK(hit2->exitTime == Approx(1.0f));
}

TEST_CASE("DynamicBVH | piercing raycast keeps proxies with identical intersection times", "[DynamicBVH][Raycast]")
{
    DynamicBVH<uint32_t> bvh;
    for (uint32_t id = 0; id < 4; ++id)
        bvh.addProxy(id, AABB{{-2.0f, -2.0f}, {2.0f, 2.0f}});

    std::set<DynamicBVH<uint32_t>::RaycastInfo> hits;
    bvh.piercingRaycast(Ray{{-1.0f, 0.0f}, {1.0f, 0.0f}}, hits);

    CHECK(hits.size() == 4);
}

namespace
{

// Records whether any allocation reaches it from a thread other than the one that created it
class ThreadCheckingResource : public std::pmr::memory_resource
{
  public:
    bool isOnlyUsedByOwner() const
    {
        return mIsOnlyUsedByOwner;
    }

  private:
    const std::thread::id mOwner = std::this_thread::get_id();
    bool mIsOnlyUsedByOwner = true;

    void* do_allocate(size_t bytes, size_t alignment) override
    {
        if (std::this_thread::get_id() != mOwner)
            mIsOnlyUsedByOwner = false;
        return std::pmr::new_delete_resource()->allocate(bytes, alignment);
    }

    void do_deallocate(void* pointer, size_t bytes, size_t alignment) override
    {
        std::pmr::new_delete_resource()->deallocate(pointer, bytes, alignment);
    }

    bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override
    {
        return this == &other;
    }
};

} // namespace

TEST_CASE("DynamicBVH | batch query with a memory resource uses it from the calling thread only",
          "[DynamicBVH][BatchQuery]")
{
    DynamicBVH<uint32_t> bvh;
    for (uint32_t id = 0; id < 2000; ++id)
        bvh.addProxy(id, {{float(id % 50), float(id / 50)}, {float(id % 50) + 1.5f, float(id / 50) + 1.5f}});

    std::pmr::vector<std::pair<AABB, BitMaskType>> queries;
    for (uint32_t i = 0; i < 20'000; ++i)
        queries.emplace_back(AABB{{float(i % 45), float(i % 37)}, {float(i % 45) + 3.0f, float(i % 37) + 3.0f}}, ~0ull);

    ThreadCheckingResource upstream;
    std::pmr::monotonic_buffer_resource resource(64, &upstream);
    std::vector<std::multiset<uint32_t>> results(queries.size());
    bvh.batchQuery(resource,
                   queries,
                   [&](size_t index, std::pmr::vector<uint32_t>& hits)
                   { results[index] = std::multiset<uint32_t>(hits.begin(), hits.end()); });

    CHECK(upstream.isOnlyUsedByOwner());
    for (size_t i = 0; i < queries.size(); i += 997)
    {
        std::vector<uint32_t> expected;
        bvh.query(queries[i].first, expected);
        CHECK(results[i] == std::multiset<uint32_t>(expected.begin(), expected.end()));
    }
}

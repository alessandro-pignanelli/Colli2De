#include <colli2de/internal/collision/Collision.hpp>
#include <colli2de/internal/geometry/RaycastShapes.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace c2d;
using namespace c2d::detail;
using namespace Catch;

TEST_CASE("Circle sweep against ray hits", "[Sweep][Raycast][Circle]")
{
    Circle circle{{0.0f, 0.0f}, 1.0f};
    Transform startTransform{Vec2{-2.0f, 0.0f}};
    Transform endTransform{Vec2{2.0f, 0.0f}};
    Ray ray{{0.0f, -2.0f}, {0.0f, 2.0f}};

    const auto result = sweep(circle, startTransform, endTransform, ray);
    REQUIRE(result);
    CHECK(result->first == Approx(0.5f));
    CHECK(result->second == Approx(0.5f));
}

TEST_CASE("Circle sweep against ray miss", "[Sweep][Raycast][Circle]")
{
    Circle circle{{0.0f, 0.0f}, 1.0f};
    Transform startTransform{Vec2{-2.0f, 4.0f}};
    Transform endTransform{Vec2{2.0f, 4.0f}};
    Ray ray{{0.0f, -2.0f}, {0.0f, 2.0f}};

    CHECK_FALSE(sweep(circle, startTransform, endTransform, ray));
}

TEST_CASE("Capsule sweep against infinite ray", "[Sweep][Raycast][Capsule]")
{
    Capsule capsule{Vec2{0.0f, -1.0f}, Vec2{0.0f, 1.0f}, 0.5f};
    Transform startTransform{Vec2{-2.0f, 0.0f}};
    Transform endTransform{Vec2{2.0f, 0.0f}};
    InfiniteRay ray{{0.0f, -2.0f}, {0.0f, 1.0f}};

    const auto result = sweep(capsule, startTransform, endTransform, ray);
    REQUIRE(result);
    CHECK(result->second >= result->first);
}

TEST_CASE("Sweeps report whether a moving shape crosses a ray", "[Sweep][Raycast]")
{
    const Circle circle{{0.0f, 0.0f}, 1.0f};
    const Polygon box = makeRectangle({0.0f, 0.0f}, 0.5f, 0.5f);
    const Ray ray{{0.0f, -2.0f}, {0.0f, 2.0f}};
    const InfiniteRay infiniteRay{{0.0f, -2.0f}, {0.0f, 1.0f}};
    const Transform crossingStart{Vec2{-2.0f, 0.0f}};
    const Transform crossingEnd{Vec2{2.0f, 0.0f}};
    const Transform passingStart{Vec2{-2.0f, 4.0f}};
    const Transform passingEnd{Vec2{2.0f, 4.0f}};

    CHECK(sweepAreColliding(circle, crossingStart, crossingEnd, ray));
    CHECK(sweepAreColliding(box, crossingStart, crossingEnd, infiniteRay));
    CHECK_FALSE(sweepAreColliding(circle, passingStart, passingEnd, ray));
    CHECK(sweepAreColliding(box, passingStart, passingEnd, infiniteRay));
}

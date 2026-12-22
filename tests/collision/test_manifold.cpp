#include <colli2de/Manifold.hpp>

#include <catch2/catch_test_macros.hpp>
#include <format>

using namespace c2d;

namespace
{

Manifold makeManifold()
{
    Manifold manifold;
    manifold.normal = Vec2{1.0f, 0.0f};
    manifold.pointCount = 2;
    manifold.points[0].point = Vec2{1.0f, 2.0f};
    manifold.points[0].anchorA = Vec2{0.5f, 0.0f};
    manifold.points[0].anchorB = Vec2{-0.5f, 1.0f};
    manifold.points[0].separation = -0.25f;
    manifold.points[1].point = Vec2{3.0f, 4.0f};
    manifold.points[1].anchorA = Vec2{1.0f, 0.0f};
    manifold.points[1].anchorB = Vec2{-1.0f, 1.0f};
    manifold.points[1].separation = -0.5f;
    return manifold;
}

} // namespace

TEST_CASE("Manifolds collide only with contact points", "[Manifold]")
{
    CHECK_FALSE(Manifold{}.isColliding());
    CHECK(makeManifold().isColliding());
}

TEST_CASE("Reversing a manifold swaps its shapes", "[Manifold]")
{
    Manifold manifold = makeManifold();

    manifold.reverse();

    CHECK(manifold.normal == Vec2(-1.0f, 0.0f));
    CHECK(manifold.points[0].anchorA == Vec2(-0.5f, 1.0f));
    CHECK(manifold.points[0].anchorB == Vec2(0.5f, 0.0f));
    CHECK(manifold.points[1].anchorA == Vec2(-1.0f, 1.0f));
    CHECK(manifold.points[1].anchorB == Vec2(1.0f, 0.0f));
    CHECK(manifold.points[0].point == Vec2(1.0f, 2.0f));
    CHECK(manifold.points[0].separation == -0.25f);
}

TEST_CASE("Manifolds print their normal and points", "[Manifold]")
{
    Manifold manifold = makeManifold();
    manifold.pointCount = 1;

    const std::string expected = "Manifold(normal=Vec2(1, 0), points=[ManifoldPoint(point=Vec2(1, 2), "
                                 "anchorA=Vec2(0.5, 0), anchorB=Vec2(-0.5, 1), separation=-0.25)], pointCount=1)";
    CHECK(manifold.toString() == expected);
    CHECK(std::format("{}", manifold) == expected);
    CHECK(std::format("{}", manifold.points[0]) == manifold.points[0].toString());
    CHECK(std::format("{}", SweepManifold{0.5f, Manifold{}}) ==
          "SweepManifold(fraction=0.5, manifold=Manifold(normal=Vec2(0, 0), points=[], pointCount=0))");
}

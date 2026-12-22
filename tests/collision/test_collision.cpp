#include "utils/Print.hpp"

#include <colli2de/Collision.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using namespace c2d;
using namespace Catch;

template <typename ShapeA, typename ShapeB>
static Manifold collideSymmetric(const ShapeA& shapeA,
                                 const Transform& transformA,
                                 const ShapeB& shapeB,
                                 const Transform& transformB)
{
    Manifold manifoldAB = collide(shapeA, transformA, shapeB, transformB);
    Manifold manifoldBA = collide(shapeB, transformB, shapeA, transformA);
    manifoldBA.reverse();

    REQUIRE(manifoldAB.pointCount == manifoldBA.pointCount);
    CHECK(manifoldAB.normal.abs() == manifoldBA.normal.abs());
    for (uint8_t i = 0; i < manifoldAB.pointCount; ++i)
    {
        CHECK(manifoldAB.points[i].point == manifoldBA.points[i].point);
        CHECK(manifoldAB.points[i].anchorA == manifoldBA.points[i].anchorA);
        CHECK(manifoldAB.points[i].anchorB == manifoldBA.points[i].anchorB);
        CHECK(manifoldAB.points[i].separation == Approx(manifoldBA.points[i].separation).margin(0.0001f));
    }

    if (manifoldAB.pointCount == 0)
    {
        CHECK_FALSE(areColliding(shapeA, transformA, shapeB, transformB));
        CHECK_FALSE(areColliding(shapeB, transformB, shapeA, transformA));
    }
    else
    {
        CHECK(areColliding(shapeA, transformA, shapeB, transformB));
        CHECK(areColliding(shapeB, transformB, shapeA, transformA));
    }

    return manifoldAB;
}

TEST_CASE("Circle vs Circle collision", "[collision][circle]")
{
    Circle circleA{Vec2{0.0f, 0.0f}, 1.0f};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Circle circleB{Vec2{3.0f, 0.0f}, 1.0f};
        Manifold m = collideSymmetric(circleA, t, circleB, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on right")
    {
        Circle circleB{Vec2{2.0f, 0.0f}, 1.0f};
        Manifold m = collideSymmetric(circleA, t, circleB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(std::abs(m.normal.x) == Approx(1.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{1.0f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent on top")
    {
        Circle circleB{Vec2{0.0f, 2.0f}, 1.0f};
        Manifold m = collideSymmetric(circleA, t, circleB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.0f, 1.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Overlapping")
    {
        Circle circleB{Vec2{1.5f, 0.0f}, 1.0f};
        Manifold m = collideSymmetric(circleA, t, circleB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].point.x == Approx(0.75f).margin(0.001f));
        CHECK(m.points[0].point.y == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(-0.5f).margin(0.001f));
    }

    SECTION("Rotated centers")
    {
        const Circle rotatedCircle{Vec2{1.0f, 0.0f}, 1.0f};
        const Transform transformA{Vec2{0.0f, 0.0f}, 0.5f};
        const Transform transformB{Vec2{2.0f, 0.0f}, 0.5f};
        const Manifold manifold = collideSymmetric(rotatedCircle, transformA, rotatedCircle, transformB);

        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(1.0f).margin(0.001f));
        CHECK(std::abs(manifold.normal.y) == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(std::cos(0.5f) + 1.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(std::sin(0.5f)).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transformA.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transformB.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Capsule vs Circle collision", "[collision][capsule][circle]")
{
    Capsule capsule{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}, 0.5f};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Circle circle{Vec2{0.0f, 3.0f}, 0.5f};
        Manifold m = collideSymmetric(capsule, t, circle, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on side")
    {
        Circle circle{Vec2{0.0f, 1.0f}, 0.5f};
        Manifold m = collideSymmetric(capsule, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.0f, 0.5f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent on capsule end")
    {
        Circle circle{Vec2{-1.0f, -1.0f}, 0.5f};
        Manifold m = collideSymmetric(capsule, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(-1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{-1.0f, -0.5f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Deep overlap")
    {
        Circle circle{Vec2{0.0f, 0.0f}, 0.8f};
        Manifold m = collideSymmetric(capsule, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation < -0.5f);
    }

    SECTION("Rotated centers")
    {
        const Capsule rotatedCapsule{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}, 0.5f};
        const Circle rotatedCircle{Vec2{0.0f, 1.0f}, 0.5f};
        const Transform transformA{Vec2{0.0f, 0.0f}, 0.5f};
        const Transform transformB{Vec2{0.0f, 0.0f}, -0.5f};
        const Manifold manifold = collideSymmetric(rotatedCapsule, transformA, rotatedCircle, transformB);

        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(-0.479425f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(0.877583f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(0.608943f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.640503f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.459698f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transformA.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transformB.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Capsule vs Capsule collision", "[collision][capsule]")
{
    Capsule capA{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}, 0.5f};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Capsule capB{Vec2{4.0f, 0.0f}, Vec2{6.0f, 0.0f}, 0.5f};
        Manifold m = collideSymmetric(capA, t, capB, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent side by side")
    {
        Capsule capB{Vec2{2.0f, 0.0f}, Vec2{4.0f, 0.0f}, 0.5f};
        Manifold m = collideSymmetric(capA, t, capB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(std::abs(m.normal.x) == Approx(1.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{1.5f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent end to end")
    {
        Capsule capB{Vec2{0.0f, 1.0f}, Vec2{0.0f, 3.0f}, 0.5f};
        Manifold m = collideSymmetric(capA, t, capB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.0f, 0.5f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Cross overlap")
    {
        Capsule capB{Vec2{0.5f, -0.3f}, Vec2{0.5f, 1.0f}, 0.5f};
        Manifold m = collideSymmetric(capA, t, capB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point.x == Approx(0.5f).margin(0.001f));
        CHECK(m.points[0].point.y == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].separation == Approx(-1.3f).margin(0.001f));
    }

    SECTION("Rotated")
    {
        const Transform transformA{Vec2{0.0f, 0.0f}, 0.25f};
        const Transform transformB{Vec2{0.0f, 0.0f}, -0.25f};
        const Capsule shortCapsule{Vec2{-0.5f, 0.0f}, Vec2{0.5f, 0.0f}, 0.5f};
        const Manifold manifold = collideSymmetric(capA, transformA, shortCapsule, transformB);

        REQUIRE(manifold.pointCount == 1);
        CHECK(std::abs(manifold.normal.x) == Approx(std::sin(0.25f)).margin(0.001f));
        CHECK(std::abs(manifold.normal.y) == Approx(std::cos(0.25f)).margin(0.001f));
        CHECK(manifold.normal.x * manifold.normal.y < 0.0f);
        CHECK(manifold.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-1.0f - 0.5f * std::sin(0.5f)).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transformA.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transformB.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Segment vs Segment collision", "[collision][segment]")
{
    Segment segA{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Segment segB{Vec2{3.0f, 0.0f}, Vec2{5.0f, 0.0f}};
        Manifold m = collideSymmetric(segA, t, segB, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Endpoint touching")
    {
        Segment segB{Vec2{1.0f, 0.0f}, Vec2{3.0f, 0.0f}};
        Manifold m = collideSymmetric(segA, t, segB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].point == Vec2{1.0f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Crossing")
    {
        Segment segB{Vec2{0.5f, -0.3f}, Vec2{0.5f, 1.0f}};
        Manifold m = collideSymmetric(segA, t, segB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.5f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(-0.3f).margin(0.001f));
    }

    SECTION("Crossing near an endpoint")
    {
        const Segment crossing{Vec2{-1.3190033f, 1.3589406f}, Vec2{0.7062366f, -0.3209374f}};
        const Transform transformA{Vec2{0.38848007f, 0.21734554f}, -3.0705683f};
        const Transform transformB{Vec2{-0.014473915f, -1.159636f}, 0.846972f};
        const Segment crossed{Vec2{-0.9827453f, 1.1966946f}, Vec2{1.3008664f, 0.887125f}};
        const Manifold forward = collide(crossed, transformA, crossing, transformB);
        const Manifold backward = collide(crossing, transformB, crossed, transformA);
        REQUIRE(forward.pointCount == 1);
        REQUIRE(backward.pointCount == 1);
        CHECK(forward.normal.dot(backward.normal) == Approx(-1.0f).margin(0.001f));
        CHECK(forward.points[0].separation == Approx(-0.015f).margin(0.001f));
        CHECK(backward.points[0].separation == Approx(-0.015f).margin(0.001f));
        CHECK(areColliding(crossed, transformA, crossing, transformB));
        CHECK(areColliding(crossing, transformB, crossed, transformA));
    }

    SECTION("Overlapping")
    {
        Segment segB{Vec2{-0.5f, 0.0f}, Vec2{0.5f, 0.0f}};
        Manifold m = collideSymmetric(segA, t, segB, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Rotated")
    {
        const Transform transformA{Vec2{0.0f, 0.0f}, 0.25f};
        const Transform transformB{Vec2{0.0f, 0.0f}, -0.25f};
        const Segment shortSegment{Vec2{-0.5f, 0.0f}, Vec2{0.5f, 0.0f}};
        const Manifold manifold = collideSymmetric(segA, transformA, shortSegment, transformB);

        REQUIRE(manifold.pointCount == 1);
        CHECK(std::abs(manifold.normal.x) == Approx(std::sin(0.25f)).margin(0.001f));
        CHECK(std::abs(manifold.normal.y) == Approx(std::cos(0.25f)).margin(0.001f));
        CHECK(manifold.normal.x * manifold.normal.y < 0.0f);
        CHECK(manifold.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.5f * std::sin(0.5f)).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transformA.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transformB.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Circle vs Polygon collision", "[collision][circle][polygon]")
{
    Polygon poly = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f);
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Circle circle{Vec2{0.0f, 3.0f}, 0.5f};
        Manifold m = collideSymmetric(poly, t, circle, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on top")
    {
        Circle circle{Vec2{0.0f, 1.5f}, 0.5f};
        Manifold m = collideSymmetric(poly, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.0f, 1.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent on right")
    {
        Circle circle{Vec2{1.5f, 0.0f}, 0.5f};
        Manifold m = collideSymmetric(poly, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(std::abs(m.normal.x) == Approx(1.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{1.0f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Inside polygon")
    {
        Circle circle{Vec2{0.0f, 0.8f}, 0.5f};
        Manifold m = collideSymmetric(poly, t, circle, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(m.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(m.points[0].point.y == Approx(0.65f).margin(0.001f));
        CHECK(m.points[0].separation == Approx(-0.7f).margin(0.001f));
    }

    SECTION("Rotated")
    {
        const Polygon rotatedPolygon = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f, 0.3f);
        const Circle rotatedCircle{Vec2{1.0f, 0.0f}, 0.5f};
        const Transform transform{Vec2{0.0f, 0.0f}, 0.5f};
        const Manifold manifold = collideSymmetric(rotatedPolygon, transform, rotatedCircle, transform);

        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(0.696707f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(0.717356f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(0.718965f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.316092f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.544664f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transform.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transform.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Circle vs Segment collision", "[collision][circle][segment]")
{
    Segment seg{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Circle circle{Vec2{0.0f, 2.0f}, 0.5f};
        Manifold m = collideSymmetric(circle, t, seg, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent at center")
    {
        Circle circle{Vec2{0.0f, 0.5f}, 0.5f};
        Manifold m = collideSymmetric(circle, t, seg, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(m.normal.y == Approx(-1.0f).margin(0.001f));
        CHECK(m.points[0].point == Vec2{0.0f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent at endpoint")
    {
        Circle circle{Vec2{1.5f, 0.0f}, 0.5f};
        Manifold m = collideSymmetric(circle, t, seg, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].point == Vec2{1.0f, 0.0f});
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation == Approx(0.0f).margin(0.01f));
    }

    SECTION("Overlap")
    {
        Circle circle{Vec2{0.0f, 0.0f}, 0.75f};
        Manifold m = collideSymmetric(circle, t, seg, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation < 0.0f);
    }

    SECTION("Rotated")
    {
        const Circle rotatedCircle{Vec2{0.0f, 0.5f}, 0.5f};
        const Transform transform{Vec2{0.0f, 0.0f}, 0.25f};
        const Segment rotatedSegment{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}};
        const Manifold manifold = collideSymmetric(rotatedCircle, transform, rotatedSegment, transform);

        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(0.247404f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(-0.968912f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transform.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transform.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Capsule vs Polygon collision", "[collision][capsule][polygon]")
{
    Polygon poly = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f);
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Capsule cap{Vec2{0.0f, 3.0f}, Vec2{0.0f, 4.0f}, 0.5f};
        Manifold m = collideSymmetric(poly, t, cap, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Rounded end just out of reach")
    {
        Capsule cap{Vec2{0.0f, 1.6f}, Vec2{0.0f, 2.6f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        CHECK(manifold.pointCount == 0);
    }

    SECTION("Tangent on top")
    {
        Capsule cap{Vec2{0.0f, 1.5f}, Vec2{0.0f, 2.5f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Tangent on right")
    {
        Capsule cap{Vec2{1.5f, 0.0f}, Vec2{2.5f, 0.0f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(1.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(0.0f).margin(0.001f));
    }

    SECTION("Rounded end within reach")
    {
        Capsule cap{Vec2{0.0f, 1.3f}, Vec2{0.0f, 2.3f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.9f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.2f).margin(0.001f));
    }

    SECTION("Lying on top")
    {
        Capsule cap{Vec2{-0.5f, 1.3f}, Vec2{0.5f, 1.3f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(-0.5f).margin(0.001f));
        CHECK(manifold.points[1].point.x == Approx(0.5f).margin(0.001f));
        for (const auto& point : manifold.points)
        {
            CHECK(point.point.y == Approx(0.9f).margin(0.001f));
            CHECK(point.separation == Approx(-0.2f).margin(0.001f));
        }
    }

    SECTION("Lying on top, longer than the edge")
    {
        Capsule cap{Vec2{-3.0f, 1.3f}, Vec2{3.0f, 1.3f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.points[0].point.x == Approx(-1.0f).margin(0.001f));
        CHECK(manifold.points[1].point.x == Approx(1.0f).margin(0.001f));
    }

    SECTION("Tilted over the top with one end within reach")
    {
        Capsule cap{Vec2{-0.5f, 1.3f}, Vec2{0.5f, 2.3f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(-0.5f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.2f).margin(0.001f));
    }

    SECTION("Near a corner")
    {
        Capsule cap{Vec2{1.3f, 1.3f}, Vec2{1.3f, 3.0f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 1);
        CHECK(manifold.normal.x == Approx(std::sqrt(0.5f)).margin(0.001f));
        CHECK(manifold.normal.y == Approx(std::sqrt(0.5f)).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(std::sqrt(0.18f) - 0.5f).margin(0.001f));
    }

    SECTION("Intersecting")
    {
        Capsule cap{Vec2{0.0f, -1.0f}, Vec2{0.0f, 1.0f}, 0.5f};
        Manifold manifold = collideSymmetric(poly, t, cap, t);
        REQUIRE(manifold.pointCount == 2);
        // The core is one unit deep from the sides, and the radius adds to it
        CHECK(manifold.points[0].separation == Approx(-1.5f).margin(0.001f));
        CHECK(manifold.points[1].separation == Approx(-1.5f).margin(0.001f));
    }

    SECTION("Rotated")
    {
        const Polygon rotatedPolygon = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f, 0.1f);
        const Capsule rotatedCapsule{Vec2{0.0f, -1.0f}, Vec2{0.0f, 1.0f}, 0.5f};
        const Transform transform{Vec2{0.0f, 0.0f}, 0.3f};
        const Manifold manifold = collideSymmetric(rotatedPolygon, transform, rotatedCapsule, transform);

        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.points[0].separation <= Approx(0.0f).margin(0.01f));
        CHECK(manifold.points[1].separation <= Approx(0.0f).margin(0.01f));
    }
}

TEST_CASE("Capsule vs Segment collision", "[collision][capsule][segment]")
{
    Capsule cap{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}, 0.5f};
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Segment seg{Vec2{3.0f, -2.0f}, Vec2{3.0f, 2.0f}};
        Manifold m = collideSymmetric(cap, t, seg, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on side")
    {
        Segment seg{Vec2{1.5f, -2.0f}, Vec2{1.5f, 2.0f}};
        Manifold m = collideSymmetric(cap, t, seg, t);
        REQUIRE(m.pointCount == 1);
    }

    SECTION("Tangent on end")
    {
        Segment seg{Vec2{0.0f, 0.5f}, Vec2{0.0f, 2.5f}};
        Manifold m = collideSymmetric(cap, t, seg, t);
        REQUIRE(m.pointCount == 1);
    }

    SECTION("Overlap")
    {
        Segment seg{Vec2{0.0f, -2.0f}, Vec2{0.0f, 2.0f}};
        Manifold m = collideSymmetric(cap, t, seg, t);
        REQUIRE(m.pointCount == 1);
        CHECK(m.points[0].anchorA == t.toLocal(m.points[0].point));
        CHECK(m.points[0].anchorB == t.toLocal(m.points[0].point));
        CHECK(m.points[0].separation < 0.0f);
    }

    SECTION("Rotated")
    {
        const Transform transform{Vec2{0.0f, 0.0f}, 0.25f};
        const Segment rotatedSegment{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}};
        const Manifold manifold = collideSymmetric(cap, transform, rotatedSegment, transform);

        REQUIRE(manifold.pointCount == 1);
        CHECK(std::abs(manifold.normal.x) == Approx(std::sin(0.25f)).margin(0.001f));
        CHECK(std::abs(manifold.normal.y) == Approx(std::cos(0.25f)).margin(0.001f));
        CHECK(manifold.normal.x * manifold.normal.y < 0.0f);
        CHECK(manifold.points[0].point.x == Approx(-1.030763f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(-0.005176f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.5f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == transform.toLocal(manifold.points[0].point));
        CHECK(manifold.points[0].anchorB == transform.toLocal(manifold.points[0].point));
    }
}

TEST_CASE("Polygon vs Segment collision", "[collision][polygon][segment]")
{
    Polygon poly = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f);
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Segment seg{Vec2{-2.0f, 3.0f}, Vec2{2.0f, 3.0f}};
        Manifold m = collideSymmetric(poly, t, seg, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on top")
    {
        Segment seg{Vec2{-2.0f, 1.0f}, Vec2{2.0f, 1.0f}};
        Manifold manifold = collideSymmetric(poly, t, seg, t);
        REQUIRE(manifold.pointCount == 2);
    }

    SECTION("Tangent on right")
    {
        Segment seg{Vec2{1.0f, -2.0f}, Vec2{1.0f, 2.0f}};
        Manifold manifold = collideSymmetric(poly, t, seg, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(std::abs(manifold.normal.x) == Approx(1.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(0.0f).margin(0.001f));
    }

    SECTION("Cross through")
    {
        Segment seg{Vec2{0.0f, -2.0f}, Vec2{0.0f, 2.0f}};
        Manifold manifold = collideSymmetric(poly, t, seg, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.points[0].separation <= Approx(0.0f).margin(0.01f));
        CHECK(manifold.points[1].separation <= Approx(0.0f).margin(0.01f));
    }

    SECTION("Rotated")
    {
        const Polygon rotatedPolygon = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f, 0.2f);
        const Segment rotatedSegment{Vec2{-1.0f, 0.0f}, Vec2{1.0f, 0.0f}};
        const Transform transform{Vec2{0.0f, 0.0f}, 0.2f};
        const Manifold manifold = collideSymmetric(rotatedPolygon, transform, rotatedSegment, transform);

        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.points[0].separation <= Approx(0.0f).margin(0.01f));
        CHECK(manifold.points[1].separation <= Approx(0.0f).margin(0.01f));
    }
}

TEST_CASE("Polygon vs Polygon collision", "[collision][polygon]")
{
    Polygon polyA = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f);
    Transform t{Vec2{0.0f, 0.0f}, 0.0f};

    SECTION("No contact")
    {
        Polygon polyB = makeRectangle(Vec2{3.0f, 0.0f}, 1.0f, 1.0f);
        Manifold m = collideSymmetric(polyA, t, polyB, t);
        CHECK(m.pointCount == 0);
    }

    SECTION("Tangent on right")
    {
        Polygon polyB = makeRectangle(Vec2{1.999f, 0.0f}, 1.0f, 1.0f);
        Manifold manifold = collideSymmetric(polyA, t, polyB, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.normal.x == Approx(1.0f).margin(0.001f));
        CHECK(std::abs(manifold.normal.y) == Approx(0.0f).margin(0.001f));
        CHECK(manifold.points[0].separation <= Approx(0.0f).margin(0.01f));
        CHECK(manifold.points[1].separation <= Approx(0.0f).margin(0.01f));
    }

    SECTION("Tangent on top")
    {
        Polygon polyB = makeRectangle(Vec2{0.0f, 1.999f}, 1.0f, 1.0f);
        Manifold manifold = collideSymmetric(polyA, t, polyB, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(std::abs(manifold.normal.x) == Approx(0.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].separation <= Approx(0.0f).margin(0.01f));
        CHECK(manifold.points[1].separation <= Approx(0.0f).margin(0.01f));
    }

    SECTION("Overlapping")
    {
        Polygon polyB = makeRectangle(Vec2{0.5f, 0.5f}, 1.0f, 1.0f);
        Manifold manifold = collideSymmetric(polyA, t, polyB, t);
        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.points[0].separation < 0.0f);
        CHECK(manifold.points[1].separation < 0.0f);
    }

    SECTION("Small polygon poking out of a large one near its side")
    {
        // Along x the projection of the small box lies inside the large one: the shortest way out is up by 1.5,
        // not sideways by the width of the small box
        const Polygon large = makeRectangle(Vec2{5.0f, 5.0f}, 5.0f, 5.0f);
        const Polygon small = makeRectangle(Vec2{1.5f, 9.5f}, 0.5f, 1.0f);
        const Manifold manifold = collideSymmetric(large, t, small, t);

        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-1.5f).margin(0.001f));
        CHECK(manifold.points[1].separation == Approx(-1.5f).margin(0.001f));
    }

    SECTION("Segment crossing into a polygon")
    {
        // The projection of a segment on its own normal is a single point: the depth along it is the distance to
        // the closest polygon side, not zero
        const Polygon box = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f);
        const Segment segment{Vec2{-0.5f, 0.8f}, Vec2{0.5f, 0.8f}};
        const Manifold manifold = collideSymmetric(box, t, segment, t);

        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.normal.x == Approx(0.0f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(1.0f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-0.2f).margin(0.001f));
        CHECK(manifold.points[1].separation == Approx(-0.2f).margin(0.001f));
    }

    SECTION("Rotated overlap")
    {
        const Polygon rotatedA = makeRectangle(Vec2{0.0f, 0.0f}, 1.0f, 1.0f, 0.5f);
        const Polygon rotatedB = makeRectangle(Vec2{0.5f, 0.5f}, 1.0f, 1.0f, 0.25f);
        const Transform transform{Vec2{0.0f, 0.0f}, 0.0f};
        const Manifold manifold = collideSymmetric(rotatedA, transform, rotatedB, transform);

        REQUIRE(manifold.pointCount == 2);
        CHECK(manifold.normal.x == Approx(0.877579f).margin(0.001f));
        CHECK(manifold.normal.y == Approx(0.479423f).margin(0.001f));
        CHECK(manifold.points[0].point.x == Approx(-0.610249f).margin(0.001f));
        CHECK(manifold.points[0].point.y == Approx(0.806114f).margin(0.001f));
        CHECK(manifold.points[1].point.x == Approx(-0.221508f).margin(0.001f));
        CHECK(manifold.points[1].point.y == Approx(-0.716316f).margin(0.001f));
        CHECK(manifold.points[0].separation == Approx(-1.537806f).margin(0.001f));
        CHECK(manifold.points[1].separation == Approx(-1.537806f).margin(0.001f));
        CHECK(manifold.points[0].anchorA == manifold.points[0].point);
        CHECK(manifold.points[0].anchorB == manifold.points[0].point);
        CHECK(manifold.points[1].anchorA == manifold.points[1].point);
        CHECK(manifold.points[1].anchorB == manifold.points[1].point);
    }
}

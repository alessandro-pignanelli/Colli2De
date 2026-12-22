#include <colli2de/Shapes.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <format>

using namespace c2d;
using Catch::Approx;

namespace
{

void checkVertices(const Polygon& polygon, std::initializer_list<Vec2> expected)
{
    REQUIRE(polygon.count == expected.size());
    uint8_t index = 0;
    for (const Vec2 vertex : expected)
    {
        CHECK(polygon.vertices[index].x == Approx(vertex.x).margin(1e-6f));
        CHECK(polygon.vertices[index].y == Approx(vertex.y).margin(1e-6f));
        ++index;
    }
}

// Every vertex lies behind or on every edge, and the normals point out of the polygon
void checkConvexCounterClockwise(const Polygon& polygon)
{
    for (uint8_t edge = 0; edge < polygon.count; ++edge)
    {
        const Vec2 start = polygon.vertices[edge];
        const Vec2 end = polygon.vertices[(edge + 1) % polygon.count];
        CHECK((end - start).cross(polygon.normals[edge]) < 0.0f);
        CHECK(polygon.normals[edge].length() == Approx(1.0f));
        for (uint8_t vertex = 0; vertex < polygon.count; ++vertex)
            CHECK(polygon.normals[edge].dot(polygon.vertices[vertex] - start) <= 1e-5f);
    }
}

} // namespace

TEST_CASE("Shapes report their type", "[Shapes]")
{
    CHECK(Circle{}.getType() == ShapeType::Circle);
    CHECK(Capsule{}.getType() == ShapeType::Capsule);
    CHECK(Segment{}.getType() == ShapeType::Segment);
    CHECK(Polygon{}.getType() == ShapeType::Polygon);
    CHECK(std::format("{}", ShapeType::Capsule) == "Capsule");
}

TEST_CASE("Default shapes have unit radius or no extent", "[Shapes]")
{
    CHECK(Circle{} == Circle{Vec2{0.0f, 0.0f}, 1.0f});
    CHECK(Capsule{} == Capsule{Vec2{0.0f, 0.0f}, Vec2{0.0f, 0.0f}, 1.0f});
    CHECK(Segment{} == Segment{Vec2{0.0f, 0.0f}, Vec2{0.0f, 0.0f}});
    CHECK(Polygon{}.count == 0);
}

TEST_CASE("Shapes compare their geometry", "[Shapes]")
{
    CHECK(Circle{{1.0f, 2.0f}, 3.0f} != Circle{{1.0f, 2.0f}, 3.5f});
    CHECK(Circle{{1.0f, 2.0f}, 3.0f} != Circle{{1.0f, 2.5f}, 3.0f});
    CHECK(Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.5f} == Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.5f});
    CHECK(Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.5f} != Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.6f});
    CHECK(Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.5f} != Capsule{{0.0f, 0.0f}, {2.0f, 0.0f}, 0.5f});
    CHECK(Segment{{0.0f, 0.0f}, {1.0f, 0.0f}} == Segment{{0.0f, 0.0f}, {1.0f, 0.0f}});
    CHECK(Segment{{0.0f, 0.0f}, {1.0f, 0.0f}} != Segment{{0.0f, 1.0f}, {1.0f, 0.0f}});
    CHECK(makeRectangle({0.0f, 0.0f}, 1.0f, 1.0f) == makeRectangle({0.0f, 0.0f}, 1.0f, 1.0f));
    CHECK(makeRectangle({0.0f, 0.0f}, 1.0f, 1.0f) != makeRectangle({0.0f, 0.0f}, 1.0f, 2.0f));
    CHECK(makeRectangle({0.0f, 0.0f}, 1.0f, 1.0f) != makeTriangle({0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}));
}

TEST_CASE("Rectangles have their corners counter-clockwise from the bottom left", "[Shapes][Polygon]")
{
    const Polygon rectangle = makeRectangle({1.0f, 2.0f}, 2.0f, 1.0f);

    checkVertices(rectangle, {{-1.0f, 1.0f}, {3.0f, 1.0f}, {3.0f, 3.0f}, {-1.0f, 3.0f}});
    checkConvexCounterClockwise(rectangle);
    CHECK(rectangle.normals[0] == Vec2(0.0f, -1.0f));
    CHECK(rectangle.normals[1] == Vec2(1.0f, 0.0f));
}

TEST_CASE("Rotated rectangles turn their corners around the center", "[Shapes][Polygon]")
{
    const Polygon rectangle = makeRectangle({0.0f, 0.0f}, 2.0f, 1.0f, PI / 2.0f);

    checkVertices(rectangle, {{1.0f, -2.0f}, {1.0f, 2.0f}, {-1.0f, 2.0f}, {-1.0f, -2.0f}});
    checkConvexCounterClockwise(rectangle);
}

TEST_CASE("Regular polygons place their vertices on a circle", "[Shapes][Polygon]")
{
    const Polygon hexagon = makeRegularPolygon(6, {1.0f, 1.0f}, 2.0f);

    REQUIRE(hexagon.count == 6);
    for (uint8_t index = 0; index < hexagon.count; ++index)
        CHECK((hexagon.vertices[index] - Vec2{1.0f, 1.0f}).length() == Approx(2.0f));
    CHECK(hexagon.vertices[0] == Vec2(3.0f, 1.0f));
    checkConvexCounterClockwise(hexagon);
}

TEST_CASE("Triangles are wound counter-clockwise whatever the order of their vertices", "[Shapes][Polygon]")
{
    const Polygon counterClockwise = makeTriangle({0.0f, 0.0f}, {2.0f, 0.0f}, {0.0f, 2.0f});
    const Polygon clockwise = makeTriangle({0.0f, 0.0f}, {0.0f, 2.0f}, {2.0f, 0.0f});

    checkVertices(counterClockwise, {{0.0f, 0.0f}, {2.0f, 0.0f}, {0.0f, 2.0f}});
    checkConvexCounterClockwise(counterClockwise);
    checkConvexCounterClockwise(clockwise);
    CHECK(clockwise.vertices[0] == Vec2(0.0f, 0.0f));
}

TEST_CASE("Polygons keep convex counter-clockwise vertices as given", "[Shapes][Polygon]")
{
    const Polygon polygon = makePolygon({{1.0f, 0.0f}, {2.0f, 1.0f}, {1.0f, 2.0f}, {0.0f, 1.0f}});

    checkVertices(polygon, {{1.0f, 0.0f}, {2.0f, 1.0f}, {1.0f, 2.0f}, {0.0f, 1.0f}});
    checkConvexCounterClockwise(polygon);
}

TEST_CASE("Polygons wind clockwise vertices counter-clockwise", "[Shapes][Polygon]")
{
    const Polygon polygon = makePolygon({{1.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 2.0f}, {2.0f, 1.0f}});

    checkVertices(polygon, {{1.0f, 0.0f}, {2.0f, 1.0f}, {1.0f, 2.0f}, {0.0f, 1.0f}});
    checkConvexCounterClockwise(polygon);
}

TEST_CASE("Polygons are the convex hull of their points", "[Shapes][Polygon]")
{
    const Polygon polygon =
        makePolygon({{0.0f, 0.0f}, {1.0f, 1.0f}, {2.0f, 0.0f}, {2.0f, 2.0f}, {1.0f, 0.0f}, {0.0f, 2.0f}, {2.0f, 2.0f}});

    checkVertices(polygon, {{0.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 2.0f}, {0.0f, 2.0f}});
    checkConvexCounterClockwise(polygon);
}

TEST_CASE("Polygons built from vertex arrays keep their vertices", "[Shapes][Polygon]")
{
    const std::array<Vec2, 3> vertices{Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{0.0f, 1.0f}};
    const Polygon polygon{vertices, 3};

    checkVertices(polygon, {{0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}});
    checkConvexCounterClockwise(polygon);
}

#if defined(DBG) || defined(ENABLE_ASSERT)
TEST_CASE("Invalid polygons are rejected", "[Shapes][Polygon]")
{
    const std::array<Vec2, 3> vertices{Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{0.0f, 1.0f}};

    CHECK_THROWS(Polygon{vertices, 4});
    CHECK_THROWS(Polygon{vertices, 2});
    CHECK_THROWS(makeTriangle({0.0f, 0.0f}, {1.0f, 1.0f}, {2.0f, 2.0f}));
    CHECK_THROWS(makePolygon({{0.0f, 0.0f}, {1.0f, 1.0f}, {2.0f, 2.0f}}));
    CHECK_THROWS(makeRectangle({0.0f, 0.0f}, 0.0f, 1.0f));
    CHECK_THROWS(makeRegularPolygon(2, {0.0f, 0.0f}, 1.0f));
}
#endif

TEST_CASE("Shapes print their geometry", "[Shapes]")
{
    CHECK(std::format("{}", Circle{{1.0f, 2.0f}, 3.0f}) == "Circle(center=Vec2(1, 2), radius=3)");
    CHECK(std::format("{}", Capsule{{0.0f, 0.0f}, {1.0f, 0.0f}, 0.5f}) ==
          "Capsule(center1=Vec2(0, 0), center2=Vec2(1, 0), radius=0.5)");
    CHECK(std::format("{}", Segment{{0.0f, 0.0f}, {1.0f, 0.0f}}) == "Segment(start=Vec2(0, 0), end=Vec2(1, 0))");
    CHECK(std::format("{}", makeTriangle({0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f})) ==
          "Polygon(count=3, vertices=[Vec2(0, 0), Vec2(1, 0), Vec2(0, 1)])");
    CHECK(std::format("{}", ShapeVariant{Circle{{1.0f, 2.0f}, 3.0f}}) ==
          "ShapeVariant(type=Circle, data=Circle(center=Vec2(1, 2), radius=3))");
}

#include <colli2de/Registry.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>

using namespace c2d;
using Catch::Approx;

namespace
{

using PlainRegistry = Registry<int>;
using GridRegistry = Registry<int, PartitioningMethod::Grid>;

constexpr uint32_t smallCellSize = 2;
const Polygon unitBox = makeRectangle({0.0f, 0.0f}, 0.5f, 0.5f);
const Polygon floorBox = makeRectangle({0.0f, 0.0f}, 5.0f, 0.5f);

template <typename RegistryType>
RegistryType makeRegistry()
{
    if constexpr (std::is_same_v<RegistryType, GridRegistry>)
        return GridRegistry(smallCellSize);
    else
        return PlainRegistry();
}

template <typename Overlaps>
std::vector<int> overlappedEntities(const Overlaps& overlaps)
{
    std::vector<int> entities;
    for (const auto& overlap : overlaps)
        entities.push_back(overlap.entity);
    std::sort(entities.begin(), entities.end());
    return entities;
}

} // namespace

TEMPLATE_TEST_CASE("Registry overlapShape finds the shapes a query shape overlaps",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({0.0f, 0.0f}));
    const ShapeId floorShape = registry.addShape(1, floorBox);
    registry.createEntity(2, BodyType::Dynamic, Transform({20.0f, 0.0f}));
    registry.addShape(2, unitBox);

    const auto overlaps = registry.overlapShape(unitBox, Transform({1.0f, 0.75f}));

    REQUIRE(overlaps.size() == 1);
    CHECK(overlaps[0].entity == 1);
    CHECK(overlaps[0].shape == floorShape);
    CHECK(overlaps[0].manifold.normal.x == Approx(0.0f));
    CHECK(overlaps[0].manifold.normal.y == Approx(-1.0f));
    CHECK(overlaps[0].manifold.points[0].separation == Approx(-0.25f));
}

TEMPLATE_TEST_CASE("Registry overlapShape finds every body type", "[Registry][Overlap]", PlainRegistry, GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({-0.5f, 0.0f}));
    registry.addShape(1, unitBox);
    registry.createEntity(2, BodyType::Dynamic, Transform({0.5f, 0.0f}));
    registry.addShape(2, unitBox);
    registry.createEntity(3, BodyType::Bullet, Transform({0.0f, 0.5f}));
    registry.addShape(3, unitBox);

    const auto overlaps = registry.overlapShape(Circle{{0.0f, 0.0f}, 0.75f}, Transform({0.0f, 0.0f}));

    CHECK(overlappedEntities(overlaps) == std::vector<int>{1, 2, 3});
}

TEMPLATE_TEST_CASE("Registry overlapShape finds nothing in empty space",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({0.0f, 0.0f}));
    registry.addShape(1, floorBox);

    CHECK(registry.overlapShape(unitBox, Transform({0.0f, 3.0f})).empty());
    CHECK(PlainRegistry().overlapShape(unitBox, Transform({0.0f, 0.0f})).empty());
}

TEMPLATE_TEST_CASE("Registry overlapShape ignores shapes outside the mask",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    constexpr BitMaskType floorCategory = 0b01;
    constexpr BitMaskType enemyCategory = 0b10;
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({0.0f, 0.0f}));
    registry.addShape(1, floorBox, floorCategory);
    registry.createEntity(2, BodyType::Dynamic, Transform({0.5f, 0.5f}));
    registry.addShape(2, unitBox, enemyCategory);

    const auto overlaps = registry.overlapShape(unitBox, Transform({0.0f, 0.5f}), floorCategory);

    CHECK(overlappedEntities(overlaps) == std::vector<int>{1});
}

TEMPLATE_TEST_CASE("Registry overlapShape ignores inactive shapes", "[Registry][Overlap]", PlainRegistry, GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({0.0f, 0.0f}));
    const ShapeId floorShape = registry.addShape(1, floorBox);
    registry.setShapeActive(floorShape, false);

    CHECK(registry.overlapShape(unitBox, Transform({0.0f, 0.5f})).empty());
}

TEMPLATE_TEST_CASE("Registry overlapShape reports every overlapped shape of an entity once",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform({0.0f, 0.0f}));
    const ShapeId leftShape = registry.addShape(1, makeRectangle({-3.0f, 0.0f}, 3.0f, 0.5f));
    const ShapeId rightShape = registry.addShape(1, makeRectangle({3.0f, 0.0f}, 3.0f, 0.5f));

    const auto overlaps = registry.overlapShape(makeRectangle({0.0f, 0.0f}, 5.0f, 0.5f), Transform({0.0f, 0.5f}));

    std::vector<ShapeId> shapes;
    for (const auto& overlap : overlaps)
        shapes.push_back(overlap.shape);
    std::sort(shapes.begin(), shapes.end());
    CHECK(shapes == std::vector<ShapeId>{leftShape, rightShape});
}

TEMPLATE_TEST_CASE("Registry overlapShape tests bullets along their last motion",
                   "[Registry][Overlap][Bullet]",
                   PlainRegistry,
                   GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Bullet, Transform({-5.0f, 0.0f}));
    registry.addShape(1, Circle{{0.0f, 0.0f}, 0.25f});
    registry.teleportEntity(1, Transform({5.0f, 0.0f}));

    const auto overlaps = registry.overlapShape(unitBox, Transform({0.0f, 0.0f}));

    REQUIRE(overlaps.size() == 1);
    CHECK(overlaps[0].entity == 1);
    CHECK(overlaps[0].manifold.normal.x == Approx(-1.0f));
    CHECK(registry.overlapShape(unitBox, Transform({0.0f, 2.0f})).empty());
}

TEMPLATE_TEST_CASE("Registry overlapShape leaves the registry unchanged",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Dynamic, Transform({0.0f, 0.0f}));
    registry.addShape(1, floorBox);
    const auto registryBefore = registry;

    const auto overlaps = registry.overlapShape(unitBox, Transform({0.0f, 0.5f}));

    REQUIRE(overlaps.size() == 1);
    CHECK(registry == registryBefore);
    CHECK(registry.size() == 1);
    CHECK(registry.getCollidingPairs().empty());
}

TEMPLATE_TEST_CASE("Registry moveEntity turns the shapes of an entity by the rotation it is moved by",
                   "[Registry][Overlap]",
                   PlainRegistry,
                   GridRegistry)
{
    constexpr float quarterTurn = 1.5707964f;
    auto registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Dynamic, Transform({0.0f, 0.0f}));
    registry.addShape(1, makeRectangle({0.0f, 0.0f}, 2.0f, 0.1f));

    registry.moveEntity(1, Transform({0.0f, 0.0f}, quarterTurn));

    const Polygon probe = makeRectangle({0.0f, 0.0f}, 0.2f, 0.2f);
    CHECK(registry.overlapShape(probe, Transform({0.0f, 1.5f})).size() == 1);
    CHECK(registry.overlapShape(probe, Transform({1.5f, 0.0f})).empty());
}

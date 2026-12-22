#include <colli2de/Registry.hpp>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace c2d;

namespace
{

using PlainRegistry = Registry<int>;
using GridRegistry = Registry<int, PartitioningMethod::Grid>;

constexpr uint32_t smallCellSize = 2;
const Polygon unitBox = makeRectangle({0.0f, 0.0f}, 0.5f, 0.5f);
const Circle smallCircle{{0.0f, 0.0f}, 0.25f};

template <typename RegistryType>
RegistryType makeRegistry()
{
    if constexpr (std::is_same_v<RegistryType, GridRegistry>)
        return GridRegistry(smallCellSize);
    else
        return PlainRegistry();
}

} // namespace

TEMPLATE_TEST_CASE("Registry shapes added to a bullet after it moved collide along its last motion",
                   "[Registry][Bullet]",
                   PlainRegistry,
                   GridRegistry)
{
    TestType registry = makeRegistry<TestType>();
    registry.createEntity(1, BodyType::Static, Transform{{5.0f, 0.0f}, 0.0f});
    registry.addShape(1, unitBox);
    registry.createEntity(2, BodyType::Bullet, Transform{{0.0f, 0.0f}, 0.0f});
    registry.moveEntity(2, Vec2{10.0f, 0.0f});
    registry.addShape(2, smallCircle);

    CHECK(registry.getCollidingPairs().size() == 1);
    CHECK(registry.getCollisions(1).size() == 1);
    CHECK(registry.getCollisions(2).size() == 1);
    CHECK(registry.rayCast(Ray{{4.0f, -1.0f}, {6.0f, 1.0f}}).size() == 2);
    CHECK(registry.overlapShape(unitBox, Transform{{2.0f, 0.0f}, 0.0f}).size() == 1);
}

TEMPLATE_TEST_CASE("Registry bullets turning in place collide with what their rotation sweeps through",
                   "[Registry][Bullet]",
                   PlainRegistry,
                   GridRegistry)
{
    TestType registry = makeRegistry<TestType>();
    const Circle offCenterCircle{{3.0f, 0.0f}, 0.25f};
    registry.createEntity(1, BodyType::Bullet, Transform{{0.0f, 0.0f}, 0.0f});
    registry.addShape(1, offCenterCircle);
    registry.createEntity(2, BodyType::Static, Transform{{0.0f, 3.0f}, 0.0f});
    registry.addShape(2, smallCircle);
    registry.moveEntity(1, Transform{{0.0f, 0.0f}, PI});

    CHECK(registry.areColliding(1, 2));
    CHECK(registry.getCollidingPairs().size() == 1);
    CHECK(registry.getCollisions(1).size() == 1);
    CHECK(registry.getCollisions(2).size() == 1);
}

TEMPLATE_TEST_CASE("Registry entities never collide with themselves", "[Registry]", PlainRegistry, GridRegistry)
{
    TestType registry = makeRegistry<TestType>();
    for (const BodyType type : {BodyType::Static, BodyType::Dynamic, BodyType::Bullet})
    {
        const int id = static_cast<int>(type);
        registry.createEntity(id, type, Transform{{10.0f * id, 0.0f}, 0.0f});
        registry.addShape(id, unitBox);
        registry.addShape(id, smallCircle);
        INFO("body type " << id);
        CHECK_FALSE(registry.areColliding(id, id));
        CHECK(registry.getCollisions(id).empty());
    }
    CHECK(registry.getCollidingPairs().empty());
}

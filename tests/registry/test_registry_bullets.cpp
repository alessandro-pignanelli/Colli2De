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

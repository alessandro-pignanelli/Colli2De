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

template <typename RegistryType>
RegistryType makeRegistry()
{
    if constexpr (std::is_same_v<RegistryType, GridRegistry>)
        return GridRegistry(smallCellSize);
    else
        return PlainRegistry();
}

} // namespace

TEMPLATE_TEST_CASE("Registry clear removes every entity and shape", "[Registry]", PlainRegistry, GridRegistry)
{
    TestType registry = makeRegistry<TestType>();
    for (const BodyType type : {BodyType::Static, BodyType::Dynamic, BodyType::Bullet})
    {
        const int id = static_cast<int>(type);
        registry.createEntity(id, type, Transform{{0.5f * id, 0.0f}, 0.0f});
        registry.addShape(id, unitBox);
    }
    REQUIRE(registry.getCollidingPairs().size() == 3);

    registry.clear();

    CHECK(registry.size() == 0);
    CHECK(registry.getCollidingPairs().empty());
    CHECK(registry.rayCast(InfiniteRay{{-5.0f, 0.0f}, {1.0f, 0.0f}}).empty());
    CHECK(registry.overlapShape(unitBox, Transform{}).empty());
    CHECK(registry == makeRegistry<TestType>());

    registry.createEntity(1, BodyType::Dynamic, Transform{});
    CHECK(registry.addShape(1, unitBox) == 0);
    registry.createEntity(2, BodyType::Static, Transform{});
    registry.addShape(2, unitBox);
    CHECK(registry.getCollidingPairs().size() == 1);
}

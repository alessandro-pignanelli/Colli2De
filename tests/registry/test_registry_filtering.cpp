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

constexpr BitMaskType firstCategory = 0b01;
constexpr BitMaskType secondCategory = 0b10;
constexpr BitMaskType noCategory = 0b00;

struct ShapeBits
{
    BitMaskType category;
    BitMaskType mask;
};

template <typename RegistryType>
RegistryType makeOverlappingPair(BodyType secondType, ShapeBits firstBits, ShapeBits secondBits)
{
    RegistryType registry = [] -> RegistryType
    {
        if constexpr (std::is_same_v<RegistryType, GridRegistry>)
            return GridRegistry(smallCellSize);
        else
            return PlainRegistry();
    }();
    registry.createEntity(1, BodyType::Dynamic, Transform{{0.0f, 0.0f}, 0.0f});
    registry.addShape(1, unitBox, firstBits.category, firstBits.mask);
    registry.createEntity(2, secondType, Transform{{0.5f, 0.0f}, 0.0f});
    registry.addShape(2, unitBox, secondBits.category, secondBits.mask);
    return registry;
}

template <typename RegistryType>
void checkPairCollides(RegistryType& registry, bool isExpectedToCollide)
{
    const size_t expectedCount = isExpectedToCollide ? 1 : 0;
    CHECK(registry.getCollidingPairs().size() == expectedCount);
    CHECK(registry.getCollisions(1).size() == expectedCount);
    CHECK(registry.getCollisions(2).size() == expectedCount);
    CHECK(registry.areColliding(1, 2) == isExpectedToCollide);
    CHECK(registry.areColliding(2, 1) == isExpectedToCollide);
}

} // namespace

TEMPLATE_TEST_CASE("Registry shapes collide when the mask of either matches the category of the other",
                   "[Registry][filtering]",
                   PlainRegistry,
                   GridRegistry)
{
    for (const BodyType secondType : {BodyType::Static, BodyType::Dynamic})
    {
        INFO("second body type " << static_cast<int>(secondType));
        auto firstMaskMatches =
            makeOverlappingPair<TestType>(secondType, {firstCategory, secondCategory}, {secondCategory, noCategory});
        checkPairCollides(firstMaskMatches, true);

        auto secondMaskMatches =
            makeOverlappingPair<TestType>(secondType, {firstCategory, noCategory}, {secondCategory, firstCategory});
        checkPairCollides(secondMaskMatches, true);
    }
}

TEMPLATE_TEST_CASE("Registry shapes whose masks match neither category do not collide",
                   "[Registry][filtering]",
                   PlainRegistry,
                   GridRegistry)
{
    for (const BodyType secondType : {BodyType::Static, BodyType::Dynamic})
    {
        INFO("second body type " << static_cast<int>(secondType));
        auto ownCategoriesOnly =
            makeOverlappingPair<TestType>(secondType, {firstCategory, firstCategory}, {secondCategory, secondCategory});
        checkPairCollides(ownCategoriesOnly, false);

        auto sameCategoryNoMask =
            makeOverlappingPair<TestType>(secondType, {firstCategory, noCategory}, {firstCategory, noCategory});
        checkPairCollides(sameCategoryNoMask, false);
    }
}

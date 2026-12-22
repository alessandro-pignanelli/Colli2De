#include <colli2de/Transform.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <format>
#include <numbers>

using namespace c2d;
using Catch::Approx;

namespace
{

constexpr float quarterTurn = std::numbers::pi_v<float> / 2.0f;
constexpr float sineTolerance = 1e-6f;

void checkTransform(const Transform& actual, Vec2 translation, float angleRadians)
{
    const Rotation expectedRotation{angleRadians};
    CHECK(actual.translation.x == Approx(translation.x));
    CHECK(actual.translation.y == Approx(translation.y));
    CHECK(actual.rotation.angleRadians == Approx(angleRadians));
    CHECK(actual.rotation.sin == Approx(expectedRotation.sin).margin(sineTolerance));
    CHECK(actual.rotation.cos == Approx(expectedRotation.cos).margin(sineTolerance));
}

} // namespace

TEST_CASE("Transforms move points to the world and back", "[Transform]")
{
    const Transform transform{Vec2{1.0f, 2.0f}, quarterTurn};

    const Vec2 world = transform.apply({1.0f, 0.0f});
    CHECK(world.x == Approx(1.0f));
    CHECK(world.y == Approx(3.0f));
    const Vec2 local = transform.toLocal(world);
    CHECK(local.x == Approx(1.0f));
    CHECK(local.y == Approx(0.0f).margin(sineTolerance));
}

TEST_CASE("Transforms built from a translation do not rotate", "[Transform]")
{
    checkTransform(Transform{}, {0.0f, 0.0f}, 0.0f);
    checkTransform(Transform{Vec2{1.0f, 2.0f}}, {1.0f, 2.0f}, 0.0f);
    checkTransform(Transform(Vec2{1.0f, 2.0f}, Rotation{0.5f}), {1.0f, 2.0f}, 0.5f);
}

TEST_CASE("Transforms add and subtract translations and angles", "[Transform]")
{
    const Transform first{Vec2{1.0f, 2.0f}, 0.5f};
    const Transform second{Vec2{3.0f, -1.0f}, 0.25f};

    checkTransform(first + second, {4.0f, 1.0f}, 0.75f);
    checkTransform(first - second, {-2.0f, 3.0f}, 0.25f);

    Transform transform = first;
    transform += second;
    checkTransform(transform, {4.0f, 1.0f}, 0.75f);
    transform -= second;
    checkTransform(transform, {1.0f, 2.0f}, 0.5f);
}

TEST_CASE("Transforms combine with scalars", "[Transform]")
{
    const Transform transform{Vec2{2.0f, -4.0f}, 0.5f};

    checkTransform(transform + 1.0f, {3.0f, -3.0f}, 1.5f);
    checkTransform(transform - 1.0f, {1.0f, -5.0f}, -0.5f);
    checkTransform(transform * 2.0f, {4.0f, -8.0f}, 1.0f);
    checkTransform(transform / 2.0f, {1.0f, -2.0f}, 0.25f);

    Transform result = transform;
    result += 1.0f;
    checkTransform(result, {3.0f, -3.0f}, 1.5f);
    result -= 1.0f;
    checkTransform(result, {2.0f, -4.0f}, 0.5f);
    result *= 2.0f;
    checkTransform(result, {4.0f, -8.0f}, 1.0f);
    result /= 2.0f;
    checkTransform(result, {2.0f, -4.0f}, 0.5f);
}

TEST_CASE("Transforms compare their translations and angles", "[Transform]")
{
    const Transform transform{Vec2{1.0f, 2.0f}, 0.5f};

    CHECK(transform == Transform{Vec2{1.0f, 2.0f}, 0.5f});
    CHECK(transform != Transform{Vec2{1.0f, 2.5f}, 0.5f});
    CHECK(transform != Transform{Vec2{1.0f, 2.0f}, 0.6f});
}

TEST_CASE("Transforms print their translation and rotation", "[Transform]")
{
    const Transform transform{Vec2{1.0f, 2.0f}};

    CHECK(transform.toString() == "Transform(translation=Vec2(1, 2), rotation=Rotation(angleRadians=0, sin=0, cos=1))");
    CHECK(std::format("{}", transform) == transform.toString());
}

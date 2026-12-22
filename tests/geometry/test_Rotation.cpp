#include <colli2de/Transform.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <numbers>

using namespace c2d;
using Catch::Approx;

namespace
{

constexpr float quarterTurn = std::numbers::pi_v<float> / 2.0f;
constexpr float sineTolerance = 1e-6f;

void checkMatchesAngle(const Rotation& rotation, float angleRadians)
{
    const Rotation expected{angleRadians};
    CHECK(rotation.angleRadians == Approx(expected.angleRadians));
    CHECK(rotation.sin == Approx(expected.sin).margin(sineTolerance));
    CHECK(rotation.cos == Approx(expected.cos).margin(sineTolerance));
}

} // namespace

TEST_CASE("Adding a rotation to another turns it by the sum of their angles", "[Rotation]")
{
    Rotation halfTurn{quarterTurn};
    halfTurn += Rotation{quarterTurn};
    checkMatchesAngle(halfTurn, 2.0f * quarterTurn);

    Rotation rotation{0.5f};
    rotation += Rotation{0.3f};
    checkMatchesAngle(rotation, 0.8f);
}

TEST_CASE("Subtracting a rotation from another turns it by the difference of their angles", "[Rotation]")
{
    Rotation noTurn{quarterTurn};
    noTurn -= Rotation{quarterTurn};
    checkMatchesAngle(noTurn, 0.0f);

    Rotation rotation{0.5f};
    rotation -= Rotation{0.8f};
    checkMatchesAngle(rotation, -0.3f);
}

TEST_CASE("Adding transforms turns the rotation by the sum of their angles", "[Rotation][Transform]")
{
    Transform transform{Vec2{1.0f, 2.0f}, 0.5f};
    transform += Transform{Vec2{3.0f, 4.0f}, 0.3f};
    checkMatchesAngle(transform.rotation, 0.8f);

    transform -= Transform{Vec2{3.0f, 4.0f}, 0.3f};
    checkMatchesAngle(transform.rotation, 0.5f);
}

#include <colli2de/Vec2.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <format>
#include <sstream>

using namespace c2d;
using Catch::Approx;

namespace
{

void checkVector(Vec2 actual, Vec2 expected)
{
    CHECK(actual.x == Approx(expected.x));
    CHECK(actual.y == Approx(expected.y));
}

} // namespace

TEST_CASE("Vec2 measures its length", "[Vec2]")
{
    const Vec2 vector{3.0f, -4.0f};

    CHECK(vector.length() == Approx(5.0f));
    CHECK(vector.lengthSqr() == Approx(25.0f));
    CHECK(vector.inverseLength() == Approx(0.2f));
    checkVector(vector.normalize(), {0.6f, -0.8f});
    checkVector(Vec2::normalized(3.0f, -4.0f), {0.6f, -0.8f});
    CHECK(Vec2{}.length() == 0.0f);
}

TEST_CASE("Vec2 computes dot and cross products", "[Vec2]")
{
    const Vec2 first{2.0f, 3.0f};
    const Vec2 second{-1.0f, 4.0f};

    CHECK(first.dot(second) == Approx(10.0f));
    CHECK(first.cross(second) == Approx(11.0f));
    CHECK(second.cross(first) == Approx(-11.0f));
}

TEST_CASE("Vec2 interpolates towards another vector", "[Vec2]")
{
    const Vec2 start{1.0f, 2.0f};
    const Vec2 end{5.0f, -2.0f};

    checkVector(start.interpolate(end, 0.0f), start);
    checkVector(start.interpolate(end, 0.25f), {2.0f, 1.0f});
    checkVector(start.interpolate(end, 1.0f), end);
}

TEST_CASE("Vec2 finds its larger coordinate and absolute value", "[Vec2]")
{
    CHECK(Vec2{1.0f, 3.0f}.getBigger() == 3.0f);
    CHECK(Vec2{-1.0f, -3.0f}.getBigger() == -1.0f);
    checkVector(Vec2{-1.5f, 2.0f}.abs(), {1.5f, 2.0f});
}

TEST_CASE("Vec2 combines with vectors component by component", "[Vec2]")
{
    const Vec2 first{6.0f, 8.0f};
    const Vec2 second{2.0f, -4.0f};

    checkVector(first + second, {8.0f, 4.0f});
    checkVector(first - second, {4.0f, 12.0f});
    checkVector(first * second, {12.0f, -32.0f});
    checkVector(first / second, {3.0f, -2.0f});
    checkVector(-first, {-6.0f, -8.0f});

    Vec2 vector = first;
    vector += second;
    checkVector(vector, {8.0f, 4.0f});
    vector -= second;
    checkVector(vector, first);
    vector *= second;
    checkVector(vector, {12.0f, -32.0f});
    vector /= second;
    checkVector(vector, first);
}

TEST_CASE("Vec2 combines with scalars on either side", "[Vec2]")
{
    const Vec2 vector{6.0f, -8.0f};

    checkVector(vector + 2.0f, {8.0f, -6.0f});
    checkVector(vector - 2.0f, {4.0f, -10.0f});
    checkVector(vector * 2.0f, {12.0f, -16.0f});
    checkVector(vector / 2.0f, {3.0f, -4.0f});
    checkVector(2.0f + vector, {8.0f, -6.0f});
    checkVector(2.0f - vector, {-4.0f, 10.0f});
    checkVector(2.0f * vector, {12.0f, -16.0f});
    checkVector(24.0f / vector, {4.0f, -3.0f});

    Vec2 result = vector;
    result += 2.0f;
    checkVector(result, {8.0f, -6.0f});
    result -= 2.0f;
    checkVector(result, vector);
    result *= 2.0f;
    checkVector(result, {12.0f, -16.0f});
    result /= 2.0f;
    checkVector(result, vector);
}

TEST_CASE("Vec2 reads its coordinates by index", "[Vec2]")
{
    const Vec2 vector{1.5f, -2.5f};

    CHECK(vector[0] == 1.5f);
    CHECK(vector[1] == -2.5f);
}

TEST_CASE("Vec2 compares nearly equal vectors as equal", "[Vec2]")
{
    CHECK(Vec2{1.0f, 2.0f} == Vec2{1.0f + 1e-7f, 2.0f});
    CHECK(Vec2{1.0f, 2.0f} != Vec2{1.0f, 2.1f});
    CHECK_FALSE(Vec2{1.0f, 2.0f} != Vec2{1.0f, 2.0f});
}

TEST_CASE("Vec2 orders vectors by x, then by y", "[Vec2]")
{
    CHECK(Vec2{1.0f, 5.0f} < Vec2{2.0f, 0.0f});
    CHECK(Vec2{1.0f, 1.0f} < Vec2{1.0f, 2.0f});
    CHECK_FALSE(Vec2{1.0f, 2.0f} < Vec2{1.0f, 2.0f});
    CHECK(Vec2{2.0f, 0.0f} > Vec2{1.0f, 5.0f});
    CHECK(Vec2{1.0f, 2.0f} > Vec2{1.0f, 1.0f});
    CHECK_FALSE(Vec2{1.0f, 2.0f} > Vec2{1.0f, 2.0f});
}

TEST_CASE("Vec2 prints its coordinates", "[Vec2]")
{
    const Vec2 vector{1.5f, -2.0f};
    std::ostringstream stream;
    stream << vector;

    CHECK(vector.toString() == "Vec2(1.5, -2)");
    CHECK(stream.str() == "Vec2(1.5, -2)");
    CHECK(std::format("{}", vector) == "Vec2(1.5, -2)");
}

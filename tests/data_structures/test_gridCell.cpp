#include <colli2de/internal/data_structures/BroadPhaseTree.hpp>

#include <catch2/catch_test_macros.hpp>

using namespace c2d::detail;

TEST_CASE("Grid cells are ordered by column, then by row", "[GridCell]")
{
    const GridCell cell{1, 2};
    CHECK(cell == GridCell{1, 2});
    CHECK(cell != GridCell{1, 3});
    CHECK(cell < GridCell{1, 3});
    CHECK(cell < GridCell{2, -5});
    CHECK(cell > GridCell{1, 1});
    CHECK(cell > GridCell{0, 9});
    CHECK(cell <= GridCell{1, 2});
    CHECK(cell <= GridCell{1, 3});
    CHECK_FALSE(cell <= GridCell{0, 9});
    CHECK(cell >= GridCell{1, 2});
    CHECK(cell >= GridCell{0, 9});
    CHECK_FALSE(cell >= GridCell{2, 0});
}

#include <colli2de/internal/utils/RadixSort.hpp>

#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory_resource>
#include <random>
#include <vector>

using namespace c2d;
using namespace c2d::detail;

namespace
{

using IdPair = std::pair<uint32_t, uint32_t>;

std::vector<IdPair> randomPairs(size_t count, uint32_t maxFirst, uint32_t maxSecond, uint32_t seed)
{
    std::mt19937 generator(seed);
    std::uniform_int_distribution<uint32_t> firstDistribution(0, maxFirst);
    std::uniform_int_distribution<uint32_t> secondDistribution(0, maxSecond);

    std::vector<IdPair> pairs;
    pairs.reserve(count);
    for (size_t i = 0; i < count; ++i)
        pairs.emplace_back(firstDistribution(generator), secondDistribution(generator));
    return pairs;
}

void checkSortsLikeStdSort(std::vector<IdPair> pairs)
{
    std::vector<IdPair> expected = pairs;
    std::sort(expected.begin(), expected.end());

    sortIdPairs(pairs);
    CHECK(pairs == expected);
}

} // namespace

TEST_CASE("RadixSort | Empty and tiny inputs", "[RadixSort]")
{
    checkSortsLikeStdSort({});
    checkSortsLikeStdSort({{3, 1}});
    checkSortsLikeStdSort({{3, 1}, {1, 3}, {3, 0}, {1, 3}});
}

TEST_CASE("RadixSort | Matches std::sort on large inputs", "[RadixSort]")
{
    checkSortsLikeStdSort(randomPairs(10'000, 100'000, 100'000, 1));
    checkSortsLikeStdSort(randomPairs(10'000, 15, 200'000, 2));
    checkSortsLikeStdSort(randomPairs(10'000, 300'000, 7, 3));
    checkSortsLikeStdSort(randomPairs(5'000, 0, 0, 4));
    checkSortsLikeStdSort(randomPairs(5'000, 0, 1'000, 5));
    checkSortsLikeStdSort(randomPairs(5'000, 1'000, 0, 6));
}

TEST_CASE("RadixSort | Keeps duplicates", "[RadixSort]")
{
    std::vector<IdPair> pairs = randomPairs(2'000, 50, 50, 7);
    const std::vector<IdPair> copy = pairs;
    pairs.insert(pairs.end(), copy.begin(), copy.end());
    checkSortsLikeStdSort(pairs);
}

TEST_CASE("RadixSort | Handles the full id range", "[RadixSort]")
{
    constexpr uint32_t maxId = std::numeric_limits<uint32_t>::max();
    checkSortsLikeStdSort(randomPairs(4'000, maxId, maxId, 8));
}

TEST_CASE("RadixSort | Sorts vectors with a polymorphic allocator", "[RadixSort]")
{
    std::pmr::unsynchronized_pool_resource resource;
    const std::vector<IdPair> source = randomPairs(4'000, 70'000, 70'000, 9);
    std::pmr::vector<IdPair> pairs(source.begin(), source.end(), &resource);

    std::vector<IdPair> expected = source;
    std::sort(expected.begin(), expected.end());

    sortIdPairs(pairs);
    CHECK(std::equal(pairs.begin(), pairs.end(), expected.begin(), expected.end()));
}

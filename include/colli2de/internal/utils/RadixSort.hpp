#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace c2d::detail
{

namespace radix_sort
{

using IdPair = std::pair<uint32_t, uint32_t>;

constexpr uint32_t maxDigitBits = 12;
constexpr size_t bucketCount = size_t{1} << maxDigitBits;
// Below this size the setup of the counting passes costs more than a comparison sort
constexpr size_t minimumRadixSortSize = 256;

struct PairKeyLayout
{
    uint32_t secondBits;
    uint32_t keyBits;

    uint64_t keyOf(IdPair pair) const
    {
        return (static_cast<uint64_t>(pair.first) << secondBits) | pair.second;
    }
};

template <typename Allocator>
PairKeyLayout keyLayoutOf(const std::vector<IdPair, Allocator>& pairs)
{
    uint32_t firstBitsUnion = 0;
    uint32_t secondBitsUnion = 0;
    for (const auto& [first, second] : pairs)
    {
        firstBitsUnion |= first;
        secondBitsUnion |= second;
    }

    const auto secondBits = static_cast<uint32_t>(std::bit_width(secondBitsUnion));
    return {.secondBits = secondBits, .keyBits = secondBits + static_cast<uint32_t>(std::bit_width(firstBitsUnion))};
}

template <typename Allocator>
void scatterByDigit(const std::vector<IdPair, Allocator>& source,
                    std::vector<IdPair, Allocator>& destination,
                    PairKeyLayout layout,
                    std::pair<uint32_t, uint32_t> digitShiftAndBits)
{
    const auto [shift, bits] = digitShiftAndBits;
    const uint64_t digitMask = (uint64_t{1} << bits) - 1;

    std::array<uint32_t, bucketCount> offsets{};
    for (const IdPair pair : source)
        ++offsets[(layout.keyOf(pair) >> shift) & digitMask];

    uint32_t runningOffset = 0;
    for (size_t bucket = 0; bucket <= digitMask; ++bucket)
        runningOffset += std::exchange(offsets[bucket], runningOffset);

    for (const IdPair pair : source)
        destination[offsets[(layout.keyOf(pair) >> shift) & digitMask]++] = pair;
}

} // namespace radix_sort

// Sorts the pairs in lexicographic order, as std::sort does, with a least significant digit radix sort over the bits
// the ids actually use
template <typename Allocator>
void sortIdPairs(std::vector<std::pair<uint32_t, uint32_t>, Allocator>& pairs)
{
    using namespace radix_sort;

    if (pairs.size() < minimumRadixSortSize)
    {
        std::sort(pairs.begin(), pairs.end());
        return;
    }

    const PairKeyLayout layout = keyLayoutOf(pairs);
    const uint32_t passCount = (layout.keyBits + maxDigitBits - 1) / maxDigitBits;
    if (passCount == 0)
        return;

    const uint32_t digitBits = (layout.keyBits + passCount - 1) / passCount;
    std::vector<IdPair, Allocator> buffer(pairs.size(), pairs.get_allocator());
    for (uint32_t pass = 0; pass < passCount; ++pass)
    {
        scatterByDigit(pairs, buffer, layout, {pass * digitBits, digitBits});
        pairs.swap(buffer);
    }
}

} // namespace c2d::detail

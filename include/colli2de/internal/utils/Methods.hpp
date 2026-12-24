#pragma once

#include <cmath>

#if defined(_MSC_VER) && !defined(__clang__)
#define C2D_ALWAYS_INLINE __forceinline
#else
#define C2D_ALWAYS_INLINE [[gnu::always_inline]] inline
#endif

namespace c2d::detail
{

inline constexpr bool areNearlyEqual(float value1, float value2, float epsilon = 1e-6f)
{
    return std::abs(value1 - value2) < epsilon;
}

inline void prefetchForRead([[maybe_unused]] const void* address)
{
#if defined(__GNUC__) || defined(__clang__)
    __builtin_prefetch(address);
#endif
}

} // namespace c2d::detail

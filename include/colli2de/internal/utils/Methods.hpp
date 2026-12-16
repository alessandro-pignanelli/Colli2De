#pragma once

#include <cmath>

inline constexpr bool float_equals(float val1, float val2, float epsilon = 1e-6f)
{
    return std::abs(val1 - val2) < epsilon;
}

inline constexpr bool float_equals(double val1, double val2, double epsilon = 1e-6)
{
    return std::abs(val1 - val2) < epsilon;
}

#ifdef __APPLE__

#define C2D_PARALLEL_FOR(idxStart, idxEnd, func)                                                                       \
    {                                                                                                                  \
        for (size_t i = (size_t)(idxStart); i < (size_t)(idxEnd); ++i)                                                 \
            func(i);                                                                                                   \
    }

#else

#include <execution>
#include <ranges>
#define C2D_PARALLEL_FOR(idxStart, idxEnd, func)                                                                       \
    {                                                                                                                  \
        std::ranges::iota_view indexes((size_t)(idxStart), (size_t)(idxEnd));                                          \
        std::for_each(std::execution::par_unseq, indexes.begin(), indexes.end(), func);                                \
    }

#endif

#if defined(_MSC_VER) && !defined(__clang__)
#define C2D_ALWAYS_INLINE __forceinline
#else
#define C2D_ALWAYS_INLINE [[gnu::always_inline]] inline
#endif

namespace c2d
{

inline void prefetchForRead([[maybe_unused]] const void* address)
{
#if defined(__GNUC__) || defined(__clang__)
    __builtin_prefetch(address);
#endif
}

struct _Empty
{
};
} // namespace c2d

#define CONDITIONAL(condition, type) [[no_unique_address]] std::conditional_t<(condition), type, c2d::_Empty>

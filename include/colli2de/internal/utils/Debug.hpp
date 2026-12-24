#pragma once

#include <stdexcept>
#include <string>

#if defined(C2D_ENABLE_ASSERTS) || defined(DBG) || defined(ENABLE_ASSERT)

#define C2D_DETAIL_DEBUG_ASSERT_2_ARGS(condition, message)                                                             \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(condition))                                                                                              \
        {                                                                                                              \
            throw std::runtime_error("Assertion failed: " + std::string(message));                                     \
        }                                                                                                              \
    } while (0)

#define C2D_DETAIL_DEBUG_ASSERT_1_ARG(condition)                                                                       \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(condition))                                                                                              \
        {                                                                                                              \
            throw std::runtime_error("Assertion failed.");                                                             \
        }                                                                                                              \
    } while (0)

#define C2D_DETAIL_DEBUG_ASSERT_GET_MACRO(_1, _2, NAME, ...) NAME
#define C2D_DEBUG_ASSERT(...)                                                                                          \
    C2D_DETAIL_DEBUG_ASSERT_GET_MACRO(__VA_ARGS__, C2D_DETAIL_DEBUG_ASSERT_2_ARGS, C2D_DETAIL_DEBUG_ASSERT_1_ARG)(     \
        __VA_ARGS__)

#else
#define C2D_DEBUG_ASSERT(...)
#endif

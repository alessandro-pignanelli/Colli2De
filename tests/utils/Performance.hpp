#pragma once

#include "utils/BenchmarkRunner.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace Catch;

#ifdef NDEBUG

#define _C2D_BENCHMARK_FUNCTION(name, threshold, func, reset, ...)                                                     \
    {                                                                                                                  \
        if (std::string(name).contains(c2d::test::filterBenchmark))                                                    \
        {                                                                                                              \
            auto _benchmarkFunction = func;                                                                            \
            auto _benchmarkReset = reset;                                                                              \
            const auto _statistics = c2d::test::runBenchmark(_benchmarkFunction, _benchmarkReset);                     \
            c2d::test::reportBenchmark(name, threshold, _statistics);                                                  \
            CHECK(_statistics.medianNs <=                                                                              \
                  static_cast<double>(duration_cast<nanoseconds>(threshold).count()) *                                \
                      c2d::test::thresholdMultiplier);                                                                 \
        }                                                                                                              \
    }

#else

#define _C2D_BENCHMARK_FUNCTION(name, threshold, func, reset, ...)                                                     \
    {                                                                                                                  \
        if (std::string(name).contains(c2d::test::filterBenchmark))                                                    \
        {                                                                                                              \
            c2d::test::println("Running benchmark only once: \"{}\"", name);                                           \
            auto _benchmarkFunction = func;                                                                            \
            auto _benchmarkReset = reset;                                                                              \
            _benchmarkReset();                                                                                         \
            c2d::test::doNotOptimize(_benchmarkFunction());                                                            \
        }                                                                                                              \
    }

#endif

#define BENCHMARK_FUNCTION(...) _C2D_BENCHMARK_FUNCTION(__VA_ARGS__, c2d::test::NoReset{})

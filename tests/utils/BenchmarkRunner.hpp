#pragma once

#include "utils/Print.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <numeric>
#include <string>
#include <vector>

using namespace std::chrono;
using namespace std::literals::chrono_literals;

namespace c2d::test
{

inline constexpr uint32_t benchmarkSeed = 0xC2D5EED;

inline double thresholdMultiplier = 1.0;
inline std::string filterBenchmark = "";

struct NoReset
{
    constexpr void operator()() const {}
};

struct BenchmarkOptions
{
    size_t minSamples = 10;
    size_t maxSamples = 300;
    nanoseconds timeBudget = 400ms;
    nanoseconds minBatchedSampleTime = 50us;
};

inline BenchmarkOptions benchmarkOptions;

template <typename T>
inline void doNotOptimize(const T& value)
{
#if defined(__clang__) || defined(__GNUC__)
    asm volatile("" : : "r,m"(value) : "memory");
#else
    static volatile const void* sink;
    sink = &value;
#endif
}

struct BenchmarkStatistics
{
    double medianNs = 0.0;
    double meanNs = 0.0;
    double minNs = 0.0;
    double maxNs = 0.0;
    double stdDevNs = 0.0;
    size_t samples = 0;
    size_t iterationsPerSample = 1;
};

inline BenchmarkStatistics computeStatistics(std::vector<double> samplesNs, size_t iterationsPerSample)
{
    BenchmarkStatistics statistics;
    if (samplesNs.empty())
        return statistics;

    std::sort(samplesNs.begin(), samplesNs.end());
    const size_t count = samplesNs.size();
    const double sum = std::accumulate(samplesNs.begin(), samplesNs.end(), 0.0);
    const double mean = sum / static_cast<double>(count);
    double squaredDeviationSum = 0.0;
    for (const double sample : samplesNs)
        squaredDeviationSum += (sample - mean) * (sample - mean);

    statistics.medianNs = (count % 2 == 1) ? samplesNs[count / 2]
                                           : 0.5 * (samplesNs[count / 2 - 1] + samplesNs[count / 2]);
    statistics.meanNs = mean;
    statistics.minNs = samplesNs.front();
    statistics.maxNs = samplesNs.back();
    statistics.stdDevNs = std::sqrt(squaredDeviationSum / static_cast<double>(count));
    statistics.samples = count;
    statistics.iterationsPerSample = iterationsPerSample;
    return statistics;
}

template <typename Function>
inline double timeIterationsNs(Function& function, size_t iterations)
{
    const auto start = steady_clock::now();
    for (size_t iteration = 0; iteration < iterations; ++iteration)
        doNotOptimize(function());
    const auto end = steady_clock::now();
    return static_cast<double>(duration_cast<nanoseconds>(end - start).count()) / static_cast<double>(iterations);
}

template <typename Function>
inline size_t calibrateIterations(Function& function)
{
    size_t iterations = 1;
    while (iterations < (1u << 20))
    {
        const double perIterationNs = timeIterationsNs(function, iterations);
        if (perIterationNs * static_cast<double>(iterations) >=
            static_cast<double>(benchmarkOptions.minBatchedSampleTime.count()))
            break;
        iterations *= 2;
    }
    return iterations;
}

// Google-Benchmark-like runner: warm-up, then sample until the time budget is spent.
// Setup/reset code is never timed. Functions without reset are batched so that a
// single sample is long enough to be well above the clock resolution.
template <typename Function, typename Reset>
inline BenchmarkStatistics runBenchmark(Function& function, Reset& reset)
{
    constexpr bool canBatch = std::is_same_v<std::decay_t<Reset>, NoReset>;

    reset();
    doNotOptimize(function());

    const size_t iterationsPerSample = canBatch ? calibrateIterations(function) : 1;

    std::vector<double> samplesNs;
    samplesNs.reserve(benchmarkOptions.maxSamples);
    nanoseconds spent{0};
    while (samplesNs.size() < benchmarkOptions.maxSamples &&
           (samplesNs.size() < benchmarkOptions.minSamples || spent < benchmarkOptions.timeBudget))
    {
        reset();
        const double sampleNs = timeIterationsNs(function, iterationsPerSample);
        samplesNs.push_back(sampleNs);
        spent += nanoseconds(static_cast<int64_t>(sampleNs * static_cast<double>(iterationsPerSample)));
    }

    return computeStatistics(std::move(samplesNs), iterationsPerSample);
}

inline int benchmarkSystem()
{
    const auto start = steady_clock::now();

    std::map<std::string, std::string> map;
    for (int i = 0; i < 1'000'000; ++i)
    {
        const auto key = std::to_string(i) + std::to_string(i % 1000) + std::to_string(i ^ 12345);
        if (map.contains(key))
            map[key] += std::to_string(i);
        else
            map[key] = std::to_string(i);
    }

    const auto end = steady_clock::now();
    const auto elapsed = duration_cast<milliseconds>(end - start);

    thresholdMultiplier = elapsed.count() / 335.0;
    c2d::test::println("Benchmark system took {}", elapsed);
    c2d::test::println("  Benchmark time threshold multiplier: {}", thresholdMultiplier);

    return static_cast<int>(map.size());
}

struct BenchmarkResult
{
    std::string name;
    double thresholdMs;
    BenchmarkStatistics statistics;

    bool passed() const
    {
        return statistics.medianNs / 1e6 <= thresholdMs * thresholdMultiplier;
    }
};

inline std::vector<BenchmarkResult> benchmarkResults;

inline void reportBenchmark(const std::string& name, nanoseconds threshold, const BenchmarkStatistics& statistics)
{
    const BenchmarkResult result{name, static_cast<double>(threshold.count()) / 1e6, statistics};
    benchmarkResults.push_back(result);

    const double coefficientOfVariation =
        statistics.meanNs > 0.0 ? 100.0 * statistics.stdDevNs / statistics.meanNs : 0.0;
    c2d::test::println("{:<70} median {:>12.3f} us | mean {:>12.3f} us | cv {:>5.1f}% | n {:>4} x {:<6} {}",
                       name,
                       statistics.medianNs / 1e3,
                       statistics.meanNs / 1e3,
                       coefficientOfVariation,
                       statistics.samples,
                       statistics.iterationsPerSample,
                       result.passed() ? "" : "(exceeded threshold)");
}

inline void exportBenchmarks(const std::filesystem::path& filePath)
{
    if (benchmarkResults.empty())
        return;
    std::sort(benchmarkResults.begin(),
              benchmarkResults.end(),
              [](const BenchmarkResult& a, const BenchmarkResult& b) { return a.name < b.name; });

    const auto fileDirectory = filePath.parent_path();
    std::error_code directoryError;
    std::filesystem::create_directories(fileDirectory, directoryError);
    if (directoryError)
        throw std::runtime_error("Failed to create directory for benchmark results: " + fileDirectory.string());

    std::ofstream file(filePath.string());
    if (!file.is_open())
        throw std::runtime_error("Failed to open benchmark results file: " + filePath.string());

    size_t nameWidth = std::string("Benchmark Name").size();
    for (const auto& result : benchmarkResults)
        nameWidth = std::max(nameWidth, result.name.size());

    const auto writeLine = [&](const std::string& line)
    {
        file << line << '\n';
        c2d::test::println("{}", line);
    };

    writeLine(std::format("{:<{}} | Status | Threshold (ms) | Median (ms) | Avg (ms) | Min (ms) | Max (ms) | CV (%) |",
                          "Benchmark Name",
                          nameWidth));
    writeLine(std::format("{} | ------ | -------------- | ----------- | -------- | -------- | -------- | ------ |",
                          std::string(nameWidth, '-')));

    for (const auto& result : benchmarkResults)
    {
        const auto& statistics = result.statistics;
        const double coefficientOfVariation =
            statistics.meanNs > 0.0 ? 100.0 * statistics.stdDevNs / statistics.meanNs : 0.0;
        writeLine(std::format("{:<{}} | {:<6} | {:>14.4f} | {:>11.4f} | {:>8.4f} | {:>8.4f} | {:>8.4f} | {:>6.1f} |",
                              result.name,
                              nameWidth,
                              result.passed() ? "PASS" : "FAIL",
                              result.thresholdMs,
                              statistics.medianNs / 1e6,
                              statistics.meanNs / 1e6,
                              statistics.minNs / 1e6,
                              statistics.maxNs / 1e6,
                              coefficientOfVariation));
    }
}

} // namespace c2d::test


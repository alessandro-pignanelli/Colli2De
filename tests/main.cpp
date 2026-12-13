#include "utils/Performance.hpp"

#include <catch2/catch_session.hpp>
#include <chrono>
#include <cstdlib>
#include <format>
#include <iostream>

namespace
{

bool isOption(const char* argument, const char* longName, const char* shortName)
{
    const std::string value(argument);
    return value == longName || value == shortName;
}

void removeArguments(int& argc, char* argv[], int index, int count)
{
    for (int j = index; j < argc - count; ++j)
        argv[j] = argv[j + count];
    argc -= count;
}

const char* requireValue(int argc, char* argv[], int index)
{
    if (index + 1 >= argc)
    {
        std::cerr << "Error: " << argv[index] << " requires a value." << std::endl;
        std::exit(1);
    }
    return argv[index + 1];
}

void parseCustomArgs(int& argc, char* argv[])
{
    int i = 1;
    while (i < argc)
    {
        if (isOption(argv[i], "--filter-benchmark", "-fb"))
        {
            c2d::test::filterBenchmark = requireValue(argc, argv, i);
            removeArguments(argc, argv, i, 2);
        }
        else if (isOption(argv[i], "--benchmark-budget-ms", "-bb"))
        {
            c2d::test::benchmarkOptions.timeBudget = std::chrono::milliseconds(std::atoi(requireValue(argc, argv, i)));
            removeArguments(argc, argv, i, 2);
        }
        else
        {
            ++i;
        }
    }
}

} // namespace

int main(int argc, char* argv[])
{
    parseCustomArgs(argc, argv);
    c2d::test::benchmarkSystem();

    int result = Catch::Session().run(argc - 1, argv);

    const auto dateTime = std::chrono::time_point_cast<std::chrono::seconds>(std::chrono::system_clock::now());
    const auto dateTimeStr = std::format("{:%Y-%m-%d--%H-%M-%S}", dateTime);
    const auto fileName = std::format("benchmarks--{}.md", dateTimeStr);
    const auto folder = argv[argc - 1];
    c2d::test::exportBenchmarks(std::filesystem::path(folder) / fileName);

    return result;
}

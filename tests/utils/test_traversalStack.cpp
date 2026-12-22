#include <colli2de/internal/utils/TraversalStack.hpp>

#include <catch2/catch_test_macros.hpp>

using namespace c2d::detail;

TEST_CASE("Traversal stacks pop values in reverse order of their pushes", "[TraversalStack]")
{
    TraversalStack<int, 4> stack;
    CHECK(stack.empty());
    for (int value = 0; value < 3; ++value)
        stack.push(value);
    for (int value = 2; value >= 0; --value)
        CHECK(stack.pop() == value);
    CHECK(stack.empty());
}

TEST_CASE("Traversal stacks keep their values when they outgrow their inline storage", "[TraversalStack]")
{
    constexpr int pushedCount = 100;
    TraversalStack<int, 4> stack;
    for (int value = 0; value < pushedCount; ++value)
        stack.push(value);
    for (int value = pushedCount - 1; value >= 0; --value)
        CHECK(stack.pop() == value);
    CHECK(stack.empty());
}

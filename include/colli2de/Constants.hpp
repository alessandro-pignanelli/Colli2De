#pragma once

#include <cassert>
#include <cstddef>
#include <cstdint>

namespace c2d
{

constexpr std::size_t MAX_POLYGON_VERTICES = 8;
constexpr float PI = 3.14159265358979323846f;

// Category and mask bits that filter which shapes can collide or be hit
using BitMaskType = uint64_t;

} // namespace c2d

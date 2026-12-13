#pragma once

#include <cstdint>

class DeterministicRNG
{
    uint32_t state;

  public:
    DeterministicRNG(uint32_t seed = 12345) : state(seed) {}

    // Returns a float in [0, 1)
    float next()
    {
        // LCG parameters (from Numerical Recipes or Box2D)
        state = 1664525 * state + 1013904223;
        return (state & 0x00FFFFFF) / float(0x01000000); // 24-bit precision
    }

    // Returns a float in [min, max)
    float nextFloat(float min, float max)
    {
        return min + (max - min) * next();
    }
};
